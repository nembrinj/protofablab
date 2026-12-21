"""Step 4: bounded visual search with stationary confirmation and pose memory."""
import copy
import json
import math
import os
from pathlib import Path
import statistics
import time
import uuid
from exploration import LocalGrid, distance, wrap, ray_cells
from observation import Observation
from ball_vision import number, validate_profile


def validate_search(cfg, settings):
    if not isinstance(settings, dict) or set(settings) != set(cfg['limits']) | {'manual'} or not isinstance(settings['manual'], bool):
        raise ValueError('Supply search settings and standalone choice.')
    return {**cfg, **{k: number(settings[k], *v) for k,v in cfg['limits'].items()}, 'manual': settings['manual']}


def confirmed_ball(frames, cfg):
    """Three mutually consistent detections out of five distinct fresh frames."""
    if len(frames) < cfg['frames']: return None
    if len({m['seq'] for m,_ in frames}) != len(frames): return None
    hits=[(m,j) for m,j in frames if m['detection'] is not None]
    for m,j in hits:
        d=m['detection']
        group=[(a,b) for a,b in hits if math.hypot(a['detection']['x']-d['x'],a['detection']['y']-d['y'])<=cfg['center_spread']
               and abs(a['detection']['radius']-d['radius'])<=cfg['radius_fraction']*d['radius']]
        if len(group)>=cfg['confirmations']:
            med={k:statistics.median(a['detection'][k] for a,_ in group) for k in ('x','y','radius')}
            ref=min(group,key=lambda f:math.hypot(f[0]['detection']['x']-med['x'],f[0]['detection']['y']-med['y']))
            return med,ref,len(group)
    return None


def estimate_ball(p, detection, profile, meta, cfg):
    """Approximate horizontal position; no claim of calibrated ground projection."""
    d=profile['distance']*profile['radius']/detection['radius']
    info=meta.get('camera_info') or {}; k=info.get('k') or []
    calibrated=(info.get('width')==meta['width'] and info.get('height')==meta['height'] and len(k)==9
                and all(math.isfinite(x) for x in k) and k[0]>0 and 0<=k[2]<meta['width'])
    fx,cx=(k[0],k[2]) if calibrated else (meta['width']/2/math.tan(math.radians(cfg['camera_fov_deg']/2)),meta['width']/2)
    bearing=-math.atan2(detection['x']-cx,fx)
    heading=p[2]+math.radians(cfg['camera_yaw_deg'])
    offset_x,offset_y=cfg['camera_forward_offset'],cfg['camera_left_offset']
    ox=p[0]+offset_x*math.cos(p[2])-offset_y*math.sin(p[2]); oy=p[1]+offset_x*math.sin(p[2])+offset_y*math.cos(p[2])
    return dict(position=[ox+d*math.cos(heading+bearing),oy+d*math.sin(heading+bearing)],
                distance=d,bearing_deg=math.degrees(bearing),intrinsics_available=calibrated,approximate=True)


def view_cells(grid,p,heading,cfg,full=False):
    """Conservative visibility proxy from the LiDAR map, not camera coverage truth."""
    start=grid.cell(p); result=set()
    span=360 if full else cfg['camera_fov_deg']; step=cfg['coverage_ray_step']
    for a in range(0,math.ceil(span)+1,step):
        h=heading+math.radians(a-span/2)
        end=grid.cell((p[0]+cfg['coverage_range']*math.cos(h),p[1]+cfg['coverage_range']*math.sin(h)))
        for cell in ray_cells(start,end):
            if cell==start: continue
            x=grid.user[0]+(cell[0]+.5)*grid.res; y=grid.user[1]+(cell[1]+.5)*grid.res
            if distance((x,y),grid.user)>grid.cfg['radius']: break
            state=grid.cell_state(cell)
            if state==1 or cell in grid.latest_hits: break
            result.add(cell)
            if state is None: break
    return result


class BallSearch(Observation):
    SEARCH_ACTIVE={'Preparing search','Starting search camera','Turning search','Scanning sector','Choosing search viewpoint','Moving search','Search signal','Finishing search'}
    ACTIVE=Observation.ACTIVE|SEARCH_ACTIVE

    def __init__(self,*args,search_cfg):
        super().__init__(*args)
        self.search_base=search_cfg; self.search_context=None; self.search_result=None; self.search_stats=None
        self.search_previous_cfg=None; self.sector_poses=[]

    def receive(self,key,msg):
        old=self.sensor_frames.get(key); previous=self.sensor_stamps.get(key)
        stamp=self.stamp_key(msg); frame=(msg.header.frame_id,getattr(msg,'child_frame_id',''))
        if (old is not None and old!=frame) or (previous is not None and previous[0]-stamp[0]>1): self.search_context=None
        super().receive(key,msg)

    def start(self,*args): super().start(*args); self.search_context=None
    def start_servo(self,*args): super().start_servo(*args); self.search_context=None
    def start_deploy(self,*args): super().start_deploy(*args); self.search_context=None
    def start_ball(self,*args): super().start_ball(*args); self.search_context=None
    def start_observe(self,*args): super().start_observe(*args); self.search_context=None

    def search_context_valid(self,p):
        c=self.search_context
        return bool(c and distance(p,c['pose'])<=self.deploy_base['pose_change_tolerance'] and abs(wrap(p[2]-c['pose'][2]))<=self.deploy_base['heading_tolerance'])

    def status(self):
        r=super().status(); saved=False
        if r['ready']:
            try: saved=self.search_context_valid(self.pose())
            except (AttributeError,ValueError): pass
        r.update(search_uses_saved=saved,search_result=self.search_result if self.step=='search' else None,
                 search_stats=self.search_stats if self.step=='search' else None)
        return r

    def map_snapshot(self):
        r=super().map_snapshot()
        if r is not None and self.step=='search':
            r['gate']=self.gate; r['standalone_deploy']=False
            r['ball']=None if not self.search_result else self.search_result.get('position')
            # Observed sector poses, not a claim that every pixel/cell was visible.
            r['search_sectors']=list(self.sector_poses)
        return r

    def finish(self,phase,detail):
        if self.step=='observe' and phase=='Complete' and self.grid is not None:
            self.search_context=dict(pose=self.last_pose,user=self.user,grid=self.grid,gate=copy.deepcopy(self.gate))
        if self.step=='search':
            self.close_hardware()
            if self.sound_client is not None:
                try: self.node.destroy_client(self.sound_client)
                except Exception: pass
                self.sound_client=None; self.sound_future=None
            if phase=='Complete' and self.grid is not None:
                self.search_context=dict(pose=self.last_pose,user=self.user,grid=self.grid,gate=copy.deepcopy(self.gate))
            else: self.search_context=None
        super().finish(phase,detail)
        if self.step=='search' and self.search_previous_cfg is not None:
            self.cfg=self.search_previous_cfg; self.search_previous_cfg=None

    def start_search(self,settings,ident,last_ping,*,reuse_camera=False):
        if not isinstance(settings,dict) or set(settings)!={'profile','motion'}: raise ValueError('Supply saved profile and search settings.')
        profile=validate_profile(settings['profile'],self.ball_cfg); sc=validate_search(self.search_base,settings['motion'])
        if reuse_camera:
            if (not self.camera_handoff or self.step!='observe' or sc['manual']
                    or self.camera_proc is None or self.camera_proc.poll() is not None
                    or self.dcfg.get('camera_mode')!='ball' or self.dcfg.get('ball_profile')!=profile):
                raise ValueError('Observation camera handoff invalid.')
            now,p=self.check_start(ident,last_ping,keep_camera=True)
        else:
            now,p=self.check_start(ident,last_ping); self.check_camera()
        if not sc['manual'] and not self.search_context_valid(p): raise ValueError('No valid observation pose. Use standalone test.')
        from turtlebot3_msgs.srv import Sound
        context=None if sc['manual'] else self.search_context
        if context is not None and 'mission_radius' in context:
            sc={**sc,'radius':context['mission_radius']}
        user=(p[0]+sc['manual_user_distance']*math.cos(p[2]),p[1]+sc['manual_user_distance']*math.sin(p[2])) if context is None else context['user']
        cfg={**self.cfg,'front_extent':self.deploy_base['bare_front'],'radius':sc['radius'],'speed':sc['speed'],'turn_speed':sc['turn_speed']}
        grid=LocalGrid(cfg,user)
        if context:
            grid.cells=dict(context['grid'].cells)
            grid.has_user=not context.get('floor_test',False)
        if not grid.inside(p): raise ValueError('Start is outside search radius.')
        grid.seed_start(p)
        # The same ball profile, worker, frame directory and ROS publisher can
        # survive a full-mission shot. Search still collects fresh frames itself.
        if not reuse_camera: self.prepare_camera(ident,profile)
        self.sound_client=self.node.create_client(Sound,self.obs_base['sound_service']); self.sound_future=None
        self.search_previous_cfg=self.cfg; self.cfg=cfg; self.sc=sc; self.ocfg=self.obs_base
        self.user=user; self.grid=grid; self.gate=copy.deepcopy(context['gate']) if context else None
        self.step='search'; self.command_id=ident; self.cancel_ack=None; self.ball_slot=profile['slot']; self.profile=profile
        self.search_context=None; self.search_result=None; self.search_stats=dict(sectors=0,viewpoints=1,sector=0,total=math.ceil(360/sc['rotation_step']),sound=None)
        self.sector_poses=[]; self.seen_cells=set(); self.visited=[p[:2]]; self.goal=None; self.search_frames=[]; self.search_seq=None
        self.search_target=p[2]; self.sweep_origin=p[2]; self.sector_index=0; self.gate_check=self.gate is not None
        self.ball_camera_retry=False; self.ball_camera_stopping=False
        self.search_deadline=None; self.search_resume=None; self.interrupt_used=False; self.search_candidates=None; self.search_best=None
        self.last_map_snapshot=None; self.map_stamp=self.stamp_key(self.scan); self.map_received=0.; self.scan_buffer.clear(); self.bad_scan=False; self.blocked_cells=set()
        self.last_pose=p; self.started=now; self.last_control=0.; self.guard=None; self.emergency_started=False
        self.guard_name='ballmate_velocity_guard_'+uuid.uuid4().hex; self.graph_clear_since=None
        self.segment_state=None; self.departing=False; self.waiting_since=None; self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
        self.obs_turn_state=None; self.travelled=0.; self.search_origin=p; self.search_outcome=None
        self.camera_handoff=False
        self.change('Preparing search','Checking local map and velocity interface; retaining observation camera.' if reuse_camera else 'Checking local map and velocity interface.',now)

    def keep_camera_for_search(self):
        return False

    def _tick(self,now,last_ping):
        if self.step!='search':
            super()._tick(now,last_ping)
            # A possible shot ends observation; the next step is explicitly started in Steps.
            if self.step=='observe' and self.phase=='Observing ball' and self.obs_result and self.obs_result.get('possible_shot'):
                if (self.keep_camera_for_search() and self.obs_result.get('cue_sent')
                        and self.camera_proc is not None and self.camera_proc.poll() is None):
                    self.send(0.,0.); self.camera_handoff=True
                    self.finish('Complete','Possible shot; retaining camera for automatic ball search.')
                else:
                    self.close_hardware(); self.change('Finishing observation','Possible shot; ready for ball search.',now)
            return
        if now-last_ping>self.cfg['link_timeout']: raise RuntimeError('SSH heartbeat lost; search stopped.')
        self.tick_search(now)

    def begin_scan(self,p,now,resume=None):
        self.send(0.,0.); self.search_frames=[]; self.search_seq=None; self.search_resume=resume
        self.scan_pose=p; self.scan_anchored=False; self.scan_total=0; self.scan_had_candidate=resume is not None; self.change('Scanning sector','Waiting for stationary fresh images.',now)

    def outcome(self,now,result):
        self.send(0.,0.); self.search_outcome=result; self.sound_future=None
        self.change('Search signal','Ball located.' if result else 'Search exhausted; ball not found.',now)

    def save_found(self,p,confirmation,now):
        stats,(meta,jpeg),count=confirmation
        result=estimate_ball(p,stats,self.profile,meta,self.sc)
        result.update(detection=stats,confirmed_frames=count,robot_pose=list(p),odom_frame=self.odom.header.frame_id,
                      frame_stamp=meta.get('stamp'),profile=self.profile['slot'],gate=copy.deepcopy(self.gate),user=list(self.user))
        folder=Path(self.camera_dir); (folder/'ball_reference.jpg').write_bytes(jpeg)
        tmp=folder/'ball_location.tmp'; tmp.write_text(json.dumps(result,indent=2,allow_nan=False)); os.replace(tmp,folder/'ball_location.json')
        self.search_result=result; self.outcome(now,True)

    def next_sector(self,p,now):
        self.sector_poses.append([p[0],p[1],p[2]]); self.seen_cells.update(view_cells(self.grid,p,p[2],self.sc))
        self.search_stats['sectors']+=1; self.interrupt_used=False
        if self.search_resume:
            phase=self.search_resume; self.search_resume=None; self.interrupt_used=True
            self.obs_turn_state=None; self.segment_state=None
            if phase=='Moving search':
                self.search_target=math.atan2(self.goal[1]-p[1],self.goal[0]-p[0]); self.search_turn_next='Moving search'; phase='Turning search'
            self.change(phase,'Candidate not confirmed; continuing search.',now); return
        if self.gate_check:
            self.gate_check=False; self.sweep_origin=p[2]; self.sector_index=0
        self.sector_index+=1; self.search_stats['sector']=self.sector_index
        if self.sector_index>=self.search_stats['total']:
            self.search_candidates=None; self.search_best=None; self.change('Choosing search viewpoint','Choosing a less observed reachable area.',now); return
        self.search_target=wrap(self.sweep_origin+math.radians(self.sector_index*360/self.search_stats['total']))
        self.search_turn_next='Scanning sector'; self.obs_turn_state=None; self.change('Turning search','Turning to next search sector.',now)

    def plan_viewpoint(self,p,now):
        # Check a single candidate per tick to bound CPU load alongside sensor processing.
        if self.search_candidates is None:
            self.search_candidates=[]; self.search_best=None
            for length in self.sc['viewpoint_distances']:
                for i in range(self.sc['viewpoint_directions']):
                    h=2*math.pi*i/self.sc['viewpoint_directions']; q=(p[0]+length*math.cos(h),p[1]+length*math.sin(h),h)
                    if all(distance(q,v)>=self.sc['min_viewpoint_separation'] for v in self.visited): self.search_candidates.append(q)
        if self.search_candidates:
            q=self.search_candidates.pop(0); length=distance(p,q)
            if self.grid.rotation_safe(p) and self.grid.rotation_safe(q) and self.grid.safe(q) and self.grid.arc_safe((*p[:2],q[2]),length,0.):
                gain=len(view_cells(self.grid,q,q[2],self.sc,full=True)-self.seen_cells)
                rank=(gain, self.grid.clearance(q), -length)
                if self.search_best is None or rank>self.search_best[0]: self.search_best=(rank,q)
            return
        if self.search_best is None:
            self.outcome(now,False); return
        self.goal=self.search_best[1]; self.search_target=self.goal[2]; self.search_turn_next='Moving search'; self.obs_turn_state=None
        self.change('Turning search','Moving toward less observed area.',now)

    def tick_search(self,now):
        if self.phase=='Finishing search':
            self.send(0.,0.)
            if self.hardware_idle(): self.finish('Complete','Ball located and saved.' if self.search_outcome else 'Search finished; ball not found.')
            elif now-self.phase_since>self.dcfg['camera_startup_timeout']: raise RuntimeError('Camera did not stop.')
            return
        if self.guard is not None:
            if self.guard.poll() is not None: raise RuntimeError('Velocity guard stopped.')
            if self.phase!='Preparing search' and (not self.own_velocity_publisher(self.velocity_publishers()) or self.node.count_subscribers(self.cfg['cmd_topic'])<1): raise RuntimeError('Velocity interface changed; search stopped.')
        if self.phase=='Search signal':
            self.send(0.,0.)
            if self.sound_future is None and self.sound_client.service_is_ready():
                from turtlebot3_msgs.srv import Sound
                req=Sound.Request(); req.value=self.sc['found_sound'] if self.search_outcome else self.sc['not_found_sound']; self.sound_future=self.sound_client.call_async(req)
            if self.sound_future is not None and self.sound_future.done():
                try: self.search_stats['sound']=bool(self.sound_future.result().success)
                except Exception: self.search_stats['sound']=False
            elif now-self.phase_since<self.obs_base['sound_timeout']: return
            else: self.search_stats['sound']=False
            self.close_hardware(); self.change('Finishing search','Stopping camera.',now); return
        if not self.fresh(now):
            if self.phase=='Preparing search' and now-self.started>self.cfg['startup_timeout']: raise RuntimeError('Fresh sensors unavailable.')
            self.obs_turn_state=None; self.search_frames=[]; self.still_since=None
            self.obs_wait(now,'LiDAR or odometry stale'); return
        p=self.pose()
        if distance(p,self.last_pose)>self.cfg['path_tolerance'] or abs(wrap(p[2]-self.last_pose[2]))>.25: raise RuntimeError('Unexpected odometry jump.')
        self.last_pose=p; self.update_map(); self.mark_gate()
        if self.bad_scan or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
            self.obs_turn_state=None; self.search_frames=[]; self.still_since=None
            self.obs_wait(now,'Fresh transformed map unavailable'); return
        if self.phase=='Preparing search':
            if now-self.started>self.cfg['startup_timeout']: raise RuntimeError('Search startup timed out: '+self.detail)
            if distance(p,self.search_origin)>self.ocfg['position_tolerance'] or abs(wrap(p[2]-self.search_origin[2]))>self.ocfg['heading_tolerance']: raise RuntimeError('Robot moved before search.')
            infos=self.velocity_publishers()
            if self.guard is None:
                if infos: self.graph_clear_since=None; return
                if self.graph_clear_since is None: self.graph_clear_since=now; return
                if now-self.graph_clear_since<self.cfg['publisher_settle_time']: return
                self.spawn_guard(); self.graph_clear_since=None; return
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1: return
            self.send(0.,0.); self.change('Starting search camera','Waiting for fresh ROS video.',now); return
        if self.phase=='Starting search camera':
            self.send(0.,0.)
            if distance(p,self.search_origin)>self.ocfg['position_tolerance'] or abs(wrap(p[2]-self.search_origin[2]))>self.ocfg['heading_tolerance']: raise RuntimeError('Robot moved before search camera was ready.')
            if self.starting_tracking_camera(now) is None: return
            self.search_deadline=now+self.sc['timeout']; self.waiting_since=None
            if self.gate_check:
                g=self.gate['pose']; self.search_target=math.atan2(g[1]-p[1],g[0]-p[0]); self.search_turn_next='Scanning sector'; self.change('Turning search','Checking saved gates for ball.',now)
            else: self.begin_scan(p,now)
            return
        if self.camera_proc is None or self.camera_proc.poll() is not None: raise RuntimeError('Camera exited: '+self.camera_diagnostic())
        frame=self.read_frame(now)
        if frame is None:
            self.search_frames=[]; self.still_since=None; self.obs_turn_state=None; self.obs_wait(now,'Fresh camera unavailable'); return
        if self.waiting_since is not None and now-self.waiting_since>=self.cfg['sensor_recovery_timeout']: raise RuntimeError('Search sensor recovery timed out.')
        if now>=self.search_deadline: self.outcome(now,False); return
        if self.phase in ('Turning search','Moving search') and not self.interrupt_used and frame[0]['detection'] is not None:
            self.segment_state=None; self.obs_turn_state=None; self.begin_scan(p,now,self.phase); return
        if self.phase=='Turning search':
            # Use stricter heading for both scan and straight travel.
            ocfg=self.ocfg; self.ocfg={**ocfg,'heading_tolerance':ocfg['travel_heading_tolerance']}
            try:
                if not self.grid.has_user:
                    # Inspect the current view first if the gate is already within it.
                    fov_margin=math.radians(max(0.,(self.sc['camera_fov_deg']-self.sc['rotation_step'])/2))
                    gate_visible=(self.gate_check and abs(wrap(self.search_target-p[2]-math.radians(self.sc['camera_yaw_deg'])))<=fov_margin)
                    if self.search_turn_next=='Scanning sector' and (gate_visible or abs(wrap(self.search_target-p[2]))<=self.ocfg['heading_tolerance']):
                        self.obs_turn_state=None; self.send(0.,0.)
                        self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
                        self.blocked_cells=set()
                        self.change('Scanning sector','Inspecting current view without unnecessary rotation.',now)
                    elif not self.grid.rotation_safe(p) or not self.live_coverage(p,rotating=True):
                        self.obs_turn_state=None; self.blocked_cells=self.grid.rotation_blocked(p)
                        occupied=sum(self.grid.cell_state(c)==1 or c in self.grid.latest_hits for c in self.blocked_cells)
                        unknown=len(self.blocked_cells)-occupied
                        coverage='OK' if self.live_coverage(p,rotating=True) else 'insufficient'
                        self.clearance_ready(now,f'Turn blocked: {occupied} occupied, {unknown} unknown cells; LiDAR coverage {coverage}; map boundary {not self.grid.inside(p)}')
                    else: self.obs_turn(p,self.search_target,now,self.search_turn_next)
                else: self.obs_turn(p,self.search_target,now,self.search_turn_next)
            finally: self.ocfg=ocfg
            if self.phase=='Scanning sector': self.begin_scan(p,now)
            return
        if self.phase=='Moving search':
            if not self.grid.safe(p) or not self.live_coverage(p): self.obs_wait(now,'Search movement clearance unavailable'); return
            if distance(p,self.goal)<=self.ocfg['position_tolerance']:
                self.send(0.,0.); self.segment_state=None; self.waiting_since=None; self.visited.append(p[:2]); self.search_stats['viewpoints']+=1
                self.sector_index=0; self.search_stats['sector']=0; self.sweep_origin=p[2]; self.interrupt_used=False; self.begin_scan(p,now); return
            if self.segment_state is None:
                length=distance(p,self.goal); heading=math.atan2(self.goal[1]-p[1],self.goal[0]-p[0])
                if abs(wrap(heading-p[2]))>self.ocfg['travel_heading_tolerance']:
                    self.search_target=heading; self.search_turn_next='Moving search'; self.change('Turning search','Correcting viewpoint heading.',now); return
                if not self.grid.arc_safe(p,length,0.): self.obs_wait(now,'Viewpoint route blocked'); return
                self.begin_segment(p,length,0.,now)
            result=self.do_segment(p,now)
            if result is False: self.obs_wait(now,'Viewpoint route blocked'); return
            self.waiting_since=None; return
        self.send(0.,0.)
        if self.phase=='Choosing search viewpoint': self.waiting_since=None; self.plan_viewpoint(p,now); return
        if self.phase=='Scanning sector':
            if distance(p,self.scan_pose)>self.ocfg['position_tolerance'] or abs(wrap(p[2]-self.scan_pose[2]))>(self.ocfg['heading_tolerance'] if self.scan_anchored else self.ocfg['final_turn_settle_max_yaw']): raise RuntimeError('Unexpected motion during stationary scan.')
            if not self.still(now): self.search_frames=[]; return
            if not self.scan_anchored: self.scan_pose=p; self.scan_anchored=True
            self.waiting_since=None
            m=frame[0]
            if now-self.phase_since<self.sc['settle_seconds'] or m['received']-self.dcfg['camera_header_max_age']<self.still_since or m['seq']==self.search_seq: return
            self.search_seq=m['seq']
            if self.search_frames and m['received']-self.search_frames[-1][0]['received']>self.dcfg['camera_timeout']: self.search_frames=[]
            self.search_frames.append(frame); self.search_frames=self.search_frames[-self.sc['frames']:]
            self.scan_total+=1
            if m['detection'] is not None: self.scan_had_candidate=True
            self.detail=f"Stationary scan: {self.scan_total} fresh frames; {'checking candidate' if self.scan_had_candidate else 'checking sector'}."
            if len(self.search_frames)<self.sc['frames']: return
            confirmation=confirmed_ball(self.search_frames,self.sc)
            if confirmation: self.save_found(p,confirmation,now); return
            # A single candidate buys more stationary frames, never a forward command.
            if self.scan_had_candidate and self.scan_total<self.sc['candidate_max_frames']: return
            self.next_sector(p,now)
