"""Third step: learn a ball, move to a safe viewing pose, then observe it."""
import copy
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import uuid
from exploration import Exploration, LocalGrid, arc, distance, wrap
from deployment import Deployment, rectangle_for
from ball_vision import number, profile_slot, validate_profile, summarize_ball, BallPresence


def validate_observation(cfg, settings):
    if not isinstance(settings,dict) or set(settings)!=set(cfg['limits'])|{'manual'}:
        raise ValueError('Supply observation settings and standalone choice.')
    if not isinstance(settings['manual'],bool): raise ValueError('Invalid standalone choice.')
    return {**cfg, **{k:number(settings[k],*limits) for k,limits in cfg['limits'].items()}, 'manual':settings['manual']}


def observation_plan(grid,p,user,ocfg,deadline=None,diagnostics=None,excluded=()):
    """Try side poses, with a checked left turn, forward segment and final left turn."""
    def reject(reason):
        if diagnostics is not None: diagnostics[reason]=diagnostics.get(reason,0)+1
    if not grid.safe(p): reject("start footprint"); return None
    if not grid.rotation_safe(p):
        blocked=grid.rotation_blocked(p)
        if any(grid.outside_cell(c) for c in blocked) or not grid.inside(p): reject("start virtual wall")
        elif blocked: reject("start occupied/unknown cells")
        else: reject("start user clearance")
        return None
    bearing=math.atan2(p[1]-user[1],p[0]-user[0])
    for extra in ocfg['candidate_extra_distances']:
        radius=ocfg['distance']+extra
        for a in ocfg['candidate_extra_angles']:
            angle=ocfg['side_angle']+a
            if angle>85: continue
            def total_turn(sign):
                b=bearing+sign*math.radians(angle)
                x=user[0]+radius*math.cos(b); y=user[1]+radius*math.sin(b)
                h=math.atan2(y-p[1],x-p[0]); final=math.atan2(user[1]-y,user[0]-x)
                return (h-p[2])%(2*math.pi)+(final-h)%(2*math.pi)
            for sign in sorted((1,-1),key=total_turn):
                if deadline is not None and time.perf_counter()>=deadline: reject("planning budget"); return None
                b=bearing+sign*math.radians(angle)
                x=user[0]+radius*math.cos(b); y=user[1]+radius*math.sin(b)
                length=distance(p,(x,y)); heading=math.atan2(y-p[1],x-p[0])
                q=(x,y,math.atan2(user[1]-y,user[0]-x))
                if any(distance(q,old)<=ocfg['position_tolerance'] for old in excluded):
                    reject('previously blocked target'); continue
                if not grid.safe(q) or not grid.rotation_safe(q): reject("target clearance"); continue
                # All continuous swept rectangles are checked, including unknown cells.
                # Include the controller's minimum stopping lookahead at the goal.
                look=.035*grid.cfg['lookahead_time']+grid.cfg['pose_tolerance']
                checked_length=length+max(0.,look-grid.cfg['pose_tolerance']/2)
                if length>ocfg['position_tolerance'] and grid.arc_safe((p[0],p[1],heading),checked_length,0.):
                    return dict(target=q,heading=heading,length=length,distance=radius,side_angle=sign*angle)
                reject('straight route blocked')
    return None


class Observation(Deployment):
    BALL_ACTIVE={'Starting ball camera','Calibrating ball','Finishing ball calibration'}
    OBS_ACTIVE={'Preparing observation','Turning to observation','Moving to observation','Facing observation user',
                'Replanning observation','Settling observation pose','Starting observation camera','Waiting for stable ball','Signalling user','Observing ball','Finishing observation'}
    ACTIVE=Deployment.ACTIVE|BALL_ACTIVE|OBS_ACTIVE

    def __init__(self,node,cfg,guard_source,deploy_cfg,servo_source,camera_source,ball_cfg,observation_cfg):
        super().__init__(node,cfg,guard_source,deploy_cfg,servo_source,camera_source)
        self.ball_cfg={**ball_cfg,'camera_width':deploy_cfg['camera_width'],'camera_height':deploy_cfg['camera_height'],
                       'camera_timeout':deploy_cfg['camera_timeout']}
        self.obs_base=observation_cfg
        self.ball_result=None; self.obs_result=None; self.obs_plan=None; self.obs_context=None
        self.ball_slot=None; self.ball_distance=None; self.ball_samples=[]; self.ball_presence=None
        self.sound_client=None; self.sound_future=None; self.observation_user=None
        self.obs_previous_cfg=None; self.obs_plan_index=0
        self.ball_camera_retry=False; self.ball_camera_stopping=False; self.ready_window=[]
        self.camera_handoff=False

    def receive(self,key,msg):
        previous=self.sensor_stamps.get(key); old=self.sensor_frames.get(key)
        stamp=self.stamp_key(msg); frame=(msg.header.frame_id,getattr(msg,'child_frame_id',''))
        if (old is not None and old!=frame) or (previous is not None and previous[0]-stamp[0]>1):
            self.obs_context=None
        super().receive(key,msg)

    def start(self,*args):
        super().start(*args); self.obs_context=None

    def start_servo(self,*args):
        super().start_servo(*args); self.obs_context=None

    def start_deploy(self,*args):
        super().start_deploy(*args); self.obs_context=None

    def context_at_pose(self,p):
        c=self.obs_context
        return bool(c and c['grid'] is not None
                    and distance(p,c['pose'])<=self.deploy_base['pose_change_tolerance']
                    and abs(wrap(p[2]-c['pose'][2]))<=self.deploy_base['heading_tolerance'])

    def reusable_observation(self,p):
        return self.context_at_pose(p) and self.obs_context['user'] is not None

    def status(self):
        result=super().status()
        result.update(ball_result=self.ball_result if self.step=='ball' else None,
                      observation=self.obs_result if self.step=='observe' else None,
                      observation_target=self.obs_plan if self.step=='observe' else None,
                      ball_slot=self.ball_slot if self.step in ('ball','observe') else None,
                      observation_uses_saved=False)
        if result['ready']:
            try: result['observation_uses_saved']=self.reusable_observation(self.pose())
            except (AttributeError,ValueError): pass
        return result

    def map_snapshot(self):
        r=super().map_snapshot()
        if r is not None and self.step=='observe':
            r['gate']=self.gate; r['standalone_deploy']=False
        return r

    def check_start(self,ident,last_ping,*,keep_camera=False):
        now=time.monotonic()
        idle=(self.camera_handoff and (self.servo_proc is None or self.servo_proc.poll() is not None)) if keep_camera else self.hardware_idle()
        ready=Exploration.status(self)['ready'] if keep_camera else super().status()['ready']
        if not idle or not ready or now-last_ping>self.cfg['link_timeout'] or not self.fresh(now):
            raise ValueError('Wait for fresh sensors, SSH and idle hardware.')
        if not re.fullmatch('[a-f0-9]{16}',ident): raise ValueError('Invalid operation id.')
        if self.velocity_publishers(): raise ValueError('Existing velocity publisher; wait until it stops.')
        return now,self.pose()

    def check_camera(self):
        cfg=self.deploy_base
        for module in ('cv2','numpy'):
            if importlib.util.find_spec(module) is None: raise ValueError('Missing robot Python module: '+module)
        if not Path(cfg['camera_device']).exists(): raise ValueError('Camera device not found.')
        from ament_index_python.packages import get_package_prefix
        for package in ('usb_cam','compressed_image_transport'): get_package_prefix(package)
        service=subprocess.run(['systemctl','is-active','ballmate-camera.service'],capture_output=True,text=True,timeout=2)
        if service.stdout.strip() not in ('inactive','failed','unknown'): raise ValueError('Stop ballmate-camera.service first.')
        if self.node.count_publishers(cfg['camera_topic']) or self.node.count_publishers('/image_raw'):
            raise ValueError('Existing camera publisher; wait for it to stop.')

    def prepare_camera(self,ident,profile):
        folder=Path.home()/'.cache'/'ballmate'/'deployment'/ident
        folder.mkdir(mode=0o700,parents=True,exist_ok=False)
        self.dcfg={**self.deploy_base,'camera_mode':'ball','ball':self.ball_cfg,'ball_profile':profile}
        self.camera_dir=str(folder); self.frame=None; self.camera_live=False; self.camera_proc=None
        self.ball_samples=[]; self.last_ball_seq=None; self.ball_still_since=None

    def starting_tracking_camera(self,now):
        """One bounded retry before motion/observation; never reuse old frames."""
        elapsed=now-self.phase_since
        if elapsed>self.dcfg['camera_startup_timeout']:
            raise RuntimeError('No fresh camera: '+self.camera_diagnostic())
        if self.ball_camera_stopping:
            if self.camera_proc is not None and self.camera_proc.poll() is None: return None
            if self.node.count_publishers(self.dcfg['camera_topic']) or self.node.count_publishers('/image_raw'): return None
            for name in ('frame.bin','camera_status.json'):
                (Path(self.camera_dir)/name).unlink(missing_ok=True)
            self.frame=None; self.ball_camera_stopping=False; self.launch_camera()
            return None
        if self.camera_proc is None:
            self.launch_camera(); return None
        if self.camera_proc.poll() is None:
            frame=self.read_frame(now)
            if frame is not None: return frame
        if not self.ball_camera_retry and (self.camera_proc.poll() is not None or elapsed>=self.obs_base['ball_camera_retry_after']):
            self.ball_camera_retry=True; self.ball_camera_stopping=True; self.camera_live=False
            if self.camera_proc.poll() is None:
                try: os.killpg(self.camera_proc.pid,signal.SIGTERM)
                except ProcessLookupError: pass
            self.detail='Restarting camera once; waiting for previous ROS publishers to stop.'
            return None
        if self.camera_proc.poll() is not None: raise RuntimeError('Camera exited after retry: '+self.camera_diagnostic())
        self.detail=f'Waiting for fresh ROS video ({elapsed:.1f} s): '+self.camera_diagnostic()
        return None

    def stable_ball(self,meta):
        """Require recent, consistent ball positions before the start cue."""
        w=self.ready_window; c=self.ocfg
        if w and meta['seq']<=w[-1]['seq']: return False
        if w and meta['received']-w[-1]['received']>self.ball_cfg['camera_timeout']: w.clear()
        w.append(meta)
        while len(w)>1 and meta['received']-w[1]['received']>=c['ready_seconds']-1e-6: w.pop(0)
        if len(w)<c['ready_frames'] or w[-1]['received']-w[0]['received']+1e-6<c['ready_seconds'] or meta['detection'] is None: return False
        d=meta['detection']
        hits=[m['detection'] for m in w if m['detection'] is not None]
        if len(hits)<max(c['ready_hits'],math.ceil(len(w)*c['ready_hits']/c['ready_frames'])): return False
        return all(math.hypot(h['x']-d['x'],h['y']-d['y'])<=c['ready_center_spread'] and abs(h['radius']-d['radius'])<=d['radius']*c['ready_radius_fraction'] for h in hits)

    def start_ball(self,settings,ident,last_ping):
        if not isinstance(settings,dict) or set(settings)!={'slot','distance'}: raise ValueError('Supply ball profile and measured distance.')
        slot=profile_slot(settings['slot'],self.ball_cfg)
        d=number(settings['distance'],*self.ball_cfg['calibration_distance_limits'])
        now,p=self.check_start(ident,last_ping); self.check_camera(); self.prepare_camera(ident,None)
        self.command_id=ident; self.cancel_ack=None; self.step='ball'; self.ball_slot=slot; self.ball_distance=d
        self.ball_result=None; self.obs_result=None; self.guard=None; self.emergency_started=False
        self.grid=None; self.last_map_snapshot=None; self.goal=None
        self.started=now; self.last_control=0.; self.ball_start_pose=p
        self.change('Starting ball camera','Waiting for fresh ROS frames with robot stationary.',now)
        self.launch_camera()

    def start_observe(self,settings,ident,last_ping):
        if not isinstance(settings,dict) or set(settings)!={'profile','motion'}: raise ValueError('Supply a saved ball profile and observation settings.')
        profile=validate_profile(settings['profile'],self.ball_cfg)
        ocfg=validate_observation(self.obs_base,settings['motion'])
        now,p=self.check_start(ident,last_ping); self.check_camera()
        if not ocfg['manual'] and not self.reusable_observation(p):
            raise ValueError('No valid saved user pose. Use standalone test with measured dummy user distance.')
        from turtlebot3_msgs.srv import Sound
        previous=self.cfg
        gate_context=self.obs_context if self.context_at_pose(p) else None
        context=None if ocfg['manual'] else gate_context
        if context is not None and 'mission_radius' in context:
            # Full mission keeps its virtual wall and tries wider side positions.
            ocfg={**ocfg,'radius':context['mission_radius'],
                  'candidate_extra_distances':sorted(set(ocfg['candidate_extra_distances']+[max(0.,r-ocfg['distance']) for r in (.9,1.,1.1,1.2)])),
                  'candidate_extra_angles':sorted(set(ocfg['candidate_extra_angles']+[85.-ocfg['side_angle']]))}
        cfg={**previous,'front_extent':self.deploy_base['bare_front'],'radius':ocfg['radius'],
             'speed':ocfg['speed'],'turn_speed':ocfg['turn_speed']}
        user=(p[0]+ocfg['manual_user_distance']*math.cos(p[2]),p[1]+ocfg['manual_user_distance']*math.sin(p[2])) if context is None else context['user']
        grid=LocalGrid(cfg,user)
        if context is not None:
            grid.cells=dict(context['grid'].cells)
        grid.seed_start(p)
        self.prepare_camera(ident,profile)
        self.sound_client=self.node.create_client(Sound,ocfg['sound_service']); self.sound_future=None
        self.obs_previous_cfg=previous; self.cfg=cfg; self.ocfg=ocfg
        self.user=user; self.observation_user=user; self.grid=grid; self.goal=None
        self.gate=None if gate_context is None else gate_context['gate']
        self.ball_slot=profile['slot']; self.ball_result=None
        self.ball_presence=BallPresence(self.ball_cfg); self.obs_plan=None; self.obs_result=None
        self.ready_window=[]; self.ball_camera_retry=False; self.ball_camera_stopping=False
        self.step='observe'; self.command_id=ident; self.cancel_ack=None
        self.last_map_snapshot=None; self.map_stamp=self.stamp_key(self.scan); self.map_received=0.
        self.scan_buffer.clear(); self.bad_scan=False; self.blocked_cells=set()
        self.last_pose=p; self.started=now; self.last_control=0.; self.guard=None; self.emergency_started=False
        self.guard_name='ballmate_velocity_guard_'+uuid.uuid4().hex; self.graph_clear_since=None
        self.segment_state=None; self.route=[]; self.departing=False; self.waiting_since=None
        self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
        self.travelled=0.; self.obs_plan_index=0; self.obs_plan_origin=p; self.obs_replans=0; self.obs_turn_state=None
        self.obs_route_replans=0; self.obs_failed_targets=[]; self.obs_replan_index=0
        self.obs_replan_scan=None; self.obs_replan_clear_count=0; self.obs_replan_reason=''
        self.obs_final_corrections=0; self.obs_stop_pose=None; self.obs_settle_reference=None; self.observation_pose=None
        self.change('Preparing observation','Confirming map, gate clearance and side position.',now)

    def finish(self,phase,detail):
        step=self.step
        if step=='deploy' and phase=='Complete':
            self.obs_context=dict(user=self.user,grid=self.grid,gate=copy.deepcopy(self.gate),pose=self.last_pose)
        if step in ('ball','observe'):
            if not (step=='observe' and phase=='Complete' and self.camera_handoff):
                self.camera_handoff=False; self.close_hardware()
            if self.sound_client is not None:
                try: self.node.destroy_client(self.sound_client)
                except Exception: pass
                self.sound_client=None; self.sound_future=None
        super().finish(phase,detail)
        if step=='observe' and self.obs_previous_cfg is not None:
            self.cfg=self.obs_previous_cfg; self.obs_previous_cfg=None
            self.obs_context=None # a subsequent observation needs a new measured starting pose

    def _tick(self,now,last_ping):
        if self.step not in ('ball','observe'): return super()._tick(now,last_ping)
        if now-last_ping>self.cfg['link_timeout']: raise RuntimeError('SSH heartbeat lost.')
        if self.step=='ball': return self.tick_ball(now)
        return self.tick_observe(now)

    def tick_ball(self,now):
        if self.phase=='Finishing ball calibration':
            if self.hardware_idle(): self.finish('Complete','Ball profile saved. Camera stopped.')
            elif now-self.phase_since>self.dcfg['camera_startup_timeout']: raise RuntimeError('Camera did not stop.')
            return
        if not self.fresh(now): raise RuntimeError('Fresh sensors required for stationary ball calibration.')
        p=self.pose()
        if distance(p,self.ball_start_pose)>self.dcfg['pose_change_tolerance'] or abs(wrap(p[2]-self.ball_start_pose[2]))>self.dcfg['heading_tolerance'] or self.velocity_publishers():
            raise RuntimeError('Robot moved or velocity publisher appeared during ball calibration.')
        if self.camera_proc is None or self.camera_proc.poll() is not None: raise RuntimeError('Camera exited: '+self.camera_diagnostic())
        frame=self.read_frame(now)
        if self.phase=='Starting ball camera':
            if frame is None or not self.still(now):
                if now-self.phase_since>self.dcfg['camera_startup_timeout']: raise RuntimeError('No fresh stationary camera: '+self.camera_diagnostic())
                return
            self.change('Calibrating ball','Place the green ball centrally in the image.',now); return
        if now-self.phase_since>self.ball_cfg['calibration_timeout']: raise RuntimeError('No stable green ball reference.')
        if not frame or frame[0]['seq']==self.last_ball_seq: return
        m,jpeg=frame; self.last_ball_seq=m['seq']
        if m['received']<self.phase_since+self.dcfg['camera_header_max_age']+.1: return
        if not self.still(now):
            self.ball_samples=[]; self.detail='Waiting for stationary robot.'; return
        # Keep a bounded window of distinct fresh frames, including misses.
        if self.ball_samples and m['received']-self.ball_samples[-1]['received']>self.ball_cfg['camera_timeout']:
            self.ball_samples=[]
        self.ball_samples=(self.ball_samples+[m])[-self.ball_cfg['calibration_window_frames']:]
        hits=[sample for sample in self.ball_samples if sample['detection'] is not None]
        if not hits:
            self.detail='Waiting for one clearly visible green ball.'; return
        anchor=hits[-1]['detection']; c=self.ball_cfg
        stable=[sample for sample in hits
                if math.hypot(sample['detection']['x']-anchor['x'],sample['detection']['y']-anchor['y'])<=c['center_spread']
                and abs(sample['detection']['radius']-anchor['radius'])<=anchor['radius']*c['radius_fraction']]
        stable=stable[-c['calibration_frames']:]
        self.detail=f'Learning ball: {len(stable)}/{c["calibration_frames"]} consistent frames ({len(self.ball_samples)} recent frames).'
        # A missed frame can preserve progress but cannot complete calibration.
        if m['detection'] is None: return
        result=summarize_ball(stable,c,self.ball_slot,self.ball_distance)
        if result is not None:
            self.ball_result=result; self.close_hardware()
            self.change('Finishing ball calibration','Saving profile and stopping camera.',now)

    def mark_gate(self):
        if self.gate is not None:
            g=self.gate
            cells=rectangle_for(self.grid,g['pose'],g['depth']/2,g['depth']/2,g['width']/2,touch=True)
            for cell in cells: self.grid.cells[cell]=1
            self.grid.cache.clear()

    def obs_wait(self,now,reason):
        if self.guard is not None: self.send(0.,0.)
        if self.waiting_since is None: self.waiting_since=now
        if self.segment_state is not None: self.segment_state['progress_at']=now
        self.detail=f'Waiting ({now-self.waiting_since:.1f} s): {reason}'
        if now-self.waiting_since>=self.cfg['sensor_recovery_timeout']: raise RuntimeError(reason+'; recovery timed out.')

    def obs_route_blocked(self,p,now,length):
        # Stop, discard the blocked segment and select another side position.
        self.send(0.,0.)
        self.segment_state=None; self.obs_turn_state=None
        cells=self.grid.arc_blocked(p,length,0.)
        wall=sum(self.grid.outside_cell(c) for c in cells)
        occupied=sum(not self.grid.outside_cell(c) and (self.grid.cell_state(c)==1 or c in self.grid.latest_hits) for c in cells)
        person=any(self.grid.has_user and self.grid.person_gap(q)<self.grid.person_required+pad
                   for q,pad in self.grid.arc_samples(p,length,0.))
        self.obs_replan_reason=f'{occupied} occupied, {len(cells)-wall-occupied} unknown, {wall} virtual-wall cells; user clearance blocked: {person}'
        self.obs_route_replans+=1
        if self.obs_route_replans>self.cfg['max_replans']:
            raise RuntimeError('Observation alternative routes exhausted: '+self.obs_replan_reason)
        self.obs_failed_targets.append(tuple(self.goal))
        self.obs_replan_index=0; self.obs_replan_scan=None; self.obs_replan_clear_count=0
        self.waiting_since=None
        self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
        self.change('Replanning observation','Stopped; selecting another safe side position: '+self.obs_replan_reason,now)

    def obs_replan_tick(self,p,now):
        self.send(0.,0.)
        if now-self.phase_since>=self.cfg['sensor_recovery_timeout']:
            raise RuntimeError('No safe alternative observation route: '+self.detail)
        if not self.still(now): return
        if not self.grid.safe(p) or not self.grid.rotation_safe(p) or not self.live_coverage(p,rotating=True):
            self.obs_replan_clear_count=0; self.obs_replan_scan=self.map_received
            self.detail='Alternative route: waiting for safe turning clearance; original block: '+self.obs_replan_reason
            return
        if self.obs_replan_scan!=self.map_received:
            self.obs_replan_scan=self.map_received; self.obs_replan_clear_count+=1
        if self.obs_replan_clear_count<self.cfg['clear_confirmations']: return
        choices=[(d,a) for d in self.ocfg['candidate_extra_distances'] for a in self.ocfg['candidate_extra_angles']]
        d,a=choices[self.obs_replan_index%len(choices)]; self.obs_replan_index+=1
        cfg={**self.ocfg,'candidate_extra_distances':[d],'candidate_extra_angles':[a]}
        diagnostics={}
        plan=observation_plan(self.grid,p,self.user,cfg,deadline=time.perf_counter()+self.cfg['planning_budget'],
                              diagnostics=diagnostics,excluded=self.obs_failed_targets)
        if plan is None:
            self.detail='Alternative route: '+str(diagnostics)+'; original block: '+self.obs_replan_reason
            return
        self.obs_plan=plan; self.goal=plan['target']; self.obs_replans=0
        self.blocked_cells=set(); self.waiting_since=None
        self.change('Turning to observation','Safe alternative observation position selected.',now)

    def obs_turn(self,p,target,now,next_phase):
        if not self.grid.rotation_safe(p) or not self.live_coverage(p,rotating=True):
            self.obs_turn_state=None
            self.blocked_cells=self.grid.rotation_blocked(p); self.clearance_ready(now,'Turning clearance or LiDAR coverage unavailable'); return
        if not self.clearance_ready(now,None):
            self.obs_turn_state=None; return
        self.waiting_since=None
        error=wrap(target-p[2])
        tolerance=self.ocfg['travel_heading_tolerance'] if next_phase=='Moving to observation' else self.ocfg['heading_tolerance']
        final=next_phase=='Settling observation pose'
        if final: tolerance=self.ocfg['final_turn_tolerance']
        if abs(error)<=tolerance or (final and -self.ocfg['heading_tolerance']<=error<0):
            self.obs_turn_state=None; self.send(0.,0.); self.change(next_phase,'Target heading reached.',now); return
        # The existing velocity guard permits only counterclockwise turns in place.
        left=(target-p[2])%(2*math.pi)
        state=getattr(self,'obs_turn_state',None)
        if state is None or state['phase']!=self.phase:
            state=dict(phase=self.phase,remaining=left,heading=p[2],progress_at=now)
            self.obs_turn_state=state
        if state['remaining']<.2 and left>2*math.pi-.2:
            if final:
                self.obs_turn_state=None; self.send(0.,0.); self.change(next_phase,'Final turn overshot; checking settled pose.',now); return
            raise RuntimeError('Observation turn overshot; stopped instead of repeating a full turn.')
        if abs(wrap(p[2]-state['heading']))>.005:
            state['progress_at']=now; state['heading']=p[2]
        if now-state['progress_at']>self.cfg['progress_timeout']:
            raise RuntimeError('No measured rotation toward observation position.')
        state['remaining']=left
        if final:
            self.send(0.,min(self.cfg['turn_speed'],max(self.ocfg['final_turn_min_speed'],left*self.ocfg['final_turn_gain'])))
        else:
            self.send(0.,min(self.cfg['turn_speed'],max(.12,left*.9)))

    def tick_observe(self,now):
        if self.phase=='Finishing observation':
            self.send(0.,0.)
            if self.hardware_idle(): self.finish('Complete','Observation ended; camera stopped. No ball search executed.')
            elif now-self.phase_since>self.dcfg['camera_startup_timeout']: raise RuntimeError('Camera did not stop.')
            return
        if self.phase not in ('Observing ball','Signalling user','Waiting for stable ball') and now-self.started>self.ocfg['operation_timeout']:
            raise RuntimeError('Observation positioning timed out.')
        if self.guard is not None:
            if self.guard.poll() is not None: raise RuntimeError('Velocity guard stopped.')
            if self.phase!='Preparing observation' and (not self.own_velocity_publisher(self.velocity_publishers()) or self.node.count_subscribers(self.cfg['cmd_topic'])<1):
                raise RuntimeError('Velocity interface changed; observation stopped.')
        if not self.fresh(now):
            self.obs_turn_state=None; self.still_since=None; self.obs_settle_reference=None
            self.obs_wait(now,'LiDAR or odometry stale'); return
        p=self.pose()
        if distance(p,self.last_pose)>self.cfg['path_tolerance'] or abs(wrap(p[2]-self.last_pose[2]))>.25: raise RuntimeError('Unexpected odometry jump.')
        self.last_pose=p; self.update_map(); self.mark_gate()
        if self.bad_scan or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
            self.obs_turn_state=None; self.still_since=None; self.obs_settle_reference=None
            self.obs_wait(now,'Fresh transformed map unavailable'); return
        if self.phase=='Preparing observation':
            if now-self.phase_since>self.ocfg['planning_timeout']: raise RuntimeError('No confirmed observation pose or velocity interface: '+self.detail)
            if (distance(p,self.obs_plan_origin)>self.ocfg['position_tolerance']
                    or abs(wrap(p[2]-self.obs_plan_origin[2]))>self.ocfg['heading_tolerance']):
                raise RuntimeError('Robot moved before observation started.')
            infos=self.velocity_publishers()
            if self.guard is None:
                if infos:
                    self.graph_clear_since=None; self.detail='Waiting for previous velocity publishers: '+self.publisher_names(infos); return
                if self.obs_plan is None:
                    # Plan while stationary, before arming the velocity lease.
                    choices=[(d,a) for d in self.ocfg['candidate_extra_distances'] for a in self.ocfg['candidate_extra_angles']]
                    d,a=choices[self.obs_plan_index%len(choices)]; self.obs_plan_index+=1
                    plan_cfg={**self.ocfg,'candidate_extra_distances':[d],'candidate_extra_angles':[a]}
                    diagnostics={}
                    plan=observation_plan(self.grid,p,self.user,plan_cfg,deadline=time.perf_counter()+self.cfg['planning_budget'],diagnostics=diagnostics)
                    if plan is None:
                        self.detail=f'Observation radius {self.grid.cfg["radius"]:.2f} m; candidate distance {self.ocfg["distance"]+d:.2f} m, side {self.ocfg["side_angle"]+a:.0f} deg: '+(', '.join(f'{k}: {v}' for k,v in diagnostics.items()) or 'no eligible side angle'); return
                    self.obs_plan=plan; self.goal=plan['target']; self.graph_clear_since=None
                    return
                if self.graph_clear_since is None: self.graph_clear_since=now; return
                if now-self.graph_clear_since<self.cfg['publisher_settle_time']: return
                self.spawn_guard(); self.graph_clear_since=None; return
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1: return
            self.send(0.,0.); self.waiting_since=None
            self.change('Turning to observation','Turning toward the selected side position.',now); return
        if self.phase=='Replanning observation':
            self.obs_replan_tick(p,now); return
        if self.phase=='Turning to observation':
            self.obs_turn(p,self.obs_plan['heading'],now,'Moving to observation'); return
        if self.phase=='Moving to observation':
            if not self.grid.safe(p) or not self.live_coverage(p): self.obs_wait(now,'Current movement clearance unavailable'); return
            if self.segment_state is None:
                length=distance(p,self.goal)
                if length<=self.ocfg['position_tolerance']:
                    self.send(0.,0.); self.change('Facing observation user','Turning toward saved user.',now); return
                heading=math.atan2(self.goal[1]-p[1],self.goal[0]-p[0])
                if abs(wrap(heading-p[2]))>self.ocfg['travel_heading_tolerance']:
                    self.obs_replans+=1
                    if self.obs_replans>self.cfg['max_replans']: raise RuntimeError('Could not reach observation position accurately.')
                    self.obs_plan['heading']=heading; self.change('Turning to observation','Correcting observation route heading.',now); return
                if not self.grid.arc_safe(p,length,0.):
                    self.obs_route_blocked(p,now,length); return
                self.begin_segment(p,length,0.,now)
            result=self.do_segment(p,now)
            if result is False:
                self.obs_route_blocked(p,now,self.cfg['speed']*self.cfg['lookahead_time']+self.cfg['pose_tolerance'])
            else:
                self.waiting_since=None
                if result is True and distance(p,self.goal)<=self.ocfg['position_tolerance']:
                    self.change('Facing observation user','Turning toward saved user.',now)
            return
        if self.phase=='Facing observation user':
            target=math.atan2(self.user[1]-p[1],self.user[0]-p[0])
            self.obs_turn(p,target,now,'Settling observation pose')
            if self.phase=='Settling observation pose':
                self.obs_stop_pose=p; self.obs_settle_reference=None
            return
        self.send(0.,0.)
        if self.phase=='Settling observation pose':
            # The zero command is asynchronous: do not anchor the final pose until stopped.
            drift=distance(p,self.obs_stop_pose); rotation=abs(wrap(p[2]-self.obs_stop_pose[2]))
            if drift>self.ocfg['position_tolerance'] or rotation>self.ocfg['final_turn_settle_max_yaw']:
                raise RuntimeError(f'Excess motion while stopping final turn: {drift:.3f} m, {math.degrees(rotation):.1f} deg.')
            if not self.grid.safe(p): self.still_since=None; self.obs_settle_reference=None; self.obs_wait(now,'Observation stop clearance unavailable'); return
            self.waiting_since=None
            ref=self.obs_settle_reference
            if ref is None or distance(p,ref)>.01 or abs(wrap(p[2]-ref[2]))>.02:
                self.obs_settle_reference=p; self.still_since=None
            if not self.still(now):
                self.detail='Waiting for zero velocity and stable odometry after final turn.'; return
            error=wrap(math.atan2(self.user[1]-p[1],self.user[0]-p[0])-p[2])
            if (self.ocfg['final_turn_tolerance']<error<=self.ocfg['final_turn_settle_max_yaw']
                    and self.obs_final_corrections<self.ocfg['final_turn_max_corrections']):
                self.obs_final_corrections+=1; self.obs_turn_state=None
                self.change('Facing observation user','Correcting remaining left turn.',now); return
            if abs(error)>self.ocfg['heading_tolerance']:
                raise RuntimeError(f'Final observation heading error {math.degrees(error):+.1f} deg; no full corrective turn.')
            self.observation_pose=p
            self.change('Starting observation camera',f'Stationary pose confirmed; heading error {math.degrees(error):+.1f} deg.',now); return
        drift=distance(p,self.observation_pose); rotation=abs(wrap(p[2]-self.observation_pose[2]))
        if drift>self.ocfg['position_tolerance'] or rotation>self.ocfg['heading_tolerance']:
            raise RuntimeError(f'Robot moved after reaching observation pose: {drift:.3f} m, {math.degrees(rotation):.1f} deg.')
        if self.phase=='Starting observation camera':
            if not self.still(now): return
            if self.starting_tracking_camera(now) is None: return
            self.ready_window=[]; self.ready_deadline=now+self.ocfg['ready_timeout']
            self.change('Waiting for stable ball','Waiting for a stationary green ball before the cue.',now); return
        if self.camera_proc is None or self.camera_proc.poll() is not None: raise RuntimeError('Camera exited: '+self.camera_diagnostic())
        frame=self.read_frame(now)
        if frame is None:
            if self.phase=='Waiting for stable ball': self.ready_window.clear()
            if self.obs_result is not None: self.obs_result.update(ball_visible=None,possible_shot=False)
            self.obs_wait(now,'Fresh camera frame unavailable'); return
        self.waiting_since=None
        if self.phase in ('Waiting for stable ball','Signalling user') and self.sound_future is None and now>self.ready_deadline:
            raise RuntimeError('Ball not stable before cue; check profile and lighting or sound service.')
        if self.phase=='Waiting for stable ball':
            m=frame[0]
            if m['received']<self.phase_since+self.dcfg['camera_header_max_age']: return
            ready=self.stable_ball(m)
            self.obs_result=dict(pose=list(p),user=list(self.user),distance=distance(p,self.user),cue_sent=False,
                                 ball_visible=m['detection'] is not None,possible_shot=False,frames=len(self.ready_window),detection=m['detection'])
            self.detail='Waiting for stable ball: consistent position and size before sound.'
            if ready:
                self.ball_presence=BallPresence(self.ball_cfg)
                self.ball_presence.update(m); self.ball_presence.armed=True
                self.change('Signalling user','Ball stable; waiting for TurtleBot3 sound service.',now)
            return
        if self.phase=='Signalling user':
            if now-self.phase_since>self.ocfg['sound_timeout']: raise RuntimeError('Sound service unavailable or failed.')
            m=frame[0]; self.ball_presence.update(m)
            if self.sound_future is None:
                # Recheck stability while the service is unavailable; never cue an absent ball.
                previous=self.ready_window[-1]['seq'] if self.ready_window else None
                if not self.stable_ball(m):
                    if m['seq']!=previous:
                        self.ready_window=[]; self.change('Waiting for stable ball','Ball changed before cue; confirming again.',now)
                    return
                if not self.sound_client.service_is_ready(): return
                from turtlebot3_msgs.srv import Sound
                req=Sound.Request(); req.value=self.ocfg['sound_value']; self.sound_future=self.sound_client.call_async(req); return
            if not self.sound_future.done(): return
            response=self.sound_future.result()
            if response is None or not response.success: raise RuntimeError('TurtleBot3 sound request failed.')
            self.obs_result.update(cue_sent=True,ball_visible=m['detection'] is not None,possible_shot=self.ball_presence.lost,frames=0,detection=m['detection'])
            self.change('Observing ball','Ready. Watching for the calibrated green ball.',now); return
        if self.phase=='Observing ball':
            if now-self.phase_since>=self.ocfg['observe_seconds']:
                self.close_hardware(); self.change('Finishing observation','Stopping camera.',now); return
            m=frame[0]; previous=self.ball_presence.last_seq; self.ball_presence.update(m)
            if previous!=self.ball_presence.last_seq:
                self.obs_result.update(ball_visible=m['detection'] is not None,possible_shot=self.ball_presence.lost,
                                       frames=self.obs_result['frames']+1, detection=m['detection'])
            self.detail='Ball visible.' if self.obs_result['ball_visible'] else ('Ball disappeared; possible shot, not confirmed.' if self.obs_result['possible_shot'] else 'Waiting for green ball.')
