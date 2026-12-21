"""Docking using the measured deployment pose and stationary funnel reference."""
import copy
import json
import math
import os
import statistics
import subprocess
import sys
import time
import uuid
from pathlib import Path
from exploration import LocalGrid, distance, wrap, arc
from deployment import rectangle_for, projected_progress
from ball_search import BallSearch


def gate_cells(grid, gate):
    return rectangle_for(grid, gate['pose'], gate['depth']/2, gate['depth']/2,
                         gate['width']/2, touch=True)


def route_grid(grid, gate):
    # The gate is a virtual obstacle during ordinary navigation. Do not write
    # the virtual obstacle into the raw map used for the final approach.
    g=copy.copy(grid); g.cells=dict(grid.cells); g.cache={}
    for c in gate_cells(g,gate): g.cells[c]=1
    return g


def turn_clear(g,p,has_user):
    return g.inside(p) and not g.rotation_blocked(p) and (not has_user or g.rotation_safe(p))


def leg_clear(g,p,q,has_user):
    length=distance(p,q)
    if length<.001: return True
    h=math.atan2(q[1]-p[1],q[0]-p[0]); start=(*p[:2],h)
    if has_user: return g.arc_safe(start,length,0.)
    return all(g.inside(k) for k,_ in g.arc_samples(start,length,0.)) and not g.arc_blocked(start,length,0.)


def route_to(g,p,target,has_user):
    """Direct checked segment, or a single checked intermediate point."""
    if not turn_clear(g,p,has_user) or not turn_clear(g,target,has_user): return None
    if leg_clear(g,p,target,has_user): return [target[:2]]
    candidates=[]
    for center in (p,target,((p[0]+target[0])/2,(p[1]+target[1])/2)):
        for r in (.25,.40,.60):
            for i in range(8):
                h=i*math.pi/4; q=(center[0]+r*math.cos(h),center[1]+r*math.sin(h),h)
                candidates.append((distance(p,q)+distance(q,target),q))
    # Bounded planning: evaluate candidates over successive ticks in the caller.
    return sorted(candidates,key=lambda x:x[0])


def visual_match(frames, ref, cfg):
    """Select the largest consistent cluster, independent of frame order."""
    if len(frames)<cfg['reference_frames'] or len({m['seq'] for m in frames})!=len(frames): return None
    hits=[m['detection'] for m in frames if m.get('detection')]
    if len(hits)<cfg['reference_hits']: return None
    groups=[]
    for d in hits:
        group=[h for h in hits if math.hypot(h['x']-d['x'],h['y']-d['y'])<=cfg['center_spread']
               and abs(h['radius']-d['radius'])<=cfg['radius_spread']*d['radius']]
        if len(group)<cfg['reference_hits']: continue
        # All members must fit the same spread, not merely the anchor.
        if any(math.hypot(a['x']-b['x'],a['y']-b['y'])>cfg['center_spread'] for a in group for b in group): continue
        v={k:statistics.median(h[k] for h in group) for k in ('x','y','radius')}
        spread=max(math.hypot(h['x']-v['x'],h['y']-v['y']) for h in group)
        groups.append((-len(group),spread,v['x'],v['y'],v['radius'],group))
    if groups:
        group=min(groups,key=lambda g:g[:5])[-1]
        v={k:statistics.median(h[k] for h in group) for k in ('x','y','radius')}
        dx=v['x']-ref['x']; dy=v['y']-ref['y']; ratio=v['radius']/ref['radius']
        hue=statistics.median(abs((h['hsv_median'][0]-ref['hsv_median'][0]+90)%180-90) for h in group)
        return dict(**v,dx=dx,dy=dy,radius_ratio=ratio,hue_delta=hue,hits=len(group),
                    partial_hits=sum(bool(h.get('partial')) for h in group),
                    matched=hue<=cfg['hue_tolerance'] and abs(dx)<=cfg['pixel_tolerance'] and abs(dy)<=cfg['pixel_tolerance'] and abs(ratio-1)<=cfg['radius_tolerance'])
    return None



def shift_left(p, offset):
    """Translate a pose left in its local frame, preserving yaw."""
    return (p[0]-offset*math.sin(p[2]), p[1]+offset*math.cos(p[2]), p[2])


def visual_heading(p, end, ref, result, fx, cfg):
    """Aim using the off-center reference, inside the saved insertion corridor."""
    raw_correction=-math.atan2(result['dx'],fx)
    if (not .60<=result.get('radius_ratio',1.)<=1.45 or
            result['hue_delta']>cfg['hue_tolerance'] or abs(raw_correction)>cfg.get('visual_observation_yaw',cfg['max_visual_yaw'])):
        return None
    bias=math.radians(cfg['left_bias_deg'])
    correction=-math.atan2(result['dx']-fx*math.tan(bias),fx)
    length=distance(p,end)
    if length<.15: return None
    bearing=wrap(math.atan2(end[1]-p[1],end[0]-p[0])-end[2])
    ref_yaw=wrap(ref[2]-end[2])
    # Leave room for the settled turn tolerance without widening the corridor.
    margin=math.asin(min(1.,cfg['insertion_lateral']/length))-cfg['visual_turn_tolerance']
    if margin<0: return None
    low=max(bearing-margin,-cfg['insertion_heading'],ref_yaw-cfg['max_visual_yaw'])
    high=min(bearing+margin,cfg['insertion_heading'],ref_yaw+cfg['max_visual_yaw'])
    if low>high: return None
    raw_desired=wrap(p[2]+raw_correction-end[2])
    raw_target=max(low,min(high,raw_desired))
    if abs(wrap(raw_target-raw_desired))>cfg['max_visual_yaw']: return None
    desired=wrap(p[2]+correction-end[2])
    target=max(low,min(high,desired))
    return wrap(end[2]+target)


def insertion_blocked(g,p,length,gate,cfg):
    """No real occupied/unknown cell is waived in the physical swept body.

    Only unknown cells inside the saved gate envelope may overlap the extra
    clearance (not the swept body). Occupied cells and current hits always block.
    """
    body=set(g.rectangle_cells(p,length,0.,cfg['arc_side_clearance'],True))
    front=set(g.rectangle_cells(p,length,cfg['clearance'],cfg['arc_side_clearance'],False))
    envelope=gate_cells(g,gate)
    return {c for c in body if g.cell_state(c)!=0 or c in g.latest_hits} | {
        c for c in front-body if c in g.latest_hits or g.cell_state(c)==1 or (c not in envelope and g.cell_state(c)!=0)}


class Docking(BallSearch):
    DOCK_ACTIVE={'Preparing docking','Planning docking route','Turning docking','Settling docking turn',
                 'Moving docking','Settling docking leg','Recovering docking travel','Starting docking camera','Checking docking reference',
                 'Docking approach','Settling docking insertion','Finishing docking'}
    ACTIVE=BallSearch.ACTIVE|DOCK_ACTIVE

    def __init__(self,*args,dock_cfg,**kwargs):
        super().__init__(*args,**kwargs)
        if not 0.<=dock_cfg['standalone_insertion_extra']<=.04: raise ValueError('Standalone insertion extension must be between 0 and 0.04 m.')
        if not -.08<=dock_cfg.get('left_offset',0.)<=.08: raise ValueError('Docking left offset must be between -0.08 and +0.08 m.')
        if not -10.<=dock_cfg['left_bias_deg']<=10.: raise ValueError('Docking yaw bias must be between -10 and +10 degrees.')
        if not 0.<dock_cfg['visual_turn_tolerance']<=dock_cfg['visual_aim_tolerance']<=dock_cfg['visual_residual_tolerance']<=.016:
            raise ValueError('Invalid docking residual tolerance (maximum 0.016 rad).')
        if not dock_cfg['max_visual_yaw']<=dock_cfg['visual_observation_yaw']<=.14:
            raise ValueError('Invalid docking visual observation angle.')
        if not 1<=dock_cfg['visual_relax_after']<dock_cfg['max_visual_corrections']:
            raise ValueError('Invalid docking relaxation correction budget.')
        self.dock_cfg=dock_cfg; self.dock_memory=None; self.dock_test=False
        self.dock_result=None; self.dock_previous_cfg=None; self.dock_retry=None

    def receive(self,key,msg):
        previous=self.sensor_stamps.get(key); old=self.sensor_frames.get(key)
        stamp=self.stamp_key(msg); frame=(msg.header.frame_id,getattr(msg,'child_frame_id',''))
        if (old is not None and old!=frame) or (previous is not None and previous[0]-stamp[0]>1):
            self.dock_memory=None; self.dock_retry=None
        super().receive(key,msg)

    def start(self,*args):
        super().start(*args); self.dock_memory=None; self.dock_test=False; self.dock_retry=None
    def start_servo(self,*args):
        super().start_servo(*args); self.dock_memory=None; self.dock_test=False; self.dock_retry=None
    def start_deploy(self,*args):
        super().start_deploy(*args); self.dock_memory=None; self.dock_test=False; self.dock_retry=None
    def start_ball(self,*args):
        super().start_ball(*args); self.dock_memory=None; self.dock_retry=None
    def start_observe(self,settings,*args):
        super().start_observe(settings,*args); self.dock_retry=None
        if settings['motion']['manual']: self.dock_memory=None
    def start_search(self,settings,*args,**kwargs):
        super().start_search(settings,*args,**kwargs); self.dock_retry=None
        if settings['motion']['manual']: self.dock_memory=None

    def saved_dock_ready(self,p):
        return bool(self.dock_memory and ((self.step=='search' and self.phase=='Complete') or (self.step=='dock' and self.phase=='Stopped' and self.dock_result is None)) and self.search_result
                    and self.search_context_valid(p) and self.gate==self.dock_memory['gate']
                    and self.odom.header.frame_id==self.dock_memory['record']['odom_frame'])

    def retry_dock_ready(self,p):
        r=self.dock_retry
        return bool(r and self.dock_memory and self.dock_test and self.step=='dock' and self.phase=='Stopped'
                    and self.gate==self.dock_memory['gate']
                    and self.odom.header.frame_id==self.dock_memory['record']['odom_frame']
                    and distance(p,r['pose'])<=self.deploy_base['pose_change_tolerance']
                    and abs(wrap(p[2]-r['pose'][2]))<=self.deploy_base['heading_tolerance'])

    def status(self):
        r=super().status(); saved=False; retry=False
        if r['ready']:
            try:
                p=self.pose(); saved=self.saved_dock_ready(p); retry=self.retry_dock_ready(p)
            except (ValueError,AttributeError): pass
        if r['ready'] and self.dock_retry is not None and not retry:
            r['detail']='Saved retry unavailable: robot pose or odometry context changed. Detach gates and initialize HS-81 in Connection.'
        r.update(dock_ready=saved,dock_retry_ready=retry,dock_test=self.dock_test,dock_result=self.dock_result if self.step=='dock' else None)
        return r

    def map_snapshot(self):
        r=super().map_snapshot()
        if r is not None and self.step=='dock':
            r['gate']=self.gate; r['standalone_deploy']=self.dock_test
            r['ball']=None if not self.search_result else self.search_result.get('position')
        return r

    def start_docking(self,settings,ident,last_ping):
        if not isinstance(settings,dict) or set(settings)!={'manual','deployment'} or not isinstance(settings['manual'],bool):
            raise ValueError('Supply docking test choice and deployment settings.')
        now,p=self.check_start(ident,last_ping)
        if settings['manual']:
            if settings['deployment']=={}:
                if not self.retry_dock_ready(p): raise ValueError('Saved docking retry is no longer valid; initialize servo for a new test.')
                self.check_camera(); self.check_servo_owner(self.deploy_base)
                retry=self.dock_retry
                self.begin_docking(p,now,ident,retry['grid'],None,reuse_folder=False)
                self.dock_stage=retry['stage']; self.dock_retry=None
                return
            # Reuse the entire verified deployment sequence, not a second implementation.
            # Reject an exploration context: standalone must not move relative to a real user.
            if self.reusable_exploration(p): raise ValueError('Standalone docking needs a fresh manually initialized setup; initialize detached servo first.')
            self.start_deploy(settings['deployment'],ident,last_ping)
            self.dock_test=True; self.dock_result=None
            return
        if not self.saved_dock_ready(p): raise ValueError('No valid saved deployment and successful ball search in this session.')
        self.check_camera(); self.check_servo_owner(self.deploy_base)
        self.dock_test=False
        self.begin_docking(p,now,ident,self.search_context['grid'],self.search_context['user'],reuse_folder=False)

    def finish(self,phase,detail):
        if self.step=='deploy' and phase=='Complete' and self.calibration is not None:
            self.dock_memory=dict(record=copy.deepcopy(self.calibration),gate=copy.deepcopy(self.gate),
                                  open_angle=self.dcfg['servo_open'])
            if self.dock_test:
                # The original guard must close before a new one can take ownership.
                p=self.last_pose; grid=self.grid
                super().finish(phase,detail)
                self.begin_docking(p,time.monotonic(),self.command_id,grid,None,reuse_folder=True)
                return
        if self.step=='dock':
            self.close_hardware()
            self.dock_retry=None
            if phase!='Complete':
                # Only a standalone stop before approach may reuse the gate reference.
                # Never retry automatically after any forward insertion attempt.
                if (self.dock_test and self.dock_memory and self.grid is not None
                        and self.phase in self.DOCK_ACTIVE-{'Docking approach','Settling docking insertion','Finishing docking'}
                        and not self.dock_servo_started and self.fresh(time.monotonic())):
                    try:
                        p=self.pose()
                        if (self.odom.header.frame_id==self.dock_memory['record']['odom_frame']
                                and distance(p,self.last_pose)<=self.deploy_base['pose_change_tolerance']
                                and abs(wrap(p[2]-self.last_pose[2]))<=self.deploy_base['heading_tolerance']):
                            stage='return' if self.dock_stage=='return' or distance(p,self.dock_ref)>self.dock_cfg['position_tolerance']*1.5 else 'side'
                            self.dock_retry=dict(grid=self.grid,pose=p,stage=stage)
                    except (ValueError,AttributeError): pass
                if self.dock_retry is None:
                    self.dock_memory=None
                    detail+=' Inspect gates and adapter; detach gates and initialize HS-81 in Connection before a new test. No automatic contact retry.'
                else:
                    detail+=' Reference retained. If gates and robot were not moved manually, confirm and restart Standalone docking.'
            super().finish(phase,detail)
            self.dock_route=[]; self.dock_candidates=None; self.dock_side_wait=None; self.dock_side_scan=None
            self.dock_frames=[]; self.dock_seq=None; self.dock_visual_pose=None
            if self.dock_previous_cfg is not None:
                self.cfg=self.dock_previous_cfg; self.dock_previous_cfg=None
            return
        if phase!='Complete' and self.step=='deploy': self.dock_memory=None
        super().finish(phase,detail)

    def begin_docking(self,p,now,ident,old_grid,user,reuse_folder,*,retrieval_profile=None,mission_radius=None):
        extra=self.dock_cfg['standalone_insertion_extra'] if self.dock_test else 0.
        slow=self.dock_cfg['slow_approach_distance']
        if not 0.<=extra<=.04: raise ValueError('Standalone insertion extension must be between 0 and 0.04 m.')
        if retrieval_profile is not None:
            extra,slow=retrieval_profile
            if (not self.dock_test and user is None) or not .03<=extra<=.05 or not self.dock_cfg['servo_start_remaining']<=slow<=.08:
                raise ValueError('Invalid retrieval docking profile.')
        self.dock_slow_distance=slow
        folder=Path.home()/'.cache'/'ballmate'/'deployment'/ident
        if not reuse_folder: folder.mkdir(mode=0o700,parents=True,exist_ok=False)
        self.dock_previous_cfg=self.cfg
        self.cfg={**self.cfg,'front_extent':self.deploy_base['bare_front'],'radius':mission_radius if mission_radius is not None else max(self.cfg['radius'],old_grid.cfg['radius'],self.search_base['radius']),
                  'speed':self.dock_cfg['travel_speed'],'turn_speed':self.dock_cfg['turn_speed']}
        self.grid=LocalGrid(self.cfg,old_grid.user); self.grid.cells=dict(old_grid.cells)
        self.gate=copy.deepcopy(self.dock_memory['gate']); self.user=user
        # Gate cells may have been synthetically marked during observation/search.
        # Require fresh real scans to re-establish their occupancy; no invented free cells.
        for c in gate_cells(self.grid,self.gate): self.grid.cells.pop(c,None)
        self.dcfg={**self.deploy_base,'camera_mode':'funnel',
                   'docking_partial_reference_radius':self.dock_memory['record']['funnel']['radius'],
                   'docking_reference_hue':self.dock_memory['record']['funnel']['hsv_median'][0],
                   'docking_hue_tolerance':self.dock_cfg['hue_tolerance']}
        self.camera_dir=str(folder); self.camera_live=False; self.camera_proc=None; self.frame=None
        self.step='dock'; self.command_id=ident; self.cancel_ack=None
        self.dock_result=dict(test=self.dock_test,reference=self.dock_memory['record']['reference_robot_pose'],
                              insertion_target=self.dock_memory['record']['push_end_pose'],visual=None,progress=0.,mechanical_verified=False,
                              servo_angle=self.dock_memory['open_angle'])
        self.dock_origin=p; self.dock_ref=tuple(self.dock_result['reference']); self.dock_end=tuple(self.dock_result['insertion_target'])
        # Translate both targets, not the saved calibration. Keep the same narrow corridor.
        offset=self.dock_cfg.get('left_offset',0.)
        self.dock_reference_depth=distance(self.dock_ref,self.dock_end)
        self.dock_ref=shift_left(self.dock_ref,offset)
        self.dock_end=shift_left(arc(self.dock_end,extra,0.),offset)
        self.dock_result['left_offset']=offset
        self.dock_result['approach_reference']=list(self.dock_ref)
        self.dock_result['insertion_extra']=extra
        self.dock_result['slow_approach_distance']=slow
        self.dock_result['insertion_target']=list(self.dock_end)
        self.dock_result['placement_target']=copy.deepcopy(self.dock_memory['record']['push_end_pose'])
        self.dock_route=[]; self.dock_candidates=None; self.dock_stage='side' if self.dock_test else 'return'
        self.dock_target=None; self.dock_turn_next=None; self.dock_turn_count=0
        self.dock_side_wait=None; self.dock_side_scan=None
        self.dock_frames=[]; self.dock_seq=None; self.dock_visual_pose=None; self.dock_corrections=0; self.dock_confirmations=0; self.dock_confirm_target=None; self.dock_last_correction=None; self.dock_servo_started=False
        self.dock_progress_at=now; self.dock_progress=0.; self.dock_move_start=None
        self.dock_return_replans=0; self.dock_recovery_scan=None
        self.dock_servo_begin=None; self.dock_servo_fraction=0.
        self.ball_camera_retry=False; self.ball_camera_stopping=False
        self.last_map_snapshot=None; self.map_stamp=self.stamp_key(self.scan); self.map_received=0.; self.scan_buffer.clear(); self.bad_scan=False
        self.blocked_cells=set(); self.last_pose=p; self.started=now; self.last_control=0.
        self.guard_name='ballmate_velocity_guard_'+uuid.uuid4().hex; self.graph_clear_since=None
        self.waiting_since=None; self.clearance_wait_since=None; self.clearance_clear_count=0; self.clearance_last_scan=None
        self.goal=None; self.change('Preparing docking','Waiting for previous processes and fresh map.',now)

    def spawn_guard(self):
        if self.step!='dock': return super().spawn_guard()
        self.guard=subprocess.Popen([sys.executable,'-u','-c',self.guard_source,json.dumps({**self.cfg,
            'guard_name':self.guard_name,'allow_right_turn':True})],stdin=subprocess.PIPE,stdout=sys.stderr,
            stderr=sys.stderr,start_new_session=True,pass_fds=() if self.lock_fd is None else (self.lock_fd,))
        os.set_blocking(self.guard.stdin.fileno(),False)

    def _tick(self,now,last_ping):
        if self.step!='dock': return super()._tick(now,last_ping)
        if now-last_ping>self.cfg['link_timeout']: raise RuntimeError('SSH heartbeat lost during docking.')
        if now-self.started>self.dock_cfg['timeout']: raise RuntimeError('Docking timed out.')
        self.tick_docking(now)

    def wait_dock(self,now,reason):
        self.obs_wait(now,reason)

    def set_turn(self,target,next_phase,now,tolerance=None):
        self.dock_target=wrap(target); self.dock_turn_next=next_phase; self.dock_turn_count=0
        self.dock_turn_tolerance=self.dock_cfg['angle_tolerance'] if tolerance is None else tolerance
        self.dock_progress_at=now; self.dock_turn_last=self.last_pose[2]
        self.change('Turning docking','Turning toward docking waypoint.',now)

    def final_reference_leg(self):
        return self.dock_stage=='return' and len(self.dock_route)==1

    def leg_tolerance(self):
        return self.dock_cfg['reference_position_tolerance'] if self.final_reference_leg() else self.dock_cfg['position_tolerance']

    def start_leg(self,p,now):
        q=self.dock_route[0]; self.goal=list(q)
        if distance(p,q)<=self.leg_tolerance():
            self.change('Settling docking leg','Waypoint reached.',now); return
        self.set_turn(math.atan2(q[1]-p[1],q[0]-p[0]),'Moving docking',now,
                      self.dock_cfg['reference_angle_tolerance'] if self.final_reference_leg() else None)

    def plan_dock(self,p,now,g):
        if self.dock_stage=='side':
            if self.dock_side_wait is not None and now-self.dock_side_wait>=self.cfg['sensor_recovery_timeout']:
                raise RuntimeError('No safe test departure: all 48 direction/distance combinations blocked or unknown.')
            if self.dock_candidates is None:
                # Prefer the original side directions, then try shorter moves.
                headings=(90,-90,120,-120,60,-60,150,-150,30,-30,180,0)
                self.dock_candidates=[(p[0]+r*math.cos(h),p[1]+r*math.sin(h),h)
                    for scale in (1.,.8,.6,.4) for r in (self.dock_cfg['side_distance']*scale,)
                    for deg in headings for h in (self.dock_ref[2]+math.radians(deg),)]
            if self.dock_candidates:
                q=self.dock_candidates.pop(0)
                if (turn_clear(g,p,False) and turn_clear(g,q,False) and turn_clear(g,self.dock_ref,False)
                        and leg_clear(g,p,q,False) and leg_clear(g,q,self.dock_ref,False)):
                    self.dock_side_wait=None; self.waiting_since=None
                    self.dock_route=[q[:2]]; self.start_leg(p,now)
                return
            # A fresh scan may resolve unknown cells. Keep zero velocity while retrying.
            if self.dock_side_wait is None:
                self.dock_side_wait=now; self.dock_side_scan=self.map_received
            self.detail='No safe test departure yet; waiting for fresh LiDAR map.'
            if self.map_received>self.dock_side_scan:
                self.dock_candidates=None; self.dock_side_scan=self.map_received
            return
        if self.dock_candidates is None:
            route=route_to(g,p,self.dock_ref,not self.dock_test)
            if route is None: raise RuntimeError('Saved reference or current position has insufficient turning clearance.')
            if len(route)==1 and len(route[0])==2 and isinstance(route[0][0],(int,float)):
                self.dock_route=route; self.start_leg(p,now); return
            self.dock_candidates=route
        if self.dock_candidates:
            _,q=self.dock_candidates.pop(0)
            if turn_clear(g,q,not self.dock_test) and leg_clear(g,p,q,not self.dock_test) and leg_clear(g,q,self.dock_ref,not self.dock_test):
                self.dock_route=[q[:2],self.dock_ref[:2]]; self.start_leg(p,now)
            return
        raise RuntimeError('No confirmed direct or one-waypoint return route. No blind movement.')

    def recover_dock_travel(self,now,reason):
        # Only bare-robot return navigation may be retried, never insertion.
        self.send(0.,0.)
        if self.dock_stage!='return' or self.dock_servo_started or self.dock_return_replans>=2:
            raise RuntimeError(reason+'; return recovery unavailable or exhausted.')
        self.dock_return_replans+=1
        self.dock_recovery_scan=self.map_received
        self.dock_route=[]; self.dock_candidates=None; self.goal=None
        self.waiting_since=None
        self.dock_result['return_replans']=self.dock_return_replans
        self.dock_result['return_recovery_reason']=reason
        self.change('Recovering docking travel',f'{reason}; stopping before return replan {self.dock_return_replans}/2.',now)

    def tick_docking(self,now):
        c=self.dock_cfg; preparing=self.phase=='Preparing docking'
        if self.phase=='Finishing docking':
            self.send(0.,0.)
            if self.hardware_idle(): self.finish('Complete','Docking movement completed; gates left open. Verify mechanical engagement manually.')
            return
        if preparing and self.guard is not None:
            # Previous deployment guard has closed stdin and is publishing its stop burst.
            if getattr(self.guard.stdin,'closed',False):
                if self.guard.poll() is None: return
                if self.guard.poll()!=0: raise RuntimeError('Previous velocity guard did not exit cleanly.')
                self.guard=None; self.emergency_started=False
        if not preparing:
            if self.guard is None or self.guard.poll() is not None: raise RuntimeError('Velocity guard stopped during docking.')
            if not self.own_velocity_publisher(self.velocity_publishers()) or self.node.count_subscribers(self.cfg['cmd_topic'])<1:
                raise RuntimeError('Velocity interface changed during docking.')
        if not self.fresh(now):
            if preparing and self.guard is None: return
            if self.phase=='Docking approach' and self.dock_servo_started: raise RuntimeError('Sensors lost during insertion.')
            self.wait_dock(now,'LiDAR or odometry stale'); return
        p=self.pose()
        if distance(p,self.last_pose)>self.cfg['path_tolerance'] or abs(wrap(p[2]-self.last_pose[2]))>.25: raise RuntimeError('Unexpected odometry jump during docking.')
        self.last_pose=p; self.update_map()
        if self.bad_scan or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
            if preparing and self.guard is None: return
            if self.phase=='Docking approach' and self.dock_servo_started: raise RuntimeError('Map lost during insertion.')
            self.wait_dock(now,'Fresh transformed map unavailable'); return
        if preparing:
            if now-self.started>self.cfg['startup_timeout']: raise RuntimeError('Docking startup timed out.')
            if distance(p,self.dock_origin)>c['position_tolerance'] or abs(wrap(p[2]-self.dock_origin[2]))>.10: raise RuntimeError('Robot moved before docking started.')
            infos=self.velocity_publishers()
            if self.guard is None:
                if infos: self.graph_clear_since=None; return
                if self.graph_clear_since is None: self.graph_clear_since=now; return
                if now-self.graph_clear_since<self.cfg['publisher_settle_time']: return
                self.spawn_guard(); return
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1: return
            self.send(0.,0.); self.change('Planning docking route','Choosing checked side or return route.',now); return
        has_user=not self.dock_test
        g=route_grid(self.grid,self.gate) if self.phase in ('Planning docking route','Turning docking','Moving docking') else None
        if self.phase=='Recovering docking travel':
            self.send(0.,0.)
            if now-self.phase_since>self.cfg['sensor_recovery_timeout']:
                raise RuntimeError('Docking return recovery: no fresh stationary pose.')
            if not self.still(now) or self.map_received<=self.dock_recovery_scan: return
            self.waiting_since=None
            self.change('Planning docking route','Stopped; replanning return from measured pose.',now); return
        if self.phase=='Planning docking route':
            self.send(0.,0.); self.plan_dock(p,now,g); return
        if self.phase=='Turning docking':
            if not turn_clear(g,p,has_user) or not g.observed_direction(p[2],True): self.wait_dock(now,'Docking turn clearance unavailable'); return
            self.waiting_since=None; err=wrap(self.dock_target-p[2])
            if abs(err)<=self.dock_turn_tolerance:
                self.send(0.,0.); self.change('Settling docking turn','Waiting for actual stopped heading.',now); return
            fine=self.dock_turn_tolerance<c['angle_tolerance']
            if abs(wrap(p[2]-self.dock_turn_last))>(.001 if fine else .004): self.dock_progress_at=now; self.dock_turn_last=p[2]
            if now-self.dock_progress_at>self.cfg['progress_timeout']: raise RuntimeError('No measured docking rotation.')
            lo=c['visual_min_turn_speed'] if fine else c['min_turn_speed']
            hi=c['visual_max_turn_speed'] if fine and abs(err)<=.075 else c['turn_speed']
            gain=1.2 if self.dock_turn_next=='Checking docking reference' else .8
            self.send(0.,math.copysign(min(hi,max(lo,abs(err)*gain)),err)); return
        if self.phase=='Settling docking turn':
            self.send(0.,0.)
            if not self.still(now): return
            # A visual correction is followed by fresh camera feedback. Do not
            # hunt for the motor target again when already within the aim band.
            settle_tolerance=(c['visual_aim_tolerance'] if self.dock_turn_next=='Checking docking reference' else self.dock_turn_tolerance)
            if abs(wrap(self.dock_target-p[2]))>settle_tolerance:
                self.dock_turn_count+=1
                if self.dock_turn_count>2: raise RuntimeError('Docking turn did not settle at target.')
                self.dock_progress_at=now; self.dock_turn_last=p[2]; self.change('Turning docking','Correcting settled heading.',now); return
            if self.dock_turn_next=='Moving docking':
                self.dock_move_start=p; self.dock_progress_at=now; self.dock_progress=0.
            self.change(self.dock_turn_next,'Turn settled; rechecking funnel.' if self.dock_turn_next=='Checking docking reference' else 'Heading confirmed.',now); return
        if self.phase=='Moving docking':
            q=self.dock_route[0]; remaining=distance(p,q); progress,lateral,heading=projected_progress(self.dock_move_start,p,1)
            along=distance(self.dock_move_start,q)-progress
            if remaining<=self.leg_tolerance():
                self.send(0.,0.); self.change('Settling docking leg','Waiting for wheels to stop.',now); return
            if along<0 or abs(lateral)>c['position_tolerance'] or abs(heading)>.10:
                self.recover_dock_travel(now,f'Docking travel drift: remaining {remaining:.3f} m, along {along:+.3f} m, lateral {lateral:+.3f} m, heading {math.degrees(heading):+.2f} deg'); return
            v=min(c['travel_speed'],max(.015,remaining*.8)); look=min(remaining,max(v*self.cfg['lookahead_time'],.05))
            end=arc(p,look,0.)
            if not g.observed_direction(p[2]) or not leg_clear(g,p,end,has_user): self.wait_dock(now,'Docking travel corridor blocked'); self.dock_progress_at=now; return
            self.waiting_since=None
            if progress>self.dock_progress+.002: self.dock_progress=progress; self.dock_progress_at=now
            if now-self.dock_progress_at>self.cfg['progress_timeout']: raise RuntimeError('No measured docking travel.')
            self.send(v,0.); return
        if self.phase=='Settling docking leg':
            self.send(0.,0.)
            if not self.still(now): return
            if distance(p,self.dock_route[0])>self.leg_tolerance()*1.5:
                self.recover_dock_travel(now,f'Docking waypoint overshot: remaining {distance(p,self.dock_route[0]):.3f} m'); return
            self.dock_route.pop(0)
            if self.dock_route: self.start_leg(p,now); return
            if self.dock_stage=='side':
                self.dock_stage='return'; self.dock_candidates=None; self.change('Planning docking route','Side test complete; returning to saved reference.',now); return
            self.set_turn(self.dock_ref[2],'Starting docking camera',now,c['reference_angle_tolerance']); return
        if self.phase=='Starting docking camera':
            self.send(0.,0.)
            if self.camera_proc is None:
                # Same test id as deployment: remove old video before starting a new worker.
                if self.node.count_publishers(self.dcfg['camera_topic']) or self.node.count_publishers('/image_raw'):
                    if now-self.phase_since>self.dcfg['camera_startup_timeout']: raise RuntimeError('Previous camera publishers did not stop.')
                    return
                for name in ('frame.bin','camera_status.json'): (Path(self.camera_dir)/name).unlink(missing_ok=True)
            frame=self.starting_tracking_camera(now)
            if frame is None: return
            self.dock_frames=[]; self.dock_seq=None; self.dock_visual_pose=None; self.change('Checking docking reference','Estimating direction from stationary funnel and saved pose.',now); return
        if self.phase=='Checking docking reference':
            if self.camera_proc is None or self.camera_proc.poll() is not None: raise RuntimeError('Docking camera stopped: '+self.camera_diagnostic())
            frame=self.read_frame(now)
            self.send(0.,0.)
            if now-self.phase_since>c['reference_timeout']: raise RuntimeError('Funnel direction not confirmed; no insertion attempted. '+self.detail)
            if distance(p,self.dock_ref)>c['reference_position_tolerance']*1.5: raise RuntimeError('Robot is not at the saved docking reference.')
            if not self.still(now) or frame is None:
                self.dock_frames=[]; self.dock_visual_pose=None; self.dock_confirmations=0; self.dock_confirm_target=None; return
            if self.dock_visual_pose is None: self.dock_visual_pose=p
            if distance(p,self.dock_visual_pose)>.003 or abs(wrap(p[2]-self.dock_visual_pose[2]))>c['visual_turn_tolerance']:
                self.dock_frames=[]; self.dock_visual_pose=p; self.dock_confirmations=0; self.dock_confirm_target=None; return
            m=frame[0]
            if m['received']<self.phase_since+self.dcfg['camera_header_max_age']+.1 or m['seq']==self.dock_seq: return
            self.dock_seq=m['seq']; self.dock_frames=(self.dock_frames+[m])[-c['reference_frames']:]
            result=visual_match(self.dock_frames,self.dock_memory['record']['funnel'],c)
            if result is None:
                if len(self.dock_frames)>=c['reference_frames']:
                    self.dock_confirmations=0; self.dock_confirm_target=None
                return
            self.dock_result['visual']=result
            if result['partial_hits']: self.detail='Using reconstructed funnel center from a clipped side arc.'
            result['direction_confirmed']=False
            fx=self.dcfg['camera_width']/2/math.tan(math.radians(self.search_base['camera_fov_deg']/2))
            # A parallel camera translation changes the expected pixel center.
            # Compare against that shifted reference, not the old center.
            expected_dx=fx*self.dock_result['left_offset']/max(.15,self.dock_reference_depth)
            result['expected_shift_px']=expected_dx
            result['adjusted_dx']=result['dx']-expected_dx
            result['expected_x']=self.dock_memory['record']['funnel']['x']+expected_dx
            target=visual_heading(p,self.dock_end,self.dock_ref,{**result,'dx':result['adjusted_dx']},fx,c)
            if target is None:
                self.dock_confirmations=0; self.dock_confirm_target=None
                self.detail=(f'Funnel rejected: radius ratio {result["radius_ratio"]:.2f}, hue difference {result["hue_delta"]:.1f}, '
                             f'center {result["x"]:.1f}, expected {result["expected_x"]:.1f} px; '
                             f'pixel error {result["adjusted_dx"]:.1f} after offset ({math.degrees(math.atan2(result["adjusted_dx"],fx)):+.2f} deg); saved corridor or appearance mismatch.'); return
            length,lateral,heading=projected_progress(p,self.dock_end,1)
            aligned=(.15<=length<=self.deploy_base['reverse_distance']+.08+self.dock_result['insertion_extra'] and
                     abs(lateral)<=c['insertion_lateral'] and abs(heading)<=c['insertion_heading'])
            # Y is diagnostic; radius uses a broad identity check, not an exact match.
            error=wrap(target-p[2])
            result.update(target_heading_deg=math.degrees(target),heading_error_deg=math.degrees(error),
                          correction_count=self.dock_corrections,confirmation_windows=self.dock_confirmations,
                          reference_error_m=distance(p,self.dock_ref))
            # Keep precise motor turns and target stability. Relax only the final
            # residual gate after several attempts, not the insertion corridor.
            tolerance=(c['visual_residual_tolerance'] if self.dock_corrections>=c['visual_relax_after']
                       else c['visual_aim_tolerance'])
            result['accepted_tolerance_deg']=math.degrees(tolerance)
            result['relaxed_residual']=abs(error)>c['visual_aim_tolerance'] and abs(error)<=tolerance
            if abs(error)>tolerance:
                self.dock_confirmations=0; self.dock_confirm_target=None
                if self.dock_corrections>=c['max_visual_corrections']:
                    raise RuntimeError(f'Docking aim did not converge: residual {math.degrees(error):.2f} deg (limit {math.degrees(tolerance):.2f} deg); no insertion.')
                # If feedback reverses sign, use a half step to avoid oscillation.
                # Acceptance still uses the full measured residual, not the half step.
                reversal=self.dock_last_correction is not None and error*self.dock_last_correction<0.
                step=error*.5 if reversal else error
                self.dock_last_correction=error
                self.dock_corrections+=1; self.dock_frames=[]; self.dock_seq=None; self.dock_visual_pose=None
                result.update(correction_count=self.dock_corrections,confirmation_windows=0,
                              commanded_correction_deg=math.degrees(step),damped_correction=reversal)
                self.set_turn(wrap(p[2]+step),'Checking docking reference',now,c['visual_turn_tolerance'])
                self.detail=f'Aim correction {self.dock_corrections}/{c["max_visual_corrections"]}: {math.degrees(step):+.2f} deg'+(' (damped reversal).' if reversal else '.')
                return
            # Require independent stationary frame windows before committing to insertion.
            if self.dock_confirm_target is None or abs(wrap(target-self.dock_confirm_target))>c['visual_aim_tolerance']:
                self.dock_confirmations=1; self.dock_confirm_target=target
            else:
                self.dock_confirmations+=1
            result['confirmation_windows']=self.dock_confirmations
            self.dock_frames=[]
            if self.dock_confirmations<c['visual_confirm_windows']:
                self.detail=f'Fine aim: {self.dock_confirmations}/{c["visual_confirm_windows"]} stable windows; residual {math.degrees(error):.2f} deg (limit {math.degrees(tolerance):.2f} deg).'; return
            if not aligned:
                raise RuntimeError('Funnel direction found but saved insertion corridor is not aligned; no insertion.')
            result['direction_confirmed']=True; result['approach_heading']=p[2]; result['left_bias_deg']=c['left_bias_deg']
            self.dock_move_start=p; self.dock_length=length; self.dock_progress=0.; self.dock_progress_at=now
            # Vision is finished before the servo starts; the funnel may leave the image.
            self.close_hardware(); self.frame=None
            self.change('Docking approach','Direction confirmed; camera off, approaching saved pose using odometry and LiDAR.',now); return
        if self.phase=='Docking approach':
            progress,lateral,heading=projected_progress(self.dock_move_start,p,1); remain=self.dock_length-progress
            self.dock_result['progress']=round(max(0.,progress),3)
            if abs(lateral)>c['insertion_lateral'] or abs(heading)>c['insertion_heading'] or progress<-.01: raise RuntimeError('Insertion drift exceeded limits.')
            if remain<=c['insertion_tolerance']:
                self.send(0.,0.); self.change('Settling docking insertion','Waiting for wheels and servo to finish.',now); return
            end=arc(p,max(0.,remain),0.)
            if not self.grid.inside(end) or (has_user and any(self.grid.person_gap(q)<self.grid.person_required+pad for q,pad in self.grid.arc_samples(p,max(0.,remain),0.))): raise RuntimeError('Insertion would violate saved user separation.')
            # Preserve raw LiDAR occupancy and unknown cells even at the gate.
            look=min(remain,max(.04,c['insert_speed']*self.cfg['lookahead_time']))
            self.blocked_cells=insertion_blocked(self.grid,p,look,self.gate,self.cfg)
            if self.blocked_cells or not self.grid.observed_direction(p[2]):
                if self.dock_servo_started: raise RuntimeError('Insertion corridor blocked; servo detached.')
                self.wait_dock(now,'Insertion corridor occupied or unknown'); self.dock_progress_at=now; return
            self.waiting_since=None
            if progress>self.dock_progress+.001: self.dock_progress=progress; self.dock_progress_at=now
            if now-self.dock_progress_at>self.cfg['progress_timeout']: raise RuntimeError('No measured insertion movement; possible obstruction.')
            if remain<=c['servo_start_remaining'] and not self.dock_servo_started:
                target=self.dock_memory['open_angle']-c['servo_extra_open']
                if not self.deploy_base['servo_min']<=target<=self.deploy_base['servo_max']: raise RuntimeError('Docking servo angle outside limits.')
                self.check_servo_owner(self.deploy_base)
                self.dcfg={**self.dcfg,'servo_closed':self.dock_memory['open_angle'],'servo_open':target,'servo_progress_ramp':True}
                self.dock_servo_begin=progress
                self.launch_servo(); self.dock_servo_started=True; self.dock_result['servo_angle']=target
            if self.dock_servo_started:
                span=max(.001,self.dock_length-self.dock_servo_begin-c['insertion_tolerance'])
                self.dock_servo_fraction=max(self.dock_servo_fraction,min(1.,(progress-self.dock_servo_begin)/span))
                self.dock_result['servo_ramp_progress']=round(self.dock_servo_fraction,3)
                self.dock_servo_tick(now)
                self.detail='Slow insertion: advancing and opening servo in distance-linked steps.'
            elif remain<=self.dock_slow_distance:
                self.detail='Slow insertion: approaching with servo unchanged.'
            v=min(c['insert_speed'] if remain<=self.dock_slow_distance else c['approach_speed'],max(.01,remain*.8))
            self.send(v,0.); return
        if self.phase=='Settling docking insertion':
            self.send(0.,0.)
            if not self.dock_servo_started: raise RuntimeError('Insertion ended before the opening assist was commanded.')
            self.dock_servo_fraction=1.; self.dock_result['servo_ramp_progress']=1.
            if not self.dock_servo_tick(now) or not self.still(now): return
            if distance(p,self.dock_end)>c['position_tolerance']*1.5: raise RuntimeError('Final pose differs from planned insertion pose.')
            self.dock_result['pose']=list(p); self.dock_result['movement_complete']=True
            along,lateral,heading=projected_progress(self.dock_end,p,1)
            self.dock_result['final_error']=dict(along_m=along,lateral_m=lateral,heading_deg=math.degrees(heading))
            self.dock_result['ball']=copy.deepcopy(self.search_result) if not self.dock_test else None
            (Path(self.camera_dir)/'docking.json').write_text(json.dumps(self.dock_result,indent=2,allow_nan=False))
            self.close_hardware(); self.change('Finishing docking','Finishing docking; gates remain open.',now); return

    def dock_servo_tick(self,now):
        code=self.servo_proc.poll()
        if code is not None:
            if code!=0: raise RuntimeError('Docking opening assist failed; inspect linkage.')
            return True
        os.write(self.servo_proc.stdin.fileno(),(f'{now} {self.dock_servo_fraction}\n').encode()); return False
