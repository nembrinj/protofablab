"""Independent floor test: reuse deployment, search and docking, then collect."""
import copy
import json
import math
import os
import subprocess
import sys
import time
import uuid
from pathlib import Path
from docking import Docking, turn_clear, leg_clear
from exploration import LocalGrid, distance, wrap, arc, validated_settings
from ball_search import confirmed_ball, estimate_ball, validate_search
from observation import validate_observation
from ball_vision import number, validate_profile
from deployment import projected_progress, validate_deployment, validate_servo_open


def capture_heading(p, ball, left):
    """Aim so that the laterally displaced gate center, not the axle, meets the ball."""
    r=distance(p,ball)
    if r<=abs(left): raise ValueError('Ball too close for a reliable alignment.')
    return wrap(math.atan2(ball[1]-p[1],ball[0]-p[0])-math.asin(left/r))


def capture_pose(ball, heading, forward, left):
    c,s=math.cos(heading),math.sin(heading)
    return (ball[0]-forward*c+left*s,ball[1]-forward*s-left*c,heading)


def pickup_view_pose(p, ball, standoff, camera):
    """One straight advance to a camera-centred view of the saved world ball.

    The gate aim offset is deliberately NOT used at this stage.  If already
    within the requested viewing distance, do not back up or turn to scan.
    """
    yaw=math.radians(camera['camera_yaw_deg'])
    forward=camera['camera_forward_offset']+standoff*math.cos(yaw)
    left=camera['camera_left_offset']+standoff*math.sin(yaw)
    if forward<=0:
        raise ValueError('Invalid pickup camera viewing geometry.')
    if distance(p,ball)<=math.hypot(forward,left):
        return tuple(p)
    h=capture_heading(p,ball,left)
    return capture_pose(ball,h,forward,left)


def shifted_grid(old, cfg, pose):
    # Rebase by whole cells; never convert an unknown or occupied cell to free.
    i,j=old.cell((pose[0]+.25*math.cos(pose[2]),pose[1]+.25*math.sin(pose[2])))
    origin=(old.user[0]+i*old.res,old.user[1]+j*old.res)
    g=LocalGrid(cfg,origin)
    g.cells={(x-i,y-j):v for (x,y),v in old.cells.items()}
    return g


def loaded_turn_blocked(grid, pose, target):
    """Check only the commanded swept sector, with conservative cell padding."""
    blocked=grid.turn_blocked(pose)
    if not blocked: return set()
    delta=wrap(target-pose[2])
    # Include both ends of the sector plus a conservative command-lease allowance.
    sign=1. if delta>=0 else -1.
    extra=grid.cfg['turn_speed']*grid.cfg['velocity_lease']
    start=pose[2]-sign*extra
    delta+=sign*2*extra
    n=max(1,math.ceil(abs(delta)/math.radians(5)))
    margin=grid.cfg['clearance']
    radius=math.hypot(max(grid.cfg['front_extent'],grid.cfg['rear_extent'])+margin,
                      grid.cfg['half_width']+margin)
    # Bound the motion of any padded corner between sampled headings.
    pad=radius*abs(delta)/(2*n)
    swept=set()
    for i in range(n+1):
        q=(*pose[:2],wrap(start+delta*i/n))
        swept.update(blocked.intersection(grid.rectangle_cells(q,0.,margin+pad,margin+pad,True,rear_margin=margin+pad)))
        if swept==blocked: break
    return swept


def delivery_leg_clear(grid, p, q, gap):
    """Use a smaller person gap only for the checked final straight leg."""
    previous=grid.person_required
    try:
        grid.person_required=gap
        return grid.safe(q) and leg_clear(grid,p,q,True)
    finally:
        grid.person_required=previous


def delivery_pose(grid, p, gap=None):
    """Return near the saved user, never to the user's coordinates or the initial close pose."""
    user=grid.user
    r=grid.body_radius+grid.person_required+.05 if gap is None else max(grid.cfg['front_extent'],grid.cfg['rear_extent'])+gap+.02
    bearing=math.atan2(p[1]-user[1],p[0]-user[0])
    for extra in (0.,.10,.20):
        for offset in (0,30,-30,60,-60,90,-90):
            a=bearing+math.radians(offset)
            q=(user[0]+(r+extra)*math.cos(a),user[1]+(r+extra)*math.sin(a),wrap(a+math.pi))
            h=math.atan2(q[1]-p[1],q[0]-p[0])
            q=(*q[:2],h)
            if (not loaded_turn_blocked(grid,p,h) and distance(p,user)>=grid.body_radius+grid.person_required
                    and delivery_leg_clear(grid,p,q,grid.person_required if gap is None else gap)):
                # Never perform another in-place turn after the closer approach.
                return q
    raise RuntimeError('No safe delivery pose near the saved user; robot stopped with ball retained.')


def loaded_reverse_clear(grid, p, length):
    """Check a backward swept footprint without flipping the asymmetric gates."""
    n=max(1,math.ceil(length/(grid.res/2)))
    pad=length/(2*n)
    for i in range(n+1):
        q=arc(p,-length*i/n,0.)
        if (distance(q,grid.user)+pad>grid.cfg['radius']-grid.cfg['boundary_margin']
                or (grid.has_user and grid.person_gap(q)<grid.person_required+pad)
                or any(grid.cell_state(k)!=0 or k in grid.latest_hits
                       for k in grid.footprint_cells(q,sweep=pad))):
            return False
    return grid.observed_direction(wrap(p[2]+math.pi))


class Retrieval(Docking):
    # One stationary camera window, one frozen capture target, one final turn.
    BACKOFF_DISTANCE=.02
    BACKOFF_SPEED=.015
    RETRIEVAL_ACTIVE={'Retrieval transition','Preparing retrieval','Turning with gates','Settling gate turn',
                      'Moving with gates','Settling gate travel','Preparing gate backoff','Backing off with gates','Settling gate backoff','Checking ball for pickup',
                      'Stopping pickup camera','Checking pickup corridor','Partially closing gates','Closing gates for travel','Opening pickup gates','Closing capture gates','Finishing retrieval'}
    ACTIVE=Docking.ACTIVE|RETRIEVAL_ACTIVE

    def __init__(self,*args,retrieval_cfg,**kwargs):
        super().__init__(*args,**kwargs)
        self.rc=retrieval_cfg; self.retrieval_stage=None; self.retrieval_data=None; self.retrieval_previous_cfg=None; self.full_terminal=None

    def clear_retrieval(self):
        if self.retrieval_data and self.retrieval_data.get('full'):
            self.full_terminal='done' if self.retrieval_stage=='done' else 'stopped'
        self.retrieval_stage=None; self.retrieval_data=None

    # A different operator-selected operation invalidates the test context.
    def start(self,*a): super().start(*a); self.clear_retrieval()
    def start_servo(self,*a): super().start_servo(*a); self.clear_retrieval()
    def start_deploy(self,*a): super().start_deploy(*a); self.clear_retrieval()
    def start_ball(self,*a): super().start_ball(*a); self.clear_retrieval()
    def start_observe(self,*a): super().start_observe(*a); self.clear_retrieval()
    def start_search(self,*a): super().start_search(*a); self.clear_retrieval()
    def start_docking(self,*a): super().start_docking(*a); self.clear_retrieval()

    def receive(self,key,msg):
        old=self.sensor_frames.get(key); previous=self.sensor_stamps.get(key)
        stamp=self.stamp_key(msg); frame=(msg.header.frame_id,getattr(msg,'child_frame_id',''))
        changed=(old is not None and old!=frame) or (previous is not None and previous[0]-stamp[0]>1)
        super().receive(key,msg)
        if changed and self.retrieval_stage:
            if self.phase in self.ACTIVE: self.finish('Stopped','Sensor frame or clock changed during retrieval.')
            else: self.clear_retrieval()

    def retrieval_valid(self,stage,p):
        d=self.retrieval_data
        return bool(self.retrieval_stage==stage and d and self.phase=='Complete' and self.grid is not None
                    and (not d.get('full') or (self.grid.has_user and tuple(self.grid.user)==tuple(d['user'])))
                    and self.odom.header.frame_id==d['frame'] and distance(p,d['pose'])<=self.deploy_base['pose_change_tolerance']
                    and abs(wrap(p[2]-d['pose'][2]))<=self.deploy_base['heading_tolerance'])

    def status(self):
        r=super().status(); d=self.retrieval_data or {}
        collect=deliver=False
        if r['ready'] and not d.get('full'):
            try: collect=self.retrieval_valid('docked',self.pose()); deliver=self.retrieval_valid('positioned',self.pose())
            except (AttributeError,ValueError): pass
        r.update(retrieval_stage=self.retrieval_stage,retrieval_collect_ready=collect,retrieval_deliver_ready=deliver,
                 retrieval_ball=d.get('ball'),retrieval_home=d.get('home'),retrieval_pickup=d.get('pickup'),
                 full_stage=self.retrieval_stage if d.get('full') else self.full_terminal,
                 full_active=bool(d.get('full') and self.retrieval_stage not in ('done',None)),
                 full_user=d.get('user'),full_delivery=d.get('delivery'))
        return r

    def map_snapshot(self):
        r=super().map_snapshot()
        if r is not None and self.step=='retrieve' and self.retrieval_data:
            r['standalone_deploy']=not self.retrieval_data.get('full'); r['gate']=None
            r['ball']=self.retrieval_data.get('ball')
        return r

    def start_full(self,settings,ident,last_ping):
        if not isinstance(settings,dict) or set(settings)!={'profile','exploration','deployment','observation','search'}:
            raise ValueError('Supply full mission settings and a saved profile.')
        profile=validate_profile(settings['profile'],self.ball_cfg)
        exploration=validated_settings(self.base,settings['exploration'])
        deployment=validate_deployment(self.deploy_base,settings['deployment'])
        observation=validate_observation(self.obs_base,settings['observation'])
        search=validate_search(self.search_base,settings['search'])
        if observation['manual'] or search['manual']: raise ValueError('Full mission requires saved user and gate positions.')
        if not self.ready_deploy(): raise ValueError('Initialize servo with detached gates, then attach closed gates before starting.')
        closed=self.servo_initialized_angle
        validate_servo_open(self.deploy_base,closed)
        front=number(self.rc['front_extent'],max(.20,exploration['front_extent']),.45)
        half=number(self.rc['gate_half_width'],.05,.40)
        number(self.rc['gate_inner_length'],.01,front)
        number(self.rc['docking_insertion_extra'],.03,.05)
        number(self.rc['docking_slow_distance'],self.dock_cfg['servo_start_remaining'],.08)
        # Fail early if the new travel angle is outside the actual opening/closing interval.
        self.travel_angle(self.deploy_base['servo_open']-self.dock_cfg['servo_extra_open'],closed)
        number(self.rc['delivery_person_gap'],.30,.42)
        self.pickup_left(True); self.pickup_forward(); self.pickup_standoff()
        # Placement faces the user, then advances for deployment and later insertion.
        # Leave room for the entire loaded mechanism to turn once it is reattached.
        loaded_radius=math.hypot(max(front,exploration['rear_extent']),max(exploration['half_width'],half+abs(self.rc['gate_left'])))
        person_gap=max(exploration['clearance']+exploration['person_clearance'],exploration.get('person_min_combined_clearance',0.))
        reserve=loaded_radius+person_gap+math.hypot(deployment['push_distance']+self.rc['docking_insertion_extra'],self.dock_cfg.get('left_offset',0.))
        selection_min=reserve+1.5*exploration['pose_tolerance']
        # The deployment map keeps the exploration radius. Reserve room for
        # the outward reverse as well as the complete closed-gate turn.
        cell_pad=math.sqrt(2)*exploration['resolution']
        closed_turn=math.hypot(max(exploration['front_extent'],exploration['rear_extent']),exploration['half_width'])+exploration['clearance']+1.5*exploration['pose_tolerance']
        reverse_extent=math.hypot(max(0.,deployment['reverse_distance']-deployment['push_distance'])+exploration['rear_extent']+exploration['clearance'],exploration['half_width']+exploration['clearance'])+deployment['position_tolerance']
        minimum_radius=selection_min+max(closed_turn,reverse_extent)+cell_pad
        if minimum_radius>exploration['radius']:
            raise ValueError(f'Virtual wall: full mission needs exploration radius at least {math.ceil(minimum_radius*100)/100:.2f} m for gate placement and reverse. Set a larger radius directly in Full mission or use independent tests.')
        _,p=self.check_start(ident,last_ping)
        self.check_camera(); self.check_servo_owner(self.deploy_base)
        super().start(settings['exploration'],ident,last_ping)
        self.full_terminal=None
        self.cfg={**self.cfg,'placement_min_user_distance':selection_min}
        self.grid.cfg=self.cfg
        self.retrieval_data=dict(full=True,home=p,user=tuple(self.user),frame=self.odom.header.frame_id,
                                 profile=profile,front=front,half_width=half,closed=closed,
                                 deployment=settings['deployment'],observation=settings['observation'],search=settings['search'],placement_min_user_distance=reserve,mission_radius=exploration['radius'])
        self.retrieval_stage='explore'

    def travel_angle(self,start,closed):
        target=number(self.rc['travel_angle'],self.deploy_base['servo_min'],self.deploy_base['servo_max'])
        if not min(start,closed)<target<max(start,closed):
            raise ValueError('Travel angle must be strictly between docking and closed angles.')
        return target

    def start_retrieval(self,settings,ident,last_ping):
        if set(settings)!={'profile','deployment'}: raise ValueError('Supply profile and deployment settings.')
        profile=validate_profile(settings['profile'],self.ball_cfg)
        front=number(self.rc['front_extent'],max(.20,self.base['front_extent']),.45)
        half=number(self.rc['gate_half_width'],.05,.40)
        number(self.rc['gate_inner_length'],.01,front)
        number(self.rc['docking_insertion_extra'],.03,.05)
        number(self.rc['docking_slow_distance'],self.dock_cfg['servo_start_remaining'],.08)
        self.pickup_left(False); self.pickup_forward(); self.pickup_standoff()
        _,p=self.check_start(ident,last_ping)
        if self.reusable_exploration(p): raise ValueError('Use a fresh standalone setup, not an exploration session.')
        super().start_deploy(settings['deployment'],ident,last_ping)
        self.retrieval_data=dict(home=p,frame=self.odom.header.frame_id,profile=profile,front=front,half_width=half,
                                 closed=self.dcfg['servo_closed'])
        self.full_terminal=None; self.retrieval_stage='deploy'

    def finish(self,phase,detail):
        stage=self.retrieval_stage; step=self.step
        if step=='retrieve' or stage in ('collect','deliver'):
            self.close_hardware()
            super().finish(phase,detail)
            if self.retrieval_previous_cfg is not None:
                self.cfg=self.retrieval_previous_cfg; self.retrieval_previous_cfg=None
            if phase=='Complete' and stage=='collect':
                self.retrieval_stage='positioned'; self.retrieval_data['pose']=self.last_pose
                if self.retrieval_data.get('full'):
                    self.retrieval_stage='to_deliver'
                    self.change('Retrieval transition','Estimated pickup pose reached; waiting to close and return.',time.monotonic())
                else: self.detail='Pickup pose reached. Confirm ball is inside gates before closing.'
            elif phase=='Complete' and stage=='deliver':
                self.retrieval_stage='done'
                if self.retrieval_data.get('full'):
                    self.detail='Returned to safe delivery pose. Verify ball retention; no automatic release.'
            else: self.clear_retrieval()
            return
        super().finish(phase,detail)
        if not stage: return
        if phase!='Complete': self.clear_retrieval(); self.dock_retry=None; return
        full=bool(self.retrieval_data and self.retrieval_data.get('full'))
        if full and stage=='explore' and step=='explore':
            self.retrieval_stage='to_deploy'; self.change('Retrieval transition','Exploration complete; waiting to deploy gates.',time.monotonic())
        elif stage=='deploy' and step=='deploy':
            self.retrieval_stage='to_observe' if full else 'to_search'
            self.change('Retrieval transition','Waiting for deployment processes to stop.',time.monotonic())
        elif full and stage=='observe' and step=='observe':
            if not (self.obs_result and self.obs_result.get('cue_sent') and self.obs_result.get('possible_shot')):
                self.phase='Stopped'; self.detail='No confirmed ball disappearance after the cue; no automatic search.'; self.clear_retrieval(); return
            self.retrieval_stage='to_search'; self.change('Retrieval transition','Possible shot detected; waiting to search.',time.monotonic())
        elif stage=='search' and step=='search':
            if not self.search_result:
                self.phase='Stopped'; self.detail='Ball not found; gates remain deployed. No docking or pickup attempted.'; self.clear_retrieval(); return
            self.retrieval_data['ball']=copy.deepcopy(self.search_result['position'])
            self.retrieval_stage='to_dock'; self.change('Retrieval transition','Ball saved; waiting to return to gates.',time.monotonic())
        elif stage=='dock' and step=='dock':
            self.retrieval_stage='docked'; self.retrieval_data['pose']=self.last_pose
            if full:
                if not (self.dock_result and self.dock_result.get('movement_complete') and self.dock_result.get('visual',{}).get('direction_confirmed') and self.dock_result.get('servo_ramp_progress')==1.):
                    self.phase='Stopped'; self.detail='Docking motion not confirmed; no automatic pickup.'; self.clear_retrieval(); return
                self.retrieval_stage='to_collect'
                self.change('Retrieval transition','Docking motion complete; waiting to set travel angle and collect.',time.monotonic())
            else: self.detail='Docking completed. Confirm gates are mechanically attached before moving with them.'

    def abort(self,detail):
        super().abort(detail)
        if self.retrieval_stage in ('docked','positioned'):
            if self.retrieval_data and self.retrieval_data.get('full'):
                self.phase='Stopped'; self.detail=detail
            self.clear_retrieval()

    def keep_camera_for_search(self):
        return bool(self.retrieval_stage=='observe' and self.retrieval_data and self.retrieval_data.get('full'))

    def _tick(self,now,last_ping):
        if self.phase=='Retrieval transition':
            if now-last_ping>self.cfg['link_timeout'] or now-self.phase_since>self.cfg['startup_timeout']:
                raise RuntimeError('Retrieval transition timed out or heartbeat lost.')
            reuse_camera=bool(self.camera_handoff and self.step=='observe' and self.retrieval_stage=='to_search'
                              and self.retrieval_data and self.retrieval_data.get('full'))
            if reuse_camera:
                if self.camera_proc is None or self.camera_proc.poll() is not None:
                    # Fall back to ordinary startup after the old publisher exits.
                    self.camera_handoff=False; self.close_hardware(); reuse_camera=False
                else: self.read_frame(now)
            if not reuse_camera and self.camera_proc is not None and self.camera_proc.poll() is not None and self.retrieval_stage=='to_search':
                if self.node.count_publishers(self.deploy_base['camera_topic']) or self.node.count_publishers('/image_raw'): return
            idle=(self.servo_proc is None or self.servo_proc.poll() is not None) if reuse_camera else self.hardware_idle()
            if not idle or (self.guard is not None and self.guard.poll() is None) or self.velocity_publishers() or not self.fresh(now): return
            if self.guard is not None and self.guard.poll()!=0: raise RuntimeError('Previous velocity guard failed.')
            p=self.pose(); d=self.retrieval_data
            if self.odom.header.frame_id!=d['frame'] or distance(p,self.last_pose)>self.deploy_base['pose_change_tolerance'] or abs(wrap(p[2]-self.last_pose[2]))>self.deploy_base['heading_tolerance']:
                raise RuntimeError('Robot moved between test stages.')
            if d.get('full') and (self.grid is None or not self.grid.has_user or tuple(self.grid.user)!=tuple(d['user'])):
                raise RuntimeError('Saved user map lost between full mission stages; no standalone fallback.')
            # Preview and the camera worker share a directory named by operation id.
            self.phase='Complete'; ident=self.command_id if reuse_camera else uuid.uuid4().hex[:16]
            try:
                if self.retrieval_stage=='to_deploy':
                    if not self.reusable_exploration(p): raise ValueError('Saved exploration pose invalid; no standalone fallback.')
                    if distance(p,d['user'])<d.get('placement_min_user_distance',0.): raise ValueError('Selected gate pose leaves insufficient space for later loaded turn.')
                    super().start_deploy(d['deployment'],ident,last_ping)
                    self.retrieval_stage='deploy'
                elif self.retrieval_stage=='to_observe':
                    if d.get('full'):
                        self.obs_context['mission_radius']=d.get('mission_radius',self.grid.cfg['radius'])
                    super().start_observe({'profile':d['profile'],'motion':d['observation']},ident,last_ping)
                    self.retrieval_stage='observe'
                elif self.retrieval_stage=='to_search':
                    if d.get('full'):
                        motion=d['search']
                        self.search_context['mission_radius']=d.get('mission_radius',self.grid.cfg['radius'])
                    else:
                        g=shifted_grid(self.grid,self.cfg,d['home'])
                        self.search_context=dict(pose=p,user=g.user,grid=g,gate=copy.deepcopy(self.gate),floor_test=True)
                        motion={k:self.search_base[k] for k in self.search_base['limits']}; motion['manual']=False
                    if reuse_camera: super().start_search({'profile':d['profile'],'motion':motion},ident,last_ping,reuse_camera=True)
                    else: super().start_search({'profile':d['profile'],'motion':motion},ident,last_ping)
                    self.retrieval_stage='search'
                elif self.retrieval_stage=='to_dock':
                    self.check_start(ident,last_ping); self.check_camera(); self.check_servo_owner(self.deploy_base)
                    if not self.dock_memory or not self.search_context_valid(p): raise ValueError('Saved gate or search context invalid.')
                    self.dock_test=not d.get('full',False)
                    self.begin_docking(p,now,ident,self.search_context['grid'],d.get('user'),False,
                                       retrieval_profile=(self.rc['docking_insertion_extra'],self.rc['docking_slow_distance']),
                                       mission_radius=d.get('mission_radius',self.grid.cfg['radius']) if d.get('full') else None)
                    self.dock_stage='return'; self.retrieval_stage='dock'
                elif self.retrieval_stage=='to_collect' and d.get('full'):
                    self.retrieval_stage='docked'; self.start_collect({},ident,last_ping)
                elif self.retrieval_stage=='to_deliver' and d.get('full'):
                    self.retrieval_stage='positioned'; self.start_deliver({},ident,last_ping)
                else: raise RuntimeError('Invalid test transition.')
            except Exception:
                self.phase='Retrieval transition'; raise
            return
        if self.step!='retrieve': return super()._tick(now,last_ping)
        self.tick_retrieval(now,last_ping)

    def pickup_left(self,full):
        # Empirical aim correction only; do not shrink/change the physical envelope.
        return self.rc['gate_left']+number(self.rc.get('pickup_right_extra',0.),-.06,.06)

    def pickup_forward(self):
        # Extra insertion is a target change, not a smaller collision footprint.
        extra=number(self.rc.get('pickup_forward_extra',0.),-.05,.05)
        return number(self.rc['gate_forward']-extra,.05,self.rc['front_extent'])

    def pickup_standoff(self):
        return number(self.rc['visual_standoff'],.20,.60)

    def start_collect(self,settings,ident,last_ping):
        if settings!={}: raise ValueError('Unexpected pickup settings.')
        now,p=self.check_start(ident,last_ping)
        if not self.retrieval_valid('docked',p): raise ValueError('No valid completed docking operation.')
        self.check_camera(); self.check_servo_owner(self.deploy_base)
        d=self.retrieval_data; start=self.dock_result['servo_angle']; closed=d['closed']
        target=self.travel_angle(start,closed)
        self.prepare_camera(ident,d['profile'])
        self.pickup_forward(); self.pickup_left(d.get('full')); self.pickup_standoff()
        self.dcfg.update(servo_closed=start,servo_open=closed)
        self.loaded_pickup_angle=target; self.loaded_pickup_open=False
        self.begin_loaded('collect',p,now,ident)
        ball=self.retrieval_data['ball']; self.loaded_saved_ball=tuple(ball[:2])
        d['ball_before_pickup']=list(self.loaded_saved_ball)
        # Camera-centred view, with no gate correction and no arrival scan.
        q=pickup_view_pose(p,ball,self.pickup_standoff(),self.search_base)
        self.loaded_target=q; self.loaded_next='visual'

    def start_deliver(self,settings,ident,last_ping):
        if settings!={}: raise ValueError('Unexpected delivery settings.')
        now,p=self.check_start(ident,last_ping)
        if not self.retrieval_valid('positioned',p): raise ValueError('No valid pickup position.')
        self.check_servo_owner(self.deploy_base)
        self.begin_loaded('deliver',p,now,ident)
        self.frame=None; self.camera_dir=None; self.camera_live=False
        self.dcfg={**self.deploy_base,'servo_closed':self.retrieval_data['travel_angle'],'servo_open':self.retrieval_data['closed']}
        self.loaded_target=None if self.retrieval_data.get('full') else self.retrieval_data['home']; self.loaded_next='home'

    def begin_loaded(self,stage,p,now,ident):
        d=self.retrieval_data; self.retrieval_previous_cfg=self.cfg
        self.cfg={**self.cfg,'front_extent':max(self.cfg['front_extent'],d['front']),
                  'half_width':max(self.cfg['half_width'],d['half_width']+abs(self.rc['gate_left'])), 'radius':d.get('mission_radius',self.grid.cfg['radius']) if d.get('full') else max(self.cfg['radius'],self.search_base['radius']),
                  'speed':self.rc['speed'],'turn_speed':self.rc['turn_speed']}
        g=LocalGrid(self.cfg,self.grid.user); g.cells=dict(self.grid.cells); g.has_user=bool(d.get('full')); self.grid=g
        self.step='retrieve'; self.retrieval_stage=stage; self.command_id=ident; self.cancel_ack=None
        self.last_pose=p; self.loaded_origin=p; self.started=now; self.last_control=0.; self.guard=None; self.emergency_started=False
        self.guard_name='ballmate_velocity_guard_'+uuid.uuid4().hex; self.graph_clear_since=None
        self.map_stamp=self.stamp_key(self.scan); self.map_received=0.; self.scan_buffer.clear(); self.bad_scan=False
        self.still_since=None; self.waiting_since=None; self.blocked_cells=set(); self.goal=None
        self.loaded_progress_at=now; self.loaded_progress=0.; self.loaded_w=0.; self.loaded_v=0.
        self.ball_camera_retry=False; self.ball_camera_stopping=False; self.loaded_frames=[]; self.loaded_seq=None
        self.loaded_search_started=None; self.loaded_backoff_attempts=0
        self.loaded_open_wait=None; self.loaded_open_count=0; self.loaded_open_scan=None
        self.loaded_sensor_since=None; self.loaded_sensor_count=0; self.loaded_sensor_scan=None
        self.servo_proc=None; self.change('Preparing retrieval','Waiting for fresh map and exclusive velocity guard.',now)

    def spawn_guard(self):
        if self.step!='retrieve': return super().spawn_guard()
        self.guard=subprocess.Popen([sys.executable,'-u','-c',self.guard_source,json.dumps({**self.cfg,
            'guard_name':self.guard_name,'allow_right_turn':True,
            'allow_reverse':True,'reverse_speed':self.BACKOFF_SPEED})],stdin=subprocess.PIPE,stdout=sys.stderr,
            stderr=sys.stderr,start_new_session=True,pass_fds=() if self.lock_fd is None else (self.lock_fd,))
        os.set_blocking(self.guard.stdin.fileno(),False)

    def loaded_turn(self,h,next_phase,now):
        self.loaded_heading=wrap(h); self.loaded_turn_next=next_phase; self.loaded_w=0.; self.loaded_v=0.
        self.loaded_progress_at=now; self.loaded_last_yaw=self.last_pose[2]; self.still_since=None
        self.loaded_clearance_since=None; self.loaded_clearance_count=0; self.loaded_clearance_scan=None
        self.change('Turning with gates','Slow clearance-checked turn with attached gates.',now)

    def delivery_gap(self):
        return number(self.rc['delivery_person_gap'],.30,.42)

    def loaded_leg(self,p,now):
        q=self.loaded_target; self.goal=list(q[:2])
        if distance(p,q)<=self.rc['position_tolerance']:
            self.loaded_arrival(now)
        else:
            h=math.atan2(q[1]-p[1],q[0]-p[0]); self.loaded_turn(h,'drive',now)

    def loaded_arrival(self,now):
        self.still_since=None; self.change('Settling gate travel','Waiting for stationary pose.',now)

    def begin_pickup_view(self,p,now):
        self.loaded_visual_pose=p; self.loaded_frames=[]; self.loaded_seq=None
        self.loaded_search_started=now
        self.change('Checking ball for pickup','Confirming saved ball at rest; no camera search turns.',now)

    def begin_pickup_corridor(self,now):
        self.loaded_open_wait=None; self.loaded_open_count=0; self.loaded_open_scan=None
        self.still_since=None
        self.change('Checking pickup corridor','Checking straight pickup corridor before opening.',now)

    def pause_loaded_sensors(self,now,reason):
        # A servo ramp is not resumable: it has no mechanical position feedback.
        if self.servo_proc is not None and self.servo_proc.poll() is None:
            raise RuntimeError('Retrieval stopped during servo operation: '+reason)
        if self.guard is not None:
            if self.guard.poll() is not None: raise RuntimeError('Retrieval velocity guard lost during sensor recovery.')
            self.send(0.,0.)
        if getattr(self,'loaded_sensor_since',None) is None:
            self.loaded_sensor_since=now; self.loaded_sensor_detail=self.detail
        self.loaded_sensor_count=0; self.loaded_sensor_scan=self.map_received
        self.loaded_w=0.; self.loaded_v=0.; self.loaded_progress_at=now; self.still_since=None
        self.loaded_clearance_count=0; self.loaded_clearance_scan=self.map_received
        self.loaded_open_count=0; self.loaded_open_scan=self.map_received
        if self.phase=='Checking ball for pickup':
            self.loaded_frames=[]
        elapsed=now-self.loaded_sensor_since
        if elapsed>=self.cfg['sensor_recovery_timeout']:
            raise RuntimeError('Retrieval sensor recovery timed out: '+reason)
        self.detail=f'Waiting for retrieval sensors ({elapsed:.1f} s): {reason}'

    def loaded_sensors_ready(self,now):
        since=getattr(self,'loaded_sensor_since',None)
        if since is None: return True
        if self.guard is not None: self.send(0.,0.)
        if now-since>=self.cfg['sensor_recovery_timeout']:
            raise RuntimeError('Retrieval sensor recovery timed out before stable fresh scans.')
        if self.map_received>since and self.map_received!=self.loaded_sensor_scan:
            self.loaded_sensor_count+=1; self.loaded_sensor_scan=self.map_received
        if self.loaded_sensor_count<self.cfg['clear_confirmations'] or not self.still(now):
            self.detail=f'Retrieval sensor recovery: {self.loaded_sensor_count}/{self.cfg["clear_confirmations"]} fresh scans; waiting for stationary pose.'
            return False
        self.loaded_sensor_since=None; self.loaded_progress_at=now
        self.detail=self.loaded_sensor_detail
        return True

    def tick_retrieval(self,now,last_ping):
        c=self.rc; preparing=self.phase=='Preparing retrieval'
        if now-last_ping>self.cfg['link_timeout'] or now-self.started>c['timeout']: raise RuntimeError('Retrieval timeout or heartbeat lost.')
        if not preparing and (self.guard is None or self.guard.poll() is not None or not self.own_velocity_publisher(self.velocity_publishers()) or self.node.count_subscribers(self.cfg['cmd_topic'])<1):
            raise RuntimeError('Retrieval velocity interface lost.')
        if not self.fresh(now):
            self.pause_loaded_sensors(now,'stale LiDAR or odometry.'); return
        p=self.pose()
        if distance(p,self.last_pose)>self.cfg['path_tolerance'] or abs(wrap(p[2]-self.last_pose[2]))>.25: raise RuntimeError('Unexpected odometry jump with gates.')
        self.last_pose=p; self.update_map(); g=self.grid
        if self.bad_scan or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
            if preparing and self.guard is None and getattr(self,'loaded_sensor_since',None) is None:
                if now-self.started>self.cfg['startup_timeout']: raise RuntimeError('No fresh retrieval map.')
                return
            self.pause_loaded_sensors(now,'fresh transformed map unavailable.'); return
        if not self.loaded_sensors_ready(now): return
        if preparing:
            if now-self.started>self.cfg['startup_timeout']: raise RuntimeError('Retrieval startup timed out.')
            if distance(p,self.loaded_origin)>.01 or abs(wrap(p[2]-self.loaded_origin[2]))>.035: raise RuntimeError('Robot moved before retrieval.')
            infos=self.velocity_publishers()
            if self.guard is None:
                if infos: self.graph_clear_since=None; return
                if self.graph_clear_since is None: self.graph_clear_since=now; return
                if now-self.graph_clear_since<self.cfg['publisher_settle_time']: return
                self.spawn_guard(); return
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1: return
            self.send(0.,0.)
            if self.retrieval_stage=='deliver': self.change('Closing capture gates','Closing gates while stationary.',now)
            else: self.change('Closing gates for travel','Closing gates before travelling to saved ball.',now)
            return
        full=bool(self.retrieval_data.get('full'))
        # Keep a live preview on the closed-gate trip; estimate ball only at rest.
        if self.retrieval_stage=='collect' and self.loaded_next=='visual' and self.camera_proc is not None and self.phase in ('Turning with gates','Settling gate turn','Moving with gates','Settling gate travel','Preparing gate backoff','Backing off with gates','Settling gate backoff'):
            if self.camera_proc.poll() is None: self.read_frame(now)
        if getattr(self,'loaded_search_started',None) is not None and self.loaded_next=='visual' and now-self.loaded_search_started>c['visual_timeout']:
            raise RuntimeError('Ball not confirmed at the saved viewing pose; no blind pickup.')
        if self.phase=='Turning with gates':
            if self.loaded_w==0. and not self.still(now): self.send(0.,0.); return
            err=wrap(self.loaded_heading-p[2])
            if abs(err)<=c['angle_tolerance']:
                self.send(0.,0.); self.still_since=None; self.change('Settling gate turn','Waiting for stopped heading.',now); return
            self.blocked_cells=loaded_turn_blocked(g,p,self.loaded_heading)
            occupied=sum(g.cell_state(k)==1 or k in g.latest_hits for k in self.blocked_cells)
            coverage=g.observed_direction(p[2],True); inside=g.inside(p)
            person_safe=not g.has_user or distance(p,g.user)>=g.body_radius+g.person_required
            reason=(f'Open-gate turn: {occupied} occupied, {len(self.blocked_cells)-occupied} unknown cells; '
                    f'LiDAR coverage {"OK" if coverage else "insufficient"}; map boundary {not inside}; user clearance {person_safe}')
            if self.blocked_cells or not coverage or not inside or not person_safe:
                if self.loaded_clearance_since is None: self.loaded_clearance_since=now
                self.loaded_clearance_count=0; self.loaded_clearance_scan=self.map_received
                self.loaded_clearance_reason=reason
            elif self.loaded_clearance_since is not None and self.map_received!=self.loaded_clearance_scan:
                self.loaded_clearance_count+=1; self.loaded_clearance_scan=self.map_received
            if self.loaded_clearance_since is not None:
                self.send(0.,0.); self.loaded_w=0.; self.loaded_progress_at=now
                if now-self.loaded_clearance_since>=self.cfg['sensor_recovery_timeout']:
                    raise RuntimeError('Open-gate clearance recovery timed out: '+self.loaded_clearance_reason)
                if self.loaded_clearance_count<self.cfg['clear_confirmations']:
                    self.detail=f'Waiting for loaded turn clearance: {reason}; {self.loaded_clearance_count}/{self.cfg["clear_confirmations"]} clear scans.'; return
                self.loaded_clearance_since=None; self.loaded_clearance_count=0
            if abs(wrap(p[2]-self.loaded_last_yaw))>.003: self.loaded_progress_at=now; self.loaded_last_yaw=p[2]
            if now-self.loaded_progress_at>self.cfg['progress_timeout']: raise RuntimeError('No measured rotation with gates.')
            limit=c['turn_speed']
            want=math.copysign(min(limit,max(c['min_turn_speed'],abs(err)*.7)),err)
            delta=c['turn_acceleration']*self.cfg['control_interval']; self.loaded_w+=max(-delta,min(delta,want-self.loaded_w))
            self.send(0.,self.loaded_w); return
        if self.phase=='Settling gate turn':
            self.send(0.,0.)
            if not self.still(now): return
            if abs(wrap(self.loaded_heading-p[2]))>c['angle_tolerance']*1.5: raise RuntimeError('Open-gate turn did not settle accurately.')
            if self.loaded_next=='pickup' and not self.loaded_pickup_open:
                self.begin_pickup_corridor(now); return
            self.loaded_move_start=p; self.loaded_progress_at=now; self.loaded_progress=0.; self.loaded_v=0.
            self.change('Moving with gates','Slow straight travel with measured open-gate envelope.',now); return
        if self.phase=='Checking pickup corridor':
            self.send(0.,0.)
            if not self.still(now): return
            # Use the actual heading, just as the forward-motion check does.
            # Do not clear map cells or bypass the physical footprint/user/wall.
            q=self.loaded_target; length=distance(p,q)
            end=arc(p,length,0.)
            cells=g.arc_blocked(p,length,0.)
            self.blocked_cells=cells
            coverage=g.observed_direction(p[2]); safe=g.safe(p) and leg_clear(g,p,end,g.has_user)
            aim_error=distance(end,q)
            if aim_error>c['position_tolerance']:
                raise RuntimeError(f'Pickup heading does not reach target: {aim_error*100:.1f} cm projected endpoint error; no second aiming turn.')
            wall=sum(g.outside_cell(k) for k in cells)
            fresh=sum(k in g.latest_hits and not g.outside_cell(k) for k in cells)
            remembered=sum(g.cell_state(k)==1 and k not in g.latest_hits and not g.outside_cell(k) for k in cells)
            unknown=sum(g.cell_state(k) is None and k not in g.latest_hits for k in cells)
            reason=(f'{fresh} fresh hits, {remembered} remembered, {unknown} unknown, {wall} virtual-wall cells; '
                    f'LiDAR coverage {coverage}; user gap {g.person_gap(end)*100:.1f} cm')
            if cells or not safe or not coverage:
                if self.loaded_open_wait is None: self.loaded_open_wait=now
                self.loaded_open_count=0; self.loaded_open_scan=self.map_received; self.loaded_open_reason=reason
            elif self.map_received!=self.loaded_open_scan:
                self.loaded_open_count+=1; self.loaded_open_scan=self.map_received
            if self.loaded_open_wait is not None and now-self.loaded_open_wait>=self.cfg['sensor_recovery_timeout']:
                raise RuntimeError('Pickup opening corridor blocked after fresh-scan recovery: '+self.loaded_open_reason)
            if self.loaded_open_count<self.cfg['clear_confirmations']:
                self.detail=f'Pickup corridor: {reason}; {self.loaded_open_count}/{self.cfg["clear_confirmations"]} clear scans.'; return
            self.blocked_cells=set()
            self.loaded_origin=p; self.dcfg.update(servo_closed=self.retrieval_data['closed'],servo_open=self.loaded_pickup_angle,servo_progress_ramp=False)
            self.servo_proc=None; self.still_since=None
            self.change('Opening pickup gates','Opening gates at the confirmed pickup heading.',now); return
        if self.phase=='Moving with gates':
            q=self.loaded_target; remaining=distance(p,q); prog,lat,yaw=projected_progress(self.loaded_move_start,p,1)
            if remaining<=c['position_tolerance']:
                self.send(0.,0.)
                self.loaded_arrival(now)
                return
            if prog>distance(self.loaded_move_start,q) or abs(lat)>.02 or abs(yaw)>.07:
                self.send(0.,0.); self.loaded_v=0.
                # No automatic contact retry or movement near the user after a drift.
                if self.loaded_next=='pickup' or self.loaded_backoff_attempts>=1:
                    raise RuntimeError('Travel drift with gates; inspect wheels and attachment.')
                self.loaded_backoff_attempts+=1; self.still_since=None
                self.change('Preparing gate backoff',f'Loaded drift: {lat*100:.1f} cm, {math.degrees(yaw):.1f} deg. Checking 2 cm reverse (1/1).',now); return
            delivery=self.loaded_next=='home' and self.retrieval_data.get('full')
            end=arc(p,remaining,0.)
            clear=(delivery_leg_clear(g,p,end,self.delivery_gap()) if delivery else leg_clear(g,p,end,g.has_user))
            if not g.observed_direction(p[2]) or not clear: raise RuntimeError('Open-gate corridor blocked or unknown; no obstacle override.')
            if prog>self.loaded_progress+.002: self.loaded_progress=prog; self.loaded_progress_at=now
            if now-self.loaded_progress_at>self.cfg['progress_timeout']: raise RuntimeError('No measured travel with gates.')
            limit=c['pickup_speed'] if self.loaded_next=='pickup' or delivery else c['speed']
            want=min(limit,max(.01,remaining*.6)); self.loaded_v=min(want,self.loaded_v+c['linear_acceleration']*self.cfg['control_interval'])
            self.send(self.loaded_v,0.); return
        if self.phase=='Preparing gate backoff':
            self.send(0.,0.)
            if not self.still(now):
                if now-self.phase_since>self.cfg['progress_timeout']: raise RuntimeError('Could not settle for gate backoff.')
                return
            # Include command lease and control interval in the checked distance.
            reserve=self.BACKOFF_SPEED*(self.cfg['velocity_lease']+self.cfg['control_interval'])
            if not loaded_reverse_clear(g,p,self.BACKOFF_DISTANCE+reserve):
                raise RuntimeError('Gate backoff blocked or unknown; no automatic retry.')
            self.loaded_backoff_start=p; self.loaded_backoff_progress=0.; self.loaded_progress_at=now
            self.change('Backing off with gates','Backing off 2 cm at low speed (1/1).',now); return
        if self.phase=='Backing off with gates':
            prog,lat,yaw=projected_progress(self.loaded_backoff_start,p,-1)
            if abs(lat)>.008 or abs(yaw)>.035 or prog<-.003 or prog>.03:
                raise RuntimeError('Gate backoff drift; inspect attachment.')
            remaining=self.BACKOFF_DISTANCE-prog
            if remaining<=.001:
                self.send(0.,0.); self.still_since=None
                self.change('Settling gate backoff','Checking stationary reverse endpoint.',now); return
            reserve=self.BACKOFF_SPEED*(self.cfg['velocity_lease']+self.cfg['control_interval'])
            if not loaded_reverse_clear(g,p,remaining+reserve):
                raise RuntimeError('Gate backoff blocked or unknown; no automatic retry.')
            if prog>self.loaded_backoff_progress+.002:
                self.loaded_backoff_progress=prog; self.loaded_progress_at=now
            if now-self.loaded_progress_at>self.cfg['progress_timeout'] or now-self.phase_since>6.:
                raise RuntimeError('No measured gate backoff; inspect attachment.')
            self.detail=f'Gate backoff: {max(0.,prog)*100:.1f}/2.0 cm (1/1).'
            self.send(-min(self.BACKOFF_SPEED,max(.005,remaining*.8)),0.); return
        if self.phase=='Settling gate backoff':
            self.send(0.,0.)
            if not self.still(now):
                if now-self.phase_since>self.cfg['progress_timeout']: raise RuntimeError('Could not settle after gate backoff.')
                return
            prog,lat,yaw=projected_progress(self.loaded_backoff_start,p,-1)
            if not .017<=prog<=.027 or abs(lat)>.008 or abs(yaw)>.035:
                raise RuntimeError('Gate backoff endpoint not confirmed.')
            if not g.safe(p): raise RuntimeError('Gate backoff pose unsafe; no automatic retry.')
            # Keep the original world target and use normal checked loaded turn/leg.
            self.loaded_leg(p,now); return
        if self.phase=='Settling gate travel':
            self.send(0.,0.)
            if not self.still(now): return
            if distance(p,self.loaded_target)>c['position_tolerance']*1.5: raise RuntimeError('Loaded target not reached.')
            if self.loaded_next=='home' and self.retrieval_data.get('full') and g.person_gap(p)<self.delivery_gap():
                raise RuntimeError('Final delivery person clearance not confirmed.')
            if self.loaded_next=='visual':
                # The camera sees the ball from the straight approach heading.
                # Never rotate at arrival just to centre the camera image.
                self.begin_pickup_view(p,now)
            else:
                self.close_hardware(); self.change('Finishing retrieval','Stopping loaded travel.',now)
            return
        if self.phase=='Checking ball for pickup':
            self.send(0.,0.)
            if distance(p,self.loaded_visual_pose)>.008 or abs(wrap(p[2]-self.loaded_visual_pose[2]))>.025: raise RuntimeError('Robot moved during pickup measurement.')
            if now-self.phase_since>c['visual_timeout']: raise RuntimeError('Ball not confirmed with gates attached; no blind pickup.')
            f=self.starting_tracking_camera(now)
            if f is None or not self.still(now) or f[0]['seq']==self.loaded_seq or f[0]['received']<self.phase_since+self.dcfg['camera_header_max_age']+.1: return
            self.loaded_seq=f[0]['seq']; self.loaded_frames.append(f)
            if len(self.loaded_frames)<self.search_base['frames']: return
            # Five distinct fresh frames; the existing detector checks the
            # consensus of at least three hits. Freeze the first valid result.
            confirmed=confirmed_ball(self.loaded_frames,self.search_base); self.loaded_frames=[]
            d=self.retrieval_data; anchor=self.loaded_saved_ball
            if not confirmed: return
            stats,(meta,_),_=confirmed
            ball=estimate_ball(p,stats,d['profile'],meta,self.search_base)['position']
            if not all(math.isfinite(x) for x in ball) or distance(ball,anchor)>c['max_ball_shift']:
                self.detail='Camera ball disagrees with saved coordinates; waiting stationary.'
                return
            left=self.pickup_left(full); forward=self.pickup_forward()
            h=capture_heading(p,ball,left); q=capture_pose(ball,h,forward,left)
            length=distance(p,q)
            if length>c['max_pickup_travel'] or (q[0]-p[0])*math.cos(h)+(q[1]-p[1])*math.sin(h)<=0:
                raise RuntimeError('Pickup approach outside measured limits.')
            # No further camera measurements or aiming loops after this point.
            d['ball_verified']=list(ball); d['ball']=list(ball); d['pickup']=list(q)
            self.loaded_target=q; self.loaded_next='pickup'; self.goal=list(q[:2])
            self.close_hardware()
            self.change('Stopping pickup camera',f'Ball fixed in odom; one turn {math.degrees(wrap(h-p[2])):+.1f} deg, then {length*100:.1f} cm straight pickup.',now)
            return
        if self.phase=='Stopping pickup camera':
            self.send(0.,0.)
            if not self.hardware_idle(): return
            h=self.loaded_target[2]
            if abs(wrap(h-p[2]))<=c['angle_tolerance']:
                self.begin_pickup_corridor(now)
            else:
                self.loaded_turn(h,'drive',now)
            return
        if self.phase in ('Partially closing gates','Closing gates for travel','Opening pickup gates','Closing capture gates'):
            partial=self.phase in ('Partially closing gates','Closing gates for travel')
            opening=self.phase=='Opening pickup gates'
            self.send(0.,0.)
            if distance(p,self.loaded_origin)>.008 or abs(wrap(p[2]-self.loaded_origin[2]))>.025: raise RuntimeError('Robot moved during gate closure.')
            if not self.still(now):
                if self.servo_proc is not None: raise RuntimeError('Motion during closure.')
                return
            if self.servo_proc is None: self.launch_servo(); return
            code=self.servo_proc.poll()
            if code is None: os.write(self.servo_proc.stdin.fileno(),(str(now)+'\n').encode()); return
            if code!=0: raise RuntimeError('Gate closure command failed.')
            if opening:
                self.loaded_pickup_open=True; self.retrieval_data['travel_angle']=self.dcfg['servo_open']
                self.loaded_move_start=p; self.loaded_progress_at=now; self.loaded_progress=0.; self.loaded_v=0.
                self.change('Moving with gates','Slow final pickup with gates open.',now); return
            if partial:
                self.retrieval_data['travel_angle']=self.dcfg['servo_open']
                self.launch_camera()
            elif self.retrieval_data.get('full'):
                self.loaded_target=delivery_pose(g,p,self.delivery_gap())
                self.retrieval_data['delivery']=list(self.loaded_target)
            self.loaded_leg(p,now); return
        if self.phase=='Finishing retrieval':
            self.send(0.,0.)
            if self.hardware_idle(): self.finish('Complete','Loaded travel complete; verify ball retention manually.')
            return
        raise RuntimeError('Unknown retrieval phase.')
