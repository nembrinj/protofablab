"""Second BallMate step: deploy gates and remember a ROS camera reference."""
import math, os, sys, json, time, uuid, subprocess
from exploration import Exploration, LocalGrid, wrap, distance, arc
import copy
import importlib.util
import statistics
import re
import signal
from pathlib import Path


def validate_deployment(cfg, supplied):
    out=dict(cfg)
    if set(supplied)!=set(cfg['limits']): raise ValueError('Supply all deployment settings.')
    for k,(lo,hi) in cfg['limits'].items():
        v=supplied[k]
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not lo<=v<=hi:
            raise ValueError(f'{k}: expected {lo} to {hi}.')
        out[k]=float(v)
    return out


def validate_camera_brightness(value):
    if type(value) is not int or not 0 <= value <= 255:
        raise ValueError('Camera brightness must be an integer from 0 to 255.')
    return value


def validate_servo_init(cfg, settings):
    angle=settings.get('angle') if isinstance(settings,dict) and set(settings)=={'angle'} else None
    lo,hi=cfg['servo_init_limits']
    if isinstance(angle,bool) or not isinstance(angle,(int,float)) or not math.isfinite(angle) or not max(lo,cfg['servo_min'])<=angle<=min(hi,cfg['servo_max']):
        raise ValueError(f'Initial servo angle must be between {lo:g} and {hi:g} degrees.')
    return float(angle)


def validate_servo_open(cfg, initial_angle=None):
    """Reject invalid opening targets before any wheel or GPIO operation."""
    target=cfg['servo_open']
    lo,hi=cfg['servo_min'],cfg['servo_max']
    if isinstance(target,bool) or not isinstance(target,(int,float)) or not math.isfinite(target) or not lo<=target<=hi:
        raise ValueError(f'Servo opening angle {target} is outside [{lo:g}, {hi:g}] degrees; correct servo_open in config.toml and restart.')
    if initial_angle is not None and initial_angle==target:
        raise ValueError('Initial angle equals the opening angle; adjust the initial angle.')
    return float(target)


def rectangle_for(grid,p,front,rear,half_width,front_margin=0.,side_margin=0.,length=0.,touch=False):
    view=copy.copy(grid)
    view.cfg={**grid.cfg,'front_extent':front,'rear_extent':rear,'half_width':half_width}
    return set(view.rectangle_cells(p,length,front_margin,side_margin,touch))


def projected_progress(start,p,direction):
    dx=p[0]-start[0]; dy=p[1]-start[1]; c=math.cos(start[2]); s=math.sin(start[2])
    return direction*(dx*c+dy*s), -dx*s+dy*c, wrap(p[2]-start[2])


def consistent_funnel_samples(samples,cfg):
    """Keep distinct fresh observations of the latest candidate, not misses."""
    hits=[m for m in samples if m.get('detection') is not None]
    if not hits: return []
    anchor=hits[-1]['detection']
    return [m for m in hits if math.hypot(m['detection']['x']-anchor['x'],m['detection']['y']-anchor['y'])<=cfg['max_center_spread']
            and abs(m['detection']['radius']-anchor['radius'])<=anchor['radius']*cfg['max_radius_fraction']][-cfg['calibration_frames']:]


def summarize_funnel(samples,cfg):
    if len(samples)<cfg['calibration_frames']: return None
    ds=[s['detection'] for s in samples]
    if any(d is None for d in ds): return None
    center=[statistics.median(d[k] for d in ds) for k in ('x','y')]
    radius=statistics.median(d['radius'] for d in ds)
    if max(math.hypot(d['x']-center[0],d['y']-center[1]) for d in ds)>cfg['max_center_spread']: return None
    if max(abs(d['radius']-radius) for d in ds)>radius*cfg['max_radius_fraction']: return None
    result={k:statistics.median(d[k] for d in ds) for k in ('x','y','radius','diameter','area','pixel_count','circularity','fill')}
    for k in ('hsv_low','hsv_median','hsv_high'):
        # Hue wraps at 180; a median of 179 and 1 must not become green.
        result[k]=[statistics.median((d[k][0]+90)%180-90 for d in ds)%180,
                   *[statistics.median(d[k][i] for d in ds) for i in (1,2)]]
    es=[d['ellipse'] for d in ds if d['ellipse'] is not None]
    result['ellipse_axes']=[statistics.median(e[i] for e in es) for i in range(2)] if es else None
    # An ellipse angle is periodic; save last observation rather than averaging across 180 degrees.
    result['ellipse_angle_deg']=es[-1][2] if es else None
    return result


class Deployment(Exploration):
    DEPLOY_ACTIVE={'Preparing deployment','Aligning gates','Settling gates','Opening gates',
                   'Starting camera','Reversing','Settling camera','Calibrating funnel','Finishing deployment'}
    ACTIVE=Exploration.ACTIVE|DEPLOY_ACTIVE|{'Initializing servo'}
    def __init__(self,node,cfg,guard_source,deploy_cfg,servo_source,camera_source):
        super().__init__(node,cfg,guard_source)
        self.deploy_base=deploy_cfg; self.dcfg=deploy_cfg
        self.servo_source=servo_source; self.camera_source=camera_source
        self.step='explore'; self.servo_proc=None; self.camera_proc=None
        self.gate=None; self.calibration=None; self.camera_dir=None
        self.frame=None; self.samples=[]; self.camera_live=False
        self.deploy_progress=0.; self.deploy_motion=None
        self.gate_touched=False
        self.standalone_deploy=False
        self.servo_initialized_angle=None
        self.servo_detail='Set the initial angle with gates detached.'
        self.servo_target=None

    def receive(self,key,msg):
        # A completed exploration may not be reused across a frame/clock reset.
        old=self.sensor_frames.get(key); previous=self.sensor_stamps.get(key)
        frame=(msg.header.frame_id,getattr(msg,'child_frame_id',''))
        stamp=self.stamp_key(msg)
        if self.step=='explore' and self.phase=='Complete' and ((old is not None and frame!=old) or (previous is not None and previous[0]-stamp[0]>1)):
            self.finish('Stopped','Sensor frame or clock changed after exploration; repeat with closed gates.')
        super().receive(key,msg)

    def hardware_idle(self):
        return all(p is None or p.poll() is not None for p in (self.servo_proc,self.camera_proc))

    def ready_deploy(self):
        return (self.hardware_idle() and super().status()['ready']
                and self.servo_initialized_angle is not None
                and self.servo_initialized_angle != self.deploy_base['servo_open'])

    def reusable_exploration(self,p):
        return (self.step=='explore' and self.phase=='Complete' and self.grid is not None
                and distance(p,self.last_pose)<=self.deploy_base['pose_change_tolerance']
                and abs(wrap(p[2]-self.last_pose[2]))<=self.deploy_base['heading_tolerance'])

    def status(self):
        r=super().status()
        reuse=False
        if r['ready'] and self.step=='explore' and self.phase=='Complete':
            try: reuse=self.reusable_exploration(self.pose())
            except (ValueError,AttributeError): pass
        r.update(step=self.step,deploy_ready=self.ready_deploy(),gate=self.gate,calibration=self.calibration,
                 deploy_progress=round(self.deploy_progress,3),camera_dir=self.camera_dir,
                 camera_live=self.camera_live,frame=None if self.frame is None else self.frame[0],
                 gate_touched=self.gate_touched,standalone_deploy=self.standalone_deploy,
                 deploy_uses_exploration=reuse,servo_initialized_angle=self.servo_initialized_angle,
                 servo_detail=self.servo_detail)
        if not self.hardware_idle():
            r['ready']=False
            if self.phase not in self.ACTIVE: r['stopping']=True
        return r

    def start(self,settings,command_id,last_ping):
        if not self.hardware_idle(): raise ValueError('Previous gate/camera process is still stopping.')
        super().start(settings,command_id,last_ping)
        self.standalone_deploy=False
        self.step='explore'; self.gate=None; self.calibration=None; self.camera_dir=None
        self.frame=None; self.camera_live=False; self.samples=[]; self.gate_touched=False
        self.deploy_progress=0.; self.deploy_motion=None

    def spawn_guard(self):
        if self.step!='deploy': return super().spawn_guard()
        self.guard=subprocess.Popen([sys.executable,'-u','-c',self.guard_source,json.dumps({**self.cfg,
            'guard_name':self.guard_name,'allow_reverse':True,'reverse_speed':self.dcfg['reverse_speed']})],
            stdin=subprocess.PIPE,stdout=sys.stderr,stderr=sys.stderr,start_new_session=True,
            pass_fds=() if self.lock_fd is None else (self.lock_fd,))
        os.set_blocking(self.guard.stdin.fileno(),False)

    def check_servo_owner(self,cfg):
        if self.node.count_subscribers(cfg['servo_topic']) or self.node.count_publishers(cfg['servo_topic']):
            raise ValueError('Existing servo ROS controller is active. Stop it first.')
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                args=path.read_bytes().decode(errors='replace').split('\0')
                if any(Path(a).name=='ballmate_servo_controller.py' for a in args):
                    raise ValueError('Existing ballmate_servo_controller.py is running. Stop it first.')
            except OSError: continue

    def start_servo(self,settings,command_id,last_ping):
        if not self.hardware_idle() or not super().status()['ready']:
            raise ValueError('Wait for fresh sensors and all previous operations to stop.')
        now=time.monotonic()
        if now-last_ping>self.cfg['link_timeout'] or not self.fresh(now):
            raise ValueError('Fresh sensors and SSH are required.')
        target=validate_servo_init(self.deploy_base,settings)
        if self.velocity_publishers(): raise ValueError('Velocity publisher active; stop motion first.')
        for module in ('gpiozero','lgpio'):
            if importlib.util.find_spec(module) is None: raise ValueError('Missing robot Python module: '+module)
        self.check_servo_owner(self.deploy_base)
        p=self.pose()
        # A manual gate fitting changes the setup: do not reuse an old map.
        self.grid=None; self.user=None; self.goal=None; self.last_map_snapshot=None
        self.map_stamp=None; self.map_received=0.; self.scan_buffer.clear()
        self.travelled=0.; self.gate=None; self.calibration=None; self.frame=None; self.camera_dir=None
        self.samples=[]; self.gate_touched=False; self.standalone_deploy=False
        self.deploy_progress=0.; self.deploy_motion=None
        self.step='servo'; self.command_id=command_id; self.cancel_ack=None
        self.servo_initialized_angle=None; self.servo_target=target
        self.servo_proc=None; self.guard=None; self.emergency_started=False
        self.dcfg={**self.deploy_base,'servo_closed':target,'servo_open':target,
                   'servo_settle':self.deploy_base['servo_init_settle']}
        self.servo_start_pose=p; self.started=now; self.last_control=0.; self.still_since=None
        self.phase='Initializing servo'; self.detail='Waiting for stationary robot.'; self.servo_detail=self.detail

    def tick_servo(self,now,last_ping):
        if now-last_ping>self.cfg['link_timeout'] or not self.fresh(now):
            raise RuntimeError('Servo initialization stopped: connection or sensors unavailable.')
        if now-self.started>self.deploy_base['startup_timeout']:
            raise RuntimeError('Servo initialization timed out.')
        if self.velocity_publishers(): raise RuntimeError('Velocity publisher appeared during servo initialization.')
        p=self.pose()
        if distance(p,self.servo_start_pose)>self.dcfg['pose_change_tolerance'] or abs(wrap(p[2]-self.servo_start_pose[2]))>self.dcfg['heading_tolerance']:
            raise RuntimeError('Robot moved during servo initialization.')
        if not self.still(now):
            if self.servo_proc is not None: raise RuntimeError('Robot moving during servo initialization.')
            return
        if self.servo_proc is None:
            self.launch_servo()
            self.servo_detail=f'Sending initial angle {self.servo_target:g} degrees.'
            return
        code=self.servo_proc.poll()
        if code is not None:
            if code!=0: raise RuntimeError('Servo initialization failed; check hardware and try again.')
            self.close_hardware()
            self.servo_initialized_angle=self.servo_target
            self.servo_detail=f'Commanded {self.servo_target:g} degrees; PWM detached. Fit gates and verify position.'
            self.phase='Idle'; self.detail='Ready for exploration or deployment.'
            return
        os.write(self.servo_proc.stdin.fileno(),(str(now)+'\n').encode())

    def start_deploy(self,settings,command_id,last_ping):
        if self.servo_initialized_angle is None: raise ValueError('Initialize HS-81 before deployment.')
        validate_servo_open(self.deploy_base,self.servo_initialized_angle)
        if not self.ready_deploy(): raise ValueError('Wait for fresh sensors and previous motion/hardware processes to stop.')
        now=time.monotonic(); p=self.pose()
        if now-last_ping>self.cfg['link_timeout'] or not self.fresh(now): raise ValueError('Fresh sensors and SSH are required.')
        standalone=not self.reusable_exploration(p)
        # Independent bench/floor test: no saved user; operator confirms an empty test area.
        # Keep all measured obstacles and the normal swept-body checks.
        if standalone:
            grid=LocalGrid(self.cfg,p[:2])
            grid.seed_start(p)
        dcfg=validate_deployment(self.deploy_base,settings)
        dcfg['servo_closed']=self.servo_initialized_angle
        if dcfg['bare_front']>=self.cfg['front_extent'] or dcfg['gate_depth']>self.cfg['front_extent']:
            raise ValueError('Check gate and bare robot dimensions in config.toml.')
        if not re.fullmatch('[a-f0-9]{16}',command_id): raise ValueError('Invalid deployment id.')
        for module in ('cv2','numpy','gpiozero','lgpio'):
            if importlib.util.find_spec(module) is None: raise ValueError(f'Missing robot Python module: {module}.')
        if not Path(dcfg['camera_device']).exists(): raise ValueError('Camera device not found: '+dcfg['camera_device'])
        from ament_index_python.packages import get_package_prefix
        for package in ('usb_cam','compressed_image_transport'):
            try: get_package_prefix(package)
            except Exception as exc: raise ValueError('Missing ROS camera package: '+package) from exc
        camera_service=subprocess.run(['systemctl','is-active','ballmate-camera.service'],capture_output=True,text=True,timeout=2)
        if camera_service.stdout.strip() not in ('inactive','failed','unknown'):
            raise ValueError('Stop the existing ballmate-camera.service before deployment.')
        if self.node.count_publishers(dcfg['camera_topic']) or self.node.count_publishers('/image_raw'):
            raise ValueError('Existing ROS camera publisher: stop it before deployment.')
        self.check_servo_owner(dcfg)
        directory=Path.home()/'.cache'/'ballmate'/'deployment'/command_id
        directory.mkdir(mode=0o700,parents=True,exist_ok=False)
        self.standalone_deploy=standalone
        if standalone:
            self.grid=grid; self.user=None; self.goal=None; self.last_map_snapshot=None
            self.travelled=0.
        self.dcfg=dcfg; self.step='deploy'; self.command_id=command_id; self.cancel_ack=None
        self.servo_initialized_angle=None
        self.servo_detail='Deployment started. Initialize again before the next placement.'
        self.camera_dir=str(directory); self.camera_live=False; self.frame=None; self.samples=[]
        self.gate=None; self.calibration=None; self.gate_touched=False
        self.deploy_progress=0.; self.deploy_motion=None; self.blocked_cells=set()
        self.deploy_start=p; self.started=now; self.last_control=0.; self.last_pose=p
        self.guard=None; self.emergency_started=False; self.guard_name='ballmate_velocity_guard_'+uuid.uuid4().hex
        self.graph_clear_since=None; self.waiting_since=None; self.before_wait_detail=None
        self.map_stamp=self.stamp_key(self.scan); self.map_received=0.; self.scan_buffer.clear(); self.bad_scan=False
        self.phase='Preparing deployment'; self.detail='Checking fresh map and exclusive velocity interface.'
        self.phase_since=now; self.still_since=None

    def map_snapshot(self):
        result=super().map_snapshot()
        if result is not None and self.step=='deploy':
            result['gate']=self.gate
            result['standalone_deploy']=self.standalone_deploy
            if self.gate is not None:
                result['front']=self.dcfg['bare_front']
        return result

    def close_hardware(self):
        if self.servo_proc is not None and self.servo_proc.stdin is not None and not self.servo_proc.stdin.closed:
            try: self.servo_proc.stdin.close()
            except OSError: pass
        if self.camera_proc is not None and self.camera_proc.poll() is None:
            try: os.killpg(self.camera_proc.pid,signal.SIGTERM)
            except ProcessLookupError: pass
        self.camera_live=False

    def finish(self,phase,detail):
        if self.step=='servo':
            self.close_hardware()
            self.servo_initialized_angle=None; self.servo_detail=detail
        if self.step=='deploy':
            self.close_hardware()
            if phase!='Complete':
                if self.gate_touched:
                    if self.servo_detail.startswith('Opening ramp completed:'):
                        detail+=' '+self.servo_detail
                    detail+=' Gate state may have changed; detach gates and use Connection → HS-81 initialization before a new placement.'
                    self.servo_detail='Gate state unknown; manual initialization required.'
                elif self.phase in self.DEPLOY_ACTIVE:
                    self.servo_initialized_angle=self.dcfg['servo_closed']
                    self.servo_detail='Initial servo command retained; gate motion had not started.'
        super().finish(phase,detail)

    def shutdown(self):
        self.close_hardware()
        super().shutdown()
        for p in (self.servo_proc,self.camera_proc):
            if p is not None and p.poll() is None:
                try: p.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    try: os.killpg(p.pid,signal.SIGTERM)
                    except ProcessLookupError: pass
                    try: p.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        try: os.killpg(p.pid,signal.SIGKILL)
                        except ProcessLookupError: pass
                        p.wait(timeout=2)

    def change(self,phase,detail,now):
        self.phase=phase; self.detail=detail; self.phase_since=now; self.still_since=None

    def start_linear(self,p,direction,length,speed,now):
        self.deploy_motion=dict(start=p,direction=direction,length=length,speed=speed,progress=0.,last_at=now,drift_since=None,drift_rechecked=False)
        self.deploy_progress=0.

    def linear_blocked(self,p,direction,length):
        cfg=self.cfg; d=self.dcfg
        # Rear motion uses the measured bare body only; the gates stay on the map.
        if direction==1:
            check=p; front=cfg['front_extent']; rear=cfg['rear_extent']
            margin=cfg['clearance']
        else:
            check=(p[0],p[1],wrap(p[2]+math.pi)); front=cfg['rear_extent']; rear=d['bare_front']
            margin=min(cfg['clearance'],cfg['arc_side_clearance'])
        physical=rectangle_for(self.grid,check,front,rear,cfg['half_width'],length=length,touch=True)
        padded=rectangle_for(self.grid,check,front,rear,cfg['half_width'],margin,
            min(cfg['clearance'],cfg['arc_side_clearance']),length=length)
        cells=physical|padded
        return {c for c in cells if self.grid.cell_state(c)!=0 or c in self.grid.latest_hits}

    def gate_envelope(self,p):
        d=self.dcfg; cfg=self.cfg
        center=arc(p,cfg['front_extent']-d['gate_depth']/2,0.)
        cells=rectangle_for(self.grid,center,d['gate_depth']/2,d['gate_depth']/2,d['gate_width']/2,
            min(cfg['clearance'],cfg['arc_side_clearance']),min(cfg['clearance'],cfg['arc_side_clearance']),touch=True)
        return center,{c for c in cells if self.grid.cell_state(c)!=0 or c in self.grid.latest_hits}

    def linear_tick(self,p,now):
        s=self.deploy_motion; direction=s['direction']; d=self.dcfg
        progress,lateral,heading=projected_progress(s['start'],p,direction)
        self.deploy_progress=max(0.,progress)
        drift=abs(lateral)>d['pose_change_tolerance'] or abs(heading)>d['heading_tolerance'] or progress<-.01
        if drift or s['drift_since'] is not None:
            self.send(0.,0.)
            report=(f'{self.phase}: travel {progress*100:.1f} cm, lateral {lateral*100:.1f} cm, '
                    f'yaw {math.degrees(heading):.1f} deg; check both wheels and odometry.')
            # Only recheck a possible transient at the beginning; never reset the original pose.
            if s['drift_since'] is None:
                if s['drift_rechecked'] or not 0<=progress<=.02:
                    raise RuntimeError('Unexpected drift during straight gate movement. '+report)
                s['drift_since']=now; s['drift_rechecked']=True; self.still_since=None
            settled=self.still(now)
            if not drift and settled:
                s['drift_since']=None; s['last_at']=now; self.detail='Transient drift cleared; original path retained.'
            elif now-s['drift_since']>=2.:
                raise RuntimeError('Unexpected drift during straight gate movement (persistent). '+report)
            else:
                self.detail='Stopped for drift recheck. '+report; return False
        if progress>=s['length']-d['position_tolerance']:
            self.send(0.,0.); return True
        if progress>s['progress']+.002:
            s['progress']=progress; s['last_at']=now
        if now-s['last_at']>self.cfg['progress_timeout']: raise RuntimeError('No measured gate movement.')
        remain=s['length']-progress
        v=min(s['speed'],max(.012,remain*1.5))
        look=max(remain,v*self.cfg['lookahead_time']+d['position_tolerance'])
        end=arc(p,direction*look,0.)
        if direction==1 and not self.standalone_deploy and self.grid.person_gap(end)<self.cfg['person_clearance']:
            raise RuntimeError('Not enough separation from saved user to align gates.')
        if not self.grid.observed_direction(p[2] if direction==1 else wrap(p[2]+math.pi)):
            self.wait_deploy(now,'Insufficient fresh LiDAR coverage in travel direction'); return False
        self.blocked_cells=self.linear_blocked(p,direction,look)
        if self.blocked_cells:
            self.wait_deploy(now,'Gate movement corridor contains occupied or unknown cells'); return False
        self.waiting_since=None
        self.send(direction*v,0.); return False

    def wait_deploy(self,now,reason):
        if self.waiting_since is None: self.waiting_since=now
        self.send(0.,0.)
        self.detail=f'Waiting ({now-self.waiting_since:.1f} s): {reason}'
        if self.deploy_motion is not None: self.deploy_motion['last_at']=now
        if now-self.waiting_since>=self.cfg['sensor_recovery_timeout']: raise RuntimeError(reason+'; recovery timed out.')

    def still(self,now):
        t=self.odom.twist.twist
        if not all(math.isfinite(v) for v in (t.linear.x,t.angular.z)) or abs(t.linear.x)>.01 or abs(t.angular.z)>.05:
            self.still_since=None; return False
        if self.still_since is None: self.still_since=now
        return now-self.still_since>=self.dcfg['stationary_time']

    def launch_servo(self):
        self.servo_proc=subprocess.Popen([sys.executable,'-u','-c',self.servo_source,json.dumps(self.dcfg)],
            stdin=subprocess.PIPE,stdout=sys.stderr,stderr=sys.stderr,start_new_session=True,
            pass_fds=() if self.lock_fd is None else (self.lock_fd,))
        os.set_blocking(self.servo_proc.stdin.fileno(),False)

    def launch_camera(self):
        # Apply the saved brightness to every camera launch, including retries.
        cfg={**self.dcfg,'camera_brightness':validate_camera_brightness(self.deploy_base['camera_brightness'])}
        self.camera_proc=subprocess.Popen([sys.executable,'-u','-c',self.camera_source,json.dumps(cfg),self.camera_dir,str(os.getpid())],
            stdin=subprocess.DEVNULL,stdout=sys.stderr,stderr=sys.stderr,start_new_session=True,
            pass_fds=() if self.lock_fd is None else (self.lock_fd,))
        self.camera_live=True

    def camera_diagnostic(self):
        try:
            data=json.loads((Path(self.camera_dir)/'camera_status.json').read_text())
            return (f"publishers: {data['publishers']}, received: {data['received']}, "
                    f"accepted: {data['accepted']}; {data['reason']}")
        except (OSError,ValueError,KeyError,TypeError):
            return 'Camera worker has not reported status yet; check robot log'

    def read_frame(self,now):
        try:
            with (Path(self.camera_dir)/'frame.bin').open('rb') as f:
                raw=f.read(self.dcfg['jpeg_max_bytes']+10000)
            meta,jpeg=raw.split(b'\n',1); m=json.loads(meta)
            # The worker may write a new frame after this control tick began.
            # Measure its age after reading, not against the earlier tick time.
            if not 0<=time.monotonic()-m['received']<=self.dcfg['camera_timeout'] or not jpeg.startswith(b'\xff\xd8'): return None
            self.frame=(m,jpeg); return self.frame
        except (OSError,ValueError,KeyError,TypeError): return None

    def save_calibration(self,p,reference,stats):
        folder=Path(self.camera_dir)
        m,jpeg=reference
        record=dict(gate=self.gate,standalone_deploy=self.standalone_deploy,exploration_pose=None if self.standalone_deploy else list(self.deploy_start),deployment_start_pose=list(self.deploy_start),push_end_pose=list(self.push_end),
            reference_robot_pose=list(p),odom_frame=self.odom.header.frame_id,
            reverse_distance=projected_progress(self.push_end,p,-1)[0],
            measured_push=projected_progress(self.deploy_start,self.push_end,1)[0],
            image_width=m['width'],image_height=m['height'],frame_stamp=m['stamp'],
            camera_info=m['camera_info'],funnel=stats,reference_frame_detection=m['detection'],
            old_adapter_reference=self.dcfg['old_adapter_reference'],adapter_side='left of camera',
            adapter_transform_calibrated=False,gate_pose_estimated=True,reference_image='reference.jpg')
        (folder/'reference.jpg').write_bytes(jpeg)
        tmp=folder/'calibration.tmp'; tmp.write_text(json.dumps(record,indent=2,allow_nan=False)); os.replace(tmp,folder/'calibration.json')
        self.calibration=record

    def _tick(self,now,last_ping):
        if self.step=='servo': return self.tick_servo(now,last_ping)
        if self.step!='deploy': return super()._tick(now,last_ping)
        if now-last_ping>self.cfg['link_timeout']: raise RuntimeError('SSH heartbeat lost; deployment stopped.')
        if now-self.started>self.dcfg['operation_timeout']: raise RuntimeError('Deployment time limit reached.')
        preparing=self.phase=='Preparing deployment'
        if preparing:
            if now-self.phase_since>self.dcfg['startup_timeout']: raise RuntimeError('Deployment startup timeout: '+self.detail)
        else:
            if self.guard is None or self.guard.poll() is not None: raise RuntimeError('Velocity guard stopped.')
            infos=self.velocity_publishers()
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1:
                raise RuntimeError('Velocity interface changed: '+self.publisher_names(infos))
        if not self.fresh(now):
            if preparing: return
            if self.phase=='Opening gates': raise RuntimeError('Sensor data lost while opening gates.')
            self.wait_deploy(now,'LiDAR or odometry stale'); return
        p=self.pose()
        if distance(p,self.last_pose)>self.cfg['path_tolerance'] or abs(wrap(p[2]-self.last_pose[2]))>.25:
            raise RuntimeError('Unexpected odometry jump during deployment.')
        self.last_pose=p; self.update_map()
        if self.bad_scan or not self.map_received or now-self.map_received>self.cfg['scan_timeout']:
            if preparing: self.detail='Waiting for fresh transformed map'; return
            if self.phase=='Opening gates': raise RuntimeError('Transformed LiDAR unavailable while opening gates.')
            self.wait_deploy(now,self.map_error or 'Transformed LiDAR stale'); return
        if preparing:
            self.blocked_cells=self.linear_blocked(p,1,self.dcfg['push_distance']+self.dcfg['position_tolerance'])
            _,gate_blocked=self.gate_envelope(arc(p,self.dcfg['push_distance'],0.)); self.blocked_cells|=gate_blocked
            if self.blocked_cells:
                self.detail='Waiting for confirmed free push and gate opening envelope.'; return
            if not self.standalone_deploy and self.grid.person_gap(arc(p,self.dcfg['push_distance'],0.))<self.cfg['person_clearance']:
                raise RuntimeError('Gate alignment would be too close to the saved user.')
            infos=self.velocity_publishers()
            if self.guard is None:
                if infos: self.graph_clear_since=None; self.detail='Waiting for velocity publishers: '+self.publisher_names(infos); return
                if self.graph_clear_since is None: self.graph_clear_since=now; return
                if now-self.graph_clear_since<self.cfg['publisher_settle_time']: return
                self.spawn_guard(); self.graph_clear_since=None; return
            if self.guard.poll() is not None: raise RuntimeError('Velocity guard failed to start.')
            if not self.own_velocity_publisher(infos) or self.node.count_subscribers(self.cfg['cmd_topic'])<1:
                self.graph_clear_since=None; return
            if self.graph_clear_since is None: self.graph_clear_since=now; return
            if now-self.graph_clear_since<self.cfg['publisher_settle_time']: return
            self.start_linear(p,1,self.dcfg['push_distance'],self.dcfg['push_speed'],now)
            self.change('Aligning gates','Moving slowly forward.',now); self.send(0.,0.); return
        if self.phase=='Aligning gates':
            self.gate_touched=True
            if self.linear_tick(p,now): self.change('Settling gates','Waiting for wheels to stop.',now)
            return
        self.send(0.,0.) if self.phase!='Reversing' else None
        if self.phase=='Settling gates':
            if not self.still(now): return
            center,self.blocked_cells=self.gate_envelope(p)
            if self.blocked_cells: self.wait_deploy(now,'Gate opening envelope blocked'); return
            self.waiting_since=None; self.push_end=p
            self.gate_candidate=dict(pose=list(center),width=self.dcfg['gate_width'],depth=self.dcfg['gate_depth'],estimated=True)
            self.servo_detail=f"Opening command {self.dcfg['servo_closed']:g} → {self.dcfg['servo_open']:g} degrees; physical position not measured."
            self.launch_servo(); self.change('Opening gates',self.servo_detail,now); return
        if self.phase=='Opening gates':
            if distance(p,self.push_end)>self.dcfg['pose_change_tolerance'] or abs(wrap(p[2]-self.push_end[2]))>self.dcfg['heading_tolerance']:
                raise RuntimeError('Robot moved during gate opening.')
            code=self.servo_proc.poll()
            if code is not None:
                if code!=0: raise RuntimeError(f'Servo operation failed (worker exit {code}); inspect gates and robot log.')
                self.gate=self.gate_candidate
                self.servo_detail=f"Opening ramp completed: {self.dcfg['servo_closed']:g} → {self.dcfg['servo_open']:g} degrees commanded; PWM detached. Mechanical opening not measured."
                self.deploy_camera_retry=False; self.deploy_camera_stopping=False
                self.deploy_camera_age_retry=False; self.deploy_camera_attempt_at=now
                self.launch_camera(); self.change('Starting camera','Waiting for fresh ROS compressed frames.',now); return
            # Opening is a stationary operation, with the same local sensor protection.
            _,self.blocked_cells=self.gate_envelope(p)
            if self.blocked_cells: raise RuntimeError('Gate opening envelope became blocked; PWM detached.')
            os.write(self.servo_proc.stdin.fileno(),(str(now)+'\n').encode()); return
        if self.phase=='Starting camera':
            elapsed=now-self.phase_since
            if elapsed>self.dcfg['camera_startup_timeout']:
                raise RuntimeError('No fresh ROS compressed image: '+self.camera_diagnostic())
            if self.deploy_camera_stopping:
                if self.camera_proc is not None and self.camera_proc.poll() is None: return
                if self.node.count_publishers(self.dcfg['camera_topic']) or self.node.count_publishers('/image_raw'): return
                for name in ('frame.bin','camera_status.json'):
                    (Path(self.camera_dir)/name).unlink(missing_ok=True)
                self.frame=None; self.deploy_camera_stopping=False; self.deploy_camera_attempt_at=now; self.launch_camera(); return
            alive=self.camera_proc is not None and self.camera_proc.poll() is None
            frame=self.read_frame(now) if alive else None
            if frame is None:
                reason=self.camera_diagnostic()
                if not self.deploy_camera_retry and (not alive or elapsed>=10.):
                    self.deploy_camera_retry=True; self.deploy_camera_stopping=True
                    self.close_hardware(); self.detail='Restarting deployment camera once: '+reason; return
                if (self.deploy_camera_retry and not self.deploy_camera_age_retry and alive
                        and 'header_age' in reason and now-self.deploy_camera_attempt_at>=7.
                        and elapsed<=self.dcfg['camera_startup_timeout']-8.):
                    # Persistent acquisition delay: retry at a lower camera load.
                    self.deploy_camera_age_retry=True; self.deploy_camera_stopping=True
                    self.dcfg={**self.dcfg,'camera_fps':min(self.dcfg['camera_fps'],10.)}
                    self.close_hardware(); self.detail='Restarting delayed camera at 10 FPS: '+reason; return
                if not alive: raise RuntimeError('ROS camera exited after retry: '+reason)
                self.detail=f'Waiting for ROS camera ({elapsed:.1f} s): {reason}'
                return
            self.start_linear(p,-1,self.dcfg['reverse_distance'],self.dcfg['reverse_speed'],now)
            self.change('Reversing','Backing straight away from gates.',now); return
        if self.phase in ('Reversing','Settling camera','Calibrating funnel'):
            if self.camera_proc is None or self.camera_proc.poll() is not None: raise RuntimeError('ROS camera process exited: '+self.camera_diagnostic())
            frame=self.read_frame(now)
        if self.phase=='Reversing':
            if frame is None: self.wait_deploy(now,'ROS camera frame delayed'); return
            if self.linear_tick(p,now): self.change('Settling camera','Waiting for stationary calibration.',now)
            return
        if self.phase=='Settling camera':
            if not self.still(now): return
            self.samples=[]; self.last_frame_seq=self.frame[0]['seq'] if self.frame else 0
            self.reference_pose=p
            self.change('Calibrating funnel','Learning orange funnel from stationary frames.',now); self.still_since=now-self.dcfg['stationary_time']; return
        if self.phase=='Calibrating funnel':
            if distance(p,self.reference_pose)>self.dcfg['position_tolerance'] or abs(wrap(p[2]-self.reference_pose[2]))>.025 or not self.still(now):
                self.samples=[]; self.change('Settling camera','Robot moved; waiting for a stationary reference.',now); return
            if now-self.phase_since>self.dcfg['calibration_timeout']:
                raise RuntimeError('Could not obtain stable orange funnel reference: '+self.detail+'; '+self.camera_diagnostic())
            if frame is None or frame[0]['seq']<=self.last_frame_seq: return
            m,jpeg=frame; self.last_frame_seq=m['seq']
            # Allow the bounded camera acquisition pipeline to drain after the
            # stationary pose is established. Do not learn frames from reversing.
            if m['received'] < self.phase_since+self.dcfg['camera_header_max_age']+0.1:
                self.detail='Waiting for post-stop camera frames.'; return
            if self.samples and m['received']-self.samples[-1]['received']>self.dcfg['camera_timeout']:
                self.samples=[]
            self.samples=(self.samples+[m])[-self.dcfg.get('funnel_window_frames',2*self.dcfg['calibration_frames']):]
            stable=consistent_funnel_samples(self.samples,self.dcfg)
            hits=sum(item['detection'] is not None for item in self.samples)
            mode=(m['detection'] or {}).get('filter_mode','none')
            self.detail=f'Calibrating funnel: {len(stable)}/{self.dcfg["calibration_frames"]} consistent hits; {hits}/{len(self.samples)} detected; filter {mode}.'
            if m['detection'] is None: return
            result=summarize_funnel(stable,self.dcfg)
            if result is not None:
                self.save_calibration(p,frame,result); self.close_hardware()
                self.change('Finishing deployment','Stopping ROS camera.',now)
            return
        if self.phase=='Finishing deployment':
            if self.hardware_idle(): self.finish('Complete','Gates deployed; reference saved. Camera and servo PWM stopped.')
            elif now-self.phase_since>self.dcfg['camera_startup_timeout']: raise RuntimeError('Camera process did not exit.')
