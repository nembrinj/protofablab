"""BallMate: local dashboard and a single managed SSH connection."""
import argparse
import base64
import zlib
import collections
import getpass
import hashlib
import ipaddress
import json
import secrets
import os
from pathlib import Path
import shlex
import threading
import time
import tomllib
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from exploration import validated_settings, Exploration
from deployment import Deployment, validate_deployment, validate_servo_init, validate_servo_open, validate_camera_brightness
from observation import Observation, validate_observation
from ball_search import BallSearch, validate_search
from docking import Docking
from retrieval import Retrieval
from ball_vision import number, profile_slot, validate_profile

ROOT = Path(__file__).resolve().parent
PREFIX = 'BALLMATE_STATUS '


class State:
    def __init__(self, config):
        self.lock = threading.Lock()
        self.data = dict(ip=config['robot']['ip'], ssh='Disconnected', phase='Starting',
                         bringup='Not started', sensors={}, clock={}, domain=None, lidar=None,
                         rtt_ms=None, last_report=None, last_pong=None, attempts=0)
        self.logs = collections.deque(maxlen=config['dashboard']['log_lines'])
        self.cfg = config
        self.pending = None
        self.auto_servo_armed = True
        self.cancel_id = None
        self.token = secrets.token_urlsafe(24)
        self.settings = {k: config['exploration'][k] for k in config['exploration']['limits']}
        self.data['mission'] = dict(phase='Idle', detail='Waiting for robot.', ready=False, id=None)
        self.deploy_settings={k:config['deployment'][k] for k in config['deployment']['limits']}
        self.preview=None
        self.ball_cfg={**config['ball'],'camera_width':config['deployment']['camera_width'],
                       'camera_height':config['deployment']['camera_height']}
        self.profile_path=ROOT/'ball_profiles.json'
        self.ball_profiles={}
        self.last_profile_id=None
        self.profile_save_error=None
        try:
            data=json.loads(self.profile_path.read_text())
            for slot,profile in data.items():
                try:
                    if validate_profile(profile,self.ball_cfg)['slot']==slot:
                        self.ball_profiles[slot]=profile
                except (TypeError,ValueError,KeyError): pass
        except (OSError,ValueError,AttributeError): pass

    def update(self, **values):
        with self.lock:
            self.data.update(values)

    def save_camera_brightness(self, settings):
        with self.lock:
            mission=self.data['mission']
            if self.pending is not None or mission.get('phase') in Retrieval.ACTIVE|{'Starting','Stopping'} or mission.get('stopping') or mission.get('full_active'):
                raise ValueError('Stop or complete the current operation before changing brightness.')
            if not isinstance(settings,dict) or set(settings)!={'brightness'}:
                raise ValueError('Supply camera brightness.')
            value=validate_camera_brightness(settings['brightness'])
            save_section_settings(ROOT/'config.toml','deployment',{'camera_brightness':value})
            self.cfg['deployment']['camera_brightness']=value
            self.logs.append(f'Camera brightness saved: {value}; applies at next camera start.')
            return value

    def request_motion(self, action, settings=None, auto=False):
        with self.lock:
            if auto and not self.auto_servo_armed:
                raise ValueError('Automatic initialization no longer armed.')
            if action == 'cancel':
                self.auto_servo_armed=False
                self.cancel_id=secrets.token_hex(8)
                self.pending = (time.monotonic(), {'action':'cancel','id':self.cancel_id})
                self.data['mission'] = {**self.data['mission'], 'phase':'Stopping', 'ready':False, 'detail':'Stop requested.'}
                return
            now=time.monotonic()
            d=self.data
            if (d['ssh']!='Connected' or d['phase']!='Monitoring' or d['last_pong'] is None
                    or now-d['last_pong']>self.cfg['exploration']['link_timeout']
                    or d['last_report'] is None or now-d['last_report']>self.cfg['exploration']['link_timeout']
                    or not d['mission'].get('ready') or self.pending is not None
                    or d['mission'].get('phase') in Retrieval.ACTIVE|{'Starting','Stopping'}):
                raise ValueError('Robot is not ready or a step is already running.')
            if d['mission'].get('full_active'):
                raise ValueError('Complete or stop the full mission before starting another operation.')
            for k in ('scan','odom'):
                if d['sensors'].get(k,{}).get('status')!='Receiving':
                    raise ValueError('Both sensors must be receiving data.')
            if action=='ball_calibrate':
                if not isinstance(settings,dict) or set(settings)!={'slot','distance'}: raise ValueError('Supply ball profile and distance.')
                step='ball'; selected={'slot':profile_slot(settings['slot'],self.ball_cfg),
                                       'distance':number(settings['distance'],*self.ball_cfg['calibration_distance_limits'])}
                self.data['map']=None
            elif action=='observe':
                if not isinstance(settings,dict) or set(settings)!={'slot','motion'}: raise ValueError('Supply observation settings and profile.')
                slot=profile_slot(settings['slot'],self.ball_cfg)
                profile=validate_profile(self.ball_profiles.get(slot),self.ball_cfg)
                valid=validate_observation(self.cfg['observation'],settings['motion'])
                if not valid['manual'] and not d['mission'].get('observation_uses_saved'):
                    raise ValueError('No valid saved user pose; use a measured standalone test.')
                values={k:valid[k] for k in self.cfg['observation']['limits']}
                save_section_settings(ROOT/'config.toml','observation',values)
                self.cfg['observation'].update(values)
                step='observe'; selected={'profile':profile,'motion':{**values,'manual':valid['manual']}}
                self.data['map']=None
            elif action=='search':
                if not isinstance(settings,dict) or set(settings)!={'slot','motion'}: raise ValueError('Supply search settings and profile.')
                slot=profile_slot(settings['slot'],self.ball_cfg)
                profile=validate_profile(self.ball_profiles.get(slot),self.ball_cfg)
                valid=validate_search(self.cfg['search'],settings['motion'])
                if not valid['manual'] and not d['mission'].get('search_uses_saved'):
                    raise ValueError('No valid saved observation pose; use standalone test.')
                values={k:valid[k] for k in self.cfg['search']['limits']}
                save_section_settings(ROOT/'config.toml','search',values)
                self.cfg['search'].update(values)
                step='search'; selected={'profile':profile,'motion':{**values,'manual':valid['manual']}}
                self.data['map']=None
            elif action=='full':
                if not isinstance(settings,dict) or set(settings) not in ({'slot','user_distance'},{'slot','user_distance','radius'}): raise ValueError('Supply saved profile, measured user distance and optional mission radius.')
                if not d['mission'].get('deploy_ready'): raise ValueError('Initialize detached servo before starting the full mission.')
                slot=profile_slot(settings['slot'],self.ball_cfg)
                profile=validate_profile(self.ball_profiles.get(slot),self.ball_cfg)
                e={**self.settings,'user_distance':settings['user_distance'],'radius':settings.get('radius',self.settings['radius'])}
                valid=validated_settings(self.cfg['exploration'],e)
                selected={'profile':profile,'exploration':{k:valid[k] for k in self.cfg['exploration']['limits']},
                          'deployment':self.deploy_settings.copy(),
                          'observation':{**{k:self.cfg['observation'][k] for k in self.cfg['observation']['limits']},'manual':False},
                          'search':{**{k:self.cfg['search'][k] for k in self.cfg['search']['limits']},'manual':False}}
                step='full'; self.data['map']=None
            elif action=='retrieve':
                if not isinstance(settings,dict) or set(settings)!={'slot','deployment'}: raise ValueError('Supply saved profile and deployment settings.')
                if not d['mission'].get('deploy_ready'): raise ValueError('Initialize detached servo before a new test.')
                slot=profile_slot(settings['slot'],self.ball_cfg)
                profile=validate_profile(self.ball_profiles.get(slot),self.ball_cfg)
                valid=validate_deployment(self.cfg['deployment'],settings['deployment'])
                selected={'profile':profile,'deployment':{k:valid[k] for k in self.cfg['deployment']['limits']}}
                step='retrieve'; self.data['map']=None
            elif action in ('collect','deliver'):
                if settings!={} or not d['mission'].get('retrieval_'+action+'_ready'): raise ValueError('No valid previous test stage; confirm current setup.')
                step=action; selected={}
            elif action=='dock':
                if not isinstance(settings,dict) or set(settings)!={'manual','deployment'} or not isinstance(settings['manual'],bool): raise ValueError('Supply docking test choice and deployment settings.')
                if settings['manual']:
                    if settings['deployment']=={} and d['mission'].get('dock_retry_ready'):
                        selected={'manual':True,'deployment':{}}
                    else:
                        if not d['mission'].get('deploy_ready'): raise ValueError('Initialize servo before a new standalone test, or select the available saved retry.')
                        valid=validate_deployment(self.cfg['deployment'],settings['deployment'])
                        selected={'manual':True,'deployment':{k:valid[k] for k in self.cfg['deployment']['limits']}}
                else:
                    if not d['mission'].get('dock_ready'): raise ValueError('No valid saved gate and successful search.')
                    selected={'manual':False,'deployment':{}}
                step='dock'
                if not (settings['manual'] and selected['deployment']=={}):
                    self.data['map']=None
            elif action=='servo_init':
                angle=validate_servo_init(self.cfg['deployment'],settings)
                if not auto:
                    save_section_settings(ROOT/'config.toml','deployment',{'servo_closed':angle})
                    self.cfg['deployment']['servo_closed']=angle
                step='servo'; selected={'angle':angle}
                self.data['map']=None
            elif action=='deploy':
                validate_servo_open(self.cfg['deployment'],d['mission'].get('servo_initialized_angle'))
                if not d['mission'].get('deploy_ready'): raise ValueError('Deployment is not ready; check sensors and previous processes.')
                valid=validate_deployment(self.cfg['deployment'],settings)
                self.deploy_settings={k:valid[k] for k in self.cfg['deployment']['limits']}
                save_section_settings(ROOT/'config.toml','deployment',self.deploy_settings)
                step='deploy'; selected=self.deploy_settings.copy()
                if not d['mission'].get('deploy_uses_exploration'):
                    self.data['map']=None
            else:
                valid=validated_settings(self.cfg['exploration'],settings)
                self.settings={k:valid[k] for k in self.cfg['exploration']['limits']}
                save_exploration_settings(ROOT/'config.toml',self.settings)
                step='explore'; selected=self.settings.copy()
                self.data['map']=None
            self.auto_servo_armed=False
            command={'action':'start','step':step,'id':secrets.token_hex(8),'settings':selected,
                     'camera_brightness':self.cfg['deployment']['camera_brightness']}
            self.pending=(now,command)
            self.preview=None
            self.cancel_id=None
            self.data['mission']=dict(phase='Starting',detail='Start requested.',ready=False,id=command['id'],step=step)

    def try_auto_servo(self):
        # One startup initialization. Never rearm on reconnect.
        with self.lock:
            if not self.auto_servo_armed or not self.data['mission'].get('ready'):
                return
            angle=self.cfg['deployment']['servo_closed']
        try:
            self.request_motion('servo_init',{'angle':angle},auto=True)
        except (ValueError,OSError):
            return
        self.log(f'Startup servo initialization requested: {angle:g} degrees.')

    def pop_motion(self):
        with self.lock:
            pending,self.pending=self.pending,None
            if pending is None:
                return None
            stamp,command=pending
            if command['action']=='start' and time.monotonic()-stamp>self.cfg['exploration']['link_timeout']:
                self.data['mission']=dict(phase='Stopped',detail='Start request expired; click Start again.',ready=False,id=command['id'])
                return None
            return command

    def reset_motion(self):
        with self.lock:
            self.auto_servo_armed=False
            self.pending=None
            self.cancel_id=None
            self.preview=None
            self.data['mission']=dict(phase='Stopped',detail='Connection closed; no automatic restart.',ready=False,id=None)

    def remote_mission(self, mission):
        if not mission:
            return
        with self.lock:
            local=self.data['mission']
            # Old periodic reports must not re-enable Start before the remote acknowledges it.
            if local['phase']=='Starting' and local['id']!=mission.get('id'):
                return
            if local['phase']=='Stopping' and (mission.get('cancel_ack')!=self.cancel_id or mission.get('stopping') or mission.get('phase') in Retrieval.ACTIVE):
                return
            self.data['mission']=mission
            if (mission.get('step')=='ball' and mission.get('phase')=='Complete'
                    and mission.get('id')!=self.last_profile_id):
                self.last_profile_id=mission.get('id')
                self.profile_save_error=None
                try:
                    profile=validate_profile(mission.get('ball_result'),self.ball_cfg)
                    profiles={**self.ball_profiles,profile['slot']:profile}
                    tmp=self.profile_path.with_suffix('.tmp')
                    tmp.write_text(json.dumps(profiles,indent=2,allow_nan=False))
                    os.replace(tmp,self.profile_path)
                    self.ball_profiles=profiles
                except (OSError,ValueError,TypeError,KeyError) as exc:
                    self.profile_save_error='Ball profile not saved: '+str(exc)
                    self.logs.append(self.profile_save_error)
            if mission.get('step')=='ball' and mission.get('phase')=='Complete' and mission.get('id')==self.last_profile_id and self.profile_save_error:
                self.data['mission']={**mission,'phase':'Stopped','detail':self.profile_save_error}

    def remote_map(self, snapshot):
        with self.lock:
            if snapshot and snapshot.get('id')==self.data['mission'].get('id'):
                self.data['map']=snapshot
                self.data['map_received_at']=time.monotonic()

    def log(self, msg):
        with self.lock:
            self.logs.append(time.strftime('%H:%M:%S') + '  ' + str(msg).strip()[:500])

    def snapshot(self):
        with self.lock:
            result = dict(self.data)
            now = time.monotonic()
            for key in ('last_report', 'last_pong'):
                stamp = result.pop(key)
                result[key + '_age'] = None if stamp is None else round(now - stamp, 1)
            stamp=result.pop('map_received_at',None)
            result['map_age']=None if stamp is None else round(now-stamp,1)
            result['link_timeout']=self.cfg['exploration']['link_timeout']
            result['map_interval']=self.cfg['exploration']['map_report_interval']
            result['logs'] = list(self.logs)
            result['settings'] = self.settings.copy()
            result['limits'] = self.cfg['exploration']['limits']
            result['deploy_settings']=self.deploy_settings.copy()
            result['deploy_limits']=self.cfg['deployment']['limits']
            result['preview_fps']=self.cfg['deployment']['preview_fps']
            result['camera_brightness']=self.cfg['deployment']['camera_brightness']
            result['preview_seq']=None if self.preview is None else self.preview[1]
            result['servo_angles']=[self.cfg['deployment']['servo_closed'],self.cfg['deployment']['servo_open']]
            result['servo_init_limits']=self.cfg['deployment']['servo_init_limits']
            result['ball_profiles']=dict(self.ball_profiles)
            result['ball_slots']=self.ball_cfg['profile_slots']
            result['ball_distance']=self.ball_cfg['calibration_distance']
            result['ball_distance_limits']=self.ball_cfg['calibration_distance_limits']
            result['observation_settings']={k:self.cfg['observation'][k] for k in self.cfg['observation']['limits']}
            result['observation_limits']=self.cfg['observation']['limits']
            result['search_settings']={k:self.cfg['search'][k] for k in self.cfg['search']['limits']}
            result['search_limits']=self.cfg['search']['limits']
            result['control_token'] = self.token
            return result


def load_config(path, ip=None):
    with path.open('rb') as file:
        cfg = tomllib.load(file)
    if ip:
        cfg['robot']['ip'] = ip
    ipaddress.IPv4Address(cfg['robot']['ip'])
    validate_camera_brightness(cfg['deployment']['camera_brightness'])
    if cfg['connection']['remote_watchdog'] <= cfg['connection']['heartbeat_timeout']:
        raise ValueError('remote_watchdog must be greater than heartbeat_timeout')
    if cfg['connection']['heartbeat_interval'] >= cfg['connection']['heartbeat_timeout']:
        raise ValueError('heartbeat_interval must be smaller than heartbeat_timeout')
    return cfg


def save_exploration_settings(path, values):
    save_section_settings(path,'exploration',values)

def save_section_settings(path,section_name,values):
    # Preserve the existing config and comments. Only edit approved dashboard fields.
    import re
    text=path.read_text(encoding='utf-8')
    header=f'[{section_name}]\n'; limits=f'[{section_name}.limits]'
    section,rest=text.split(header,1)
    editable,tail=rest.split(limits,1)
    for key,val in values.items():
        editable,n=re.subn(r'(?m)^'+re.escape(key)+r'\s*=.*$',f'{key} = {val:g}',editable,count=1)
        if n!=1:
            raise ValueError('Missing exploration setting: '+key)
    tmp=path.with_suffix('.tmp')
    tmp.write_text(section+header+editable+limits+tail,encoding='utf-8')
    os.replace(tmp,path)


def remote_path(path):
    if path.startswith('~/'):
        return '"$HOME"/' + shlex.quote(path[2:])
    return shlex.quote(path)


def monitor_command(cfg):
    robot = cfg['robot']
    # Source ROS and the overlay explicitly. Interactive bash is only needed
    # when the LiDAR model has not been configured.
    setup = remote_path(robot['ros_setup'])
    overlay = remote_path(robot['workspace_setup'])
    script = (f'source {setup} || exit 1; '
              f'if [ -f {overlay} ]; then source {overlay} || exit 1; fi; '
              f'export ROS_DOMAIN_ID={int(robot["ros_domain_id"])}; '
              f'export TURTLEBOT3_MODEL={shlex.quote(robot["model"])}; ')
    if robot['lidar_model']:
        script += f'export LDS_MODEL={shlex.quote(robot["lidar_model"])}; '
    payload = {k: cfg[k] for k in ('robot', 'connection', 'monitor', 'exploration', 'deployment', 'ball', 'observation', 'search', 'docking', 'retrieval')}
    source = ((ROOT/'exploration.py').read_text(encoding='utf-8')
              + '\nGUARD_SOURCE = ' + repr((ROOT/'velocity_guard.py').read_text(encoding='utf-8'))
              + '\nSERVO_SOURCE = ' + repr((ROOT/'gate_servo.py').read_text(encoding='utf-8'))
              + '\nCAMERA_SOURCE = ' + repr((ROOT/'ball_vision.py').read_text(encoding='utf-8')+'\n'+(ROOT/'camera_worker.py').read_text(encoding='utf-8'))
              + '\n' + (ROOT/'deployment.py').read_text(encoding='utf-8').replace('from exploration import Exploration, LocalGrid, wrap, distance, arc','')
              + '\n' + (ROOT/'ball_vision.py').read_text(encoding='utf-8')
              + '\n' + (ROOT/'observation.py').read_text(encoding='utf-8').replace('from exploration import Exploration, LocalGrid, arc, distance, wrap','').replace('from deployment import Deployment, rectangle_for','').replace('from ball_vision import number, profile_slot, validate_profile, summarize_ball, BallPresence','')
              + '\n' + (ROOT/'ball_search.py').read_text(encoding='utf-8').replace('from exploration import LocalGrid, distance, wrap, ray_cells','').replace('from observation import Observation','').replace('from ball_vision import number, validate_profile','')
              + '\n' + (ROOT/'docking.py').read_text(encoding='utf-8').replace('from exploration import LocalGrid, distance, wrap, arc','').replace('from deployment import rectangle_for, projected_progress','').replace('from ball_search import BallSearch','')
              + '\n' + (ROOT/'retrieval.py').read_text(encoding='utf-8').replace('from docking import Docking, turn_clear, leg_clear','').replace('from exploration import LocalGrid, distance, wrap, arc, validated_settings','').replace('from ball_search import confirmed_ball, estimate_ball, validate_search','').replace('from ball_vision import number, validate_profile','').replace('from deployment import projected_progress, validate_deployment, validate_servo_open','').replace('from observation import validate_observation','')
              + '\n' + (ROOT/'robot_monitor.py').read_text(encoding='utf-8'))
    # Keep the SSH shell argument below Linux MAX_ARG_STRLEN as the project grows.
    packed=base64.b64encode(zlib.compress(source.encode('utf-8'))).decode('ascii')
    loader=f"import base64,zlib; exec(compile(zlib.decompress(base64.b64decode({packed!r})), 'ballmate_remote.py', 'exec'))"
    script += ('exec python3 -u -c ' + shlex.quote(loader)
               + ' ' + shlex.quote(json.dumps(payload)))
    # Explicit LDS model is configured; no interactive shell is necessary.
    return ('bash -c ' if robot['lidar_model'] else 'bash -ic ') + shlex.quote(script)


def command(client, text, timeout, password=None):
    """Run a short remote command with bounded reading and no PTY."""
    transport = client.get_transport()
    channel = transport.open_session(timeout=timeout)
    channel.settimeout(timeout)
    try:
        channel.exec_command(text)
        if password is not None:
            channel.sendall((password + '\n').encode())
        channel.shutdown_write()
        end = time.monotonic() + timeout
        out, err = bytearray(), bytearray()
        while time.monotonic() < end:
            if channel.recv_ready():
                out.extend(channel.recv(65536))
            if channel.recv_stderr_ready():
                err.extend(channel.recv_stderr(65536))
            if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                return channel.recv_exit_status(), out.decode(errors='replace').strip(), err.decode(errors='replace').strip()
            time.sleep(0.01)
        raise TimeoutError('Remote command timed out')
    finally:
        channel.close()


def measure_clock(client, cfg):
    samples = []
    for _ in range(cfg['samples']):
        start_wall, start_mono = time.time(), time.monotonic()
        code, out, err = command(client, 'date +%s.%N', cfg['command_timeout'])
        rtt = time.monotonic() - start_mono
        if code != 0:
            raise RuntimeError(err or 'Cannot read robot clock')
        if rtt <= cfg['max_sample_rtt']:
            offset = float(out) - (start_wall + rtt / 2)
            samples.append((rtt, offset))
    if not samples:
        raise RuntimeError('Clock check inconclusive: SSH round-trip too slow')
    rtt, offset = min(samples)
    return offset, rtt


def sync_clock(client, cfg, password, state):
    """Check clocks before bringup; never change NTP configuration."""
    clock = cfg['clock']
    result = dict(status='Checking', offset_s=None, rtt_ms=None, ntp='unknown', action='None')
    state.update(clock=dict(result))
    try:
        code, out, _ = command(client, 'timedatectl show -p NTPSynchronized --value', clock['command_timeout'])
        if code == 0 and out in ('yes', 'no'):
            result['ntp'] = out
        offset, rtt = measure_clock(client, clock)
        result.update(offset_s=round(offset, 3), rtt_ms=round(rtt*1000, 1))
        if abs(offset) <= clock['max_offset']:
            result['status'] = 'Within tolerance'
        elif result['ntp'] == 'yes':
            result['status'] = 'Mismatch: check PC clock (robot NTP synchronized)'
        elif clock['allow_pc_fallback']:
            state.log('Robot clock differs; attempting one-time correction from PC clock.')
            # Date is set only once per session, before starting our bringup.
            target = time.time() + rtt / 2
            # Hold the same lock as the ROS monitor/velocity guard. Never step
            # the clock if the known hardware driver is already running.
            correction = ('if pgrep -x turtlebot3_ros >/dev/null || pgrep -x ld08_driver >/dev/null; '
                          'then echo "Bringup already running; clock not changed" >&2; exit 1; fi; '
                          f"exec sudo -S -p '' date -u -s @{target:.6f}")
            code, _, err = command(client, 'flock -n "$HOME/.ballmate.lock" bash -c '+shlex.quote(correction),
                                   clock['command_timeout'], password=password)
            if code != 0:
                raise RuntimeError('Clock correction denied: ' + err)
            result['action'] = 'Set once from PC clock'
            offset, rtt = measure_clock(client, clock)
            result.update(offset_s=round(offset, 3), rtt_ms=round(rtt*1000, 1))
            result['status'] = 'Corrected; verified' if abs(offset) <= clock['max_offset'] else 'Correction not within tolerance'
        else:
            result['status'] = 'Mismatch; automatic correction disabled'
    except Exception as exc:
        result['status'] = 'Clock check failed: ' + str(exc)
    state.update(clock=result)
    state.log('Clock: ' + result['status'])


def open_ssh(cfg, password):
    import paramiko

    class ConfirmHost(paramiko.MissingHostKeyPolicy):
        def missing_host_key(self, client, hostname, key):
            import base64
            fingerprint = base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip('=')
            print(f'\nNew SSH host {hostname}, {key.get_name()} SHA256:{fingerprint}')
            if input('Verify the robot fingerprint, then type yes to trust: ').strip().lower() != 'yes':
                raise PermissionError('SSH host key not accepted')
            client.get_host_keys().add(hostname, key.get_name(), key)
            client.save_host_keys(str(ROOT / 'known_hosts'))

    client = paramiko.SSHClient()
    try:
        client.load_system_host_keys()
        known = ROOT / 'known_hosts'
        if known.exists():
            client.load_host_keys(str(known))
        client.set_missing_host_key_policy(ConfirmHost())
        robot, conn = cfg['robot'], cfg['connection']
        client.connect(robot['ip'], port=robot['ssh_port'], username=robot['username'], password=password,
                       look_for_keys=False, allow_agent=False, timeout=conn['ssh_timeout'],
                       banner_timeout=conn['ssh_timeout'], auth_timeout=conn['ssh_timeout'])
        client.get_transport().set_keepalive(conn['ssh_keepalive'])
        return client
    except BaseException:
        client.close()
        raise


def preview_worker(client,cfg,state,done):
    """Fetch latest ROS JPEG via a separate SSH/SFTP channel, never queue frames."""
    import re
    sftp=None; last=None
    try:
        while not done.is_set():
            with state.lock:
                m=state.data['mission'].copy()
            ident=m.get('id'); frame=m.get('frame') or {}; seq=frame.get('seq')
            if m.get('step') not in ('deploy','ball','observe','search','dock','retrieve') or not isinstance(ident,str) or not re.fullmatch('[a-f0-9]{16}',ident) or seq is None:
                done.wait(.2); continue
            key=(ident,seq,m.get('step')=='deploy' and bool(m.get('calibration')))
            if key==last and not m.get('camera_live'):
                done.wait(.1); continue
            try:
                if sftp is None:
                    sftp=client.open_sftp(); sftp.get_channel().settimeout(2.)
                base='.cache/ballmate/deployment/'+ident+'/'
                final=m.get('step')=='deploy' and bool(m.get('calibration'))
                path=base+('reference.jpg' if final else 'frame.bin')
                with sftp.open(path,'rb') as file:
                    raw=file.read(cfg['deployment']['jpeg_max_bytes']+10000)
                if final:
                    jpeg=raw; actual=seq; detection=m['calibration']['reference_frame_detection']
                else:
                    meta,jpeg=raw.split(b'\n',1); parsed=json.loads(meta); actual=parsed['seq']; detection=parsed.get('detection')
                if len(jpeg)>cfg['deployment']['jpeg_max_bytes'] or not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
                    raise ValueError('Invalid preview JPEG')
                with state.lock:
                    if state.data['mission'].get('id')==ident:
                        state.preview=(ident,actual,jpeg,time.monotonic(),detection,final)
                last=key
            except Exception:
                if sftp is not None:
                    try: sftp.close()
                    except Exception: pass
                    sftp=None
                done.wait(.5)
            done.wait(1/cfg['deployment']['preview_fps'])
    finally:
        if sftp is not None:
            try: sftp.close()
            except Exception: pass


def monitor(client, cfg, state, stop):
    conn = cfg['connection']
    channel = client.get_transport().open_session(timeout=conn['ssh_timeout'])
    channel.settimeout(conn['ssh_timeout'])
    channel.exec_command(monitor_command(cfg))
    buffers = {False: b'', True: b''}
    last_pong = last_report = time.monotonic()
    next_ping = 0.0
    sent = {}
    token = 0
    remote_monotonic = None
    has_report = False
    state.update(phase='Starting ROS monitor')
    preview_done=threading.Event()
    preview_thread=threading.Thread(target=preview_worker,args=(client,cfg,state,preview_done),daemon=True)
    preview_thread.start()
    try:
        while not stop.is_set():
            now = time.monotonic()
            if now >= next_ping:
                token += 1
                sent[str(token)] = now
                ping=f'ping {token}\n'
                # Do not renew motion permission unless both status and heartbeat came back.
                if remote_monotonic is not None and has_report and now-last_report<cfg['exploration']['link_timeout'] and now-last_pong<cfg['exploration']['link_timeout']:
                    ping+=f'permit {remote_monotonic}\n'
                channel.sendall(ping.encode())
                next_ping = now + conn['heartbeat_interval']
                sent = {k: v for k, v in sent.items() if now-v < conn['heartbeat_timeout']*2}
            motion = state.pop_motion()
            if motion is not None:
                if motion['action']=='start':
                    if remote_monotonic is None or now-last_pong>cfg['exploration']['link_timeout'] or now-last_report>cfg['exploration']['link_timeout']:
                        state.reset_motion()
                        continue
                    motion['expires']=remote_monotonic+cfg['exploration']['link_timeout']
                channel.sendall(('mission '+json.dumps(motion)+'\n').encode())
            for stderr in (False, True):
                ready = channel.recv_stderr_ready if stderr else channel.recv_ready
                recv = channel.recv_stderr if stderr else channel.recv
                # Bound each pass so verbose logs cannot starve heartbeats.
                if not ready():
                    continue
                chunk = recv(65536)
                if not chunk:
                    continue
                buffers[stderr] += chunk
                while b'\n' in buffers[stderr]:
                    raw, buffers[stderr] = buffers[stderr].split(b'\n', 1)
                    line = raw.decode(errors='replace').strip()
                    if not stderr and line.startswith(PREFIX):
                        msg = json.loads(line[len(PREFIX):])
                        if msg['kind'] == 'pong':
                            start = sent.pop(msg['token'], None)
                            if start is not None:
                                last_pong = time.monotonic()
                                remote_monotonic = msg.get('robot_monotonic')
                                state.update(last_pong=last_pong, rtt_ms=round((last_pong-start)*1000, 1))
                        elif msg['kind'] == 'status':
                            last_report = time.monotonic()
                            has_report = True
                            state.update(phase='Monitoring', bringup=msg['bringup'], sensors=msg['sensors'],
                                         domain=msg['domain'], lidar=msg['lidar'], last_report=last_report)
                            state.remote_mission(msg.get('mission'))
                        elif msg['kind'] == 'mission':
                            state.remote_mission(msg['mission'])
                        elif msg['kind'] == 'map':
                            state.remote_map(msg.get('map'))
                        elif msg['kind'] == 'error':
                            state.log(msg['message'])
                            raise RuntimeError(msg['message'])
                    elif line:
                        state.log(line)
                if len(buffers[stderr]) > 65536:
                    state.log('Oversized remote log line discarded')
                    buffers[stderr] = b''
            if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                raise RuntimeError(f'ROS monitor exited ({channel.recv_exit_status()}); see robot log')
            now = time.monotonic()
            timeout=conn['heartbeat_timeout'] if has_report else conn['startup_timeout']
            if now-last_pong > timeout or now-last_report > timeout:
                raise TimeoutError('ROS monitor heartbeat/report timed out')
            stop.wait(0.03)
    finally:
        preview_done.set()
        state.reset_motion()
        if stop.is_set() and not channel.closed:
            try:
                channel.sendall(b'stop\n')
                channel.shutdown_write()
                deadline = time.monotonic() + cfg['monitor']['shutdown_grace']*2 + 1
                while time.monotonic() < deadline and not channel.exit_status_ready():
                    if channel.recv_ready():
                        channel.recv(65536)
                    if channel.recv_stderr_ready():
                        channel.recv_stderr(65536)
                    time.sleep(0.05)
            except Exception:
                pass
        channel.close()


def worker(cfg, password, state, stop):
    import paramiko
    conn = cfg['connection']
    delay = conn['retry_initial']
    attempt = 0
    while not stop.is_set():
        client = None
        attempt += 1
        state.update(ssh='Connecting', phase='Opening SSH', attempts=attempt, bringup='Unknown',
                     sensors={}, last_report=None, last_pong=None, rtt_ms=None, domain=None, lidar=None, clock={})
        state.log(f'SSH attempt {attempt}: {cfg["robot"]["ip"]}')
        try:
            client = open_ssh(cfg, password)
            state.update(ssh='Connected', phase='Checking robot clock')
            sync_clock(client, cfg, password, state)
            if not stop.is_set():
                monitor(client, cfg, state, stop)
        except (paramiko.AuthenticationException, paramiko.BadHostKeyException, PermissionError) as exc:
            state.log(str(exc))
            state.update(ssh='Blocked', phase='Authentication / host verification failed; restart to retry',
                         bringup='Unknown', sensors={}, last_report=None, last_pong=None)
            return
        except Exception as exc:
            state.log(str(exc))
            if state.snapshot()['phase'] == 'Monitoring':
                delay = conn['retry_initial']
            state.update(ssh='Disconnected', phase=f'Reconnecting in {delay:g} s', bringup='Unknown',
                         sensors={}, last_report=None, last_pong=None, rtt_ms=None)
        finally:
            if client is not None:
                client.close()
        if stop.wait(delay):
            break
        delay = min(delay*2, conn['retry_max'])
    state.update(ssh='Disconnected', phase='Stopped', sensors={}, bringup='Unknown')


def make_server(cfg, state):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.headers.get('Host','') not in {f'127.0.0.1:{self.server.server_port}',f'localhost:{self.server.server_port}'}:
                self.send_error(403); return
            path = self.path.split('?', 1)[0]
            if path == '/api/status':
                body = json.dumps(state.snapshot()).encode()
                kind = 'application/json; charset=utf-8'
            elif path == '/api/preview.jpg':
                with state.lock:
                    preview=state.preview
                    current=state.data['mission'].get('id')
                if preview is None or preview[0]!=current:
                    self.send_error(404); return
                body=preview[2]; kind='image/jpeg'
            elif path == '/':
                body = (ROOT / 'dashboard.html').read_text(encoding='utf-8').replace(
                    '__REFRESH_MS__', str(int(cfg['dashboard']['refresh_ms']))).encode()
                kind = 'text/html; charset=utf-8'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', kind)
            if path=='/api/preview.jpg':
                self.send_header('X-BallMate-Frame',str(preview[1]))
                self.send_header('X-BallMate-Reference','yes' if preview[5] else 'no')
                self.send_header('X-BallMate-Funnel',json.dumps(preview[4],allow_nan=False,separators=(',',':')))
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            # Controls are local only; no cross-origin browser commands.
            host=self.headers.get('Host','')
            port=self.server.server_port
            allowed={f'127.0.0.1:{port}',f'localhost:{port}'}
            origin=self.headers.get('Origin')
            if (self.path!='/api/motion' or host not in allowed
                    or (origin is not None and origin!=f'http://{host}')
                    or self.headers.get('X-BallMate-Token')!=state.token
                    or self.headers.get('Content-Type','').split(';')[0]!='application/json'):
                self.send_error(403); return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=4096: raise ValueError('Invalid request length.')
                self.connection.settimeout(3)
                data=json.loads(self.rfile.read(length))
                if data.get('action')=='camera_brightness':
                    state.save_camera_brightness(data['settings'])
                elif data.get('action') in ('start','deploy','servo_init','ball_calibrate','observe','search','dock','retrieve','collect','deliver','full') and data.get('confirmed') is True:
                    state.request_motion(data['action'],data['settings'])
                elif data.get('action')=='cancel':
                    state.request_motion('cancel')
                else: raise ValueError('Start requires confirmed measurements and clear starting area.')
                code,result=200,{'ok':True}
            except (ValueError,KeyError,TypeError,AttributeError,OSError) as exc:
                code,result=400,{'ok':False,'error':str(exc)}
            body=json.dumps(result).encode()
            self.send_response(code); self.send_header('Content-Type','application/json'); self.send_header('Content-Length',str(len(body))); self.end_headers(); self.wfile.write(body)

        def log_message(self, *_):
            pass
    return ThreadingHTTPServer((cfg['dashboard']['host'], cfg['dashboard']['port']), Handler)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ip', help='Override robot IP for this run')
    args = parser.parse_args()
    cfg = load_config(ROOT / 'config.toml', args.ip)
    if not args.ip:
        ip = input(f'Robot IP [{cfg["robot"]["ip"]}]: ').strip()
        if ip:
            cfg = load_config(ROOT / 'config.toml', ip)
    password = getpass.getpass(f'SSH password for {cfg["robot"]["username"]}: ')
    if not password:
        raise SystemExit('Password is required')
    state = State(cfg)
    print('Startup servo initialization is automatic. Keep gates detached, linkage clear and robot stationary.')
    stop = threading.Event()
    server = make_server(cfg, state)
    url = f'http://{cfg["dashboard"]["host"]}:{server.server_port}'
    web_thread = threading.Thread(target=server.serve_forever, daemon=True)
    robot_thread = threading.Thread(target=worker, args=(cfg, password, state, stop), daemon=True)
    web_thread.start()
    print(f'BallMate dashboard: {url}\nPress Ctrl+C to stop.')
    robot_thread.start()
    webbrowser.open(url)
    try:
        while not stop.wait(0.5):
            state.try_auto_servo()
    except KeyboardInterrupt:
        print('\nStopping BallMate...')
    finally:
        stop.set()
        server.shutdown()
        server.server_close()
        robot_thread.join(timeout=cfg['monitor']['shutdown_grace']*2 + cfg['connection']['ssh_timeout'] + 2)
        print('Dashboard stopped.')


if __name__ == '__main__':
    main()
