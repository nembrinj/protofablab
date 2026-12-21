"""ROS monitor and local exploration. Runs on the Raspberry Pi over SSH."""
import fcntl
import json
import os
import select
import signal
import subprocess
import sys
import time
from pathlib import Path

PREFIX = "BALLMATE_STATUS "


def emit(**data):
    print(PREFIX + json.dumps(data, allow_nan=False), flush=True)


def existing_bringup(package, launch_file):
    # Detect the standard launch command without matching our own SSH command.
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().decode(errors='replace').split('\0')
            if any(args[i:i+3] == ['launch', package, launch_file]
                   and i > 0 and Path(args[i-1]).name == 'ros2'
                   for i in range(len(args))):
                return True
        except OSError:
            continue
    return False


def main(cfg):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    robot, conn, mon = cfg['robot'], cfg['connection'], cfg['monitor']
    # Only one BallMate monitor may own the bringup on this robot.
    lock_path = Path.home() / '.ballmate.lock'
    with lock_path.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            emit(kind='error', message='Previous BallMate session is still active; waiting for its cleanup.')
            return 2
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = None
        mission = None
        process = None
        stop = False
        last_ping = time.monotonic()
        last_permission = 0.0
        stdin_buffer = b''
        started = time.monotonic()
        last_report = started
        last_map_version=None
        last_map_at=0.0
        last_map_phase=None
        mode = 'Discovering ROS publishers'
        sensors = {k: {'count': 0, 'last': None, 'previous': 0, 'stamp_age': None}
                   for k in ('scan', 'odom')}
        topics = {'scan': robot['scan_topic'], 'odom': robot['odom_topic']}

        def callback(key, msg):
            item = sensors[key]
            item['count'] += 1
            item['last'] = time.monotonic()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            item['stamp'] = stamp if stamp else None
            item['stamp_age'] = round(time.time() - stamp, 3) if stamp else None
            if mission is not None:
                mission.receive(key, msg)

        def on_signal(*_):
            nonlocal stop
            stop = True

        def poll_input():
            nonlocal last_ping, last_permission, stdin_buffer, stop
            if not select.select([sys.stdin.fileno()], [], [], 0)[0]:
                return
            chunk = os.read(sys.stdin.fileno(), 4096)
            if not chunk:
                stop = True
                return
            stdin_buffer += chunk
            while b'\n' in stdin_buffer:
                line, stdin_buffer = stdin_buffer.split(b'\n', 1)
                if line == b'stop':
                    stop = True
                elif line.startswith(b'ping '):
                    last_ping = time.monotonic()
                    emit(kind='pong', token=line[5:].decode('ascii', errors='replace'),
                         robot_time=time.time(), robot_monotonic=time.monotonic())
                elif line.startswith(b'permit '):
                    # An echo of our own monotonic time proves the PC recently received data.
                    try: stamp = float(line[7:])
                    except ValueError: continue
                    if 0 <= time.monotonic()-stamp <= cfg['exploration']['link_timeout']:
                        last_permission = max(last_permission, stamp)
                elif line.startswith(b'mission '):
                    try: command = json.loads(line[8:])
                    except (ValueError,TypeError): continue
                    if not isinstance(command,dict): continue
                    if mission is None:
                        continue
                    if command.get('action') == 'cancel':
                        mission.abort('Stopped by user.')
                        mission.cancel_ack=command.get('id')
                    elif command.get('action') == 'start':
                        if mission.phase in mission.ACTIVE:
                            emit(kind='mission', mission=mission_status())
                            continue
                        try:
                            if not time.monotonic() <= command['expires']:
                                raise ValueError('Start request expired in transit.')
                            mission.deploy_base['camera_brightness']=validate_camera_brightness(command['camera_brightness'])
                            if command.get('step')=='servo':
                                mission.start_servo(command['settings'],command['id'],last_permission)
                            elif command.get('step')=='deploy':
                                mission.start_deploy(command['settings'], command['id'], last_permission)
                            elif command.get('step')=='ball':
                                mission.start_ball(command['settings'],command['id'],last_permission)
                            elif command.get('step')=='observe':
                                mission.start_observe(command['settings'],command['id'],last_permission)
                            elif command.get('step') in ('retrieve','collect','deliver','full'):
                                method={'retrieve':mission.start_retrieval,'collect':mission.start_collect,'deliver':mission.start_deliver,'full':mission.start_full}[command['step']]
                                method(command['settings'],command['id'],last_permission)
                            elif command.get('step')=='dock':
                                mission.start_docking(command['settings'],command['id'],last_permission)
                            elif command.get('step')=='search':
                                mission.start_search(command['settings'],command['id'],last_permission)
                            else:
                                mission.start(command['settings'], command['id'], last_permission)
                        except Exception as exc:
                            mission.command_id = command.get('id')
                            if command.get('step')=='servo':
                                mission.servo_detail='Initialization rejected: '+str(exc)
                            elif command.get('step')=='deploy' and mission.step=='explore' and mission.phase=='Complete':
                                mission.detail='Deployment rejected: '+str(exc)
                            elif command.get('step') in ('retrieve','collect','deliver','full'):
                                if mission.phase in mission.ACTIVE: mission.finish('Stopped',str(exc))
                                else:
                                    mission.clear_retrieval(); mission.step='retrieve'; mission.phase='Stopped'; mission.detail=str(exc)
                                    if command.get('step')=='full': mission.full_terminal='stopped'
                            elif command.get('step')=='dock':
                                if mission.phase in mission.ACTIVE:
                                    mission.finish('Stopped',str(exc))
                                else:
                                    mission.step='dock'; mission.phase='Stopped'; mission.detail=str(exc)
                                    if mission.dock_retry is None:
                                        mission.dock_result=None; mission.dock_test=False
                                    mission.frame=None; mission.camera_live=False
                            elif command.get('step') in ('ball','observe','search'):
                                if mission.phase in mission.ACTIVE:
                                    mission.finish('Stopped',str(exc))
                                else:
                                    mission.step=command['step']; mission.phase='Stopped'; mission.detail=str(exc)
                                    mission.ball_result=None; mission.obs_result=None; mission.search_result=None; mission.search_stats=None; mission.frame=None; mission.camera_live=False
                            else:
                                mission.finish('Stopped', str(exc))
                    emit(kind='mission', mission=mission_status())
            if len(stdin_buffer) > 4096:
                stdin_buffer = b''

        def live():
            poll_input()
            return not stop and time.monotonic() - last_ping < conn['remote_watchdog']

        def mission_status():
            result = mission.status()
            result['ready'] = (result['ready'] and time.monotonic()-last_permission <= cfg['exploration']['link_timeout']
                               and mode.startswith(('Bringup launched','Existing ROS'))
                               and all(node.count_publishers(t)==1 for t in topics.values()))
            result['deploy_ready']=bool(result.get('deploy_ready') and result['ready'])
            result['dock_retry_ready']=bool(result.get('dock_retry_ready') and result['ready'])
            for key in ('retrieval_collect_ready','retrieval_deliver_ready'):
                result[key]=bool(result.get(key) and result['ready'])
            return result

        def report(now):
            nonlocal last_report,last_map_at,last_map_version,last_map_phase
            elapsed = max(now - last_report, 0.001)
            result = {}
            for key, item in sensors.items():
                age = None if item['last'] is None else now - item['last']
                if age is None:
                    status = 'Waiting' if now - started < mon['sensor_startup_grace'] else 'No data'
                else:
                    status = 'Receiving' if age <= mon['sensor_stale_after'] else 'Stale'
                result[key] = dict(status=status, count=item['count'],
                                   hz=round((item['count']-item['previous'])/elapsed, 1),
                                   age=None if age is None else round(age, 2),
                                   header_age=None if item.get('stamp') is None else round(time.time()-item['stamp'],3),
                                   publishers=node.count_publishers(topics[key]))
                item['previous'] = item['count']
            display_mode=mode
            if mode.startswith(('Bringup launched','Existing ROS')) and not all(v['status']=='Receiving' and v['publishers']==1 for v in result.values()):
                display_mode='Waiting for both sensor publishers'
            emit(kind='status', bringup=display_mode, sensors=result,
                 domain=os.environ.get('ROS_DOMAIN_ID'), lidar=os.environ.get('LDS_MODEL', 'unset'),
                 mission=mission_status() if mission is not None else None)
            last_report = now
            if mission is not None:
                terminal=mission.phase in ('Stopped','Complete')
                if now-last_map_at>=cfg['exploration']['map_report_interval'] or (terminal and last_map_phase!=mission.phase):
                    if mission.grid is not None and (not terminal or last_map_phase!=mission.phase) or mission.last_map_snapshot is not None:
                        snapshot=mission.map_snapshot()
                        key=(snapshot['id'],snapshot['version']) if snapshot else None
                        if key and key!=last_map_version:
                            emit(kind='map',map=snapshot)
                            last_map_version=key
                    last_map_at=now
                last_map_phase=mission.phase

        signal.signal(signal.SIGTERM, on_signal)
        signal.signal(signal.SIGHUP, on_signal)
        signal.signal(signal.SIGINT, on_signal)
        try:
            node = Node('ballmate_connection_monitor')
            mission = Retrieval(node, cfg['exploration'], GUARD_SOURCE, cfg['deployment'], SERVO_SOURCE, CAMERA_SOURCE, cfg['ball'], cfg['observation'], search_cfg=cfg['search'], dock_cfg=cfg['docking'], retrieval_cfg=cfg['retrieval'])
            mission.lock_fd=lock.fileno()
            qos = QoSProfile(depth=mon['qos_depth'], history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            node.create_subscription(LaserScan, topics['scan'], lambda msg: callback('scan', msg), qos)
            node.create_subscription(Odometry, topics['odom'], lambda msg: callback('odom', msg), qos)
            deadline = time.monotonic() + mon['discovery_grace']
            while time.monotonic() < deadline and live():
                rclpy.spin_once(node, timeout_sec=mon['spin_timeout'])
                now = time.monotonic()
                if now - last_report >= mon['report_interval']:
                    report(now)
            if not live():
                return 0
            if existing_bringup(robot['bringup_package'], robot['bringup_launch']) or any(
                    node.count_publishers(topic) for topic in topics.values()):
                mode = 'Existing ROS publishers / bringup (not owned)'
            else:
                if not os.environ.get('LDS_MODEL'):
                    raise RuntimeError('LDS_MODEL is unset. Set robot.lidar_model in config.toml to the real model.')
                process = subprocess.Popen(['ros2', 'launch', robot['bringup_package'], robot['bringup_launch']],
                                           stdin=subprocess.DEVNULL, stdout=sys.stderr, stderr=sys.stderr,
                                           start_new_session=True)
                mode = 'Bringup launched by BallMate'
            started = time.monotonic()
            report(started)
            while live():
                rclpy.spin_once(node, timeout_sec=mon['spin_timeout'])
                for _ in range(mon['spin_batch']):
                    rclpy.spin_once(node, timeout_sec=0)
                if process is not None and process.poll() is not None:
                    mode = f'Bringup exited (code {process.returncode})'
                    mission.abort('Bringup exited.')
                    raise RuntimeError(mode)
                counts={key:node.count_publishers(t) for key,t in topics.items()}
                mission.sensor_graph_ready=all(n==1 for n in counts.values())
                if mission.phase in mission.ACTIVE and any(n>1 for n in counts.values()):
                    mission.abort('Conflicting sensor publishers: '+str(counts))
                mission.tick(last_permission)
                now = time.monotonic()
                if now - last_report >= mon['report_interval']:
                    report(now)
            return 0
        finally:
            # Stop motion before shutting down the bringup we own.
            if mission is not None:
                try: mission.shutdown()
                except Exception as exc: emit(kind='error',message='Motion cleanup failed: '+str(exc))
            # Stop only the process group started by this session.
            if process is not None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=mon['shutdown_grace'])
                except subprocess.TimeoutExpired:
                    pass
                # The launch parent may have exited while a child remains.
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=mon['shutdown_grace'])
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    process.wait()
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        sys.exit(main(json.loads(sys.argv[1])))
    except Exception as exc:
        emit(kind='error', message=str(exc))
        raise
