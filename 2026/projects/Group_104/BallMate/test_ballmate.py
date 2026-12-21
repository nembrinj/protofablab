"""Local tests; no real robot or network credentials required."""
import json
import threading
import time
import unittest
from unittest.mock import patch
from urllib.request import urlopen

import main


class Tests(unittest.TestCase):
    def setUp(self):
        self.cfg = main.load_config(main.ROOT / 'config.toml')
        self.state = main.State(self.cfg)

    def test_camera_brightness_default_and_driver_argument(self):
        from camera_worker import camera_driver_command
        self.assertEqual(self.cfg['deployment']['camera_brightness'],128)
        self.assertIn('brightness:=128',camera_driver_command(self.cfg['deployment']))
        self.cfg['deployment']['camera_brightness']=160
        self.assertIn('brightness:=160',camera_driver_command(self.cfg['deployment']))

    def test_camera_brightness_save_http_and_next_start(self):
        import tempfile, shutil
        from pathlib import Path
        from urllib.request import Request
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);shutil.copy(main.ROOT/'config.toml',root/'config.toml')
            self.cfg['dashboard']['port']=0
            server=main.make_server(self.cfg,self.state)
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            try:
                url=f'http://127.0.0.1:{server.server_port}/api/motion'
                req=Request(url,data=json.dumps({'action':'camera_brightness','settings':{'brightness':160}}).encode(),headers={'Content-Type':'application/json','X-BallMate-Token':self.state.token})
                with patch('main.ROOT',root):
                    with urlopen(req) as response: self.assertTrue(json.load(response)['ok'])
                self.assertEqual(main.load_config(root/'config.toml')['deployment']['camera_brightness'],160)
                self.assertEqual(self.state.snapshot()['camera_brightness'],160)
                now=time.monotonic()
                self.state.update(ssh='Connected',phase='Monitoring',last_pong=now,last_report=now,mission={'phase':'Idle','ready':True},sensors={k:{'status':'Receiving'} for k in ('scan','odom')})
                self.state.request_motion('ball_calibrate',{'slot':self.cfg['ball']['profile_slots'][0],'distance':.4})
                self.assertEqual(self.state.pop_motion()['camera_brightness'],160)
            finally:
                server.shutdown();server.server_close();thread.join()

    def test_brightness_rejects_invalid_and_active_changes(self):
        from deployment import validate_camera_brightness
        for v in (-1,256,1.5,True,'128',None):
            with self.assertRaises(ValueError): validate_camera_brightness(v)
        for v in (0,255): self.assertEqual(validate_camera_brightness(v),v)
        for mission in ({'phase':'Calibrating ball'},{'phase':'Idle','full_active':True},{'phase':'Idle','stopping':True}):
            self.state.update(mission=mission)
            with patch('main.save_section_settings') as save:
                with self.assertRaises(ValueError): self.state.save_camera_brightness({'brightness':160})
                save.assert_not_called()

    def test_camera_launch_uses_latest_brightness_even_on_retry(self):
        from deployment import Deployment
        m=object.__new__(Deployment)
        m.deploy_base={**self.cfg['deployment'],'camera_brightness':160}
        m.dcfg={**self.cfg['deployment'],'camera_fps':10.0}
        m.camera_source='worker';m.camera_dir='/tmp/ballmate-test';m.lock_fd=None
        with patch('deployment.subprocess.Popen') as launch:
            m.launch_camera()
            cfg=json.loads(launch.call_args.args[0][4])
            self.assertEqual(cfg['camera_brightness'],160)
            self.assertEqual(cfg['camera_fps'],10.0)

    def test_ip_override(self):
        self.assertEqual(main.load_config(main.ROOT / 'config.toml', '192.168.1.104')['robot']['ip'], '192.168.1.104')
        with self.assertRaises(ValueError):
            main.load_config(main.ROOT / 'config.toml', 'invalid')

    def test_dashboard_and_independent_sensor_status(self):
        self.cfg['dashboard']['port'] = 0
        self.state.update(ssh='Connected', sensors={'scan': {'status': 'Stale'}, 'odom': {'status': 'Receiving'}}, last_pong=time.monotonic())
        server = main.make_server(self.cfg, self.state)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            url = f'http://127.0.0.1:{server.server_port}'
            with urlopen(url + '/api/status') as response:
                data = json.load(response)
                self.assertEqual(data['ssh'], 'Connected')
                self.assertEqual(data['sensors']['scan']['status'], 'Stale')
                self.assertEqual(data['sensors']['odom']['status'], 'Receiving')
                self.assertLess(data['last_pong_age'], 2)
            with urlopen(url) as response:
                html = response.read().decode()
                self.assertIn('BallMate', html)
                self.assertNotIn('__REFRESH_MS__', html)
        finally:
            server.shutdown()
            server.server_close()
            thread.join()

    def test_clock_within_tolerance_no_sudo(self):
        with patch('main.command', return_value=(0, 'no', '')) as cmd, patch('main.measure_clock', return_value=(0.2, 0.04)):
            main.sync_clock(None, self.cfg, 'test', self.state)
            self.assertEqual(self.state.snapshot()['clock']['status'], 'Within tolerance')
            self.assertEqual(cmd.call_count, 1)

    def test_clock_correction_and_verify(self):
        with patch('main.command', side_effect=[(0, 'no', ''), (0, '', '')]) as cmd, patch('main.measure_clock', side_effect=[(100.0, 0.04), (0.1, 0.04)]):
            main.sync_clock(None, self.cfg, 'test', self.state)
            self.assertEqual(self.state.snapshot()['clock']['status'], 'Corrected; verified')
            self.assertIn('sudo', cmd.call_args.args[1])
            self.assertNotIn('test', cmd.call_args.args[1])

    def test_clock_ntp_not_overridden(self):
        with patch('main.command', return_value=(0, 'yes', '')) as cmd, patch('main.measure_clock', return_value=(100.0, 0.04)):
            main.sync_clock(None, self.cfg, 'test', self.state)
            self.assertIn('check PC clock', self.state.snapshot()['clock']['status'])
            self.assertEqual(cmd.call_count, 1)

    def test_clock_sudo_failure_visible(self):
        with patch('main.command', side_effect=[(0, 'no', ''), (1, '', 'denied')]), patch('main.measure_clock', return_value=(100.0, 0.04)):
            main.sync_clock(None, self.cfg, 'test', self.state)
            self.assertIn('denied', self.state.snapshot()['clock']['status'])

    def test_monitor_command_roundtrip(self):
        import shlex
        outer = shlex.split(main.monitor_command(self.cfg))
        self.assertEqual(outer[:2], ['bash', '-c'])
        # Parsing shell tokens recovers the original code and configuration.
        script = outer[2].split('exec python3 -u -c ', 1)[1]
        code, payload = shlex.split(script)
        import ast, base64, zlib
        compile(code, 'robot_loader.py', 'exec')
        encoded=next(n.args[0].value for n in ast.walk(ast.parse(code)) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='b64decode')
        decoded=zlib.decompress(base64.b64decode(encoded))
        compile(decoded,'ballmate_remote.py','exec')
        self.assertIn(b'def start_servo',decoded)
        self.assertLess(len(main.monitor_command(self.cfg).encode()),131072)
        self.assertEqual(json.loads(payload)['robot']['ros_domain_id'], 104)
        self.assertNotIn('clock', json.loads(payload))

    def test_monitor_bundle_executes_without_local_project_modules(self):
        # The Pi receives one compressed source bundle, not the laptop modules.
        # Compilation alone cannot catch leftover local imports.
        import shlex, subprocess, sys, tempfile
        outer = shlex.split(main.monitor_command(self.cfg))
        loader, payload = shlex.split(outer[2].split('exec python3 -u -c ', 1)[1])
        check = ("__name__ = 'ballmate_bundle_test'\n" + loader
                 + "\nassert issubclass(Observation, Exploration)"
                 + "\nassert issubclass(Retrieval, Exploration)"
                 + "\nassert callable(main)\n")
        with tempfile.TemporaryDirectory() as folder:
            run = subprocess.run([sys.executable, '-I', '-c', check, payload],
                                 cwd=folder, capture_output=True, text=True, timeout=10)
        self.assertEqual(run.returncode, 0, run.stderr[-2000:])

    def test_no_data_does_not_drop_ssh_in_state(self):
        self.state.update(ssh='Connected', sensors={'scan': {'status': 'No data'}})
        self.assertEqual(self.state.snapshot()['ssh'], 'Connected')

    def test_monitor_receives_heartbeat_with_missing_sensor(self):
        class Channel:
            closed = False
            def __init__(self):
                self.buffer = b''
            def settimeout(self, timeout): pass
            def exec_command(self, cmd): pass
            def sendall(self, data):
                if data.startswith(b'ping '):
                    token = data.decode().strip().split()[1]
                    messages = [dict(kind='pong', token=token), dict(kind='status', bringup='Bringup launched by BallMate', domain='104', lidar='LDS-02', sensors={'scan': {'status': 'Stale'}, 'odom': {'status': 'Receiving'}})]
                    self.buffer += ''.join(main.PREFIX+json.dumps(m)+'\n' for m in messages).encode()
            def recv_ready(self): return bool(self.buffer)
            def recv(self, n):
                data, self.buffer = self.buffer[:n], self.buffer[n:]
                return data
            def recv_stderr_ready(self): return False
            def recv_stderr(self, n): return b''
            def exit_status_ready(self): return True if stop.is_set() else False
            def shutdown_write(self): pass
            def close(self): self.closed = True
        class Client:
            def get_transport(self): return self
            def open_session(self, timeout): return channel
        stop = threading.Event()
        channel = Channel()
        self.state.update(ssh='Connected')
        t = threading.Timer(0.15, stop.set)
        t.start()
        try:
            main.monitor(Client(), self.cfg, self.state, stop)
        finally:
            t.cancel()
        snapshot = self.state.snapshot()
        self.assertEqual(snapshot['sensors']['scan']['status'], 'Stale')
        self.assertEqual(snapshot['ssh'], 'Connected')
        self.assertIsNotNone(snapshot['rtt_ms'])
        self.assertTrue(channel.closed)

    def test_monitor_times_out_when_no_replies(self):
        class Channel:
            closed = False
            def settimeout(self, timeout): pass
            def exec_command(self, cmd): pass
            def sendall(self, data): pass
            def recv_ready(self): return False
            def recv(self, n): return b''
            def recv_stderr_ready(self): return False
            def recv_stderr(self, n): return b''
            def exit_status_ready(self): return False
            def close(self): self.closed = True
        class Client:
            def get_transport(self): return self
            def open_session(self, timeout): return channel
        channel = Channel()
        self.cfg['connection']['heartbeat_interval'] = 0.03
        self.cfg['connection']['heartbeat_timeout'] = 0.12
        self.cfg['connection']['startup_timeout'] = 0.12
        with self.assertRaisesRegex(TimeoutError, 'heartbeat/report'):
            main.monitor(Client(), self.cfg, self.state, threading.Event())
        self.assertTrue(channel.closed)


if __name__ == '__main__':
    unittest.main(verbosity=2)
