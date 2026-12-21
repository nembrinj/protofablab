"""Deployment logic and synthetic visual references; no ROS/GPIO hardware required."""
import json
import math
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch, Mock

import main
from exploration import LocalGrid,arc
from deployment import Deployment,projected_progress,summarize_funnel,validate_deployment,validate_servo_init,validate_servo_open
from gate_servo import angles,run as run_servo
from camera_worker import detect_funnel,header_age_allowed,LatestFrame,process_frame
from test_exploration import fill_room


def configs():
    c=main.load_config(main.ROOT/'config.toml');return c['exploration'],c['deployment']


def detection(x=176.,y=160.,r=90.):
    return dict(x=x,y=y,radius=r,diameter=2*r,area=math.pi*r*r,pixel_count=16000,
        circularity=.9,fill=.9,hsv_low=[8,140,120],hsv_median=[14,200,220],hsv_high=[20,250,255],ellipse=[180,180,0])


class SimDeployment(Deployment):
    def __init__(self,folder):
        c,d=configs();c={**c,'radius':1.5}
        super().__init__(S(),c,'',d,'','')
        self.setup_error=None;self.phase='Preparing deployment';self.step='deploy'
        self.now=100.;self.started=self.phase_since=self.now;self.p=(.75,0.,math.pi)
        self.deploy_start=self.last_pose=self.p;self.user=(0.,0.);self.grid=LocalGrid(c,self.user);fill_room(self.grid)
        self.grid.coverage=[(i*math.pi/180,True) for i in range(360)]
        self.guard_name='fake';self.graph_clear_since=None;self.velocity=(0.,0.);self.commands=[]
        self.camera_dir=str(folder);self.seq=0;self.still_since=None;self.is_fresh=True
        self.odom=S(header=S(frame_id='odom'),twist=S(twist=S(linear=S(x=0.),angular=S(z=0.))))
        self.node=S(get_publishers_info_by_topic=lambda _:[S(node_name='fake',node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')] if self.guard else [],count_subscribers=lambda _:1,count_publishers=lambda _:0)
    def pose(self):return self.p
    def fresh(self,now):return self.is_fresh
    def update_map(self):self.map_received=self.now;return True
    def send(self,v,w):self.velocity=(v,w);self.commands.append((self.phase,v,w))
    def spawn_guard(self):self.guard=S(poll=lambda:None)
    def launch_servo(self):
        until=self.now+10
        self.servo_proc=S(poll=lambda:0 if self.now>=until else None,stdin=S(fileno=lambda:12345,closed=False))
    def launch_camera(self):self.camera_proc=S(poll=lambda:None);self.camera_live=True
    def close_hardware(self):self.camera_proc=None;self.servo_proc=None;self.camera_live=False
    def read_frame(self,now):
        self.seq+=1
        self.frame=({'seq':self.seq,'received':now,'stamp':now,'width':640,'height':480,'camera_info':None,'detection':detection()},b'\xff\xd8test\xff\xd9')
        return self.frame
    def finish(self,phase,detail):self.phase=phase;self.detail=detail;self.velocity=(0.,0.);self.close_hardware()
    def advance(self):
        self.now+=.1;v,w=self.velocity;self.p=arc(self.p,v*.1,0.);self.odom.twist.twist.linear.x=v
        with patch('deployment.os.write',return_value=16),patch('exploration.time.monotonic',return_value=self.now):self.tick(self.now)


class DeploymentTests(unittest.TestCase):
    def test_servo_progress_worker_waits_for_distance_updates(self):
        _,d=configs();d={**d,'servo_closed':-40.,'servo_open':-44.,'servo_progress_ramp':True}
        now=[100.];commands=[];fractions=[0.]*5+[.2]*5+[.4]*5+[.6]*5+[.8]*5+[1.]*10
        class Servo:
            def __init__(self,*a,**kw):pass
            @property
            def angle(self):return commands[-1][1]
            @angle.setter
            def angle(self,v):commands.append((now[0],v))
            def detach(self):pass
            def close(self):pass
        def read(*_):
            if not fractions:return b''
            f=fractions.pop(0);now[0]+=.1
            return f'{now[0]} {f}\n'.encode()
        modules={'gpiozero':S(AngularServo=Servo),'gpiozero.pins.lgpio':S(LGPIOFactory=lambda:S(close=lambda:None))}
        with patch.dict(sys.modules,modules),patch('gate_servo.signal.signal'),patch('gate_servo.time.monotonic',side_effect=lambda:now[0]),patch('gate_servo.select.select',return_value=([1],[],[])),patch('gate_servo.os.read',side_effect=read),patch('gate_servo.sys.stdin',S(fileno=lambda:1)):
            self.assertEqual(run_servo(d),0)
        self.assertEqual([round(a,1) for _,a in commands],[-40.,-40.8,-41.6,-42.4,-43.2,-44.])
        self.assertTrue(all(b[0]-a[0]>=.49 for a,b in zip(commands,commands[1:])))

    def test_regular_servo_worker_commands_full_opening(self):
        _,d=configs(); now=[100.]; commands=[]
        class Servo:
            def __init__(self,*a,**kw):pass
            @property
            def angle(self):return commands[-1]
            @angle.setter
            def angle(self,v):commands.append(v)
            def detach(self):pass
            def close(self):pass
        def read(*_):
            now[0]+=.1
            return f'{now[0]}\n'.encode() if now[0]<120 else b''
        modules={'gpiozero':S(AngularServo=Servo),'gpiozero.pins.lgpio':S(LGPIOFactory=lambda:S(close=lambda:None))}
        with patch.dict(sys.modules,modules),patch('gate_servo.signal.signal'),patch('gate_servo.time.monotonic',side_effect=lambda:now[0]),patch('gate_servo.select.select',return_value=([1],[],[])),patch('gate_servo.os.read',side_effect=read),patch('gate_servo.sys.stdin',S(fileno=lambda:1)):
            self.assertEqual(run_servo(d),0)
        self.assertEqual(commands,angles(22.,-40.,.8))
        self.assertEqual(len(commands),79)

    def test_funnel_near_top_complete_contour_not_clipped(self):
        import cv2, numpy as np
        _,d=configs(); img=np.zeros((480,640,3),np.uint8)
        cv2.ellipse(img,(160,87),(94,80),0,0,360,(0,130,255),-1)
        r=detect_funnel(img,d)
        self.assertIsNotNone(r); self.assertLess(r['y']-r['radius'],0)
        self.assertAlmostEqual(r['x'],160,delta=2)
        img[:]=0; cv2.ellipse(img,(160,45),(94,80),0,0,360,(0,130,255),-1)
        self.assertIsNone(detect_funnel(img,d))

    def test_docking_partial_funnel_recovers_center_at_either_side(self):
        import cv2, numpy as np
        _,d=configs(); dock={**d,'docking_partial_reference_radius':90.}
        for x in (0,25,60,639,615):
            with self.subTest(x=x):
                img=np.zeros((480,640,3),np.uint8)
                cv2.ellipse(img,(x,160),(90,80),0,0,360,(0,130,255),-1)
                self.assertIsNone(detect_funnel(img,d))
                r=detect_funnel(img,dock)
                self.assertIsNotNone(r); self.assertTrue(r['partial'])
                self.assertAlmostEqual(r['x'],x,delta=3.)
                self.assertAlmostEqual(r['radius'],90.,delta=3.)

    def test_docking_partial_rejects_sliver_rectangle_and_ambiguity(self):
        import cv2, numpy as np
        _,d=configs(); dock={**d,'docking_partial_reference_radius':90.}
        for shape in ('sliver','rectangle','two','wrong_size'):
            with self.subTest(shape=shape):
                img=np.zeros((480,640,3),np.uint8)
                if shape=='sliver': cv2.circle(img,(-65,160),90,(0,130,255),-1)
                elif shape=='rectangle': cv2.rectangle(img,(0,80),(80,240),(0,130,255),-1)
                elif shape=='two':
                    cv2.circle(img,(0,160),90,(0,130,255),-1)
                    cv2.circle(img,(639,160),90,(0,130,255),-1)
                else: cv2.circle(img,(0,160),25,(0,130,255),-1)
                self.assertIsNone(detect_funnel(img,dock))

    def test_docking_clipped_funnel_with_attached_orange_and_distant_distractor(self):
        import cv2, numpy as np
        _,d=configs(); dock={**d,'docking_partial_reference_radius':90.,
                             'docking_reference_hue':14.,'docking_hue_tolerance':15.}
        img=np.zeros((480,640,3),np.uint8)
        cv2.circle(img,(45,160),85,(0,130,255),-1)
        cv2.rectangle(img,(0,43),(30,90),(0,130,255),-1)
        cv2.rectangle(img,(100,100),(142,110),(0,130,255),-1)
        cv2.circle(img,(410,85),25,(0,130,255),-1)
        result=detect_funnel(img,dock)
        self.assertIsNotNone(result); self.assertTrue(result['partial'])
        self.assertAlmostEqual(result['x'],45,delta=5)
        self.assertAlmostEqual(result['y'],160,delta=5)
        self.assertAlmostEqual(result['radius'],85,delta=5)

    def test_docking_rejects_small_complete_or_wrong_hue_objects(self):
        import cv2, numpy as np
        _,d=configs(); dock={**d,'docking_partial_reference_radius':90.,
                             'docking_reference_hue':14.,'docking_hue_tolerance':15.}
        img=np.zeros((480,640,3),np.uint8)
        cv2.circle(img,(410,85),36,(0,130,255),-1)
        self.assertIsNotNone(detect_funnel(img,d))
        self.assertIsNone(detect_funnel(img,dock))
        hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(180,150),90,(33,240,220),-1)
        self.assertIsNone(detect_funnel(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),dock))

    def test_shadow_funnel_and_ambiguous_candidates(self):
        import cv2, numpy as np
        _,d=configs(); hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(160,120),80,(14,125,42),-1)
        r=detect_funnel(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),d)
        self.assertIsNotNone(r); self.assertEqual(r['filter_mode'],'shadow')
        cv2.circle(hsv,(440,120),80,(14,230,200),-1)
        self.assertIsNone(detect_funnel(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),d))

    def test_funnel_calibration_with_alternating_misses(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td); original=m.read_frame
            def intermittent(now):
                frame=original(now)
                if m.phase=='Calibrating funnel' and m.seq%2==0: frame[0]['detection']=None
                return frame
            m.read_frame=intermittent
            for _ in range(1200):
                m.advance()
                if m.phase not in m.ACTIVE: break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertIsNotNone(m.calibration)
            self.assertGreaterEqual(len(m.samples),29)

    def test_camera_latest_slot_replaces_pending_frames(self):
        slot=LatestFrame()
        for i in range(30):
            message=S(header=S(stamp=S(sec=100,nanosec=i)))
            slot.put(message,200+i/100.,100.14+i/1e9)
        frame,info=slot.take()
        self.assertEqual(frame[0].header.stamp.nanosec,29)
        self.assertEqual(slot.counters()[:2],(30,29))
        self.assertAlmostEqual(frame[3],.14)
        self.assertIsNone(slot.take()[0])

    def test_camera_frame_processing_accepts_clear_image_without_funnel(self):
        import cv2, numpy as np
        _,d=configs()
        ok,jpeg=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8))
        self.assertTrue(ok)
        message=S(header=S(stamp=S(sec=100,nanosec=0)),data=jpeg.tobytes())
        result,error=process_frame((message,200.,100.,.138),None,None,1,d,clock=lambda:200.02)
        self.assertIsNone(error)
        key,meta,raw=result
        self.assertEqual(raw,jpeg.tobytes())
        self.assertIsNone(meta['detection'])
        self.assertEqual(meta['received'],200.)
        self.assertAlmostEqual(meta['header_age_at_receipt'],.138)

    def test_camera_rejects_stale_header_and_receipt_separately(self):
        _,d=configs()
        message=S(header=S(stamp=S(sec=100,nanosec=0)),data=b'')
        for header,now,reason in ((1.051,200.01,'header_age'),(.138,201.01,'receipt_age')):
            self.assertEqual(process_frame((message,200.,100.,header),None,None,1,d,clock=lambda:now),(None,reason))

    def test_camera_rejects_duplicate_and_malformed_jpeg(self):
        _,d=configs()
        message=S(header=S(stamp=S(sec=100,nanosec=0)),data=b'\xff\xd8broken')
        frame=(message,200.,100.,.138)
        self.assertEqual(process_frame(frame,None,(100,0),1,d,clock=lambda:200.01),(None,'out_of_order'))
        self.assertEqual(process_frame(frame,None,None,1,d,clock=lambda:200.01),(None,'jpeg_invalid'))

    def test_camera_rechecks_age_after_detection(self):
        import cv2, numpy as np
        _,d=configs()
        _,jpeg=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8))
        message=S(header=S(stamp=S(sec=100,nanosec=0)),data=jpeg.tobytes())
        clock=Mock(side_effect=[200.01,200.30])
        self.assertEqual(process_frame((message,200.,100.,.85),None,None,1,d,clock=clock),(None,'header_age'))

    def test_camera_accepts_measured_idle_delay(self):
        import cv2, numpy as np
        _,d=configs()
        img=np.zeros((480,640,3),np.uint8)
        cv2.circle(img,(176,160),90,(0,0,180),-1)
        _,jpeg=cv2.imencode('.jpg',img)
        message=S(header=S(stamp=S(sec=100,nanosec=0)),data=jpeg.tobytes())
        result,error=process_frame((message,200.,100.,.616),None,None,1,d,clock=lambda:200.02)
        self.assertIsNone(error)
        self.assertIsNotNone(result[1]['detection'])

    def test_camera_header_delay_is_separate_from_receipt_timeout(self):
        _,d=configs()
        self.assertEqual(d['camera_timeout'],1.0)
        self.assertTrue(header_age_allowed(100.,0.616,d))
        self.assertTrue(header_age_allowed(100.,1.0,d))
        for stamp,age in ((100.,1.001),(100.,-.101),(0.,0.),(100.,float('nan'))):
            self.assertFalse(header_age_allowed(stamp,age,d))

    def test_calibration_waits_for_bounded_camera_pipeline_to_drain(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td)
            for _ in range(900):
                m.advance()
                if m.phase=='Calibrating funnel': break
            self.assertEqual(m.phase,'Calibrating funnel')
            start=m.phase_since
            while m.now < start+1.0:
                m.advance()
                self.assertEqual(m.samples,[])
            for _ in range(200):
                m.advance()
                if m.phase not in m.ACTIVE: break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertGreaterEqual(m.calibration['frame_stamp'],start+1.1)

    def test_camera_startup_waits_for_delayed_frame_without_motion(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td)
            original=m.read_frame
            m.read_frame=lambda now: None if now-m.phase_since<20 and m.phase=='Starting camera' else original(now)
            for _ in range(900):
                m.advance()
                if m.phase not in m.ACTIVE: break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertTrue(all(v==0 and w==0 for phase,v,w in m.commands if phase=='Starting camera'))
            self.assertAlmostEqual(m.calibration['reverse_distance'],.4,delta=.006)

    def test_camera_restarts_once_without_movement(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td); original=m.launch_camera; launches=[]
            def launch():
                launches.append(m.now);original()
            m.launch_camera=launch
            frame=m.read_frame
            m.read_frame=lambda now: None if len(launches)==1 else frame(now)
            for _ in range(900):
                m.advance()
                if m.phase not in m.ACTIVE:break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(len(launches),2)
            self.assertGreaterEqual(launches[1]-launches[0],10.)
            self.assertTrue(all(v==0 and w==0 for phase,v,w in m.commands if phase=='Starting camera'))

    def test_camera_retry_is_bounded(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td); original=m.launch_camera; launches=[]
            def launch():
                launches.append(m.now);original()
            m.launch_camera=launch;m.read_frame=lambda now:None
            for _ in range(900):
                m.advance()
                if m.phase not in m.ACTIVE:break
            self.assertEqual(m.phase,'Stopped',m.detail);self.assertEqual(len(launches),2)
            self.assertIn('No fresh ROS compressed image',m.detail)
            self.assertFalse(any(phase=='Reversing' and v for phase,v,w in m.commands))

    def test_persistent_header_age_retries_at_lower_fps(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td); original=m.launch_camera; launches=[]
            def launch():
                launches.append(m.dcfg['camera_fps']); original()
            m.launch_camera=launch; frame=m.read_frame
            m.camera_diagnostic=lambda: 'publishers: 1, received: 191, accepted: 0; header_age'
            m.read_frame=lambda now: None if len(launches)<3 else frame(now)
            for _ in range(900):
                m.advance()
                if m.phase not in m.ACTIVE: break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(launches,[15.,15.,10.])
            self.assertEqual(m.dcfg['camera_header_max_age'],1.)
            self.assertEqual(m.deploy_base['camera_fps'],15.)
            self.assertTrue(all(v==0 and w==0 for phase,v,w in m.commands if phase=='Starting camera'))

    def test_persistent_header_age_has_bounded_third_launch(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td); original=m.launch_camera; launches=[]
            def launch():
                launches.append(m.dcfg['camera_fps']); original()
            m.launch_camera=launch; m.read_frame=lambda now: None
            m.camera_diagnostic=lambda: 'header_age'
            for _ in range(900):
                m.advance()
                if m.phase not in m.ACTIVE: break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertEqual(launches,[15.,15.,10.])
            self.assertIn('No fresh ROS compressed image',m.detail)
            self.assertFalse(any(phase=='Reversing' and v for phase,v,w in m.commands))

    def test_early_transient_drift_recheck_keeps_original_path(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td);m.phase='Aligning gates';m.standalone_deploy=True
            start=m.p;m.start_linear(start,1,.05,.03,m.now)
            bad=(*arc(start,.01,0.)[:2],start[2]+.12)
            self.assertFalse(m.linear_tick(bad,m.now));self.assertEqual(m.velocity,(0.,0.))
            recovered=arc(start,.01,0.)
            self.assertFalse(m.linear_tick(recovered,m.now+.1));self.assertEqual(m.velocity,(0.,0.))
            self.assertFalse(m.linear_tick(recovered,m.now+.7));self.assertGreater(m.velocity[0],0.)
            self.assertEqual(m.deploy_motion['start'],start)

    def test_early_persistent_drift_stops_with_diagnostics(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td);m.phase='Aligning gates';m.standalone_deploy=True
            start=m.p;m.start_linear(start,1,.05,.03,m.now)
            bad=(*arc(start,.01,0.)[:2],start[2]+.12)
            self.assertFalse(m.linear_tick(bad,m.now))
            with self.assertRaisesRegex(RuntimeError,'persistent.*travel 1.0 cm.*yaw'):
                m.linear_tick(bad,m.now+2.1)
            self.assertEqual(m.velocity,(0.,0.))

    def test_camera_read_uses_time_after_file_read_and_rejects_stale(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td)
            path=Path(td,'frame.bin')
            path.write_bytes(json.dumps({'received':100.05}).encode()+b'\n\xff\xd8test')
            with patch('deployment.time.monotonic',return_value=100.1):
                self.assertIsNotNone(Deployment.read_frame(m,100.0))
            with patch('deployment.time.monotonic',return_value=102.):
                self.assertIsNone(Deployment.read_frame(m,102.))

    def test_camera_diagnostic_exposes_rejected_frames(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td)
            Path(td,'camera_status.json').write_text(json.dumps(dict(publishers=1,received=9,accepted=0,reason='Invalid image header age: 2.300 s')))
            self.assertIn('received: 9, accepted: 0',m.camera_diagnostic())
            self.assertIn('2.300 s',m.camera_diagnostic())

    def test_reversed_servo_ramp(self):
        _,d=configs()
        ramp=angles(d['servo_closed'],d['servo_open'],d['servo_step'])
        self.assertEqual((ramp[0],ramp[-1],len(ramp)),(22.,-40.,79))
        self.assertTrue(all(0<a-b<=d['servo_step']+1e-9 for a,b in zip(ramp,ramp[1:])))
    def test_settings_limits(self):
        _,d=configs();values={k:d[k] for k in d['limits']}
        self.assertEqual(validate_deployment(d,values)['reverse_distance'],.4)
        with self.assertRaises(ValueError):validate_deployment(d,{**values,'reverse_speed':.2})
    def test_progress_signed(self):
        self.assertAlmostEqual(projected_progress((1,0,math.pi),(1.4,0,math.pi),-1)[0],.4)
    def test_reverse_checks_rear_not_forward_gate(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td);p=m.p
            gate=m.grid.cell((.55,0.));m.grid.cells[gate]=1
            self.assertFalse(m.linear_blocked(p,-1,.4))
            self.assertEqual(m.grid.cells[gate],1)
            rear=m.grid.cell((1.,0.));m.grid.cells[rear]=1
            self.assertIn(rear,m.linear_blocked(p,-1,.4))
            m.grid.cells.pop(rear)
            self.assertIn(rear,m.linear_blocked(p,-1,.4))
    def test_stable_reference_and_outliers(self):
        _,d=configs();samples=[{'detection':detection(x=176+i%3)} for i in range(d['calibration_frames'])]
        result=summarize_funnel(samples,d);self.assertEqual(result['x'],177.)
        samples[-1]={'detection':detection(x=210)};self.assertIsNone(summarize_funnel(samples,d))
    def test_full_simulated_deploy(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td)
            for _ in range(700):
                m.advance()
                if m.phase not in m.ACTIVE:break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertIsNotNone(m.calibration);self.assertFalse(m.camera_live)
            self.assertAlmostEqual(m.calibration['measured_push'],.05,delta=.006)
            self.assertAlmostEqual(m.calibration['reverse_distance'],.4,delta=.006)
            self.assertTrue(any(phase=='Reversing' and v<0 for phase,v,w in m.commands))
            self.assertTrue(all(w==0 for phase,v,w in m.commands))
            self.assertTrue(Path(td,'reference.jpg').is_file());self.assertTrue(Path(td,'calibration.json').is_file())
            self.assertEqual(m.velocity,(0.,0.))
    def test_lost_permission_during_deploy(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td)
            for _ in range(50):
                m.advance()
                if m.phase=='Aligning gates' and m.velocity[0]>0:break
            self.assertGreater(m.velocity[0],0)
            with patch('exploration.time.monotonic',return_value=m.now+.2):m.tick(m.now-2)
            self.assertEqual(m.phase,'Stopped');self.assertEqual(m.velocity,(0.,0.))
    def test_standalone_dashboard_request(self):
        c=main.load_config(main.ROOT/'config.toml');state=main.State(c)
        state.update(ssh='Connected',phase='Monitoring',last_pong=time.monotonic(),last_report=time.monotonic(),sensors={'scan':{'status':'Receiving'},'odom':{'status':'Receiving'}},mission={'phase':'Idle','ready':True,'deploy_ready':True,'id':None})
        with patch('main.save_section_settings'):
            state.request_motion('deploy',{k:c['deployment'][k] for k in c['deployment']['limits']})
        self.assertEqual(state.pop_motion()['step'],'deploy')
    def test_standalone_requires_ready(self):
        c=main.load_config(main.ROOT/'config.toml');state=main.State(c)
        with self.assertRaisesRegex(ValueError,'not ready'):
            state.request_motion('deploy',{k:c['deployment'][k] for k in c['deployment']['limits']})
    def test_standalone_remote_initialization(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td);m.phase='Idle';m.step='explore';m.grid=None;m.user=None
            m.servo_initialized_angle=-15.0
            m.scan=S(header=S(stamp=S(sec=100,nanosec=0)))
            m.node.count_publishers=lambda _:0;m.node.count_subscribers=lambda _:0
            values={k:m.deploy_base[k] for k in m.deploy_base['limits']}
            fake_packages=S(get_package_prefix=lambda _: '/opt/ros/jazzy')
            with patch('deployment.time.monotonic',return_value=m.now),patch('deployment.importlib.util.find_spec',return_value=True),patch('deployment.Path.exists',return_value=True),patch('deployment.Path.home',return_value=Path(td)),patch('deployment.Path.glob',return_value=[]),patch('deployment.subprocess.run',return_value=S(stdout='inactive')),patch.dict(sys.modules,{'ament_index_python':S(packages=fake_packages),'ament_index_python.packages':fake_packages}):
                self.assertTrue(m.status()['deploy_ready'])
                m.start_deploy(values,'a'*16,m.now)
            self.assertEqual(m.phase,'Preparing deployment');self.assertTrue(m.standalone_deploy)
            self.assertEqual(m.dcfg['servo_closed'],-15.0);self.assertIsNone(m.servo_initialized_angle)
            self.assertIsNone(m.user);self.assertEqual(m.grid.user,m.p[:2]);self.assertEqual(m.map_received,0.)
            self.assertFalse(m.scan_buffer);self.assertTrue(m.map_snapshot()['standalone_deploy'])
            m.node.count_subscribers=lambda _:1
            m.node.get_publishers_info_by_topic=lambda _:[S(node_name=m.guard_name,node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')] if m.guard else []
            fill_room(m.grid);m.grid.coverage=[(i*math.pi/180,True) for i in range(360)]
            for _ in range(700):
                m.advance()
                if m.phase not in m.ACTIVE:break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertIsNone(m.calibration['exploration_pose']);self.assertTrue(m.calibration['standalone_deploy'])
    def test_completed_exploration_can_still_be_reused(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td);m.phase='Complete';m.step='explore'
            self.assertTrue(m.reusable_exploration(m.p))
            self.assertFalse(m.reusable_exploration((m.p[0]+.1,m.p[1],m.p[2])))
    def test_standalone_keeps_real_obstacle_checks(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimDeployment(td);m.standalone_deploy=True
            obstacle=m.grid.cell(arc(m.p,.26,0.));m.grid.cells[obstacle]=1
            self.assertIn(obstacle,m.linear_blocked(m.p,1,.05))
    def test_synthetic_orange_funnel(self):
        try:import cv2;import numpy as np
        except ImportError:self.skipTest('OpenCV unavailable on test machine')
        _,d=configs();img=np.zeros((480,640,3),np.uint8)
        cv2.circle(img,(176,160),90,(0,130,255),-1);cv2.circle(img,(176,160),12,(0,0,0),-1)
        r=detect_funnel(img,d);self.assertIsNotNone(r);self.assertAlmostEqual(r['x'],176,delta=1);self.assertAlmostEqual(r['radius'],90,delta=2)
        cv2.circle(img,(450,220),90,(0,130,255),-1);self.assertIsNone(detect_funnel(img,d))


    def test_dark_red_funnel_and_floor(self):
        try:import cv2;import numpy as np
        except ImportError:self.skipTest('OpenCV unavailable on test machine')
        _,d=configs();hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(165,110),80,(0,255,105),-1)
        cv2.circle(hsv,(180,310),40,(20,140,135),-1)
        cv2.circle(hsv,(430,350),70,(8,255,200),-1)
        r=detect_funnel(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),d)
        self.assertIsNotNone(r);self.assertAlmostEqual(r['x'],165,delta=1)
        self.assertAlmostEqual(r['y'],110,delta=1)
        cv2.circle(hsv,(165,110),80,(179,255,105),-1)
        self.assertIsNotNone(detect_funnel(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),d))
        cv2.circle(hsv,(165,110),80,(0,0,0),-1)
        self.assertIsNone(detect_funnel(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),d))
    def test_hue_wrap_statistics(self):
        _,d=configs();d={**d,'calibration_frames':2}
        a=detection();b=detection()
        for k in ('hsv_low','hsv_median','hsv_high'):
            a[k][0]=179.;b[k][0]=1.
        r=summarize_funnel([{'detection':a},{'detection':b}],d)
        self.assertAlmostEqual(r['hsv_median'][0],0.)

class ServoInitializationTests(unittest.TestCase):
    def fixture(self):
        c,d=configs()
        m=Deployment(S(),c,'',d,'','')
        m.setup_error=None
        m.fresh=lambda now: True
        m.pose=lambda:(0.,0.,0.)
        m.velocity_publishers=lambda:[]
        m.check_servo_owner=Mock()
        m.odom=S(twist=S(twist=S(linear=S(x=0.),angular=S(z=0.))))
        return m

    def start(self,m,angle=-15.):
        with patch('deployment.time.monotonic',return_value=100.),patch('deployment.importlib.util.find_spec',return_value=True):
            m.start_servo({'angle':angle},'b'*16,100.)

    def test_angle_validation(self):
        _,d=configs()
        self.assertEqual(validate_servo_init(d,{'angle':-15.5}),-15.5)
        for val in (26.,-26.,float('nan'),True,None,'10'):
            with self.assertRaises(ValueError):validate_servo_init(d,{'angle':val})
        self.assertEqual(angles(-15.,-15.,d['servo_step']),[-15.])

    def test_no_automatic_initialization(self):
        m=self.fixture()
        self.assertIsNone(m.servo_proc)
        self.assertFalse(m.ready_deploy())
        self.assertTrue(m.status()['ready'])
        self.assertIsNone(m.status()['servo_initialized_angle'])
        with self.assertRaisesRegex(ValueError,'Initialize HS-81'):
            m.start_deploy({},'c'*16,100.)

    def test_manual_initialization_uses_single_target_and_detaches(self):
        m=self.fixture();self.start(m)
        self.assertEqual(m.dcfg['servo_closed'],-15.)
        self.assertEqual(m.dcfg['servo_open'],-15.)
        self.assertEqual(m.dcfg['servo_settle'],1.)
        self.assertFalse(m.ready_deploy())
        self.assertIsNone(m.servo_initialized_angle)
        proc=Mock();proc.poll.return_value=None;proc.stdin.closed=False;proc.stdin.fileno.return_value=123
        def launch():m.servo_proc=proc
        m.launch_servo=Mock(side_effect=launch)
        m.tick_servo(100.,100.)
        m.launch_servo.assert_not_called()
        m.tick_servo(100.6,100.6)
        m.launch_servo.assert_called_once()
        with patch('deployment.os.write') as write:m.tick_servo(100.7,100.7)
        write.assert_called_once()
        proc.poll.return_value=0
        m.tick_servo(101.8,101.8)
        self.assertEqual(m.phase,'Idle');self.assertEqual(m.servo_initialized_angle,-15.)
        self.assertTrue(m.ready_deploy())
        proc.stdin.close.assert_called_once()

    def test_servo_stop_invalidates_initialization(self):
        m=self.fixture();self.start(m)
        proc=Mock();proc.poll.return_value=None;proc.stdin.closed=False;m.servo_proc=proc
        m.abort('Stopped by user.')
        self.assertEqual(m.phase,'Stopped');self.assertIsNone(m.servo_initialized_angle)
        proc.stdin.close.assert_called_once()
        self.assertFalse(m.ready_deploy())

    def test_initialization_rejects_active_velocity_publisher(self):
        m=self.fixture();m.velocity_publishers=lambda:[S()]
        with self.assertRaisesRegex(ValueError,'Velocity publisher active'):self.start(m)
        self.assertIsNone(m.servo_proc)

    def test_link_loss_during_initialization(self):
        m=self.fixture();self.start(m)
        with patch('exploration.time.monotonic',return_value=102.):m.tick(100.)
        self.assertEqual(m.phase,'Stopped');self.assertIsNone(m.servo_initialized_angle)

    def test_initial_angle_equal_to_opening_blocks_deploy(self):
        m=self.fixture();m.servo_initialized_angle=m.deploy_base['servo_open']
        self.assertFalse(m.ready_deploy())
        with self.assertRaisesRegex(ValueError,'equals the opening angle'):
            m.start_deploy({},'c'*16,100.)

    def test_open_angle_outside_bounds_rejected_before_motion(self):
        m=self.fixture();m.servo_initialized_angle=-22.
        for target in (-47.,46.,float('nan'),True):
            m.deploy_base['servo_open']=target
            with self.assertRaisesRegex(ValueError,'outside'):
                m.start_deploy({},'c'*16,100.)
            self.assertEqual(m.phase,'Idle')
            self.assertIsNone(m.guard);self.assertIsNone(m.servo_proc)
            self.assertEqual(m.servo_initialized_angle,-22.)

    def test_open_angle_valid_limits(self):
        _,d=configs()
        for target in (-45.,45.):
            self.assertEqual(validate_servo_open({**d,'servo_open':target},-22.),target)

    def test_dashboard_rejects_invalid_opening_angle(self):
        c=main.load_config(main.ROOT/'config.toml');c['deployment']['servo_open']=-47.
        state=main.State(c)
        state.update(ssh='Connected',phase='Monitoring',last_pong=time.monotonic(),last_report=time.monotonic(),sensors={'scan':{'status':'Receiving'},'odom':{'status':'Receiving'}},mission={'phase':'Idle','ready':True,'deploy_ready':True,'servo_initialized_angle':-22.,'id':None})
        with self.assertRaisesRegex(ValueError,'outside'):
            state.request_motion('deploy',{k:c['deployment'][k] for k in c['deployment']['limits']})
        self.assertIsNone(state.pop_motion())

    def test_dashboard_initialization_request_and_disconnect(self):
        c=main.load_config(main.ROOT/'config.toml');state=main.State(c)
        state.update(ssh='Connected',phase='Monitoring',last_pong=time.monotonic(),last_report=time.monotonic(),sensors={'scan':{'status':'Receiving'},'odom':{'status':'Receiving'}},mission={'phase':'Idle','ready':True,'id':None})
        with patch('main.save_section_settings') as save:
            state.request_motion('servo_init',{'angle':-12.5})
        save.assert_called_once_with(main.ROOT/'config.toml','deployment',{'servo_closed':-12.5})
        command=state.pop_motion()
        self.assertEqual((command['step'],command['settings']),('servo',{'angle':-12.5}))
        self.assertEqual(state.snapshot()['servo_angles'][0],-12.5)
        state.remote_mission({'id':command['id'],'phase':'Idle','ready':True,'servo_initialized_angle':-12.5})
        state.reset_motion()
        self.assertIsNone(state.snapshot()['mission'].get('servo_initialized_angle'))


if __name__=='__main__':unittest.main()
