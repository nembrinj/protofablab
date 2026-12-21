"""Ball vision, profile persistence and observation motion (no physical hardware)."""
import json
import math
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch

import cv2
import numpy as np
import main
from ball_vision import detect_ball, summarize_ball, BallPresence, validate_profile
from camera_worker import process_frame
from exploration import LocalGrid, arc, wrap, distance
from observation import Observation, observation_plan, validate_observation
from test_exploration import fill_room


def config():
    return main.load_config(main.ROOT/'config.toml')


def ball_cfg():
    c=config();return {**c['ball'],'camera_width':640,'camera_height':480,'camera_timeout':1.0}


def ball_image():
    img=np.full((480,640,3),40,np.uint8)
    cv2.circle(img,(320,350),24,(0,190,30),-1)
    cv2.circle(img,(150,100),65,(0,0,210),-1)
    cv2.rectangle(img,(50,400),(180,470),(85,135,185),-1)
    return img


def detection():
    return detect_ball(ball_image(),{'ball':ball_cfg()})


def profile():
    b=ball_cfg();m=dict(detection=detection(),width=640,height=480)
    return summarize_ball([m]*b['calibration_frames'],b,'Profile 1',.4)


class VisionTests(unittest.TestCase):
    def test_ball_below_center_and_red_ignored(self):
        d=detection(); self.assertAlmostEqual(d['x'],320,delta=1);self.assertAlmostEqual(d['y'],350,delta=1)
        self.assertAlmostEqual(d['radius'],24,delta=1)

    def test_ambiguous_green_objects_rejected(self):
        img=ball_image();cv2.circle(img,(440,350),24,(0,190,30),-1)
        self.assertIsNone(detect_ball(img,{'ball':ball_cfg()}))

    def test_profile_and_changed_location(self):
        p=profile();self.assertEqual(validate_profile(p,ball_cfg()),p)
        img=np.zeros((480,640,3),np.uint8);cv2.circle(img,(100,380),16,(0,160,25),-1)
        d=detect_ball(img,{'ball':ball_cfg(),'ball_profile':p});self.assertAlmostEqual(d['x'],100,delta=1)

    def test_floor_without_ball(self):
        img=ball_image();cv2.circle(img,(320,350),30,(40,40,40),-1)
        self.assertIsNone(detect_ball(img,{'ball':ball_cfg(),'ball_profile':profile()}))

    def test_unstable_calibration_rejected(self):
        b=ball_cfg();d=detection();m=dict(detection=d,width=640,height=480)
        samples=[m]*14+[dict(m,detection={**d,'x':d['x']+20})]
        self.assertIsNone(summarize_ball(samples,b,'Profile 1',.4))

    def test_camera_mode_bypasses_funnel(self):
        cfg={**config()['deployment'],'camera_mode':'ball','ball':ball_cfg(),'ball_profile':None}
        _,jpeg=cv2.imencode('.jpg',ball_image());msg=S(header=S(stamp=S(sec=100,nanosec=0)),data=jpeg.tobytes())
        with patch('camera_worker.detect_funnel',side_effect=AssertionError('funnel called')):
            result,error=process_frame((msg,10.,100.,.14),None,None,1,cfg,clock=lambda:10.02)
        self.assertIsNone(error);self.assertAlmostEqual(result[1]['detection']['y'],350,delta=2)

    def test_presence_and_lost_frames(self):
        b=BallPresence(ball_cfg())
        for i in range(3): b.update(dict(seq=i,received=i*.2,detection=True))
        for i in range(3,16): b.update(dict(seq=i,received=i*.2,detection=None))
        self.assertTrue(b.lost)
        b.update(dict(seq=16,received=3.2,detection=True))
        self.assertFalse(b.lost)

    def test_shaded_ball_with_real_profile_values(self):
        b=ball_cfg(); p={**profile(),'hsv_low':[49,131,40],'hsv_median':[69,231,86],'hsv_high':[74,255,152]}
        hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(300,360),42,(69,231,30),-1)
        cv2.ellipse(hsv,(300,345),(35,22),0,0,360,(69,231,86),-1)
        img=cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        old={**b,'tracking_min_value':35,'fallback_min_value':35}
        old_detection=detect_ball(img,{'ball':old,'ball_profile':p})
        self.assertTrue(old_detection is None or old_detection['radius']<40)
        d=detect_ball(img,{'ball':b,'ball_profile':p})
        self.assertAlmostEqual(d['radius'],42,delta=1)
        self.assertAlmostEqual(d['y'],360,delta=1)

    def test_dark_background_is_not_a_ball(self):
        b=ball_cfg(); p={**profile(),'hsv_low':[49,131,40],'hsv_median':[69,231,86],'hsv_high':[74,255,152]}
        hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(300,360),42,(69,231,20),-1)
        self.assertIsNone(detect_ball(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),{'ball':b,'ball_profile':p}))

    def test_fallback_dark_shifted_hue_and_shape(self):
        b=ball_cfg(); p={**profile(),'hsv_low':[49,131,40],'hsv_median':[69,231,86],'hsv_high':[74,255,152]}
        hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(300,360),42,(86,231,24),-1)
        d=detect_ball(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),{'ball':b,'ball_profile':p})
        self.assertTrue(d['relaxed']);self.assertAlmostEqual(d['radius'],42,delta=1)
        hsv[:]=0;cv2.ellipse(hsv,(300,360),(60,22),0,0,360,(86,231,24),-1)
        self.assertIsNone(detect_ball(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),{'ball':b,'ball_profile':p}))

    def test_calibration_shadow_filter(self):
        b=ball_cfg(); hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(320,350),42,(68,120,28),-1)
        cv2.ellipse(hsv,(320,333),(30,18),0,0,360,(68,120,90),-1)
        d=detect_ball(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),{'ball':b})
        self.assertIsNotNone(d);self.assertAlmostEqual(d['radius'],42,delta=1)
        self.assertTrue(d['relaxed']);self.assertLess(d['hsv_low'][2],35)

    def test_calibration_low_saturation_and_black_rejected(self):
        b=ball_cfg(); hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(320,350),42,(68,55,24),-1)
        img=cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        d=detect_ball(img,{'ball':b});self.assertIsNotNone(d)
        self.assertTrue(d['relaxed'])
        learned=summarize_ball([dict(detection=d,width=640,height=480)]*15,b,'Profile 1',.4)
        self.assertIsNotNone(detect_ball(img,{'ball':b,'ball_profile':learned}))
        hsv[:]=0;cv2.circle(hsv,(320,350),42,(68,120,15),-1)
        self.assertIsNone(detect_ball(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),{'ball':b}))

    def test_calibration_shadow_ambiguity(self):
        b=ball_cfg(); hsv=np.zeros((480,640,3),np.uint8)
        for x in (250,390): cv2.circle(hsv,(x,350),42,(68,120,28),-1)
        self.assertIsNone(detect_ball(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),{'ball':b}))

    def test_calibration_learns_recurring_hsv_variation(self):
        b=ball_cfg();d=detection();samples=[]
        for i in range(15):
            value=25 if i<4 else 80 if i<11 else 120
            sample={**d,'hsv_low':[65,100,value],'hsv_median':[68,140,value+10],'hsv_high':[72,180,value+20]}
            samples.append(dict(detection=sample,width=640,height=480))
        p=summarize_ball(samples,b,'Profile 1',.4)
        self.assertEqual(p['hsv_low'][2],25);self.assertEqual(p['hsv_high'][2],140)
        self.assertEqual(p['hsv_median'][2],90);validate_profile(p,b)

    def test_short_detection_dropout_not_shot(self):
        b=BallPresence(ball_cfg())
        for i in range(3): b.update(dict(seq=i,received=i*.2,detection=True))
        for i in range(3,13): b.update(dict(seq=i,received=i*.2,detection=None))
        self.assertFalse(b.lost)
        b.update(dict(seq=13,received=2.6,detection=True))
        for i in range(14,20): b.update(dict(seq=i,received=i*.2,detection=None))
        self.assertFalse(b.lost)

    def test_loss_requires_eight_distinct_missing_frames(self):
        b=BallPresence(ball_cfg())
        for i in range(3): b.update(dict(seq=i,received=i*.2,detection=True))
        for i in range(3,10): b.update(dict(seq=i,received=.4+(i-2)*.4,detection=None))
        self.assertFalse(b.lost)
        b.update(dict(seq=10,received=3.6,detection=None));self.assertTrue(b.lost)

    def test_gap_is_not_shot(self):
        b=BallPresence(ball_cfg())
        for i in range(3): b.update(dict(seq=i,received=i*.2,detection=True))
        b.update(dict(seq=3,received=4.,detection=None));self.assertFalse(b.lost);self.assertFalse(b.armed)

    def test_duplicate_frame_does_not_count(self):
        b=BallPresence(ball_cfg())
        for i in range(10): b.update(dict(seq=1,received=i*.2,detection=True))
        self.assertFalse(b.armed)

    def test_save_profile_on_pc(self):
        st=main.State(config()); p=profile()
        with tempfile.TemporaryDirectory() as td:
            st.profile_path=Path(td)/'ball_profiles.json'; st.ball_profiles={}
            st.remote_mission(dict(step='ball',phase='Complete',id='a',ball_result=p))
            self.assertEqual(json.loads(st.profile_path.read_text())['Profile 1'],p)
            st.remote_mission(dict(step='ball',phase='Stopped',id='b',ball_result=None))
            self.assertEqual(st.ball_profiles['Profile 1'],p)

    def test_malformed_profile(self):
        p=profile();p['hsv_low']=[180,1,2]
        with self.assertRaises(ValueError):validate_profile(p,ball_cfg())


class PlanTests(unittest.TestCase):
    def grid(self):
        c=config();g=LocalGrid({**c['exploration'],'front_extent':c['deployment']['bare_front'],'radius':c['observation']['radius']},(0.,0.));fill_room(g);return g
    def test_side_pose(self):
        g=self.grid();p=(.85,0.,math.pi);o=config()['observation'];plan=observation_plan(g,p,(0,0),o)
        self.assertIsNotNone(plan);self.assertAlmostEqual(distance(plan['target'],(0,0)),.6)
        self.assertGreater(abs(plan['target'][1]),.3);self.assertTrue(g.rotation_safe(plan['target']))
        self.assertTrue(g.arc_safe((p[0],p[1],plan['heading']),plan['length'],0.))
    def test_unknown_no_motion(self):
        g=self.grid();g.cells.clear();self.assertIsNone(observation_plan(g,(.85,0.,math.pi),(0,0),config()['observation']))
    def test_blocked_start_turn(self):
        g=self.grid();g.cells[g.cell((.85,.14))]=1
        self.assertIsNone(observation_plan(g,(.85,0.,math.pi),(0,0),config()['observation']))
    def test_invalid_settings(self):
        c=config()['observation'];s={k:c[k] for k in c['limits']};s['manual']=True
        self.assertEqual(validate_observation(c,s)['manual'],True)
        with self.assertRaises(ValueError):validate_observation(c,{**s,'speed':.5})


class SimObservation(Observation):
    def __init__(self,folder):
        c=config();super().__init__(S(),c['exploration'],'',c['deployment'],'','',c['ball'],c['observation'])
        self.setup_error=None;self.now=100.;self.p=(.85,0.,math.pi);self.folder=folder
        self.velocity=(0.,0.);self.commands=[];self.sound_calls=[];self.seq=0;self.clear=True;self.camera_on=False
        self.odom=S(header=S(frame_id='odom'),twist=S(twist=S(linear=S(x=0.),angular=S(z=0.))))
        self.scan=S(header=S(stamp=S(sec=1,nanosec=0)))
        self.node=S(count_subscribers=lambda _:1,create_client=lambda *a:S(service_is_ready=lambda:True,call_async=self.sound),destroy_client=lambda _:None)
    def sound(self,req):
        self.sound_calls.append(req.value);return S(done=lambda:True,result=lambda:S(success=True))
    def fresh(self,now):return self.clear
    def pose(self):return self.p
    def check_camera(self):pass
    def check_start(self,ident,last_ping):return self.now,self.p
    def prepare_camera(self,ident,prof):
        self.dcfg={**self.deploy_base,'camera_mode':'ball','ball_profile':prof};self.camera_dir=self.folder;self.frame=None;self.camera_live=False;self.camera_proc=None
        self.ball_samples=[];self.last_ball_seq=None
    def velocity_publishers(self):return [S(node_name=self.guard_name,node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')] if self.guard else []
    def spawn_guard(self):self.guard=S(poll=lambda:None)
    def update_map(self):self.map_received=self.now;fill_room(self.grid);self.grid.coverage=[(i*math.pi/180,True) for i in range(360)];return True
    def send(self,v,w):
        assert v>=0 and (v or w>=0)
        self.velocity=(v,w);self.commands.append((self.phase,v,w))
    def launch_camera(self):self.camera_on=True;self.camera_live=True;self.camera_proc=S(poll=lambda:None)
    def close_hardware(self):self.camera_on=False;self.camera_live=False;self.camera_proc=None
    def read_frame(self,now):
        self.seq+=1;self.frame=(dict(seq=self.seq,received=now,detection=detection(),width=640,height=480),b'');return self.frame
    def finish(self,phase,detail):self.phase=phase;self.detail=detail;self.velocity=(0.,0.);self.close_hardware()
    def advance(self):
        self.now+=.1;v,w=self.velocity
        self.p=arc(self.p,v*.1,w/v) if v else (*self.p[:2],wrap(self.p[2]+w*.1))
        self.odom.twist.twist.linear.x=v;self.odom.twist.twist.angular.z=w
        with patch('exploration.time.monotonic',return_value=self.now):self.tick(self.now)


class ObservationMissionTests(unittest.TestCase):
    def test_observation_replans_after_new_obstacle(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=False
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);m.p=(1.30,0.,math.pi)
            g=LocalGrid({**m.cfg,'radius':1.7},(0.,0.));fill_room(g)
            m.obs_context=dict(pose=m.p,user=g.user,grid=g,gate=None,mission_radius=1.7)
            m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            for _ in range(1000):
                m.advance()
                if m.phase=='Moving to observation':break
            self.assertEqual(m.phase,'Moving to observation',m.detail)
            old=m.goal;cell=m.grid.cell(((old[0]+m.p[0])/2,(old[1]+m.p[1])/2))
            original=m.update_map
            def update():
                original();m.grid.cells[cell]=1;m.grid.latest_hits={cell};return True
            m.update_map=update
            for _ in range(10):
                m.advance()
                if m.phase=='Replanning observation':break
            self.assertEqual(m.phase,'Replanning observation',m.detail)
            self.assertEqual(m.velocity,(0.,0.));self.assertIn('occupied',m.obs_replan_reason)
            self.assertIn('user clearance blocked:',m.obs_replan_reason)
            for _ in range(160):
                m.advance()
                if m.phase!='Replanning observation':break
            self.assertEqual(m.phase,'Turning to observation',m.detail)
            self.assertGreater(distance(m.goal,old),m.ocfg['position_tolerance'])
            self.assertTrue(m.grid.arc_safe((m.p[0],m.p[1],m.obs_plan['heading']),m.obs_plan['length'],0.))
            self.assertEqual(m.grid.cell_state(cell),1)
            self.assertTrue(all(v==0 and w==0 for phase,v,w in m.commands if phase=='Replanning observation'))

    def test_observation_replan_waits_when_current_turn_blocked(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=True
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            for _ in range(1000):
                m.advance()
                if m.phase=='Moving to observation':break
            self.assertEqual(m.phase,'Moving to observation',m.detail)
            m.obs_route_blocked(m.p,m.now,.1)
            cell=m.grid.cell(m.p);original=m.update_map
            def update():
                original();m.grid.cells[cell]=1;m.grid.latest_hits={cell};return True
            m.update_map=update
            for _ in range(180):
                m.advance()
                if m.phase=='Stopped':break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('No safe alternative observation route',m.detail)
            self.assertEqual(m.velocity,(0.,0.))
            self.assertTrue(all(v==0 and w==0 for phase,v,w in m.commands if phase=='Replanning observation'))

    def test_full_observation_preserves_wall_and_tries_wider_poses(self):
        c=config()['observation']; settings={k:c[k] for k in c['limits']}; settings['manual']=False
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);m.p=(1.30,0.,math.pi)
            g=LocalGrid({**m.cfg,'radius':1.7},(0.,0.));fill_room(g)
            m.obs_context=dict(pose=m.p,user=g.user,grid=g,gate=dict(pose=[.9,0.,0.],width=.30,depth=.10),mission_radius=1.7)
            m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            self.assertEqual(m.grid.cfg['radius'],1.7);self.assertEqual(m.ocfg['radius'],1.7)
            self.assertAlmostEqual(max(m.ocfg['candidate_extra_distances'])+m.ocfg['distance'],1.2)
            self.assertIn(85.-m.ocfg['side_angle'],m.ocfg['candidate_extra_angles'])
            m.mark_gate()
            plan=observation_plan(m.grid,m.p,m.user,m.ocfg)
            self.assertIsNotNone(plan)
            self.assertTrue(m.grid.arc_safe((m.p[0],m.p[1],plan['heading']),plan['length'],0.))
            self.assertTrue(m.grid.rotation_safe(plan['target']))

    def test_observation_reports_virtual_wall(self):
        c=config();g=LocalGrid({**c['exploration'],'front_extent':c['deployment']['bare_front'],'radius':1.5},(0.,0.));fill_room(g)
        diagnostics={}
        self.assertIsNone(observation_plan(g,(1.35,0.,math.pi),g.user,c['observation'],diagnostics=diagnostics))
        self.assertTrue(diagnostics)

    def test_cue_requires_stationary_ball(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=True
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            original=m.read_frame;d=detection();mode=['absent']
            def frame(now):
                meta,jpeg=original(now)
                meta['detection']=None if mode[0]=='absent' else {**d,'x':d['x']+(30 if mode[0]=='moving' and meta['seq']%2 else 0)}
                return meta,jpeg
            m.read_frame=frame
            for _ in range(1200):
                m.advance()
                if m.phase=='Waiting for stable ball':break
            self.assertEqual(m.phase,'Waiting for stable ball')
            for _ in range(30):m.advance()
            self.assertEqual(m.sound_calls,[])
            mode[0]='moving'
            for _ in range(30):m.advance()
            self.assertEqual(m.sound_calls,[])
            mode[0]='stable'
            for _ in range(30):
                m.advance()
                if m.phase=='Observing ball':break
            self.assertEqual(m.phase,'Observing ball',m.detail);self.assertEqual(m.sound_calls,[1])

    def test_tracking_camera_startup_retry_is_bounded(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimObservation(td);m.prepare_camera('a'*16,profile());m.phase_since=m.now
            m.node.count_publishers=lambda _:0
            m.camera_proc=S(pid=123,poll=lambda:None);m.read_frame=lambda now:None
            (Path(td)/'frame.bin').write_bytes(b'old')
            with patch('observation.os.killpg') as kill:
                self.assertIsNone(m.starting_tracking_camera(m.now+10.1));kill.assert_called_once()
                self.assertTrue(m.ball_camera_stopping)
                self.assertIsNone(m.starting_tracking_camera(m.now+11));kill.assert_called_once()
                m.camera_proc=S(poll=lambda:0)
                m.node.count_publishers=lambda _:1
                self.assertIsNone(m.starting_tracking_camera(m.now+11.5));self.assertFalse(m.camera_on)
                m.node.count_publishers=lambda _:0
                self.assertIsNone(m.starting_tracking_camera(m.now+12));self.assertFalse((Path(td)/'frame.bin').exists())
                self.assertTrue(m.camera_on);self.assertTrue(m.ball_camera_retry)
                with self.assertRaisesRegex(RuntimeError,'No fresh camera'):
                    m.starting_tracking_camera(m.now+31)
                kill.assert_called_once()

    def test_full_standalone_position_and_beep(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings.update(manual=True,observe_seconds=10.)
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            for _ in range(1600):
                m.advance()
                if m.phase in ('Stopped','Complete'):break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(m.sound_calls,[c['sound_value']]);self.assertFalse(m.camera_on)
            self.assertTrue(m.obs_result['cue_sent']);self.assertGreater(m.obs_result['frames'],0)
            self.assertLess(abs(wrap(m.p[2]-math.atan2(-m.p[1],-m.p[0]))),.12)
            self.assertLess(abs(distance(m.p,(0,0))-.6),.05)
            self.assertTrue(all(v==0 and w==0 for phase,v,w in m.commands if phase=='Observing ball'))

    def test_full_observation_with_deployed_gate(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings.update(manual=False,observe_seconds=10.)
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);grid=LocalGrid(m.cfg,(0.,0.));fill_room(grid)
            gate=dict(pose=[.28,0.,math.pi],width=.30,depth=.10,estimated=True)
            m.obs_context=dict(user=(0.,0.),grid=grid,gate=gate,pose=m.p)
            m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            self.assertEqual(m.gate,gate)
            for _ in range(1600):
                m.advance()
                if m.phase in ('Stopped','Complete'):break
            self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(len(m.sound_calls),1)
            self.assertTrue(m.obs_result['ball_visible'])

    def test_manual_after_standalone_deploy_keeps_valid_gate(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=True
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);grid=LocalGrid(m.cfg,m.p[:2]);fill_room(grid)
            gate=dict(pose=[.28,0.,math.pi],width=.30,depth=.10,estimated=True)
            m.obs_context=dict(user=None,grid=grid,gate=gate,pose=m.p)
            m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            self.assertEqual(m.gate,gate);self.assertNotEqual(m.grid.user,grid.user)

    def test_sensor_loss_zero_command(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=True
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            for _ in range(200):
                m.advance()
                if m.velocity!=(0.,0.):break
            self.assertNotEqual(m.velocity,(0.,0.));m.clear=False
            for _ in range(3):m.advance()
            self.assertEqual(m.velocity,(0.,0.));self.assertIn('stale',m.detail)

    def test_ball_calibration_stationary(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimObservation(td);m.start_ball({'slot':'Profile 2','distance':.4},'a'*16,m.now)
            for _ in range(100):
                m.advance()
                if m.phase in ('Stopped','Complete'): break
            self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.ball_result['slot'],'Profile 2')
            self.assertFalse(m.commands);self.assertFalse(m.camera_on)

    def test_ball_calibration_intermittent_detection(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimObservation(td);original=m.read_frame;d=detection()
            def read(now):
                meta,jpeg=original(now);meta['detection']=d if meta['seq']%2 else None
                return meta,jpeg
            m.read_frame=read
            m.start_ball({'slot':'Profile 2','distance':.4},'a'*16,m.now)
            for _ in range(150):
                m.advance()
                if m.phase in ('Stopped','Complete'): break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(m.ball_result['samples'],15);self.assertFalse(m.commands)

    def test_ball_calibration_does_not_mix_moving_objects(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimObservation(td);original=m.read_frame;d=detection()
            def read(now):
                meta,jpeg=original(now)
                meta['detection']={**d,'x':d['x']+20*(meta['seq']%3)}
                return meta,jpeg
            m.read_frame=read
            m.start_ball({'slot':'Profile 2','distance':.4},'a'*16,m.now)
            for _ in range(400):
                m.advance()
                if m.phase in ('Stopped','Complete'): break
            self.assertEqual(m.phase,'Stopped',m.detail);self.assertIsNone(m.ball_result)

    def test_ball_calibration_gap_discards_old_samples(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimObservation(td);m.start_ball({'slot':'Profile 2','distance':.4},'a'*16,m.now)
            for _ in range(100):
                m.advance()
                if len(m.ball_samples)>=8: break
            self.assertEqual(len(m.ball_samples),8)
            m.now+=2.;m.advance()
            self.assertEqual(len(m.ball_samples),1);self.assertIsNone(m.ball_result)

    def begin_settle(self,m):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=True
        m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
        for _ in range(1200):
            m.advance()
            if m.phase in ('Settling observation pose','Stopped'): break
        self.assertEqual(m.phase,'Settling observation pose',m.detail)
        self.assertIsNone(m.observation_pose)
        self.assertFalse(m.camera_on)

    def test_delayed_odometry_after_final_zero_is_settled(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);self.begin_settle(m)
            # First sample is just short of target; final samples arrive after zero.
            target=math.atan2(m.user[1]-m.p[1],m.user[0]-m.p[0])
            m.p=(*m.p[:2],wrap(target-.035));m.obs_stop_pose=m.p;m.last_pose=m.p
            m.p=(*m.p[:2],wrap(m.p[2]+.055));m.advance()
            m.p=(*m.p[:2],wrap(m.p[2]+.055));m.advance()
            self.assertEqual(m.phase,'Settling observation pose',m.detail)
            self.assertIsNone(m.observation_pose)
            for _ in range(60):
                m.advance()
                if m.phase in ('Observing ball','Stopped'):break
            self.assertEqual(m.phase,'Observing ball',m.detail)
            self.assertEqual(m.observation_pose,m.p)
            self.assertEqual(m.sound_calls,[1])

    def test_excess_coast_stops_before_camera(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);self.begin_settle(m)
            m.p=(*m.p[:2],wrap(m.p[2]+.21))
            for _ in range(3): m.advance()
            self.assertEqual(m.phase,'Stopped');self.assertIn('Excess motion',m.detail)
            self.assertFalse(m.camera_on);self.assertEqual(m.sound_calls,[])

    def test_small_remaining_left_turn_corrected(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);self.begin_settle(m)
            target=math.atan2(m.user[1]-m.p[1],m.user[0]-m.p[0]);m.p=(*m.p[:2],wrap(target-.08))
            for _ in range(100):
                m.advance()
                if m.phase in ('Observing ball','Stopped'):break
            self.assertEqual(m.phase,'Observing ball',m.detail)
            self.assertEqual(m.obs_final_corrections,1)
            self.assertLessEqual(abs(wrap(target-m.p[2])),m.ocfg['final_turn_tolerance'])

    def test_real_motion_after_settled_pose_still_stops(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);self.begin_settle(m)
            for _ in range(60):
                m.advance()
                if m.phase in ('Observing ball','Stopped'):break
            self.assertEqual(m.phase,'Observing ball',m.detail)
            m.p=(*m.p[:2],wrap(m.p[2]+.11))
            for _ in range(3): m.advance()
            self.assertEqual(m.phase,'Stopped');self.assertIn('Robot moved after reaching observation pose:',m.detail)
            self.assertFalse(m.camera_on)

    def test_wrong_heading_after_coast_no_full_turn(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td, patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimObservation(td);self.begin_settle(m)
            target=math.atan2(m.user[1]-m.p[1],m.user[0]-m.p[0]);m.p=(*m.p[:2],wrap(target+.14))
            start=len(m.commands)
            for _ in range(30):
                m.advance()
                if m.phase=='Stopped':break
            self.assertEqual(m.phase,'Stopped');self.assertIn('Final observation heading error',m.detail)
            self.assertTrue(all(v==0 and w==0 for _,v,w in m.commands[start:]))

    def test_missing_saved_pose_rejected(self):
        c=config()['observation'];settings={k:c[k] for k in c['limits']};settings['manual']=False
        with tempfile.TemporaryDirectory() as td:
            m=SimObservation(td)
            with self.assertRaisesRegex(ValueError,'No valid saved user pose'):
                m.start_observe({'profile':profile(),'motion':settings},'a'*16,m.now)
            self.assertFalse(m.commands)

if __name__=='__main__': unittest.main()
