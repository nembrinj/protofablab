"""Deterministic search geometry, confirmation, integration and simulated motion."""
import math
import json
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import main
from ball_search import BallSearch, confirmed_ball, estimate_ball, view_cells, validate_search
from exploration import LocalGrid, distance
from test_exploration import fill_room
from test_observation import SimObservation, config, detection, profile


def settings(**kw):
    c=config()['search'];return {**{k:c[k] for k in c['limits']},'manual':True,**kw}


def frame(i,hit=True,x=320):
    return dict(seq=i,received=100+i*.2,stamp=100+i*.2,detection={**detection(),'x':x} if hit else None,width=640,height=480),b'jpeg'


class SearchTests(unittest.TestCase):
    def test_three_of_five(self):
        r=confirmed_ball([frame(i,hit) for i,hit in enumerate([True,False,True,True,False])],config()['search']);self.assertEqual(r[2],3)
    def test_duplicate_frames(self):
        self.assertIsNone(confirmed_ball([frame(1)]*5,config()['search']))
    def test_inconsistent_hits(self):
        self.assertIsNone(confirmed_ball([frame(i,x=100+i*50) for i in range(5)],config()['search']))
    def test_no_detection(self):
        self.assertIsNone(confirmed_ball([frame(i,False) for i in range(5)],config()['search']))
    def test_projection_uses_odom_and_marks_approximate(self):
        p=profile();r=estimate_ball((1,2,math.pi/2),{'x':320,'radius':p['radius']},p,frame(0)[0],config()['search']);self.assertAlmostEqual(r['position'][0],1);self.assertAlmostEqual(r['position'][1],2.4);self.assertTrue(r['approximate']);self.assertFalse(r['intrinsics_available'])
    def test_camera_right_pixel_is_robot_right(self):
        p=profile();r=estimate_ball((0,0,0),{'x':450,'radius':p['radius']},p,frame(0)[0],config()['search']);self.assertLess(r['position'][1],0)
    def test_visibility_stops_at_obstacle(self):
        c=config();g=LocalGrid(c['exploration'],(0,0));fill_room(g)
        for y in range(-40,40):g.cells[(3,y)]=1
        cells=view_cells(g,(0,0,0),0,c['search']);self.assertTrue(cells);self.assertTrue(all(x<3 for x,y in cells))
    def test_validate_bounds(self):
        with self.assertRaises(ValueError):validate_search(config()['search'],settings(speed=1.))
    def test_remote_source_embeds(self):
        import shlex,ast,base64,zlib
        command=main.monitor_command(config());self.assertLess(len(command.encode()),120000)
        shell=shlex.split(command)[2];args=shlex.split(shell);loader=args[args.index('-c')+1];tree=ast.parse(loader)
        encoded=next(n.value for n in ast.walk(tree) if isinstance(n,ast.Constant) and isinstance(n.value,str) and len(n.value)>1000)
        source=zlib.decompress(base64.b64decode(encoded));compile(source,'remote','exec');self.assertIn(b'class BallSearch',source)


class SimSearch(BallSearch):
    def __init__(self,folder):
        c=config();super().__init__(S(),c['exploration'],'',c['deployment'],'','',c['ball'],c['observation'],search_cfg=c['search'])
        self.setup_error=None;self.now=100.;self.p=(.85,0.,math.pi);self.folder=folder
        self.velocity=(0.,0.);self.commands=[];self.sound_calls=[];self.seq=0;self.clear=True;self.camera_on=False
        self.odom=S(header=S(frame_id='odom'),twist=S(twist=S(linear=S(x=0.),angular=S(z=0.))))
        self.scan=S(header=S(stamp=S(sec=1,nanosec=0)))
        self.node=S(count_subscribers=lambda _:1,create_client=lambda *a:S(service_is_ready=lambda:True,call_async=self.sound),destroy_client=lambda _:None)
        self.hit=lambda:False;self.video=True
    sound=SimObservation.sound;fresh=SimObservation.fresh;pose=SimObservation.pose;check_camera=SimObservation.check_camera;check_start=SimObservation.check_start
    prepare_camera=SimObservation.prepare_camera;velocity_publishers=SimObservation.velocity_publishers;spawn_guard=SimObservation.spawn_guard
    update_map=SimObservation.update_map;send=SimObservation.send;launch_camera=SimObservation.launch_camera;close_hardware=SimObservation.close_hardware;advance=SimObservation.advance
    def read_frame(self,now):
        if not self.video:return None
        self.seq+=1;self.frame=(dict(seq=self.seq,received=now,stamp=now-.1,detection=detection() if self.hit() else None,width=640,height=480),b'jpeg');return self.frame
    def finish(self,phase,detail):
        # Hardware-free end; actual cleanup and context logic tested separately.
        SimObservation.finish(self,phase,detail)


class MissionTests(unittest.TestCase):
    def run_case(self,hit,timeout=120):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);m.hit=lambda:hit(m);m.start_search({'profile':profile(),'motion':settings(timeout=timeout)},'a'*16,m.now)
            for _ in range(3000):
                m.advance()
                if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertFalse(m.camera_on)
            if m.search_result:
                self.assertTrue((Path(td)/'ball_location.json').exists());self.assertTrue((Path(td)/'ball_reference.jpg').exists())
            return m
    def test_found_and_signal(self):
        m=self.run_case(lambda m:True);self.assertEqual(m.sound_calls,[1]);self.assertIsNotNone(m.search_result)
        self.assertTrue(all(v==w==0 for phase,v,w in m.commands if phase=='Scanning sector'))
    def test_candidate_gets_extra_stationary_frames(self):
        # First five frames contain only one hit; confirmation arrives later.
        m=self.run_case(lambda m:m.phase=='Scanning sector' and getattr(m,'scan_total',0) in (1,6,7,9))
        self.assertIsNotNone(m.search_result);self.assertGreater(m.scan_total,5)
        self.assertEqual(m.search_stats['sectors'],0)
        self.assertTrue(all(v==w==0 for phase,v,w in m.commands if phase=='Scanning sector'))
    def test_moving_candidate_stops_and_waits_for_confirmation(self):
        def hit(m):
            if m.phase=='Turning search' and m.search_stats['sectors']==1: return True
            return m.phase=='Scanning sector' and m.search_resume is not None and m.scan_total in (6,7,9)
        m=self.run_case(hit)
        self.assertIsNotNone(m.search_result);self.assertGreater(m.scan_total,5)
        self.assertEqual(m.search_stats['sectors'],1)
        self.assertTrue(all(v==w==0 for phase,v,w in m.commands if phase=='Scanning sector'))
    def test_isolated_candidate_does_not_trigger_approach(self):
        m=self.run_case(lambda m:m.phase=='Scanning sector' and getattr(m,'scan_total',0)==1,timeout=30)
        self.assertIsNone(m.search_result);self.assertEqual(m.sound_calls,[3])
        self.assertFalse(any(v>0 for _,v,w in m.commands))
    def test_scan_turn_and_confirm(self):
        m=self.run_case(lambda m:m.search_stats['sectors']>=2);self.assertEqual(m.sound_calls,[1]);self.assertTrue(any(w>0 for _,v,w in m.commands))
    def test_not_found_signal(self):
        m=self.run_case(lambda m:False,timeout=30);self.assertEqual(m.sound_calls,[3]);self.assertIsNone(m.search_result)
    def test_move_to_less_seen_viewpoint(self):
        m=self.run_case(lambda m:m.search_stats['viewpoints']>=2);self.assertGreaterEqual(m.search_stats['viewpoints'],2);self.assertEqual(m.sound_calls,[1]);self.assertTrue(any(v>0 for _,v,w in m.commands))
    def test_sensor_loss_stops(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);m.start_search({'profile':profile(),'motion':settings()},'a'*16,m.now)
            for _ in range(150):
                m.advance()
                if m.velocity!=(0.,0.):break
            self.assertNotEqual(m.velocity,(0.,0.));m.clear=False
            for _ in range(4):m.advance()
            self.assertEqual(m.velocity,(0.,0.));self.assertIn('stale',m.detail)
    def test_camera_loss_stops_turn(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);m.start_search({'profile':profile(),'motion':settings()},'a'*16,m.now)
            for _ in range(150):
                m.advance()
                if m.velocity!=(0.,0.):break
            self.assertNotEqual(m.velocity,(0.,0.));m.video=False
            for _ in range(4):m.advance()
            self.assertEqual(m.velocity,(0.,0.));self.assertIn('camera',m.detail)
            self.assertIsNone(m.search_result)
    def test_full_search_preserves_mission_radius(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);g=LocalGrid({**m.cfg,'radius':1.7},(0.,0.));fill_room(g)
            m.search_context=dict(pose=m.p,user=g.user,grid=g,gate=None,mission_radius=1.7)
            m.start_search({'profile':profile(),'motion':settings(manual=False)},'a'*16,m.now)
            self.assertEqual(m.grid.cfg['radius'],1.7);self.assertEqual(m.sc['radius'],1.7)
            self.assertTrue(m.grid.has_user)

    def test_saved_gate_is_first_target(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);g=LocalGrid(m.cfg,(0.,0.));fill_room(g)
            gate=dict(pose=[.28,.20,0.],width=.30,depth=.10)
            m.search_context=dict(pose=m.p,user=(0.,0.),grid=g,gate=gate)
            m.start_search({'profile':profile(),'motion':settings(manual=False)},'a'*16,m.now)
            for _ in range(100):
                m.advance()
                if m.phase=='Turning search':break
            self.assertEqual(m.phase,'Turning search',m.detail);self.assertEqual(m.gate,gate)
            self.assertAlmostEqual(m.search_target,math.atan2(.20,.28-.85),delta=.01)
    def test_observation_context_retained_before_parent_finish(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimSearch(td);m.step='observe';m.grid=LocalGrid(m.cfg,(0.,0.));m.user=(0.,0.);m.last_pose=m.p;m.gate=None
            with patch('observation.Observation.finish'):
                BallSearch.finish(m,'Complete','Done')
            self.assertTrue(m.search_context_valid(m.p));self.assertFalse(m.search_context_valid((0.,0.,0.)))
    def test_no_saved_pose_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimSearch(td)
            with self.assertRaisesRegex(ValueError,'No valid observation'):m.start_search({'profile':profile(),'motion':settings(manual=False)},'a'*16,m.now)

    def test_floor_search_checks_already_visible_gate_without_turn(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);m.p=(.30,0.,0.);g=LocalGrid(m.cfg,(0.,0.));fill_room(g)
            gate=dict(pose=[.80,.05,0.],width=.30,depth=.10)
            m.search_context=dict(pose=m.p,user=g.user,grid=g,gate=gate,floor_test=True)
            m.start_search({'profile':profile(),'motion':settings(manual=False)},'a'*16,m.now)
            self.assertFalse(m.grid.has_user)
            # Missing coverage must not prevent a stationary camera scan.
            def update():
                m.map_received=m.now;fill_room(m.grid);m.grid.coverage=[];return True
            m.update_map=update
            for _ in range(150):
                m.advance()
                if m.phase=='Scanning sector':break
            self.assertEqual(m.phase,'Scanning sector',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))

    def test_floor_search_real_turn_still_needs_lidar_coverage(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}):
            m=SimSearch(td);m.p=(.30,0.,0.);g=LocalGrid(m.cfg,(0.,0.));fill_room(g)
            gate=dict(pose=[.30,.60,0.],width=.30,depth=.10)
            m.search_context=dict(pose=m.p,user=g.user,grid=g,gate=gate,floor_test=True)
            m.start_search({'profile':profile(),'motion':settings(manual=False)},'a'*16,m.now)
            def update():
                m.map_received=m.now;fill_room(m.grid);m.grid.coverage=[];return True
            m.update_map=update
            for _ in range(250):
                m.advance()
                if m.phase=='Stopped':break
            self.assertEqual(m.phase,'Stopped',m.detail);self.assertIn('LiDAR coverage insufficient',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))

if __name__=='__main__':unittest.main()
