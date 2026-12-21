"""Mission orchestration and user separation without physical hardware."""
import math
import sys
import types
from types import SimpleNamespace as S
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import main
from docking import Docking
from observation import Observation
from test_docking import FakeGuard
from exploration import LocalGrid, distance, choose_space, wrap
from retrieval import delivery_pose, delivery_leg_clear
from test_docking import record, gate
from test_exploration import fill_room
from test_observation import config, profile
from test_retrieval import SimLoaded


def settings():
    c=config()
    def section(name): return {k:c[name][k] for k in c[name]['limits']}
    return dict(profile=profile(),exploration={**section('exploration'),'user_distance':.8,'radius':1.5},
                deployment=section('deployment'),observation={**section('observation'),'manual':False},
                search={**section('search'),'manual':False})


def full_context(m):
    m.user=(-.8,0.)
    g=LocalGrid({**m.cfg,'radius':2.0},m.user); fill_room(g); m.grid=g
    m.cfg={**m.cfg,'radius':2.0}
    m.retrieval_data.update(full=True,user=m.user,home=(0.,0.,0.),front=.30,half_width=.06,mission_radius=2.0)
    m.retrieval_data.update({k:v for k,v in settings().items() if k in ('deployment','observation','search')})
    m.ball=(.50,.15);m.retrieval_data['ball']=list(m.ball)
    return g


class FullMissionTests(unittest.TestCase):
    def test_full_rejects_radius_too_small_for_virtual_wall(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.ready_deploy=lambda:True;m.servo_initialized_angle=22.
            a=settings();a['exploration']['radius']=1.0
            with self.assertRaisesRegex(ValueError,'Virtual wall'):m.start_full(a,'a'*16,m.now)

    def test_full_start_uses_measured_user_and_profile(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.ready_deploy=lambda:True;m.servo_initialized_angle=22.
            def start(args,ident,ping):
                m.user=(-args['user_distance'],0.);m.phase='Preparing';m.step='explore'
            with patch.object(Docking,'start',side_effect=start) as launch:
                m.start_full(settings(),'a'*16,m.now)
            self.assertEqual(launch.call_count,1);self.assertEqual(m.retrieval_stage,'explore')
            self.assertEqual(m.retrieval_data['user'],(-.8,0.));self.assertTrue(m.retrieval_data['full'])
            self.assertEqual(m.retrieval_data['profile']['slot'],profile()['slot'])
            self.assertEqual(m.retrieval_data['mission_radius'],1.5)
            self.assertGreater(m.cfg['placement_min_user_distance'],.85)
            self.assertLess(m.cfg['placement_min_user_distance'],.95)

    def test_full_rejects_standalone_settings_or_unsafe_angle(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.ready_deploy=lambda:True;m.servo_initialized_angle=22.
            a=settings();a['search']['manual']=True
            with self.assertRaisesRegex(ValueError,'saved user'):m.start_full(a,'a'*16,m.now)
            m.rc['travel_angle']=22.
            with self.assertRaisesRegex(ValueError,'strictly between'):m.start_full(settings(),'a'*16,m.now)

    def test_full_transitions_preserve_user_until_docking(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)),patch('retrieval.time.monotonic',return_value=100.):
            m=SimLoaded(td);g=full_context(m);m.retrieval_stage='explore';m.step='explore';m.phase='Facing user'
            m.finish('Complete','Exploration finished');self.assertEqual(m.retrieval_stage,'to_deploy')
            def deploy(*a):
                m.step='deploy';m.phase='Preparing deployment';m.dcfg=dict(m.deploy_base);m.gate=gate();m.calibration=record()
            with patch.object(Docking,'start_deploy',side_effect=deploy):m._tick(m.now,m.now)
            self.assertEqual(m.retrieval_stage,'deploy');m.finish('Complete','Deployment finished')
            self.assertEqual(m.retrieval_stage,'to_observe');self.assertEqual(m.obs_context['user'],m.user)
            def observe(*a):m.step='observe';m.phase='Observing ball'
            with patch.object(Docking,'start_observe',side_effect=observe) as launch:m._tick(m.now,m.now)
            self.assertFalse(launch.call_args.args[0]['motion']['manual']);m.obs_result={'cue_sent':True,'possible_shot':True}
            m.finish('Complete','Observation finished');self.assertEqual(m.retrieval_stage,'to_search')
            ctx=m.search_context;self.assertIs(ctx['grid'],g);self.assertEqual(ctx['user'],m.user)
            def search(*a):m.step='search';m.phase='Finishing search';m.search_result={'position':list(m.ball)}
            with patch.object(Docking,'start_search',side_effect=search) as launch:m._tick(m.now,m.now)
            self.assertFalse(launch.call_args.args[0]['motion']['manual']);self.assertIs(m.search_context,ctx)
            m.finish('Complete','Search finished');self.assertEqual(m.retrieval_stage,'to_dock')
            m._tick(m.now,m.now);self.assertEqual(m.retrieval_stage,'dock');self.assertFalse(m.dock_test)
            self.assertTrue(m.grid.has_user);self.assertEqual(m.grid.user,m.user)
            self.assertEqual(m.grid.cfg['radius'],2.0)
            self.assertEqual(m.dock_result['insertion_extra'],.05);self.assertEqual(m.dock_slow_distance,.06)
            m.dock_result.update(servo_angle=-44.,movement_complete=True,visual={'direction_confirmed':True},servo_ramp_progress=1.);m.finish('Complete','Docking finished')
            self.assertEqual(m.retrieval_stage,'to_collect');self.assertEqual(m.phase,'Retrieval transition')
            self.assertFalse(m.commands)

    def test_full_shot_reuses_live_camera_and_preview_id(self):
        sound=types.ModuleType('turtlebot3_msgs.srv');sound.Sound=S(Request=lambda:S(value=None))
        with tempfile.TemporaryDirectory() as td,patch.dict(sys.modules,{'turtlebot3_msgs.srv':sound}),patch('retrieval.time.monotonic',return_value=100.):
            m=SimLoaded(td);full_context(m);m.retrieval_stage='observe';m.step='observe';m.phase='Observing ball'
            m.command_id='a'*16;m.camera_dir=str(Path(td)/m.command_id)
            m.dcfg={**m.deploy_base,'camera_mode':'ball','ball_profile':m.retrieval_data['profile']}
            m.gate=gate();m.obs_result={'cue_sent':True,'possible_shot':True};m.guard=FakeGuard()
            m.node.create_client=lambda *a:S();m.node.destroy_client=lambda *a:None
            m.launch_camera();proc=m.camera_proc;folder=m.camera_dir
            m.check_start=lambda *a,**kw: Observation.check_start(m,*a,**kw)
            with patch.object(Observation,'_tick'),patch.object(m,'prepare_camera',side_effect=AssertionError('camera restarted')),patch.object(m,'check_camera',side_effect=AssertionError('existing camera rejected')):
                m._tick(m.now,m.now)
                self.assertEqual(m.retrieval_stage,'to_search');self.assertTrue(m.camera_handoff)
                self.assertIs(m.camera_proc,proc);self.assertTrue(m.guard.stdin.closed)
                m._tick(m.now,m.now)
                self.assertEqual(m.retrieval_stage,'search');self.assertIs(m.camera_proc,proc)
                self.assertEqual(m.command_id,'a'*16);self.assertEqual(m.camera_dir,folder)
                self.assertFalse(m.camera_handoff);self.assertEqual(m.search_frames,[])
                m.abort('Stopped by user.');self.assertFalse(m.camera_on)

    def test_stop_during_camera_handoff_closes_camera(self):
        with tempfile.TemporaryDirectory() as td,patch('retrieval.time.monotonic',return_value=100.):
            m=SimLoaded(td);full_context(m);m.retrieval_stage='observe';m.step='observe';m.phase='Observing ball'
            m.obs_result={'cue_sent':True,'possible_shot':True};m.launch_camera();m.guard=FakeGuard()
            with patch.object(Observation,'_tick'):m._tick(m.now,m.now)
            self.assertTrue(m.camera_handoff);m.abort('Stopped by user.')
            self.assertFalse(m.camera_handoff);self.assertFalse(m.camera_on);self.assertEqual(m.phase,'Stopped')

    def test_no_shot_or_no_ball_stops_full_mission(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.retrieval_stage='observe';m.step='observe';m.obs_result={'cue_sent':True,'possible_shot':False}
            m.finish('Complete','Observation timeout');self.assertEqual(m.phase,'Stopped');self.assertEqual(m.full_terminal,'stopped')
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.retrieval_stage='search';m.step='search';m.search_result=None
            m.finish('Complete','No ball');self.assertEqual(m.phase,'Stopped');self.assertIsNone(m.retrieval_data)

    def test_lost_user_map_blocks_transition(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.retrieval_stage='to_search';m.phase='Retrieval transition';m.phase_since=m.now;m.grid.has_user=False
            with self.assertRaisesRegex(RuntimeError,'Saved user map lost'):m._tick(m.now,m.now)

    def test_stop_while_waiting_for_confirmation(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.abort('Stopped by user.')
            self.assertEqual(m.phase,'Stopped');self.assertEqual(m.full_terminal,'stopped')
            with self.assertRaises(ValueError):m.start_collect({},'b'*16,m.now)

    def test_full_loaded_capture_and_return_to_safe_standoff(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.retrieval_stage='dock'
            m.dock_result.update(movement_complete=True,visual={'direction_confirmed':True},servo_ramp_progress=1.)
            with patch('exploration.time.monotonic',return_value=m.now):m.finish('Complete','Docking finished')
            self.assertEqual(m.retrieval_stage,'to_collect');m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.retrieval_stage,'done');self.assertEqual(m.servo_calls,[(-44.,22.),(22.,0.),(0.,22.)])
            self.assertGreaterEqual(m.grid.person_gap(m.p),.30)
            self.assertEqual(m.grid.person_required,.42)
            self.assertLess(distance(m.p,m.retrieval_data['delivery']),.025)
            self.assertAlmostEqual(distance(m.retrieval_data['delivery'],m.retrieval_data['user']), .30+.30+.02,places=5)

    def test_full_closed_travel_and_reopening_after_fresh_confirmation(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m)
            read=m.read_frame; observed=[]; launch=m.launch_camera; launches=[]
            def frame(now):
                observed.append((m.phase,tuple(m.servo_calls)))
                # Model the physical occlusion: only closed gates reveal the ball.
                m.video=bool(m.servo_calls and m.servo_calls[-1]==(-44.,22.))
                return read(now)
            def camera():
                launches.append(m.phase);launch()
            m.read_frame=frame;m.launch_camera=camera
            m.start_collect({},'b'*16,m.now)
            # Stop at the automatic transition, before delivery.
            for _ in range(2500):
                m.advance()
                if m.retrieval_stage=='to_deliver' or m.phase=='Stopped':break
            self.assertEqual(m.retrieval_stage,'to_deliver',m.detail)
            self.assertEqual(m.servo_calls,[(-44.,22.),(22.,0.)])
            self.assertEqual(len(launches),1)
            self.assertTrue(any(phase=='Moving with gates' for phase,_ in observed))
            self.assertFalse(any(v or w for phase,v,w in m.commands if phase in ('Closing gates for travel','Opening pickup gates')))
            x,y,h=m.retrieval_data['pickup'];left=m.rc['gate_left']+m.rc['pickup_right_extra']
            self.assertAlmostEqual(left,.05)
            self.assertLess(distance((x+.10*math.cos(h)-left*math.sin(h),y+.10*math.sin(h)+left*math.cos(h)),m.ball),.001)
            self.assertAlmostEqual(m.grid.cfg['half_width'],.11)

    def test_gate_drift_backs_off_and_retries_original_target(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.start_collect({},'b'*16,m.now)
            for _ in range(500):
                m.advance()
                if m.phase=='Moving with gates' and m.velocity[0]>.01:break
            self.assertEqual(m.phase,'Moving with gates',m.detail)
            target=m.loaded_target;h=m.p[2]
            m.p=(m.p[0]-.027*math.sin(h),m.p[1]+.027*math.cos(h),h)
            for _ in range(500):
                m.advance()
                if m.phase=='Turning with gates' and m.loaded_backoff_attempts:break
            self.assertEqual(m.phase,'Turning with gates',m.detail)
            self.assertEqual(m.loaded_target,target)
            self.assertTrue(m.camera_on)
            self.assertAlmostEqual(distance(m.p,m.loaded_backoff_start),.02,delta=.003)
            reverse=[(v,w) for phase,v,w in m.commands if v<0]
            self.assertTrue(reverse);self.assertTrue(all(-.015<=v<0 and w==0 for v,w in reverse))
            m.run_until_done()
            self.assertEqual(m.retrieval_stage,'done',m.detail)

    def test_gate_drift_blocked_reverse_stops(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.start_collect({},'b'*16,m.now)
            for _ in range(500):
                m.advance()
                if m.phase=='Moving with gates' and m.velocity[0]>.01:break
            h=m.p[2];m.p=(m.p[0]-.027*math.sin(h),m.p[1]+.027*math.cos(h),h)
            m.grid.observed_direction=lambda *a,**kw:False
            m.run_until_done()
            self.assertEqual(m.phase,'Stopped');self.assertIn('backoff blocked',m.detail)
            self.assertFalse(any(v<0 for _,v,_ in m.commands))

    def test_gate_drift_retry_limit_and_final_pickup(self):
        for final_pickup in (False,True):
            with self.subTest(final_pickup=final_pickup),tempfile.TemporaryDirectory() as td:
                m=SimLoaded(td);full_context(m);m.start_collect({},'b'*16,m.now)
                for _ in range(1000):
                    m.advance()
                    if m.phase=='Moving with gates' and m.velocity[0]>.01 and (not final_pickup or m.loaded_next=='pickup'):break
                self.assertEqual(m.phase,'Moving with gates',m.detail)
                if final_pickup:self.assertEqual(m.loaded_next,'pickup')
                else:m.loaded_backoff_attempts=1
                h=m.p[2];m.p=(m.p[0]-.027*math.sin(h),m.p[1]+.027*math.cos(h),h)
                m.run_until_done()
                self.assertEqual(m.phase,'Stopped');self.assertIn('Travel drift with gates',m.detail)
                self.assertFalse(any(v<0 for _,v,_ in m.commands))

    def test_full_pickup_waits_for_ball_without_camera_search_turn(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);read=m.read_frame
            def frame(now):
                m.video=m.phase!='Checking ball for pickup' or now-m.phase_since>=4.
                return read(now)
            turns=[];turn=m.loaded_turn
            def record_turn(h,next_phase,now):
                turns.append((m.loaded_next,m.phase, m.camera_on))
                return turn(h,next_phase,now)
            m.loaded_turn=record_turn
            m.read_frame=frame;m.start_collect({},'b'*16,m.now)
            m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual([t[0] for t in turns if t[0]!='home'],['visual','pickup'])
            self.assertFalse(next(t[2] for t in turns if t[0]=='pickup'))
            self.assertEqual(m.servo_calls,[(-44.,22.),(22.,0.),(0.,22.)])

    def test_full_pickup_missing_ball_never_opens_or_drives_final_leg(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.video=False
            m.start_collect({},'b'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('no blind pickup',m.detail)
            self.assertEqual(m.servo_calls,[(-44.,22.)])
            self.assertFalse(any(v or w for phase,v,w in m.commands if phase=='Checking ball for pickup'))
            self.assertFalse(any(v or w for phase,v,w in m.commands if phase=='Opening pickup gates'))

    def test_automatic_dock_requires_completed_motion(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.retrieval_stage='dock'
            m.finish('Complete','Incomplete docking evidence')
            self.assertEqual(m.phase,'Stopped');self.assertIsNone(m.retrieval_data)
            self.assertFalse(m.servo_calls)

    def test_stop_pending_automatic_collection(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.retrieval_stage='dock'
            m.dock_result.update(movement_complete=True,visual={'direction_confirmed':True},servo_ramp_progress=1.)
            with patch('exploration.time.monotonic',return_value=m.now):m.finish('Complete','Docking finished')
            m.abort('Stopped by user.');m.advance()
            self.assertEqual(m.phase,'Stopped');self.assertFalse(m.servo_calls)

    def test_delivery_closer_without_changing_turn_clearance(self):
        c={**config()['exploration'],'radius':2.0,'front_extent':.30,'half_width':.11}
        g=LocalGrid(c,(0.,0.));fill_room(g);p=(1.1,0.,math.pi)
        old=delivery_pose(g,p);new=delivery_pose(g,p,.30)
        self.assertAlmostEqual(distance(old,g.user)-distance(new,g.user),.15+math.hypot(.30,.11)-.30)
        self.assertEqual(g.person_required,.42)
        self.assertTrue(delivery_leg_clear(g,p,new,.30))
        self.assertFalse(g.safe(new))
        self.assertEqual(g.person_required,.42)
        g.latest_hits.add(g.cell((.43,0.)))
        self.assertFalse(delivery_leg_clear(g,p,new,.30))
        self.assertEqual(g.person_required,.42)

    def test_person_blocks_loaded_turn_even_with_empty_map(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);full_context(m);m.grid.user=(-.20,0.);m.retrieval_data['user']=m.grid.user
            m.start_collect({},'b'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Stopped');self.assertIn('user clearance False',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))

    def test_delivery_pose_never_uses_user_or_original_start(self):
        c={**config()['exploration'],'radius':2.0,'front_extent':.30,'half_width':.11}
        g=LocalGrid(c,(0.,0.));fill_room(g);p=(1.1,0.,0.)
        q=delivery_pose(g,p);self.assertGreaterEqual(distance(q,g.user),g.body_radius+g.person_required)
        g.cells={};g.cache.clear()
        with self.assertRaisesRegex(RuntimeError,'No safe delivery pose'):delivery_pose(g,p)

    def test_full_gate_placement_reserves_space_for_loaded_turn(self):
        c=config()['exploration'];g=LocalGrid({**c,'radius':1.5,'placement_min_user_distance':.88},(0.,0.));fill_room(g)
        result=choose_space(g,(.65,0.,0.))
        self.assertIsNotNone(result);self.assertGreaterEqual(distance(result[0],g.user),.88)
        g.cfg['placement_min_user_distance']=1.6
        self.assertIsNone(choose_space(g,(.65,0.,0.)))

    def test_server_builds_full_command_without_resetting_profile(self):
        c=config();s=main.State(c);s.ball_profiles={profile()['slot']:profile()};now=time.monotonic()
        s.update(ssh='Connected',phase='Monitoring',last_pong=now,last_report=now,sensors={'scan':{'status':'Receiving'},'odom':{'status':'Receiving'}},mission={'ready':True,'deploy_ready':True,'phase':'Complete'})
        s.request_motion('full',{'slot':profile()['slot'],'user_distance':.80})
        cmd=s.pop_motion();self.assertEqual(cmd['step'],'full');self.assertEqual(cmd['settings']['exploration']['user_distance'],.80)
        self.assertFalse(cmd['settings']['observation']['manual']);self.assertFalse(cmd['settings']['search']['manual'])
        self.assertEqual(s.ball_profiles[profile()['slot']],profile())
        self.assertEqual(cmd['settings']['exploration']['radius'],c['exploration']['radius'])
        s.data['mission']={'ready':True,'deploy_ready':True,'phase':'Complete'}
        s.request_motion('full',{'slot':profile()['slot'],'user_distance':.80,'radius':1.8})
        self.assertEqual(s.pop_motion()['settings']['exploration']['radius'],1.8)
        s.data['mission']={'ready':True,'deploy_ready':True,'phase':'Complete','full_active':True}
        with self.assertRaisesRegex(ValueError,'stop the full mission'):s.request_motion('servo_init',{'angle':22.})

if __name__=='__main__':unittest.main()
