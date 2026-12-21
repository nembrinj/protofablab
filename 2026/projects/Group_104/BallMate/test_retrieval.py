"""Geometry and hardware-free tests for the independent retrieval stages."""
import math
import json
import unittest
import tempfile
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
from retrieval import Retrieval, capture_heading, capture_pose, pickup_view_pose, shifted_grid, loaded_turn_blocked, loaded_reverse_clear
from docking import Docking
from exploration import LocalGrid, distance, wrap, arc
from test_docking import FakeGuard, record, gate
from test_observation import config, profile, detection, SimObservation
from test_exploration import fill_room


class SimLoaded(Retrieval):
    def __init__(self, folder):
        c=config(); super().__init__(S(),c['exploration'],'',c['deployment'],'','',c['ball'],c['observation'],search_cfg=c['search'],dock_cfg=c['docking'],retrieval_cfg=c['retrieval'])
        self.setup_error=None; self.now=100.; self.p=(0.,0.,0.); self.last_pose=self.p
        self.folder=folder; self.velocity=(0.,0.); self.commands=[]; self.seq=0; self.clear=True; self.camera_on=False
        self.odom=S(header=S(frame_id='odom'),twist=S(twist=S(linear=S(x=0.),angular=S(z=0.))))
        self.scan=S(header=S(stamp=S(sec=1,nanosec=0)))
        self.node=S(count_subscribers=lambda _:1,count_publishers=lambda _:0)
        self.grid=LocalGrid(self.cfg,(0.,0.));fill_room(self.grid)
        self.step='dock'; self.phase='Complete'; self.dock_result={'servo_angle':-44.}; self.retrieval_stage='docked'
        self.retrieval_data=dict(home=(0.,0.,0.),frame='odom',profile=profile(),front=.20,half_width=.20,closed=22.,ball=[.65,.25],pose=self.p)
        self.ball=(.65,.25); self.servo_calls=[]; self.block=False; self.video=True
    fresh=SimObservation.fresh; pose=SimObservation.pose; check_camera=SimObservation.check_camera
    check_start=SimObservation.check_start; prepare_camera=SimObservation.prepare_camera
    def check_servo_owner(self,cfg): pass
    def spawn_guard(self): self.guard=FakeGuard()
    def velocity_publishers(self):
        return [S(node_name=self.guard_name,node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')] if self.guard is not None and self.guard.poll() is None else []
    def update_map(self):
        self.map_received=self.now; self.grid.coverage=[(i*math.pi/180,True) for i in range(360)]
        self.grid.latest_hits={self.grid.cell(arc(self.p,.15,0.))} if self.block else set()
        return True
    def send(self,v,w): self.velocity=(v,w); self.commands.append((self.phase,v,w))
    def launch_camera(self): self.camera_on=True; self.camera_live=True; self.camera_proc=S(poll=lambda:None)
    def close_hardware(self): self.camera_on=False; self.camera_live=False; self.camera_proc=None; self.servo_proc=None
    def launch_servo(self):
        self.servo_calls.append((self.dcfg['servo_closed'],self.dcfg['servo_open']));self.servo_proc=S(poll=lambda:0)
    def read_frame(self,now):
        self.seq+=1; p=self.p; dx=self.ball[0]-p[0];dy=self.ball[1]-p[1]
        angle=wrap(math.atan2(dy,dx)-p[2]); r=math.hypot(dx,dy); pr=self.retrieval_data['profile']
        d={**detection(),'x':320-320/math.tan(math.pi/6)*math.tan(angle),'radius':pr['distance']*pr['radius']/r}
        return dict(seq=self.seq,received=now,width=640,height=480,detection=d if self.video else None),b'jpeg'
    def advance(self):
        self.now+=.1;v,w=self.velocity
        self.p=arc(self.p,v*.1,w/v) if v else (*self.p[:2],wrap(self.p[2]+w*.1))
        self.odom.twist.twist.linear.x=v; self.odom.twist.twist.angular.z=w
        with patch('exploration.time.monotonic',return_value=self.now): self.tick(self.now)
    def run_until_done(self):
        for _ in range(2500):
            self.advance()
            if self.phase in ('Complete','Stopped'): return
        raise AssertionError('No terminal state: '+self.detail)


class RetrievalTests(unittest.TestCase):
    def test_backoff_preserves_asymmetric_footprint_and_user_gap(self):
        c={**config()['exploration'],'radius':2.,'front_extent':.30,'half_width':.11}
        g=LocalGrid(c,(-1.,0.));fill_room(g);g.coverage=[(i*math.pi/180,True) for i in range(360)]
        p=(0.,0.,0.);self.assertTrue(loaded_reverse_clear(g,p,.027))
        behind=g.cell((-.14,0.));g.latest_hits={behind}
        self.assertFalse(loaded_reverse_clear(g,p,.027));g.latest_hits.clear()
        g.cells.pop(behind,None);self.assertFalse(loaded_reverse_clear(g,p,.027))
        g.cells[behind]=0;g.user=(-.50,0.)
        self.assertFalse(loaded_reverse_clear(g,p,.027))

    def test_gate_offset_at_multiple_headings(self):
        for h in (0.,math.pi/2,math.pi,-.8):
            q=capture_pose((1.,2.),h,.10,.05)
            self.assertAlmostEqual(q[0]+.10*math.cos(h)-.05*math.sin(h),1.)
            self.assertAlmostEqual(q[1]+.10*math.sin(h)+.05*math.cos(h),2.)
        h=capture_heading((0.,0.,0.),(.4,0.),.05)
        self.assertLess(h,0.);self.assertAlmostEqual(math.sin(-h)*.4,.05)
    def test_grid_rebase_preserves_world_cells(self):
        c=config()['exploration'];g=LocalGrid(c,(0.,0.));g.cells={(1,2):1,(-1,3):0}
        q=shifted_grid(g,c,(0.,0.,0.));self.assertEqual(len(q.cells),2)
        for (i,j),v in g.cells.items(): self.assertEqual(q.cells[q.cell(((i+.5)*g.res,(j+.5)*g.res))],v)
    def test_loaded_travel_capture_and_return(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.retrieval_stage,'positioned')
            self.assertEqual(m.servo_calls,[(-44.,22.),(22.,0.)]);self.assertFalse(m.camera_on)
            x,y,h=m.p;left=m.rc['gate_left']+m.rc['pickup_right_extra'];self.assertLess(distance((x+.10*math.cos(h)-left*math.sin(h),y+.10*math.sin(h)+left*math.cos(h)),m.ball),.025)
            self.assertLessEqual(max(abs(w) for _,_,w in m.commands),.15+1e-9)
            self.assertLessEqual(max(v for _,v,_ in m.commands),.04+1e-9)
            self.assertTrue(any(phase=='Moving with gates' and v>0 for phase,v,_ in m.commands))
            m.start_deliver({},'c'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.retrieval_stage,'done')
            self.assertEqual(m.servo_calls,[(-44.,22.),(22.,0.),(0.,22.)]);self.assertLess(distance(m.p,(0.,0.)),.025)
    def test_camera_centered_staging_independent_of_gate_offset(self):
        camera={'camera_yaw_deg':0.,'camera_forward_offset':0.,'camera_left_offset':0.}
        p=(0.,0.,0.); ball=(.65,.25)
        q=pickup_view_pose(p,ball,.30,camera)
        self.assertAlmostEqual(distance(q,ball),.30)
        self.assertAlmostEqual(q[2],math.atan2(.25,.65))
        self.assertEqual(pickup_view_pose(p,(.20,0.),.30,camera),p)
        camera.update(camera_yaw_deg=10.,camera_forward_offset=.03,camera_left_offset=.02)
        q=pickup_view_pose(p,ball,.30,camera)
        yaw=q[2]+math.radians(10.)
        ox=q[0]+.03*math.cos(q[2])-.02*math.sin(q[2])
        oy=q[1]+.03*math.sin(q[2])+.02*math.cos(q[2])
        self.assertLess(distance((ox+.30*math.cos(yaw),oy+.30*math.sin(yaw)),ball),1e-9)
        self.assertAlmostEqual(math.atan2(q[1]-p[1],q[0]-p[0]),q[2])

    def test_pickup_one_camera_estimate_one_final_turn(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); original=list(m.retrieval_data['ball'])
            m.ball=(original[0]+.01,original[1]); turns=[]; estimates=[]
            turn=m.loaded_turn
            def record_turn(h,next_phase,now):
                turns.append((m.loaded_next,m.phase, m.camera_on))
                return turn(h,next_phase,now)
            m.loaded_turn=record_turn
            from retrieval import estimate_ball
            def record_estimate(*args):
                estimates.append(m.p); return estimate_ball(*args)
            with patch('retrieval.estimate_ball',side_effect=record_estimate):
                m.start_collect({},'b'*16,m.now); m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(len(estimates),1)
            self.assertAlmostEqual(distance(estimates[0],original),.30,delta=.025)
            self.assertEqual(m.retrieval_data['ball_before_pickup'],original)
            self.assertLess(distance(m.retrieval_data['ball'],m.ball),.001)
            self.assertLess(distance(m.retrieval_data['ball_verified'],m.ball),.001)
            self.assertEqual([t[0] for t in turns],['visual','pickup'])
            self.assertFalse(turns[-1][2])
            self.assertFalse(m.camera_on)
            self.assertFalse(any(w for phase,v,w in m.commands if phase=='Moving with gates'))

    def test_pickup_mismatch_waits_stationary_without_search_turn(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); original=list(m.retrieval_data['ball']); calls=[]
            def estimate(*args):
                calls.append(1)
                return {'position':[original[0]+.20,original[1]]}
            with patch('retrieval.estimate_ball',side_effect=estimate):
                m.start_collect({},'b'*16,m.now); m.run_until_done()
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('no blind pickup',m.detail)
            self.assertGreater(len(calls),1)
            self.assertEqual(m.loaded_saved_ball,tuple(original))
            self.assertEqual(m.servo_calls,[(-44.,22.)])
            self.assertFalse(any(v or w for phase,v,w in m.commands if phase=='Checking ball for pickup'))
            self.assertFalse(m.camera_on)

    def test_aligned_pickup_does_not_turn_again(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.rc['pickup_right_extra']=-m.rc['gate_left']
            m.ball=(.65,0.);m.retrieval_data['ball']=list(m.ball)
            turns=[];turn=m.loaded_turn
            def record(h,next_phase,now):
                turns.append(m.loaded_next);return turn(h,next_phase,now)
            m.loaded_turn=record;m.start_collect({},'b'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertNotIn('pickup',turns)

    def test_pickup_corridor_recovers_after_fresh_clear_scans(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now)
            for _ in range(1500):
                m.advance()
                if m.phase=='Checking pickup corridor':break
            self.assertEqual(m.phase,'Checking pickup corridor',m.detail)
            m.block=True
            for _ in range(15):m.advance()
            self.assertEqual(m.phase,'Checking pickup corridor',m.detail)
            self.assertIn('fresh hits',m.detail)
            self.assertEqual(m.servo_calls,[(-44.,22.)])
            self.assertEqual(m.velocity,(0.,0.))
            m.block=False
            for _ in range(2):m.advance()
            self.assertEqual(m.phase,'Checking pickup corridor')
            m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(m.servo_calls,[(-44.,22.),(22.,0.)])

    def test_pickup_persistent_block_does_not_open(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now)
            for _ in range(1500):
                m.advance()
                if m.phase=='Checking pickup corridor':break
            self.assertEqual(m.phase,'Checking pickup corridor',m.detail)
            m.block=True;m.run_until_done()
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('Pickup opening corridor blocked after fresh-scan recovery',m.detail)
            self.assertEqual(m.servo_calls,[(-44.,22.)])
            self.assertFalse(any(v or w for phase,v,w in m.commands if phase=='Checking pickup corridor'))

    def test_pickup_forward_extra_changes_target_not_envelope(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.rc['pickup_forward_extra']=.04
            m.start_collect({},'b'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            x,y,h=m.retrieval_data['pickup'];left=m.pickup_left(False)
            self.assertAlmostEqual(m.pickup_forward(),.06)
            self.assertLess(distance((x+.06*math.cos(h)-left*math.sin(h),y+.06*math.sin(h)+left*math.cos(h)),m.ball),.001)
            self.assertEqual(m.grid.cfg['front_extent'],.20)
            self.assertAlmostEqual(m.pickup_left(False),m.pickup_left(True))

    def test_open_gate_obstacle_stops(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now);m.block=True;m.run_until_done()
            self.assertEqual(m.phase,'Stopped');self.assertFalse(any(v or w for _,v,w in m.commands));self.assertEqual(m.servo_calls,[(-44.,22.)])
    def test_pickup_needs_confirmation_and_valid_pose(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td)
            with self.assertRaisesRegex(ValueError,'No valid pickup'): m.start_deliver({},'c'*16,m.now)
            m.p=(.1,0.,0.)
            with self.assertRaisesRegex(ValueError,'No valid completed docking'): m.start_collect({},'b'*16,m.now)
    def test_visual_disagreement_no_pickup(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.ball=(.83,.25);m.start_collect({},'b'*16,m.now);m.run_until_done()
            self.assertEqual(m.phase,'Stopped',m.detail);self.assertIn('no blind pickup',m.detail);self.assertEqual(m.servo_calls,[(-44.,22.)])
    def test_dock_transition_uses_retrieval_profile_only(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimLoaded(td);m.step='search';m.phase='Retrieval transition';m.retrieval_stage='to_dock';m.phase_since=m.now
            m.dock_memory=dict(record=record(),gate=gate(),open_angle=-40.);m.search_context=dict(grid=m.grid,pose=m.p,user=m.grid.user,gate=gate())
            m.search_result={'position':m.ball};m._tick(m.now,m.now)
            self.assertEqual(m.retrieval_stage,'dock');self.assertEqual(m.dock_stage,'return');self.assertTrue(m.dock_test)
            self.assertAlmostEqual(m.dock_result['insertion_extra'],.05)
            self.assertAlmostEqual(m.dock_slow_distance,.06)
            self.assertAlmostEqual(m.dock_cfg['standalone_insertion_extra'],.04)
            self.assertAlmostEqual(m.dock_cfg['slow_approach_distance'],.08)
    def test_deploy_transition_starts_search_without_side_leg(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.step='deploy';m.phase='Retrieval transition';m.retrieval_stage='to_search';m.phase_since=m.now
            m.gate=gate();m.dock_memory=dict(record=record(),gate=gate(),open_angle=-40.)
            with patch.object(Docking,'start_search') as start:
                m._tick(m.now,m.now)
                self.assertEqual(m.retrieval_stage,'search')
                args=start.call_args.args
                self.assertFalse(args[0]['motion']['manual'])
                self.assertEqual(m.search_context['gate'],m.gate)
                self.assertEqual(m.search_context['pose'],m.p)
                self.assertTrue(m.search_context['floor_test'])
    def test_lost_sensor_stops_loaded_motion(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now);m.clear=False;m.run_until_done()
            self.assertEqual(m.phase,'Stopped');self.assertIn('stale',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))
    def test_transient_sensor_loss_pauses_and_resumes_saved_pickup(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); m.start_collect({},'b'*16,m.now)
            for _ in range(1500):
                m.advance()
                if m.phase=='Moving with gates' and m.loaded_next=='pickup' and m.velocity[0]>0: break
            self.assertEqual(m.phase,'Moving with gates',m.detail)
            self.assertEqual(m.loaded_next,'pickup')
            target=tuple(m.loaded_target); servo=list(m.servo_calls)
            m.clear=False; m.last_control=0.
            for _ in range(10):
                m.advance()
                self.assertEqual(m.velocity,(0.,0.))
                self.assertEqual(m.phase,'Moving with gates',m.detail)
            self.assertEqual(tuple(m.loaded_target),target)
            self.assertEqual(m.servo_calls,servo)
            m.clear=True
            for _ in range(2):
                m.advance(); self.assertEqual(m.velocity,(0.,0.))
            m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(tuple(m.loaded_target),target)
            self.assertEqual(m.servo_calls,servo)

    def test_sensor_recovery_rechecks_obstacle_before_motion(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); m.start_collect({},'b'*16,m.now)
            for _ in range(1500):
                m.advance()
                if m.phase=='Moving with gates' and m.loaded_next=='pickup' and m.velocity[0]>0: break
            self.assertEqual(m.loaded_next,'pickup')
            m.clear=False; m.last_control=0.; m.advance(); idx=len(m.commands)
            m.block=True; m.clear=True; m.run_until_done()
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('corridor blocked',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands[idx:]))

    def test_stale_during_running_servo_does_not_restart_ramp(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); m.start_collect({},'b'*16,m.now)
            for _ in range(250):
                m.advance()
                if m.phase=='Closing gates for travel': break
            self.assertEqual(m.phase,'Closing gates for travel')
            m.servo_proc=S(poll=lambda:None)
            m.clear=False; m.last_control=0.; m.advance()
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('during servo operation',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))

    def test_stop_disables_pending_continuation(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.abort('Stopped by user.')
            self.assertIsNone(m.retrieval_stage)
            with self.assertRaises(ValueError):m.start_collect({},'b'*16,m.now)

    def test_small_measured_half_width_keeps_robot_envelope(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td)
            m.retrieval_data.update(front=.30,half_width=.06)
            m.start_collect({},'b'*16,m.now)
            self.assertAlmostEqual(m.cfg['half_width'],.11)
            self.assertAlmostEqual(m.cfg['front_extent'],.30)

    def test_partial_closure_failure_prevents_wheel_motion(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now)
            def fail(): m.servo_proc=S(poll=lambda:1)
            m.launch_servo=fail;m.run_until_done()
            self.assertEqual(m.phase,'Stopped');self.assertIn('closure command failed',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))
            self.assertIsNone(m.retrieval_stage)

    def test_partial_closure_is_stationary_before_travel(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now)
            m.run_until_done()
            self.assertEqual(m.phase,'Complete',m.detail)
            cmds=m.commands; first=next(i for i,(_,v,w) in enumerate(cmds) if v or w)
            self.assertTrue(any(phase=='Closing gates for travel' for phase,_,_ in cmds[:first]))
            self.assertFalse(any(v or w for phase,v,w in cmds if phase=='Closing gates for travel'))
            self.assertEqual(m.retrieval_data['travel_angle'],0.)

    def test_loaded_guard_serializes_configuration(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.start_collect({},'b'*16,m.now)
            with patch('retrieval.subprocess.Popen',return_value=S(stdin=S(fileno=lambda:5))) as launch,patch('retrieval.os.set_blocking'):
                Retrieval.spawn_guard(m)
            settings=json.loads(launch.call_args.args[0][-1]);self.assertTrue(settings['allow_right_turn'])
            self.assertAlmostEqual(settings['speed'],.04)
            self.assertTrue(settings['allow_reverse'])
            m.retrieval_data['full']=True
            with patch('retrieval.subprocess.Popen',return_value=S(stdin=S(fileno=lambda:5))) as launch,patch('retrieval.os.set_blocking'):
                Retrieval.spawn_guard(m)
            settings=json.loads(launch.call_args.args[0][-1]);self.assertTrue(settings['allow_reverse'])
            self.assertEqual(settings['reverse_speed'],.015)

    def test_initial_retrieval_uses_fixed_geometry(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td);m.reusable_exploration=lambda p:False;m.dcfg=dict(m.deploy_base)
            with patch.object(Docking,'start_deploy'):
                m.start_retrieval(dict(profile=profile(),deployment={}),'b'*16,m.now)
            self.assertAlmostEqual(m.retrieval_data['half_width'],.06)
            self.assertAlmostEqual(m.retrieval_data['front'],.30)
            self.assertAlmostEqual(m.rc['gate_inner_length'],.10)

    def test_floor_grid_ignores_virtual_person_but_not_obstacles(self):
        c=config()['exploration']; g=LocalGrid(c,(0.,0.)); fill_room(g); p=(.30,0.,0.)
        self.assertFalse(g.rotation_safe(p)); self.assertFalse(g.safe(p)); self.assertFalse(g.arc_safe(p,.05,0.))
        g.has_user=False
        self.assertTrue(g.rotation_safe(p)); self.assertTrue(g.safe(p)); self.assertTrue(g.arc_safe(p,.05,0.))
        cell=g.cell(p); g.cells[cell]=1
        self.assertFalse(g.rotation_safe(p)); self.assertFalse(g.safe(p)); self.assertFalse(g.arc_safe(p,.05,0.))
        del g.cells[cell]
        self.assertFalse(g.rotation_safe(p)); self.assertFalse(g.safe(p)); self.assertFalse(g.arc_safe(p,.05,0.))

    def test_turn_sector_excludes_only_unswept_cells(self):
        c=config()['exploration']; c.update(front_extent=.30,half_width=.11)
        g=LocalGrid(c,(0.,0.)); fill_room(g); p=(0.,0.,0.)
        rear=g.cell((-.35,0.)); g.cells.pop(rear)
        self.assertIn(rear,g.turn_blocked(p))
        self.assertNotIn(rear,loaded_turn_blocked(g,p,.20))
        front=g.cell((.25,0.));g.cells.pop(front)
        self.assertIn(front,loaded_turn_blocked(g,p,.20))
        g.cells[front]=0; g.latest_hits={front}
        self.assertIn(front,loaded_turn_blocked(g,p,.20))
        self.assertIn(rear,loaded_turn_blocked(g,p,math.pi))

    def test_four_cm_loaded_turn_still_blocks_physical_hits(self):
        c=config()['exploration'];c.update(front_extent=.30,half_width=.11)
        g=LocalGrid(c,(0.,0.));old=LocalGrid({**c,'clearance':.12},(0.,0.))
        fill_room(g);fill_room(old);p=(0.,0.,0.)
        far=g.cell((.425,.025));g.cells[far]=old.cells[far]=1
        self.assertNotIn(far,loaded_turn_blocked(g,p,.20))
        self.assertIn(far,loaded_turn_blocked(old,p,.20))
        near=g.cell((.275,.025));g.latest_hits={near}
        self.assertIn(near,loaded_turn_blocked(g,p,.20))
        g.latest_hits.clear();g.cells.pop(near)
        self.assertIn(near,loaded_turn_blocked(g,p,.20))

    def test_loaded_turn_recovers_after_three_fresh_clear_scans(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); m.start_collect({},'b'*16,m.now); m.block=True
            for _ in range(250):
                m.advance()
                if getattr(m,'loaded_clearance_since',None) is not None: break
            self.assertIsNotNone(m.loaded_clearance_since)
            self.assertEqual(m.velocity,(0.,0.)); self.assertIn('occupied',m.detail)
            m.block=False
            for _ in range(250):
                m.advance()
                if m.velocity[1]: break
            self.assertNotEqual(m.velocity[1],0.); self.assertIsNone(m.loaded_clearance_since)
            self.assertGreaterEqual(m.now-m.loaded_progress_at,0.)
            m.run_until_done(); self.assertEqual(m.phase,'Complete',m.detail)

    def test_loaded_turn_missing_lidar_coverage_stops(self):
        with tempfile.TemporaryDirectory() as td:
            m=SimLoaded(td); m.start_collect({},'b'*16,m.now)
            update=m.update_map
            def missing():
                update(); m.grid.coverage=[]; return True
            m.update_map=missing; m.run_until_done()
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('LiDAR coverage insufficient',m.detail)
            self.assertFalse(any(v or w for _,v,w in m.commands))

if __name__=='__main__': unittest.main()
