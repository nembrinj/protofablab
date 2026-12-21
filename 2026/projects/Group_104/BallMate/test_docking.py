"""Docking tests: synthetic images and simulated odometry, no real robot."""
import copy
import math
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import main
from docking import Docking, visual_match, visual_heading, shift_left, gate_cells, route_grid, route_to, insertion_blocked
from exploration import LocalGrid, arc, distance, wrap
from test_deployment import detection
from test_exploration import fill_room
from test_observation import config, SimObservation


def record():
    return dict(reference_robot_pose=[0.,0.,0.],push_end_pose=[.4,0.,0.],odom_frame='odom',funnel=detection())


def gate(): return dict(pose=[.55,0.,0.],width=.30,depth=.10,estimated=True)


def frame(i,x=176.,y=160.,r=90.,hit=True): return dict(seq=i,detection=detection(x,y,r) if hit else None)


class DockGeometryTests(unittest.TestCase):
    def test_reference_is_off_center(self):
        c={**config()['docking'],'reference_frames':5,'reference_hits':3}; v=visual_match([frame(i,hit=i!=1) for i in range(5)],record()['funnel'],c)
        self.assertTrue(v['matched']);self.assertEqual(v['dx'],0)
    def test_same_red_size_not_enough(self):
        c={**config()['docking'],'reference_frames':5,'reference_hits':3};v=visual_match([frame(i,x=320) for i in range(5)],record()['funnel'],c)
        self.assertFalse(v['matched'])
    def test_wrong_scale(self):
        c={**config()['docking'],'reference_frames':5,'reference_hits':3};v=visual_match([frame(i,r=50) for i in range(5)],record()['funnel'],c)
        self.assertFalse(v['matched'])
    def test_hue_mismatch(self):
        c={**config()['docking'],'reference_frames':5,'reference_hits':3}; samples=[frame(i) for i in range(5)]
        for m in samples: m['detection']['hsv_median']=[33,200,220]
        self.assertFalse(visual_match(samples,record()['funnel'],c)['matched'])
    def test_repeated_frame_not_confirmation(self):
        self.assertIsNone(visual_match([frame(1)]*9,record()['funnel'],config()['docking']))
    def test_precision_window_is_order_independent(self):
        c={**config()['docking'],'reference_frames':9,'reference_hits':7}; samples=[frame(i,x=x) for i,x in enumerate([175,176,177,176,175,178,176,230,100])]
        v=visual_match(samples,record()['funnel'],c)
        self.assertEqual(v['hits'],7); self.assertEqual(v['x'],176.)
        self.assertEqual(v,visual_match(list(reversed(samples)),record()['funnel'],c))
        self.assertIsNone(visual_match(samples[:8],record()['funnel'],c))

    def test_gate_overlay_keeps_raw_map(self):
        c=config();g=LocalGrid({**c['exploration'],'front_extent':.10},(0,0));fill_room(g)
        overlay=route_grid(g,gate());cells=gate_cells(g,gate())
        self.assertTrue(all(overlay.cells[k]==1 and g.cells[k]==0 for k in cells))
    def test_real_hit_and_unknown_always_block_physical_corridor(self):
        c=config();g=LocalGrid({**c['exploration'],'front_extent':.10},(0,0));fill_room(g)
        p=(.37,0.,0.);hit=g.cell((.49,0.));self.assertFalse(insertion_blocked(g,p,.03,gate(),g.cfg))
        g.latest_hits={hit};self.assertIn(hit,insertion_blocked(g,p,.03,gate(),g.cfg))
        g.latest_hits=set();g.cells.pop(hit);self.assertIn(hit,insertion_blocked(g,p,.03,gate(),g.cfg))
    def test_return_route_rejects_unknown(self):
        c=config();g=LocalGrid({**c['exploration'],'front_extent':.10},(0,0))
        self.assertIsNone(route_to(g,(.0,.3,0.),(0.,0.,0.),False))


class FakeGuard:
    def __init__(self): self.stdin=S(closed=False,close=self.close)
    def close(self): self.stdin.closed=True
    def poll(self): return 0 if self.stdin.closed else None


class SimDock(Docking):
    def __init__(self,folder,manual=True,retrieval_profile=None,*,current=False,settings=None):
        c=config() if settings is None else settings
        # Preserve the original geometric regression scenarios explicitly.
        if not current and settings is None:
            c['docking'].update(left_offset=0.,left_bias_deg=1.5,standalone_insertion_extra=.03)
        super().__init__(S(),c['exploration'],'',c['deployment'],'','',c['ball'],c['observation'],search_cfg=c['search'],dock_cfg=c['docking'])
        self.setup_error=None;self.now=100.;self.p=(0.,0.,0.) if manual else (0.,.3,-math.pi/2)
        self.folder=Path(folder);self.velocity=(0.,0.);self.commands=[];self.seq=0;self.clear=True;self.video=True;self.wrong=False;self.obstacle=False;self.visual_bias=0.;self.visual_y=160.;self.visual_radius=90.;self.visual_hue=14;self.visual_hit=True;self.camera_reads_after_off=0
        self.odom=S(header=S(frame_id='odom'),twist=S(twist=S(linear=S(x=0.),angular=S(z=0.))))
        self.scan=S(header=S(stamp=S(sec=1,nanosec=0)))
        self.node=S(count_subscribers=lambda _:1,count_publishers=lambda _:0)
        self.dock_memory=dict(record=record(),gate=gate(),open_angle=-40.)
        self.dock_test=manual;self.search_result=None if manual else {'position':[.3,.6]}
        self.grid=LocalGrid(self.cfg,(0.,0.) if manual else (-.7,0.));fill_room(self.grid)
        self.servo_calls=[];self.servo_fractions=[];self.camera_on=False;self.guard=None;self.emergency_started=False
        self.begin_docking(self.p,self.now,'a'*16,self.grid,None if manual else (-.7,0.),False,retrieval_profile=retrieval_profile)
    fresh=SimObservation.fresh;pose=SimObservation.pose;velocity_publishers=SimObservation.velocity_publishers
    def spawn_guard(self): self.guard=FakeGuard()
    def send(self,v,w): self.velocity=(v,w);self.commands.append((self.phase,v,w))
    def update_map(self):
        self.map_received=self.now;fill_room(self.grid);self.grid.coverage=[(i*math.pi/180,True) for i in range(360)]
        self.grid.latest_hits={self.grid.cell((.48,0.))} if self.obstacle and self.phase=='Docking approach' else set()
        return True
    def launch_camera(self): self.camera_on=True;self.camera_live=True;self.camera_proc=S(poll=lambda:None)
    def close_hardware(self): self.camera_on=False;self.camera_live=False;self.camera_proc=None;self.servo_proc=None
    def check_servo_owner(self,cfg): pass
    def launch_servo(self):
        self.servo_calls.append((self.dcfg['servo_closed'],self.dcfg['servo_open']))
        self.servo_proc=S(poll=lambda:0 if self.dock_servo_fraction>=1. else None,stdin=S(fileno=lambda:12345))
    def dock_servo_tick(self,now):
        self.servo_fractions.append((self.dock_progress,self.dock_servo_fraction,self.phase))
        return super().dock_servo_tick(now)
    def read_frame(self,now):
        if not self.camera_on: self.camera_reads_after_off+=1
        if not self.video:return None
        # Model horizontal parallax for the translated approach tests.
        parallax=self.p[1]/.4 if self.dock_cfg.get('left_offset',0.) else 0.
        x=330. if self.wrong else 176.+self.visual_bias+554.*(self.p[2]+parallax)
        self.seq+=1;self.frame=({**frame(self.seq,x=x,y=self.visual_y,r=self.visual_radius,hit=self.visual_hit),'received':now,'stamp':now-.1,'width':640,'height':480},b'jpeg')
        if self.frame[0]['detection']: self.frame[0]['detection']['hsv_median'][0]=self.visual_hue
        return self.frame
    def advance(self):
        self.now+=.1;v,w=self.velocity
        self.p=arc(self.p,v*.1,w/v) if v else (*self.p[:2],wrap(self.p[2]+w*.1))
        self.odom.twist.twist.linear.x=v;self.odom.twist.twist.angular.z=w
        with patch('exploration.time.monotonic',return_value=self.now),patch('docking.os.write',return_value=16): self.tick(self.now)


class DockMissionTests(unittest.TestCase):
    def run_case(self,manual=True,wrong=False,obstacle=False):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,manual);m.wrong=wrong;m.obstacle=obstacle
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'): break
            self.assertIn(m.phase,('Complete','Stopped'),m.detail)
            if m.phase=='Complete':self.assertTrue((Path(m.camera_dir)/'docking.json').exists())
            return m
    def test_return_recovers_from_lateral_drift_before_insertion(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False,retrieval_profile=(.05,.06),current=True)
            injected=False
            for _ in range(2100):
                if m.phase=='Moving docking' and not injected and m.dock_progress>.05:
                    h=m.dock_move_start[2]
                    m.p=(m.p[0]-.03*math.sin(h),m.p[1]+.03*math.cos(h),m.p[2]);injected=True
                m.advance()
                if m.phase in ('Complete','Stopped'): break
            self.assertTrue(injected);self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(m.dock_result['return_replans'],1)
            self.assertTrue(any(phase=='Recovering docking travel' for phase,_,_ in m.commands))
            self.assertTrue(all(v==w==0 for phase,v,w in m.commands if phase=='Recovering docking travel'))

    def test_return_recovery_bounded_and_never_after_contact(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False,retrieval_profile=(.05,.06))
            m.dock_stage='return'
            m.recover_dock_travel(m.now,'drift');m.recover_dock_travel(m.now,'drift')
            with self.assertRaisesRegex(RuntimeError,'exhausted'):m.recover_dock_travel(m.now,'drift')
            m.dock_return_replans=0;m.dock_servo_started=True
            with self.assertRaisesRegex(RuntimeError,'unavailable'):m.recover_dock_travel(m.now,'drift')
            self.assertFalse(any(v or w for _,v,w in m.commands))

    def test_precision_repeatability_with_noisy_frames(self):
        endpoints=[]
        for jitter,start_y in ((0.,.29),(1.,.30),(-1.,.31)):
            with self.subTest(jitter=jitter), tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                m=SimDock(td,False,retrieval_profile=(.05,.06),current=True)
                m.p=(0.,start_y,-math.pi/2); m.dock_origin=m.p; m.last_pose=m.p
                original=m.read_frame
                def read(now):
                    packet=original(now)
                    if packet and packet[0]['detection']:
                        packet[0]['detection']['x']+=jitter+(-1,0,1)[m.seq%3]
                    return packet
                m.read_frame=read
                for _ in range(2100):
                    m.advance()
                    if m.phase in ('Complete','Stopped'): break
                self.assertEqual(m.phase,'Complete',m.detail)
                v=m.dock_result['visual']; self.assertGreaterEqual(v['confirmation_windows'],2)
                self.assertLessEqual(abs(v['heading_error_deg']),v['accepted_tolerance_deg'])
                self.assertLessEqual(v['reference_error_m'],.015)
                endpoints.append(m.p[1])
        self.assertLess(max(endpoints)-min(endpoints),.01,endpoints)

    def test_precision_budget_never_accepts_residual_error(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td)
            # Deliberately nonconverging visual target, not a real motion test.
            with patch('docking.visual_heading',side_effect=lambda p,*args:wrap(p[2]+math.radians(1.2))):
                for _ in range(2100):
                    m.advance()
                    if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('did not converge',m.detail)
            self.assertEqual(m.dock_corrections,m.dock_cfg['max_visual_corrections'])
            self.assertFalse(m.servo_calls)
            self.assertFalse(any(phase=='Docking approach' and v for phase,v,w in m.commands))

    def test_small_stable_residual_after_three_corrections(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            settings=config();settings['docking'].update(visual_turn_tolerance=.004,visual_aim_tolerance=.004,visual_residual_tolerance=.010,visual_relax_after=3,max_visual_corrections=8)
            m=SimDock(td,False,settings=settings,retrieval_profile=(.05,.06))
            # Reproduce the reported residual without assuming real motor accuracy.
            def target(p,*args):
                return wrap(p[2]+math.radians(.45)*(-1 if m.dock_corrections%2 else 1))
            with patch('docking.visual_heading',side_effect=target):
                for _ in range(2100):
                    m.advance()
                    if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Complete',m.detail)
            v=m.dock_result['visual']
            self.assertEqual(v['correction_count'],3)
            self.assertTrue(v['relaxed_residual'])
            self.assertGreaterEqual(v['confirmation_windows'],2)
            self.assertAlmostEqual(abs(v['heading_error_deg']),.45)

    def test_unstable_relaxed_residual_does_not_authorize_insertion(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False,current=True,retrieval_profile=(.05,.06))
            count=0
            def target(p,*args):
                nonlocal count
                count+=1
                return wrap(p[2]+math.radians(.45)*(-1 if count%2 else 1))
            with patch('docking.visual_heading',side_effect=target):
                for _ in range(2100):
                    m.advance()
                    if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertFalse(m.servo_calls)
            self.assertFalse(any(phase=='Docking approach' and v for phase,v,w in m.commands))

    def test_extra_attempts_can_converge_after_old_budget(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            settings=config();settings['docking'].update(visual_turn_tolerance=.004,visual_aim_tolerance=.004,visual_residual_tolerance=.010,visual_relax_after=3,max_visual_corrections=8)
            m=SimDock(td,False,settings=settings,retrieval_profile=(.05,.06))
            def target(p,*args):
                error=math.radians(1.2)*(-1 if m.dock_corrections%2 else 1) if m.dock_corrections<6 else 0.
                return wrap(p[2]+error)
            with patch('docking.visual_heading',side_effect=target):
                for _ in range(2100):
                    m.advance()
                    if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Complete',m.detail)
            v=m.dock_result['visual']
            self.assertEqual(v['correction_count'],6)
            self.assertFalse(v['relaxed_residual'])
            self.assertGreaterEqual(v['confirmation_windows'],2)

    def test_reported_49_9_pixel_error_with_valid_identity(self):
        c=config()['docking'];p=(0.,0.,.05);end=(.44,0.,0.);ref=(0.,0.,0.)
        r={'dx':49.9,'hue_delta':0.,'radius_ratio':1.02}
        target=visual_heading(p,end,ref,r,554.3,c)
        self.assertIsNotNone(target)
        self.assertLessEqual(abs(target),c['insertion_heading'])
        self.assertLessEqual(.44*abs(math.sin(target)),c['insertion_lateral'])
        self.assertIsNone(visual_heading(p,end,ref,{**r,'radius_ratio':.4},554.3,c))
        self.assertIsNone(visual_heading(p,end,ref,{**r,'dx':150.},554.3,c))

    def test_small_residual_accepted_without_unnecessary_turn(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False,current=True,retrieval_profile=(.05,.06))
            with patch('docking.visual_heading',side_effect=lambda p,*args:wrap(p[2]+math.radians(.45))):
                for _ in range(2100):
                    m.advance()
                    if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(m.dock_corrections,0)
            self.assertGreaterEqual(m.dock_result['visual']['confirmation_windows'],2)

    def test_reverse_feedback_is_damped_and_converges(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False,current=True,retrieval_profile=(.05,.06)); goal=None;steps=[]
            def target(p,*args):
                nonlocal goal
                if goal is None: goal=wrap(p[2]+.025)
                return wrap(p[2]+2*wrap(goal-p[2]))
            with patch('docking.visual_heading',side_effect=target):
                for _ in range(2100):
                    m.advance()
                    v=m.dock_result.get('visual') or {}
                    if v.get('damped_correction') and (v['correction_count'],v['commanded_correction_deg']) not in steps:
                        steps.append((v['correction_count'],v['commanded_correction_deg']))
                        self.assertAlmostEqual(v['commanded_correction_deg'],v['heading_error_deg']*.5)
                    if m.phase in ('Complete','Stopped'):break
            self.assertTrue(steps)
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertLessEqual(m.dock_corrections,4)
            self.assertLessEqual(abs(m.dock_result['visual']['heading_error_deg']),m.dock_result['visual']['accepted_tolerance_deg'])

    def test_standalone_side_and_return(self):
        m=self.run_case();self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.servo_calls,[(-40.,-44.)]);self.assertFalse(m.dock_result['mechanical_verified']);self.assertAlmostEqual(m.p[0],.4,delta=.04)
        self.assertGreater(sum(1 for phase,v,w in m.commands if phase=='Moving docking' and v>0),40)
    def test_normal_return_preserves_ball(self):
        m=self.run_case(False);self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.dock_result['ball']['position'],[.3,.6]);self.assertEqual(m.servo_calls,[(-40.,-44.)])
    def test_mismatched_reference_no_insertion(self):
        m=self.run_case(wrong=True);self.assertEqual(m.phase,'Stopped',m.detail);self.assertFalse(m.servo_calls);self.assertFalse(any(phase=='Docking approach' and v for phase,v,w in m.commands))
    def test_obstruction_stops_before_contact(self):
        m=self.run_case(obstacle=True);self.assertEqual(m.phase,'Stopped',m.detail);self.assertFalse(m.servo_calls);self.assertLess(m.p[0],.4)
    def test_small_visual_correction_uses_tighter_tolerance(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False);m.visual_bias=42.
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Complete',m.detail);self.assertGreater(m.dock_corrections,0)
    def test_direction_accepts_different_y_and_radius(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,False);m.visual_y=195.;m.visual_radius=65.;m.visual_bias=42.
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertFalse(m.dock_result['visual']['matched'])
            self.assertTrue(m.dock_result['visual']['direction_confirmed'])
            self.assertGreater(m.dock_corrections,0)
    def test_camera_off_before_approach_and_no_frames_needed(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td)
            for _ in range(1800):
                m.advance()
                if m.phase=='Docking approach':break
            self.assertEqual(m.phase,'Docking approach',m.detail)
            self.assertFalse(m.camera_live);self.assertFalse(m.camera_on)
            m.video=False;m.visual_hit=False
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Complete',m.detail);self.assertEqual(m.camera_reads_after_off,0)
            self.assertEqual(m.servo_calls,[(-40.,-44.)])
    def test_no_funnel_or_wrong_hue_still_blocks_approach(self):
        for hit,hue in ((False,14),(True,33)):
            with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                m=SimDock(td);m.visual_hit=hit;m.visual_hue=hue
                for _ in range(1800):
                    m.advance()
                    if m.phase in ('Complete','Stopped'):break
                self.assertEqual(m.phase,'Stopped',m.detail);self.assertFalse(m.servo_calls)
                self.assertFalse(any(phase=='Docking approach' and v for phase,v,w in m.commands))
                self.assertTrue(m.status()['dock_retry_ready'])
    def test_small_background_object_cannot_confirm_insertion(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td);m.visual_radius=36.
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('radius ratio 0.40',m.detail)
            self.assertFalse(m.servo_calls)
            self.assertFalse(any(phase=='Docking approach' and v for phase,v,w in m.commands))

    def test_visual_heading_respects_saved_lateral_corridor(self):
        c=config()['docking'];p=(0.,.02,0.);end=(.4,0.,0.);ref=(0.,0.,0.)
        target=visual_heading(p,end,ref,{'dx':-35.,'hue_delta':0.},554.,c)
        self.assertIsNotNone(target)
        self.assertLessEqual(abs(math.sin(target)*.4+math.cos(target)*.02),c['insertion_lateral'])
        self.assertIsNone(visual_heading(p,end,ref,{'dx':150.,'hue_delta':0.},554.,c))

    def test_small_left_bias_and_two_slow_halves(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td)
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Complete',m.detail)
            c=m.dock_cfg; target=visual_heading((0.,0.,0.),(.4,0.,0.),(0.,0.,0.),{'dx':0.,'hue_delta':0.},554.,c)
            self.assertAlmostEqual(target,math.radians(1.5))
            self.assertGreater(m.p[1],0.)  # existing offset can already consume the allowed left margin
            self.assertLessEqual(abs(m.p[1]),c['insertion_lateral'])
            self.assertGreater(m.dock_length-m.dock_servo_begin,.035)
            self.assertLessEqual(m.dock_length-m.dock_servo_begin,.04)
            self.assertTrue(any(phase=='Docking approach' and .2<f<.8 for _,f,phase in m.servo_fractions))
            self.assertTrue(all(a[1]<=b[1] for a,b in zip(m.servo_fractions,m.servo_fractions[1:])))
            self.assertEqual(m.servo_fractions[-1][1],1.)
            slow=sum(1 for phase,v,w in m.commands if phase=='Docking approach' and 0<v<=.015)
            self.assertGreaterEqual(slow,25)  # roughly 5 s of travel; simulation control may run every other tick
            self.assertLessEqual(m.p[0],.435)  # bounded standalone extension
            self.assertGreater(m.p[0],.42)
            self.assertAlmostEqual(m.dock_end[0],.43)
            self.assertEqual(m.dock_result['placement_target'],[.4,0.,0.])

    def test_extension_is_standalone_only_and_bounded(self):
        m=self.run_case(False)
        self.assertAlmostEqual(m.dock_end[0],.4)
        self.assertEqual(m.dock_result['insertion_extra'],0.)
        self.assertLessEqual(m.p[0],.405)
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            c=config();c['docking']['standalone_insertion_extra']=.05
            with self.assertRaisesRegex(ValueError,'extension'): SimDock(td,settings=c)

    def test_late_slowdown_and_live_obstacle_in_extension(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td);first_slow=None
            for _ in range(1800):
                m.advance()
                if m.phase=='Docking approach' and 0<m.velocity[0]<=.015 and first_slow is None:
                    first_slow=m.dock_length-m.dock_progress
                    self.assertFalse(m.dock_servo_started)
                if m.phase=='Docking approach' and m.p[0]>=.4: break
            self.assertIsNotNone(first_slow)
            self.assertGreaterEqual(first_slow,.0739);self.assertLessEqual(first_slow,.081)  # up to 6 mm per simulated control interval
            self.assertEqual(m.phase,'Docking approach',m.detail)
            self.assertTrue(m.dock_servo_started)
            # A newly observed obstacle must still stop the extended movement.
            with patch('docking.insertion_blocked',return_value={(0,0)}):
                for _ in range(4):
                    m.advance()
                    if m.phase=='Stopped':break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('corridor blocked',m.detail)
            self.assertEqual(m.velocity,(0.,0.))

    def test_retrieval_docking_later_slowdown_and_extra_centimeter(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,retrieval_profile=(.04,.06)); first_slow=None
            for _ in range(1800):
                m.advance()
                if m.phase=='Docking approach' and 0<m.velocity[0]<=.015 and first_slow is None:
                    first_slow=m.dock_length-m.dock_progress
                if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertGreaterEqual(first_slow,.0539); self.assertLessEqual(first_slow,.061)  # up to 6 mm per simulated control interval
            self.assertAlmostEqual(m.dock_end[0],.44)
            self.assertGreater(m.p[0],.43)
            self.assertLessEqual(m.p[0],.445)
            self.assertEqual(m.servo_calls,[(-40.,-44.)])

    def test_parallel_left_offset_and_extra_travel_current_profiles(self):
        for manual,profile,target in ((True,None,.44),(False,(.05,.06),.45)):
            with self.subTest(manual=manual), tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                c=config();c['docking'].update(left_offset=.015,left_bias_deg=1.5)
                m=SimDock(td,manual,retrieval_profile=profile,settings=c)
                self.assertEqual(m.dock_ref,(0.,.015,0.))
                self.assertAlmostEqual(m.dock_end[0],target)
                self.assertAlmostEqual(m.dock_end[1],.015)
                self.assertEqual(m.dock_result['reference'],[0.,0.,0.])
                self.assertEqual(m.dock_result['placement_target'],[.4,0.,0.])
                for _ in range(1800):
                    m.advance()
                    if m.phase in ('Complete','Stopped'):break
                self.assertEqual(m.phase,'Complete',m.detail)
                self.assertAlmostEqual(m.p[0],target,delta=.01)
                self.assertAlmostEqual(m.p[1],.015,delta=.015)
                self.assertGreater(m.dock_result['visual']['expected_shift_px'],19.)
                self.assertTrue(m.dock_result['visual']['direction_confirmed'])
                self.assertEqual(m.servo_calls,[(-40.,-44.)])

    def test_parallel_offset_rotates_with_saved_heading(self):
        for h in (0.,math.pi/2,math.pi,-.9):
            p=(1.,2.,h); q=shift_left(p,.035)
            self.assertAlmostEqual((q[0]-p[0])*math.cos(h)+(q[1]-p[1])*math.sin(h),0.)
            self.assertAlmostEqual(-(q[0]-p[0])*math.sin(h)+(q[1]-p[1])*math.cos(h),.035)
            self.assertEqual(q[2],h)

    def test_signed_offset_and_bias_limits(self):
        for offset,bias in ((-.08,-10.),(.08,10.),(-.06,4.),(.06,-4.)):
            with self.subTest(offset=offset,bias=bias), tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                c=config();c['docking'].update(left_offset=offset,left_bias_deg=bias)
                m=SimDock(td,settings=c)
                self.assertAlmostEqual(m.dock_ref[1],offset)
                self.assertAlmostEqual(m.dock_end[1],offset)
        for offset,bias in ((-.081,0.),(.081,0.),(0.,-10.1),(0.,10.1),(float('nan'),0.),(0.,float('inf'))):
            with self.subTest(offset=offset,bias=bias), tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                c=config();c['docking'].update(left_offset=offset,left_bias_deg=bias)
                with self.assertRaisesRegex(ValueError,'offset|bias'): SimDock(td,settings=c)

    def test_signed_large_bias_stays_in_corridor(self):
        c=config()['docking'];p=(0.,0.,0.);end=(.45,0.,0.)
        for bias in (-10.,-1.5,0.,1.5,10.):
            c['left_bias_deg']=bias
            yaw=visual_heading(p,end,p,{'dx':0.,'hue_delta':0.},554.,c)
            self.assertIsNotNone(yaw)
            self.assertLessEqual(abs(yaw),c['insertion_heading'])
            self.assertLessEqual(.45*abs(math.sin(yaw)),c['insertion_lateral'])
            if abs(bias)<=1.5: self.assertAlmostEqual(yaw,math.radians(bias))
            else: self.assertGreater(yaw*bias,0.)

    def test_signed_offset_in_both_docking_profiles(self):
        for offset in (-.06,.06):
            for manual,profile in ((True,None),(False,(.05,.06))):
                with self.subTest(offset=offset,manual=manual), tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                    c=config();c['docking'].update(left_offset=offset,left_bias_deg=0.)
                    m=SimDock(td,manual,retrieval_profile=profile,settings=c)
                    for _ in range(1800):
                        m.advance()
                        if m.phase in ('Complete','Stopped'):break
                    self.assertEqual(m.phase,'Complete',m.detail)
                    self.assertAlmostEqual(m.p[1],offset,delta=.015)
                    self.assertAlmostEqual(m.dock_result['visual']['expected_shift_px'],320/math.tan(math.pi/6)*offset/.4)
                    self.assertEqual(m.servo_calls,[(-40.,-44.)])

    def test_partial_funnel_both_profiles(self):
        # Real image detection on synthetic clipped silhouettes, then the normal controller.
        import cv2, numpy as np
        from camera_worker import detect_funnel
        for manual,profile in ((True,None),(False,(.05,.06))):
            with self.subTest(manual=manual), tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                c=config();c['docking'].update(left_offset=-.06,left_bias_deg=.2)
                m=SimDock(td,manual,retrieval_profile=profile,settings=c)
                # Reference was complete; the rightward offset puts it at the left edge.
                m.dock_memory['record']['funnel']['x']=91.
                original=m.read_frame
                def read(now):
                    packet=original(now)
                    if packet is None: return None
                    meta,jpeg=packet
                    img=np.zeros((480,640,3),np.uint8)
                    x=91.+554.*(m.p[2]+m.p[1]/.4)
                    cv2.ellipse(img,(round(x),160),(90,80),0,0,360,(0,130,255),-1)
                    meta['detection']=detect_funnel(img,m.dcfg)
                    return meta,jpeg
                m.read_frame=read
                for _ in range(1800):
                    m.advance()
                    if m.phase in ('Complete','Stopped'): break
                self.assertEqual(m.phase,'Complete',m.detail)
                self.assertGreaterEqual(m.dock_result['visual']['partial_hits'],3)
                self.assertAlmostEqual(m.p[1],-.06,delta=.02)
                self.assertEqual(m.servo_calls,[(-40.,-44.)])

    def test_offset_approach_keeps_live_obstacle_stop(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td,current=True)
            for _ in range(1800):
                m.advance()
                if m.phase=='Docking approach' and m.dock_servo_started:break
            self.assertTrue(m.dock_servo_started,m.detail)
            with patch('docking.insertion_blocked',return_value={(0,0)}):
                for _ in range(4):
                    m.advance()
                    if m.phase=='Stopped':break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertEqual(m.velocity,(0.,0.))

    def test_stalled_insertion_does_not_advance_servo_ramp(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td)
            for _ in range(1800):
                m.advance()
                if m.dock_servo_started and m.dock_servo_fraction>.25:break
            self.assertTrue(m.dock_servo_started,m.detail)
            p=m.p;f=m.dock_servo_fraction
            for _ in range(50):
                m.p=p;m.velocity=(0.,0.);m.advance()
                if m.phase=='Stopped':break
            self.assertEqual(m.phase,'Stopped',m.detail)
            self.assertIn('No measured insertion movement',m.detail)
            self.assertEqual(m.velocity,(0.,0.))
            self.assertAlmostEqual(m.dock_servo_fraction,f)

    def test_deployment_handoff_reuses_calibration_and_closes_old_guard(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td);m.step='deploy';m.phase='Finishing deployment';m.calibration=record();m.gate=gate();m.dcfg=m.deploy_base; m.dock_test=True
            previous=FakeGuard();m.guard=previous
            with patch('exploration.time.monotonic',return_value=m.now):m.finish('Complete','Gates deployed.')
            self.assertTrue(previous.stdin.closed);self.assertEqual(m.step,'dock');self.assertEqual(m.phase,'Preparing docking');self.assertEqual(m.dock_ref,(0.,0.,0.))
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'): break
            self.assertEqual(m.phase,'Complete',m.detail);self.assertIsNot(m.guard,previous)
    def test_loss_of_sensor_during_approach(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=SimDock(td)
            for _ in range(1500):
                m.advance()
                if m.phase=='Docking approach' and m.dock_servo_started:break
            self.assertTrue(m.dock_servo_started,m.detail);m.clear=False
            for _ in range(3): m.advance()
            self.assertEqual(m.phase,'Stopped');self.assertEqual(m.velocity,(0.,0.))


class DockRecoveryTests(unittest.TestCase):
    def make(self,td):
        m=SimDock(td);m.phase='Planning docking route';m.map_received=m.now
        m.guard=FakeGuard()
        m.velocity_publishers=lambda: [S(node_name=m.guard_name,node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')] if m.guard and m.guard.poll() is None else []
        m.check_camera=lambda:None
        return m

    def restart(self,m):
        with patch('observation.time.monotonic',return_value=m.now):
            m.start_docking({'manual':True,'deployment':{}},'b'*16,m.now)

    def test_side_checks_other_headings_and_shorter_distances(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=self.make(td); calls=[]
            def clear(g,p,q,user):
                if p==m.p:
                    calls.append(q)
                    return distance(p,q)<.16 and q[0]<-.04
                return True
            with patch('docking.turn_clear',return_value=True),patch('docking.leg_clear',side_effect=clear):
                for _ in range(48):
                    m.plan_dock(m.p,m.now,m.grid)
                    if m.dock_route:break
            self.assertTrue(m.dock_route);self.assertGreater(len(calls),24)
            self.assertAlmostEqual(distance(m.p,m.dock_route[0]),.15)
            self.assertLess(m.dock_route[0][0],0.)

    def test_no_route_waits_for_new_scan_then_can_retry(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=self.make(td)
            with patch('docking.turn_clear',return_value=False):
                for i in range(49):m.plan_dock(m.p,m.now+i*.1,m.grid)
                self.assertEqual(m.dock_candidates,[]);self.assertIsNotNone(m.dock_side_wait)
                m.plan_dock(m.p,m.now+5.,m.grid);self.assertEqual(m.dock_candidates,[])
            m.map_received+=1.
            m.plan_dock(m.p,m.now+6.,m.grid);self.assertIsNone(m.dock_candidates)
            m.plan_dock(m.p,m.now+6.1,m.grid);self.assertTrue(m.dock_route)

    def test_blocked_map_stops_only_stage_and_retries_without_deployment(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=self.make(td);original=copy.deepcopy(m.dock_memory);guard=m.guard
            with patch('docking.turn_clear',return_value=False):
                for i in range(49):m.plan_dock(m.p,m.now+i*.1,m.grid)
                with self.assertRaisesRegex(RuntimeError,'all 48'):
                    m.plan_dock(m.p,m.dock_side_wait+m.cfg['sensor_recovery_timeout'],m.grid)
            m.abort('No safe test departure.')
            self.assertTrue(guard.stdin.closed);self.assertEqual(m.velocity,(0.,0.))
            self.assertEqual(m.phase,'Stopped');self.assertTrue(m.status()['dock_retry_ready'])
            self.assertEqual(m.dock_memory,original);self.assertIsNotNone(m.map_snapshot())
            with patch.object(m,'start_deploy') as deploy:
                self.restart(m)
                deploy.assert_not_called()
            self.assertEqual(m.phase,'Preparing docking');self.assertEqual(m.dock_stage,'side')
            self.assertEqual(m.dock_memory,original);self.assertEqual(m.map_received,0.)
            for _ in range(1800):
                m.advance()
                if m.phase in ('Complete','Stopped'):break
            self.assertEqual(m.phase,'Complete',m.detail)
            self.assertEqual(m.servo_calls,[(-40.,-44.)])

    def test_user_stop_during_side_move_can_return_to_reference(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=self.make(td);m.p=m.last_pose=(0.,.12,math.pi/2);m.phase='Moving docking'
            m.abort('Stopped by user.')
            self.assertTrue(m.status()['dock_retry_ready']);self.assertEqual(m.dock_retry['stage'],'return')
            self.restart(m)
            self.assertEqual(m.dock_stage,'return')

    def test_manual_reposition_or_odom_frame_change_disables_retry(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=self.make(td);m.abort('Stopped by user.')
            self.assertTrue(m.status()['dock_retry_ready'])
            m.p=(.1,0.,0.);self.assertFalse(m.status()['dock_retry_ready'])
            with self.assertRaisesRegex(ValueError,'no longer valid'):
                self.restart(m)
            m.p=(0.,0.,0.);m.odom.header.frame_id='new_odom'
            self.assertFalse(m.status()['dock_retry_ready'])

    def test_stop_after_approach_starts_never_reuses_reference(self):
        with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
            m=self.make(td);m.phase='Docking approach';m.abort('Stopped by user.')
            self.assertFalse(m.status()['dock_retry_ready']);self.assertIsNone(m.dock_memory)
            self.assertIn('initialize HS-81',m.detail)
            self.assertTrue(m.status()['ready'])

    def test_deployment_stop_before_gate_motion_retains_angle_only_then(self):
        for touched in (False,True):
            with tempfile.TemporaryDirectory() as td,patch('docking.Path.home',return_value=Path(td)):
                m=self.make(td);m.step='deploy';m.phase='Aligning gates' if touched else 'Preparing deployment'
                m.gate_touched=touched;m.servo_initialized_angle=None
                m.abort('Stopped by user.')
                self.assertEqual(m.servo_initialized_angle,None if touched else m.dcfg['servo_closed'])
                self.assertEqual(m.ready_deploy(),not touched)

    def test_cancel_ack_unlocks_saved_retry_and_manual_servo(self):
        st=main.State(config());now=time.monotonic()
        st.update(ssh='Connected',phase='Monitoring',last_report=now,last_pong=now,
                  sensors={k:{'status':'Receiving'} for k in ('scan','odom')},
                  mission={'phase':'Moving docking','id':'a'*16,'ready':False})
        st.request_motion('cancel');cmd=st.pop_motion()
        st.remote_mission({'phase':'Stopped','id':'a'*16,'cancel_ack':cmd['id'],'stopping':True,'ready':False})
        with self.assertRaises(ValueError):st.request_motion('dock',{'manual':True,'deployment':{}})
        st.remote_mission({'phase':'Stopped','id':'a'*16,'cancel_ack':cmd['id'],'stopping':False,'ready':True,'dock_retry_ready':True})
        st.request_motion('dock',{'manual':True,'deployment':{}})
        self.assertEqual(st.pop_motion()['settings'],{'manual':True,'deployment':{}})
        # A second stop with unknown gate state allows the existing manual servo action.
        st.request_motion('cancel');cmd=st.pop_motion()
        st.remote_mission({'phase':'Stopped','id':'b'*16,'cancel_ack':cmd['id'],'stopping':False,'ready':True,'dock_retry_ready':False})
        with patch('main.save_section_settings'):
            st.request_motion('servo_init',{'angle':22.})
        self.assertEqual(st.pop_motion()['step'],'servo');self.assertEqual(st.snapshot()['ssh'],'Connected')

    def test_auto_uses_configured_angle_without_rewriting_config(self):
        c=config();c['deployment']['servo_closed']=19.5;st=main.State(c);now=time.monotonic()
        self.assertTrue(st.auto_servo_armed)
        st.update(ssh='Connected',phase='Monitoring',last_report=now,last_pong=now,
                  sensors={k:{'status':'Receiving'} for k in ('scan','odom')},mission={'phase':'Idle','ready':True})
        with patch('main.save_section_settings') as save:
            st.try_auto_servo();self.assertEqual(st.pop_motion()['settings']['angle'],19.5);save.assert_not_called()
        st.update(mission={'phase':'Idle','ready':True});st.try_auto_servo();self.assertIsNone(st.pop_motion())


class StartupTests(unittest.TestCase):
    def test_auto_only_once_and_not_reconnect(self):
        st=main.State(config());st.auto_servo_armed=True
        now=time.monotonic();st.update(ssh='Connected',phase='Monitoring',last_report=now,last_pong=now,sensors={k:{'status':'Receiving'} for k in ('scan','odom')},mission={'ready':True,'phase':'Idle'})
        with patch('main.save_section_settings'):
            st.try_auto_servo(); cmd=st.pop_motion(); self.assertEqual(cmd['step'],'servo');self.assertEqual(cmd['settings']['angle'],22.)
            st.reset_motion();st.update(mission={'ready':True,'phase':'Idle'});st.try_auto_servo();self.assertIsNone(st.pop_motion())
    def test_docking_api_requires_reference_or_initialized_servo(self):
        st=main.State(config()); now=time.monotonic()
        st.update(ssh='Connected',phase='Monitoring',last_report=now,last_pong=now,sensors={k:{'status':'Receiving'} for k in ('scan','odom')},mission={'ready':True,'phase':'Idle'})
        with self.assertRaises(ValueError):st.request_motion('dock',{'manual':False,'deployment':{}})
        with self.assertRaises(ValueError):st.request_motion('dock',{'manual':True,'deployment':{}})
        st.update(mission={'ready':True,'phase':'Complete','dock_ready':True});st.request_motion('dock',{'manual':False,'deployment':{}})
        self.assertEqual(st.pop_motion()['step'],'dock')
    def test_cancel_disarms_startup(self):
        st=main.State(config());st.auto_servo_armed=True;st.request_motion('cancel');self.assertFalse(st.auto_servo_armed)

if __name__=='__main__': unittest.main()
