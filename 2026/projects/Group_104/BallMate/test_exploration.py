"""Pure geometry, simulated mission and local API tests (no robot)."""
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import types
from urllib.request import Request,urlopen
from urllib.error import HTTPError

import main
from exploration import LocalGrid, Exploration, arc, distance, reachable, choose_space, validated_settings, wrap, arc_speed


def config():
    c=main.load_config(main.ROOT/'config.toml')['exploration']
    c.update(user_distance=.62,front_extent=.15,rear_extent=.10,half_width=.10)
    return c


def fill_room(grid):
    for x in range(-50,51):
        for y in range(-50,51):
            grid.cells[x,y]=0
    grid.cache.clear()


class GeometryTests(unittest.TestCase):
    def test_virtual_wall_persists_over_measured_free_cells(self):
        g=LocalGrid({**config(),'radius':1.0},(0.,0.));fill_room(g)
        c=g.cell((1.15,0.));self.assertEqual(g.cells[c],0)
        self.assertEqual(g.cell_state(c),1)
        self.assertEqual(g.cell_state(g.cell((.40,0.))),0)
        self.assertFalse(g.arc_safe((.70,0.,0.),.2,0.))
        self.assertFalse(g.rotation_safe((.85,0.,0.)))
        self.assertTrue(g.rotation_safe((.62,0.,0.)))
        g.cfg={**g.cfg,'radius':1.5}
        self.assertEqual(g.cell_state(c),0)
        self.assertEqual(g.cells[c],0)

    def test_virtual_wall_is_not_cleared_by_scan(self):
        g=LocalGrid({**config(),'radius':1.0},(0.,0.));fill_room(g)
        msg=SimpleNamespace(angle_min=0.,angle_increment=math.pi/180,range_min=.05,range_max=8.,ranges=[2.]*360)
        for _ in range(4):self.assertTrue(g.integrate((.5,0.,0.),msg))
        cell=g.cell((1.15,0.))
        self.assertEqual(g.cells[cell],0);self.assertEqual(g.cell_state(cell),1)
        self.assertTrue(g.outside_cell((20,0)))
        self.assertFalse(g.outside_cell((0,0)))

    def test_right_arc(self):
        p=arc((0,0,0),.2,-2)
        self.assertGreater(p[0],0); self.assertLess(p[1],0); self.assertAlmostEqual(p[2],-.4)

    def test_required_measurements(self):
        c=config(); settings={k:c[k] for k in c['limits']}
        self.assertEqual(validated_settings(c,settings)['user_distance'],.62)
        for key,value in [('user_distance',0),('front_extent',0),('speed',.22),('radius',float('nan')),('user_distance',.10)]:
            with self.subTest(key=key,value=value),self.assertRaises(ValueError):
                validated_settings(c,{**settings,key:value})

    def test_unknown_and_user_exclusion(self):
        g=LocalGrid({**config(),'radius':1.0},(0,0))
        self.assertFalse(g.safe((.7,0,0)))
        fill_room(g)
        self.assertTrue(g.safe((.7,0,0)))
        self.assertFalse(g.safe((.45,0,0)))
        self.assertFalse(g.safe((1.01,0,0)))

    def test_obstacle_blocks_forward(self):
        g=LocalGrid(config(),(0,0)); fill_room(g)
        for j in range(-20,21): g.cells[20,j]=1
        g.cache.clear()
        self.assertTrue(g.safe((.62,0,0)))
        self.assertFalse(g.arc_safe((.62,0,0),.2,0))

    def test_global_four_cm_clearance_keeps_body_and_person_protected(self):
        c=main.load_config(main.ROOT/'config.toml')['exploration']
        self.assertEqual(c['clearance'],.04)
        self.assertEqual(c['limits']['clearance'][0],.04)
        g=LocalGrid(c,(0.,0.)); old=LocalGrid({**c,'clearance':.12},(0.,0.))
        fill_room(g);fill_room(old);p=(.6,0.,0.)
        g.has_user=old.has_user=False
        far=g.cell((.875,.025));g.cells[far]=old.cells[far]=1
        self.assertTrue(g.obstacle_safe(p));self.assertFalse(old.obstacle_safe(p))
        near=g.cell((.775,.025));g.cells[near]=1
        self.assertFalse(g.obstacle_safe(p));g.cells.pop(near)
        self.assertFalse(g.obstacle_safe(p))
        self.assertAlmostEqual(g.person_required,.42)
        self.assertAlmostEqual(g.person_required,old.person_required)

    def test_scan_invalid_not_cleared(self):
        g=LocalGrid(config(),(0,0))
        msg=SimpleNamespace(angle_min=0.,angle_increment=1.,range_min=.05,range_max=8.,ranges=[0.,float('nan'),float('inf')])
        self.assertFalse(g.integrate((.6,0,0),msg)); self.assertEqual(g.cells,{})
        msg.ranges=[.7]
        self.assertFalse(g.integrate((.6,0,0),msg))
        msg.angle_increment=math.pi/180;msg.ranges=[.7]*360
        self.assertTrue(g.integrate((.6,0,0),msg))
        self.assertEqual(g.cells[g.cell((1.3,0))],1)
        self.assertEqual(g.cells[g.cell((.8,0))],0)

    def test_paths_stay_in_radius(self):
        g=LocalGrid({**config(),'radius':1.5},(0,0));fill_room(g)
        results=reachable(g,(.62,0,0))
        self.assertTrue(results)
        for p,path,_ in results:
            self.assertTrue(g.safe(p)); state=(.62,0,0)
            for length,k in path:
                self.assertTrue(g.arc_safe(state,length,k)); state=arc(state,length,k)
        self.assertIsNotNone(choose_space(g,(.62,0,0)))

    def test_selects_larger_clearance(self):
        g=LocalGrid({**config(),'radius':1.5},(0,0));fill_room(g)
        # Rear wall, outside the user exclusion but nearer to starting robot.
        for j in range(-50,51):g.cells[0,j]=1
        g.cache.clear()
        start=(.62,0,0)
        goal,path,_=choose_space(g,start)
        self.assertGreater(g.clearance(goal),g.clearance(start)); self.assertTrue(path)


class RobustnessTests(unittest.TestCase):
    def setUp(self):
        self.c=main.load_config(main.ROOT/'config.toml')['exploration']
        # Preserve the older, larger fixture for the original geometry cases.
        self.c.update(front_extent=.30,rear_extent=.10,half_width=.10,clearance=.12)
        # These fixed obstacle coordinates exercise the historical 12 cm envelope.

    def test_close_user_rear_hits_and_unknown_only_allow_forward(self):
        for d in (.20,.25,.30):
            with self.subTest(distance=d):
                g=LocalGrid(self.c,(0,0));fill_room(g);p=(d,0,0)
                # Legs behind the body, including the old padded rear region.
                g.cells[g.cell((0.,.05))]=1
                g.cells.pop(g.cell((0.,-.05)),None)
                g.cache.clear()
                self.assertTrue(g.departure_safe(p,p))
                self.assertTrue(g.departure_safe(arc(p,.04,0),p))
                self.assertFalse(g.departure_safe(arc(p,-.04,0),p))
                self.assertFalse(g.departure_safe((d,0,.3),p))
                self.assertFalse(g.rotation_safe(p))
                g.cells[g.cell((d+.36,0))]=1
                self.assertFalse(g.departure_safe(p,p))

    def test_unknown_forward_and_physical_rear_hit_not_waived(self):
        g=LocalGrid(self.c,(0,0));fill_room(g);p=(.25,0,0)
        g.cells.pop(g.cell((.64,0)),None)
        self.assertFalse(g.departure_safe(p,p))
        g.cells[g.cell((.64,0))]=0
        g.cells[g.cell((.16,0))]=1
        self.assertFalse(g.departure_safe(p,p))

    def test_directional_rear_margin(self):
        g=LocalGrid(self.c,(0,0));fill_room(g);p=(.25,0,0)
        rear=g.cell((.075,.025));g.cells[rear]=1;g.latest_hits={rear}
        self.assertIn(rear,set(g.footprint_cells(p)))
        self.assertTrue(g.departure_safe(p,p));self.assertTrue(g.departure_safe(arc(p,.08,0),p))
        self.assertEqual(g.cells[rear],1);self.assertFalse(g.rotation_safe(p))
        side=g.cell((.28,.125));g.cells[side]=1
        self.assertFalse(g.departure_safe(p,p))

    def test_departure_reduced_side_clearance_only(self):
        p=(.25,0,0)
        g=LocalGrid(self.c,(0,0));fill_room(g)
        old=LocalGrid({**self.c,'departure_side_clearance':self.c['clearance']},(0,0));fill_room(old)
        for q in ((.175,.225),(.175,-.225)):
            cell=g.cell(q); g.cells[cell]=old.cells[cell]=1
        self.assertFalse(old.departure_safe(p,p))
        self.assertTrue(g.departure_safe(p,p))
        self.assertFalse(g.rotation_safe(p))
        self.assertEqual(set(g.footprint_cells(p)),set(old.footprint_cells(p)))
        self.assertEqual(set(g.footprint_cells(p,physical=True)),set(old.footprint_cells(p,physical=True)))
        front=g.cell((.675,0));g.cells[front]=1
        self.assertFalse(g.departure_safe(p,p))

    def test_departure_exact_cells_near_both_rear_corners(self):
        g=LocalGrid(self.c,(0,0));fill_room(g);p=(.25,0,0)
        # Reproduce cells outside the rear corners, touching only the extra
        # side margin, not the physical body. Keep both hits on the map.
        legs={g.cell((.125,.175)),g.cell((.125,-.175))}
        for cell in legs:g.cells[cell]=1
        g.latest_hits=legs
        self.assertTrue(g.departure_safe(p,p))
        self.assertFalse(g.departure_blocked(p,p,.16))
        self.assertFalse(g.rotation_safe(p))
        self.assertTrue(all(g.cells[c]==1 for c in legs))
        # A cell actually touching the physical rear still blocks.
        rear=g.cell((.125,.025));g.cells[rear]=1
        self.assertFalse(g.departure_safe(p,p))

    def test_departure_sweep_does_not_miss_obstacle_beyond_current_pose(self):
        g=LocalGrid(self.c,(0,0));fill_room(g);p=(.25,0,0)
        hit=g.cell((.775,.025));g.cells[hit]=1
        self.assertTrue(g.departure_safe(p,p))
        self.assertIn(hit,g.departure_blocked(p,p,.16))
        g.cells.pop(hit)
        self.assertIn(hit,g.departure_blocked(p,p,.16))

    def test_departure_rectangle_rotated(self):
        g=LocalGrid(self.c,(0,0));fill_room(g);p=(0,.25,math.pi/2)
        legs={g.cell((.175,.125)),g.cell((-.175,.125))}
        for cell in legs:g.cells[cell]=1
        self.assertTrue(g.departure_safe(p,p))
        g.cells[g.cell((.025,.65))]=1
        self.assertFalse(g.departure_safe(p,p))

    def test_scan_quality_and_slow_clear(self):
        g=LocalGrid(self.c,(0,0));origin=(.5,0,0)
        msg=SimpleNamespace(angle_min=0.,angle_increment=math.pi/180,range_min=.16,range_max=8.,ranges=[.7]+[float('nan')]*359)
        self.assertFalse(g.integrate(origin,msg));self.assertFalse(g.cells)
        msg.ranges=[.7]*360
        self.assertTrue(g.integrate(origin,msg));self.assertTrue(g.observed_direction(0))
        hit=g.cell((1.2,0));self.assertEqual(g.cells[hit],1)
        msg.ranges=[1.5]*360
        for _ in range(self.c['clear_confirmations']-1):
            self.assertTrue(g.integrate(origin,msg));self.assertEqual(g.cells[hit],1)
        g.integrate(origin,msg);self.assertEqual(g.cells[hit],0)
        msg.ranges=[1.5 if 60<=i<=300 else float('nan') for i in range(360)]
        self.assertTrue(g.integrate(origin,msg));self.assertFalse(g.observed_direction(0))

    def test_intermittent_free_rays_clear_old_hit(self):
        g=LocalGrid(self.c,(0,0)); origin=(.5,0.,0.)
        msg=SimpleNamespace(angle_min=0.,angle_increment=math.pi/180,
                            range_min=.16,range_max=8.,ranges=[.7]*360)
        hit=g.cell((1.2,0.));self.assertTrue(g.integrate(origin,msg))
        self.assertEqual(g.cell_state(hit),1); self.assertIn(hit,g.latest_hits)
        # Occluded cell is not observed on alternating scans.
        for i,r in enumerate((1.5,.4,1.5,.4,1.5)):
            msg.ranges=[r]*360;self.assertTrue(g.integrate(origin,msg))
            self.assertEqual(g.cell_state(hit),0 if i==4 else 1)
        self.assertNotIn(hit,g.latest_hits)

    def test_new_hit_resets_free_evidence(self):
        g=LocalGrid(self.c,(0,0));origin=(.5,0.,0.)
        msg=SimpleNamespace(angle_min=0.,angle_increment=math.pi/180,
                            range_min=.16,range_max=8.,ranges=[.7]*360)
        hit=g.cell((1.2,0.));g.integrate(origin,msg)
        for r in (1.5,1.5,.7,1.5,1.5):
            msg.ranges=[r]*360;self.assertTrue(g.integrate(origin,msg))
            self.assertEqual(g.cell_state(hit),1)
        msg.ranges=[1.5]*360;g.integrate(origin,msg)
        self.assertEqual(g.cell_state(hit),0)

    def test_expired_and_invalid_evidence_cannot_clear_hit(self):
        g=LocalGrid(self.c,(0,0));origin=(.5,0.,0.)
        msg=SimpleNamespace(angle_min=0.,angle_increment=math.pi/180,
                            range_min=.16,range_max=8.,ranges=[.7]*360)
        hit=g.cell((1.2,0.));g.integrate(origin,msg)
        msg.ranges=[1.5]*360;g.integrate(origin,msg);g.integrate(origin,msg)
        old=g.scan_index;msg.ranges=[float('nan')]*360
        self.assertFalse(g.integrate(origin,msg));self.assertEqual(g.scan_index,old)
        msg.ranges=[.4]*360
        for _ in range(self.c['clear_window_scans']):g.integrate(origin,msg)
        self.assertEqual(g.cell_state(hit),1);self.assertNotIn(hit,g.free_votes)
        msg.ranges=[1.5]*360;g.integrate(origin,msg)
        self.assertEqual(g.cell_state(hit),1)
        g.integrate(origin,msg);g.integrate(origin,msg)
        self.assertEqual(g.cell_state(hit),0)

    def test_planner_obeys_turn_limit_and_deadline(self):
        c={**self.c,'turn_speed':.2,'speed':.14,'radius':1.5}
        g=LocalGrid(c,(0,0));fill_room(g)
        paths=reachable(g,(.65,0,0),depth=1)
        self.assertTrue(paths)
        self.assertTrue(all(abs(k)*arc_speed(c,k)<=c['turn_speed']+1e-9 for _,path,_ in paths for _,k in path))
        self.assertAlmostEqual(arc_speed(c,3.5),.2/3.5)
        self.assertAlmostEqual(arc_speed(c,0),.14)
        self.assertTrue(any(abs(k)==3.5 for _,path,_ in paths for _,k in path))
        self.assertEqual(reachable(g,(.65,0,0),deadline=time.perf_counter()-1),[])

    def test_stale_cancel_report_does_not_unlock_start(self):
        st=main.State(main.load_config(main.ROOT/'config.toml'))
        st.request_motion('cancel');cmd=st.pop_motion()
        st.remote_mission({'phase':'Idle','id':None,'ready':True})
        self.assertEqual(st.snapshot()['mission']['phase'],'Stopping')
        st.remote_mission({'phase':'Stopped','id':None,'cancel_ack':cmd['id'],'stopping':True,'ready':False})
        self.assertEqual(st.snapshot()['mission']['phase'],'Stopping')
        st.remote_mission({'phase':'Stopped','id':None,'cancel_ack':cmd['id'],'stopping':False,'ready':True})
        self.assertEqual(st.snapshot()['mission']['phase'],'Stopped')

    def test_map_snapshot_is_bounded_and_old_session_rejected(self):
        m,settings=SessionTests().make_mission()
        m.start(settings,'current',time.monotonic());g=m.grid
        g.cells[g.cell((.4,0))]=1
        live=g.cell((.5,.1));g.cells[live]=1;g.latest_hits={live}
        snap=m.map_snapshot();self.assertEqual(snap['id'],'current')
        self.assertLess(len(json.dumps(snap)),65536)
        self.assertTrue(any('#' in row for row in snap['rows']))
        self.assertTrue(any('H' in row for row in snap['rows']))
        self.assertTrue(any('M' in row for row in snap['rows']))
        m.finish('Stopped','test');self.assertIsNone(m.grid)
        self.assertEqual(m.map_snapshot()['phase'],'Stopped')
        st=main.State(main.load_config(main.ROOT/'config.toml'))
        st.update(mission={'phase':'Stopped','id':'current'})
        st.remote_map({**snap,'id':'old'});self.assertIsNone(st.snapshot().get('map'))
        st.remote_map(snap);self.assertEqual(st.snapshot()['map']['id'],'current')


class SimulatedMission(Exploration):
    """Run the same decision loop with simulated odometry and an empty room."""
    def __init__(self):
        self.cfg=self.base={**config(),'radius':1.5}; self.phase='Exploring'; self.detail=''; self.user=(0.,0.)
        self.grid=LocalGrid(self.cfg,self.user);fill_room(self.grid)
        self.p=(.62,0.,0.); self.start_pose=self.last_pose=self.p
        self.started=100.;self.map_received=100.;self.travelled=0.;self.route=[];self.goal=None
        self.segment_state=None;self.replans=0;self.last_control=0.;self.emergency_pub=None
        self.guard=SimpleNamespace(poll=lambda:None);self.guard_name='ballmate_velocity_guard_test'
        self.node=SimpleNamespace(get_publishers_info_by_topic=lambda _:[SimpleNamespace(node_name=self.guard_name,node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')],count_subscribers=lambda _:1)
        self.waiting_since=None; self.before_wait_detail=None; self.map_error=''
        self.velocity=(0.,0.);self.commands=[];self.now=100.;self.is_fresh=True
    def fresh(self,now):return self.is_fresh
    def live_coverage(self,p,rotating=False):return True
    def pose(self):return self.p
    def update_map(self):self.map_received=self.now;return True
    def send(self,v,w):
        self.velocity=(v,w);self.commands.append((self.phase,v,w))
    def finish(self,phase,detail):
        self.phase=phase;self.detail=detail;self.velocity=(0.,0.)
    def step(self,permission=None):
        v,w=self.velocity; dt=self.cfg['control_interval'];self.now+=dt
        if v:self.p=arc(self.p,v*dt,w/v)
        else:self.p=(self.p[0],self.p[1],wrap(self.p[2]+w*dt))
        with patch('exploration.time.monotonic',return_value=self.now):
            self.tick(self.now if permission is None else permission)


class MotionTests(unittest.TestCase):
    def test_complete_in_open_room(self):
        m=SimulatedMission()
        for _ in range(700):
            m.step()
            self.assertLessEqual(distance(m.p,m.user),m.cfg['radius'])
            if m.phase not in m.ACTIVE:break
        self.assertEqual(m.phase,'Complete',m.detail)
        self.assertGreaterEqual(m.travelled,m.cfg['min_explore'])
        bearing=math.atan2(m.user[1]-m.p[1],m.user[0]-m.p[0])
        self.assertLessEqual(abs(wrap(bearing-m.p[2])),m.cfg['angle_tolerance'])
        self.assertTrue(all(v>=0 and not(v==0 and w<0) for _,v,w in m.commands))
        self.assertTrue(any(phase=='Facing user' and w>0 for phase,v,w in m.commands))
        self.assertEqual(m.velocity,(0.,0.))

    def test_close_start_with_front_gates(self):
        m=SimulatedMission();m.cfg=m.base={**main.load_config(main.ROOT/'config.toml')['exploration'],'radius':1.5}
        m.p=(.25,0.,0.);m.start_pose=m.last_pose=m.p
        m.grid=LocalGrid(m.cfg,m.user);fill_room(m.grid);m.departing=True
        m.grid.cells[m.grid.cell((0.,.05))]=1
        m.grid.cells.pop(m.grid.cell((0.,-.05)),None)
        self.assertFalse(m.grid.safe(m.p));self.assertTrue(m.grid.departure_safe(m.p,m.p))
        self.assertFalse(m.grid.rotation_safe(m.p))
        for _ in range(900):
            before=len(m.commands);departing=m.departing;old=m.p
            m.step()
            if departing and m.departing:
                self.assertTrue(all(w==0. for _,v,w in m.commands[before:] if v))
            self.assertLessEqual(distance(m.p,m.user),m.cfg['radius'])
            if m.phase not in m.ACTIVE:break
        self.assertEqual(m.phase,'Complete',m.detail)
        self.assertTrue(m.grid.rotation_safe(m.p))

    def test_measured_length_narrow_room_with_rear_legs(self):
        m=SimulatedMission()
        m.cfg=m.base={**main.load_config(main.ROOT/'config.toml')['exploration'],'radius':1.5}
        self.assertAlmostEqual(m.cfg['front_extent']+m.cfg['rear_extent'],.30)
        self.assertAlmostEqual(2*m.cfg['half_width'],.18)
        m.p=(.25,0.,0.);m.start_pose=m.last_pose=m.p
        m.grid=LocalGrid(m.cfg,m.user);m.departing=True
        # A mapped corridor under one meter wide, with legs behind the start.
        for i in range(-15,31):
            for j in range(-10,10):
                x=(i+.5)*m.grid.res;y=(j+.5)*m.grid.res
                m.grid.cells[i,j]=int(abs(y)>.44 or x>1.28 or x<-.55)
        legs={m.grid.cell(p) for p in [(0,.125),(0,-.125),(.05,.125),(.05,-.125)]}
        for cell in legs:m.grid.cells[cell]=1
        for _ in range(900):
            m.step()
            self.assertLessEqual(distance(m.p,m.user),m.cfg['radius'])
            if m.phase not in m.ACTIVE:break
        self.assertEqual(m.phase,'Complete',m.detail)
        self.assertTrue(all(m.grid.cells[c]==1 for c in legs))
        self.assertTrue(all(v>=0 and not(v==0 and w<0) for _,v,w in m.commands))
        self.assertEqual(m.velocity,(0.,0.))

    def test_rotation_uses_exact_swept_circle(self):
        c={**main.load_config(main.ROOT/'config.toml')['exploration'],'radius':1.5}
        g=LocalGrid(c,(0.,0.));fill_room(g);p=(.75,0.,0.)
        self.assertTrue(g.rotation_safe(p))
        hit=g.cell((.75,.25));g.cells[hit]=1
        self.assertFalse(g.rotation_safe(p));self.assertIn(hit,g.rotation_blocked(p))
        g.cells.pop(hit)
        self.assertFalse(g.rotation_safe(p))

    def test_planner_checks_minimum_speed_corridor(self):
        g=LocalGrid({**config(),'radius':1.0},(0.,0.));fill_room(g)
        self.assertEqual(reachable(g,(.875,0.,0.),depth=1,first_length=.04),[])

    def test_close_start_obstacle_blocks_departure(self):
        c=main.load_config(main.ROOT/'config.toml')['exploration'];c['clearance']=.12
        g=LocalGrid(c,(0,0));fill_room(g)
        p=(.25,0,0);self.assertTrue(g.departure_safe(p,p))
        g.cells[g.cell((.55,0))]=1;g.cache.clear()
        self.assertFalse(g.departure_safe(p,p))

    def test_stale_sensor_pauses_then_times_out(self):
        m=SimulatedMission();m.step();m.is_fresh=False
        m.step();m.step()
        self.assertIn(m.phase,m.ACTIVE);self.assertEqual(m.velocity,(0.,0.));self.assertIn('Waiting for sensor data',m.detail)
        for _ in range(200):
            m.step()
            if m.phase not in m.ACTIVE:break
        self.assertEqual(m.phase,'Stopped');self.assertEqual(m.velocity,(0.,0.))

    def test_sensor_recovers_without_new_mission(self):
        m=SimulatedMission();m.step();old=m.grid;m.is_fresh=False
        for _ in range(15):m.step()
        self.assertEqual(m.velocity,(0.,0.));self.assertIs(m.grid,old)
        m.is_fresh=True
        for _ in range(12):m.step()
        self.assertIn(m.phase,m.ACTIVE);self.assertIs(m.grid,old);self.assertIsNone(m.waiting_since)
        self.assertTrue(any(v>0 for _,v,w in m.commands[-6:]))

    def test_foreign_velocity_publisher_stops(self):
        m=SimulatedMission();m.step()
        m.node.get_publishers_info_by_topic=lambda _:[SimpleNamespace(node_name='teleop',node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')]
        m.step();m.step()
        self.assertEqual(m.phase,'Stopped');self.assertIn('/teleop',m.detail);self.assertEqual(m.velocity,(0.,0.))

    def test_link_loss_stops(self):
        m=SimulatedMission();m.step();m.step(90.);m.step(90.)
        self.assertEqual(m.phase,'Stopped');self.assertIn('heartbeat',m.detail)
        self.assertEqual(m.velocity,(0.,0.))

    def test_new_obstacle_pauses_then_stops_if_persistent(self):
        m=SimulatedMission();m.step()
        m.grid.cells[m.grid.cell(m.p)]=1;m.grid.cache.clear()
        m.step();m.step()
        self.assertIn(m.phase,m.ACTIVE);self.assertEqual(m.velocity,(0.,0.))
        self.assertIn('Waiting for clearance',m.detail)
        for _ in range(200):
            m.step()
            self.assertEqual(m.velocity,(0.,0.))
            if m.phase not in m.ACTIVE:break
        self.assertEqual(m.phase,'Stopped');self.assertIn('Clearance recovery timed out',m.detail)

    def test_temporary_clearance_block_recovers_without_reset(self):
        m=SimulatedMission();m.step();old=m.grid
        cell=m.grid.cell(m.p);m.grid.cells[cell]=1
        for _ in range(4):m.step()
        self.assertEqual(m.velocity,(0.,0.));self.assertIs(m.grid,old)
        m.grid.cells[cell]=0;m.grid.cache.clear()
        # Several distinct transformed scans must confirm clearance.
        for _ in range(2):
            m.step();self.assertEqual(m.velocity,(0.,0.))
        for _ in range(12):m.step()
        self.assertIn(m.phase,m.ACTIVE);self.assertIs(m.grid,old)
        self.assertIsNone(m.clearance_wait_since)
        self.assertTrue(any(v>0 for _,v,w in m.commands[-6:]))

    def test_departure_tick_continues_after_measured_heading_drift(self):
        m=SimulatedMission();m.cfg=m.base=main.load_config(main.ROOT/'config.toml')['exploration']
        m.grid=LocalGrid(m.cfg,m.user);fill_room(m.grid)
        m.start_pose=(.25,0.,0.);m.p=m.last_pose=(.39,.015,.14);m.departing=True
        for _ in range(6):m.step()
        self.assertIn(m.phase,m.ACTIVE,m.detail)
        self.assertGreater(m.p[0],.39)
        self.assertTrue(all(w==0. for _,v,w in m.commands if v))

    def test_same_scan_does_not_count_as_new_clearance_confirmation(self):
        m=SimulatedMission()
        self.assertFalse(m.clearance_ready(100.,'Blocked'))
        m.map_received=100.1
        self.assertFalse(m.clearance_ready(100.1,None))
        self.assertFalse(m.clearance_ready(100.2,None))
        self.assertFalse(m.clearance_ready(100.3,None))
        self.assertEqual(m.clearance_clear_count,1)
        m.map_received=100.4
        self.assertFalse(m.clearance_ready(100.4,None))
        m.map_received=100.5
        self.assertTrue(m.clearance_ready(100.5,None))

    def test_departure_small_heading_drift_with_clear_map(self):
        c=main.load_config(main.ROOT/'config.toml')['exploration']
        g=LocalGrid(c,(0.,0.));fill_room(g)
        start=(.25,0.,0.);p=(.39,.015,.14)
        self.assertFalse(g.safe(p))  # Still too close for normal turning.
        self.assertTrue(g.departure_safe(p,start))
        self.assertTrue(g.departure_safe(arc(p,.10,0.),start))
        self.assertFalse(g.departure_safe((.39,.015,.30),start))
        self.assertFalse(g.departure_safe((.39,.10,.14),start))
        self.assertFalse(g.departure_safe((.39,.015,math.pi),start))
        hit=g.cell((.58,.02));g.cells[hit]=1
        self.assertFalse(g.departure_safe(p,start))


class SessionTests(unittest.TestCase):
    def make_mission(self):
        node=SimpleNamespace(count_publishers=lambda _:0,get_publishers_info_by_topic=lambda _:[],
            get_subscriptions_info_by_topic=lambda _: [SimpleNamespace(topic_type='geometry_msgs/msg/TwistStamped')])
        c=main.load_config(main.ROOT/'config.toml')['exploration']
        m=Exploration(node,c,'');m.setup_error=None
        m.fresh=lambda _:True;m.pose=lambda:(0.,0.,0.)
        m.scan=self.message(10);m.odom=self.message(10)
        return m,{k:c[k] for k in c['limits']}

    @staticmethod
    def message(sec,frame='odom'):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=0),frame_id=frame))

    def test_previous_publisher_waits_before_spawning(self):
        m,settings=self.make_mission();now=time.monotonic();m.start(settings,'one',now)
        fill_room(m.grid);m.live_coverage=lambda *a:True;m.update_map=lambda:True;m.map_received=now
        old=SimpleNamespace(node_name='ballmate_velocity_guard_old',node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')
        m.node.get_publishers_info_by_topic=lambda _:[old]
        m._tick(now+.01,now+.01)
        self.assertEqual(m.phase,'Preparing');self.assertIsNone(m.guard);self.assertIn(old.node_name,m.detail)
        self.assertFalse(m.own_velocity_publisher([old]))
        own=SimpleNamespace(node_name=m.guard_name,node_namespace='/',topic_type='geometry_msgs/msg/TwistStamped')
        self.assertTrue(m.own_velocity_publisher([own]));self.assertFalse(m.own_velocity_publisher([own,old]))

    def test_start_waits_for_blocked_or_unknown_cells_without_motion(self):
        m,settings=self.make_mission();now=time.monotonic();m.start(settings,'one',now)
        fill_room(m.grid);m.live_coverage=lambda *a:True;m.update_map=lambda:True;m.map_received=now
        p=m.pose();cell=m.grid.cell((.22,0));m.grid.cells.pop(cell,None)
        m._tick(now+.01,now+.01)
        self.assertEqual(m.phase,'Preparing');self.assertIsNone(m.guard)
        self.assertIn('unknown cells',m.detail);self.assertIn(cell,m.blocked_cells)
        m.grid.cells[cell]=0;m.map_received=now+.02
        m._tick(now+.03,now+.03)
        self.assertEqual(m.phase,'Preparing');self.assertFalse(m.blocked_cells)
        self.assertIsNotNone(m.graph_clear_since)

    def test_transform_delayed_newest_scan_uses_fresh_older_scan(self):
        m,settings=self.make_mission();now=time.monotonic();m.start(settings,'one',now)
        m.odom_received=now+.01
        a=self.message(11,'laser');b=self.message(11,'laser');b.header.stamp.nanosec=100000000
        m.scan=b;m.scan_buffer.extend([(a,now+.01),(b,now+.02)])
        m.node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=11200000000))
        calls=[]
        def lookup(target,source,stamp):
            calls.append(stamp.nanosec)
            if stamp.nanosec:raise RuntimeError('TF not yet available')
            return SimpleNamespace(transform=SimpleNamespace(translation=SimpleNamespace(x=0.,y=0.),rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
        m.tf=SimpleNamespace(lookup_transform=lookup)
        m.grid.integrate=lambda laser,msg:True
        fake=types.ModuleType('rclpy.time');fake.Time=SimpleNamespace(from_msg=lambda stamp:stamp)
        with patch.dict(sys.modules,{'rclpy.time':fake}),patch('exploration.time.monotonic',return_value=now+.03):
            self.assertTrue(m.update_map());self.assertEqual(m.map_stamp,(11,0));self.assertEqual(calls,[100000000,0])
            self.assertFalse(m.update_map());self.assertEqual(m.map_received,now+.01)
        m.tf.lookup_transform=lambda *args:SimpleNamespace(transform=SimpleNamespace(translation=SimpleNamespace(x=0.,y=0.),rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
        with patch.dict(sys.modules,{'rclpy.time':fake}),patch('exploration.time.monotonic',return_value=now+.04):
            self.assertTrue(m.update_map());self.assertEqual(m.map_stamp,(11,100000000))

    def test_new_run_replaces_map_and_discards_old_scan(self):
        m,settings=self.make_mission()
        m.start(settings,'one',time.monotonic());old=m.grid
        old.cells[(999,999)]=1;m.goal=(9,9,9);m.route=[(.1,0.)]
        self.assertFalse(m.update_map())
        with self.assertRaises(ValueError):m.start(settings,'duplicate',time.monotonic())
        self.assertIs(m.grid,old)
        m.finish('Stopped','cancelled');self.assertIsNone(m.grid);self.assertEqual(m.route,[])
        m.pose=lambda:(1.,2.,0.);m.scan=self.message(11)
        m.start(settings,'two',time.monotonic())
        self.assertIsNot(m.grid,old);self.assertNotIn((999,999),m.grid.cells)
        self.assertEqual(m.user,(.75,2.));self.assertIsNone(m.goal);self.assertEqual(m.travelled,0.)
        self.assertFalse(m.update_map())

    def test_duplicate_and_out_of_order_samples_not_fresh(self):
        m,_=self.make_mission();a=self.message(10);m.receive('scan',a)
        t=m.scan_received
        m.receive('scan',self.message(10));m.receive('scan',self.message(9))
        self.assertIs(m.scan,a);self.assertEqual(m.scan_received,t)
        m.receive('scan',self.message(11));self.assertEqual(m.scan.header.stamp.sec,11)

    def test_frame_change_discards_active_map(self):
        m,settings=self.make_mission();m.receive('odom',self.message(10))
        m.start(settings,'one',time.monotonic())
        m.receive('odom',self.message(11,'other_odom'))
        self.assertEqual(m.phase,'Stopped');self.assertIsNone(m.grid)

class ApiTests(unittest.TestCase):
    def test_queue_not_replayed_and_config_persisted(self):
        c=main.load_config(main.ROOT/'config.toml');state=main.State(c)
        state.update(ssh='Connected',phase='Monitoring',last_pong=time.monotonic(),last_report=time.monotonic(),
                     sensors={'scan':{'status':'Receiving'},'odom':{'status':'Receiving'}},mission={'phase':'Idle','ready':True,'id':None})
        settings={k:config()[k] for k in c['exploration']['limits']}
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'config.toml';path.write_bytes((main.ROOT/'config.toml').read_bytes())
            with patch('main.ROOT',Path(temp)):
                state.request_motion('start',settings)
                self.assertEqual(main.load_config(path)['exploration']['front_extent'],.15)
                with self.assertRaises(ValueError):state.request_motion('start',settings)
                state.reset_motion();self.assertIsNone(state.pop_motion())

    def test_stop_replaces_pending_start(self):
        state=main.State(main.load_config(main.ROOT/'config.toml'))
        state.pending=(time.monotonic(),{'action':'start'});state.request_motion('cancel')
        self.assertEqual(state.pop_motion()['action'],'cancel')
        self.assertIsNone(state.pop_motion())

    def test_http_rejects_unauthorized_and_start_without_robot(self):
        c=main.load_config(main.ROOT/'config.toml');c['dashboard']['port']=0;state=main.State(c)
        server=main.make_server(c,state);t=threading.Thread(target=server.serve_forever,daemon=True);t.start()
        try:
            url=f'http://127.0.0.1:{server.server_port}/api/motion'
            req=Request(url,data=b'{"action":"cancel"}',headers={'Content-Type':'application/json'},method='POST')
            with self.assertRaises(HTTPError) as err:urlopen(req)
            self.assertEqual(err.exception.code,403)
            req=Request(url,data=json.dumps({'action':'start','confirmed':True,'settings':{}}).encode(),headers={'Content-Type':'application/json','X-BallMate-Token':state.token},method='POST')
            with self.assertRaises(HTTPError) as err:urlopen(req)
            self.assertEqual(err.exception.code,400)
        finally:server.shutdown();server.server_close();t.join()


class GuardTests(unittest.TestCase):
    def run_guard(self, eof, v=.1, allow_reverse=False, accepted=True, w=0.):
        # Execute the real guard loop against a minimal fake ROS publisher.
        # This tests command expiry/pipe EOF, not DDS delivery or actual braking.
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            for pkg in ('rclpy','geometry_msgs'):(root/pkg).mkdir()
            (root/'rclpy/__init__.py').write_text('def init(**kw): pass\ndef try_shutdown(): pass\n')
            (root/'rclpy/signals.py').write_text('class SignalHandlerOptions: NO=0\n')
            (root/'rclpy/node.py').write_text("""from types import SimpleNamespace as S
class Publisher:
    def publish(self,msg): print(msg.twist.linear.x,msg.twist.angular.z,flush=True)
class Node:
    def __init__(self,name): pass
    def create_publisher(self,*args):
        print("READY",flush=True)
        return Publisher()
    def get_clock(self): return S(now=lambda:S(to_msg=lambda:None))
    def destroy_node(self): pass
""")
            (root/'geometry_msgs/__init__.py').write_text('')
            (root/'geometry_msgs/msg.py').write_text("""from types import SimpleNamespace as S
class TwistStamped:
    def __init__(self): self.header=S(stamp=None);self.twist=S(linear=S(x=0.),angular=S(z=0.))
""")
            cfg=config();cfg.update(velocity_lease=.5,stop_burst=.15,control_interval=.04,allow_reverse=allow_reverse,reverse_speed=.06)
            env={**os.environ,'PYTHONPATH':td}
            p=subprocess.Popen([sys.executable,'-u',str(main.ROOT/'velocity_guard.py'),json.dumps(cfg)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=env,text=True)
            try:
                self.assertEqual(p.stdout.readline().strip(),"READY")
                p.stdin.write(json.dumps([time.monotonic(),v,w])+'\n');p.stdin.flush()
                first=p.stdout.readline().strip()
                self.assertEqual(first,f'{v if accepted else 0.} {w if accepted else 0.}')
                if eof:p.stdin.close()
                p.wait(timeout=3)
                self.assertEqual(p.returncode,0,p.stderr.read())
                lines=p.stdout.read().splitlines()
                self.assertTrue(lines);self.assertEqual(lines[-1],'0.0 0.0')
                self.assertGreaterEqual(lines.count('0.0 0.0'),2)
            finally:
                if p.poll() is None:p.kill();p.wait()
                if not p.stdin.closed:p.stdin.close()
                p.stdout.close();p.stderr.close()

    def test_guard_left_in_place(self):self.run_guard(True,v=0.,w=.3)
    def test_guard_right_in_place_rejected(self):self.run_guard(True,v=0.,w=-.3,accepted=False)
    def test_guard_left_angular_limit(self):self.run_guard(True,v=0.,w=.31,accepted=False)
    def test_guard_lease_expiry(self):self.run_guard(False)
    def test_guard_pipe_eof(self):self.run_guard(True)
    def test_guard_reverse_only_deploy(self):self.run_guard(True,v=-.05,allow_reverse=True)
    def test_guard_reverse_exploration_rejected(self):self.run_guard(True,v=-.05,accepted=False)


if __name__=='__main__':unittest.main(verbosity=2)
