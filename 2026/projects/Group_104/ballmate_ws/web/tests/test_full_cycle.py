"""Deterministic geometry, correction and full virtual-cycle tests (no ROS)."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

from demo_math import wrap
from goal_control import GateControl
from localization import CorrectionGuard, odom_jump
from mission import Mission, MapGrid, transform_pose


class LocalizationTests(unittest.TestCase):
    def test_raw_odometry_continuity(self):
        self.assertFalse(odom_jump((0,0,0),(.015,0,.04),.1))
        self.assertTrue(odom_jump((0,0,0),(.7,0,0),.1))
        self.assertTrue(odom_jump((0,0,0),(0,0,0),-.1))
        self.assertFalse(odom_jump((0,0,math.pi-.02),(0,0,-math.pi+.02),.1))

    def test_correction_pauses_then_recovers(self):
        g=CorrectionGuard()
        self.assertTrue(g.check((0,0,0),0))
        self.assertFalse(g.check((.12,0,0),.1))
        self.assertFalse(g.check((.12,0,0),1.))
        self.assertTrue(g.check((.12,0,0),1.4))

    def test_large_correction_latches(self):
        g=CorrectionGuard()
        g.check((0,0,0),0)
        with self.assertRaises(ValueError):g.check((1.,0,0),.1)
        with self.assertRaises(ValueError):g.check((0,0,0),2)

    def test_oscillating_correction_stops(self):
        g=CorrectionGuard();g.check((0,0,0),0)
        for i in range(1,9):
            self.assertFalse(g.check((.1*(i%2),0,0),i))
        with self.assertRaises(ValueError):g.check((.1,0,0),10)

    def test_transform_inverse(self):
        m=Mission.__new__(Mission);m.reset();m.transform=(.4,-.7,.8)
        original=(1.1,.2,-1.2)
        recovered=m.to_local(transform_pose(original,m.transform))
        for a,b in zip(original,recovered):self.assertAlmostEqual(a,b)

    def test_odom_motion_is_not_slam_jump(self):
        m=Mission.__new__(Mission);m.reset();m.robot=SimpleNamespace(x=0.,y=0.,yaw=0.,count_publishers=lambda _:1)
        m.fresh_grid=lambda:None
        m.map_transform=lambda:(1.,2.,.1)
        self.assertTrue(m.localization_ready(0))
        m.robot.x=1.;m.robot.y=.8;m.robot.yaw=1.1
        self.assertTrue(m.localization_ready(1))


class PlanningTests(unittest.TestCase):
    def test_astar_detour(self):
        data=np.zeros((120,120),dtype=np.int8)
        data[40:80,59:61]=100
        g=MapGrid(data,120,120,.05,(-3,-3,0))
        start=(-1.3,0,0);end=(1.3,0,0);user=(-2.2,-2.)
        self.assertFalse(g.route_clear(start,end,user))
        path=g.path(start,end,user)
        self.assertGreater(len(path),1)
        for a,b in zip([start]+path,path):self.assertTrue(g.route_clear(a,b,user))
        self.assertEqual(path[-1][:2],end[:2])

    def test_astar_cannot_cross_wall(self):
        data=np.zeros((100,100),dtype=np.int8);data[:,50]=-1
        g=MapGrid(data,100,100,.05,(-2.5,-2.5,0))
        with self.assertRaises(ValueError):g.path((-1,0,0),(1,0,0),(-2,-1))

    def test_choose_checks_departure(self):
        g=MapGrid(np.zeros((100,100),dtype=np.int8),100,100,.05,(-2.5,-2.5,0))
        user=(0,0)
        target,_,_=g.choose((.7,.3,0),user,.45)
        entry=(target[0]+.45*math.cos(target[2]),target[1]+.45*math.sin(target[2]))
        self.assertTrue(g.route_clear(target,entry,user))


class VirtualCycleTests(unittest.TestCase):
    def test_gate_state(self):
        g=GateControl();g.deploy();self.assertFalse(g.attached)
        with self.assertRaises(ValueError):g.capture()
        g.retrieve();g.capture();self.assertTrue(g.attached and g.closed and g.ball)
        with self.assertRaises(ValueError):g.capture()

    def test_full_cycle_kinematics(self):
        # Robot follows the commanded velocities in a synthetic room.
        m=Mission.__new__(Mission);m.reset()
        clock=[100.]
        r=SimpleNamespace(x=.7,y=.3,yaw=.0,nearest=2.,front=2.,rear=2.,mode='idle',message='',last_heartbeat=100.)
        m.robot=r;m.transform=(0,0,0);m.session=1;m.user=(0,0);m.start_pose=(.30,0,0)
        grid=MapGrid(np.zeros((140,140),dtype=np.int8),140,140,.05,(-3.5,-3.5,0))
        m.fresh_grid=lambda:grid;m.current_pose=m.odom_pose;m.anchor_user=lambda _:m.odom_pose()
        m.localization_ready=lambda _:True
        command=[0.,0.]
        r.publish=lambda linear=0.,angular=0.:command.__setitem__(slice(None),[linear,angular])
        def stop(message):
            r.publish();r.mode='idle';r.message=message;m.stopped(message)
        r.stop=stop
        ball=(1.3,.7)
        frame=[0]
        def vision():
            dx,dy=ball[0]-r.x,ball[1]-r.y
            d=dx*math.cos(r.yaw)+dy*math.sin(r.yaw)
            left=-dx*math.sin(r.yaw)+dy*math.cos(r.yaw)
            x=320-500*left/max(d,.001)
            seen=.16<d<2.5 and 40<x<600
            frame[0]+=1
            return {'connected':True,'calibrated':True,'frame_age_s':0.,'frame_seq':frame[0],
                    'width':640,'focal_px':500,'stable_ball':seen,
                    'ball':{'x':x,'distance_cm':d*100} if seen else None}
        r.camera=SimpleNamespace(status=vision)
        def simulate():
            for _ in range(5000):
                if r.mode=='idle':return
                clock[0]+=.1;r.last_heartbeat=clock[0]
                m.tick(clock[0])
                v,w=command
                r.yaw=wrap(r.yaw+w*.1)
                r.x+=v*.1*math.cos(r.yaw);r.y+=v*.1*math.sin(r.yaw)
            self.fail('Controller did not finish')
        with patch('mission.time.monotonic',side_effect=lambda:clock[0]):
            m.auto_setup(1);simulate()
            self.assertEqual(m.state,'observing',m.message)
            self.assertTrue(m.deployed)
            self.assertGreater(len(m.exit_path),3)
            m.auto_retrieve(1);simulate()
            self.assertEqual(m.state,'at_user',m.message)
            self.assertTrue(m.gate.ball and m.gate.closed and m.gate.attached)
            self.assertAlmostEqual(math.dist((r.x,r.y),m.user),.65,delta=.05)
            self.assertLess(math.dist(m.ball_position,ball),.05)


if __name__=='__main__':unittest.main()
