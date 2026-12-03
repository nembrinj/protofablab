import math
import time
import unittest
from types import SimpleNamespace

import numpy as np
from mission import Mission, MapGrid


class ReturnTests(unittest.TestCase):
    def setUp(self):
        self.m = m = Mission.__new__(Mission)
        m.reset()
        self.pose = (1.4, 0, math.pi)
        self.grid = MapGrid(np.zeros((100,100),dtype=np.int8),100,100,.05,(-2.5,-2.5,0))
        r = SimpleNamespace(x=1.4, y=0, yaw=math.pi, nearest=2., front=2., rear=2., commands=[], mode='idle', last_heartbeat=time.monotonic())
        self.r = m.robot = r
        r.publish = lambda linear=0, angular=0: r.commands.append((linear,angular))
        def stop(message):
            r.publish()
            m.stopped(message)
            r.mode = 'idle'
        r.stop = stop
        m.transform = (0,0,0)
        m.current_pose = lambda: self.pose
        m.odom_pose = lambda: self.pose
        m.localization_ready = lambda now: True
        m.fresh_grid = lambda: self.grid
        m.anchor_user = lambda session: self.pose
        m.user = (0,0)
        m.start_pose = (.30,0,0)
        m.dock_pose = self.pose
        m.state = 'placed'

    def reach(self, pose):
        self.pose = pose
        now = time.monotonic()
        self.m.tick(now)
        self.m.tick(now+.4)

    def deploy(self):
        self.m.deploy(1)
        entry = self.m.target
        self.reach((1.6,0,math.pi))
        self.reach(entry)
        self.assertEqual(self.m.state,'deployed')
        self.assertTrue(self.m.retreat_complete)
        return entry

    def test_deploy_records_path(self):
        entry = self.deploy()
        self.assertAlmostEqual(entry[0], 1.85)
        self.assertGreaterEqual(len(self.m.exit_path),3)
        self.assertEqual(self.m.exit_path[-1],entry)
        self.assertEqual(self.m.dock_pose,(1.4,0,math.pi))

    def test_observe_faces_user(self):
        self.deploy()
        self.m.observe(1)
        x,y,yaw = self.m.remaining[-1][0] if self.m.remaining else self.m.target
        self.assertGreaterEqual(abs(y), .65)
        self.assertAlmostEqual(yaw, math.atan2(-y,-x))
        while self.m.state == 'driving':
            self.reach(self.m.target)
        self.assertEqual(self.m.state,'observing')

    def test_return_gate_uses_entry_then_forward(self):
        entry = self.deploy()
        dock = self.m.dock_pose
        self.m.observe(1)
        while self.m.state == 'driving':
            self.reach(self.m.target)
        self.m.return_goal(1)
        while self.m.target != entry:
            self.reach(self.m.target)
        self.reach(entry)
        self.assertEqual(self.m.target,dock)
        self.assertFalse(self.m.reverse)
        self.m.tick(time.monotonic())
        self.assertGreater(self.r.commands[-1][0],0)
        self.reach(dock)
        self.assertEqual(self.m.state,'placed')
        self.assertFalse(self.m.deployed)
        self.assertEqual(self.m.error,(0,0))

    def test_forward_docking_obstacle_stops(self):
        entry = self.deploy()
        self.m.return_goal(1)
        self.reach(entry)
        self.r.front = .1
        self.m.tick(time.monotonic())
        self.assertEqual(self.m.state,'stopped')
        self.assertEqual(self.r.commands[-1],(0,0))
        self.assertTrue(self.m.deployed)

    def test_departure_reverses_away_from_user(self):
        self.m.deploy(1)
        self.m.tick(time.monotonic())
        self.assertLess(self.r.commands[-1][0],0)
        self.assertAlmostEqual(self.r.commands[-1][1],0)
        self.assertGreater(math.dist(self.m.target[:2],self.m.user),math.dist(self.pose[:2],self.m.user))

    def test_departure_rear_obstacle_stops(self):
        self.m.deploy(1)
        self.r.rear=.1
        self.m.tick(time.monotonic())
        self.assertEqual(self.r.commands[-1],(0,0))
        self.assertFalse(self.m.retreat_complete)
        self.assertEqual(self.m.state,'stopped')

    def test_gate_overlay_and_detour(self):
        entry=self.deploy()
        grid=self.m.navigation_grid()
        self.assertIsNot(grid,self.grid)
        self.assertTrue(self.grid.route_clear(entry,(.55,.9,0),self.m.user))
        self.assertFalse(grid.route_clear(entry,(.55,.9,0),self.m.user))
        path=grid.path(entry,(.55,.9,0),self.m.user)
        self.assertGreater(len(path),1)
        for a,b in zip([entry]+path,path):
            self.assertTrue(grid.route_clear(a,b,self.m.user))
        self.assertGreaterEqual(self.grid.clear_at((1.,0)),.30)

    def test_no_rotation_in_docking_corridor(self):
        self.m.deploy(1)
        self.pose=(1.6,0,math.pi+.25)
        self.m.tick(time.monotonic())
        self.assertEqual(self.r.commands[-1],(0,0))
        self.assertEqual(self.m.state,'stopped')

    def test_observation_path_avoids_gate(self):
        entry=self.deploy()
        self.m.observe(1)
        grid=self.m.navigation_grid()
        targets=[self.m.target]+[p for p,_ in self.m.remaining]
        for a,b in zip([entry]+targets,targets):
            self.assertTrue(grid.route_clear(a,b,self.m.user))

    def test_observation_expands_beyond_original_sites(self):
        # Block every old viewpoint, leaving other known-free side positions.
        data = np.zeros((100,100), dtype=np.int8)
        for x in (.45*1.4, .55*1.4, .65*1.4):
            for y in (.65,.85,1.,-.65,-.85,-1.):
                c, r = self.grid.cell((x,y))
                data[r,c] = 100
        raw = MapGrid(data,100,100,.05,(-2.5,-2.5,0))
        dock = (1.4,0,math.pi)
        entry = (1.85,0,math.pi)
        grid = raw.with_gate(dock)
        for x in (.45*1.4, .55*1.4, .65*1.4):
            for y in (.65,.85,1.,-.65,-.85,-1.):
                self.assertLess(grid.clear_at((x,y)),.30)
        target = grid.observation_site(entry,self.m.user,dock,entry)
        self.assertGreaterEqual(grid.clear_at(target),.30)
        self.assertTrue(grid.path(entry,target,self.m.user))
        self.assertTrue(grid.path(target,entry,self.m.user))
        self.assertAlmostEqual(target[2],math.atan2(-target[1],-target[0]))

    def test_deploy_refuses_no_side_route(self):
        # Gates fit but there is no clearance to go around either side.
        self.grid = MapGrid(np.zeros((26,100),dtype=np.int8),100,26,.05,(-2.5,-.65,0))
        self.assertTrue(self.grid.gate_fits(self.m.dock_pose,self.m.user))
        with self.assertRaisesRegex(ValueError,'Deployment cancelled'):
            self.m.deploy(1)
        self.assertFalse(self.m.deployed)
        self.assertTrue(self.m.gate.attached)
        self.assertEqual(self.r.mode,'idle')
        self.assertFalse(self.r.commands)

    def test_real_map_obstacle_not_ignored_for_docking(self):
        entry=self.deploy()
        c,r=self.grid.cell((1.6,0))
        self.grid.clearance[r,c]=0
        with self.assertRaises(ValueError):
            self.m.return_goal(1)
        self.assertTrue(self.m.deployed)

    def test_return_user_standoff(self):
        self.m.return_user(1)
        self.assertAlmostEqual(math.dist(self.m.target[:2], self.m.user), .65)

    def test_deploy_rejects_blocked_route(self):
        self.grid.free[:,:] = 0
        self.grid.clearance[:,:] = 0
        with self.assertRaises(ValueError):
            self.m.deploy(1)
        self.assertFalse(self.m.deployed)
        self.assertFalse(self.r.commands)

    def test_stop_during_deploy_never_claims_success(self):
        self.m.deploy(1)
        self.r.stop('STOP')
        self.assertFalse(self.m.retreat_complete)
        with self.assertRaises(ValueError):
            self.m.return_goal(1)


if __name__ == '__main__':
    unittest.main()
