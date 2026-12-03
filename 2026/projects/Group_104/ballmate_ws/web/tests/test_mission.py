"""Offline tests: synthetic occupancy maps and a fake robot; no ROS required."""
import math
import time
import unittest
from types import SimpleNamespace

import numpy as np

from mission import MapGrid, Mission, transform_pose, USER_BEHIND_M
from demo_math import user_location, wrap


class MapTests(unittest.TestCase):
    def grid(self, data=None, origin=(-2, -2, 0)):
        if data is None:
            data = np.zeros((80, 80), dtype=np.int8)
        return MapGrid(data, 80, 80, .05, origin)

    def test_user_is_30_cm_behind(self):
        self.assertAlmostEqual(user_location(1, 2, math.pi/2, USER_BEHIND_M)[1], 1.7)

    def test_rotated_origin(self):
        grid = self.grid(origin=(4, -3, math.pi/2))
        self.assertEqual(grid.cell(grid.world(21, 17)), (21, 17))
        x, y, yaw = transform_pose((1, 0, 0), (3, 4, math.pi/2))
        self.assertAlmostEqual(x, 3)
        self.assertAlmostEqual(y, 5)
        self.assertAlmostEqual(yaw, math.pi/2)

    def test_open_room_goal(self):
        grid = self.grid()
        start, user = (0, 0, 0), (-.7, 0)
        goal, area, clearance = grid.choose(start, user)
        self.assertTrue(.9 <= math.dist(goal[:2], user) <= 1.7)
        self.assertAlmostEqual(wrap(goal[2]-math.atan2(user[1]-goal[1], user[0]-goal[0])), 0)
        self.assertTrue(grid.route_clear(start, goal, user))
        self.assertGreater(area, .95)
        self.assertGreaterEqual(clearance, .30)
        self.assertTrue(grid.preview(start, user, goal).startswith('data:image/png;base64,'))

    def test_unknown_and_occupied_block(self):
        for value in (-1, 100, 50):
            data = np.zeros((80,80), dtype=np.int8)
            data[:,40] = value
            grid = self.grid(data)
            self.assertFalse(grid.route_clear((-.8,0),(.8,0),(0,-1.5)))

    def test_wall_separates_bigger_room(self):
        data = np.zeros((80,80), dtype=np.int8)
        data[:,40] = 100
        grid = self.grid(data)
        goal, _, _ = grid.choose((-.8,.7), (-.8,0))
        self.assertLess(goal[0], 0)

    def test_narrow_or_unknown_map_has_no_site(self):
        data = np.full((80,80), -1, dtype=np.int8)
        data[38:42, :] = 0
        grid = self.grid(data)
        with self.assertRaises(ValueError):
            grid.choose((0,0), (-.8,0))

    def test_user_not_crossed(self):
        self.assertFalse(self.grid().route_clear((-1,0),(1,0),(0,0)))


class ControllerTests(unittest.TestCase):
    def setup_mission(self, pose=(0,0,0)):
        m = Mission.__new__(Mission)
        m.reset()
        grid = MapGrid(np.zeros((80,80), dtype=np.int8),80,80,.05,(-2,-2,0))
        r = SimpleNamespace(start_time=time.monotonic(), last_heartbeat=time.monotonic(), nearest=1.0, front=1.0, rear=1.0, commands=[], message='')
        def stop(message):
            r.commands.append((0,0))
            m.stopped(message)
        r.stop = stop
        r.publish = lambda linear=0, angular=0: r.commands.append((linear,angular))
        m.robot = r
        m.state = 'driving'
        m.user = (-.7,0)
        m.transform = (0,0,0)
        m.set_leg((1,0,math.pi),False)
        m.current_pose = lambda: pose
        m.odom_pose = lambda: m.current_pose()
        m.localization_ready = lambda now: True
        m.fresh_grid = lambda: grid
        return m,r

    def test_drive_forward(self):
        m,r = self.setup_mission()
        m.tick(time.monotonic())
        self.assertGreater(r.commands[-1][0], 0)
        self.assertLessEqual(r.commands[-1][0], .08)

    def test_front_obstacle_stops(self):
        m,r = self.setup_mission()
        r.front = .1
        m.tick(time.monotonic())
        self.assertEqual(m.state, 'stopped')
        self.assertEqual(r.commands[-1], (0,0))

    def test_final_orientation_and_success(self):
        m,r = self.setup_mission((1,0,0))
        m.tick(time.monotonic())
        self.assertEqual(r.commands[-1][0], 0)
        self.assertNotEqual(r.commands[-1][1], 0)
        m.current_pose = lambda: (1.01,0,math.pi)
        now = time.monotonic()
        m.tick(now)
        m.tick(now+.4)
        self.assertEqual(m.state, 'placed')
        self.assertEqual(m.dock_pose, (1.01,0,math.pi))
        self.assertEqual(r.commands[-1], (0,0))

    def test_tf_jump_stops(self):
        m,r = self.setup_mission()
        def bad(now):
            raise ValueError("Large SLAM correction")
        m.localization_ready = bad
        m.tick(time.monotonic())
        self.assertEqual(m.state, 'stopped')

    def test_stale_map_stops(self):
        m,r = self.setup_mission()
        def stale():
            raise ValueError('stale map')
        m.fresh_grid = stale
        m.tick(time.monotonic())
        self.assertEqual(m.state, 'stopped')
        self.assertEqual(r.commands[-1], (0,0))


if __name__ == '__main__':
    unittest.main()
