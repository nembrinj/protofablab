import math
import unittest
from exploration import inward_command, projected_radius

class BoundaryTests(unittest.TestCase):
    def command(self, yaw, front=1., rear=1., nearest=1.):
        return inward_command(1.5,0,yaw,0,0,front,rear,nearest,.18,.20,.32)
    def test_turn_inward(self):
        linear, angular = self.command(0)
        self.assertEqual(linear,0)
        self.assertNotEqual(angular,0)
    def test_move_inside(self):
        self.assertEqual(self.command(math.pi),(.08,0))
    def test_blocked_wait(self):
        self.assertEqual(self.command(math.pi,.1,.1,.1),(0,0))
    def test_reverse_inward_if_turn_unsafe(self):
        self.assertEqual(self.command(0,1.,1.,.1),(-.06,0))
    def test_projection(self):
        self.assertGreater(projected_radius(1.55,0,0,0,0,1,.08),1.6)
        self.assertLess(projected_radius(1.55,0,math.pi,0,0,1,.08),1.55)
