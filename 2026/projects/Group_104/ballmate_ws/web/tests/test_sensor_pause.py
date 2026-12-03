import unittest
from localization import SensorPause


class SensorPauseTests(unittest.TestCase):
    def test_short_outage_requires_stable_fresh_data(self):
        g = SensorPause()
        self.assertEqual(g.check(0, True, True), 'ready')
        self.assertEqual(g.check(.1, False, False), 'pause')
        self.assertEqual(g.check(.2, True, False), 'pause')
        self.assertEqual(g.check(.3, True, True), 'pause')
        self.assertEqual(g.check(.8, True, True), 'pause')
        self.assertEqual(g.check(1., True, True), 'resumed')
        self.assertEqual(g.check(1.1, True, True), 'ready')

    def test_timeout(self):
        g = SensorPause()
        self.assertEqual(g.check(0, False, False), 'pause')
        self.assertEqual(g.check(5, False, False), 'stop')
        self.assertEqual(g.check(5.1, True, True), 'stop')

    def test_fault_never_resumes(self):
        g = SensorPause()
        self.assertEqual(g.check(0, True, True, True), 'stop')
        self.assertEqual(g.check(.1, False, False), 'pause')
        self.assertEqual(g.check(.2, True, True, True), 'stop')

    def test_recovery_interrupted(self):
        g = SensorPause()
        g.check(0, False, False)
        g.check(.1, True, True)
        g.check(.5, False, False)
        self.assertEqual(g.check(.8, True, True), 'pause')
        self.assertEqual(g.check(1.2, True, True), 'pause')
        self.assertEqual(g.check(1.5, True, True), 'resumed')

    def test_explicit_stop_resets(self):
        g = SensorPause()
        g.check(0, False, False)
        g.reset()
        self.assertEqual(g.check(10, True, True), 'ready')
