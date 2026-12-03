import unittest
from localization import sensor_sample

class SensorStatusTests(unittest.TestCase):
    def test_reported_ages_are_valid(self):
        for stamps in [(1.11, 1.1), (.953, .804), (-.12, .1)]:
            self.assertEqual(sensor_sample((.0,.0),stamps,True),(True,None))

    def test_delayed_timestamp(self):
        ok,reason=sensor_sample((0.,0.),(1.6,.8),True)
        self.assertFalse(ok)
        self.assertIn('LiDAR: timestamp 1.600s old',reason)

    def test_future_timestamp(self):
        ok,reason=sensor_sample((0.,0.),(.1,-.3),True)
        self.assertFalse(ok)
        self.assertIn('odometry: timestamp 0.300s in future',reason)

    def test_missing_receipt(self):
        self.assertFalse(sensor_sample((0.,None),(.1,.1),True)[0])
        self.assertFalse(sensor_sample((0.,1.5),(.1,.1),True)[0])

    def test_no_ranges(self):
        self.assertFalse(sensor_sample((0.,0.),(.1,.1),False)[0])

    def test_odom_fault(self):
        self.assertEqual(sensor_sample((0.,0.),(.1,.1),True,'fault'),(False,'fault'))

    def test_nonfinite(self):
        self.assertFalse(sensor_sample((0.,0.),(float('nan'),.1),True)[0])
