import math
from types import SimpleNamespace as NS
import unittest
from lidar_diagnostic import near_points, summarize

class NearDiagnosticTests(unittest.TestCase):
    def test_valid_and_invalid_beams(self):
        scan=NS(angle_min=0.,angle_increment=math.pi/4,range_min=.1,range_max=3.,ranges=[.2,.2,float('nan'),.05,2.])
        transform=NS(translation=NS(x=0.,y=0.,z=0.),rotation=NS(x=0.,y=0.,z=0.,w=1.))
        points=list(near_points(scan,transform,.4))
        self.assertEqual(len(points),2)
        self.assertAlmostEqual(points[1][-1],45.)
        self.assertGreater(points[1][3],0)
    def test_tf_and_unique_scans(self):
        scan=NS(angle_min=0.,angle_increment=1.,range_min=.1,range_max=3.,ranges=[.2])
        transform=NS(translation=NS(x=.05,y=0.,z=0.),rotation=NS(x=0.,y=0.,z=math.sqrt(.5),w=math.sqrt(.5)))
        p=list(near_points(scan,transform,.4))[0]
        self.assertAlmostEqual(p[2],.05)
        self.assertAlmostEqual(p[3],.2)
        stats=summarize([(1,*p),(1,*p),(2,*p)])
        self.assertEqual(stats[0][1],2)
        self.assertEqual(stats[0][0],75)
