import math
import unittest
from navigation_bringup.geometry import standoff

class Goals(unittest.TestCase):
    def test_standoff(self):
        self.assertEqual(standoff((0,0),(3,0),1),(2,0,0))
        x,y,yaw=standoff((1,1),(1,4),1)
        self.assertAlmostEqual(x,1);self.assertAlmostEqual(y,3);self.assertAlmostEqual(yaw,math.pi/2)
    def test_close_person_hold(self):
        self.assertIsNone(standoff((0,0),(0,0),1))
        self.assertIsNone(standoff((0,0),(.9,0),1))
    def test_invalid(self):
        for person,distance in [((float('nan'),1),1),((1,1),0),((1,1),-1)]:
            with self.assertRaises(ValueError):standoff((0,0),person,distance)


from navigation_bringup.geometry import ackermann_limit, goal_xy_yaw


class Ackermann(unittest.TestCase):
    def test_curvature_and_rate_limits(self):
        self.assertEqual(ackermann_limit(.2,.3,.4,.5),(.2,.3))
        v,w=ackermann_limit(.2,1.,.4,.5);self.assertAlmostEqual(w,.5)
        v,w=ackermann_limit(.1,-1.,.4,.5);self.assertAlmostEqual(w,-.25)
        v,w=ackermann_limit(.4,2.,.4,.5);self.assertAlmostEqual(w,.5)  # rate cap below curvature cap
    def test_no_rotation_in_place(self):
        self.assertEqual(ackermann_limit(0.,.5,.4,.5),(0.,0.))
        self.assertEqual(ackermann_limit(1e-4,.5,.4,.5),(0.,0.))
    def test_disabled_curvature_keeps_rate_cap(self):
        self.assertEqual(ackermann_limit(0.,.3,0.,.5),(0.,.3))
        self.assertEqual(ackermann_limit(0.,.9,0.,.5),(0.,.5))
    def test_invalid(self):
        for args in [(float('nan'),0,.4,.5),(0,0,.4,0),(0,float('inf'),.4,.5)]:
            with self.assertRaises(ValueError):ackermann_limit(*args)


class Goal(unittest.TestCase):
    def test_valid(self):
        x,y,yaw=goal_xy_yaw('map',(1,2,0),(0,0,math.sin(.5),math.cos(.5)),'map')
        self.assertEqual((x,y),(1,2));self.assertAlmostEqual(yaw,1.)
    def test_rejects(self):
        cases=[('odom',(0,0,0),(0,0,0,1)),('map',(float('nan'),0,0),(0,0,0,1)),
               ('map',(0,0,0),(0,0,0,2)),('map',(0,0,0),(.7071,0,0,.7071)),('map',(5e3,0,0),(0,0,0,1))]
        for frame,p,q in cases:
            with self.assertRaises(ValueError):goal_xy_yaw(frame,p,q,'map')
