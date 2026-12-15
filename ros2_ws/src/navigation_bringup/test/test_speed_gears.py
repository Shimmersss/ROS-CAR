import math
import unittest

from navigation_bringup.speed_gears import DEFAULT_GEAR, SPEEDS, requested_gear, scale


class TestGears(unittest.TestCase):
    def test_gear_identity_and_age(self):
        self.assertEqual(SPEEDS[DEFAULT_GEAR], .3)
        now = 1_000_000_000
        req = dict(epoch=8, stamp_ns=now)
        self.assertEqual(requested_gear(req, 8, now, 0, 1), 2)
        for bad in (None, {}, [], dict(req, epoch=9), dict(req, epoch=True),
                    dict(req, stamp_ns=now+1), dict(req, stamp_ns=now-300000001)):
            self.assertIsNone(requested_gear(bad, 8, now, 0, 1))
        self.assertIsNone(requested_gear(req, 8, now, now, 1))
        self.assertIsNone(requested_gear(req, None, now, 0, 1))

    def test_limits_never_increase_request(self):
        for cap in SPEEDS:
            for v in (.0, .05, -.08, .1, .25, .5):
                a, b = scale(v, 2*v, cap, .35)
                self.assertLessEqual(abs(a), min(cap, abs(v))+1e-12)
                self.assertAlmostEqual(b, 2*a)
                self.assertLessEqual(abs(b), .35+1e-12)
        with self.assertRaises(ValueError):
            scale(math.nan, 0., .3, .35)
