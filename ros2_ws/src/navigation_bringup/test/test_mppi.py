import unittest
from types import SimpleNamespace as NS

from navigation_bringup.mppi import Preview, bounds, clearance


class TestMppi(unittest.TestCase):
    def test_reverse_requires_prefix_and_room(self):
        def limits(length, rear=1., reverse=.30):
            return bounds((0., 0., 0.), [(0., 0.), (-length, 0.)], 3., rear, .2, .114, .5, reverse)

        self.assertEqual(limits(.6), (.1, .3, True))
        self.assertLess(limits(.15)[1], .3)
        self.assertEqual(limits(.6, rear=.2)[1], .08)
        self.assertEqual(limits(.6, reverse=.08)[1], .08)
        self.assertEqual(limits(-2.)[1:], (.08, False))
        self.assertEqual(limits(0.), (0., 0., False))
        self.assertEqual(bounds(None, [], 1., 1., 0., .114, .5, .3), (0., 0., False))

    def test_grid_orientation_and_unknown(self):
        grid = NS(header=NS(frame_id='odom'), data=[0]*1600,
                  info=NS(width=40, height=40, resolution=.05,
                          origin=NS(position=NS(x=-1., y=-1.), orientation=NS(w=1.))))
        for cost in (-1, 100):
            grid.data[20*40+12] = cost
            front, rear = clearance(grid, (0., 0., 0.), .2, .14)
            self.assertGreater(front, .5)
            self.assertLess(rear, .2)
        grid.header.frame_id = 'map'
        self.assertEqual(clearance(grid, (0., 0., 0.), .2, .14), (0., 0.))

    def test_stale_or_wrong_frame_stops(self):
        preview = Preview.__new__(Preview)
        preview.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000)))
        for frame, stamp in [('odom', 1), ('map', 2), ('odom', 3), ('odom', 0)]:
            preview.path = NS(header=NS(stamp=NS(sec=stamp, nanosec=0), frame_id=frame))
            self.assertEqual(preview.limits(.2, .5, .3), (0., 0., False))
