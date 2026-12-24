import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

from navigation_bringup.geometry import ackermann_limit
from navigation_bringup.mppi import YAW_FEEDBACK_RATIO, Preview, arc_room, bounds, obstacles, path_room, yaw_limit
from navigation_bringup.speed_gears import scale


class TestMppi(unittest.TestCase):
    def test_reverse_requires_prefix_and_room(self):
        def limits(length, rear=1., reverse=.30):
            return bounds((0., 0., 0.), [(0., 0.), (-length, 0.)], 3., rear, .2, .114, .5, reverse)

        self.assertEqual(limits(.6), (.1, .3, True))
        self.assertLess(limits(.15)[1], .3)
        self.assertEqual(limits(.6, rear=.05)[1], .08)
        self.assertLess(limits(.6, rear=.2)[1], limits(.6, rear=.5)[1])
        self.assertEqual(limits(.6, reverse=.08)[1], .08)
        self.assertEqual(limits(-2.)[1:], (.08, False))
        self.assertEqual(limits(0.), (0., 0., False))
        # Beside the last point of a segment the car creeps on; zero froze it there for 10 s.
        self.assertEqual(bounds((0., .08, 0.), [(0., 0.)], 3., 1., 0., .3, .5, .3), (.1, .08, False))
        self.assertEqual(bounds(None, [], 1., 1., 0., .114, .5, .3), (0., 0., False))

    def test_speed_keeps_the_guard_stopping_distance(self):
        path = [(.1*i, 0.) for i in range(40)]
        for front in (.4, .6, .9, 1.4, 3.):
            v = bounds((0., 0., 0.), path, front, 1., .5, .30, .5, .3, 1.35)[0]
            if v > .1:
                self.assertLess(v*1.35 + v*v/.6, front)
        self.assertEqual(v, .5)

    def test_grid_orientation_and_unknown(self):
        grid = NS(header=NS(frame_id='odom'), data=[0]*1600,
                  info=NS(width=40, height=40, resolution=.05,
                          origin=NS(position=NS(x=-1., y=-1.), orientation=NS(w=1.))))
        for cost in (-1, 100):
            grid.data[20*40+12] = cost
            around = obstacles(grid, (0., 0., 0.))
            front, rear = (arc_room(around, 0., gear, .2, .14, 0.) for gear in (1, -1))
            self.assertGreater(front, .5)
            self.assertLess(rear, .2)
        grid.header.frame_id = 'map'
        self.assertIsNone(obstacles(grid, (0., 0., 0.)))
        self.assertEqual(arc_room(None, 0., 1, .2, .14, 0.), 0.)

    def test_a_turn_is_not_slowed_by_the_wall_it_turns_away_from(self):
        n, r = 120, .05
        data = np.zeros((n, n), int)
        data[:, 72:74] = 100  # wall across, 0.6 m ahead
        data[:, 70:72] = 99   # its inflated cells are not obstacles of their own
        grid = NS(header=NS(frame_id='odom'), data=data.ravel(), info=NS(width=n, height=n, resolution=r,
                  origin=NS(position=NS(x=-3., y=-3.), orientation=NS(w=1.))))
        pose = 0., 0., math.pi/4
        turning = [(.3*math.sin(math.pi/4+t)-.3*math.sin(math.pi/4), .3*math.cos(math.pi/4)-.3*math.cos(math.pi/4+t))
                   for t in np.arange(0., math.pi/4+.01, .1)]
        turning += [(turning[-1][0], turning[-1][1]+.05*i) for i in range(1, 30)]
        around = obstacles(grid, pose)
        ahead = [(.05*i, .05*i) for i in range(20)]
        self.assertLess(path_room(around, pose, ahead, .2, .14), .55)
        self.assertGreater(path_room(around, pose, turning, .2, .14), 1.4)
        self.assertGreater(arc_room(around, 2., 1, .2, .14, -.07), arc_room(around, 0., 1, .2, .14, -.07)+.2)

    def test_arc_agrees_with_the_guard(self):
        from motion_guard.safety import PathMotion, SafetyConfig, stopping_distance, sweep_hit
        config = SafetyConfig(length_m=.34, width_m=.22, margin_m=.03, reaction_s=1.35, deceleration_mps2=.30)
        rng = np.random.default_rng(3)
        for _ in range(300):
            cell = np.floor(rng.uniform(-1.2, 1.2, 2)/.05)*.05+.025
            bend, gear, v = rng.uniform(-2., 2.), rng.choice([1, -1]), rng.uniform(.1, .5)
            if abs(cell[0]) < .25 and abs(cell[1]) < .2:
                continue
            room = arc_room((cell[None], 3., .05), bend, gear, .2, .14, -.07)
            if stopping_distance(v, config) < min(room, 1.35):
                self.assertFalse(sweep_hit(cell[None], [(gear*v, bend)], config, -.07))

    def test_stale_or_wrong_frame_stops(self):
        preview = Preview.__new__(Preview)
        preview.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000)))
        for frame, stamp in [('odom', 1), ('map', 2), ('odom', 3), ('odom', 0)]:
            preview.path = NS(header=NS(stamp=NS(sec=stamp, nanosec=0), frame_id=frame))
            self.assertEqual(preview.limits(.2, .5, .3), (0., 0., False))

    def test_yaw_overshoot_stays_inside_the_guard_limit(self):
        ceiling = .5
        cap = yaw_limit(dict(max_angular_rps=ceiling))
        for forward in (.10, .18, .50):
            for w in (0., .1, .36, .5, 2.):
                for sign in (1, -1):
                    # The adapter's order: common scale first, then the steering radius.
                    v, out = ackermann_limit(*scale(forward, sign*w, forward, cap), .5, cap)
                    self.assertLessEqual(abs(out)*YAW_FEEDBACK_RATIO, ceiling + 1e-9)
        # The fault of 2026-12-22: 0.18 m/s on a 0.5 m radius. Same radius now, only slower.
        v, out = ackermann_limit(*scale(.18, -.36, .18, cap), .5, cap)
        self.assertAlmostEqual(v/abs(out), .5)
        self.assertGreater(v, .14)
