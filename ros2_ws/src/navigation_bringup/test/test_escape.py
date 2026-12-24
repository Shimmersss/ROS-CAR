"""Backing off an obstacle the planner's footprint touches: geometry only, no ROS."""
import math
import unittest

import numpy as np

from navigation_bringup import escape

HX, HY, CELL = .2357, .1757, .05


def grid(blocked, size=80):
    """4 x 4 m map centred on the origin; blocked(x, y) gives the lethal cells."""
    data = np.zeros((size, size), np.int8)
    for r in range(size):
        for c in range(size):
            if blocked(-2+(c+.5)*CELL, -2+(r+.5)*CELL):
                data[r, c] = 100
    return data.ravel()


def points(blocked, pose=(0., 0., 0.)):
    return escape.blocked_points(grid(blocked), 80, 80, CELL, -2., -2., pose)


class Escape(unittest.TestCase):
    def plan(self, pts):
        return escape.plan(pts, HX, HY, CELL, .5)

    def test_open_floor_needs_nothing(self):
        pts = points(lambda x, y: x > 1.)
        self.assertFalse(escape.touching(pts, HX, HY, CELL))
        self.assertFalse(escape.touching(np.empty((0, 2)), HX, HY, CELL))

    def test_wall_ahead_backs_straight_off(self):
        pts = points(lambda x, y: x > .2)
        self.assertTrue(escape.touching(pts, HX, HY, CELL))
        sign, curvature, distance = self.plan(pts)
        self.assertEqual((sign, curvature), (-1, 0.))
        self.assertLessEqual(distance, .15)

    def test_wall_behind_goes_forward(self):
        self.assertEqual(self.plan(points(lambda x, y: x < -.2))[:2], (1, 0.))

    def test_slanted_corner_as_recorded(self):
        # 2026-12-23 18:21: the front left corner touched the wall, a person stood on the right.
        pose = (0., 0., .45)
        wall = points(lambda x, y: y > .24, pose)
        self.assertTrue(escape.touching(wall, HX, HY, CELL))
        way = self.plan(wall)
        self.assertEqual(way[0], -1)
        end = escape.moved(wall, way[0]*way[2], way[1], 0.)
        self.assertFalse(escape.touching(end, HX, HY, CELL))

    def test_no_gap_between_stuck_and_free(self):
        # Simulated 2026-12-23: 4.6 cm from the wall no path was found and no back-off started.
        for gap in (.01, .03, .046, .06):
            pts = np.array([(HX+gap, 0.)])
            self.assertTrue(escape.touching(pts, HX, HY, CELL), gap)
            sign, curvature, distance = self.plan(pts)
            self.assertFalse(escape.touching(escape.moved(pts, sign*distance, curvature, 0.), HX, HY, CELL), gap)

    def test_never_presses_on_anything_else(self):
        # Boxed in front and rear: no way out, stay put.
        self.assertIsNone(self.plan(points(lambda x, y: abs(x) > .2)))
        # Unknown floor is not free floor.
        data = grid(lambda x, y: x > .2)
        data[(np.arange(6400) % 80) < 35] = -1
        self.assertIsNone(self.plan(escape.blocked_points(data, 80, 80, CELL, -2., -2., (0., 0., 0.))))

    def test_map_edge(self):
        pts = escape.blocked_points(grid(lambda x, y: False), 80, 80, CELL, -2., -2., (5., 5., 0.))
        self.assertEqual(len(pts), 0)

    def test_arc_turns_about_the_rear_axle(self):
        p = escape.moved(np.array([[-.1, 0.]]), math.pi/2*.5, 2., -.1)[0]
        np.testing.assert_allclose(p, [-.6, .5], atol=1e-9)


if __name__ == '__main__':
    unittest.main()
