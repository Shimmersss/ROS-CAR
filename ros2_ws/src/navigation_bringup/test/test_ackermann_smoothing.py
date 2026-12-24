import math
import unittest

import numpy as np

from navigation_bringup.ackermann_smoothing import FootprintGrid, relax_end, smooth_path


class AckermannSmoothingTest(unittest.TestCase):
    def setUp(self):
        x = np.linspace(0., 1.6, 33)
        y = (.14 + .015*np.sin(10.*np.pi*x/1.6))*np.sin(np.pi*x/1.6)
        headings = np.arctan2(np.gradient(y), np.gradient(x))
        self.outbound = np.column_stack((x, y, headings))
        self.cells = np.zeros((160, 160), dtype=np.int8)

    def grid(self):
        return FootprintGrid(self.cells, (-4., -4.), .05, .6, .6, False)

    def test_fixed_direction_sections_preserve_pose_at_switch_and_goal(self):
        route = np.vstack((self.outbound, self.outbound[-2::-1]))
        path, sections = smooth_path(route, self.grid(), .5, .35)
        self.assertEqual([section['gear'] for section in sections], [1, -1])
        self.assertTrue(all(section['max_curvature_per_m'] <= 2. for section in sections))
        np.testing.assert_array_equal(path[[0, -1]], route[[0, -1]])
        self.assertTrue(np.any(np.all(path == self.outbound[-1], axis=1)))

    def test_unknown_and_occupied_cells_keep_original_route(self):
        for value in (-1, 100):
            with self.subTest(value=value):
                self.cells[76:85, 94:98] = value
                path, sections = smooth_path(self.outbound, self.grid(), .5, .35)
                np.testing.assert_array_equal(path, self.outbound)
                self.assertEqual(sections, [])

    def bent_end(self, before=()):
        """1.5 m straight, then a full-lock left turn of 60 degrees into the goal heading."""
        poses = [*before, *((.08*i, 0., 0.) for i in range(20))]
        for a in np.arange(.16, 1.05, .16):
            poses.append((1.52+.5*math.sin(a), .5-.5*math.cos(a), a))
        return np.array(poses)

    def test_goal_is_reached_without_turning_to_its_heading(self):
        route = self.bent_end()
        grid = FootprintGrid(self.cells, (-4., -4.), .05, .22, .16, False)
        path = relax_end(route, grid, .5)
        np.testing.assert_array_equal(path[-1, :2], route[-1, :2])
        d = np.diff(path[:, :2], axis=0)
        step = np.hypot(*d.T)
        self.assertLess(step.max(), .1)
        self.assertLess(np.max(np.abs(np.diff(path[:, 2]))/step), 1/(1.6*.5)+.05)
        np.testing.assert_allclose(np.arctan2(d[:, 1], d[:, 0]), (path[1:, 2]+path[:-1, 2])/2, atol=.05)
        straight = self.bent_end()[:20]
        self.assertIs(relax_end(straight, grid, .5), straight)

    def test_goal_turn_stays_where_it_is_needed(self):
        route = self.bent_end()
        # A wall on the shortcut: keep the planner's way around it.
        self.cells[78:86, 99:103] = 100
        grid = FootprintGrid(self.cells, (-4., -4.), .05, .22, .16, False)
        self.assertIs(relax_end(route, grid, .5), route)
        # Never reach back over a direction change or touch a reverse end.
        self.cells[:] = 0
        grid = FootprintGrid(self.cells, (-4., -4.), .05, .22, .16, False)
        short = np.vstack(([(1.8-.08*i, 0., 0.) for i in range(5)], self.bent_end()[19:]))
        np.testing.assert_array_equal(relax_end(short, grid, .5)[:5], short[:5])
        backwards = route.copy()
        backwards[:, 2] += math.pi
        self.assertIs(relax_end(backwards, grid, .5), backwards)

    def test_coincident_poses_keep_endpoint_heading(self):
        goal = self.outbound[-1].copy()
        goal[2] += .3
        route = np.vstack((self.outbound, goal))
        path, sections = smooth_path(route, self.grid(), .5, .35)
        np.testing.assert_array_equal(path, route)
        self.assertEqual(sections, [])
