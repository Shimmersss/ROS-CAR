import unittest

import numpy as np

from navigation_bringup.ackermann_smoothing import FootprintGrid, smooth_path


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

    def test_coincident_poses_keep_endpoint_heading(self):
        goal = self.outbound[-1].copy()
        goal[2] += .3
        route = np.vstack((self.outbound, goal))
        path, sections = smooth_path(route, self.grid(), .5, .35)
        np.testing.assert_array_equal(path, route)
        self.assertEqual(sections, [])
