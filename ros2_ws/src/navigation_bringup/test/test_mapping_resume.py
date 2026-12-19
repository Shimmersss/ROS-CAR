import unittest
from unittest.mock import patch

import numpy as np

from navigation_bringup.mapping_resume import Prior, checkpoint


class ResumeTest(unittest.TestCase):
    def test_nonzero_center_rotation_and_conservative_union(self):
        points = np.array([[2., 3., 1.], [2., 4., 1.]])
        original = points.copy()
        old = np.array([[0, 100], [100, -1]], dtype=np.int8)
        with patch('navigation_bringup.mapping_resume.match', return_value=(2., 3., np.pi/2, .9, .2)):
            prior = Prior((points, old == 0, np.array([2., 3.]), .05), old, points, [1., 2.])
        np.testing.assert_allclose(prior.points, [[1, 2, 1], [2, 2, 1]])
        live = np.array([[0, -1], [-1, 100]], dtype=np.int8)
        merged, origin = prior.union(live, np.array([1., 1.9]), .05)
        i, j = np.rint(([1., 1.9]-origin)/.05).astype(int)
        np.testing.assert_array_equal(merged[j:j+2, i:i+2], [[100, -1], [0, 100]])
        np.testing.assert_array_equal(original, points)
        with self.assertRaisesRegex(ValueError, 'incompatible'):
            prior.union(live, np.zeros(2), .1)
        with self.assertRaisesRegex(ValueError, 'too_large'):
            prior.union(live, np.full(2, 1e5), .05)

    def test_path_validation(self):
        for name in ('../secret', '/tmp/map', 'name.yaml', 'a/../../b', ''):
            with self.assertRaisesRegex(ValueError, 'invalid_map_name'):
                checkpoint('.', name)
