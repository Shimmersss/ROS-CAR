import math
import unittest

import numpy as np

from navigation_bringup.global_match import match, rotation


class GlobalMatch(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(739)
        self.scan = rng.uniform([-4., -3., .3], [4., 3., 2.4], size=(650, 3))
        self.phi = math.radians(117.)
        self.cloud = self.scan.copy()
        self.cloud[:, :2] = self.scan[:, :2] @ rotation(self.phi) + [6., 7.]
        self.world = self.cloud, np.ones((300, 600), bool), np.zeros(2), .05

    def test_translated_and_rotated_without_seed(self):
        x, y, a, _, _ = match(self.world, self.scan)
        self.assertLess(math.hypot(x-6., y-7.), .1)
        self.assertLess(abs(a-self.phi), .02)

    def test_ambiguous_and_weak_inputs(self):
        duplicate = np.vstack([self.cloud, self.cloud + [16., 0., 0.]])
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            match((duplicate, *self.world[1:]), self.scan)
        with self.assertRaisesRegex(ValueError, 'insufficient'):
            match(self.world, self.scan[:20])
        with self.assertRaisesRegex(ValueError, 'weak'):
            match((self.cloud, np.zeros_like(self.world[1]), *self.world[2:]), self.scan)
