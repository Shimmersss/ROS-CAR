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


class FirstClearMatch(unittest.TestCase):
    def test_retries_only_rejections_on_fresh_inputs(self):
        from navigation_bringup.global_match import first_clear_match
        seen, outcomes = [], [ValueError('ambiguous_global_match'), ValueError('weak_global_match'), (1., 2.)]

        def solve(data):
            out = outcomes[data]
            if isinstance(out, Exception):
                raise out
            return out
        data, result = first_clear_match(lambda i: seen.append(i) or i, solve, 6)
        self.assertEqual((data, result, seen), (2, (1., 2.), [0, 1, 2]))

    def test_other_errors_and_last_rejection_propagate(self):
        from navigation_bringup.global_match import first_clear_match

        def broken(_):
            raise ValueError('unsupported_pcd')
        with self.assertRaisesRegex(ValueError, 'unsupported_pcd'):
            first_clear_match(lambda i: i, broken, 6)
        calls = []

        def ambiguous(i):
            calls.append(i)
            raise ValueError('ambiguous_global_match')
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            first_clear_match(lambda i: i, ambiguous, 3)
        self.assertEqual(calls, [0, 1, 2])

        def stop(i):
            if i:
                raise RuntimeError('localization_inputs_missing')
            return i
        with self.assertRaisesRegex(RuntimeError, 'inputs_missing'):
            first_clear_match(stop, ambiguous, 6)
