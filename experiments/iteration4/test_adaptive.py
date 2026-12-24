"""Algebra and fixed measurement sequences only, without vehicle simulation."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), *(str(HERE.parent / k) for k in
                            ("iteration2", "iteration3", "reference"))]
from adaptive import Adaptive, THRESHOLD
from perception import fuse


class SwitchTest(unittest.TestCase):
    def setUp(self):
        self.x = np.array([0., 0., 5., 0., 0., 0., 0., 0.])
        self.p = .04 * np.eye(8)

    def test_exact_baseline_without_sustained_contrast(self):
        tracker = Adaptive()
        for z, a in ((5., 5.), (5.3, None), (9., 5.), (5., math.nan),
                     (5., 7.), (5., None), (4.9, 5.), (5.2, 5.)):
            state, cov, info = tracker.update(self.x, self.p, z, a)
            u, q, diag = fuse(self.x, self.p, z)
            np.testing.assert_array_equal(u, state)
            np.testing.assert_array_equal(q, cov)
            self.assertFalse(info["active"])
            self.assertTrue(math.isfinite(info["evidence"]))
            for k in diag:
                self.assertEqual(diag[k], info[k])
        self.assertEqual(len(tracker.pairs), 3)

    def test_lone_large_contrast_cannot_trigger(self):
        tracker = Adaptive()
        for anchor in [5., 5., 3.9, 5., 5.]:
            _, _, diag = tracker.update(self.x, self.p, 5., anchor)
            self.assertFalse(diag["active"])

    def test_delayed_and_phase_shifted_pairs(self):
        for sign in (-1, 1):
            tracker = Adaptive()
            self.x[3] = math.pi / 2
            for i in range(58):
                anchor = None
                if i % 10 == 7:
                    anchor = 5. if i < 27 else 5. - sign * .4
                state, cov, diag = tracker.update(self.x, self.p, 5., anchor)
                self.assertEqual(diag["active"], i == 57)
            self.assertGreaterEqual(diag["evidence"], THRESHOLD)
            var = 1. / (1. / .09 + 4 / .0625)
            mean = sign * var * 4 * .4 / .0625
            self.assertAlmostEqual(diag["bias_mps"], mean)
            self.assertAlmostEqual(diag["bias_var"], var)
            self.assertAlmostEqual(state[0], 0.)
            self.assertAlmostEqual(state[1], -3 * mean)
            self.assertAlmostEqual(state[2], 5. - mean)
            self.assertAlmostEqual(cov[1, 2], 3 * var)
            np.linalg.cholesky(cov)
            after, q, d = tracker.update(state, cov, 9.)
            self.assertTrue(d["active"] and d["rejected"])
            np.testing.assert_array_equal(state, after)
            np.testing.assert_array_equal(cov, q)
            self.assertEqual(d["evidence"], diag["evidence"])

    def test_pair_window_is_bounded(self):
        tracker = Adaptive()
        for _ in range(12):
            _, _, diag = tracker.update(self.x, self.p, 5., 5.)
        self.assertEqual(len(tracker.pairs), 10)
        self.assertEqual(diag["evidence"], 0.)


if __name__ == "__main__":
    unittest.main()
