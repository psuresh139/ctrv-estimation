"""Algebra checks only. The desktop replays evaluate the controller."""
import sys
from pathlib import Path
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "iteration4"), str(HERE.parent / "reference")]
from yaw6 import protect


class ReversalTest(unittest.TestCase):
    def setUp(self):
        self.x = np.array([0., 0., 11., .1, -.08, -.01, .2, -.007])
        self.p = np.diag(np.square([.5, .5, .7, .03, .038, .055, 1., .013]))
        self.u = np.array([-.5, .033])
        self.prev = np.array([.25, .015])

    def apply(self):
        return protect(self.x, self.p, self.u, self.prev, 12.5, .9)

    def test_bounded_trim_without_mutation(self):
        before = [z.copy() for z in (self.x, self.p, self.u, self.prev)]
        corrected = self.apply()
        self.assertEqual(corrected[0], self.u[0])
        self.assertAlmostEqual(corrected[1], .021)
        for z, old in zip((self.x, self.p, self.u, self.prev), before):
            np.testing.assert_array_equal(z, old)

    def test_mirror_symmetry(self):
        right = self.apply()
        self.x[[3, 4, 5, 7]] *= -1
        self.u[1] *= -1
        self.prev[1] *= -1
        np.testing.assert_array_equal(right * [1., -1.], self.apply())

    def test_no_interference_outside_reversal(self):
        for idx, value in ((7, .001), (7, -.03), (4, -.02), (5, .01), (2, 3.)):
            save = self.x[idx]
            self.x[idx] = value
            np.testing.assert_array_equal(self.apply(), self.u)
            self.x[idx] = save
        self.prev[1] = -.01
        np.testing.assert_array_equal(self.apply(), self.u)

    def test_lower_risk_or_tighter_belief(self):
        self.u[1] = .01
        np.testing.assert_array_equal(self.apply(), self.u)
        self.u[1] = .033
        self.p[4, 4] = .01**2
        np.testing.assert_array_equal(self.apply(), self.u)

    def test_invalid_uncertainty(self):
        self.p[7, 7] = -0.1
        with self.assertRaises(ValueError):
            self.apply()


if __name__ == "__main__":
    unittest.main()
