"""Algebra checks only. The desktop replays evaluate the controller."""

import sys
from pathlib import Path
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [
    str(HERE),
    str(HERE.parent / "iteration4"),
    str(HERE.parent / "reference"),
]
from yaw6 import protect, braking_reversal


class ReversalTest(unittest.TestCase):
    def setUp(self):
        self.x = np.array([0.0, 0.0, 11.0, 0.1, -0.08, -0.01, 0.2, -0.007])
        self.p = np.diag(np.square([0.5, 0.5, 0.7, 0.03, 0.038, 0.055, 1.0, 0.013]))
        self.u = np.array([-0.5, 0.033])
        self.prev = np.array([0.25, 0.015])

    def apply(self):
        return protect(self.x, self.p, self.u, self.prev, 12.5, 0.9)

    def test_bounded_trim_without_mutation(self):
        before = [z.copy() for z in (self.x, self.p, self.u, self.prev)]
        corrected = self.apply()
        self.assertEqual(corrected[0], self.u[0])
        self.assertAlmostEqual(corrected[1], 0.021)
        for z, old in zip((self.x, self.p, self.u, self.prev), before):
            np.testing.assert_array_equal(z, old)

    def test_mirror_symmetry(self):
        right = self.apply()
        self.x[[3, 4, 5, 7]] *= -1
        self.u[1] *= -1
        self.prev[1] *= -1
        np.testing.assert_array_equal(right * [1.0, -1.0], self.apply())

    def test_no_interference_outside_reversal(self):
        for idx, value in ((7, 0.001), (7, -0.03), (4, -0.02), (5, 0.01), (2, 3.0)):
            save = self.x[idx]
            self.x[idx] = value
            np.testing.assert_array_equal(self.apply(), self.u)
            self.x[idx] = save
        self.prev[1] = -0.01
        np.testing.assert_array_equal(self.apply(), self.u)

    def test_lower_risk_or_tighter_belief(self):
        self.u[1] = 0.01
        np.testing.assert_array_equal(self.apply(), self.u)
        self.u[1] = 0.033
        self.p[4, 4] = 0.01**2
        np.testing.assert_array_equal(self.apply(), self.u)

    def test_uncertain_lateral_sign(self):
        self.prev[1] = 0.010
        self.x[5] = 0.002

        def amended():
            return protect(self.x, self.p, self.u, self.prev, 12.5, 0.9, uncertain=True)

        np.testing.assert_array_equal(self.apply(), self.u)
        self.assertAlmostEqual(amended()[1], 0.021)
        self.x[5] = 0.06
        np.testing.assert_array_equal(amended(), self.u)
        self.prev[1] = -0.01
        self.x[5] = -0.01
        np.testing.assert_array_equal(amended(), self.u)

    def test_braking_reversal(self):
        self.x[6] = -2.0
        self.u[1] = 0.065
        self.prev[1] = -0.01
        for s in (1, -1):
            x = self.x.copy()
            x[[4, 5, 7]] *= s
            cmd = self.u * [1, s]
            prev = self.prev * [1, s]
            np.testing.assert_allclose(
                braking_reversal(x, self.p, cmd, prev), [-0.5, s * 0.033]
            )
            x[6] = 0.0
            np.testing.assert_array_equal(braking_reversal(x, self.p, cmd, prev), cmd)

    def test_invalid_uncertainty(self):
        self.p[7, 7] = -0.1
        with self.assertRaises(ValueError):
            self.apply()


if __name__ == "__main__":
    unittest.main()
