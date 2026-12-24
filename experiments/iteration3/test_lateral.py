"""Static control checks, no rollout."""
from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "reference")]
from lateral import Lateral


class TestLateral(unittest.TestCase):
    def setUp(self):
        self.x = np.array([0., 0., 7.66, 0., .199, .199, .228, .075])
        self.p = np.diag(np.square([1., 1., .70, .05, .033, .055, 1., .013]))
        self.u = np.array([-2.96, .070])

    def evaluate(self):
        return Lateral().apply(self.x, self.p, self.u, self.u, 8.83, .9)

    def test_established_turn_and_mirror(self):
        for sign in (1., -1.):
            self.x[[4, 5, 7]] *= sign
            self.u[1] *= sign
            out, d = self.evaluate()
            self.assertTrue(d["modified"])
            self.assertGreater(d["predicted_ay"] * sign, 3.)
            self.assertEqual(self.u[1], .070 * sign)
            self.assertEqual(out[0], self.u[0])
            self.assertLess(sign * out[1], .070)
            self.assertGreaterEqual(sign * out[1], .8 * .070)

    def test_low_speed_and_reversal(self):
        self.x[2] = 3.
        self.assertFalse(self.evaluate()[1]["modified"])
        self.x[2] = 10.
        self.u[1] = -.070
        self.assertFalse(self.evaluate()[1]["modified"])

    def test_uncertain_direction_and_finite_checks(self):
        self.p[4, 4] = 1.
        self.assertFalse(self.evaluate()[1]["modified"])
        self.p[4, 4] = np.nan
        with self.assertRaises(ValueError):
            self.evaluate()


if __name__ == "__main__":
    unittest.main()
