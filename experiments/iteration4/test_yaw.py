"""Algebraic yaw screen tests without simulation."""
from pathlib import Path
import math
import sys
import unittest
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "reference")]
from yaw import Yaw, yaw_gain, DT


class YawTests(unittest.TestCase):
    def setUp(self):
        self.x = np.array([0., 0., 9.837, 0., -.0437, -.0074, 1.626, .0069])
        self.p = np.diag(np.square([1., 1., .583, .04, .0362, .0559, .883, .0126]))
        self.u = np.array([2.889, .0455])
        self.prev = np.array([2.868, .0443])

    def check_input(self):
        return Yaw().apply(self.x, self.p, self.u, self.prev, 11., .9)

    def test_reversal_and_mirror(self):
        for s in (1., -1.):
            self.x[[4, 5, 7]] *= s
            self.u[1] *= s
            self.prev[1] *= s
            out, d = self.check_input()
            self.assertTrue(d["modified"])
            self.assertGreater(d["risk"], 1.5)
            self.assertEqual(self.u[1], .0455 * s)
            self.assertEqual(out[0], self.u[0])
            self.assertGreaterEqual(out[1] * s, self.x[7] * s)
            self.assertLessEqual(abs(out[1] - self.u[1]), .020000001)

    def test_gate_and_low_speed(self):
        self.x[2] = 2.
        self.assertFalse(self.check_input()[1]["modified"])
        self.x[2] = 10.
        self.x[4] *= -1
        self.assertFalse(self.check_input()[1]["modified"])
        self.x[4] *= -1
        self.u[1] = .001
        self.assertFalse(self.check_input()[1]["modified"])

    def test_equal_decay_rates(self):
        self.assertAlmostEqual(yaw_gain(7., 38., 7.), 38. * 7. * DT * math.exp(-7. * DT))
        self.assertAlmostEqual(yaw_gain(7. + 1e-11, 38., 7.), yaw_gain(7., 38., 7.))

    def test_invalid(self):
        self.p[2, 2] = np.nan
        with self.assertRaises(ValueError):
            self.check_input()


if __name__ == "__main__":
    unittest.main()
