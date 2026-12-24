"""Static gate and decision tests with stubbed plant responses."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "reference")]
from lateral2 import Shield


class ShieldTest(unittest.TestCase):
    def setUp(self):
        self.x = np.array([0., 0., 8., 0., .21, .2, .2, .08])
        self.p = np.diag(np.square([1., 1., .7, .05, .033, .055, 1., .013]))
        self.u = np.array([-2., .08])

    def check_action(self):
        return Shield().apply(self.x, self.p, self.u, self.u, 9., .9)

    @patch("lateral2.step_vehicle")
    def test_prefilter(self, step):
        self.x[2] = 5.
        self.assertFalse(self.check_action()[1]["evaluated"])
        self.x[2] = 9.
        self.u[1] *= -1
        self.assertFalse(self.check_action()[1]["evaluated"])
        step.assert_not_called()

    @patch("lateral2.step_vehicle")
    def test_smallest_feasible_trim(self, step):
        for s in (1., -1.):
            self.x[[4, 5, 7]] *= s
            self.u[1] *= s
            ay = np.vstack([np.linspace(3.1, 2.5, 13), np.linspace(3.28, 2.68, 13)])
            step.return_value = None, dict(actual_lateral_acceleration=s * ay)
            out, info = self.check_action()
            self.assertAlmostEqual(info["predicted_ay"], s * 3.28)
            self.assertAlmostEqual(out[1], s * (.08 - .0225))
            self.assertEqual(out[0], self.u[0])
            self.assertTrue(info["modified"])

    @patch("lateral2.step_vehicle")
    def test_no_change_if_safe_or_no_gain(self, step):
        for ay in (2.98, 3.1):
            step.return_value = None, dict(actual_lateral_acceleration=np.full((2, 13), ay))
            np.testing.assert_array_equal(self.check_action()[0], self.u)


if __name__ == "__main__":
    unittest.main()
