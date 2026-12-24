"""Wiring checks with synthetic arrays. No desktop or simulation required."""

import unittest
import numpy as np
from run3 import Experiment, JOBS, SUPPLEMENT, RECHECK
from check3 import design


class Integration(unittest.TestCase):
    def test_matrix(self):
        for jobs, expected in zip((JOBS, SUPPLEMENT, RECHECK), design()[1:]):
            self.assertEqual(len(jobs), len(expected))
            self.assertEqual(set(jobs), expected)

    def test_fallback(self):
        x = np.zeros(8)
        x[7] = -0.034
        u = np.array([-5.0, -0.335])
        a = Experiment("delayed", "limited")
        self.assertTrue(a.use_anchor)
        np.testing.assert_allclose(a.on_fallback(x, u), [-5.0, -0.054])
        np.testing.assert_array_equal(
            Experiment("delayed", "shield_joint").on_fallback(x, u), u
        )
        np.testing.assert_array_equal(u, [-5.0, -0.335])

    def test_diagnostic_isolation(self):
        x = np.zeros(8)
        x[2] = 6.0
        p = np.eye(8) * 0.04
        for v in ("brake", "position", "robust"):
            exp = Experiment("burst", v)
            for i in range(31):
                state, cov = exp.wheel(x, p, 6.0)
            np.testing.assert_array_equal(state, x)
            np.testing.assert_array_equal(cov, p)
            self.assertAlmostEqual(
                exp.planning_belief(state)[0], 0.4 if v == "position" else 0.0
            )
            self.assertEqual(state[0], 0.0)
            cmd = exp.control(state, cov, np.zeros(2), np.zeros(2), 6.0, 0.9)
            self.assertEqual(cmd[0], -5 if v == "brake" else 0)
            self.assertFalse(exp.brake)


if __name__ == "__main__":
    unittest.main()
