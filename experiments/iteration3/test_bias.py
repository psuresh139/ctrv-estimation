"""Measurement algebra checks with fixed priors. No trajectories required."""

from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "iteration2"), str(HERE.parent / "reference")]
from bias import Bias, AnchoredBias, fuse_anchor, INITIAL_VAR, DRIFT_VAR


class BiasTest(unittest.TestCase):
    def setUp(self):
        self.x = np.zeros(8)
        self.x[2] = 6
        self.p = np.eye(8) * 0.3
        self.p[0, 2] = self.p[2, 0] = 0.10

    def test_independent_batch_solution(self):
        # Analytical simultaneous two-observation Gaussian posterior.
        h = np.eye(9)[[2, 2]]
        h[1, 8] = 1
        prior = np.eye(9) * INITIAL_VAR
        prior[:8, :8] = self.p
        r = np.diag([0.15**2, 0.2**2])
        gain = np.linalg.solve(h @ prior @ h.T + r, h @ prior).T
        target = np.append(self.x, 0.0) + gain @ np.array([0.08, 0.32])
        cov = prior - gain @ h @ prior
        tracker = AnchoredBias()
        state, p, diag = tracker.update(self.x, self.p, 6.32, 6.08)
        self.assertEqual(diag["weight"], 1)
        np.testing.assert_allclose(state, target[:8], atol=1e-12)
        np.testing.assert_allclose(p, cov[:8, :8], atol=1e-12)
        self.assertAlmostEqual(diag["bias_mps"], target[8])
        self.assertAlmostEqual(diag["bias_var"], cov[8, 8])
        self.assertAlmostEqual(tracker.cross, cov[2, 8])

    def test_no_anchor_equivalence_and_unidentifiability(self):
        a = Bias().update(self.x, self.p, 6.3)
        b = AnchoredBias().update(self.x, self.p, 6.3, None)
        self.assertEqual(a[2], b[2])
        np.testing.assert_array_equal(a[0], b[0])
        np.testing.assert_array_equal(a[1], b[1])
        self.assertLess(a[2]["bias_mps"], 0.10)
        self.assertGreater(a[2]["bias_mps"], 0)
        self.assertGreater(a[2]["bias_var"], 0.06)

    def test_slip_preserves_anchor(self):
        x, p, _ = fuse_anchor(self.x, self.p, 5.9)
        z, q, d = AnchoredBias().update(self.x, self.p, 10.0, 5.9)
        np.testing.assert_allclose(x, z, atol=1e-12)
        np.testing.assert_allclose(p, q, atol=1e-12)
        self.assertTrue(d["rejected"])
        self.assertEqual(d["bias_mps"], 0.0)

    def test_late_negative_step_and_nonfinite(self):
        tracker = AnchoredBias()
        x, p, d = tracker.update(self.x, self.p, 6.0, 6.0)
        self.assertEqual(d["bias_mps"], 0)
        y, q, info = tracker.update(x, p, 5.52, 6.0)
        self.assertLess(info["bias_mps"], -0.05)
        self.assertGreater(y[2], 5.76)
        state, cov, missed = tracker.update(y, q, np.nan)
        self.assertEqual(missed["weight"], 0)
        self.assertAlmostEqual(missed["bias_var"], info["bias_var"] + DRIFT_VAR)
        self.assertEqual(missed["bias_mps"], info["bias_mps"])
        np.testing.assert_array_equal(state, y)
        np.testing.assert_array_equal(cov, q)

    def test_sharp_prior_contraction(self):
        tracker = Bias()
        tracker.update(self.x, self.p, 6.0)
        _, cov, diag = tracker.update(self.x, self.p * 1e-6, 6.0)
        np.linalg.cholesky(cov)
        self.assertLess(tracker.cross**2, diag["bias_var"] * cov[2, 2])

    def test_invalid_measurement_does_not_advance_tracker(self):
        tracker = Bias()
        with self.assertRaises(ValueError):
            tracker.update(self.x, self.p, [7.0])
        self.assertFalse(tracker.started)
        self.assertEqual(tracker.mean, 0)
        self.assertEqual(tracker.var, INITIAL_VAR)


if __name__ == "__main__":
    unittest.main()
