"""One-step unit tests. No simulation or GPU required."""

import math
from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "reference")]
from perception import fuse, R


class SpeedFusionTest(unittest.TestCase):
    def setUp(self):
        self.x = np.array([1.0, 2.0, 7.0, math.pi - 0.001, 0.0, 0.0, 0.0, 0.0])
        self.p = np.eye(8) * 0.05
        self.p[3, 2] = self.p[2, 3] = 0.01
        self.sd = math.sqrt(self.p[2, 2] + R)

    def update(self, sigma):
        return fuse(self.x, self.p, self.x[2] + sigma * self.sd)

    def test_inliers_and_taper(self):
        # Independent rank-one formula and chart wrapping.
        for sigma, weight in ((0.0, 1.0), (2.0, 1.0), (-4.0, 0.5), (4.0, 0.5)):
            mean, cov, diag = self.update(sigma)
            self.assertAlmostEqual(diag["weight"], weight)
            self.assertAlmostEqual(diag["nis"], sigma**2)
            self.assertEqual(diag["downweighted"], weight < 1)
            self.assertFalse(diag["rejected"])
            ref = self.x + weight * sigma * self.p[:, 2] / self.sd
            ref[3] = (ref[3] + math.pi) % (2 * math.pi) - math.pi
            np.testing.assert_allclose(mean, ref, atol=1e-13, rtol=0.0)
            rank_one = np.outer(self.p[:, 2], self.p[2, :]) / self.sd**2
            np.testing.assert_allclose(
                cov, self.p - weight * rank_one, atol=1e-13, rtol=0.0
            )
            np.linalg.cholesky(cov)

    def test_rejected_preserves_belief(self):
        for reading in (None, math.nan, math.inf, -1e308, 8.5, -9.0):
            mean, cov, diag = fuse(self.x, self.p, reading)
            self.assertTrue(diag["rejected"])
            self.assertFalse(diag["downweighted"])
            self.assertEqual(diag["weight"], 0.0)
            np.testing.assert_array_equal(mean, self.x)
            np.testing.assert_array_equal(cov, self.p)
            self.assertFalse(np.shares_memory(mean, self.x))
            self.assertFalse(np.shares_memory(cov, self.p))

    def test_variance_matters_and_prior_is_untouched(self):
        before = self.x.copy(), self.p.copy()
        self.assertTrue(fuse(self.x, self.p, 9.0)[2]["rejected"])
        self.assertEqual(fuse(self.x, 20 * self.p, 9.0)[2]["weight"], 1.0)
        self.update(4.0)
        for old, new in zip(before, (self.x, self.p)):
            np.testing.assert_array_equal(old, new)

    def test_near_boundaries(self):
        for sd in (3.0, 5.0):
            a, b = self.update(sd - 1e-7), self.update(sd + 1e-7)
            np.testing.assert_allclose(a[0], b[0], atol=1e-7, rtol=0.0)
            np.testing.assert_allclose(a[1], b[1], atol=1e-12, rtol=0.0)

    def test_bad_inputs(self):
        for x, p, reading in (
            (self.x[:7], self.p, 0.0),
            (self.x, -self.p, 0.0),
            (self.x, self.p, [1, 2]),
        ):
            with self.assertRaises(ValueError):
                fuse(x, p, reading)


if __name__ == "__main__":
    unittest.main()
