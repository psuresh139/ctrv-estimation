"""Standalone native API tests. No original Python checkout needed."""

import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from bench import Track, metrics
import lab


class Invariants(unittest.TestCase):
    def test_replay(self):
        t = Track("slalom")
        for case in lab.CASES:
            d = lab.disturbances(len(t.gains[1]), 37, case)
            a = lab.simulate(t.path, t.gains[1], d, "ekf", False, True)
            b = lab.simulate(t.path, t.gains[1], d, "ukf", True, True)
            for k in ("truth", "u", "z"):
                np.testing.assert_array_equal(a[k], b[k])
            for r in (a, b):
                np.testing.assert_array_equal(np.isnan(r["nis"]), r["dof"] == 0)
                np.testing.assert_array_equal(r["dof"], 2 * d[:, 8] + d[:, 9])
                self.assertEqual(metrics(t, r)["missing"], 100 if "10s" in case else 0)

    def test_noise(self):
        # Reconstruct all five columns of the transition noise map. Independent
        # CWNA covariance formulas should hold in any travel direction.
        for heading in (0.0, 1.15, -1.7):
            path = np.array([[0.0, 0.0, 10.0, heading, 0.0, 0.0, 0.0]] * 2)

            def propagate(z):
                return lab.simulate(
                    path, np.zeros((1, 2, 5)), np.array([list(z) + [0] * 5])
                )["truth"][0]

            base = propagate(np.zeros(5))
            l = np.column_stack([propagate(z) - base for z in np.eye(5)])
            q = np.zeros((5, 5))
            d = np.array([np.cos(heading), np.sin(heading)])
            q[:2, :2] = (2e-3 / 3) * (0.1 * np.eye(2) + 0.9 * np.outer(d, d))
            q[2, :2] = q[:2, 2] = 0.01 * d
            q[2, 2] = 0.2
            q[3:, 3:] = 0.05 * np.array([[0.001 / 3, 0.005], [0.005, 0.1]])
            np.testing.assert_allclose(l @ l.T, q, atol=1e-14, rtol=0)

    def test_projection(self):
        for name in ("cota", "slalom"):
            t = Track(name)
            xy = np.random.default_rng(0).uniform(-300, 300, (100, 2))
            cross, progress = t.project(xy)
            for pt, d, s in zip(xy, cross, progress):
                offset = pt - t.xy[:-1]
                f = np.clip(np.sum(offset * t.vectors, axis=1) / t.lengths**2, 0, 1)
                residual = np.linalg.norm(offset - f[:, None] * t.vectors, axis=1)
                j = residual.argmin()
                self.assertAlmostEqual(residual[j], d)
                self.assertAlmostEqual((t.arc[j] + f[j] * t.lengths[j]) / t.arc[-1], s)

    def test_invalid(self):
        t = Track("cota")
        with self.assertRaises(RuntimeError):
            lab.design(t.path, -1)
        with self.assertRaises(ValueError):
            lab.simulate(t.path, t.gains[1], np.zeros((1, 10)))
        with self.assertRaises(ValueError):
            lab.design(t.path * np.nan)


if __name__ == "__main__":
    unittest.main()
