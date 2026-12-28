"""Standalone native API tests. No original Python checkout needed."""

import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from bench import Track, metrics
import lab
import plan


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

    def test_limited_replay(self):
        t = Track("slalom_reserve")
        n = len(t.gains[1])
        for case in lab.CASES:
            d = lab.disturbances(n, 37, case, odometry=True)
            np.testing.assert_array_equal(d[:, :10], lab.disturbances(n, 37, case))
            a = lab.simulate(t.path, t.gains[1], d, "ekf", 2, True, limited=True)
            b = lab.simulate(t.path, t.gains[1], d, "ukf", 1, True, limited=True)
            for k in ("truth", "u", "z"):
                np.testing.assert_array_equal(a[k], b[k])
            self.assertFalse(np.isnan(a["z"][:, 3:]).any())
            np.testing.assert_array_equal(a["dof"], 2 * d[:, 8] + d[:, 9])

    def test_recorded_inputs(self):
        # Replaying a trace's commands and observations gives the same estimates.
        for name, odometry in (("slalom", False), ("slalom_reserve", True)):
            t = Track(name)
            for case in lab.CASES:
                d = lab.disturbances(len(t.gains[1]), 37, case, odometry)
                for method, gate in (("ekf", 1), ("ukf", 2)):
                    a = lab.simulate(
                        t.path, t.gains[1], d, method, gate, limited=odometry
                    )
                    b = lab.estimate(t.path[0, :5], a["u"], a["z"], method, gate)
                    for k in b:
                        np.testing.assert_array_equal(a[k], b[k])

    def test_plan(self):
        path = lab.route("slalom_reserve")
        np.testing.assert_allclose(path, plan.plan(), atol=1e-9, rtol=0)
        used = abs(path[:, 4]) + plan.RESERVE
        self.assertLessEqual(used.max(), 0.6 + 1e-3)
        self.assertLessEqual((path[:, 2] * used).max(), 3 + 1e-2)
        waypoints = np.linalg.norm(path[:, None, :2] - plan.WAYPOINTS, axis=2)
        self.assertLess(waypoints.min(axis=0).max(), path[:, 2].max() * 0.1)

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
        for name in ("slalom",):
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
        t = Track("slalom")
        with self.assertRaises(RuntimeError):
            lab.design(t.path, -1)
        with self.assertRaises(ValueError):
            lab.simulate(t.path, t.gains[1], np.zeros((1, 10)))
        with self.assertRaises(ValueError):
            lab.design(t.path * np.nan)
        with self.assertRaises(ValueError):
            lab.estimate(t.path[0, :5], np.zeros((1, 2)), np.zeros((1, 3)))
        half = np.array([[0, np.nan, 0, 0, 0.0]])
        with self.assertRaises(ValueError):
            lab.estimate(t.path[0, :5], np.zeros((1, 2)), half)


if __name__ == "__main__":
    unittest.main()
