"""Analytic inputs and study design checks only."""

import unittest
import numpy as np
from run5 import Rejoin, SUITES, crossing
from guidance import Guidance
from check5 import CASES


class GuidanceTest(unittest.TestCase):
    def setUp(self):
        self.x = np.zeros(8)
        self.x[2] = 4.0
        self.p = np.eye(8) * 0.04
        self.u = np.array([0.5, 0.0])
        self.alignment = dict(predicted_m=3.0, sigma_m=0.3)

    def test_inactive_and_deadband(self):
        g = Guidance()
        for age, err in [(None, 4.0), (0, 0.4), (70, 4.0)]:
            a = dict(predicted_m=err, sigma_m=0.3)
            np.testing.assert_array_equal(
                g.apply(self.x, self.p, self.u, a, age), self.u
            )

    def test_symmetry_rate_and_decay(self):
        for sign in (-1.0, 1.0):
            g = Guidance()
            a = dict(predicted_m=sign * 3.0, sigma_m=0.3)
            applied = np.array(
                [g.apply(self.x, self.p, self.u, a, i) for i in range(78)]
            )
            self.assertAlmostEqual(applied[0, 1], -sign * 0.012)
            self.assertAlmostEqual(applied[30, 1], -sign * 0.085)
            np.testing.assert_array_equal(applied[73:, 1], 0.0)
            np.testing.assert_array_equal(applied[:, 0], 0.5)
            self.assertLessEqual(np.max(abs(np.diff(applied[:, 1]))), 0.012 + 1e-12)

    def test_no_headroom(self):
        self.x[2] = 12.0
        self.u[1] = -0.06
        np.testing.assert_array_equal(
            Guidance().apply(self.x, self.p, self.u, self.alignment, 0), self.u
        )

    def test_crossing(self):
        for s in (-1, 1):
            self.x[2], self.x[4], self.x[7] = 10.0, -0.15 * s, -0.03 * s
            self.u[1] = 0.04 * s
            np.testing.assert_allclose(
                crossing(self.x, self.p, self.u), [0.5, 0.01 * s]
            )
            self.x[4] *= -1.0
            np.testing.assert_array_equal(crossing(self.x, self.p, self.u), self.u)
            self.x[4] *= -1.0
            self.x[2] = 4.0
            np.testing.assert_array_equal(crossing(self.x, self.p, self.u), self.u)

    def test_guard_only_after_acceptance(self):
        trial = Rejoin("burst", "guard")
        arc = np.arange(100.0)
        states = np.zeros((len(arc), 8))
        states[:, 0] = arc
        path = dict(arc=arc, states=states, curvature=0 * arc)
        self.x[2] = 10.0

        def limit(cap=14.0, accepted=False, lost=False):
            return trial.govern_belief(path, 0, self.x, self.p, cap, accepted, lost)

        self.assertEqual(limit(), 14.0)
        self.assertEqual(limit(lost=True), 14.0)
        self.assertEqual(limit(accepted=True), 12.5)
        self.assertEqual(limit(8.0), 8.0)
        self.assertEqual(limit(), 12.5)
        self.assertEqual(limit(lost=True), 14.0)
        self.assertEqual(limit(), 14.0)

    def test_validation_is_separate(self):
        cases = SUITES["validation"]
        used = {
            job[1]
            for suite, jobs in SUITES.items()
            if suite != "validation"
            for job in jobs
        }
        self.assertTrue(used.isdisjoint({job[1] for job in cases}))
        self.assertEqual(len(set(cases)), 16)
        for seed in (6000, 6001):
            for v in ("stack", "guard"):
                jobs = [(c, f) for c, s, f, arm in cases if s == seed and v == arm]
                self.assertEqual(
                    {f for c, f in jobs}, {"clean", "burst", "negative", "delayed"}
                )
                self.assertEqual(sum(c == "early" for c, f in jobs), 2)
        self.assertEqual({(*c, "guard") for c in CASES}, set(SUITES["guard"]))

    def test_matching(self):
        self.assertEqual(
            set(SUITES["reference"]),
            {(*c, v) for c in CASES for v in ("baseline", "stack")},
        )
        self.assertEqual(set(SUITES["fresh"]), {(*c, "half") for c in CASES})
        for v in ("release", "guide", "medium", "half", "guard"):
            r = Rejoin("burst", v)
            self.assertTrue(r.adapt and r.limited and r.use_anchor)
            self.assertIsNotNone(r.yaw)
            self.assertIsNotNone(r.lateral)


if __name__ == "__main__":
    unittest.main()
