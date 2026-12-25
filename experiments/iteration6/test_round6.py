import unittest
import numpy as np
from run6 import Candidate, SUITES, FRESH
from check6 import FRESH as CASES
from drive import assist
from slowdown import smooth


class RecoveryTests(unittest.TestCase):
    def test_design(self):
        self.assertEqual(set(FRESH), set(CASES))
        self.assertEqual(len(CASES), 16)
        self.assertEqual(set(SUITES["reference"]), {(*k, "center") for k in CASES})
        self.assertEqual(set(SUITES["fresh"]), {(*k, "combined") for k in CASES})
        for name in ("pilot", "pace", "held"):
            self.assertTrue(
                set(s for _, s, _, _ in SUITES[name]).isdisjoint(k[1] for k in CASES)
            )

    def test_final_validation_disjoint(self):
        used = {
            s
            for k, jobs in SUITES.items()
            if k not in ("validation", "braking")
            for _, s, _, _ in jobs
        }
        group = SUITES["validation"]
        self.assertTrue(used.isdisjoint({s for _, s, _, _ in group}))
        self.assertEqual(len(set(group)), 16)
        self.assertEqual(
            {k[:3] for k in group if k[3] == "smooth"},
            {k[:3] for k in group if k[3] == "center"},
        )

    def test_bend(self):
        z = np.zeros((20, 8))
        z[:, 2] = 6.0
        z[8:, 2] = 5.0
        path = dict(arc=np.arange(20.0), states=z)
        x = np.zeros(8)
        x[6] = -1.0
        x[2] = 3.0
        p = np.eye(8) * 0.25
        self.assertEqual(smooth(path, 0, x, p, 5.8, 0.04), 5.0)
        self.assertEqual(smooth(path, 0, x, p, 4.6, 0.04), 4.6)
        self.assertEqual(smooth(path, 0, x, p, 5.8, 0.01), 5.8)
        x[2] = 4.1
        self.assertEqual(smooth(path, 0, x, p, 5.8, 0.04), 5.8)

    def test_accel(self):
        x = np.zeros(8)
        x[2] = 2.0
        p = np.eye(8) * 0.04
        a = dict(lateral_m=0.3, sigma_m=0.2, heading_rad=0.05)

        def cmd(u=0.6, cap=5.0, mu=0.9, bend=0.001):
            return assist(x, p, np.array([u, 0.01]), cap, mu, a, bend)

        np.testing.assert_allclose(cmd(), [2.1, 0.01])
        for accel in (-2.0, 0.0, 3.0):
            self.assertEqual(cmd(accel)[0], accel)
        for c in (cmd(bend=0.02), cmd(cap=2.0), cmd(mu=0.4)):
            self.assertEqual(c[0], 0.6)
        x[2] = 4.9
        self.assertEqual(cmd()[0], 0.6)
        x[2] = 2.0
        a["lateral_m"] = 1.3
        self.assertEqual(cmd()[0], 0.6)

    def test_release_gates(self):
        q = Candidate("clean", "held")
        arc = np.arange(120.0)
        x = np.zeros(8)
        p = np.eye(8) * 0.04
        x[2] = 10.0
        z = np.zeros((120, 8))
        z[:, 0] = arc
        z[:, 2] = 14.0
        path = dict(arc=arc, states=z, curvature=np.zeros(120))

        def step(k, accepted=False, lost=False):
            x[0] = k
            return q.govern_belief(path, k, x, p, 14.0, accepted, lost)

        self.assertEqual(step(0), 14.0)
        self.assertEqual(step(0, accepted=True), 12.5)
        for _ in range(99):
            self.assertEqual(step(44), 12.5)
        self.assertEqual(step(44), 12.5)
        self.assertEqual(step(45), 13.75)
        self.assertEqual(step(46, lost=True), 14.0)
        self.assertEqual(step(47), 14.0)
        self.assertEqual(step(48, accepted=True), 12.5)
