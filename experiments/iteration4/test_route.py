"""Unit checks for the post-return gate, paired design and wiring."""

import unittest
import numpy as np
from run4 import DEV, FRESH, Route, ReturnPath


from contrast import detect
from adaptive import Adaptive


class Staging(unittest.TestCase):
    def setUp(self):
        self.path = dict(
            arc=np.arange(30.0),
            states=np.zeros((30, 8)),
            curvature=np.zeros(30),
            path_heading=np.zeros(30),
        )
        self.x = np.zeros(8)
        self.x[2] = 5.0

    def test_no_change_before_acceptance(self):
        s = ReturnPath("settle")
        for lost in (False, True, True):
            self.assertEqual(s.update(self.path, 0, self.x, 7.0, False, lost), 7.0)
        self.assertAlmostEqual(s.update(self.path, 0, self.x, 7.0, True, False), 6.85)
        self.assertEqual(s.update(self.path, 0, self.x, 8.0, False, True), 8.0)

    def test_preview_and_release(self):
        self.path["curvature"][7] = 0.1
        s = ReturnPath("preview")
        self.assertAlmostEqual(s.update(self.path, 0, self.x, 7.0, True, False), 6.85)
        self.assertEqual(s.update(self.path, 0, self.x, 3.0, False, False), 3.0)
        self.path["curvature"][:] = 0
        s = ReturnPath("settle")
        values = [s.update(self.path, 0, self.x, 6.0, i == 0, False) for i in range(30)]
        self.assertLess(values[8], values[7])
        self.assertGreater(values[9], values[8])
        self.assertEqual(values[-1], 6.0)

    def test_timeout_and_route_end(self):
        self.x[0] = 4.0
        s = ReturnPath("settle")
        values = [
            s.update(self.path, 29, self.x, 7.0, i == 0, False) for i in range(120)
        ]
        self.assertAlmostEqual(values[79], 4.5)
        self.assertAlmostEqual(values[80], 4.6)
        self.assertEqual(values[-1], 7.0)

    def test_evidence_statistic(self):
        pairs = np.array(
            [
                [0.4] * 10,
                [0.0] * 10,
                [-0.4] * 10,
                [0.0] * 4 + [0.45] * 6,
                [4.0] + [0.4] * 9,
                [0.3, -0.3] * 5,
            ]
        )
        for row, first in zip(pairs, detect(pairs)):
            tracker = Adaptive()
            actual = -1
            for i, z in enumerate(row):
                if abs(z) <= 1.25:
                    tracker.pairs.append((float(z), 0.0, np.zeros(2)))
                    if tracker._candidate():
                        actual = i
                        break
            self.assertEqual(first, actual)

    def test_arms(self):
        self.assertEqual((len(set(DEV)), len(set(FRESH))), (24, 32))
        self.assertEqual(
            {k[:3] for k in FRESH if k[-1] == "baseline"},
            {k[:3] for k in FRESH if k[-1] == "stack"},
        )
        for v in ("baseline", "stack"):
            r = Route("clean", v)
            self.assertTrue(r.limited)
            self.assertEqual(r.adapt, v == "stack")
            self.assertEqual(r.yaw is not None, v == "stack")
            self.assertEqual(r.path.policy, "settle" if v == "stack" else None)


if __name__ == "__main__":
    unittest.main()
