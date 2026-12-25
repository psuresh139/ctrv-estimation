"""Fixed belief and cap inputs, no vehicle rollout."""
import sys
from pathlib import Path
import unittest
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "reference")]
from release import Release


class TestRelease(unittest.TestCase):
    def setUp(self):
        arc = np.arange(30.)
        states = np.zeros((len(arc), 8))
        states[:, 0] = arc
        self.path = dict(states=states, arc=arc, curvature=np.zeros(len(arc)))
        self.x = np.array([1., 0., 5., 0., 0., 0., 0., 0.])
        self.p = np.eye(8) * .04
        self.gate = Release()

    def tick(self, cap=7., accepted=False, lost=False):
        return self.gate.update(self.path, 1, self.x, self.p, cap, accepted, lost)

    def test_inactive_and_lost(self):
        self.path["curvature"][:] = .05
        self.assertEqual(self.tick(), 7.)
        self.assertAlmostEqual(self.tick(accepted=True), 6.85)
        self.assertEqual(self.tick(lost=True), 7.)
        self.assertEqual(self.tick(), 7.)
        self.assertAlmostEqual(self.tick(accepted=True), 6.85)

    def test_aligned_straight(self):
        self.assertEqual(self.tick(accepted=True), 7.)
        self.path["curvature"][:] = .06
        self.assertEqual(self.tick(8.), 8.)

    def test_bend_and_release(self):
        self.x[3] = -.24
        self.path["curvature"][7] = .04
        for i in range(20):
            value = self.tick(accepted=i == 0)
        self.assertAlmostEqual(value, 4.5)
        self.x[3] = .1
        self.assertAlmostEqual(self.tick(), 4.7)
        self.assertEqual(self.tick(3.), 3.)
        self.path["curvature"][:] = 0.
        self.x[3] = 0.
        self.assertAlmostEqual(self.tick(), 3.2)

    def test_timeout_and_upstream_priority(self):
        self.path["curvature"][:] = .05
        self.x[3] = .3
        values = [self.tick(accepted=i == 0) for i in range(90)]
        self.assertLessEqual(max(values), 7.)
        self.assertAlmostEqual(values[59], 4.5)
        self.assertAlmostEqual(values[60], 4.7)
        self.assertEqual(values[-1], 7.)


if __name__ == "__main__":
    unittest.main()
