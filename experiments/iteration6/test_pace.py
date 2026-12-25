"""Fixed geometry and archived-state algebra, without vehicle rollouts."""
import sys
from pathlib import Path
import unittest
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "iteration5"),
                str(HERE.parent / "reference")]
from pace import Pace


class PaceTest(unittest.TestCase):
    def setUp(self):
        arc = np.arange(50.)
        states = np.zeros((len(arc), 8))
        states[:, 0] = arc
        states[:, 2] = 15.
        self.path = dict(states=states, arc=arc, curvature=np.zeros(len(arc)))
        self.x = np.array([1., 0., 10., 0., 0., 0., 0., 0.])
        self.p = np.eye(8) * .04
        self.policy = Pace()

    def cap(self, value=14.7, accepted=False, lost=False):
        return self.policy.update(self.path, 1, self.x, self.p, value, accepted, lost)

    def test_activation_and_ceiling(self):
        self.assertEqual(self.cap(), 14.7)
        self.assertEqual(self.cap(accepted=True), 13.75)
        self.p[2, 2] = .75**2
        self.x[6] = 2.
        self.assertEqual(self.cap(), 13.)
        self.assertEqual(self.cap(8.), 8.)
        self.assertEqual(self.cap(lost=True), 14.7)
        self.assertEqual(self.cap(), 14.7)

    def test_downhill_profile(self):
        self.path["states"][1:, 2] = 5.
        self.path["states"][1:4, 2] = [6.5, 6., 5.5]
        self.x[2] = 1.8
        self.assertEqual(self.cap(6., True), 5.)
        self.assertEqual(self.cap(4.), 4.)
        self.x[2] = 4.9
        self.assertEqual(self.cap(6.), 6.)
        self.x[2] = 1.8
        self.policy = Pace(flatten=False)
        self.assertEqual(self.cap(6., True), 6.)

    def test_curve_and_uncertainty(self):
        self.path["curvature"][:] = .04
        self.x[2] = 5.
        self.x[3] = .25
        for i in range(20):
            outcome = self.cap(6., accepted=i == 0)
        self.assertGreater(outcome, 4.5)
        self.assertLessEqual(outcome, 6.)
        self.p[:2, :2] = np.eye(2)
        self.assertAlmostEqual(self.cap(6.), 4.5)


if __name__ == "__main__":
    unittest.main()
