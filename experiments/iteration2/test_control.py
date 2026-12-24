"""Command-level tests with fixed inputs only."""
from pathlib import Path
import sys
import unittest
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "reference")]
from control import Guard


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.x = np.zeros(8)
        self.p = .02 * np.eye(8)
        self.cmd = np.array([-2.818, -.22])
        self.prev = np.array([0., -.038])

    def tick(self, guard, cap=5.4, mu=.9):
        return guard.apply(self.x, self.p, self.cmd, self.prev, cap, mu)

    def test_startup(self):
        self.x[2] = 10.488
        guard = Guard()
        out, diag = self.tick(guard)
        self.assertEqual(out.tolist(), [-2.818, -.038])
        self.assertEqual(diag, dict(startup=True, launch=False, modified=True))
        self.assertAlmostEqual(self.tick(guard)[0][1], -np.arctan(5.4 / 10.488**2))
        for _ in range(8):
            self.assertTrue(self.tick(guard)[1]["startup"])
        np.testing.assert_array_equal(self.tick(guard)[0], self.cmd)
        self.assertEqual(self.cmd.tolist(), [-2.818, -.22])

    def test_single_bounded_attempt(self):
        guard = Guard(startup=False)
        for _ in range(4):
            self.assertFalse(self.tick(guard)[1]["modified"])
        for _ in range(30):
            self.assertEqual(self.tick(guard)[0].tolist(), [2., -.15])
        for _ in range(10):
            self.assertFalse(self.tick(guard)[1]["launch"])
        self.x[2] = 2.1
        self.tick(guard)
        self.x[2] = 0.
        for _ in range(5):
            _, diag = self.tick(guard)
        self.assertTrue(diag["launch"])
        self.assertFalse(self.tick(guard, cap=0.)[1]["launch"])

    def test_gates(self):
        for cap, mu, var in [(2., .9, .02), (5., .3, .02), (5., .9, .11)]:
            guard = Guard(startup=False)
            self.p[2, 2] = var
            for _ in range(10):
                self.assertFalse(self.tick(guard, cap, mu)[1]["modified"])

    def test_bounds_and_invalid_input(self):
        self.cmd[:] = [-7., .95]
        out, _ = self.tick(Guard(False, False))
        np.testing.assert_allclose(out, [-5., np.deg2rad(35.)])
        self.p[2, 2] = np.nan
        with self.assertRaises(ValueError):
            self.tick(Guard())


if __name__ == "__main__":
    unittest.main()
