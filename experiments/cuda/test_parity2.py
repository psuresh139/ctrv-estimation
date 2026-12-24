"""Unit tests with synthetic arrays. No GPU or simulation required."""
import unittest

import numpy as np
from parity2 import GRID, SOFT, compare, delta, tighten


class TestParity(unittest.TestCase):
    def setUp(self):
        self.lower = np.zeros(688)
        self.lower[SOFT] = -np.inf
        self.upper = np.linspace(-1.5, 3.2, 688)
        self.upper[528:] = np.inf

    def test_tightens_soft_rows_only(self):
        before = self.upper.copy()
        after = tighten(self.upper, self.lower)
        np.testing.assert_array_equal(before, self.upper)
        np.testing.assert_array_equal(after[:208], before[:208])
        np.testing.assert_array_equal(after[528:], before[528:])
        self.assertTrue((after <= before).all())
        self.assertLessEqual(delta(before, after), 1.00001 * GRID)

    def test_noise_near_zero(self):
        self.upper[SOFT] = 1e-15
        a = tighten(self.upper, self.lower)
        self.upper[SOFT] = -1e-15
        b = tighten(self.upper, self.lower)
        self.assertEqual(delta(a, b), 0.0)

    def test_reject_bad_layout(self):
        with self.assertRaises(ValueError):
            tighten(self.upper[:-1], self.lower[:-1])
        self.lower[208] = 0
        with self.assertRaises(ValueError):
            tighten(self.upper, self.lower)

    def test_comparison(self):
        x = np.zeros((60, 2))
        ref = dict(commands=x, true_states=x, estimated_states=x, covariances=x,
                   innovations=[dict(gated=False)], controller_diagnostics=[dict(fallback=False)])
        self.assertTrue(compare(ref, ref)["passed"])
        y = x.copy()
        y[4, 1] = 1.01e-5
        trial = dict(ref, commands=y)
        self.assertFalse(compare(trial, ref)["passed"])
        self.assertEqual(compare(trial, ref)["diff"]["commands"]["first_step"], 4)
        self.assertFalse(compare(dict(ref, innovations=[dict(gated=True)]), ref)["passed"])
        self.assertFalse(compare(dict(ref, controller_diagnostics=[dict(fallback=True)]), ref)["passed"])
        y[4, 1] = np.nan
        with self.assertRaises(ValueError):
            compare(trial, ref)


if __name__ == "__main__":
    unittest.main()
