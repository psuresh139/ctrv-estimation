"""Synthetic inputs only, no simulation or solver."""

import unittest
import numpy as np
from run2 import JOBS, Trial, offset


class Pairing(unittest.TestCase):
    def test_matrix(self):
        self.assertEqual(len(set(JOBS)), 32)
        for case, seed, fault, variant in JOBS:
            if variant == "robust":
                self.assertIn((case, seed, fault, "guard"), JOBS)
            if variant == "legacy":
                self.assertEqual(fault, "clean")
        self.assertEqual(
            [i for i in range(100) if offset("burst", i)], list(range(30, 35))
        )

    def test_clean_or_burst(self):
        x = np.zeros(8)
        p = np.eye(8) * 0.05
        for name in ("guard", "robust"):
            h = Trial("burst", name)
            h.control(x, p, np.zeros(2), np.zeros(2), 4.0, 0.9)
            self.assertNotIn("weight", h.arrays())
            for i in range(100):
                h.wheel(x, p, 0.0)
            d = h.arrays()
            self.assertEqual(d["wheel_reading"].sum(), 20)
            flags = d["weight"] == 0
            np.testing.assert_array_equal(
                np.where(flags)[0], range(30, 35) if name == "robust" else []
            )


if __name__ == "__main__":
    unittest.main()
