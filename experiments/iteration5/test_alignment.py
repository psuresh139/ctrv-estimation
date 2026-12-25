"""Analytical geometry checks on fixed states and paths."""
import math
import unittest

import numpy as np

from alignment import assess


def route(points):
    xy = np.array(points, float)
    arc = np.r_[0, np.linalg.norm(np.diff(xy, axis=0), axis=1).cumsum()]
    return dict(states=xy, arc=arc)


class AlignmentTest(unittest.TestCase):
    def setUp(self):
        self.p = np.eye(8)
        self.x = np.array([2., 1., 4., 0., 0., 0., 0., 0.])
        self.line = route([(0, 0), (10, 0)])

    def test_straight_with_sideslip(self):
        self.x[5] = -2.
        a = assess(self.line, 0, self.x, self.p)
        self.assertAlmostEqual(a["lateral_m"], 1.)
        self.assertAlmostEqual(a["sigma_m"], 1.)
        self.assertAlmostEqual(a["heading_rad"], math.atan2(-2, 4))
        self.assertAlmostEqual(a["predicted_m"], -1.)

    def test_correlated_position_and_angle_wrap(self):
        self.p[0, 1] = self.p[1, 0] = .75
        self.x[3] = math.pi * 2 + math.pi / 4
        a = assess(route([(0, 0), (10, 10)]), 1, self.x, self.p)
        self.assertAlmostEqual(a["sigma_m"], .5)
        self.assertAlmostEqual(a["lateral_m"], -1 / math.sqrt(2))
        self.assertAlmostEqual(a["heading_rad"], 0.)
        self.assertAlmostEqual(a["predicted_m"], a["lateral_m"])

    def test_yaw_and_known_bend(self):
        self.x[4] = math.pi / 2
        radius = 4 / self.x[4]
        a = assess(self.line, 0, self.x, self.p)
        self.assertAlmostEqual(a["predicted_m"], 1 + radius)
        b = assess(route([(0, 0), (4, 0), (4, 8)]), 0, self.x, self.p)
        self.assertAlmostEqual(b["predicted_m"], 2 - radius)

    def test_degenerate_and_repeated_endpoints(self):
        a = assess(route([(0, 0), (0, 0), (10, 0)]), 2, self.x, self.p)
        self.assertAlmostEqual(a["lateral_m"], 1.)
        with self.assertRaises(ValueError):
            assess(route([(0, 0), (0, 0)]), 0, self.x, self.p)


if __name__ == "__main__":
    unittest.main()
