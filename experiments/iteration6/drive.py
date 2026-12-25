"""Bounded positive demand on slow, aligned straights of the continuous course."""

from math import sqrt
import numpy as np


def assist(x, p, u, cap, mu, alignment, curvature):
    # No intervention on brake/coast requests, turns or a degraded belief.
    out = u.copy()
    if (
        u[0] <= 0
        or cap > 6.25
        or cap < 3
        or mu < 0.65
        or curvature > 0.015
        or abs(x[4]) > 0.12
        or max(abs(x[7]), abs(u[1])) > 0.12
        or abs(alignment["lateral_m"]) + alignment["sigma_m"] > 1.2
        or abs(alignment["heading_rad"]) > 0.15
        or p[2, 2] > 1.5
    ):
        return out
    # Reserve one sigma of speed and allow for acceleration already underway.
    deficit = cap - max(0.0, x[2]) - sqrt(p[2, 2]) - 0.25 * max(0.0, x[6])
    target = np.clip(deficit / 0.55, 0.0, 2.85)
    out[0] = max(u[0], min(u[0] + 1.5, target))
    return out
