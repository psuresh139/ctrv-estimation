"""Limit the rolling reference on bends when planned braking risks a stall."""

import numpy as np


def smooth(path, index, x, p, cap, curvature):
    if curvature <= 0.015 or x[6] >= -0.5:
        return cap
    arc = path["arc"]
    stop = np.searchsorted(arc, arc[index] + 12.0, side="right")
    speeds = path["states"][index:stop, 2]
    minimum = float(np.min(speeds))
    if minimum < 3.0 or speeds[0] - minimum <= 0.25:
        return cap
    if x[2] + 2 * np.sqrt(p[2, 2]) >= minimum:
        return cap
    # Change only the reference. MPC still chooses the brake demand.
    return min(cap, minimum)
