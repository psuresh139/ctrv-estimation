"""Post-fix cap experiment for the synthetic actuator-aware controller."""
import math

import numpy as np

from ctrv.constants import DT
from ctrv.limits import DEFAULT_LIMITS as LIMITS
from ctrv.vehicle import VehicleConfig
from release import Release

TAU = VehicleConfig().acceleration_tau_s


class Pace:
    def __init__(self, flatten=True):
        self.release = Release()
        self.active = False
        self.previous = None
        self.flatten = flatten

    def update(self, path, index, x, p, cap, accepted, lost):
        if lost:
            self.active = False
            self.previous = None
        elif accepted:
            self.active = True
            self.previous = cap
        result = self.release.update(path, index, x, p, cap, accepted, lost)
        if not self.active:
            return cap

        arc = path["arc"]
        distance = max(8., 1.5 * x[2])
        stop = np.searchsorted(arc, arc[index] + distance, side="right")
        curvature = float(np.max(np.abs(path["curvature"][index:stop])))
        sigma = math.sqrt(max(0., p[2, 2]))
        # Allow a slightly larger geometric budget on the initial bend, with
        # bounded catch-up. Do not speed up when the position is uncertain.
        if (result < cap and p[0, 0] + p[1, 1] < 1.
                and abs(x[4]) < .35 and abs(x[7]) < .25):
            floor = min(6.25, math.sqrt(1.45 / max(curvature, 1e-6)))
            result = max(result, min(cap, floor, self.previous + 2. * DT))

        # On clear straights reserve two speed standard deviations and the
        # velocity increment left in the positive acceleration actuator.
        ceiling = 12.5
        if (curvature < .005 and abs(x[4]) < .15 and abs(x[7]) < .08):
            room = LIMITS.max_speed - 2. * sigma - TAU * max(0., x[6])
            ceiling = min(13.75, max(12.5, room))
        result = min(result, ceiling)

        # A falling nominal profile injects negative feedforward even when
        # already moving slower than its minimum. Flatten that part of the
        # reference only on near-straights with a confident speed deficit.
        if (self.flatten and curvature <= .015 and abs(x[4]) < .15
                and abs(x[7]) < .1 and x[2] + 1.5 * sigma < result):
            speeds = path["states"][index:stop, 2]
            minimum = float(np.min(speeds))
            if (minimum >= 3. and speeds[0] - minimum > .25
                    and x[2] + 1.5 * sigma < minimum < result):
                result = minimum

        self.previous = float(result)
        return self.previous
