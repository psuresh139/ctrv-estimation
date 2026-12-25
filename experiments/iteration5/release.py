"""Selective speed release after a newly accepted position fix."""
import math
import numpy as np

from alignment import assess
from ctrv.constants import DT


class Release:
    def __init__(self):
        self.limit = None
        self.ticks = 0
        self.releasing = False

    def update(self, path, index, x, p, cap, accepted, lost):
        if lost:
            self.limit = None
            return cap
        if accepted:
            self.limit = cap
            self.ticks = 0
            self.releasing = False
        if self.limit is None:
            return cap

        if not self.releasing:
            obs = assess(path, index, x, p)
            lateral = abs(obs["lateral_m"])
            angle = abs(obs["heading_rad"])
            forecast = abs(obs["predicted_m"])
            sigma = obs["sigma_m"]
            arc = path["arc"]
            ahead = arc[index] + max(8., 1.5 * x[2])
            end = np.searchsorted(arc, ahead, side="right")
            curve = float(np.max(np.abs(path["curvature"][index:end])))
            # Bypass on a well-aligned gentle return. On a bend retain
            # the old geometric budget while allowing faster catch-up.
            aligned = (angle < .08 and lateral + sigma < 1.5
                       and forecast + sigma < 2.)
            converging = (forecast < lateral and
                          obs["lateral_m"] * obs["heading_rad"] <= 0.)
            if (curve < .02 and (aligned or converging)) or self.ticks * DT >= 6.:
                self.releasing = True
            else:
                target = math.sqrt(1.2 / max(curve, 1e-6))
                if (curve >= .025 and angle >= .20) or sigma > .75:
                    target = min(target, 4.5)
                elif not converging and forecast + sigma > 2.:
                    target = min(target, 6.)
        if self.releasing:
            target = cap
        self.ticks += 1
        self.limit = min(cap, float(np.clip(target, self.limit - 1.5 * DT,
                                           self.limit + 2. * DT)))
        result = self.limit
        if self.releasing and result >= cap:
            self.limit = None
        return result
