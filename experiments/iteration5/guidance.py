"""Bounded correction to low-speed steering, upstream of the safety screens."""

import numpy as np
from ctrv.limits import DEFAULT_LIMITS as L
from ctrv.constants import DT


class Guidance:
    def __init__(self, gain=0.085):
        self.gain = gain
        self.trim = 0.0

    def apply(self, x, p, u, alignment, age):
        if age is None:
            self.trim = 0.0
            return u.copy()
        target = 0.0
        if age < 65:
            # Follow the projected error only outside a noise deadband.
            e = alignment["predicted_m"]
            dead = max(0.35, 1.5 * alignment["sigma_m"])
            strength = np.clip((abs(e) - dead) / 1.5, 0.0, 1.0)
            # Reserve steering for disturbances, including speed uncertainty.
            speed = max(2.0, x[2] + 1.5 * np.sqrt(p[2, 2]))
            bound = np.arctan2(2.05 * L.wheelbase, speed**2)
            side = -np.sign(e)
            room = max(0.0, bound - side * u[1])
            target = side * min(room, self.gain * strength)
        self.trim += np.clip(target - self.trim, -0.12 * DT, 0.12 * DT)
        # Always obey the base hard envelope. The existing Shield, yaw and
        # fallback screens follow this candidate in that order.
        out = u.copy()
        out[1] = np.clip(u[1] + self.trim, -L.max_steering, L.max_steering)
        return out
