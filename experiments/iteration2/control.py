"""Causal command experiments for the synthetic, continuous-motion track only."""
import numpy as np
from ctrv.constants import DT
from ctrv.limits import DEFAULT_LIMITS as LIMITS


class Guard:
    """Create once per trajectory. The caller retains the returned command."""

    def __init__(self, startup=True, anti_stall=True):
        self.startup = startup
        self.anti_stall = anti_stall
        self.tick = self.stopped = self.remaining = 0
        self.armed = True

    def apply(self, estimate, covariance, command, previous, cap, mu):
        x, p, u, prev = (np.asarray(a, dtype=float)
                         for a in (estimate, covariance, command, previous))
        if (x.shape != (8,) or p.shape != (8, 8) or u.shape != (2,)
                or prev.shape != (2,) or not np.isfinite([cap, mu]).all()
                or mu <= 0 or not all(np.isfinite(a).all() for a in (x, p, u, prev))
                or np.any(p.diagonal() < 0)):
            raise ValueError("Expected finite vehicle belief, commands, cap and positive grip")

        steer = LIMITS.max_steering
        out = np.clip(u, [-LIMITS.max_braking, -steer], [LIMITS.max_accel, steer])
        startup = bool(self.startup and self.tick < round(1.0 / DT))
        if startup:
            # Quasi-static bicycle target, then demand slew from the last command.
            ay = min(2., .4 * mu * 9.81)
            angle = np.arctan(LIMITS.wheelbase * ay / max(1., x[2] ** 2))
            target = np.clip(out[1], -angle, angle)
            last = np.clip(prev[1], -steer, steer)
            step = 0. if self.tick == 0 else min(.2, LIMITS.max_steering_rate) * DT
            out[1] = last + np.clip(target - last, -step, step)

        # Only the continuous course permits overriding a persistent brake demand.
        # One attempt per stop. A low cap or degraded belief cancels immediately.
        if x[2] >= 2.:
            self.armed = True
        eligible = (self.anti_stall and cap >= 3. and mu >= .5
                    and p[0, 0] + p[1, 1] <= 1. and p[2, 2] <= 1.
                    and -.25 <= x[2] < 1.5 and abs(x[4]) < .12
                    and abs(x[5]) < .25 and abs(x[7]) < .15)
        if not eligible:
            self.remaining = 0
        braking = (eligible and self.armed and x[2] < .25
                   and p[2, 2] <= .09 and out[0] < -.5)
        self.stopped = self.stopped + 1 if braking else 0
        if self.stopped >= round(.5 / DT):
            self.armed = False
            self.remaining = round(3. / DT)
            self.stopped = 0
        launch = self.remaining > 0
        if launch:
            out[0] = max(out[0], 2.)
            out[1] = np.clip(out[1], -.15, .15)
            self.remaining -= 1

        self.tick += 1
        return out, dict(startup=startup, launch=launch,
                         modified=not np.array_equal(out, u))
