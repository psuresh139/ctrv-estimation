"""Opt-in steering headroom for established turns on the synthetic course."""
import math

import numpy as np

from ctrv.constants import DT
from ctrv.limits import DEFAULT_LIMITS as LIMITS
from ctrv.vehicle import VehicleConfig
from ctrv.vehicle_estimation import VehicleNoise


GAIN = 1.0 - math.exp(-DT / VehicleConfig().steering_tau_s)
COMMAND_VAR = VehicleNoise().command_covariance(DT)[1, 1]
STEER_Z = 2.576
SPEED_Z = 2.0


class Lateral:
    def apply(self, x, p, u, previous, cap, mu):
        """Trim the post-Guard command. Input belief is pre-actuation."""
        x, p, u = (np.asarray(a, float) for a in (x, p, u))
        if (x.shape != (8,) or p.shape != (8, 8) or u.shape != (2,)
                or not all(np.isfinite(a).all() for a in (x, p, u))
                or np.any(p.diagonal() < 0) or not math.isfinite(mu) or mu <= 0):
            raise ValueError("Expected finite belief and command with positive grip")
        out = u.copy()
        steering = float(u[1])
        direction = math.copysign(1., steering)
        # Conservative speed and one-tick actuator angle. Propagate independent
        # command noise and posterior steering variance through the lag.
        speed = max(0., x[2]) + SPEED_Z * math.sqrt(p[2, 2])
        sigma = math.sqrt((1 - GAIN)**2 * p[7, 7] + GAIN**2 * COMMAND_VAR)
        margin = STEER_Z * sigma
        angle = (1 - GAIN) * x[7] + GAIN * steering
        budget = min(LIMITS.max_lateral_accel, mu * 9.81)
        angle_limit = math.atan2(budget * LIMITS.wheelbase, speed**2)
        # Preserve steer-in, reversals and uncertain turn direction. Do not
        # override rapid unwinding or attempt to cancel a prior actuator error.
        established = (direction * x[4] > 2 * math.sqrt(p[4, 4])
                       and direction * x[7] > 2 * math.sqrt(p[7, 7]))
        if established and abs(steering - x[7]) <= DT * LIMITS.max_steering_rate:
            excess = max(0., direction * angle + margin - angle_limit)
            trim = min(excess / GAIN, .20 * abs(steering), .2 * DT)
            out[1] -= direction * trim
        # Signed stress estimate for the incoming demand, before the trim.
        stress_angle = min(LIMITS.max_steering, abs(angle) + margin)
        predicted = math.copysign(speed**2 * math.tan(stress_angle)
                                  / LIMITS.wheelbase, angle)
        return out, dict(modified=bool(out[1] != steering), predicted_ay=predicted)
