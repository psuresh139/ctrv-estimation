"""Selective yaw acceleration headroom during steering reversals."""
import math
import numpy as np

from ctrv.constants import DT
from ctrv.limits import DEFAULT_LIMITS as LIMITS
from ctrv.vehicle import VehicleConfig
from ctrv.vehicle_estimation import VehicleNoise

VEHICLE = VehicleConfig()
SIGMA = math.sqrt(VehicleNoise().command_covariance(DT)[1, 1])


def yaw_gain(a, b, rate):
    """End-of-tick yaw acceleration per radian of steering demand step."""
    d = (a - rate) * DT
    kernel = 1. if d == 0. else -math.expm1(-d) / d
    return b * rate * DT * math.exp(-rate * DT) * kernel


class Yaw:
    def apply(self, x, p, u, previous, cap, mu):
        x, p, u, prev = (np.asarray(z, float) for z in (x, p, u, previous))
        if (x.shape != (8,) or p.shape != (8, 8) or u.shape != (2,)
                or prev.shape != (2,) or np.any(p.diagonal() < 0)
                or not all(np.isfinite(z).all() for z in (x, p, u, prev))):
            raise ValueError("Finite vehicle belief and command history required")
        out = u.copy()
        s = math.copysign(1., u[1])
        gap = s * (u[1] - x[7])
        # The command and actuator have reversed but the chassis is still
        # rotating in the old direction. Leave unwinding and turn-in alone.
        if s * prev[1] <= 0 or s * x[7] < 0 or s * x[4] >= 0 or gap <= 0:
            return out, dict(modified=False, risk=0.)

        v = max(VEHICLE.low_speed_regularization_mps,
                x[2] + 2 * math.sqrt(p[2, 2]))
        lf, lr = VEHICLE.front_distance_m, VEHICLE.rear_distance_m
        cf, cr = VEHICLE.cornering_front_nprad, VEHICLE.cornering_rear_nprad
        inertia = VEHICLE.inertia_kgm2
        a = (cf * lf**2 + cr * lr**2) / (inertia * v)
        b = cf * lf / inertia
        c = (cr * lr - cf * lf) / (inertia * v)
        gain = yaw_gain(a, b, 1 / VEHICLE.steering_tau_s)
        # Hold speed and lateral velocity fixed. Stress demand in the new
        # direction and yaw rate in the old direction.
        residual = s * (-a * x[4] + b * x[7] + c * x[5])
        residual += a * math.sqrt(p[4, 4])
        risk = math.exp(-a * DT) * residual + gain * (gap + 3.5 * SIGMA)
        limit = LIMITS.max_yaw_accel
        if risk > limit:
            trim = min(gap, .2 * DT, (risk - .95 * limit) / gain)
            out[1] -= s * trim
        return out, dict(modified=bool(out[1] != u[1]), risk=float(max(0., risk)))
