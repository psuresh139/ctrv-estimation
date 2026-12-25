"""Supplement the yaw check during a reversal with uncertain steering sign."""
import math

import numpy as np

from yaw import DT, LIMITS, SIGMA, VEHICLE, yaw_gain


def protect(x, p, u, previous, cap, mu):
    """After crossing, before Shield. Use only belief and command history."""
    x, p, u, previous = (np.asarray(z, float) for z in (x, p, u, previous))
    if (x.shape != (8,) or p.shape != (8, 8) or u.shape != (2,)
            or previous.shape != (2,) or np.any(p.diagonal() < 0)
            or not all(np.isfinite(z).all() for z in (x, p, u, previous))):
        raise ValueError("Finite belief and command history required")
    out = u.copy()
    s = math.copysign(1., u[1])
    steer_sd = math.sqrt(p[7, 7])
    yaw_sd = math.sqrt(p[4, 4])
    speed = x[2] + 2 * math.sqrt(p[2, 2])
    # The previous demand has already reversed. The actuator is still on
    # the old side within one SD of neutral. Lateral motion and yaw persist.
    if (speed < 8. or u[1] == 0. or s * previous[1] <= steer_sd
            or not -steer_sd <= s * x[7] < 0.
            or s * x[4] >= -1.5 * yaw_sd or s * x[5] > 0.):
        return out

    lf, lr = VEHICLE.front_distance_m, VEHICLE.rear_distance_m
    cf, cr = VEHICLE.cornering_front_nprad, VEHICLE.cornering_rear_nprad
    inertia = VEHICLE.inertia_kgm2
    a = (cf * lf**2 + cr * lr**2) / (inertia * speed)
    b = cf * lf / inertia
    c = (cr * lr - cf * lf) / (inertia * speed)
    decay = math.exp(-a * DT)
    gain = yaw_gain(a, b, 1 / VEHICLE.steering_tau_s)
    gap = s * (u[1] - x[7])
    nominal = s * decay * (-a * x[4] + b * x[7] + c * x[5]) + gain * gap
    # Diagonal sensitivity approximation. Steering enters both the initial
    # tire moment and the actuator gap, with opposite signs.
    sigma = math.hypot(decay * a * yaw_sd, (decay * b - gain) * steer_sd,
                       decay * c * math.sqrt(p[5, 5]), gain * SIGMA)
    risk = nominal + 3 * sigma
    limit = LIMITS.max_yaw_accel
    if risk > limit:
        trim = min(abs(u[1]), 0.012, (risk - .90 * limit) / gain)
        out[1] -= s * trim
    return out
