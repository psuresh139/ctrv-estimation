"""Supplement the yaw check during a reversal with uncertain steering sign."""

import math

import numpy as np

from yaw import DT, LIMITS, SIGMA, VEHICLE, yaw_gain


def protect(x, p, u, previous, cap, mu, *, uncertain=False):
    """After crossing, before Shield. Use only belief and command history."""
    x, p, u, previous = (np.asarray(z, float) for z in (x, p, u, previous))
    if (
        x.shape != (8,)
        or p.shape != (8, 8)
        or u.shape != (2,)
        or previous.shape != (2,)
        or np.any(p.diagonal() < 0)
        or not all(np.isfinite(z).all() for z in (x, p, u, previous))
    ):
        raise ValueError("Finite belief and command history required")
    out = u.copy()
    s = math.copysign(1.0, u[1])
    steer_sd = math.sqrt(p[7, 7])
    yaw_sd = math.sqrt(p[4, 4])
    speed = x[2] + 2 * math.sqrt(p[2, 2])
    # The previous demand has already reversed. The actuator is still on
    # the old side within one SD of neutral. Lateral motion and yaw persist.
    # At a sign change the previous *command* is known, while the
    # lateral velocity is inferred. Only reject motion into the new
    # turn if it is resolved beyond one estimated standard deviation.
    prev_gate = 0.0 if uncertain else steer_sd
    lateral_gate = math.sqrt(p[5, 5]) if uncertain else 0.0
    if (
        speed < 8.0
        or u[1] == 0.0
        or s * previous[1] <= prev_gate
        or not -steer_sd <= s * x[7] < 0.0
        or s * x[4] >= -1.5 * yaw_sd
        or s * x[5] > lateral_gate
    ):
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
    sigma = math.hypot(
        decay * a * yaw_sd,
        (decay * b - gain) * steer_sd,
        decay * c * math.sqrt(p[5, 5]),
        gain * SIGMA,
    )
    risk = nominal + 3 * sigma
    limit = LIMITS.max_yaw_accel
    if risk > limit:
        trim = min(abs(u[1]), 0.012, (risk - 0.90 * limit) / gain)
        out[1] -= s * trim
    return out


def braking_reversal(x, p, u, previous):
    """Bound the first cross-neutral demand during simultaneous braking."""
    out = u.copy()
    s = np.sign(u[1])
    if (
        x[6] <= -1.0
        and x[2] + 2 * math.sqrt(p[2, 2]) >= 8.0
        and s * previous[1] <= 0
        and s * x[7] < 0
        and s * x[4] < -math.sqrt(p[4, 4])
        and s * (u[1] - x[7]) > 0.06
    ):
        # Reuse the earlier crossing allowance without changing brake demand.
        out[1] = x[7] + s * 0.04
    return out
