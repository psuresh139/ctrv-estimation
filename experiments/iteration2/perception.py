"""Opt-in robust correction for one independent longitudinal-speed reading."""
import math

import numpy as np

from ctrv.model import wrap_to_pi
from ctrv.vehicle_estimation import stabilize_covariance, validate_vehicle_covariance

R = 0.04  # (m/s)^2
INLIER_SD = 3.0
REJECT_SD = 5.0


def fuse(x, p, reading):
    """Correct the post-heading eight-state belief without modifying inputs.

    A finite, signed reading measures body vx in m/s. Missing and grossly
    inconsistent readings leave the entire belief unchanged. The effective
    measurement variance is data-dependent, so its calibration is empirical.
    """
    x = np.asarray(x, dtype=float)
    if x.shape != (8,) or not np.isfinite(x).all():
        raise ValueError("An eight-element finite vehicle state is required")
    p = validate_vehicle_covariance(p)
    if reading is not None and np.ndim(reading) != 0:
        raise ValueError("A scalar speed reading is required")
    z = float(reading) if reading is not None else math.nan
    residual = z - float(x[2])
    variance = float(p[2, 2]) + R
    standard = abs(residual) / math.sqrt(variance)
    nis = standard * standard
    if not math.isfinite(standard) or standard >= REJECT_SD:
        weight = 0.0
    elif standard <= INLIER_SD:
        weight = 1.0
    else:
        # Raised cosine with zero slope at both boundaries.
        fraction = (REJECT_SD - standard) / (REJECT_SD - INLIER_SD)
        weight = math.sin(0.5 * math.pi * fraction) ** 2
    diag = dict(
        innovation_mps=residual if math.isfinite(residual) else None,
        nis=nis if math.isfinite(nis) else None,
        weight=weight,
        rejected=weight == 0.0,
        downweighted=0.0 < weight < 1.0,
    )
    if weight == 0.0:
        return x.copy(), p.copy(), diag

    nominal = p[:, 2] / variance
    gain = weight * nominal
    state = x + gain * residual
    state[3] = wrap_to_pi(state[3])
    m = np.eye(8)
    m[:, 2] -= gain
    # Joseph update with R_eff = R + (1/weight - 1)*variance.
    # Evaluate weight^2 R_eff directly to avoid division near rejection.
    noise = weight * (weight * R + (1.0 - weight) * variance)
    posterior = m @ p @ m.T + noise * np.outer(nominal, nominal)
    return state, stabilize_covariance(posterior), diag
