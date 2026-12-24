"""Adapter for the Python bicycle model with its original physical defaults."""

import ctypes as ct
from functools import lru_cache
import numpy as np
from lab import lib, arr, checked

lib.bicycle_moments.argtypes = [ct.c_int, arr, arr, ct.c_double, arr, arr, arr]


@lru_cache(maxsize=16)
def rule(sd_a, sd_delta):
    t, w = np.polynomial.hermite.hermgauss(9)
    x, y = np.meshgrid(t, t, indexing="ij")
    return np.c_[x.ravel() * sd_a, y.ravel() * sd_delta, np.outer(w, w).ravel() / np.pi]


def command_moments(state, command, dt, mu, config, limits, noise, order=9):
    from ctrv.vehicle import VehicleConfig
    from ctrv.limits import DEFAULT_LIMITS

    if config != VehicleConfig() or limits != DEFAULT_LIMITS or dt != 0.1 or order != 9:
        raise ValueError(
            "native moments require the original default vehicle, limits, 10 Hz and order 9"
        )
    if not np.isfinite(mu) or mu <= 0:
        raise ValueError("invalid friction")
    lead = np.shape(state)[:-1]
    x = checked(state, lead + (8,))
    u = checked(command, lead + (2,))
    n = x.size // 8
    if not 0 < n < 2**31 // 64:
        raise ValueError("invalid batch")
    means = np.empty(x.shape)
    covs = np.empty(lead + (8, 8))
    offsets = rule(*np.sqrt(2 * np.diag(noise.command_covariance(dt))))
    if lib.bicycle_moments(n, x, u, mu, offsets, means, covs):
        raise RuntimeError("nonfinite moments")
    covs[..., 2, 2] += noise.longitudinal_model_psd * dt
    covs[..., 4, 4] += noise.yaw_model_psd * dt
    covs[..., 5, 5] += noise.lateral_model_psd * dt
    return means, covs
