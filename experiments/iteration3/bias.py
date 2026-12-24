"""Causal additive wheel bias, one tracker per continuous outage."""

import math

import numpy as np

from ctrv.model import wrap_to_pi
from ctrv.vehicle_estimation import stabilize_covariance, validate_vehicle_covariance
from perception import R, INLIER_SD, REJECT_SD

ANCHOR_R = 0.15**2
INITIAL_VAR = 0.30**2
DRIFT_VAR = 0.025**2  # per 0.1 s reading opportunity


def _belief(x, p):
    x = np.asarray(x, dtype=float)
    if x.shape != (8,) or not np.isfinite(x).all():
        raise ValueError("Expected finite eight-state belief")
    return x.copy(), validate_vehicle_covariance(p).copy()


def _observe(x, p, z, r, wheel=False):
    """Scalar observation of speed, optionally plus the ninth state."""
    if z is not None and np.ndim(z) != 0:
        raise ValueError("Expected scalar reading")
    h = np.zeros(len(x))
    h[2] = 1.0
    if wheel:
        h[8] = 1.0
    error = float(z) - float(h @ x) if z is not None else math.nan
    ph = p @ h
    s = float(h @ ph) + r
    d = abs(error) / math.sqrt(s)
    if not math.isfinite(d) or d >= REJECT_SD:
        w = 0.0
    elif d <= INLIER_SD:
        w = 1.0
    else:
        w = math.sin(math.pi / 2 * (REJECT_SD - d) / (REJECT_SD - INLIER_SD)) ** 2
    diag = dict(
        innovation_mps=error if math.isfinite(error) else None,
        nis=d*d if math.isfinite(d*d) else None,
        weight=w,
        rejected=w == 0,
        downweighted=0 < w < 1,
    )
    if w == 0:
        return x, p, diag
    gain = ph / s
    x = x + w * gain * error
    x[3] = wrap_to_pi(x[3])
    m = np.eye(len(x)) - w * np.outer(gain, h)
    noise = w * (w * r + (1 - w) * s)
    p = stabilize_covariance(m @ p @ m.T + noise * np.outer(gain, gain))
    return x, p, diag


def fuse_anchor(x, p, anchor):
    """Eight-state control arm. Apply before the ordinary wheel correction."""
    return _observe(*_belief(x, p), anchor, ANCHOR_R)


class Bias:
    """Random walk bias with approximate cross covariance between calls."""

    def __init__(self):
        self.mean = 0.0
        self.var = INITIAL_VAR
        self.cross = 0.0
        self.started = False

    def update(self, x, p, z):
        return self._step(x, p, z, None)

    def _step(self, x, p, z, anchor):
        x, p = _belief(x, p)
        b = self.var + (DRIFT_VAR if self.started else 0.0)
        # Upstream UKF supplies only the 8-state marginal. Carry speed-bias
        # covariance forward under unit speed persistence. Project the other
        # correlations through speed, respecting the Schur complement.
        v = float(p[2, 2])
        c = np.zeros(8)
        if v > 1e-12:
            bound = math.sqrt(v*b) * (1 - 1e-8)
            c = p[:, 2] * (np.clip(self.cross, -bound, bound) / v)
        joint = np.empty((9, 9))
        joint[:8, :8], joint[8, 8] = p, b
        joint[8, :8] = joint[:8, 8] = c
        state = np.append(x, self.mean)
        if anchor is not None:
            state, joint, _ = _observe(state, joint, anchor, ANCHOR_R)
        state, joint, diag = _observe(state, joint, z, R, wheel=True)
        self.mean = float(state[8])
        self.var = float(joint[8, 8])
        self.cross = float(joint[2, 8])
        self.started = True
        diag.update(bias_mps=self.mean, bias_var=self.var)
        return state[:8].copy(), joint[:8, :8].copy(), diag


class AnchoredBias(Bias):
    """Optional independent ground-speed observation at the current tick."""

    def update(self, x, p, z, anchor=None):
        return self._step(x, p, z, anchor)
