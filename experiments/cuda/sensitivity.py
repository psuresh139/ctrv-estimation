"""Measure whether the orientation of finite Sobol samples amplifies tiny changes."""

from unittest.mock import patch
from pathlib import Path
import json, os, sys
import numpy as np
from ctrv import bounded_uncertainty as bu
from shadow import shadow
from feedback import compare


def symmetric(mean, covariance, confidence, mu, config, limits, sample_power=9):
    """Alternative experiment only. Rotate the same 512 nodes by the symmetric PSD root."""
    if sample_power != 9 or not 0.5 < confidence < 1:
        raise ValueError("Expected default quadrature")
    vals, vec = np.linalg.eigh(0.5 * (covariance + covariance.T))
    if vals.min() < -1e-8 or not np.isfinite(vals).all():
        raise ValueError("Invalid covariance")
    root = (vec * np.sqrt(np.maximum(vals, 0.0))) @ vec.T
    points = mean + bu._NORMAL_POINTS @ root.T
    points[:, 2] = np.maximum(0, points[:, 2])
    points[:, 6] = np.clip(points[:, 6], -limits.max_braking, limits.max_accel)
    points[:, 7] = np.clip(points[:, 7], -limits.max_steering, limits.max_steering)
    rates = bu.derivative(points, points[:, [6, 7]], mu, config, limits)
    return np.quantile(
        rates[:, 2] - points[:, 4] * points[:, 5], [1 - confidence, confidence]
    )


def diagnostic(folder):
    base = bu.acceleration_quantiles
    samples = []

    def record(mean, cov, *args, **kwargs):
        q = base(mean, cov, *args, **kwargs)
        alt = symmetric(mean, cov, *args, **kwargs)
        samples.append(np.r_[mean, cov.ravel(), q, alt])
        return q

    with patch.object(bu, "acceleration_quantiles", record):
        shadow(folder / "shadow.json")
    x = np.array(samples).reshape(60, 2, 20, 76)
    # Each tick calls the reference controller, then its shadow, on the same inputs.
    diff = np.abs(x[:, 0] - x[:, 1])
    i, j = np.unravel_index(diff[:, :, 72:74].max(axis=2).argmax(), (60, 20))
    covs = x[i, :, j, 8:72].reshape(2, 8, 8)
    a, b = [np.linalg.eigh((c + c.T) / 2)[1] for c in covs]
    report = dict(
        commit=os.environ["REVISION"],
        steps=60,
        stages=20,
        max_mean_diff=float(diff[:, :, :8].max()),
        max_cov_diff=float(diff[:, :, 8:72].max()),
        max_original_q_diff=float(diff[:, :, 72:74].max()),
        max_symmetric_q_diff=float(diff[:, :, 74:].max()),
        max_change_to_reference=float(abs(x[:, 0, :, 72:74] - x[:, 0, :, 74:]).max()),
        worst_tick=int(i),
        worst_stage=int(j + 1),
        eigenvector_dots=np.diag(a.T @ b).tolist(),
    )
    print(report, flush=True)
    (folder / "sensitivity.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    folder.mkdir()
    diagnostic(folder)
    with patch.object(bu, "acceleration_quantiles", symmetric):
        compare(folder / "symmetric_feedback.json")
