"""Compare the C++ core with the NumPy reference in tests/reference.py.

Two questions, kept apart. Given identical recorded commands and observations,
do the filters agree? And when each one drives its own closed loop, do the
trajectories agree? A closed loop can amplify rounding, so only the first
question says anything about the filters themselves.
"""

import json
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import lab
import reference

ATOL, RTOL, SEED = 5e-5, 1e-5, 73
# The case behind issue #1. It has no compass at any time, so give it its own name
# instead of sharing "gps_loss_10s" with the run that keeps the compass.
NO_COMPASS = "gps_loss_10s, no compass"
SETUPS = {"original": ("slalom", False), "limited": ("slalom_reserve", True)}


def compare(native, expected, label):
    """Largest difference per field. Reports the first step out of tolerance."""
    worst = {}
    for key in ("truth", "u", "estimate", "p", "nis"):
        if key not in native or key not in expected:
            continue
        a, b = native[key], expected[key]
        error = np.nan_to_num(abs(a - b))
        if key in ("truth", "estimate"):
            error[:, 3] = abs(reference.wrap(a[:, 3] - b[:, 3]))
        np.testing.assert_array_equal(np.isnan(a), np.isnan(b), f"{label} {key}")
        worst[key] = float(error.max())
        bad = np.argwhere(error > ATOL + RTOL * abs(np.nan_to_num(b)))
        if len(bad):
            at = tuple(bad[0])
            raise AssertionError(
                f"{label}: {key}{list(at[1:])} differs by {error[at]:.3g} at step {at[0]}"
            )
    np.testing.assert_array_equal(native["rejected"], expected["rejected"], label)
    return worst


def recorded(path, trace, method, gated):
    x, p = reference.start(path[0, :5].copy())
    rows = []
    for u, z in zip(trace["u"], trace["z"]):
        x, p, nis, _, rejected = reference.advance(x, p, u, z, method, gated)
        rows.append((x, p, nis, rejected))
    return dict(zip(("estimate", "p", "nis", "rejected"), map(np.array, zip(*rows))))


def largest(results):
    return {k: max(r[k] for r in results) for k in results[0]}


def verify():
    report = {}
    for setup, (name, limited) in SETUPS.items():
        path = lab.route(name)
        gains, own_gains = lab.design(path), reference.design(path)
        np.testing.assert_allclose(gains, own_gains, atol=ATOL, rtol=RTOL)
        filters, loops = [], {}
        for case in (*lab.CASES, NO_COMPASS):
            draws = lab.disturbances(
                len(gains), SEED, case.split(",")[0], odometry=limited
            )
            if case == NO_COMPASS:
                draws[:, 9] = 0
            for method in ("ekf", "ukf"):
                gated = 2 if case == "gps_outliers" else 1
                label = f"{setup} {case} {method}"
                args = (path, gains)
                trace = lab.simulate(*args, draws, method, gated, limited=limited)
                same = recorded(path, trace, method, gated)
                filters.append(compare(trace, same, label + " same inputs"))

                own = reference.drive(path, own_gains, draws, method, gated, limited)
                kicks = np.c_[own["kicks"], draws[:, 5:]]
                native = lab.simulate(
                    *args, kicks, method, gated, increments=True, limited=limited
                )
                error = compare(native, own, label + " closed loop")
                loops[f"{case} {method}"] = error["truth"]
        report[setup] = dict(
            gain_max_difference=float(abs(gains - own_gains).max()),
            same_inputs_max_difference=largest(filters),
            closed_loop_max_truth_difference=loops,
        )
    print(json.dumps(dict(seed=SEED, atol=ATOL, rtol=RTOL, **report), indent=2))


if __name__ == "__main__":
    verify()
