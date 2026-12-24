"""Test the native moment adapter against both isolated snapshots and live MPC."""

import json
from time import perf_counter
from unittest.mock import patch
import numpy as np
from ctrv import bounded_uncertainty as bu
from ctrv.vehicle import VehicleConfig
from ctrv.vehicle_estimation import VehicleNoise
from ctrv.limits import DEFAULT_LIMITS
from ctrv.simulation import prepare_reference
from ctrv.vehicle_control import build_vehicle_path
from ctrv.vehicle_simulation import run_vehicle_simulation
from bicycle import command_moments


def snapshots():
    rng = np.random.default_rng(83)
    x = rng.uniform(
        [-10, -10, 0, -np.pi, -0.6, -1, -5, -0.61],
        [10, 10, 15, np.pi, 0.6, 1, 3, 0.61],
        (20, 8),
    )
    x[:3, 2] = [0, 0.05, 0.2]
    x[3, 3:5] = [np.pi - 0.001, 0.5]
    u = rng.uniform([-6, -0.7], [4, 0.7], (20, 2))
    records = []
    for mu in (0.24, 0.55, 0.9):
        args = (x, u, 0.1, mu, VehicleConfig(), DEFAULT_LIMITS, VehicleNoise())
        ref = bu.command_moments(*args)
        got = command_moments(*args)
        for a, b in zip(got, ref):
            np.testing.assert_allclose(a, b, atol=1e-10, rtol=1e-9)
        t = {k: [] for k in ("python", "cpp")}
        methods = [("python", bu.command_moments), ("cpp", command_moments)]
        for i in range(30):
            for key, fn in methods[:: (-1) ** i]:
                start = perf_counter()
                fn(*args)
                t[key].append(1000 * (perf_counter() - start))
        records.append(
            dict(
                mu=mu,
                max_shift_error=np.max(abs(got[0] - ref[0])),
                max_cov_error=np.max(abs(got[1] - ref[1])),
                median_ms={k: np.median(v) for k, v in t.items()},
            )
        )
    return records


def integrated():
    ref = prepare_reference()[0]
    prepared = ref, build_vehicle_path(ref)
    variants = {"python": bu.command_moments, "cpp": command_moments}

    def run(key, seed, n):
        with patch.object(bu, "command_moments", variants[key]):
            start = perf_counter()
            r = run_vehicle_simulation(
                seed=seed,
                estimator="ukf",
                policy="uncertainty",
                prediction_model="bounded",
                duration=n * 0.1,
                prepared=prepared,
            )
            elapsed = perf_counter() - start
        return r, dict(
            elapsed_s=elapsed,
            **{
                k: v
                for k, v in r["metrics"].items()
                if k
                in (
                    "controller_time_p50_ms",
                    "controller_time_p95_ms",
                    "deadline_miss_pct",
                    "solver_fallback_pct",
                )
            }
        )

    for k in variants:
        run(k, 700, 3)
    rows = []
    for i, seed in enumerate((701, 702, 703, 704)):
        outputs = {}
        record = dict(seed=seed)
        for key in list(variants)[:: (-1) ** i]:
            outputs[key], record[key] = run(key, seed, 60)
        a, b = outputs["cpp"], outputs["python"]
        record["max_abs_diff"] = {}
        record["outside_tolerance"] = {}
        for field in ("commands", "true_states", "estimated_states", "covariances"):
            record["max_abs_diff"][field] = float(np.max(abs(a[field] - b[field])))
            record["outside_tolerance"][field] = int(
                (~np.isclose(a[field], b[field], atol=1e-5, rtol=1e-5)).sum()
            )
        diag = list(zip(a["controller_diagnostics"], b["controller_diagnostics"]))
        record["different_fallbacks"] = sum(
            int(x["fallback"] != y["fallback"]) for x, y in diag
        )
        record["different_iteration_counts"] = sum(
            int(x["iterations"] != y["iterations"]) for x, y in diag
        )
        record["passed"] = not (
            sum(record["outside_tolerance"].values()) or record["different_fallbacks"]
        )
        rows.append(record)
    return rows


def shadow():
    # Check identical live inputs while feeding only the Python answer downstream.
    original = bu.command_moments
    differences = []

    def compare(*args, **kwargs):
        ref = original(*args, **kwargs)
        native = command_moments(*args, **kwargs)
        differences.append([np.max(abs(a - b)) for a, b in zip(ref, native)])
        for a, b in zip(ref, native):
            np.testing.assert_allclose(a, b, atol=1e-10, rtol=1e-9)
        return ref

    with patch.object(bu, "command_moments", compare):
        run_vehicle_simulation(seed=701, duration=6.0, prediction_model="bounded")
    return dict(
        calls=len(differences),
        max_shift_and_cov_error=np.max(differences, axis=0).tolist(),
    )


if __name__ == "__main__":
    study = dict(
        batch20=snapshots(),
        steps_per_run=60,
        integrated=integrated(),
        shadow=shadow(),
        loop_atol=1e-5,
        loop_rtol=1e-5,
    )
    study["passed"] = all(r["passed"] for r in study["integrated"])
    print(json.dumps(study, indent=2), flush=True)
    if not study["passed"]:
        raise SystemExit(
            "Bicycle closed-loop parity failed. Keep the original Python implementation as default."
        )
