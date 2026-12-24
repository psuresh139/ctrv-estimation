"""Short paired closed-loop probe. A speed result cannot override a parity failure."""

from benchmark import Bench, NOISE
from ctrv.vehicle import VehicleConfig
from ctrv.limits import DEFAULT_LIMITS
from ctrv import bounded_uncertainty as bu
from ctrv.simulation import prepare_reference
from ctrv.vehicle_simulation import run_vehicle_simulation
from ctrv.vehicle_control import build_vehicle_path
from unittest.mock import patch
import numpy as np
import os, sys, json
from pathlib import Path
from time import perf_counter


def compare(out):
    bench = Bench()
    ref = prepare_reference()[0]
    prepared = ref, build_vehicle_path(ref)

    def gpu(state, command, dt, mu, config, limits, noise, order=9):
        if (dt, config, limits, noise, order) != (
            0.1,
            VehicleConfig(),
            DEFAULT_LIMITS,
            NOISE,
            9,
        ):
            raise ValueError("Unsupported model")
        if state.shape[:-1] != command.shape[:-1]:
            raise ValueError("Batch mismatch")
        a, b = bench.run(
            np.ascontiguousarray(state).reshape(-1, 8),
            np.ascontiguousarray(command).reshape(-1, 2),
            mu,
            0,
        )
        return a.reshape(state.shape), b.reshape(state.shape + (8,))

    original = bu.command_moments

    def horizon_only(*args, **kwargs):
        return (gpu if args[0].ndim == 2 else original)(*args, **kwargs)

    def run(key, seed, n):
        with patch.object(
            bu, "command_moments", original if key == "python" else horizon_only
        ):
            start = perf_counter()
            r = run_vehicle_simulation(
                seed=seed,
                prepared=prepared,
                estimator="ukf",
                policy="uncertainty",
                prediction_model="bounded",
                duration=n * 0.1,
            )
            wall = perf_counter() - start
        return r, dict(
            wall_s=wall,
            controller_p50_ms=r["metrics"]["controller_time_p50_ms"],
            controller_p95_ms=r["metrics"]["controller_time_p95_ms"],
            deadline_miss_pct=r["metrics"]["deadline_miss_pct"],
        )

    records = []
    try:
        keys = ["python", "cuda_horizon"]
        for key in keys:
            run(key, 700, 3)
        for i, seed in enumerate((701, 702, 703, 704)):
            row = dict(seed=seed)
            traces = {}
            for k in keys[:: (-1) ** i]:
                traces[k], row[k] = run(k, seed, 60)
            a, b = traces["cuda_horizon"], traces["python"]
            row["diff"] = {}
            for k in ("commands", "true_states", "estimated_states", "covariances"):
                bad = ~np.isclose(a[k], b[k], atol=1e-5, rtol=1e-5)
                row["diff"][k] = dict(
                    max_abs=float(abs(a[k] - b[k]).max()), outside=int(bad.sum())
                )
            row["gate_mismatches"] = sum(
                int(x["gated"] != y["gated"])
                for x, y in zip(a["innovations"], b["innovations"])
            )
            row["fallback_mismatches"] = sum(
                int(x["fallback"] != y["fallback"])
                for x, y in zip(
                    a["controller_diagnostics"], b["controller_diagnostics"]
                )
            )
            row["passed"] = not (
                sum(d["outside"] for d in row["diff"].values())
                or row["gate_mismatches"]
                or row["fallback_mismatches"]
            )
            records.append(row)
            print(seed, row["passed"], row["diff"]["commands"], flush=True)
        study = dict(
            commit=os.environ["REVISION"],
            steps=60,
            rtol=1e-5,
            atol=1e-5,
            records=records,
            passed=all(r["passed"] for r in records),
        )
        with out.open("x") as f:
            json.dump(study, f, indent=2, allow_nan=False)
        if not study["passed"]:
            raise SystemExit("Feedback parity failed. Retain Python as the reference.")
    finally:
        bench.lib.free_gpu()


if __name__ == "__main__":
    compare(Path(sys.argv[1]))
