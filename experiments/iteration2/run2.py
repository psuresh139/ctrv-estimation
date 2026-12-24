"""Paired no-stop circuit experiment. Linux desktop only (forked workers)."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
import os
from pathlib import Path
import platform
import sys
from time import perf_counter
import traceback

import numpy as np
import osqp
import scipy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "recovery"))
from run import fixture, score, CASES
from sim import run_vehicle_simulation as simulate
from policy import wheel_update
from ctrv.simulation import SensorScenario
from control import Guard
from perception import fuse, R

POLICY = "recover_tight_wheel"
FRESH = [("early", 5600), ("early", 5601), ("late", 5602), ("late", 5603)]
JOBS = [("early", 5401, "clean", v) for v in ("legacy", "stall", "guard", "robust")]
for case, seed in FRESH:
    JOBS.append((case, seed, "clean", "legacy"))
    JOBS.extend(
        (case, seed, f, v)
        for f in ("clean", "burst", "bias")
        for v in ("guard", "robust")
    )


def offset(fault, i):
    return {"clean": 0.0, "burst": 4.0 if 30 <= i < 35 else 0.0, "bias": 0.4}[fault]


class Trial:
    def __init__(self, fault, variant):
        self.fault = fault
        self.guard = Guard(startup=variant != "stall")
        self.robust = variant == "robust"
        self.actions = []
        self.readings = []

    def control(self, x, p, u, previous, cap, mu):
        command, diag = self.guard.apply(x, p, u, previous, cap, mu)
        self.actions.append(dict(request=u.copy(), **diag))
        return command

    def wheel(self, x, p, z):
        shift = offset(self.fault, len(self.readings))
        z += shift
        if self.robust:
            state, cov, diag = fuse(x, p, z)
        else:
            state, cov = wheel_update(x, p, z)
            diag = dict(
                nis=(z - x[2]) ** 2 / (p[2, 2] + R), weight=1.0, innovation_mps=z - x[2]
            )
        self.readings.append(
            dict(
                wheel_reading=z,
                shift=shift,
                weight=diag["weight"],
                nis=diag["nis"],
                innovation=diag["innovation_mps"],
            )
        )
        return state, cov

    def arrays(self):
        return {
            key: np.asarray([d[key] for d in stream])
            for stream in (self.actions, self.readings)
            if stream
            for key in stream[0]
        }


def one(job):
    case, seed, fault, variant = job
    tag = "-".join(map(str, job))
    row = dict(case=case, seed=seed, fault=fault, variant=variant, policy=POLICY)
    start = perf_counter()
    try:
        hook = None if variant == "legacy" else Trial(fault, variant)
        r = simulate(
            seed=seed,
            policy=POLICY,
            prepared=PREPARED,
            scenario=SensorScenario(case, *CASES[case]),
            prediction_model="bounded",
            intervention=hook,
        )
        row.update(score(r))
        extra = hook.arrays() if hook else {}
        fields = [
            "times",
            "true_states",
            "estimated_states",
            "commands",
            "applied_commands",
            "speed_caps",
            "gps",
            "indices",
            "reanchors",
            "cross",
            "loop_times",
        ]
        np.savez_compressed(
            OUT / (tag + ".npz"),
            **{k: r[k] for k in fields},
            **r["components"],
            **extra,
            gated=[i["gated"] for i in r["innovations"]],
            fallback=[d["fallback"] for d in r["controller_diagnostics"]],
            controller_s=[d["computation_s"] for d in r["controller_diagnostics"]],
            lateral=[
                d["actual_lateral_acceleration"] for d in r["vehicle_diagnostics"]
            ],
            variance=np.diagonal(r["covariances"], axis1=1, axis2=2),
        )
        row["error"] = None
    except Exception:
        row["error"] = traceback.format_exc()
    row["wall_s"] = perf_counter() - start
    tmp = OUT / (tag + ".tmp")
    tmp.write_text(
        json.dumps(row, indent=2, allow_nan=False, default=lambda v: v.item())
    )
    tmp.replace(OUT / (tag + ".json"))
    print(tag, round(row["wall_s"], 1), row["error"] or "ok", flush=True)
    return not row["error"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    OUT = args.out
    OUT.mkdir(parents=True, exist_ok=False)
    manifest = dict(
        commit=os.environ["REVISION"],
        jobs=JOBS,
        scenarios=CASES,
        policy=POLICY,
        python=platform.python_version(),
        workers=args.workers,
        numpy=np.__version__,
        scipy=scipy.__version__,
        osqp=osqp.__version__,
        offsets_mps={
            f: [offset(f, i) for i in range(100)] for f in ("clean", "burst", "bias")
        },
    )
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2))
    PREPARED = fixture()
    with ProcessPoolExecutor(
        mp_context=mp.get_context("fork"), max_workers=args.workers
    ) as pool:
        results = list(pool.map(one, JOBS))
    if not all(results):
        raise SystemExit("Incomplete run")
