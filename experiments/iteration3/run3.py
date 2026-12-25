"""Counterfactuals on saved cases plus paired routes on new desktop seeds."""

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

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration2"))
from run2 import (
    CASES,
    POLICY,
    FRESH,
    Trial,
    fixture,
    score,
    simulate,
    SensorScenario,
    fuse,
)
from bias import Bias, AnchoredBias, fuse_anchor
from lateral import Lateral
from lateral2 import Shield
from ctrv.constants import DT

# FRESH here refers to the four archived round-two cases.
OLD = FRESH
NEW = [("early", 5700), ("late", 5701)]
JOBS = [(case, s, "clean", "lateral") for case, s in OLD]
JOBS += [(case, s, "burst", "brake") for case, s in OLD]
JOBS += [("early", s, "burst", v) for s in (5600, 5601) for v in ("robust", "drop")]
JOBS += [(case, s, "bias", v) for case, s in OLD for v in ("model", "direct", "joint")]
JOBS += [
    (case, s, f, v)
    for case, s in NEW
    for f in ("clean", "burst", "negative", "delayed")
    for v in ("robust", "lateral", "combined")
]


SUPPLEMENT = [(case, s, "clean", "shield") for case, s in OLD]
SUPPLEMENT += [(case, s, "burst", "position") for case, s in OLD]
SUPPLEMENT += [
    (case, s, f, "shield_joint")
    for case, s in NEW
    for f in ("clean", "burst", "negative", "delayed")
]
SUPPLEMENT += [(case, s, "clean", "shield") for case, s in NEW]
SUPPLEMENT += [
    (case, s, f, "shield") for case, s in NEW for f in ("burst", "negative", "delayed")
]


RECHECK = [(case, s, "delayed", "limited") for case, s in NEW]


def offset(fault, i):
    return {
        "clean": 0.0,
        "burst": 4.0 if 30 <= i < 35 else 0.0,
        "bias": 0.4,
        "negative": -0.4,
        "delayed": 0.4 if i >= 40 else 0.0,
    }[fault]


class Experiment(Trial):
    def __init__(self, fault, variant):
        super().__init__(fault, "robust")
        self.limited = variant == "limited"
        if self.limited:
            variant = "shield_joint"
        self.variant = variant
        self.brake = False
        self.offset_xy = np.zeros(2)
        self.use_anchor = variant in ("direct", "joint", "combined", "shield_joint")
        self.lateral = Lateral() if variant in ("lateral", "combined") else None
        if variant in ("shield", "shield_joint"):
            self.lateral = Shield()
        self.tracker = (
            AnchoredBias()
            if variant in ("joint", "combined", "shield_joint")
            else Bias() if variant == "model" else None
        )

    def on_fallback(self, x, u):
        if not self.limited:
            return u
        # Reuse the startup demand slew budget from the current actuator estimate.
        # Preserve braking. The command must remain inside the original envelope.
        out = u.copy()
        center = float(x[7])
        out[1] = np.clip(
            center + np.clip(u[1] - center, -0.2 * DT, 0.2 * DT),
            -np.deg2rad(35),
            np.deg2rad(35),
        )
        return out

    def planning_belief(self, x):
        if self.variant != "position":
            return x
        shifted = x.copy()
        shifted[:2] += self.offset_xy
        return shifted

    def control(self, x, p, u, previous, cap, mu):
        out = super().control(x, p, u, previous, cap, mu)
        d = self.actions[-1]
        d["after_guard"] = out.copy()
        # Counterfactual only. Replace just the acceleration during rejection.
        d["diagnostic_brake"] = self.brake
        if self.brake:
            out = out.copy()
            out[0] = -5.0
        self.brake = False
        if hasattr(self, "guide"):
            out = self.guide(x, p, out, previous, cap, mu)
            d["after_guide"] = out.copy()
        if self.lateral is not None:
            out, info = self.lateral.apply(x, p, out, previous, cap, mu)
            d.update(
                trimmed=info["modified"],
                stress_ay=info["predicted_ay"],
                nonlinear=info.get("evaluated", False),
            )
        d["pre_fallback_limit"] = out.copy()
        return out

    def wheel(self, x, p, z, anchor=None):
        i = len(self.readings)
        dropped = self.variant == "drop" and 30 <= i < 35
        shift = 0.0 if dropped else offset(self.fault, i)
        z += shift
        if dropped:
            state, cov = x, p
            diag = dict(weight=0.0, nis=0.0, innovation_mps=0.0)
        elif self.tracker is not None:
            if self.use_anchor:
                state, cov, diag = self.tracker.update(x, p, z, anchor)
            else:
                state, cov, diag = self.tracker.update(x, p, z)
        else:
            if anchor is not None:
                x, p, _ = fuse_anchor(x, p, anchor)
            state, cov, diag = fuse(x, p, z)
        self.brake = self.variant == "brake" and diag["weight"] == 0.0
        # Isolate the position channel of a slip. A diagnostic only.
        # Integrate rejected speed residuals along the current estimated heading.
        if self.variant == "position" and diag["weight"] == 0.0:
            self.offset_xy += (
                0.1 * diag["innovation_mps"] * np.array([np.cos(x[3]), np.sin(x[3])])
            )
        self.readings.append(
            dict(
                planning_offset=self.offset_xy.copy(),
                wheel_reading=z,
                shift=shift,
                dropped=dropped,
                anchor_present=anchor is not None,
                anchor=0.0 if anchor is None else anchor,
                weight=diag["weight"],
                nis=diag["nis"],
                innovation=diag["innovation_mps"],
                bias_mps=diag.get("bias_mps", 0.0),
                bias_var=diag.get("bias_var", 0.0),
            )
        )
        return state, cov


def run_job(job, trial_type, prepared, out):
    case, seed, fault, variant = job
    tag = "-".join(map(str, job))
    row = dict(case=case, seed=seed, fault=fault, variant=variant, policy=POLICY)
    start = perf_counter()
    try:
        hook = trial_type(fault, variant)
        r = simulate(
            seed=seed,
            policy=POLICY,
            prepared=prepared,
            scenario=SensorScenario(case, *CASES[case]),
            prediction_model="bounded",
            intervention=hook,
        )
        row.update(score(r))
        row["fallback_status"] = [
            (i, d["status"])
            for i, d in enumerate(r["controller_diagnostics"])
            if d["fallback"]
        ]
        extra = hook.arrays()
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
            out / (tag + ".npz"),
            **{k: r[k] for k in fields},
            **r["components"],
            **extra,
            gated=[i["gated"] for i in r["innovations"]],
            fallback=[d["fallback"] for d in r["controller_diagnostics"]],
            solver_iterations=[d["iterations"] for d in r["controller_diagnostics"]],
            controller_s=[d["computation_s"] for d in r["controller_diagnostics"]],
            yaw_accel=[d['actual_yaw_acceleration'] for d in r['vehicle_diagnostics']],
            lateral=[
                d["actual_lateral_acceleration"] for d in r["vehicle_diagnostics"]
            ],
            variance=np.diagonal(r["covariances"], axis1=1, axis2=2),
        )
        row["error"] = None
    except Exception:
        row["error"] = traceback.format_exc()
    row["wall_s"] = perf_counter() - start
    tmp = out / (tag + ".tmp")
    tmp.write_text(
        json.dumps(row, indent=2, allow_nan=False, default=lambda v: v.item())
    )
    tmp.replace(out / (tag + ".json"))
    print(tag, round(row["wall_s"], 1), row["error"] or "ok", flush=True)
    return not row["error"]


def one(job):
    return run_job(job, Experiment, PREPARED, OUT)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--supplement", action="store_true")
    group.add_argument("--recheck", action="store_true")
    args = parser.parse_args()
    if args.supplement:
        JOBS = SUPPLEMENT
    if args.recheck:
        JOBS = RECHECK
    OUT = args.out
    OUT.mkdir(parents=True, exist_ok=False)
    manifest = dict(
        commit=os.environ["REVISION"],
        jobs=JOBS,
        anchor_sd_mps=0.15,
        anchor_period_ticks=10,
        scenarios=CASES,
        policy=POLICY,
        python=platform.python_version(),
        workers=args.workers,
        numpy=np.__version__,
        scipy=scipy.__version__,
        osqp=osqp.__version__,
        offsets_mps={
            f: [offset(f, i) for i in range(100)]
            for f in sorted(set(job[2] for job in JOBS))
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
