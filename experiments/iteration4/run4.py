"""Desktop validation of separate and combined recovery changes."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
import os
from pathlib import Path
import platform
import sys
import numpy as np
import osqp
import scipy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration3"))
from run3 import Experiment, CASES, POLICY, OLD, NEW, fixture, run_job, offset
from return_path import ReturnPath
from adaptive import Adaptive
from yaw import Yaw

DEV = [(c, s, "clean", v) for c, s in OLD for v in ("preview", "settle")]
DEV += [
    (c, s, f, v)
    for c, s in NEW
    for f, v in (("clean", "yaw"), ("delayed", "yaw_limit"))
]
DEV += [(c, s, "bias", "estimate") for c, s in OLD]
DEV += [
    (c, s, f, "adaptive")
    for c, s in NEW
    for f in ("clean", "burst", "negative", "delayed")
]
SUITES = {"dev": DEV}


class Route(Experiment):
    def __init__(self, fault, variant):
        base = {
            "estimate": "robust",
            "yaw": "shield_joint",
            "yaw_limit": "limited",
        }.get(variant, "shield")
        super().__init__(fault, base)
        self.path = ReturnPath(variant if variant in ("preview", "settle") else None)
        self.yaw = Yaw() if variant in ("yaw", "yaw_limit") else None
        self.adapt = variant in ("estimate", "adaptive")
        self.anchor_phase = 0
        if self.adapt:
            self.use_anchor = True
            self.tracker = Adaptive()

    def govern(self, path, index, x, cap, accepted, lost):
        self.base_cap = cap
        return self.path.update(path, index, x, cap, accepted, lost)

    def control(self, x, p, u, previous, cap, mu):
        out = super().control(x, p, u, previous, cap, mu)
        d = self.actions[-1]
        d.update(base_cap=self.base_cap, pre_yaw=out.copy())
        if self.yaw is not None:
            out, diag = self.yaw.apply(x, p, out, previous, cap, mu)
            d.update(yaw_changed=diag["modified"], yaw_risk=diag["risk"])
            d["pre_fallback_limit"] = out.copy()
        return out

    def wheel(self, x, p, z, anchor=None):
        state, cov = super().wheel(x, p, z, anchor)
        if self.adapt:
            t = self.tracker
            self.readings[-1].update(
                active=t.active,
                evidence=t.evidence,
                position_correction=np.linalg.norm(state[:2] - x[:2]),
            )
        return state, cov


def one(job):
    return run_job(job, Route, PREPARED, OUT)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", choices=SUITES)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    jobs = SUITES[args.suite]
    OUT = args.out
    OUT.mkdir(parents=True, exist_ok=False)
    manifest = dict(
        commit=os.environ["REVISION"],
        jobs=jobs,
        suite=args.suite,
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
            for f in sorted(set(job[2] for job in jobs))
        },
    )
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2))
    PREPARED = fixture()
    with ProcessPoolExecutor(
        mp_context=mp.get_context("fork"), max_workers=args.workers
    ) as pool:
        results = list(pool.map(one, jobs))
    if not all(results):
        raise SystemExit("Incomplete run")
