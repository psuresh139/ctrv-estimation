"""Compare controllers on common draws after signal loss."""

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

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration4"))
from run4 import Route, CASES, POLICY, fixture, run_job, offset
from guidance import Guidance
from alignment import assess
from release import Release

PHASE = {5900: 1, 5901: 4, 5902: 6, 5903: 9}
FAULTS = ("clean", "burst", "negative", "delayed")
# Every seed gets all faults and both outage windows. Each fault is early twice.
SCENARIOS = [
    ("early" if (s + i) % 2 == 0 else "late", s, f)
    for s in PHASE
    for i, f in enumerate(FAULTS)
]
SUITES = {"reference": [(*job, v) for job in SCENARIOS for v in ("baseline", "stack")]}


PHASE.update({5800: 3, 5801: 7})
DEV = [("early", s, f) for s in (5800, 5801) for f in ("clean", "delayed")]
SUITES["pilot"] = [(*job, v) for job in DEV for v in ("release", "guide")]


GAINS = {"guide": 0.085, "half": 0.04, "medium": 0.06}
SUITES["gentle"] = [(*job, v) for job in DEV for v in ("half", "medium")]


# Selected on 5800 and 5801 before scoring the fresh controllers.
WINNER = "half"
SUITES["fresh"] = [(*job, WINNER) for job in SCENARIOS]
SUITES["replay"] = [
    (c, s, f, WINNER) for c in ("early", "late") for s in (5800, 5801) for f in FAULTS
]


class Rejoin(Route):
    def __init__(self, fault, variant):
        super().__init__(fault, "stack")
        self.release = Release()
        self.guidance = Guidance(GAINS[variant]) if variant in GAINS else None
        self.age = None

    def govern_belief(self, path, index, x, p, cap, accepted, lost):
        self.base_cap = cap
        if lost:
            self.age = None
        elif accepted:
            self.age = 0
        elif self.age is not None:
            self.age += 1
        self.alignment = assess(path, index, x, p)
        result = self.release.update(path, index, x, p, cap, accepted, lost)
        if not 0.0 < result <= cap:
            raise ValueError("Recovery must respect the upstream cap")
        return result

    def guide(self, x, p, u, previous, cap, mu):
        self.actions[-1].update(
            **self.alignment, return_tick=-1 if self.age is None else self.age
        )
        if self.guidance is None:
            return u.copy()
        return self.guidance.apply(x, p, u, self.alignment, self.age)


def one(job):
    def make(fault, variant):
        trial = (Route if variant in ("baseline", "stack") else Rejoin)(fault, variant)
        trial.anchor_phase = PHASE.get(job[1], 0)
        return trial

    return run_job(job, make, PREPARED, OUT)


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
        anchor_phase_by_seed={s: PHASE.get(s, 0) for _, s, _, _ in jobs},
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
