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

PHASE = {5900: 1, 5901: 4, 5902: 6, 5903: 9}
FAULTS = ("clean", "burst", "negative", "delayed")
# Every seed gets all faults and both outage windows. Each fault is early twice.
SCENARIOS = [
    ("early" if (s + i) % 2 == 0 else "late", s, f)
    for s in PHASE
    for i, f in enumerate(FAULTS)
]
SUITES = {"reference": [(*job, v) for job in SCENARIOS for v in ("baseline", "stack")]}


def one(job):
    def make(fault, variant):
        trial = Route(fault, variant)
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
