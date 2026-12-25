"""Matched trials of post-fix steering protection and speed control."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration5"))
import run5

PHASE = {**run5.PHASE, 6100: 0, 6101: 3, 6102: 5, 6103: 8}
FRESH = [
    ("early" if (seed + i) % 2 == 0 else "late", seed, f)
    for seed in range(6100, 6104)
    for i, f in enumerate(run5.FAULTS)
]
SUITES = {"reference": [(*job, "center") for job in FRESH]}


def one(job):
    def make(fault, variant):
        trial = run5.Rejoin(fault, variant)
        trial.anchor_phase = PHASE[job[1]]
        return trial

    return run5.run_job(job, make, run5.PREPARED, run5.OUT)


if __name__ == "__main__":
    run5.run_suite(SUITES, PHASE, one, __doc__)
