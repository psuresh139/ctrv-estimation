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


SUITES["guard"] = [(*job, "guard") for job in SCENARIOS]
SUITES["prior"] = [(*job[:3], "guard") for job in SUITES["replay"]]
# Untouched validation with the same phase design on an additional two seeds.
PHASE.update({6000: 2, 6001: 8})
SUITES["validation"] = [
    ("early" if (s + i) % 2 == 0 else "late", s, f, v)
    for s in (6000, 6001)
    for i, f in enumerate(FAULTS)
    for v in ("stack", "guard")
]


# Targeted replay of the only guarded case with a confirmed steered stop.
SUITES["center"] = [("early", 5800, "delayed", "center")]


def crossing(x, p, u):
    """Avoid a large demand jump across neutral before yaw changes sign."""
    out = u.copy()
    sign = np.sign(u[1])
    if (
        x[2] + 2 * np.sqrt(p[2, 2]) >= 8.0
        and sign * x[4] < -0.04
        and sign * x[7] <= 0.0
        and sign * (u[1] - x[7]) > 0.04
    ):
        out[1] = x[7] + sign * 0.04
    return out


class Rejoin(Route):
    def __init__(self, fault, variant):
        super().__init__(fault, "stack")
        self.center = variant == "center"
        self.protected = variant in ("guard", "center")
        self.stop_count = self.center_left = 0
        self.center_armed = True
        if self.protected:
            variant = WINNER
        self.release = Release()
        self.guidance = Guidance(GAINS[variant]) if variant in GAINS else None
        self.age = None

    def speed_ceiling(self, result):
        return min(result, 12.5)

    def after_crossing(self, x, p, out, previous, cap, mu):
        return out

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
        if self.protected and self.age is not None:
            # Leave headroom for speed error and actuator lag on fast straights.
            result = self.speed_ceiling(result)
        if not 0.0 < result <= cap:
            raise ValueError("Recovery must respect the upstream cap")
        return result

    def guide(self, x, p, u, previous, cap, mu):
        self.actions[-1].update(
            **self.alignment, return_tick=-1 if self.age is None else self.age
        )
        if self.guidance is None:
            return u.copy()
        out = self.guidance.apply(x, p, u, self.alignment, self.age)
        if self.protected:
            self.actions[-1]["before_crossing"] = out.copy()
            if self.age is not None:
                out = crossing(x, p, out)
            out = self.after_crossing(x, p, out, previous, cap, mu)
        if self.center:
            self.actions[-1]["before_center"] = out.copy()
            # Continuous-motion synthetic course only. A stopped car can keep
            # asking for a tight turn while the restart logic waits for straight
            # wheels. Preserve braking and let the original guard decide launch.
            if x[2] >= 2.0:
                self.center_armed = True
            stopped = (
                self.age is not None
                and cap >= 3
                and mu >= 0.5
                and abs(x[2]) < 0.25
                and p[2, 2] <= 0.09
                and p[0, 0] + p[1, 1] <= 1.0
                and abs(x[4]) < 0.12
                and abs(x[5]) < 0.25
                and out[0] < -0.5
            )
            if not stopped:
                self.center_left = 0
            self.stop_count = (
                self.stop_count + 1 if stopped and abs(x[7]) >= 0.15 else 0
            )
            if self.center_armed and self.stop_count >= 5:
                self.center_left = 20
                self.center_armed = False
            if self.center_left:
                out[1] = x[7] + np.clip(-x[7], -0.06, 0.06)
                self.center_left -= 1
        return out


def one(job):
    def make(fault, variant):
        trial = (Route if variant in ("baseline", "stack") else Rejoin)(fault, variant)
        trial.anchor_phase = PHASE.get(job[1], 0)
        return trial

    return run_job(job, make, PREPARED, OUT)


def run_suite(suites, phases, worker, description):
    global PREPARED, OUT
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("suite", choices=suites)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    jobs = suites[args.suite]
    OUT = args.out
    OUT.mkdir(parents=True, exist_ok=False)
    manifest = dict(
        commit=os.environ["REVISION"],
        jobs=jobs,
        suite=args.suite,
        anchor_sd_mps=0.15,
        anchor_period_ticks=10,
        anchor_phase_by_seed={s: phases[s] for _, s, _, _ in jobs},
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
        results = list(pool.map(worker, jobs))
    if not all(results):
        raise SystemExit("Incomplete run")


if __name__ == "__main__":
    run_suite(SUITES, PHASE, one, __doc__)
