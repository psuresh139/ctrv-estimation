"""Matched trials of post-fix steering protection and speed control."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration5"))
import run5
import numpy as np
from drive import assist
from yaw6 import protect, braking_reversal
from pace import Pace
from slowdown import smooth

PHASE = {**run5.PHASE, 6100: 0, 6101: 3, 6102: 5, 6103: 8}
FRESH = [
    ("early" if (seed + i) % 2 == 0 else "late", seed, f)
    for seed in range(6100, 6104)
    for i, f in enumerate(run5.FAULTS)
]
SUITES = {"reference": [(*job, "center") for job in FRESH]}


OLD = [job[:3] for job in run5.SUITES["replay"]]
INCIDENTS = [("early", 5903, f) for f in ("burst", "delayed")] + [
    ("early", 6001, "burst")
]
PILOT = [(c, s, "clean") for c in ("early", "late") for s in (5800, 5801)] + [
    ("early", 5800, "delayed")
]
SUITES["pilot"] = [(*job, "yaw") for job in INCIDENTS] + [
    (*job, "drive") for job in PILOT
]


SUITES["pace"] = [(*job, "pace") for job in PILOT + INCIDENTS]


SUITES["held"] = [(*job, "held") for job in PILOT + INCIDENTS]


SUITES["regression"] = [(*job, "combined") for job in INCIDENTS + OLD]


# Frozen after the yaw regressions, before inspecting fresh outcomes.
SUITES["fresh"] = [(*job, "combined") for job in FRESH]


# Development cases whose saved histories activated the slowdown rule.
BENDS = [
    ("early", 5800, "negative"),
    ("early", 5801, "burst"),
    ("early", 5801, "clean"),
    ("late", 5800, "delayed"),
]
SUITES["bends"] = [(*job, "smooth") for job in BENDS]


SUITES["additional"] = [
    ("early", 6102, "negative", "smooth"),
    ("early", 6103, "delayed", "smooth"),
]


PHASE.update({6200: 1, 6201: 7})
SUITES["validation"] = [
    ("early" if (s + i) % 2 == 0 else "late", s, f, v)
    for s in (6200, 6201)
    for i, f in enumerate(run5.FAULTS)
    for v in ("center", "smooth")
]


# Isolate the late validation failures. Four more draws run both controllers.
PHASE.update({6300: 2, 6301: 4, 6302: 6, 6303: 9})
SUITES["braking"] = [("late", 6201, f, "braking") for f in ("clean", "negative")]
SUITES["confirmation"] = [
    (c, s, f, v)
    for c, s, f in [
        ("early", 6300, "clean"),
        ("late", 6301, "burst"),
        ("early", 6302, "negative"),
        ("late", 6303, "delayed"),
    ]
    for v in ("center", "braking")
]


class Candidate(run5.Rejoin):
    def __init__(self, fault, variant):
        super().__init__(fault, "center")
        self.braking = variant == "braking"
        self.smooth = variant in ("smooth", "braking")
        if self.smooth:
            variant = "combined"
        self.mode = variant
        self.drive = variant in ("drive", "pace", "held", "combined")
        if variant in ("held", "combined"):
            self.later = Pace()
        if variant == "pace":
            self.release = Pace()

    def speed_ceiling(self, result):
        if self.mode == "pace":
            return result
        return super().speed_ceiling(result)

    def govern_belief(self, path, index, x, p, cap, accepted, lost):
        result = super().govern_belief(path, index, x, p, cap, accepted, lost)
        if accepted:
            self.fix_arc = path["arc"][index]
        self.advance = (
            0.0 if self.age is None else float(path["arc"][index] - self.fix_arc)
        )
        if self.mode in ("held", "combined"):
            later = self.later.update(path, index, x, p, cap, accepted, lost)
            if self.age is not None and self.age >= 100 and self.advance >= 45.0:
                result = later
        end = np.searchsorted(path["arc"], path["arc"][index] + 15.0, side="right")
        self.bend = float(np.max(abs(path["curvature"][index:end])))
        if self.smooth:
            self.unsmoothed = result
            if self.age is not None and self.age >= 100 and self.advance >= 45:
                result = smooth(path, index, x, p, result, self.bend)
        return result

    def after_crossing(self, x, p, out, previous, cap, mu):
        d = self.actions[-1]
        if self.smooth:
            d["unsmoothed"] = self.unsmoothed
        d.update(
            after_crossing=out.copy(), advance_m=self.advance, curve_ahead=self.bend
        )
        if self.age is not None and self.mode != "drive":
            out = protect(
                x, p, out, previous, cap, mu, uncertain=self.mode == "combined"
            )
        if self.braking:
            d["before_braking"] = out.copy()
            if self.age is not None:
                out = braking_reversal(x, p, out, previous)
        d["after_protect"] = out.copy()
        if (
            self.drive
            and self.age is not None
            and self.age >= 100
            and self.advance >= 45.0
            and not d["launch"]
        ):
            out = assist(x, p, out, cap, mu, self.alignment, self.bend)
        return out


def one(job):
    def make(fault, variant):
        trial = (run5.Rejoin if variant == "center" else Candidate)(fault, variant)
        trial.anchor_phase = PHASE[job[1]]
        return trial

    return run5.run_job(job, make, run5.PREPARED, run5.OUT)


if __name__ == "__main__":
    run5.run_suite(SUITES, PHASE, one, __doc__)
