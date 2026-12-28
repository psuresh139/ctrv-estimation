"""The limited setup must keep the vehicle inside its limits, over many seeds."""

import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from bench import Track, metrics
import lab

SEEDS = range(2000, 2060)


def run(name, case, limited):
    track = Track(name)
    rows = []
    for seed in SEEDS:
        d = lab.disturbances(len(track.path) - 1, seed, case, odometry=limited)
        trace = lab.simulate(track.path, track.gains[1], d, "ekf", 2, limited=limited)
        rows.append(metrics(track, trace))
    return {k: np.mean([r[k] for r in rows]) for k in ("completed", "on_track")} | {
        k: np.array([r[k] for r in rows])
        for k in ("commanded_violation_pct", "lateral_peak_mps2", "strict_commanded")
    }


# The check has to be able to fail: the original setup breaks a limit often.
before = run("slalom", "nominal", False)
assert before["commanded_violation_pct"].mean() > 25, before
for case in ("nominal", "gps_loss_10s", "blackout_10s", "gps_outliers"):
    after = run("slalom_reserve", case, True)
    assert after["completed"] >= 0.95 and after["on_track"] >= 0.95, (case, after)
    assert after["commanded_violation_pct"].mean() < 0.5, (case, after)
    assert after["commanded_violation_pct"].max() < 5, (case, after)
    assert np.median(after["lateral_peak_mps2"]) < 3, (case, after)
    assert after["strict_commanded"].mean() > 0.6, (case, after)
print("Vehicle limit checks passed")
