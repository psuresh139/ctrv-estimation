"""Check the scope of the bend probe and label each reused or rerun case."""

import csv, sys
from pathlib import Path
import numpy as np
from check6 import aggregate, write
from ctrv.vehicle_control import build_vehicle_path
from ctrv.simulation import prepare_reference


def activation(d, cap, path):
    idx = d["indices"]
    x = d["estimated_states"][:-1]
    arc = path["arc"]
    speed = path["states"][:, 2]
    minimum = np.array(
        [min(speed[k : np.searchsorted(arc, arc[k] + 12, side="right")]) for k in idx]
    )
    active = (
        (d["return_tick"] >= 100)
        & (d["advance_m"] >= 45)
        & (d["curve_ahead"] > 0.015)
        & (x[:, 6] < -0.5)
        & (x[:, 2] + 2 * np.sqrt(d["variance"][:-1, 2]) < minimum)
        & (minimum >= 3)
        & (speed[idx] - minimum > 0.25)
        & (cap > minimum)
    )
    return np.where(active, minimum, cap)


def collect(raw, tables):
    path = build_vehicle_path(prepare_reference()[0])

    def load(name, variant):
        with (tables / name / "runs.csv").open() as f:
            return {
                (r["case"], r["seed"], r["fault"]): r
                for r in csv.DictReader(f)
                if r["variant"] == variant
            }

    def trace(r, job):
        return np.load(
            raw / r["source"] / ("-".join((*job, r["variant"])) + ".npz"),
            allow_pickle=False,
        )

    # Test whether the final braking step could affect any earlier result.
    trajectories = {}
    for name, variant in [
        ("regression", "combined"),
        ("fresh", "combined"),
        ("bends", "smooth"),
        ("additional", "smooth"),
        ("validation", "smooth"),
    ]:
        trajectories.update(load(name, variant))
    assert len(trajectories) == 43
    scoped = []
    for job, r in sorted(trajectories.items()):
        with trace(r, job) as d:
            x = d["estimated_states"][:-1]
            sd = np.sqrt(d["variance"][:-1])
            u = d["after_protect"][:, 1]
            s = np.sign(u)
            prev = np.r_[0.0, d["commands"][:-1, 1]]
            ix = (
                (d["return_tick"] >= 0)
                & (x[:, 6] <= -1)
                & (x[:, 2] + 2 * sd[:, 2] >= 8)
                & (s * (u - x[:, 7]) > 0.06)
                & (s * prev <= 0)
                & (s * x[:, 4] < -sd[:, 4])
                & (s * x[:, 7] < 0)
            )
            ticks = np.flatnonzero(ix)
            assert bool(len(ticks)) == (
                job in [("late", "6201", "clean"), ("late", "6201", "negative")]
            )
            scoped.append(
                dict(
                    case=job[0],
                    seed=job[1],
                    fault=job[2],
                    source=r["source"],
                    first_tick=ticks[0] if len(ticks) else "",
                )
            )
    write(tables / "braking_scope.csv", scoped)

    for batch, recheck in [("regression", "bends"), ("fresh", "additional")]:
        pairs = []
        trial = load(batch, "combined")
        replay = load(recheck, "smooth")
        assert set(replay) <= set(trial)
        for job, r in trial.items():
            with trace(r, job) as d:
                cap = d["speed_caps"]
                changed = np.flatnonzero(activation(d, cap, path) != cap)
                assert bool(len(changed)) == (job in replay)
            if job in replay:
                r = replay[job]
                with trace(r, job) as d:
                    expected = activation(d, d["unsmoothed"], path)
                    np.testing.assert_allclose(
                        d["speed_caps"], expected, atol=1e-12, rtol=0
                    )
                    assert np.flatnonzero(expected != d["unsmoothed"])[0] == changed[0]
            if batch == "regression" and int(job[1]) >= 5900:
                continue
            pairs.append(
                dict(
                    r,
                    origin="rerun" if job in replay else "unchanged",
                    first_bend_tick=int(changed[0]) if len(changed) else "",
                )
            )
        assert len(pairs) == 16
        write(tables / recheck / "composite.csv", pairs)
        for r in pairs:
            r["variant"] = "composite"
            for k in ("completed", "success"):
                r[k] = r[k] == "True"
            for k in tuple(r):
                if (
                    k
                    not in (
                        "case",
                        "seed",
                        "fault",
                        "variant",
                        "origin",
                        "source",
                        "completed",
                        "success",
                    )
                    and r[k]
                ):
                    r[k] = float(r[k])
        stats = list(aggregate(pairs))
        write(tables / recheck / "composite_summary.csv", stats)
        print(batch, len(replay), "replayed", stats[0])


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Assertions required")
    collect(*map(Path, sys.argv[1:]))
