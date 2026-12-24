"""Rescore traces, verify pairing, and separate startup from later violations."""

from pathlib import Path
import argparse
import csv
import json
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from audit import audit, check

FLAGS = "speed yaw_rate yaw_acceleration longitudinal_acceleration lateral_acceleration steering steering_rate".split()
KEYS = "case seed fault variant".split()
METRICS = "outage_pos_rmse_m cross_track_rmse_m physical_pct physical_ticks initial_ticks release_ticks initial_peak_mps2 lateral_excess_mps max_cross_m offtrack_s speed_coverage_pct speed_normalized_mse duration_s".split()


def score_trace(r, d):
    k = np.flatnonzero(~d["gps"]) + 1
    vx = d["true_states"][k, 2]
    q = (d["estimated_states"][k, 2] - vx) / np.sqrt(d["variance"][k, 2])
    violated = np.any([d[f] for f in FLAGS], axis=0)
    check(r["max_cross_m"], d["cross"].max())
    check(r["offtrack_s"], (d["cross"] > 5).sum() * 0.1)
    assert len(k) == 100
    check(r["full_step_p95_ms"], np.percentile(d["loop_times"], 95) * 1000.0)
    r.update(
        physical_ticks=int(violated.sum()),
        initial_ticks=int(violated[:10].sum()),
        release_ticks=int(violated[10:20].sum()),
        initial_peak_mps2=max(abs(d["lateral"][:10])),
        speed_coverage_pct=100 * np.mean(abs(q) <= 1.959964),
        speed_normalized_mse=np.mean(q * q),
        full_step_miss_pct=100 * np.mean(d["loop_times"] > 0.1),
        burst_speed_coverage_pct=(
            100 * np.mean(abs(q[30:35]) <= 1.959964) if r["fault"] == "burst" else None
        ),
        launch_ticks=0,
        modified_ticks=0,
        rejected=0,
        downweighted=0,
        burst_rejected=0,
        first_launch_s=None,
    )
    if r["variant"] == "legacy":
        return
    shift = np.zeros(100)
    if r["fault"] == "burst":
        shift[30:35] = 4.0
    if r["fault"] == "bias":
        shift[:] = 0.4
    np.testing.assert_array_equal(d["shift"], shift)
    # Replay only the independent speed noise stream, never the simulation.
    draws = np.random.default_rng(np.random.SeedSequence([r["seed"], 41209])).normal(
        0, 0.2, len(violated)
    )
    np.testing.assert_allclose(
        d["wheel_reading"] - vx - shift, draws[k - 1], atol=1e-12, rtol=0.0
    )
    w = d["weight"]
    target = np.ones(100)
    if r["variant"] == "robust":
        z = np.sqrt(d["nis"])
        target = (1 + np.cos(np.pi * np.clip((z - 3) / 2, 0, 1))) / 2
    np.testing.assert_allclose(w, target, atol=1e-14)
    np.testing.assert_array_equal(
        d["modified"], np.any(d["commands"] != d["request"], axis=1)
    )
    np.testing.assert_array_equal(
        d["startup"], (np.arange(len(violated)) < 10) & (r["variant"] != "stall")
    )
    assert np.all(~d["modified"] | d["launch"] | d["startup"])
    a = np.flatnonzero(d["launch"])
    r.update(
        rejected=int((w == 0).sum()),
        downweighted=int(((w > 0) & (w < 1)).sum()),
        burst_rejected=int(((w == 0) & (shift == 4)).sum()),
        launch_ticks=len(a),
        first_launch_s=d["times"][a[0]] if len(a) else None,
        modified_ticks=int(d["modified"].sum()),
    )


def write(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def rescore(folder, archived, out):
    if not __debug__:
        raise RuntimeError("Verification requires Python assertions")
    m = json.loads((folder / "manifest.json").read_text())
    assert m["scenarios"]["early"] == [5, 10] and m["scenarios"]["late"] == [15, 10]
    expected = {
        ("early", 5401, "clean", v) for v in ("legacy", "stall", "guard", "robust")
    }
    for seed in range(5600, 5604):
        case = "early" if seed < 5602 else "late"
        expected.add((case, seed, "clean", "legacy"))
        expected.update(
            (case, seed, f, v)
            for f in ("clean", "burst", "bias")
            for v in ("guard", "robust")
        )
    assert len(m["jobs"]) == 32 and set(map(tuple, m["jobs"])) == expected
    rows = []
    for job in m["jobs"]:
        tag = "-".join(map(str, job))
        r = json.loads((folder / (tag + ".json")).read_text())
        assert (
            [r[k] for k in KEYS] == job
            and r["policy"] == "recover_tight_wheel"
            and r["error"] is None
        )
        with np.load(folder / (tag + ".npz"), allow_pickle=False) as d:
            audit(r, d, m)
            score_trace(r, d)
        rows.append(r)
    with np.load(archived / "early-5401-recover_tight_wheel.npz") as old, np.load(
        folder / "early-5401-clean-legacy.npz"
    ) as base, np.load(folder / "early-5401-clean-stall.npz") as stall:
        i = int(np.flatnonzero(stall["launch"])[0])
        assert i == 543
        for key in (
            "commands",
            "applied_commands",
            "true_states",
            "estimated_states",
            "variance",
        ):
            np.testing.assert_array_equal(old[key], base[key])
            n = i + int("commands" not in key)
            np.testing.assert_array_equal(base[key][:n], stall[key][:n])
        np.testing.assert_array_equal(
            stall["request"][: i + 1], base["commands"][: i + 1]
        )
        print(
            "Replay verified. First intervention",
            i,
            stall["request"][i],
            stall["commands"][i],
        )
    groups = []
    for f, v in sorted({(r["fault"], r["variant"]) for r in rows if r["seed"] != 5401}):
        rs = [
            r
            for r in rows
            if r["seed"] != 5401 and (r["fault"], r["variant"]) == (f, v)
        ]
        assert len(rs) == 4
        groups.append(
            dict(
                fault=f,
                variant=v,
                n=len(rs),
                **{
                    k: sum(r[k] for r in rs)
                    for k in (
                        "completed",
                        "success",
                        "launch_ticks",
                        "rejected",
                        "downweighted",
                        "burst_rejected",
                    )
                },
                **{k: np.mean([r[k] for r in rs]) for k in METRICS}
            )
        )
    out.mkdir(parents=True, exist_ok=False)
    write(out / "runs.csv", rows)
    write(out / "summary.csv", groups)
    (out / "manifest.json").write_text(json.dumps(m, indent=2) + "\n")
    print(len(rows), "verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("folder", "archived", "out"):
        parser.add_argument(key, type=Path)
    rescore(**vars(parser.parse_args()))
