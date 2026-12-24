"""Independently rescore the desktop trace archive on the development host."""

import argparse
import csv
import json
from pathlib import Path
import numpy as np

POLICIES = ["mpc", "speed", "uncertainty", "recover", "speed_wheel", "recover_wheel"]
EXTRA = ["uncertainty_wheel", "recover_tight", "recover_tight_wheel"]
CONTRASTS = [
    ("uncertainty_wheel", "uncertainty"),
    ("uncertainty_wheel", "speed_wheel"),
    ("recover_tight", "recover"),
    ("recover_tight", "uncertainty"),
    ("recover_tight_wheel", "recover_tight"),
    ("recover_tight_wheel", "recover_wheel"),
    ("recover_tight_wheel", "uncertainty_wheel"),
    ("recover_tight_wheel", "uncertainty"),
    ("speed", "mpc"),
    ("uncertainty", "speed"),
    ("recover", "speed"),
    ("speed_wheel", "speed"),
    ("recover_wheel", "recover"),
    ("recover_wheel", "speed_wheel"),
]


def check(x, y):
    if x is None or y is None:
        assert x is y
    else:
        np.testing.assert_allclose(x, y, atol=1e-8, rtol=1e-8)


def write(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def geometry(points):
    # Exhaustive projection against every polyline segment.
    ref = np.loadtxt(
        Path(__file__).resolve().parents[1] / "data/cota.csv", delimiter=",", skiprows=1
    )
    seg = np.diff(ref[:, :2], axis=0)
    length = np.linalg.norm(seg, axis=1)
    delta = points[:, None, :] - ref[None, :-1, :2]
    f = np.clip(np.einsum("nji,ji->nj", delta, seg) / length**2, 0.0, 1.0)
    dist = np.linalg.norm(delta - seg * f[..., None], axis=2)
    j = dist[-1].argmin()
    progress = (length[:j].sum() + length[j] * f[-1, j]) / length.sum()
    return dist.min(axis=1), progress, np.linalg.norm(points[-1] - ref[-1, :2])


def audit(row, d, manifest):
    t = d["times"][1:]
    start, duration = manifest["scenarios"][row["case"]]
    missing = (t >= start) & (t < start + duration)
    assert missing.sum() == 100
    np.testing.assert_array_equal(~missing, d["gps"])
    assert len(t) == row["steps"] <= 928
    for field in d.files:
        assert np.isfinite(d[field]).all(), field
    for k in ("commands", "applied_commands"):
        assert np.all(d[k] >= [-5.0 - 1e-8, -np.deg2rad(35) - 1e-8])
        assert np.all(d[k] <= [3.0 + 1e-8, np.deg2rad(35) + 1e-8])
    assert np.min(d["variance"]) >= -1e-9
    x = d["true_states"][1:]
    cross, progress, end = geometry(x[:, :2])
    check(d["cross"], cross)
    check(row["progress_final"], progress)
    assert row["completed"] == bool(end <= 5 and progress >= 0.98)
    check(row["cross_track_rmse_m"], np.sqrt(np.mean(cross**2)))
    error = np.linalg.norm(x[:, :2] - d["estimated_states"][1:, :2], axis=1)
    check(row["outage_pos_rmse_m"], np.sqrt(np.mean(error[missing] ** 2)))
    gps_return = np.flatnonzero(~missing & (t >= start + duration) & ~d["gated"])
    first = int(gps_return[0]) if gps_return.size else len(t)
    check(row["first_fix_s"], t[first] - start - duration if first < len(t) else None)
    stable = next(
        (
            t[i] - start - duration
            for i in range(first, len(t) - 19)
            if max(error[i : i + 20]) <= 2 and max(cross[i : i + 20]) <= 2
        ),
        None,
    )
    check(row["stable_s"], stable)
    flags = [
        "speed",
        "yaw_rate",
        "yaw_acceleration",
        "longitudinal_acceleration",
        "lateral_acceleration",
        "steering",
        "steering_rate",
    ]
    violation = np.logical_or.reduce([d[k] for k in flags])
    check(row["physical_pct"], 100 * violation.mean())
    check(
        row["physical_distance_pct"],
        100
        * np.average(
            violation,
            weights=np.linalg.norm(np.diff(d["true_states"][:, :2], axis=0), axis=1),
        ),
    )
    check(row["solver_fallback_pct"], 100 * d["fallback"].mean())
    check(row["lateral_excess_mps"], np.maximum(abs(d["lateral"]) - 3, 0).sum() * 0.1)
    assert row["success"] == bool(
        row["completed"] and not violation.any() and cross.max() <= 5
    )
    check(row["first_physical_s"], t[violation][0] if violation.any() else None)
    check(
        row["reanchors"],
        int(row["policy"].startswith("recover") and first < len(t) - 1),
    )
    row["outage_physical_pct"] = 100 * violation[missing].mean()
    row["loss_through_10s_after_physical_pct"] = (
        100 * violation[(t >= start) & (t < start + duration + 10)].mean()
    )
    row["outage_mean_speed_mps"] = np.hypot(x[missing, 2], x[missing, 5]).mean()
    row["duration_s"] = t[-1]
    row["rewound_steps"] = int(max(0, -np.diff(d["indices"]).min()))


def read_runs(folder, expected):
    manifest = json.loads((folder / "manifest.json").read_text())
    jobs = manifest["jobs"]
    assert len(jobs) == expected and len(set(map(tuple, jobs))) == expected
    rows = []
    for case, seed, policy in jobs:
        name = f"{case}-{seed}-{policy}"
        row = json.loads((folder / (name + ".json")).read_text())
        assert [row[k] for k in ["case", "seed", "policy"]] == [case, seed, policy]
        assert not row["error"], row["error"]
        with np.load(folder / (name + ".npz"), allow_pickle=False) as d:
            audit(row, d, manifest)
        rows.append(row)
    return rows, manifest


def main(folder, out, extra):
    rows, manifest = read_runs(folder, 36)
    policies = POLICIES
    if extra:
        more, extra_manifest = read_runs(extra, 18)
        for key in (
            "numpy",
            "scipy",
            "osqp",
            "scenarios",
            "filter",
            "mu",
            "dt",
            "prediction",
            "horizon",
            "wheel_sigma",
        ):
            assert manifest[key] == extra_manifest[key]
        manifest["extension"] = extra_manifest
        rows += more
        policies = POLICIES + EXTRA
    assert {(r["policy"], r["case"], r["seed"]) for r in rows} == {
        (p, c, s)
        for p in policies
        for c in ("early", "late")
        for s in range(5400, 5403)
    }
    out.mkdir(parents=True, exist_ok=True)
    write(out / "runs.csv", rows)
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2))
    keys = [
        "outage_pos_rmse_m",
        "cross_track_rmse_m",
        "post_cross_rmse_m",
        "max_cross_m",
        "physical_pct",
        "physical_distance_pct",
        "outage_physical_pct",
        "loss_through_10s_after_physical_pct",
        "outage_mean_speed_mps",
        "lateral_excess_mps",
        "solver_fallback_pct",
        "duration_s",
        "controller_time_p95_ms",
        "deadline_miss_pct",
        "full_step_p95_ms",
        "nees_normalized_mean",
        "offtrack_s",
    ]
    stats = []
    differences = []
    for case in ["all", "early", "late"]:
        selected = [r for r in rows if case == "all" or r["case"] == case]
        blocks = {
            p: {(r["case"], r["seed"]): r for r in selected if r["policy"] == p}
            for p in policies
        }
        for p, block in blocks.items():
            vals = list(block.values())
            recovered = [r["stable_s"] for r in vals if r["stable_s"] is not None]
            summary = dict(
                case=case,
                policy=p,
                n=len(vals),
                completed=sum(r["completed"] for r in vals),
                strict=sum(r["success"] for r in vals),
                recovered=len(recovered),
                recovered_median_s=np.median(recovered) if recovered else None,
                **{k: np.mean([r[k] for r in vals]) for k in keys},
            )
            stats.append(summary)
        for a, b in CONTRASTS:
            if a not in blocks:
                continue
            assert blocks[a].keys() == blocks[b].keys()
            for k in keys + ["completed", "stable_s"]:
                diffs = [
                    float(blocks[a][i][k]) - float(blocks[b][i][k])
                    for i in blocks[a]
                    if None not in (blocks[a][i][k], blocks[b][i][k])
                ]
                if diffs:
                    differences.append(
                        dict(
                            case=case,
                            contrast=a + " minus " + b,
                            metric=k,
                            n=len(diffs),
                            mean=np.mean(diffs),
                            min=min(diffs),
                            max=max(diffs),
                            lower=sum(x < 0 for x in diffs),
                        )
                    )
    write(out / "summary.csv", stats)
    write(out / "paired.csv", differences)
    print(
        "Verified",
        len(rows),
        "traces. First physical exit times:",
        sorted(
            set(
                r["first_physical_s"] for r in rows if r["first_physical_s"] is not None
            )
        ),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--extension", type=Path)
    a = parser.parse_args()
    main(a.folder, a.out, a.extension)
