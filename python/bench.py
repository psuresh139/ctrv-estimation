"""Paired development study. One row per run. No selection on completion."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import json
import platform
from pathlib import Path
from time import perf_counter
import numpy as np
from scipy.spatial import cKDTree
import scipy
import lab


class Track:
    def __init__(self, name):
        self.name = name
        self.path = lab.route(name)
        self.gains = {r: lab.design(self.path, r) for r in (1, 4)}
        self.xy = self.path[:, :2]
        self.vectors = np.diff(self.xy, axis=0)
        self.lengths = np.linalg.norm(self.vectors, axis=1)
        self.arc = np.r_[0.0, self.lengths.cumsum()]
        self.tree = cKDTree(self.xy)

    def project(self, xy):
        # Original nearest-vertex +/- two segment rule, with an exact fallback
        # when a distant segment could beat the local projection.
        d, i = self.tree.query(xy)
        candidates = np.clip(i[:, None] + np.arange(-2, 2), 0, len(self.vectors) - 1)

        def distances(points, idx):
            offset = points[:, None, :] - self.xy[idx]
            v = self.vectors[idx]
            f = np.clip(np.sum(offset * v, axis=2) / self.lengths[idx] ** 2, 0, 1)
            e = offset - f[:, :, None] * v
            return np.sum(e * e, axis=2), self.arc[idx] + f * self.lengths[idx]

        err, arc = distances(xy, candidates)
        best = err.argmin(axis=1)
        rows = np.arange(len(xy))
        e, s = err[rows, best], arc[rows, best]
        # A closest segment has an endpoint within sqrt(e+Lmax^2/4).
        # Compare the nearest excluded vertex distance via six closest vertices.
        dist, idx = self.tree.query(xy, k=6)
        outside = np.abs(idx - i[:, None]) > 1
        lower = np.min(np.where(outside, dist, np.inf), axis=1)
        maybe = lower**2 <= e + 0.25 * self.lengths.max() ** 2
        if maybe.any():
            all_e, all_s = distances(xy[maybe], np.arange(len(self.vectors))[None, :])
            j = all_e.argmin(axis=1)
            e[maybe] = all_e.min(axis=1)
            s[maybe] = all_s[np.arange(len(j)), j]
        return np.sqrt(e), s / self.arc[-1]


def rms2(err):
    return np.sqrt(np.mean(np.sum(err**2, axis=1))) if len(err) else None


def wheel_angle(speed, yaw_rate):
    return np.arctan(2.7 * yaw_rate / np.maximum(0.1, speed))


def metrics(track, trace):
    x = trace["truth"]
    e = x - trace["estimate"]
    e[:, 3] = (e[:, 3] + np.pi) % (2 * np.pi) - np.pi
    p = trace["p"]
    if not np.isfinite(p).all() or not np.allclose(
        p, p.transpose(0, 2, 1), atol=1e-10, rtol=0
    ):
        raise ValueError("invalid covariance")
    np.linalg.cholesky(p)
    nees = (e * np.linalg.solve(p, e[..., None])[..., 0]).sum(axis=1)
    y = trace["z"]
    gps = np.isfinite(y[:, 0])
    observed = trace["dof"] > 0
    u = trace["u"]
    if not ((u >= [-5, -1.5]) & (u <= [3, 1.5])).all():
        raise ValueError("control bounds")
    cross, progress = track.project(x[:, :2])
    end = np.linalg.norm(x[-1, :2] - track.xy[-1])
    v, w = x[:, 2], x[:, 4]
    v0, w0 = track.path[0, [2, 4]]
    before_v, before_w = np.r_[v0, v[:-1]], np.r_[w0, w[:-1]]
    steering = wheel_angle(np.r_[v0, v], np.r_[w0, w])
    # The steering change the controller asked for, without the random kick to
    # speed and yaw rate that the simulator adds afterwards.
    asked = wheel_angle(before_v + 0.1 * u[:, 0], before_w + 0.1 * u[:, 1])
    lateral = abs(v * w)
    excess = np.maximum(lateral - 3, 0.0)
    over = dict(
        speed=v > 15 + 1e-8,
        yaw_rate=abs(w) > 0.6 + 1e-8,
        lateral=lateral > 3 + 1e-8,
        steering=abs(steering[1:]) > np.deg2rad(35) + 1e-8,
    )
    state = np.any(list(over.values()), axis=0)
    over["steering_rate"] = abs(np.diff(steering)) / 0.1 > np.deg2rad(45) + 1e-8
    over["commanded_steering_rate"] = (
        abs(asked - steering[:-1]) / 0.1 > np.deg2rad(45) + 1e-8
    )
    violation = state | over["steering_rate"]
    commanded = state | over["commanded_steering_rate"]
    done = progress[-1] >= 0.98 and end <= 5
    # Missing samples interrupt a run of rejected GPS measurements.
    breaks = np.flatnonzero(np.r_[True, ~(gps & trace["rejected"]), True])
    return dict(
        max_gps_rejection_s=0.1 * (np.diff(breaks).max() - 1),
        position_rmse_m=rms2(e[:, :2]),
        on_gps_rmse_m=rms2(e[gps, :2]),
        raw_gps_rmse_m=rms2(y[gps, :2] - x[gps, :2]),
        outage_rmse_m=rms2(e[~gps, :2]),
        position_peak_m=np.linalg.norm(e[:, :2], axis=1).max(),
        missing=int((~gps).sum()),
        nees_per_dim=nees.mean() / 5,
        nis_per_dim=np.mean(trace["nis"][observed] / trace["dof"][observed]),
        rejected_pct=100 * trace["rejected"][observed].mean(),
        cross_rmse_m=np.sqrt(np.mean(cross**2)),
        cross_p95_m=np.percentile(cross, 95),
        cross_max_m=max(cross),
        endpoint_m=end,
        progress=progress[-1],
        completed=int(done),
        on_track=int(max(cross) <= 5),
        strict=int(done and max(cross) <= 5 and not violation.any()),
        strict_commanded=int(done and max(cross) <= 5 and not commanded.any()),
        violation_pct=100 * violation.mean(),
        commanded_violation_pct=100 * commanded.mean(),
        **{f"{k}_violation_pct": 100 * x.mean() for k, x in over.items()},
        lateral_excess_integral_mps=0.1 * sum(excess),
        lateral_peak_mps2=max(lateral),
        clipped_pct=100 * (abs(u - trace["raw"]) > 1e-10).any(axis=1).mean(),
        accel_rms_mps2=np.sqrt(np.mean(u[:, 0] ** 2)),
        yaw_accel_rms_radps2=np.sqrt(np.mean(u[:, 1] ** 2)),
    )


def block(job):
    track, case, seed, split, limited = job
    d = lab.disturbances(len(track.path) - 1, seed, case, odometry=limited)
    rows = []
    fixed = None
    for mode in ("replay", "feedback"):
        for method in ("ekf", "ukf"):
            for setting in (0, 1):
                replay = mode == "replay"
                gate = (1 + setting) if split else (int(setting) if replay else 1)
                effort = 1 if split or replay or not setting else 4
                args = dict(
                    route=track.name,
                    case=case,
                    seed=seed,
                    mode=mode,
                    method=method,
                    gate=int(gate),
                    effort=effort,
                )
                try:
                    trace = lab.simulate(
                        track.path,
                        track.gains[effort],
                        d,
                        method,
                        gate,
                        replay,
                        limited=limited,
                    )
                    if replay:
                        if fixed is None:
                            fixed = trace
                        for key in ("truth", "u", "z"):
                            if not np.array_equal(
                                trace[key], fixed[key], equal_nan=True
                            ):
                                raise ValueError("replay changed")
                    rows.append(dict(**args, **metrics(track, trace), failure=""))
                except Exception as e:
                    rows.append(dict(**args, failure=repr(e)))
    return rows


def write_csv(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for r in rows for k in r))
        )
        w.writeheader()
        w.writerows(rows)


def summarize(rows, folder):
    groups = {}
    keys = ["route", "case", "mode", "method", "gate", "effort"]
    for r in rows:
        groups.setdefault(tuple(r[k] for k in keys), {})[r["seed"]] = r
    summaries = []
    contrasts = []
    rng = np.random.default_rng(20261224)
    for key, group in groups.items():
        info = dict(zip(keys, key))
        values = list(group.values())
        means = {
            k: np.mean([r[k] for r in values])
            for k in values[0]
            if k not in keys + ["seed", "failure"] and values[0][k] is not None
        }
        summaries.append(
            dict(
                **info,
                n=len(values),
                **means,
                run_p95_cross_rmse_m=np.percentile(
                    [r["cross_rmse_m"] for r in values], 95
                ),
            )
        )
        route, case, mode, method, g, r = key
        comparisons = []
        if g == 2:
            comparisons.append(
                (
                    "split_minus_joint",
                    group,
                    groups[route, case, mode, method, 1, r],
                    (
                        ["position_rmse_m", "outage_rmse_m", "max_gps_rejection_s"]
                        if mode == "replay"
                        else [
                            "cross_rmse_m",
                            "completed",
                            "violation_pct",
                            "commanded_violation_pct",
                            "max_gps_rejection_s",
                        ]
                    ),
                )
            )
        if mode == "replay" and g == 1 and (route, case, mode, method, 0, r) in groups:
            comparisons.append(
                (
                    "gate_minus_no_gate",
                    group,
                    groups[route, case, mode, method, 0, r],
                    ["position_rmse_m", "on_gps_rmse_m", "outage_rmse_m"],
                )
            )
        if mode == "feedback" and r == 4:
            comparisons.append(
                (
                    "4R_minus_R",
                    group,
                    groups[route, case, mode, method, g, 1],
                    [
                        "cross_rmse_m",
                        "violation_pct",
                        "commanded_violation_pct",
                        "completed",
                        "lateral_excess_integral_mps",
                        "clipped_pct",
                    ],
                )
            )
        if method == "ukf" and g and r == 1:
            comparisons.append(
                (
                    "ukf_minus_ekf",
                    group,
                    groups[route, case, mode, "ekf", g, r],
                    (
                        ["position_rmse_m", "outage_rmse_m"]
                        if mode == "replay"
                        else [
                            "cross_rmse_m",
                            "completed",
                            "violation_pct",
                            "commanded_violation_pct",
                        ]
                    ),
                )
            )
        for label, a, b, fields in comparisons:
            assert a.keys() == b.keys()
            idx = rng.integers(len(a), size=(5000, len(a)))
            for field in fields:
                if values[0][field] is None:
                    continue
                diff = np.array([a[s][field] - b[s][field] for s in sorted(a)])
                lo, hi = np.percentile(diff[idx].mean(axis=1), [2.5, 97.5])
                contrasts.append(
                    dict(
                        **info,
                        contrast=label,
                        metric=field,
                        n=len(diff),
                        delta=diff.mean(),
                        lo95=lo,
                        hi95=hi,
                    )
                )
    write_csv(folder / "summary.csv", summaries)
    write_csv(folder / "paired.csv", contrasts)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("output", type=Path)
    cli.add_argument("--start", type=int, default=2000)
    cli.add_argument("--seeds", type=int, default=40)
    cli.add_argument("--workers", type=int, default=3)
    cli.add_argument(
        "--split",
        action="store_true",
        help="compare joint gating to trusted compass + conditional GPS gate",
    )
    cli.add_argument(
        "--baseline",
        action="store_true",
        help="original route and sensors, with inputs clipped but no limit handling",
    )
    args = cli.parse_args()
    if min(args.seeds, args.workers) < 1 or args.start < 0:
        cli.error("positive counts and nonnegative seeds required")
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    files = [
        f
        for directory in ("data", "include", "src", "python")
        for f in (lab.ROOT / directory).rglob("*")
        if f.suffix in (".csv", ".cpp", ".hpp", ".py")
    ] + [lab.ROOT / "CMakeLists.txt"]
    meta = dict(
        split=args.split,
        baseline=args.baseline,
        start=args.start,
        seeds=args.seeds,
        workers=args.workers,
        platform=platform.platform(),
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        files={
            str(f.relative_to(lab.ROOT)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in sorted(files)
        },
        library_sha256=hashlib.sha256(Path(lab.lib._name).read_bytes()).hexdigest(),
    )
    start = perf_counter()
    jobs = [
        (t, c, s, args.split, not args.baseline)
        for t in (Track("slalom" if args.baseline else "slalom_reserve"),)
        for c in lab.CASES
        for s in range(args.start, args.start + args.seeds)
    ]
    with ThreadPoolExecutor(args.workers) as pool:
        rows = [r for batch in pool.map(block, jobs) for r in batch]
    failures = sum(bool(r["failure"]) for r in rows)
    meta.update(runs=len(rows), failures=failures, wall_s=perf_counter() - start)
    write_csv(out / "runs.csv", rows)
    (out / "manifest.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(
        len(rows), "runs,", failures, "failures,", round(meta["wall_s"], 2), "seconds"
    )
    if failures:
        raise RuntimeError("inspect runs.csv before summarizing")
    summarize(rows, out)


if __name__ == "__main__":
    main()
