"""Paired 10 Hz bicycle MPC experiment. Use a fresh output path for every suite."""

import os, sys, json, platform, traceback, argparse
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter
from itertools import product
import numpy as np
import scipy, osqp
from ctrv.simulation import prepare_reference, SensorScenario
from ctrv.vehicle_control import build_vehicle_path
from ctrv.vehicle_simulation import run_vehicle_simulation as reference
from sim import run_vehicle_simulation as simulate
from policy import Recovery

CASES = {"early": (5.0, 10.0), "late": (15.0, 10.0), "nominal": (15.0, 0.0)}
POLICIES = ["mpc", "speed", "uncertainty", "recover", "speed_wheel", "recover_wheel"]


def fixture():
    ref = prepare_reference()[0]
    return ref, build_vehicle_path(ref)


def first_time(mask, t):
    return float(t[mask][0]) if mask.any() else None


def score(r):
    t = r["times"][1:]
    x = r["true_states"][1:]
    cross = r["cross"]
    error = np.linalg.norm((x - r["estimated_states"][1:])[:, :2], axis=1)
    mask = ~r["gps"]
    gated = np.array([e["gated"] for e in r["innovations"]])
    union = np.any(list(r["components"].values()), axis=0)
    physical = np.any(
        [v for k, v in r["components"].items() if k != "track_corridor"], axis=0
    )
    lateral = np.abs(
        [e["actual_lateral_acceleration"] for e in r["vehicle_diagnostics"]]
    )
    dist = np.linalg.norm(np.diff(r["true_states"][:, :2], axis=0), axis=1)
    # Recovery must start after an accepted position fix and persist for 20 samples.
    accept = recover = outage_rmse = peak = post_rmse = None
    if mask.any():
        i = np.flatnonzero(mask)[-1] + 1
        if mask.sum() != 100 or i >= len(t):
            raise ValueError("outage incomplete")
        elapsed = t - t[i]
        good = (~gated) & r["gps"] & (elapsed >= 0)
        accept = first_time(good, elapsed)
        ok = (cross <= 2) & (error <= 2) & (np.cumsum(good) > 0)
        valid = np.convolve(ok.astype(int), np.ones(20, dtype=int), mode="valid") == 20
        recover = first_time(valid, elapsed[: len(valid)])
        outage_rmse = float(np.sqrt(np.mean(error[mask] ** 2)))
        peak = float(np.max(cross[mask]))
        post_rmse = float(np.sqrt(np.mean(cross[i : i + 100] ** 2)))
    m = r["metrics"].copy()
    m["all_limits_incl_track_pct"] = m.pop("physical_limit_violation_pct")
    m.update(
        physical_pct=100 * physical.mean(),
        first_physical_s=first_time(physical, t),
        physical_distance_pct=100 * dist[physical].sum() / max(dist.sum(), 1e-8),
        distance_m=dist.sum(),
        lateral_excess_mps=0.1 * np.maximum(0, lateral - 3).sum(),
        lateral_peak_mps2=lateral.max(),
        offtrack_s=0.1 * np.sum(cross > 5),
        first_fix_s=accept,
        stable_s=recover,
        outage_pos_rmse_m=outage_rmse,
        outage_cross_max_m=peak,
        post_cross_rmse_m=post_rmse,
        full_step_p95_ms=np.percentile(r["loop_times"], 95) * 1000,
        max_cross_m=max(cross),
        steps=len(t),
        reanchors=int(r["reanchors"].sum()),
    )
    if not all(v is None or np.isfinite(v) for v in m.values()):
        raise ValueError("nonfinite score")
    assert np.isclose(m["all_limits_incl_track_pct"], 100 * union.mean())
    return m


def one(job):
    case, seed, policy = job
    tag = f"{case}-{seed}-{policy}"
    row = dict(case=case, seed=seed, policy=policy)
    start = perf_counter()
    try:
        r = simulate(
            seed=seed,
            policy=policy,
            prepared=PREPARED,
            scenario=SensorScenario(case, *CASES[case]),
            prediction_model="bounded",
        )
        row.update(score(r))
        fields = [
            "times",
            "true_states",
            "estimated_states",
            "commands",
            "applied_commands",
            "speed_caps",
            "gps",
            "indices",
            "reanchors",
            "cross",
            "loop_times",
        ]
        np.savez_compressed(
            OUT / (tag + ".npz"),
            **{k: r[k] for k in fields},
            **r["components"],
            gated=[i["gated"] for i in r["innovations"]],
            fallback=[d["fallback"] for d in r["controller_diagnostics"]],
            controller_s=[d["computation_s"] for d in r["controller_diagnostics"]],
            lateral=[
                d["actual_lateral_acceleration"] for d in r["vehicle_diagnostics"]
            ],
            variance=np.diagonal(r["covariances"], axis1=1, axis2=2),
        )
        row["error"] = None
    except Exception:
        row["error"] = traceback.format_exc()
    row["wall_s"] = perf_counter() - start
    tmp = OUT / (tag + ".tmp")
    tmp.write_text(
        json.dumps(row, indent=2, allow_nan=False, default=lambda v: v.item())
    )
    tmp.replace(OUT / (tag + ".json"))
    print(tag, round(row["wall_s"], 1), row["error"] or "ok", flush=True)
    return not row["error"]


def checks():
    kwargs = dict(
        seed=5399,
        prepared=PREPARED,
        policy="speed",
        duration=1.5,
        scenario=SensorScenario("short", 0.5, 0.5),
    )
    a = reference(**kwargs)
    b = simulate(**kwargs)
    for k in (
        "true_states",
        "estimated_states",
        "covariances",
        "commands",
        "speed_caps",
    ):
        np.testing.assert_array_equal(a[k], b[k])
    ctrl = Recovery()
    ctrl.observe(False, False)
    ctrl.observe(True, True)
    assert ctrl.lost and not ctrl.reanchor
    ctrl.observe(True, False)
    assert not ctrl.lost and ctrl.reanchor
    ctrl.index(PREPARED[1], 20, PREPARED[1]["states"][5])
    assert not ctrl.reanchor
    print(
        "Original speed policy identical over 15 steps including short outage. Recovery transitions passed.",
        flush=True,
    )


if __name__ == "__main__":
    import multiprocessing as mp

    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--start", type=int, default=5400)
    parser.add_argument("--seeds", type=int, default=3)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=["late", "early"])
    parser.add_argument(
        "--extension",
        action="store_true",
        help="run the three additional tightening policies",
    )
    args = parser.parse_args()
    OUT = args.output
    OUT.mkdir()
    PREPARED = fixture()
    checks()
    jobs = list(
        product(
            args.cases,
            range(args.start, args.start + args.seeds),
            (
                ["uncertainty_wheel", "recover_tight", "recover_tight_wheel"]
                if args.extension
                else POLICIES
            ),
        )
    )
    (OUT / "manifest.json").write_text(
        json.dumps(
            dict(
                jobs=jobs,
                scenarios=CASES,
                platform=platform.platform(),
                python=sys.version,
                numpy=np.__version__,
                scipy=scipy.__version__,
                osqp=osqp.__version__,
                workers=args.workers,
                commit=os.environ["REVISION"],
                dt=0.1,
                horizon=20,
                mu=0.9,
                filter="ukf",
                prediction="bounded",
                wheel_sigma=0.2,
            ),
            indent=2,
        )
    )
    with ProcessPoolExecutor(args.workers, mp_context=mp.get_context("fork")) as pool:
        ok = list(pool.map(one, jobs))
    if not all(ok):
        raise SystemExit("One or more runs failed")
    print("Complete", len(ok))
