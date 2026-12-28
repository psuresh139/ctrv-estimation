"""Run and visualize a seeded GPS outage using the native CTRV library."""
import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import lab
from bench import Track, metrics as score


def main(out, seed, replay=False, baseline=False):
    track = Track("slalom" if baseline else "slalom_reserve")
    n = len(track.path) - 1
    time = .1 * (np.arange(n) + 1)
    draws = lab.disturbances(n, seed, "gps_loss_10s", odometry=not baseline)
    gps = draws[:, 8].astype(bool)
    missing = np.flatnonzero(~gps)
    assert len(missing) == 100 and np.all(draws[:, 9] == 1)
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "axes.titleweight": "bold", "font.size": 10})
    fig, axs = plt.subplots(2, 2, figsize=(11, 6.4), layout="constrained")
    title = "Comparing estimators on a fixed GPS-outage replay" if replay else "Tracking a synthetic slalom through GPS loss"
    title += " (original setup)" if baseline else ""
    fig.suptitle(title, fontsize=17, weight="bold")
    route, est, track_ax, lateral_ax = axs.flat
    route.plot(*track.path[:, :2].T, color="#748781", linewidth=1, label="Reference")
    metrics = {"scenario":"gps_loss_10s","seed":seed,"gps_missing_steps":len(missing),"mode":"fixed_replay" if replay else "closed_loop","setup":"baseline" if baseline else "limited","filters":{}}
    shared = None
    # The two filters often coincide, so EKF is drawn wide underneath UKF.
    for method, color, width in (("ekf", "#257DE0", 3.5), ("ukf", "#C2571A", 1.2)):
        r = lab.simulate(track.path, track.gains[1], draws, method=method, gated=2, replay=replay, limited=not baseline)
        assert all(np.isfinite(r[k]).all() for k in ("truth", "estimate", "p", "u"))
        np.testing.assert_array_equal(r["dof"], np.where(gps, 3, 1))
        t, x, u = r["truth"], r["estimate"], r["u"]
        if replay:
            if shared is None:
                shared = {key: r[key] for key in ("truth", "u", "z")}
            else:
                for key, expected in shared.items():
                    np.testing.assert_array_equal(r[key], expected)
        error = np.linalg.norm(t[:, :2]-x[:, :2], axis=1)
        cross, _ = track.project(t[:, :2])
        label = method.upper()
        route.plot(*t[:, :2].T, color=color, linewidth=width, label=label+" truth")
        route.plot(*x[:, :2].T, color=color, linewidth=width, linestyle=":", label=label+" estimate")
        est.plot(time,error,color=color,linewidth=width,label=label)
        track_ax.plot(time,cross,color=color,linewidth=width)
        lateral_ax.plot(time,t[:,2]*t[:,4],color=color,linewidth=.6*width)
        scored = score(track, r)
        metrics["filters"][method] = {
            "outage_position_rmse_m": float(np.sqrt(np.mean(error[~gps]**2))),
            "route_cross_track_rmse_m": float(np.sqrt(np.mean(cross**2))),
            "peak_applied_acceleration_mps2": float(np.abs(u[:,0]).max()),
            "peak_lateral_acceleration_mps2": float(scored["lateral_peak_mps2"]),
            "limit_violation_pct": float(scored["violation_pct"]),
            "commanded_limit_violation_pct": float(scored["commanded_violation_pct"]),
            "finished_route": bool(scored["completed"]),
        }
    route.set(title="Route and estimated position",xlabel="x (m)",ylabel="y (m)")
    low, high = route.get_ylim()
    route.set_ylim(low - .45 * (high - low), high)
    route.legend(fontsize=8,ncol=3,loc="lower center",frameon=False)
    for ax, title, unit in ((est,"Position estimation error","Error (m)"),
                            (track_ax,"Distance from the route","Cross-track error (m)"),
                            (lateral_ax,"Lateral acceleration against its limit","Acceleration (m/s²)")):
        ax.axvspan(time[missing[0]]-.1,time[missing[-1]],color="#E9BD70",alpha=.28,label="GPS unavailable")
        ax.set(title=title,ylabel=unit,xlabel="Simulated time (s)")
        ax.grid(alpha=.18)
    est.legend(fontsize=8)
    for side in (-3, 3):
        lateral_ax.axhline(side, color="#3C4643", linewidth=1, linestyle="--")
    lateral_ax.margins(y=.12)
    lateral_ax.annotate("limit", (time[-1], 3), xytext=(0, 3), textcoords="offset points",
                        ha="right", fontsize=8, color="#3C4643")
    metrics["gps_outage_window_s"] = {
        "start": float(missing[0] / 10),
        "end": float((missing[-1] + 1) / 10),
    }
    if replay:
        metrics["exact_shared_input_checks"] = ["truth", "applied_commands", "observations"]
    out.mkdir(parents=True,exist_ok=True)
    fig.savefig(out / "gps-outage.png",dpi=150)
    (out / "metrics.json").write_text(json.dumps(metrics,indent=2)+"\n")
    print(json.dumps(metrics))


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    cli.add_argument("--seed",type=int,default=2400)
    cli.add_argument("--replay", action="store_true", help="use identical truth feedback for both filter replays")
    cli.add_argument("--baseline", action="store_true", help="original route and sensors, with inputs clipped but no limit handling")
    args=cli.parse_args()
    main(args.output,args.seed,args.replay,args.baseline)
