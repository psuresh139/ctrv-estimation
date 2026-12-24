"""Try to falsify short-run feedback agreement through a loss and reacquisition."""

from pathlib import Path
import json
import os
import sys
import numpy as np
from parity2 import simulate, compare, Bench, GRID

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration2"))
from run2 import (
    Trial,
    fixture,
    POLICY,
    SensorScenario,
    CASES,
    simulate as vehicle,
    score,
)

SEED = 5604
SECONDS = 18.0


def run(path):
    path.mkdir(exist_ok=False, parents=True)
    prepared = fixture()
    bench = Bench()
    results = {}

    def route(**kwargs):
        kwargs["policy"] = POLICY
        hook = Trial("burst", "robust")
        r = vehicle(
            scenario=SensorScenario("early", *CASES["early"]),
            intervention=hook,
            **kwargs
        )
        r.update(hook.arrays())
        return r

    try:
        results["reference"] = route(seed=SEED, prepared=prepared, duration=SECONDS)
        for cuda, name in [(False, "rounded_cpu"), (True, "rounded_gpu")]:
            results[name], _ = simulate(
                bench, prepared, SEED, cuda, True, runner=route, seconds=SECONDS
            )
            print(name, "done", flush=True)
    finally:
        bench.lib.free_gpu()

    rows = {}
    for name, r in results.items():
        m = score(r)
        rows[name] = {
            k: m[k]
            for k in (
                "outage_pos_rmse_m",
                "first_fix_s",
                "stable_s",
                "physical_pct",
                "cross_track_rmse_m",
                "solver_fallback_pct",
            )
        }
        rows[name]["rejected"] = np.flatnonzero(r["weight"] == 0).tolist()
        np.savez_compressed(
            path / (name + ".npz"),
            **{
                k: r[k]
                for k in (
                    "times",
                    "commands",
                    "true_states",
                    "estimated_states",
                    "covariances",
                    "gps",
                    "weight",
                    "shift",
                    "launch",
                    "request",
                    "cross",
                )
            },
            gated=[i["gated"] for i in r["innovations"]],
            fallback=[d["fallback"] for d in r["controller_diagnostics"]]
        )
    a, b, c = results.values()
    report = dict(
        commit=os.environ["REVISION"],
        seed=SEED,
        seconds=SECONDS,
        grid=GRID,
        atol=1e-5,
        rtol=1e-5,
        scores=rows,
        gpu_vs_cpu=compare(c, b),
        cpu_vs_reference=compare(b, a),
        gpu_vs_reference=compare(c, a),
    )
    (path / "outage.json").write_text(
        json.dumps(report, indent=2, allow_nan=False, default=lambda v: v.item())
    )
    print(report["gpu_vs_cpu"], flush=True)
    if not report["gpu_vs_cpu"]["passed"] or any(
        r["solver_fallback_pct"] for r in rows.values()
    ):
        raise SystemExit("Outage parity failed or fallback present")


if __name__ == "__main__":
    run(Path(sys.argv[1]))
