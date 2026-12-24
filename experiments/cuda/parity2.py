"""Development-only paired OSQP input trace for symmetric-root horizon feedback."""

import json
import os
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np
import osqp

from benchmark import Bench, NOISE
from ctrv import bounded_uncertainty as bu
from ctrv.vehicle import VehicleConfig
from ctrv.limits import DEFAULT_LIMITS
from ctrv.simulation import prepare_reference
from ctrv.vehicle_control import build_vehicle_path
from ctrv.vehicle_simulation import run_vehicle_simulation
from sensitivity import symmetric

# N=20. Dynamics + hard commands, then paired soft rows, then slack positivity.
SOFT = slice(208, 528)
GRID = 1e-9


def tighten(upper, lower):
    if (upper.shape != (688,) or lower.shape != upper.shape
            or not np.isneginf(lower[SOFT]).all()
            or not np.isfinite(upper[SOFT]).all()):
        raise ValueError("Unexpected MPC bound layout")
    result = upper.copy()
    u = upper[SOFT]
    # Half-grid offset keeps common exact zeros away from cell boundaries.
    result[SOFT] = np.minimum(u, (np.rint(u / GRID) - 0.5) * GRID)
    return result


def simulate(bench, prepared, seed, cuda, grid, *, runner=run_vehicle_simulation, seconds=6.):
    trace = []
    original = bu.command_moments
    setup, update, warm = osqp.OSQP.setup, osqp.OSQP.update, osqp.OSQP.warm_start
    calls = 0

    def moments(state, command, dt, mu, config, limits, noise, order=9):
        nonlocal calls
        if state.ndim != 2:
            return original(state, command, dt, mu, config, limits, noise, order)
        if (state.shape != (20, 8) or command.shape != (20, 2)
                or (dt, config, limits, noise, order) !=
                (0.1, VehicleConfig(), DEFAULT_LIMITS, NOISE, 9)):
            raise ValueError("Unexpected horizon configuration")
        calls += 1
        return bench.run(np.ascontiguousarray(state), np.ascontiguousarray(command), mu, 0)

    def capture(kw):
        upper = kw["u"]
        if grid:
            kw["u"] = tighten(upper, kw["l"])
        matrix = kw["A"].data if "A" in kw else kw["Ax"]
        trace.append(dict(raw_soft=upper[SOFT].copy(), effective_u=kw["u"].copy(),
                          lower=kw["l"].copy(), q=kw["q"].copy(), Ax=matrix.copy()))
        return kw

    def start(self, **kw):
        trace[-1]["warm_x"] = kw["x"].copy()
        return warm(self, **kw)

    with (patch.object(bu, "command_moments", moments if cuda else original),
          patch.object(bu, "acceleration_quantiles", symmetric),
          patch.object(osqp.OSQP, "setup", lambda self, **kw: setup(self, **capture(kw))),
          patch.object(osqp.OSQP, "update", lambda self, **kw: update(self, **capture(kw))),
          patch.object(osqp.OSQP, "warm_start", start)):
        result = runner(seed=seed, prepared=prepared, estimator="ukf",
                                        policy="uncertainty", prediction_model="bounded",
                                        duration=seconds)
    ticks = round(seconds * 10)
    if len(trace) != ticks or (cuda and calls != ticks):
        raise RuntimeError("Incomplete horizon or QP capture")
    return result, trace


def delta(a, b):
    if a.shape != b.shape:
        raise ValueError("Trace shape mismatch")
    d = np.abs(a[a != b] - b[a != b])
    return float(d.max(initial=0))


def compare(a, b):
    diff = {}
    for key in ("commands", "true_states", "estimated_states", "covariances"):
        x, y = a[key], b[key]
        if not (np.isfinite(x).all() and np.isfinite(y).all()):
            raise ValueError("Nonfinite " + key)
        bad = ~np.isclose(x, y, rtol=1e-5, atol=1e-5)
        diff[key] = dict(max_abs=delta(x, y), outside=int(bad.sum()),
                         first_step=int(np.argwhere(bad)[0, 0]) if bad.any() else None)

    def mismatches(name, key):
        return sum(int(x[key] != y[key]) for x, y in zip(a[name], b[name], strict=True))

    gates = mismatches("innovations", "gated")
    fallbacks = mismatches("controller_diagnostics", "fallback")
    return dict(diff=diff, gate_mismatches=gates, fallback_mismatches=fallbacks,
                passed=not (gates or fallbacks or any(d["outside"] for d in diff.values())))


def study(out):
    revision = os.environ["REVISION"]
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        raise FileExistsError(out)
    ref = prepare_reference()[0]
    prepared = ref, build_vehicle_path(ref)
    bench = Bench()
    rows = []
    try:
        for grid, seed in [(False, 702)] + [(True, i) for i in range(701, 705)]:
            cpu, c = simulate(bench, prepared, seed, False, grid)
            gpu, g = simulate(bench, prepared, seed, True, grid)
            row = dict(seed=seed, grid=GRID if grid else None, **compare(gpu, cpu))
            for name, run in [("cpu", cpu), ("gpu", gpu)]:
                row[name + "_fallbacks"] = sum(int(d["fallback"]) for d in run["controller_diagnostics"])
            if seed == 702:
                if grid:
                    row["cpu_vs_unrounded_symmetric_cpu"] = compare(cpu, baseline)
                else:
                    baseline = cpu
                row["steps"] = [
                    dict(i=i, max_abs={k: delta(x[k], y[k]) for k in x},
                         commands_max_abs=delta(cpu["commands"][i], gpu["commands"][i]),
                         iterations=[int(run["controller_diagnostics"][i]["iterations"])
                                     for run in (cpu, gpu)])
                    for i, (x, y) in enumerate(zip(c, g, strict=True))]
            rows.append(row)
            print(seed, grid, row["passed"], row["diff"]["commands"], flush=True)
    finally:
        bench.lib.free_gpu()
    passed = all(r["passed"] and not r["cpu_fallbacks"] and not r["gpu_fallbacks"]
                 for r in rows if r["grid"])
    with out.open("x") as f:
        json.dump(dict(commit=revision, steps=60, atol=1e-5, rtol=1e-5,
                       records=rows, candidate_passed=passed), f, indent=2, allow_nan=False)
    if not passed:
        raise SystemExit("Candidate failed. Keep Python reference.")


if __name__ == "__main__":
    study(Path(sys.argv[1]))
