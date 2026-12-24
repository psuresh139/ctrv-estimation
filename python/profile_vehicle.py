"""Wall-time probe of the original bounded bicycle simulation. No source edits."""

import json
from time import perf_counter
from functools import wraps
from contextlib import ExitStack
from unittest.mock import patch
from collections import defaultdict
import numpy as np
import osqp
from ctrv import (
    bounded_uncertainty as bu,
    vehicle_control as vc,
    vehicle_simulation as sim,
)
from ctrv.simulation import prepare_reference


def profile():
    ref = prepare_reference()[0]
    prepared = (ref, vc.build_vehicle_path(ref))

    def run(n):
        return sim.run_vehicle_simulation(
            seed=701,
            estimator="ukf",
            policy="uncertainty",
            prediction_model="bounded",
            duration=n * 0.1,
            prepared=prepared,
        )

    run(3)
    durations = defaultdict(list)

    def timed(f):
        @wraps(f)
        def wrapped(*a, **kw):
            t = perf_counter()
            result = f(*a, **kw)
            durations[f.__name__].append((perf_counter() - t) * 1000)
            return result

        return wrapped

    # Moments occur in the filter too. Count controller-only work by context.
    old = vc.VehicleMPC.command

    def command(*a, **kw):
        with ExitStack() as stack:
            for mod, name in [
                (vc, "vehicle_linearization"),
                (bu, "command_moments"),
                (bu, "acceleration_quantiles"),
                (osqp.OSQP, "solve"),
                (osqp.OSQP, "setup"),
                (vc, "envelope_gradients"),
            ]:
                stack.enter_context(patch.object(mod, name, timed(getattr(mod, name))))
            return old(*a, **kw)

    n = 60
    with patch.object(vc.VehicleMPC, "command", timed(command)), patch.object(
        sim, "vehicle_filter_step", timed(sim.vehicle_filter_step)
    ):
        start = perf_counter()
        r = run(n)
        elapsed = perf_counter() - start
    assert len(r["commands"]) == n
    print(
        json.dumps(
            dict(
                steps=n,
                wall_s=elapsed,
                seed=701,
                policy="uncertainty",
                estimator="ukf",
                controller_p95_ms=r["metrics"]["controller_time_p95_ms"],
                deadline_miss_pct=r["metrics"]["deadline_miss_pct"],
                fallback_pct=r["metrics"]["solver_fallback_pct"],
                measurements={
                    k: dict(calls=len(v), mean_ms_per_tick=sum(v) / n)
                    for k, v in durations.items()
                },
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    profile()
