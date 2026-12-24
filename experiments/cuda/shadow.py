"""Replay both MPC implementations on the same state/command histories.
Only the Python control is applied. The two OSQP workspaces remain independent.
"""

import json, os, sys
from pathlib import Path
from unittest.mock import patch
import numpy as np
from benchmark import Bench
from ctrv import bounded_uncertainty as bu
from ctrv.vehicle_control import VehicleMPC
from ctrv.vehicle_simulation import run_vehicle_simulation


def shadow(out):
    b = Bench()
    original = VehicleMPC.command
    gpu = VehicleMPC(prediction_model="bounded")
    rows = []

    def predict(x, u, dt, mu, config, limits, noise):
        assert x.shape == (20, 8) and u.shape == (20, 2) and dt == 0.1
        return b.run(np.ascontiguousarray(x), np.ascontiguousarray(u), mu, 0)

    def paired(self, *args, **kwargs):
        u, d = original(self, *args, **kwargs)
        with patch.object(bu, "command_moments", predict):
            v, e = original(gpu, *args, **kwargs)
        q = np.array(d["acceleration_quantiles"]) - np.array(
            e["acceleration_quantiles"]
        )
        rows.append(
            dict(
                step=len(rows),
                max_quantile_diff=float(np.max(abs(q))),
                python_iters=d["iterations"],
                gpu_iters=e["iterations"],
                delta=(v - u).tolist(),
                mismatch=not np.allclose(v, u, atol=1e-5, rtol=1e-5),
                fallback_changed=bool(d["fallback"] != e["fallback"]),
            )
        )
        return u, d

    try:
        with patch.object(VehicleMPC, "command", paired):
            run_vehicle_simulation(
                seed=702,
                duration=6.0,
                estimator="ukf",
                policy="uncertainty",
                prediction_model="bounded",
            )
        assert len(rows) == 60
        with out.open("x") as f:
            json.dump(
                dict(commit=os.environ["REVISION"], seed=702, records=rows), f, indent=2
            )
        print("Max quantile difference", max(r["max_quantile_diff"] for r in rows))
        print(
            "Max command difference", np.max(abs(np.array([r["delta"] for r in rows])))
        )
        print("Mismatched steps", sum(r["mismatch"] for r in rows))
    finally:
        b.lib.free_gpu()


if __name__ == "__main__":
    shadow(Path(sys.argv[1]))
