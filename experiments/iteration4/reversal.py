"""Fixed-state desktop intervention at the previously observed yaw failure."""

from pathlib import Path
import json
import os
import sys
import numpy as np
from ctrv.vehicle import step_vehicle
from yaw import Yaw


def evaluate(path, k=257):
    with np.load(path) as d:
        state = d["true_states"][k]
        u = d["commands"][k]
        perturb = d["applied_commands"][k] - u
        limited, info = Yaw().apply(
            d["estimated_states"][k],
            np.diag(d["variance"][k]),
            u,
            d["commands"][k - 1],
            d["speed_caps"][k],
            0.9,
        )
        rows = []
        for policy, demand in (("baseline", u), ("yaw", limited)):
            for name, mask in (
                ("both", [1, 1]),
                ("steering", [0, 1]),
                ("acceleration", [1, 0]),
                ("none", [0, 0]),
            ):
                applied = demand + mask * perturb
                result, physics = step_vehicle(state, applied, 0.1, 0.9)
                if policy == "baseline" and name == "both":
                    np.testing.assert_allclose(
                        result, d["true_states"][k + 1], atol=1e-12, rtol=0
                    )
                rows.append(
                    dict(
                        policy=policy,
                        noise=name,
                        applied=applied.tolist(),
                        yaw=physics["actual_yaw_acceleration"],
                        lateral=physics["actual_lateral_acceleration"],
                    )
                )
        return dict(
            trace=path.name,
            tick=k,
            baseline=u.tolist(),
            yaw=limited.tolist(),
            risk=info["risk"],
            cases=rows,
        )


if __name__ == "__main__":
    root, out = map(Path, sys.argv[1:])
    out.mkdir(parents=True, exist_ok=False)
    files = [
        "extra-1697982/early-5700-clean-shield_joint.npz",
        "fallback-12bd02d/early-5700-delayed-limited.npz",
    ]
    data = dict(
        commit=os.environ["REVISION"], records=[evaluate(root / f) for f in files]
    )
    (out / "reversal.json").write_text(json.dumps(data, indent=2, allow_nan=False))
    for r in data["records"]:
        print(r["trace"], [(c["noise"], round(c["yaw"], 4)) for c in r["cases"]])
