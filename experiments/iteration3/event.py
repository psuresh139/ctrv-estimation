"""Evaluate the same vehicle state under alternate demands and perturbations."""

from pathlib import Path
import sys, json, os
import numpy as np
from lateral import Lateral
from lateral2 import Shield
from ctrv.vehicle import step_vehicle


def evaluate(source, k=64):
    with np.load(source) as d:
        u = d["commands"][k]
        x = d["true_states"][k]
        y = d["estimated_states"][k]
        # The monitor uses only diagonal variances, which are stored in this trace.
        alt, info = Lateral().apply(
            y,
            np.diag(d["variance"][k]),
            u,
            d["commands"][k - 1],
            d["speed_caps"][k],
            0.9,
        )
        alt2, info2 = Shield().apply(
            y,
            np.diag(d["variance"][k]),
            u,
            d["commands"][k - 1],
            d["speed_caps"][k],
            0.9,
        )
        applied = d["applied_commands"][k]
        perturbation = applied - u
        rows = []
        for name, cmd in (("original", u), ("trimmed", alt), ("shield", alt2)):
            for noise, mask in (
                ("both", [1, 1]),
                ("steering", [0, 1]),
                ("longitudinal", [1, 0]),
                ("neither", [0, 0]),
            ):
                action = cmd + perturbation * mask
                state, physics = step_vehicle(x, action, 0.1, 0.9)
                if name == "original" and noise == "both":
                    np.testing.assert_allclose(
                        state, d["true_states"][k + 1], rtol=0.0, atol=1e-12
                    )
                    np.testing.assert_allclose(
                        physics["actual_lateral_acceleration"],
                        d["lateral"][k],
                        rtol=0.0,
                        atol=1e-12,
                    )
                rows.append(
                    dict(
                        demand=name,
                        noise=noise,
                        applied=action.tolist(),
                        lateral=physics["actual_lateral_acceleration"],
                        utilization=physics["tire_utilization_max"],
                    )
                )
        return dict(
            commit=os.environ["REVISION"],
            trace=source.name,
            k=k,
            speed=x[2],
            estimated_speed=y[2],
            demand=u.tolist(),
            trimmed=alt.tolist(),
            shield=alt2.tolist(),
            shield_stress=info2["predicted_ay"],
            stress=info["predicted_ay"],
            cases=rows,
        )


if __name__ == "__main__":
    folder, out = map(Path, sys.argv[1:])
    out.mkdir(exist_ok=False, parents=True)
    r = evaluate(folder / "late-5602-clean-robust.npz")
    (out / "event.json").write_text(json.dumps(r, allow_nan=False, indent=2))
    print([(c["demand"], c["noise"], round(c["lateral"], 4)) for c in r["cases"]])
