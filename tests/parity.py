"""Closed-loop differential test against ctrv_control. Run with its root on PYTHONPATH."""

import json
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import lab
from ctrv.simulation import prepare_reference, run_simulation, SCENARIOS
from ctrv.model import predict_state_ctrv, wrap_to_pi


def verify():
    prepared = prepare_reference()
    path = lab.route()
    np.testing.assert_allclose(
        path, np.c_[prepared[0]["states"], prepared[0]["u_ref"]], atol=1e-11, rtol=0
    )
    gains = lab.design(path)
    maxima = {}
    runs = 0
    for case, heading in [
        ("nominal", 5.0),
        ("gps_loss_10s", 5.0),
        ("gps_outliers", 5.0),
        ("gps_loss_10s", None),
    ]:
        for method in ("ekf", "ukf"):
            result = run_simulation(
                prepared=prepared,
                debug=False,
                scenario=SCENARIOS[case],
                heading_sigma_deg=heading,
                estimator=method,
                seed=73,
            )
            draws = lab.disturbances(len(gains), 73, case)
            if heading is None:
                draws[:, 9] = 0
            # Avoid dependence on the sign/basis of LAPACK eigenvectors. Use the
            # realized Python increments, including any speed projection at zero.
            x = result["true_states"]
            draws[:, :5] = x[1:] - np.array(
                [predict_state_ctrv(a, 0.1, u) for a, u in zip(x, result["controls"])]
            )
            draws[:, 3] = wrap_to_pi(draws[:, 3])
            native = lab.simulate(path, gains, draws, method, increments=True)
            for key, exp in [
                ("truth", x[1:]),
                ("estimate", result["est_states"][1:]),
                ("p", result["covariances"][1:]),
                ("u", result["controls"]),
                ("raw", result["raw_controls"]),
                ("nis", result["nis_log"]),
                ("gain", np.array(result["K_seq"])),
            ]:
                val = gains if key == "gain" else native[key]
                err = float(np.nanmax(abs(val - exp)))
                maxima[key] = max(maxima.get(key, 0), err)
                np.testing.assert_allclose(
                    val,
                    exp,
                    atol=5e-5,
                    rtol=1e-5,
                    equal_nan=True,
                    err_msg=f"{case} {method} {key}",
                )
            np.testing.assert_array_equal(native["dof"], result["nis_dof"])
            np.testing.assert_array_equal(native["rejected"], result["gate_log"])
            runs += 1
    print(
        json.dumps(
            dict(
                runs=runs,
                steps=runs * len(gains),
                seed=73,
                atol=5e-5,
                rtol=1e-5,
                max_absolute_error=maxima,
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    verify()
