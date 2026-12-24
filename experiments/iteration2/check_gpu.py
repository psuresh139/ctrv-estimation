"""Verify the saved 18-second desktop comparison without a CUDA device."""

from pathlib import Path
import json
import sys
import numpy as np


def check(folder):
    report = json.loads((folder / "outage.json").read_text())
    runs = {}
    for name, s in report["scores"].items():
        with np.load(folder / (name + ".npz")) as d:
            runs[name] = dict(d)
            t = d["times"][1:]
            np.testing.assert_allclose(t, np.arange(1, 181) / 10)
            mask = (t >= 5) & (t < 15)
            np.testing.assert_array_equal(mask, ~d["gps"])
            np.testing.assert_array_equal(np.flatnonzero(d["shift"]), np.arange(30, 35))
            np.testing.assert_array_equal(d["shift"][30:35], 4.0)
            np.testing.assert_array_equal(
                np.flatnonzero(d["weight"] == 0), s["rejected"]
            )
            err = d["true_states"][1:, :2] - d["estimated_states"][1:, :2]
            np.testing.assert_allclose(
                np.sqrt((err[mask] ** 2).sum() / 100), s["outage_pos_rmse_m"]
            )
            np.testing.assert_allclose(
                np.sqrt(np.mean(d["cross"] ** 2)), s["cross_track_rmse_m"]
            )
            np.testing.assert_allclose(
                100 * d["fallback"].mean(), s["solver_fallback_pct"]
            )
    for name, i, j in (
        ("gpu_vs_cpu", "rounded_gpu", "rounded_cpu"),
        ("gpu_vs_reference", "rounded_gpu", "reference"),
        ("cpu_vs_reference", "rounded_cpu", "reference"),
    ):
        a, b = runs[i], runs[j]
        r = report[name]
        passes = True
        for k in ("commands", "estimated_states", "true_states", "covariances"):
            gap = np.abs(a[k] - b[k])
            bad = gap > report["atol"] + report["rtol"] * abs(b[k])
            assert np.isfinite(gap).all()
            assert r["diff"][k] == dict(
                outside=int(bad.sum()),
                max_abs=float(gap.max()),
                first_step=int(np.where(bad)[0][0]) if bad.any() else None,
            )
            passes &= not bad.any()
        for k, key in [
            ("gated", "gate_mismatches"),
            ("fallback", "fallback_mismatches"),
        ]:
            assert np.count_nonzero(a[k] != b[k]) == r[key]
            passes &= r[key] == 0
        assert passes == r["passed"]
        print(
            name,
            passes,
            "peak |acceleration, steering| differences",
            np.max(abs(a["commands"] - b["commands"]), axis=0),
            r["diff"]["commands"],
        )


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Verification requires Python assertions")
    check(Path(sys.argv[1]))
