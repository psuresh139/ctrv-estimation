"""Check a single stall replay separately from the frozen comparisons."""

from pathlib import Path
import sys, json
import numpy as np
from check5 import record, violations, write


def criteria(d):
    z = d["estimated_states"][:-1]
    p = d["variance"][:-1]
    return (
        (d["return_tick"] >= 0)
        & (d["speed_caps"] >= 3)
        & (abs(z[:, 2]) < 0.25)
        & (p[:, 2] <= 0.09)
        & (p[:, 0] + p[:, 1] <= 1)
        & (abs(z[:, 4]) < 0.12)
        & (abs(z[:, 5]) < 0.25)
        & (d["after_guard"][:, 0] < -0.5)
    )


def check(root, folder, out):
    target = "early-5800-delayed-guard"
    names = []
    for batch in ("prior", "guard", "validation"):
        for path in (root / (batch + "5-5e02d4a")).glob("*-guard.npz"):
            with np.load(path, allow_pickle=False) as d:
                hits = criteria(d) & (abs(d["estimated_states"][:-1, 7]) >= 0.15)
                if np.any(np.convolve(hits.astype(int), np.ones(5), mode="valid") == 5):
                    assert path.stem == target
                names.append(path.stem)
    assert len(set(names)) == 40 and target in names
    records = []
    for v, source in [("guard", "prior5-5e02d4a"), ("center", folder)]:
        batch = root / source
        m = json.loads((batch / "manifest.json").read_text())
        job = ("early", 5800, "delayed", v)
        assert list(job) in m["jobs"]
        r, d = record(batch, job, m)
        assert r["success"] == (r["completed"] and not list(violations(d)))
        r["stopped_s"] = 0.1 * (d["true_states"][1:, 2] == 0).sum()
        r["launch_ticks"] = d["launch"].sum()
        records.append(r)
        if v == "guard":
            ref = d
            continue
        before = d["before_center"]
        np.testing.assert_array_equal(before[:, 0], d["after_guide"][:, 0])
        changed = before[:, 1] != d["after_guide"][:, 1]
        ticks = np.flatnonzero(changed)
        start = ticks[0]
        assert start >= 4 and criteria(d)[start - 4 : start + 1].all()
        assert np.all(abs(d["estimated_states"][start - 4 : start + 1, 7]) >= 0.15)
        assert criteria(d)[changed].all()
        z = d["estimated_states"][:-1, 7][changed]
        np.testing.assert_allclose(
            d["after_guide"][changed, 1], z + np.clip(-z, -0.06, 0.06)
        )
        for k in ("commands", "applied_commands", "true_states", "estimated_states"):
            n = start + int(k.endswith("states"))
            np.testing.assert_array_equal(ref[k][:n], d[k][:n])
        print("Changed steering ticks", ticks)
    out.mkdir(parents=True, exist_ok=False)
    write(out / "runs.csv", records)
    (out / "manifest.json").write_text(json.dumps(m, indent=2) + "\n")
    for r in records:
        print(
            r["variant"],
            *[
                r[k]
                for k in (
                    "success",
                    "duration_s",
                    "max_cross_m",
                    "stopped_s",
                    "launch_ticks",
                    "physical_steps",
                    "cross_track_rmse_m",
                )
            ]
        )


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Assertions required")
    check(Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]))
