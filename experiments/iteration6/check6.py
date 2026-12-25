"""Check paired telemetry independently of the policies that produced it."""

import sys, json
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration5"))
from check5 import record, violations, aggregate, write, KEYS

PHASE = {
    5800: 3,
    5801: 7,
    5903: 9,
    6001: 8,
    6100: 0,
    6101: 3,
    6102: 5,
    6103: 8,
    6200: 1,
    6201: 7,
    6300: 2,
    6301: 4,
    6302: 6,
    6303: 9,
}
FAULTS = ("clean", "burst", "negative", "delayed")
OLD = [(c, s, f) for c in ("early", "late") for s in (5800, 5801) for f in FAULTS]
FRESH = [
    ("early" if (s % 2 == 0) == (f in ("clean", "negative")) else "late", s, f)
    for s in (6100, 6101, 6102, 6103)
    for f in FAULTS
]
INCIDENTS = [
    ("early", 5903, "burst"),
    ("early", 5903, "delayed"),
    ("early", 6001, "burst"),
]
PILOT = [job for job in OLD if job[2] == "clean"] + [("early", 5800, "delayed")]


def prior(job):
    c, s, f = job
    if s >= 6100:
        return "reference6-45963ee", "center"
    if job == ("early", 5800, "delayed"):
        return "center5-521370c", "center"
    if s == 6001:
        return "validation5-5e02d4a", "guard"
    if s == 5903:
        return "guard5-5e02d4a", "guard"
    return "prior5-5e02d4a", "guard"


def trace(d, r):
    i = int(np.flatnonzero(d["reanchors"])[0])
    r.update(
        protected_ticks=0,
        assist_ticks=0,
        stopped_s=0.1 * int((d["true_states"][1:, 2] == 0).sum()),
        slow_after_s=0.1 * int((d["true_states"][i + 100 :, 2] < 3).sum()),
        first_change_s=None,
        yaw_at_33=float(d["yaw_accel"][329]),
    )
    if "after_crossing" not in d:
        return
    a, b, c = d["after_crossing"], d["after_protect"], d["before_center"]
    np.testing.assert_array_equal(a[:, 0], b[:, 0])
    np.testing.assert_array_equal(c[:, 1], b[:, 1])
    np.testing.assert_array_equal(c[:, 0], d["after_guide"][:, 0])
    protected = d.get("before_braking", b)
    if "before_braking" in d:
        x = d["estimated_states"][:-1]
        sd = np.sqrt(d["variance"][:-1])
        side = np.sign(protected[:, 1])
        prev = np.r_[0.0, d["commands"][:-1, 1]]
        active = (
            (d["return_tick"] >= 0)
            & (x[:, 6] <= -1)
            & (x[:, 2] + 2 * sd[:, 2] >= 8)
            & (side * prev <= 0)
            & (side * x[:, 7] < 0)
            & (side * x[:, 4] < -sd[:, 4])
            & (side * (protected[:, 1] - x[:, 7]) > 0.06)
        )
        expected = np.where(active, x[:, 7] + side * 0.04, protected[:, 1])
        np.testing.assert_allclose(b[:, 1], expected, rtol=0, atol=1e-12)
        np.testing.assert_array_equal(protected[:, 0], b[:, 0])
    dy = protected[:, 1] - a[:, 1]
    da = c[:, 0] - b[:, 0]
    assert not np.any(dy[:i]) and max(abs(dy)) <= 0.012 + 1e-12
    assert np.all(abs(protected[:, 1]) <= abs(a[:, 1]) + 1e-12)
    assert min(da) >= 0 and max(da) <= 1.5 + 1e-12
    used = da > 0
    assert np.all(
        (d["return_tick"][used] >= 100)
        & (d["advance_m"][used] >= 45)
        & (d["curve_ahead"][used] <= 0.015)
        & (b[used, 0] > 0)
        & (~d["launch"][used])
    )
    if r["variant"] == "yaw":
        assert not any(used)
    if r["variant"] == "drive":
        assert not any(dy)
    r.update(protected_ticks=int(np.count_nonzero(dy)), assist_ticks=int(used.sum()))


def check(root, folder, out):
    src = root / folder
    meta = json.loads((src / "manifest.json").read_text())
    suite = meta["suite"]
    jobs = list(map(tuple, meta["jobs"]))
    if suite == "pilot":
        expected = [(*k, "yaw") for k in INCIDENTS] + [(*k, "drive") for k in PILOT]
    elif suite == "bends":
        expected = [
            ("early", 5800, "negative", "smooth"),
            ("early", 5801, "burst", "smooth"),
            ("early", 5801, "clean", "smooth"),
            ("late", 5800, "delayed", "smooth"),
        ]
    elif suite == "additional":
        expected = [
            ("early", 6102, "negative", "smooth"),
            ("early", 6103, "delayed", "smooth"),
        ]
    elif suite == "braking":
        expected = [("late", 6201, f, "braking") for f in ("clean", "negative")]
    elif suite == "confirmation":
        expected = [
            (c, s, f, v)
            for s, c, f in zip(
                range(6300, 6304), ("early", "late", "early", "late"), FAULTS
            )
            for v in ("center", "braking")
        ]
    elif suite == "validation":
        expected = [
            ("early" if f in group else "late", s, f, v)
            for s, group in [
                (6200, {"negative", "clean"}),
                (6201, {"burst", "delayed"}),
            ]
            for f in FAULTS
            for v in ("center", "smooth")
        ]
    elif suite == "fresh":
        expected = [(*k, "combined") for k in FRESH]
        reference = json.loads(
            (root / "reference6-45963ee" / "manifest.json").read_text()
        )
        assert len(reference["jobs"]) == 16 and set(map(tuple, reference["jobs"])) == {
            (*k, "center") for k in FRESH
        }
    elif suite == "regression":
        expected = [(*k, "combined") for k in INCIDENTS + OLD]
    elif suite in ("pace", "held"):
        expected = [(*k, suite) for k in PILOT + INCIDENTS]
    else:
        raise ValueError(suite)
    assert len(jobs) == len(expected) and set(jobs) == set(expected)
    manifests = {}
    rows = []
    hits = []
    for c, s, f, v in jobs:
        if v == "center":
            continue
        job = (c, s, f)
        ref = None
        ref_pair = prior(job)
        if suite in ("validation", "confirmation"):
            ref_pair = (folder, "center")
        if suite == "braking":
            ref_pair = ("validation6-ca3ca93", "smooth")
        if suite == "bends":
            ref_pair = ("regression6-2a08df5", "combined")
        if suite == "additional":
            ref_pair = ("fresh6-13becac", "combined")
        for name, arm in (ref_pair, (folder, v)):
            path = root / name
            if name not in manifests:
                manifests[name] = json.loads((path / "manifest.json").read_text())
            m = manifests[name]
            assert m["anchor_phase_by_seed"][str(s)] == PHASE[s]
            assert m["scenarios"][c] == ([5, 10] if c == "early" else [15, 10])
            assert [c, s, f, arm] in m["jobs"]
            r, d = record(path, (*job, arm), m, phase=PHASE[s])
            events = list(violations(d))
            assert r["success"] == (r["completed"] and not events)
            trace(d, r)
            if arm in ("smooth", "braking"):
                mask = d["unsmoothed"] != d["speed_caps"]
                assert np.all(d["unsmoothed"] >= d["speed_caps"])
                assert np.all(
                    (d["advance_m"][mask] >= 45)
                    & (d["return_tick"][mask] >= 100)
                    & (d["curve_ahead"][mask] > 0.015)
                    & (d["estimated_states"][:-1, 6][mask] < -0.5)
                )
                if suite in ("bends", "additional"):
                    start = np.flatnonzero(mask)[0]
                    np.testing.assert_array_equal(
                        ref["commands"][:start], d["commands"][:start]
                    )
                    np.testing.assert_array_equal(
                        ref["speed_caps"][: start + 1], d["unsmoothed"][: start + 1]
                    )

            r.update(source=name, variant=arm if ref is not None else "previous")
            hits.extend({**{k: r[k] for k in KEYS}, **hit} for hit in events)
            rows.append(r)
            if ref is None:
                ref = d
                continue
            i = int(np.flatnonzero(ref["reanchors"])[0])
            for k in (
                "anchor",
                "wheel_reading",
                "weight",
                "active",
                "evidence",
                "bias_mps",
            ):
                np.testing.assert_array_equal(ref[k], d[k])
            n = min(len(ref["commands"]), len(d["commands"]))
            changed = np.flatnonzero(
                (d["commands"][:n] != ref["commands"][:n]).any(axis=1)
            )
            first = int(changed[0]) if len(changed) else n
            assert first >= i
            r["first_change_s"] = first * 0.1 if len(changed) else None
            for k in (
                "true_states",
                "estimated_states",
                "variance",
                "applied_commands",
                "speed_caps",
            ):
                m = i if k == "speed_caps" else first + int(k != "applied_commands")
                np.testing.assert_array_equal(ref[k][:m], d[k][:m])
            if arm in ("yaw", "drive"):
                np.testing.assert_array_equal(
                    ref["speed_caps"][: first + 1], d["speed_caps"][: first + 1]
                )
            if suite == "braking":
                assert first == 554
            if arm == "yaw":
                assert first == (329 if s == 5903 else 292)
    out.mkdir(parents=True, exist_ok=False)
    write(out / "runs.csv", rows)
    if suite == "regression":
        for label, group in (("original", OLD), ("incidents", INCIDENTS)):
            rr = [r for r in rows if (r["case"], r["seed"], r["fault"]) in group]
            write(out / (label + ".csv"), list(aggregate(rr)))
    elif suite == "pilot":
        for label, group in (("yaw", INCIDENTS), ("drive", PILOT)):
            rr = [r for r in rows if (r["case"], r["seed"], r["fault"]) in group]
            write(out / (label + ".csv"), list(aggregate(rr)))
    else:
        write(out / "summary.csv", list(aggregate(rows)))
    if hits:
        write(out / "events.csv", hits)
    (out / "manifests.json").write_text(json.dumps(manifests, indent=2) + "\n")
    print(len(rows), "records verified")
    for a, b in zip(rows[::2], rows[1::2]):
        print(
            b["case"],
            b["seed"],
            b["fault"],
            b["variant"],
            b["success"],
            *[
                round(r[k], 3)
                for k in ["duration_s", "unsettled_s", "next40m_rmse_m", "yaw_peak"]
                for r in [a, b]
            ],
            b["assist_ticks"],
            b["protected_ticks"]
        )


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Assertions required")
    check(Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]))
