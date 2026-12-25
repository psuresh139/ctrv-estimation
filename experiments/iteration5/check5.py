"""Independent checks for matched release trials, offline from recorded motion."""

from pathlib import Path
import json, sys
from collections import defaultdict
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "iteration4"))
from check4 import score, write, KEYS
from ctrv.vehicle import derivative

PHASE = {5800: 3, 5801: 7, 5900: 1, 5901: 4, 5902: 6, 5903: 9, 6000: 2, 6001: 8}
EARLY = {
    5900: {"clean", "negative"},
    5901: {"burst", "delayed"},
    5902: {"clean", "negative"},
    5903: {"burst", "delayed"},
}
CASES = [
    ("early" if f in early else "late", s, f)
    for s, early in EARLY.items()
    for f in ("clean", "burst", "negative", "delayed")
]
PILOT = [("early", s, f) for s in (5800, 5801) for f in ("clean", "delayed")]


def violations(d):
    """Reconstruct all seven checks and the route corridor at sample endpoints."""
    states = d["true_states"]
    z = states[1:]
    rates = derivative(z, d["applied_commands"], 0.9)
    checks = {
        "speed": (np.hypot(z[:, 2], z[:, 5]), 0, 15),
        "yaw_rate": (z[:, 4], -0.6, 0.6),
        "yaw_acceleration": (rates[:, 4], -1.5, 1.5),
        "longitudinal_acceleration": (rates[:, 2] - z[:, 4] * z[:, 5], -5, 3),
        "lateral_acceleration": (rates[:, 5] + z[:, 4] * z[:, 2], -3, 3),
        "steering": (z[:, 7], -np.deg2rad(35), np.deg2rad(35)),
        "steering_rate": (np.diff(states[:, 7]) / 0.1, -np.pi / 4, np.pi / 4),
        "track_corridor": (d["cross"], 0, 5),
    }
    for key, (val, lo, hi) in checks.items():
        eps = 0 if key == "track_corridor" else 1e-7
        mask = (val < lo - eps) | (val > hi + eps)
        np.testing.assert_array_equal(d[key], mask)
        for j in np.flatnonzero(mask):
            yield dict(
                time_s=d["times"][j + 1],
                metric=key,
                value=val[j],
                limit=lo if val[j] < lo else hi,
                fallback=bool(d["fallback"][j]),
                yaw_screen=bool(d["yaw_changed"][j]) if "yaw_changed" in d else False,
                yaw_risk=d["yaw_risk"][j] if "yaw_risk" in d else None,
                steer_noise_rad=d["applied_commands"][j, 1] - d["commands"][j, 1],
            )


def record(folder, job, manifest, *, phase=None):
    c, s, f, v = job
    name = folder / "-".join(map(str, job))
    r = json.loads(name.with_suffix(".json").read_text())
    assert r["error"] is None and tuple(r[k] for k in KEYS) == job
    assert r["policy"] == "recover_tight_wheel"
    with np.load(name.with_suffix(".npz"), allow_pickle=False) as z:
        # All release candidates inherit the same sensor, yaw and fallback rules.
        role = "baseline" if v == "baseline" else "stack"
        item = score(
            dict(r, variant=role),
            z,
            manifest,
            phase=PHASE[s] if phase is None else phase,
        )
        d = dict(z)
    i = int(np.flatnonzero(d["reanchors"])[0])
    x = d["true_states"]
    err = np.linalg.norm(
        x[i : i + 100, :2] - d["estimated_states"][i : i + 100, :2], axis=1
    )
    track = d["cross"][i - 1 : i + 99]
    a, b = err > 2, track > 2
    both = a & b
    distance = np.linalg.norm(np.diff(x[i : i + 101, :2], axis=0), axis=1).sum()
    assert abs((a | b).sum() * 0.1 - item["unsettled_s"]) < 1e-10
    delta = np.zeros(len(x) - 1)
    crossing = np.zeros_like(delta)
    if v not in ("baseline", "stack"):
        np.testing.assert_array_equal(d["return_tick"][:i], -1)
        np.testing.assert_array_equal(d["return_tick"][i:], np.arange(len(x) - 1 - i))
        extended = "after_crossing" in d
        original = d["after_crossing"] if extended else d["after_guide"]
        np.testing.assert_array_equal(d["after_guard"][:, 0], original[:, 0])
        before = d["after_guide"]
        if extended or v in ("guard", "center"):
            after = d["before_center"] if v == "center" else d["after_guide"]
            if extended:
                after = original
            before = d["before_crossing"]
            assert np.all(d["speed_caps"][i:] <= (13.75 if extended else 12.5))
            np.testing.assert_array_equal(before[:, 0], original[:, 0])
            z = d["estimated_states"][:-1]
            sd = np.sqrt(d["variance"][:-1, 2])
            side = np.sign(before[:, 1])
            eligible = (
                (z[:, 2] + 2 * sd >= 8)
                & (side * z[:, 4] < -0.04)
                & (side * z[:, 7] <= 0)
            )
            eligible[:i] = False
            expected = np.where(
                eligible,
                side * np.minimum(side * before[:, 1], side * z[:, 7] + 0.04),
                before[:, 1],
            )
            np.testing.assert_allclose(after[:, 1], expected, rtol=0, atol=1e-12)
            crossing = after[:, 1] - before[:, 1]
        delta = before[:, 1] - d["after_guard"][:, 1]
        assert (
            np.max(abs(delta))
            <= {"half": 0.04, "guard": 0.04, "center": 0.04, "medium": 0.06}.get(
                v, 0.04 if extended else 0.085
            )
            + 1e-12
        )
        assert np.max(abs(np.diff(delta))) <= 0.012 + 1e-12
        assert (delta[:i] == 0.0).all() and (delta[i + 73 :] == 0.0).all()
        if v == "release":
            np.testing.assert_array_equal(delta, 0.0)
        np.testing.assert_array_equal(
            d["trimmed"], np.any(d["after_guide"] != d["pre_yaw"], axis=1)
        )
    item.update(
        variant=v,
        path_first10_s=0.1 * b.sum(),
        path_after10_s=0.1 * (d["cross"][i + 99 :] > 2).sum(),
        path_whole_s=0.1 * (d["cross"] > 2).sum(),
        pose_only_s=0.1 * (a & ~b).sum(),
        path_only_s=0.1 * (~a & b).sum(),
        both_s=0.1 * both.sum(),
        travelled_10s_m=distance,
        unsettled_late_s=0.1 * (a | b)[40:].sum(),
        crossing_ticks=int(np.sum(abs(crossing) > 1e-12)),
        speed_peak_mps=float(np.hypot(x[1:, 2], x[1:, 5]).max()),
        guide_ticks=int(np.sum(abs(delta) > 1e-12)),
        max_guide_rad=float(max(abs(delta))),
        cap_active_s=item["cap_trims"] * 0.1,
        return_s=d["times"][i],
        post_pose_rmse_m=np.sqrt(np.mean(err**2)),
    )
    return item, d


def aggregate(records):
    groups = defaultdict(list)
    for r in records:
        for scope in ("all", r["case"], r["fault"], str(r["seed"])):
            groups[r["variant"], scope].append(r)
    for (v, scope), rr in groups.items():
        item = dict(variant=v, scope=scope, n=len(rr))
        for k in (
            "completed",
            "success",
            "physical_steps",
            "yaw_steps",
            "lateral_steps",
            "fallback_steps",
            "rejected",
        ):
            item[k] = int(sum(r[k] for r in rr))
        for k in (
            "duration_s",
            "unsettled_s",
            "path_first10_s",
            "path_after10_s",
            "path_whole_s",
            "pose_only_s",
            "path_only_s",
            "both_s",
            "unsettled_late_s",
            "next40m_rmse_m",
            "outage_pos_rmse_m",
            "post_cross_rmse_m",
            "post_pose_rmse_m",
            "cross_track_rmse_m",
            "travelled_10s_m",
            "cap_active_s",
            "crossing_ticks",
            "guide_ticks",
        ):
            item[k] = np.mean([r[k] for r in rr])
        for k in (
            "speed_peak_mps",
            "yaw_peak",
            "lateral_peak_mps2",
            "max_cross_m",
            "unsettled_s",
            "duration_s",
            "max_guide_rad",
        ):
            item["worst_" + k] = max(r[k] for r in rr)
        yield item


def review(cases, sources, out):
    manifests = {}
    for folder in sorted(set(sources.values())):
        m = json.loads((folder / "manifest.json").read_text())
        manifests[folder.name] = m
        assert m["scenarios"]["early"] == [5, 10] and m["scenarios"]["late"] == [15, 10]
        jobs = {
            (*job, v)
            for job in cases
            for v, source in sources.items()
            if source == folder
        }
        actual = set(map(tuple, m["jobs"]))
        assert len(actual) == len(m["jobs"])
        if folder.name == "fresh4-3eeaa74":
            assert jobs <= actual
        else:
            assert jobs == actual
        for _, s, _, _ in jobs:
            assert m["anchor_phase_by_seed"][str(s)] == PHASE[s]
    records = []
    events = []
    for c, s, f in cases:
        ref = None
        for v, folder in sources.items():
            r, d = record(folder, (c, s, f, v), manifests[folder.name])
            records.append(r)
            hits = list(violations(d))
            assert r["success"] == (r["completed"] and not hits)
            events.extend({**{k: r[k] for k in KEYS}, **hit} for hit in hits)
            if v == "baseline":
                continue
            if v == "stack":
                ref = d
                continue
            # Speed release and steering start after an accepted position fix.
            i = np.flatnonzero(ref["reanchors"])[0]
            for key in (
                "estimated_states",
                "true_states",
                "variance",
                "commands",
                "applied_commands",
                "speed_caps",
            ):
                n = i + int(key in ("estimated_states", "true_states", "variance"))
                np.testing.assert_array_equal(d[key][:n], ref[key][:n])
            for key in (
                "anchor",
                "wheel_reading",
                "weight",
                "active",
                "evidence",
                "bias_mps",
            ):
                np.testing.assert_array_equal(d[key], ref[key])
    out.mkdir(parents=True, exist_ok=False)
    if events:
        write(out / "events.csv", events)
    write(out / "runs.csv", records)
    write(out / "summary.csv", list(aggregate(records)))
    (out / "manifests.json").write_text(json.dumps(manifests, indent=2) + "\n")
    print(len(records), "routes verified")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Assertions required")
    root, kind, folder, out = sys.argv[1:]
    root = Path(root)
    if kind == "pilot":
        review(
            PILOT,
            dict(
                stack=root / "fresh4-3eeaa74",
                release=root / folder,
                guide=root / folder,
            ),
            Path(out),
        )
    elif kind == "gentle":
        review(
            PILOT,
            dict(
                stack=root / "fresh4-3eeaa74", half=root / folder, medium=root / folder
            ),
            Path(out),
        )
    elif kind == "validation":
        valid = [
            ("early" if f in early else "late", s, f)
            for s, early in [
                (6000, {"clean", "negative"}),
                (6001, {"burst", "delayed"}),
            ]
            for f in ("clean", "burst", "negative", "delayed")
        ]
        review(valid, {"stack": root / folder, "guard": root / folder}, Path(out))
    elif kind in ("replay", "prior"):
        ref = root / "fresh4-3eeaa74"
        prior = [
            (c, s, f)
            for c in ("early", "late")
            for s in (5800, 5801)
            for f in ("clean", "burst", "negative", "delayed")
        ]
        review(
            prior,
            {
                "baseline": ref,
                "stack": ref,
                ("half" if kind == "replay" else "guard"): root / folder,
            },
            Path(out),
        )
    elif kind in ("guide", "release", "half", "medium", "guard"):
        ref = root / "reference5-1c4d302"
        review(CASES, {"baseline": ref, "stack": ref, kind: root / folder}, Path(out))
    else:
        raise ValueError(kind)
