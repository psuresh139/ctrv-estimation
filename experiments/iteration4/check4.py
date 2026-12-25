"""Independently score the desktop archives. No vehicle rollout or controller calls."""

from pathlib import Path
import csv, json, sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "reference")]
from audit import audit, check
from ctrv.vehicle import derivative

FLAGS = "speed yaw_rate yaw_acceleration longitudinal_acceleration lateral_acceleration steering steering_rate".split()
KEYS = "case seed fault variant".split()
METRICS = "duration_s post_cross_rmse_m next40m_rmse_m unsettled_s cross_track_rmse_m outage_pos_rmse_m stable_s max_cross_m lateral_peak_mps2 yaw_peak yaw_25p8 speed_coverage_pct reentry_peak physical_steps yaw_steps lateral_steps fallback_steps anchor_count rejected yaw_trims cap_trims switch_s delay_s switch_position_m final_bias_mps".split()
ARCH = "extra-1697982"
DEV = "dev4-b29f56a"
TEST = "fresh4-3eeaa74"


def design():
    old = [("early", 5600), ("early", 5601), ("late", 5602), ("late", 5603)]
    recent = [("early", 5700), ("late", 5701)]
    dev = {}
    for c, s in old:
        for v in ("preview", "settle"):
            dev[c, s, "clean", v] = ARCH, "shield"
        dev[c, s, "bias", "estimate"] = "round2-0a6e279", "robust"
    for c, s in recent:
        dev[c, s, "clean", "yaw"] = ARCH, "shield_joint"
        dev[c, s, "delayed", "yaw_limit"] = "fallback-12bd02d", "limited"
        for f in ("clean", "burst", "negative", "delayed"):
            dev[c, s, f, "adaptive"] = ARCH, "shield"
    fresh = {
        (c, s, f, "stack"): (TEST, "baseline")
        for s in (5800, 5801)
        for c in ("early", "late")
        for f in ("clean", "burst", "negative", "delayed")
    }
    return dev, fresh


def noise(seed, channel, sd, n):
    return np.random.default_rng(np.random.SeedSequence([seed, channel])).normal(
        0, sd, n
    )


def score(r, d, manifest, *, phase=None):
    audit(r, d, manifest)
    k = np.flatnonzero(~d["gps"]) + 1
    n = r["steps"]
    seed, f, v = r["seed"], r["fault"], r["variant"]
    x = d["true_states"]
    yaw = derivative(x[1:], d["applied_commands"], 0.9)[:, 4]
    if "yaw_accel" in d:
        np.testing.assert_allclose(d["yaw_accel"], yaw, atol=1e-12, rtol=0)
    np.testing.assert_array_equal(d["yaw_acceleration"], abs(yaw) > 1.5 + 1e-7)
    np.testing.assert_array_equal(
        d["lateral_acceleration"], abs(d["lateral"]) > 3 + 1e-7
    )
    check(r["lateral_peak_mps2"], np.max(abs(d["lateral"])))
    check(r["max_cross_m"], d["cross"].max())
    post = d["cross"][k[-1] : k[-1] + 100]
    assert len(post) == 100
    check(r["post_cross_rmse_m"], np.sqrt(np.mean(post**2)))
    # From the first accepted fix, compare equal travel as well as equal time.
    first = np.flatnonzero(d["reanchors"])[0]
    distances = np.linalg.norm(np.diff(x[first:, :2], axis=0), axis=1)
    assert distances.sum() >= 40
    weights = np.diff(np.minimum(np.r_[0.0, np.cumsum(distances)], 40.0))
    spatial = np.sqrt(weights @ (d["cross"][first:] ** 2) / 40.0)
    window = slice(first, first + 100)
    error = np.linalg.norm((x - d["estimated_states"])[window, :2], axis=1)
    unsettled = 0.1 * np.sum((error > 2) | (d["cross"][first - 1 : first + 99] > 2))
    t = np.arange(100)
    shift = {
        "clean": np.zeros(100),
        "burst": 4.0 * ((t >= 30) & (t < 35)),
        "negative": np.full(100, -0.4),
        "delayed": 0.4 * (t >= 40),
        "bias": np.full(100, 0.4),
    }[f]
    np.testing.assert_array_equal(d["shift"], shift)
    z = d["wheel_reading"]
    np.testing.assert_allclose(
        z - shift - x[k, 2], noise(seed, 41209, 0.2, n)[k - 1], atol=1e-12, rtol=0
    )
    if phase is None:
        phase = {5800: 3, 5801: 7}.get(seed, 0)
    use = v in (
        "estimate",
        "adaptive",
        "stack",
        "yaw",
        "yaw_limit",
        "limited",
        "shield_joint",
    )
    present = (t % 10 == phase) & use
    if "anchor_present" in d:
        np.testing.assert_array_equal(d["anchor_present"], present)
        np.testing.assert_allclose(
            d["anchor"][present] - x[k[present], 2],
            noise(seed, 87231, 0.15, n)[k[present] - 1],
            atol=1e-12,
            rtol=0,
        )
    caps = d.get("base_cap", d["speed_caps"]) - d["speed_caps"]
    assert min(caps) >= -1e-12
    if v not in ("stack", "settle", "preview"):
        np.testing.assert_array_equal(caps, 0.0)
    else:
        first = np.flatnonzero(d["reanchors"])[0]
        np.testing.assert_array_equal(caps[:first], 0.0)
    yaw_trims = 0
    if "yaw_changed" in d:
        change = d["pre_fallback_limit"] - d["pre_yaw"]
        np.testing.assert_array_equal(d["yaw_changed"], change[:, 1] != 0.0)
        assert np.all(change[:, 0] == 0.0) and abs(change[:, 1]).max() <= 0.02 + 1e-12
        assert np.all(d["yaw_risk"][d["yaw_changed"]] > 1.5)
        yaw_trims = int(d["yaw_changed"].sum())
    if "pre_fallback_limit" in d:
        out = d["pre_fallback_limit"].copy()
        if v in ("limited", "yaw_limit", "baseline", "stack"):
            mask = d["fallback"]
            center = d["estimated_states"][:-1, 7][mask]
            out[mask, 1] = np.clip(
                center + np.clip(out[mask, 1] - center, -0.02, 0.02),
                -np.deg2rad(35),
                np.deg2rad(35),
            )
        np.testing.assert_allclose(out, d["commands"], rtol=0, atol=1e-12)
    switch = delay = jump = None
    if "active" in d:
        # Rebuild usable contrasts and every suffix directly, without detector code.
        pairs = []
        evidence = 0.0
        for i in range(100):
            if switch is None and present[i] and d["weight"][i] != 0:
                delta = z[i] - d["anchor"][i]
                if abs(delta) <= 1.25:
                    pairs.append(np.clip(delta / 0.25, -3.0, 3.0))
                    evidence = max(
                        [0.0]
                        + [
                            abs(sum(pairs[-j:])) / np.sqrt(j)
                            for j in range(3, min(10, len(pairs)) + 1)
                        ]
                    )
                    if evidence >= 3.1:
                        switch = i / 10
                        delay = (
                            switch - (4.0 if f == "delayed" else 0.0)
                            if f in ("negative", "delayed", "bias")
                            else None
                        )
                        jump = d["position_correction"][i]
            assert (switch is not None) == d["active"][i]
            assert abs(evidence - d["evidence"][i]) < 1e-10
    e = d["estimated_states"][k, 2] - x[k, 2]
    r.update(
        next40m_rmse_m=spatial,
        unsettled_s=unsettled,
        yaw_peak=max(abs(yaw)),
        yaw_25p8=yaw[257],
        speed_coverage_pct=100
        * np.mean(abs(e) <= 1.959964 * np.sqrt(d["variance"][k, 2])),
        reentry_peak=max(post),
        physical_steps=int(np.any([d[q] for q in FLAGS], axis=0).sum()),
        yaw_steps=int(d["yaw_acceleration"].sum()),
        lateral_steps=int(d["lateral_acceleration"].sum()),
        fallback_steps=int(d["fallback"].sum()),
        anchor_count=int(present.sum()),
        rejected=int((d["weight"] == 0).sum()),
        yaw_trims=yaw_trims,
        cap_trims=int((caps > 0).sum()),
        switch_s=switch,
        delay_s=delay,
        switch_position_m=jump,
        final_bias_mps=d["bias_mps"][-1] if use else None,
    )
    return {q: r[q] for q in KEYS + ["completed", "success"] + METRICS}


def write(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def review(folder, group):
    dev, fresh = design()
    jobs = dev if group == "dev" else fresh
    collection = DEV if group == "dev" else TEST
    manifest = json.loads((folder / collection / "manifest.json").read_text())
    required = set(jobs)
    if group == "fresh":
        required |= {(c, s, f, "baseline") for c, s, f, v in jobs}
    assert (
        len(manifest["jobs"]) == len(required)
        and set(map(tuple, manifest["jobs"])) == required
    )
    assert manifest["scenarios"]["early"] == [5, 10] and manifest["scenarios"][
        "late"
    ] == [15, 10]
    result = []
    for (c, s, f, v), (other, old) in jobs.items():
        pair = []
        for name, arm in ((other, old), (collection, v)):
            path = folder / name / f"{c}-{s}-{f}-{arm}"
            r = json.loads(path.with_suffix(".json").read_text())
            assert [r[q] for q in KEYS] == [c, s, f, arm] and r["error"] is None
            with np.load(path.with_suffix(".npz"), allow_pickle=False) as z:
                data = dict(z)
                pair.append((score(r, z, manifest), data))
        (base, a), (trial, b) = pair
        if group == "dev":
            if v in ("estimate", "adaptive"):
                ix = np.flatnonzero(b["active"])
                n = (
                    np.flatnonzero(~b["gps"])[ix[0]] + 1
                    if ix.size
                    else len(a["commands"])
                )
                np.testing.assert_array_equal(a["commands"][:n], b["commands"][:n])
                for name in ("estimated_states", "variance"):
                    np.testing.assert_array_equal(a[name][:n], b[name][:n])
                if not ix.size:
                    for name in (
                        "commands",
                        "estimated_states",
                        "variance",
                        "true_states",
                    ):
                        np.testing.assert_array_equal(a[name], b[name])
            else:
                flags = b["yaw_changed"] if v.startswith("yaw") else b["reanchors"]
                n = np.flatnonzero(flags)[0] if flags.any() else len(a["commands"])
                np.testing.assert_array_equal(a["commands"][:n], b["commands"][:n])
                np.testing.assert_array_equal(
                    a["true_states"][: n + 1], b["true_states"][: n + 1]
                )
        for role, item in (("base", base), ("trial", trial)):
            result.append(dict(group=group, comparison=v, role=role, **item))
    print(group, len(jobs), "matched pairs verified")
    return result, manifest


def aggregate(rows):
    for group, v, f, role in sorted(
        {
            (
                r["group"],
                r["comparison"],
                r["fault"] if r["group"] == "fresh" else "all",
                r["role"],
            )
            for r in rows
        }
    ):
        subset = [
            r
            for r in rows
            if r["group"] == group
            and r["comparison"] == v
            and (r["fault"] == f or f == "all")
            and r["role"] == role
        ]
        item = dict(
            group=group,
            comparison=v,
            fault=f,
            role=role,
            n=len(subset),
            completed=sum(r["completed"] for r in subset),
            success=sum(r["success"] for r in subset),
            activations=sum(r["switch_s"] is not None for r in subset),
            stable_routes=sum(r["stable_s"] is not None for r in subset),
        )
        for key in METRICS:
            a = [r[key] for r in subset if r[key] is not None]
            item[key] = (
                sum(a)
                if key.endswith("_steps") or key in ("yaw_trims", "rejected")
                else np.mean(a) if a else None
            )
        item["worst_yaw"] = max(r["yaw_peak"] for r in subset)
        item["worst_lateral"] = max(r["lateral_peak_mps2"] for r in subset)
        item["worst_cross_m"] = max(r["max_cross_m"] for r in subset)
        yield item


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Audit requires assertions")
    root, out = map(Path, sys.argv[1:])
    rows = []
    info = {}
    for group in ("dev", "fresh"):
        data, info[group] = review(root, group)
        rows += data
    out.mkdir(parents=True, exist_ok=False)
    write(out / "pairs.csv", rows)
    write(out / "summary.csv", list(aggregate(rows)))
    (out / "manifests.json").write_text(json.dumps(info, indent=2) + "\n")
