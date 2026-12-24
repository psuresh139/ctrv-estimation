"""Audit the complete paired design from saved traces. No simulator imports."""

import argparse
from pathlib import Path
import csv
import json
import sys
from collections import defaultdict
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from audit import audit, check

FLAGS = "speed yaw_rate yaw_acceleration longitudinal_acceleration lateral_acceleration steering steering_rate".split()
IDENTITY = ("case", "seed", "fault", "variant")
OLD = [("early", 5600), ("early", 5601), ("late", 5602), ("late", 5603)]
NEW = [("early", 5700), ("late", 5701)]
FAULTS = ("clean", "burst", "negative", "delayed")
COLUMNS = "case seed fault variant source completed success duration_s physical_ticks yaw_accel_ticks lateral_ticks first_physical_s lateral_peak_mps2 ay_6p5 lateral_excess_mps cross_track_rmse_m max_cross_m offtrack_s outage_pos_rmse_m outage_track_m post_cross_rmse_m stable_s first_fix_s end_speed_bias_est_mps bias_error_end_mps bias_rmse_mps bias_coverage_pct speed_coverage_pct rejected downweighted anchors trims evaluated fallback_count brake_ticks along_m across_m offset_m post_sse_m2 route_sse_m2".split()


def matrix(cases, faults, variants):
    return {(c, s, f, v) for c, s in cases for f in faults for v in variants}


def design():
    prior = matrix(OLD, ("clean", "bias", "burst"), ("robust",)) | matrix(
        OLD, ("burst",), ("guard",)
    )
    main = (
        matrix(OLD, ("clean",), ("lateral",))
        | matrix(OLD, ("burst",), ("brake",))
        | matrix(OLD[:2], ("burst",), ("drop", "robust"))
        | matrix(OLD, ("bias",), ("model", "direct", "joint"))
        | matrix(NEW, FAULTS, ("robust", "lateral", "combined"))
    )
    extra = (
        matrix(OLD, ("clean",), ("shield",))
        | matrix(OLD, ("burst",), ("position",))
        | matrix(NEW, FAULTS, ("shield", "shield_joint"))
    )
    return prior, main, extra, matrix(NEW, ("delayed",), ("limited",))


def write(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def noise(seed, stream, sd, n):
    return np.random.default_rng(np.random.SeedSequence([seed, stream])).normal(
        0, sd, n
    )


def verify(r, d, source):
    seed, f, v = r["seed"], r["fault"], r["variant"]
    if v == "limited":
        v = "shield_joint"
        a = d["pre_fallback_limit"].copy()
        ix = d["fallback"]
        center = d["estimated_states"][:-1, 7][ix]
        a[ix, 1] = np.clip(
            center + np.clip(a[ix, 1] - center, -0.02, 0.02),
            -np.deg2rad(35),
            np.deg2rad(35),
        )
        np.testing.assert_allclose(a, d["commands"], atol=1e-12, rtol=0)
    n = len(d["gps"])
    j = np.flatnonzero(~d["gps"]) + 1
    true, estimated = d["true_states"][j], d["estimated_states"][j]
    t = np.arange(100)
    shift = np.zeros(100)
    if f == "burst" and v != "drop":
        shift[30:35] = 4
    if f == "bias":
        shift[:] = 0.4
    if f == "negative":
        shift[:] = -0.4
    if f == "delayed":
        shift[40:] = 0.4
    np.testing.assert_array_equal(d["shift"], shift)
    np.testing.assert_allclose(
        d["wheel_reading"] - shift - true[:, 2],
        noise(seed, 41209, 0.2, n)[j - 1],
        atol=1e-12,
        rtol=0,
    )
    anchored = (t % 10 == 0) & (v in ("direct", "joint", "combined", "shield_joint"))
    dropped = (t >= 30) & (t < 35) & (v == "drop")
    w = d["weight"]
    if v != "guard":
        target = (1 + np.cos(np.pi * np.clip((np.sqrt(d["nis"]) - 3) / 2, 0, 1))) / 2
        target[dropped] = 0
        np.testing.assert_allclose(w, target, atol=1e-14)
    else:
        np.testing.assert_array_equal(w, 1)
    trims = evaluated = braking = 0
    offset = 0.0
    if source != "archive":
        np.testing.assert_array_equal(d["anchor_present"], anchored)
        np.testing.assert_array_equal(d["dropped"], dropped)
        np.testing.assert_allclose(
            d["anchor"][anchored] - true[anchored, 2],
            noise(seed, 87231, 0.15, n)[j[anchored] - 1],
            rtol=0,
            atol=1e-12,
        )
        np.testing.assert_array_equal(d["anchor"][~anchored], 0)
        delta = (
            d["pre_fallback_limit"] if source == "fallback" else d["commands"]
        ) - d["after_guard"]
        if v in ("shield", "shield_joint", "lateral", "combined"):
            np.testing.assert_array_equal(delta[:, 0], 0.0)
            np.testing.assert_array_equal(d["trimmed"], delta[:, 1] != 0)
            trims = int(d["trimmed"].sum())
            scale, limit = (0.4, 0.03) if v.startswith("shield") else (0.2, 0.02)
            assert np.all(
                abs(delta[:, 1])
                <= np.minimum(scale * abs(d["after_guard"][:, 1]), limit) + 1e-12
            )
            assert np.all(delta[:, 1] * d["after_guard"][:, 1] <= 0)
            if v.startswith("shield"):
                evaluated = int(d["nonlinear"].sum())
                assert np.all(~d["trimmed"] | d["nonlinear"])
        elif v == "brake":
            mask = np.zeros(n, bool)
            mask[j[w == 0]] = True
            np.testing.assert_array_equal(mask, d["diagnostic_brake"])
            np.testing.assert_array_equal(delta[~mask], 0)
            np.testing.assert_array_equal(delta[:, 1], 0)
            np.testing.assert_array_equal(d["commands"][mask, 0], -5.0)
            braking = int(mask.sum())
        else:
            np.testing.assert_array_equal(delta, 0)
        if v == "position":
            angle = estimated[:, 3]
            increments = (d["innovation"] * (w == 0) * 0.1)[:, None] * np.stack(
                [np.cos(angle), np.sin(angle)], axis=1
            )
            np.testing.assert_allclose(
                d["planning_offset"], np.cumsum(increments, axis=0), atol=1e-12
            )
            offset = float(np.linalg.norm(d["planning_offset"][-1]))
    # Evaluate measurement uncertainty only during the outage.
    diff = estimated - true
    q = diff[:, 2] / np.sqrt(d["variance"][j, 2])
    b_end = rmse = b_error = b_cover = None
    if v in ("joint", "model", "combined", "shield_joint"):
        idx = slice(40 if f == "delayed" else 0, None)
        # A transient slip is not a persistent bias.
        target = np.zeros(100) if f == "burst" else shift
        b = d["bias_mps"]
        e = b - target
        assert np.all(d["bias_var"] > 0)
        b_end = b[-1]
        b_error = e[-1]
        rmse = np.sqrt(np.mean(e[idx] ** 2))
        b_cover = 100 * np.mean(abs(e[idx]) <= 1.959964 * np.sqrt(d["bias_var"][idx]))
    longitudinal = diff[:, 0] * np.cos(true[:, 3]) + diff[:, 1] * np.sin(true[:, 3])
    lateral = diff[:, 1] * np.cos(true[:, 3]) - diff[:, 0] * np.sin(true[:, 3])
    np.testing.assert_array_equal(
        d["lateral_acceleration"], abs(d["lateral"]) > 3 + 1e-7
    )
    check(r["max_cross_m"], max(d["cross"]))
    check(r["lateral_peak_mps2"], max(abs(d["lateral"])))
    check(r["offtrack_s"], 0.1 * np.sum(d["cross"] > 5))
    post = d["cross"][j[-1] : j[-1] + 100]
    assert len(post) == 100
    check(r["post_cross_rmse_m"], np.sqrt(np.mean(post**2)))
    r.update(
        source=source,
        yaw_accel_ticks=int(d["yaw_acceleration"].sum()),
        lateral_ticks=int(d["lateral_acceleration"].sum()),
        physical_ticks=int(np.any([d[k] for k in FLAGS], axis=0).sum()),
        ay_6p5=d["lateral"][64],
        outage_track_m=np.sqrt(np.mean(d["cross"][j - 1] ** 2)),
        end_speed_bias_est_mps=b_end,
        bias_error_end_mps=b_error,
        bias_rmse_mps=rmse,
        bias_coverage_pct=b_cover,
        speed_coverage_pct=100 * np.mean(abs(q) <= 1.959964),
        rejected=int(((w == 0) & ~dropped).sum()),
        downweighted=int(((w > 0) & (w < 1)).sum()),
        anchors=int(anchored.sum()),
        trims=trims,
        evaluated=evaluated,
        fallback_count=int(d["fallback"].sum()),
        brake_ticks=braking,
        along_m=longitudinal[40:].mean(),
        across_m=lateral[40:].mean(),
        offset_m=offset,
        post_sse_m2=np.sum(post**2),
        route_sse_m2=np.sum(d["cross"] ** 2),
    )
    return {k: r[k] for k in COLUMNS}


def load_group(folder, expected, source):
    manifest = json.loads((folder / "manifest.json").read_text())
    jobs = set(map(tuple, manifest["jobs"]))
    assert len(jobs) == len(manifest["jobs"])
    assert manifest["scenarios"]["early"] == [5, 10] and manifest["scenarios"][
        "late"
    ] == [15, 10]
    if source == "archive":
        assert expected <= jobs
    else:
        assert (
            expected == jobs
            and manifest["anchor_sd_mps"] == 0.15
            and manifest["anchor_period_ticks"] == 10
        )
    rows = []
    for job in sorted(expected):
        tag = "-".join(map(str, job))
        r = json.loads((folder / (tag + ".json")).read_text())
        assert (
            tuple(r[k] for k in IDENTITY) == job
            and r["policy"] == "recover_tight_wheel"
            and r["error"] is None
        )
        with np.load(folder / (tag + ".npz")) as d:
            audit(r, d, manifest)
            rows.append(verify(r, d, source))
    return rows, manifest


def summarize(rows):
    # The two duplicated early seed replays verify reproducibility and are excluded.
    grouped = defaultdict(list)
    for r in rows:
        seed, v, f = r["seed"], r["variant"], r["fault"]
        if seed < 5700 and v == "robust" and r["source"] == "main":
            continue
        grouped[("replay" if seed < 5700 else "new", f, v)].append(r)
    for (phase, f, v), group in sorted(grouped.items()):
        out = dict(phase=phase, fault=f, variant=v, n=len(group))
        for k in (
            "completed",
            "success",
            "physical_ticks",
            "fallback_count",
            "rejected",
            "trims",
            "evaluated",
        ):
            out[k] = sum(r[k] for r in group)
        for k in (
            "outage_pos_rmse_m",
            "cross_track_rmse_m",
            "outage_track_m",
            "post_cross_rmse_m",
            "speed_coverage_pct",
            "end_speed_bias_est_mps",
            "bias_rmse_mps",
            "bias_coverage_pct",
            "duration_s",
            "along_m",
            "across_m",
            "offset_m",
        ):
            vals = [r[k] for r in group if r[k] is not None]
            out[k] = np.mean(vals) if vals else None
        out["peak_abs_ay"] = max(r["lateral_peak_mps2"] for r in group)
        out["worst_cross_m"] = max(r["max_cross_m"] for r in group)
        yield out


def rescore(archive, main, extra, fallback, out):
    rows = []
    manifests = {}
    for source, folder, expected in zip(
        ("archive", "main", "extra", "fallback"),
        (archive, main, extra, fallback),
        design(),
    ):
        data, m = load_group(folder, expected, source)
        rows += data
        manifests[source] = m
        print(source, len(data), "verified")
    for c, s in OLD:
        tag = f"{c}-{s}-burst-"
        with np.load(archive / (tag + "robust.npz")) as base, np.load(
            archive / (tag + "guard.npz")
        ) as std:
            i = np.flatnonzero(~base["gps"])[30] + 1
            np.testing.assert_allclose(std["commands"][i : i + 5, 0], -5.0, atol=1e-6)
            for folder, v in [(main, "brake"), (extra, "position")]:
                with np.load(folder / (tag + v + ".npz")) as d:
                    np.testing.assert_array_equal(
                        d["commands"][:i], base["commands"][:i]
                    )
                    np.testing.assert_array_equal(
                        d["estimated_states"][: i + 1],
                        base["estimated_states"][: i + 1],
                    )
            if c == "early":
                for name in ("robust", "drop"):
                    with np.load(main / (tag + name + ".npz")) as d:
                        for k in (
                            "true_states",
                            "estimated_states",
                            "commands",
                            "variance",
                            "indices",
                        ):
                            np.testing.assert_array_equal(d[k], base[k])
    for case, seed in NEW:
        prefix = f"{case}-{seed}-delayed-"
        with np.load(extra / (prefix + "shield_joint.npz")) as baseline, np.load(
            fallback / (prefix + "limited.npz")
        ) as limited:
            changed = np.flatnonzero(
                np.any(limited["pre_fallback_limit"] != limited["commands"], axis=1)
            )
            i = int(changed[0]) if changed.size else len(baseline["commands"])
            np.testing.assert_array_equal(
                limited["commands"][:i], baseline["commands"][:i]
            )
            np.testing.assert_array_equal(
                limited["true_states"][: i + 1], baseline["true_states"][: i + 1]
            )
            if changed.size:
                assert baseline["fallback"][i] and limited["fallback"][i]
                np.testing.assert_array_equal(
                    limited["pre_fallback_limit"][i], baseline["commands"][i]
                )
            print(seed, "fallback limits at", changed)
    out.mkdir(parents=True, exist_ok=False)
    write(out / "routes.csv", rows)
    write(out / "summary.csv", list(summarize(rows)))
    (out / "manifests.json").write_text(json.dumps(manifests, indent=2) + "\n")
    print("Early drop equivalence and all paired prefixes verified")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Audit requires enabled assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    for k in ("archive", "main", "extra", "fallback", "out"):
        parser.add_argument(k, type=Path)
    rescore(**vars(parser.parse_args()))
