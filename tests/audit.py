"""Check the packaged studies and reproduce selected summary statistics."""

import csv
import hashlib
import json
from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parents[1]


def read(folder, name):
    with (folder / name).open() as f:
        return list(csv.DictReader(f))


for study, first in [("study", 2000), ("replication", 3000)]:
    folder = root / "results" / study
    manifest = json.loads((folder / "manifest.json").read_text())
    for f, expected in manifest["files"].items():
        assert hashlib.sha256((root / f).read_bytes()).hexdigest() == expected, f
    rows = read(folder, "runs.csv")
    assert len(rows) == manifest["runs"] == 3840 and not manifest["failures"]
    keys = ["route", "case", "mode", "method", "gate", "effort"]

    def key(r):
        return tuple(r[k] for k in keys)

    cells = {}
    for row in rows:
        assert not row["failure"]
        seed = int(row["seed"])
        cell = cells.setdefault(key(row), {})
        assert seed not in cell
        cell[seed] = row
        assert int(row["missing"]) == (100 if "10s" in row["case"] else 0)
        assert int(row["strict"]) == int(
            int(row["completed"])
            and int(row["on_track"])
            and not float(row["violation_pct"])
        )
        for k, v in row.items():
            if k not in keys + ["failure"] and v:
                assert np.isfinite(float(v))
    summaries = read(folder, "summary.csv")
    assert len(summaries) == len(cells) == 96
    for summary in summaries:
        block = cells[key(summary)]
        assert set(block) == set(range(first, first + 40))
        for k in (
            "completed",
            "strict",
            "cross_rmse_m",
            "position_rmse_m",
            "violation_pct",
        ):
            np.testing.assert_allclose(
                np.mean([float(x[k]) for x in block.values()]),
                float(summary[k]),
                atol=1e-12,
            )
    for r in read(folder, "paired.csv"):
        base = dict(r)
        field, value = {
            "split_minus_joint": ("gate", "1"),
            "gate_minus_no_gate": ("gate", "0"),
            "4R_minus_R": ("effort", "1"),
            "ukf_minus_ekf": ("method", "ekf"),
        }[r["contrast"]]
        base[field] = value
        a, b = cells[key(r)], cells[key(base)]
        metric = r["metric"]
        delta = np.mean([float(a[s][metric]) - float(b[s][metric]) for s in a])
        np.testing.assert_allclose(float(r["delta"]), delta, atol=1e-12)
    print(study, "verified", len(rows), "runs and", len(cells), "cells")
