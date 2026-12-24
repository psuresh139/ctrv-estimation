"""Check published results from raw host measurements, without GPU hardware."""

from pathlib import Path
import hashlib, json
import numpy as np

root = Path(__file__).resolve().parents[1] / "results/rtx3060"


def read(filename):
    return json.loads((root / filename).read_text())


gpu = read("gpu.json")
assert (
    hashlib.sha256((root / gpu["input"]).read_bytes()).hexdigest()
    == gpu["trace_sha256"]
)
assert sum(row["n"] for row in gpu["validation"]) == 2944
for case in gpu["validation"]:
    assert max(case["max_abs_shift_cov"]["0"]) < 1e-10
for item in gpu["summary"]:
    n = item["rows"]
    stats = {}
    for w in [0, 1] if n == 1 else [0, 1, 4, 8, 16]:
        rows = [r for r in gpu["timings"] if r["workers"] == w and r["rows"] == n]
        assert sorted(r["rep"] for r in rows) == list(range(20))
        a = np.array([r["elapsed_ms"] for r in rows])
        assert np.all(np.isfinite(a) & (a > 0))
        stats[w] = np.percentile(a, [50, 95])
        np.testing.assert_allclose(stats[w], item["median_p95_ms"][str(w)])
    best = min(
        k
        for k in stats
        if k and stats[k][0] == min(v[0] for i, v in stats.items() if i)
    )
    assert best == item["fastest_cpu_workers"]
    np.testing.assert_allclose(stats[best][0] / stats[0][0], item["speedup"])
    print(n, best, stats[best], stats[0])
for f in ("feedback.json", "symmetric_feedback.json"):
    rows = read(f)["records"]
    assert len(rows) == 4
    for row in rows:
        ok = not (
            row["gate_mismatches"]
            or row["fallback_mismatches"]
            or sum(r["outside"] for r in row["diff"].values())
        )
        assert row["passed"] == ok
    print(f, sum(r["passed"] for r in rows), "of 4 within tolerance")
runs = read("chunks.json")["measurements"]
for n in [640, 2560]:
    for ch in [-1, 0, 80, 160]:
        t = [r["wall_ms"] for r in runs if r["rows"] == n and r["chunk"] == ch]
        assert len(t) == 20 and np.isfinite(t).all() and min(t) > 0
        print("subdivision", n, ch, np.percentile(t, [50, 95]))
