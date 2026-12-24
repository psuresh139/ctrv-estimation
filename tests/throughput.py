"""CPU comparator for the future GPU study. No oracle, RNG or scoring in timed loops."""

from concurrent.futures import ThreadPoolExecutor
from time import perf_counter
import sys
from pathlib import Path
import json
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import lab


def measure(method):
    p = lab.route()
    k = lab.design(p)
    draws = [lab.disturbances(len(k), s, "gps_loss_10s") for s in range(4000, 4128)]

    def simulate(i):
        trace = lab.simulate(p, k, draws[i], method)
        return trace["truth"][-1].copy()

    check = np.array([simulate(i) for i in range(len(draws))])
    rows = []
    for n in (1, 16, 128):
        for workers in (1, 4):
            if workers > n:
                continue
            with ThreadPoolExecutor(workers) as pool:

                def run():
                    if workers == 1:
                        return list(map(simulate, range(n)))
                    return list(pool.map(simulate, range(n)))

                np.testing.assert_array_equal(run(), check[:n])
                durations = []
                for _ in range(11):
                    start = perf_counter()
                    result = run()
                    durations.append(perf_counter() - start)
                    np.testing.assert_array_equal(result, check[:n])
                rows.append(
                    dict(
                        method=method,
                        batch=n,
                        workers=workers,
                        median_ms=1000 * np.median(durations),
                        p95_ms=1000 * np.percentile(durations, 95),
                        trajectories_per_sec=n / np.median(durations),
                    )
                )
    return rows


if __name__ == "__main__":
    print(json.dumps(measure("ekf") + measure("ukf"), indent=2))
