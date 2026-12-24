"""Follow-up on the two large workloads. Preserve order and compare wall time."""

import json, os, sys
from pathlib import Path
from time import perf_counter
import numpy as np
from benchmark import Bench, inputs


def main(trace, out):
    x, u = inputs(trace)
    b = Bench()

    def call(n, chunk):
        if chunk == -1:
            return b.run(x[:n], u[:n], 0.9, 16)
        if chunk == 0:
            return b.run(x[:n], u[:n], 0.9, 0)
        # Include all transfers and host concatenation in the timing.
        return tuple(
            np.concatenate(v)
            for v in zip(
                *(
                    b.run(x[j : j + chunk], u[j : j + chunk], 0.9, 0)
                    for j in range(0, n, chunk)
                )
            )
        )

    rows = []
    try:
        for n in (640, 2560):
            order = [-1, 0, 80, 160]
            ref = call(n, -1)
            for k in order:
                for a, r in zip(call(n, k), ref):
                    np.testing.assert_allclose(a, r, atol=1e-10, rtol=1e-9)
            for i in range(20):
                for k in order:
                    start = perf_counter()
                    result = call(n, k)
                    elapsed = 1000 * (perf_counter() - start)
                    for a, r in zip(result, ref):
                        np.testing.assert_allclose(a, r, atol=1e-10, rtol=1e-9)
                    rows.append(dict(rows=n, rep=i, chunk=k, wall_ms=elapsed))
                order = order[1:] + order[:1]
            for k in order:
                print(
                    n,
                    k,
                    np.percentile(
                        [
                            r["wall_ms"]
                            for r in rows
                            if r["rows"] == n and r["chunk"] == k
                        ],
                        [50, 95],
                    ),
                    flush=True,
                )
        with out.open("x") as f:
            json.dump(
                dict(
                    commit=os.environ["REVISION"],
                    trace=trace.name,
                    legend={
                        "-1": "CPU 16",
                        "0": "GPU full",
                        "80": "GPU 80 rows",
                        "160": "GPU 160 rows",
                    },
                    measurements=rows,
                ),
                f,
                indent=2,
            )
    finally:
        b.lib.free_gpu()


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:]))
