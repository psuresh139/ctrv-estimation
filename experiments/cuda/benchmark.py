"""Measure identical work from one estimator step up to 128 MPC horizons."""

import argparse
import ctypes as ct
import hashlib
import json
import os
import subprocess
from pathlib import Path
from time import perf_counter
import numpy as np
from ctrv.bounded_uncertainty import command_moments
from ctrv.vehicle import VehicleConfig
from ctrv.limits import DEFAULT_LIMITS
from ctrv.vehicle_estimation import VehicleNoise
from ctrv.simulation import prepare_reference
from ctrv.vehicle_control import build_vehicle_path, rolling_reference

HERE = Path(__file__).resolve().parents[2]
ARR = np.ctypeslib.ndpointer(dtype=np.float64, flags=("C_CONTIGUOUS", "ALIGNED"))
NOISE = VehicleNoise()
N = 128 * 20


def rule():
    t, w = np.polynomial.hermite.hermgauss(9)
    a, b = np.meshgrid(t, t, indexing="ij")
    sd = np.sqrt(2 * np.diag(NOISE.command_covariance(0.1)))
    return np.c_[a.ravel() * sd[0], b.ravel() * sd[1], np.outer(w, w).ravel() / np.pi]


def inputs(trace):
    path = build_vehicle_path(prepare_reference()[0])
    x, u = [], []
    with np.load(trace, allow_pickle=False) as data:
        # Include loss, reacquisition, curves and normal progress.
        for i in np.linspace(0, len(data["commands"]) - 1, 128, dtype=int):
            arc = path["arc"][data["indices"][i]]
            states, commands = rolling_reference(path, arc, data["speed_caps"][i], 20)
            x.extend(states[:-1])
            u.extend(commands)
    return np.ascontiguousarray(x), np.ascontiguousarray(u)


def stress():
    rng = np.random.default_rng(5420)
    x = rng.uniform(
        [-30, -30, 0, -np.pi, -0.75, -2, -5, -0.61],
        [30, 30, 16, np.pi, 0.75, 2, 3, 0.61],
        (128, 8),
    )
    x[:4, 2] = [0, 0.01, 0.1, 0.35]
    x[4:6, 3] = [np.pi - 0.001, -np.pi + 0.001]
    x[4:6, 4] = [0.5, -0.5]
    return x, rng.uniform([-6, -0.7], [4, 0.7], (128, 2))


def oracle(x, u, mu):
    return command_moments(x, u, 0.1, mu, VehicleConfig(), DEFAULT_LIMITS, NOISE)


def check(rc):
    if rc:
        raise RuntimeError(f"backend error {rc}")


class Bench:
    def __init__(self):
        self.q = rule()
        self.lib = ct.CDLL(str(HERE / "build/libmoments_gpu.so"))
        self.lib.setup_gpu.argtypes = [ct.c_int, ARR]
        self.lib.gpu_batch.argtypes = [
            ct.c_int,
            ARR,
            ARR,
            ct.c_double,
            ARR,
            ARR,
            ct.POINTER(ct.c_float),
        ]
        self.lib.cpu_batch.argtypes = [
            ct.c_int,
            ARR,
            ARR,
            ct.c_double,
            ARR,
            ARR,
            ARR,
            ct.c_int,
        ]
        self.ms = ct.c_float()
        check(self.lib.setup_gpu(N, self.q))

    def run(self, x, u, mu, w):
        n = len(x)
        assert 0 < n <= N and x.shape == (n, 8) and u.shape == (n, 2)
        means = np.empty((n, 8))
        cov = np.empty((n, 8, 8))
        if w:
            check(self.lib.cpu_batch(n, x, u, mu, self.q, means, cov, w))
        else:
            check(self.lib.gpu_batch(n, x, u, mu, means, cov, ct.byref(self.ms)))
        cov[:, 2, 2] += 0.1 * NOISE.longitudinal_model_psd
        cov[:, 4, 4] += 0.1 * NOISE.yaw_model_psd
        cov[:, 5, 5] += 0.1 * NOISE.lateral_model_psd
        return means, cov


def validate(bench, x, u, mu):
    # Chunk the Python reference so memory stays bounded.
    ref = tuple(
        map(
            np.concatenate,
            zip(
                *(
                    oracle(x[k : k + 64], u[k : k + 64], mu)
                    for k in range(0, len(x), 64)
                )
            ),
        )
    )
    delta = {}
    for w in (0, 1, 4, 8, 16):
        got = bench.run(x, u, mu, w)
        for a, b in zip(got, ref):
            if not (np.isfinite(a).all() and np.isfinite(b).all()):
                raise ArithmeticError("nonfinite prediction")
            np.testing.assert_allclose(a, b, atol=1e-10, rtol=1e-9)
        delta[str(w)] = [float(abs(a - b).max()) for a, b in zip(got, ref)]
    return dict(n=len(x), mu=mu, max_abs_shift_cov=delta)


def measure(b, x, u, repeats):
    rows = []
    # Round-robin order, rotating the first backend to balance drift.
    for n in [1, 20, 160, 640, 2560]:
        a = x[:n]
        c = u[:n]
        workers = [0, 1, 4, 8, 16] if n > 1 else [0, 1]
        for w in workers:
            b.run(a, c, 0.9, w)
        for i in range(repeats):
            for w in workers:
                t = perf_counter()
                m, p = b.run(a, c, 0.9, w)
                elapsed = 1000 * (perf_counter() - t)
                rows.append(
                    dict(
                        rows=n,
                        workers=w,
                        rep=i,
                        elapsed_ms=elapsed,
                        device_ms=b.ms.value if w == 0 else None,
                    )
                )
                if not np.isfinite(p).all() or not np.isfinite(m).all():
                    raise ArithmeticError("nonfinite")
            workers = workers[1:] + workers[:1]
    return rows


def summarize(rows):
    out = []
    for n in sorted({r["rows"] for r in rows}):
        subset = [r for r in rows if r["rows"] == n]
        times = {}
        for w in sorted({r["workers"] for r in subset}):
            times[w] = np.percentile(
                [r["elapsed_ms"] for r in subset if r["workers"] == w], [50, 95]
            ).tolist()
        best = min((w for w in times if w), key=lambda w: times[w][0])
        out.append(
            dict(
                rows=n,
                median_p95_ms=times,
                fastest_cpu_workers=best,
                speedup=times[best][0] / times[0][0],
                kernel_ms=float(
                    np.median([r["device_ms"] for r in subset if not r["workers"]])
                ),
            )
        )
    return out


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("trace", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--repeats", type=int, default=15)
    args = cli.parse_args()
    if args.repeats < 1:
        cli.error("positive repeats required")
    args.out.mkdir()
    x, u = inputs(args.trace)
    data = dict(
        commit=os.environ["REVISION"],
        input=args.trace.name,
        trace_sha256=hashlib.sha256(args.trace.read_bytes()).hexdigest(),
        input_sha256=hashlib.sha256(x.tobytes() + u.tobytes()).hexdigest(),
        gpu=subprocess.check_output(
            [
                "nvidia-smi",
                "--query-gpu=name,driver_version,memory.total",
                "--format=csv,noheader",
            ],
            text=True,
        ).strip(),
        cpu=next(
            line.split(":")[1].strip()
            for line in Path("/proc/cpuinfo").read_text().splitlines()
            if line.startswith("model name")
        ),
        numpy=np.__version__,
        repeats=args.repeats,
    )
    t = perf_counter()
    bench = Bench()
    bench.run(x[:20], u[:20], 0.9, 0)
    data["first_call_including_init_ms"] = 1000 * (perf_counter() - t)
    try:
        data["validation"] = [validate(bench, x, u, 0.9)] + [
            validate(bench, *stress(), mu) for mu in (0.24, 0.55, 0.9)
        ]
        print("Parity passed on real and stress inputs.", flush=True)
        data["timings"] = measure(bench, x, u, args.repeats)
        data["summary"] = summarize(data["timings"])
        print(json.dumps(data["summary"], indent=2), flush=True)
        (args.out / "gpu.json").write_text(json.dumps(data, indent=2, allow_nan=False))
    finally:
        check(bench.lib.free_gpu())
