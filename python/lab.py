"""Notebook API. Native arrays use rows for time and SI units throughout."""

import ctypes as ct
import os
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BUILD = Path(os.environ.get("CTRV_BUILD", ROOT / "build"))
lib = ct.CDLL(
    str(
        BUILD
        / {"darwin": "libctrv.dylib", "win32": "ctrv.dll"}.get(
            sys.platform, "libctrv.so"
        )
    )
)
arr = np.ctypeslib.ndpointer(dtype=np.float64, flags=("C_CONTIGUOUS", "ALIGNED"))
lib.ctrv_design.argtypes = [ct.c_int, arr, ct.c_double, arr, ct.c_char_p]
lib.ctrv_simulate.argtypes = [
    ct.c_int,
    arr,
    arr,
    arr,
    *([ct.c_int] * 4),
    arr,
    ct.c_char_p,
]
CASES = (
    "nominal",
    "gps_loss_10s",
    "blackout_10s",
    "gps_outliers",
    "gps_bias",
    "noise_mismatch",
)


def call(fn, *args):
    error = ct.create_string_buffer(256)
    if fn(*args, error):
        raise RuntimeError(error.value.decode())


def checked(x, shape):
    x = np.require(x, dtype=np.float64, requirements=["C", "A"])
    if x.shape != shape or not np.isfinite(x).all():
        raise ValueError(f"expected finite {shape} array")
    return x


def route(name="slalom"):
    if name != "slalom":
        raise ValueError(f"unknown bundled route: {name}")
    return np.loadtxt(ROOT / "data" / f"{name}.csv", delimiter=",", skiprows=1)


def design(path, effort=1.0):
    n = len(path) - 1
    if not 0 < n <= 2**31 // 45:
        raise ValueError("invalid path length")
    out = np.empty((n, 2, 5))
    call(lib.ctrv_design, n, checked(path, (n + 1, 7)), effort, out)
    return out


def disturbances(n, seed, case):
    """Body-frame normals, additive sensor errors and independent availability masks."""
    if case not in CASES:
        raise ValueError(case)
    a, b, c = map(np.random.default_rng, np.random.SeedSequence(seed).spawn(3))
    d = np.ones((n, 10))
    d[:, :5] = a.standard_normal((n, 5))
    d[:, 5:8] = b.standard_normal((n, 3)) * [1, 1, np.deg2rad(5)]
    if case in ("gps_loss_10s", "blackout_10s"):
        d[149:249, 8:] = [0, case == "gps_loss_10s"]
    elif case == "gps_outliers":
        d[:, 5:7] += (c.random(n) < 0.05)[:, None] * 20 * c.standard_normal((n, 2))
    elif case == "gps_bias":
        d[:, 5:7] += [3, -2]
    elif case == "noise_mismatch":
        d[:, :5] *= 2
    return d


def simulate(
    path, gains, draws, method="ekf", gated=True, replay=False, increments=False
):
    """Rows correspond to t=0.1,...,T. replay uses truth feedback, never the estimate."""
    n = len(path) - 1
    if method not in ("ekf", "ukf") or not 0 < n <= 2**31 // 45:
        raise ValueError("invalid method or path")
    # 0 accepts all, 1 gates the joint observation, 2 always accepts heading and gates GPS.
    if gated not in (0, 1, 2):
        raise ValueError("invalid gate mode")
    draws = checked(draws, (n, 10))
    if not np.isin(draws[:, 8:], [0, 1]).all():
        raise ValueError("invalid observation mask")
    out = np.empty((n, 45))
    call(
        lib.ctrv_simulate,
        n,
        checked(path, (n + 1, 7)),
        checked(gains, (n, 2, 5)),
        draws,
        method == "ukf",
        int(gated),
        bool(replay),
        bool(increments),
        out,
    )
    return dict(
        truth=out[:, :5],
        estimate=out[:, 5:10],
        p=out[:, 10:35].reshape(-1, 5, 5),
        u=out[:, 35:37],
        raw=out[:, 37:39],
        nis=out[:, 39],
        dof=out[:, 40],
        rejected=out[:, 41].astype(bool),
        z=out[:, 42:45],
    )
