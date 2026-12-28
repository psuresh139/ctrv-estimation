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
    ct.c_int,
    arr,
    arr,
    arr,
    *([ct.c_int] * 5),
    arr,
    ct.c_char_p,
]
lib.ctrv_filter.argtypes = [ct.c_int, *([arr] * 3), *([ct.c_int] * 2), arr, ct.c_char_p]
SPEED_SD, YAW_RATE_SD = 0.1, 0.01  # match include/ctrv/core.hpp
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
    if name not in ("slalom", "slalom_reserve"):
        raise ValueError(f"unknown bundled route: {name}")
    return np.loadtxt(ROOT / "data" / f"{name}.csv", delimiter=",", skiprows=1)


def design(path, effort=1.0):
    n = len(path) - 1
    if not 0 < n <= 2**31 // 45:
        raise ValueError("invalid path length")
    out = np.empty((n, 2, 5))
    call(lib.ctrv_design, n, checked(path, (n + 1, 7)), effort, out)
    return out


def disturbances(n, seed, case, odometry=False):
    """Body-frame normals, additive sensor errors and independent availability masks.

    odometry appends wheel-speed and gyro errors from their own stream, so the
    first ten columns do not depend on it.
    """
    if case not in CASES:
        raise ValueError(case)
    a, b, c, e = map(np.random.default_rng, np.random.SeedSequence(seed).spawn(4))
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
    if odometry:
        d = np.c_[d, e.standard_normal((n, 2)) * [SPEED_SD, YAW_RATE_SD]]
    return d


def simulate(
    path,
    gains,
    draws,
    method="ekf",
    gated=True,
    replay=False,
    increments=False,
    limited=False,
):
    """Rows correspond to t=0.1,...,T. replay uses truth feedback, never the estimate.

    draws with 12 columns add wheel-speed and gyro measurements. limited holds
    the command inside the vehicle limits instead of only clipping the inputs.
    """
    n = len(path) - 1
    if method not in ("ekf", "ukf") or not 0 < n <= 2**31 // 45:
        raise ValueError("invalid method or path")
    # 0 accepts all, 1 gates the joint observation, 2 always accepts heading and gates GPS.
    if gated not in (0, 1, 2):
        raise ValueError("invalid gate mode")
    columns = 12 if np.shape(draws)[1:] == (12,) else 10
    draws = checked(draws, (n, columns))
    if not np.isin(draws[:, 8:10], [0, 1]).all():
        raise ValueError("invalid observation mask")
    out = np.empty((n, 47))
    call(
        lib.ctrv_simulate,
        n,
        columns,
        checked(path, (n + 1, 7)),
        checked(gains, (n, 2, 5)),
        draws,
        method == "ukf",
        int(gated),
        bool(limited),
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
        z=out[:, 42:47],
    )


def estimate(start, u, z, method="ekf", gated=True):
    """Run one filter over recorded commands and observations, without feedback.

    z has columns x, y, heading, speed and yaw rate. NaN marks a missing sensor.
    """
    n = len(u)
    if method not in ("ekf", "ukf") or gated not in (0, 1, 2) or not n:
        raise ValueError("invalid method, gate mode or length")
    z = np.require(z, dtype=np.float64, requirements=["C", "A"])
    pairs = np.isnan(z[:, [0, 3]]) == np.isnan(z[:, [1, 4]]) if z.shape == (n, 5) else 0
    if not np.all(pairs) or np.isinf(z).any():
        raise ValueError("expected five columns with paired GPS and odometry gaps")
    out = np.empty((n, 33))
    call(
        lib.ctrv_filter,
        n,
        checked(start, (5,)),
        checked(u, (n, 2)),
        z,
        method == "ukf",
        int(gated),
        out,
    )
    return dict(
        estimate=out[:, :5],
        p=out[:, 5:30].reshape(-1, 5, 5),
        nis=out[:, 30],
        dof=out[:, 31],
        rejected=out[:, 32].astype(bool),
    )
