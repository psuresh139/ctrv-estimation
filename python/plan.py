"""Plan the slalom with room for disturbances. Writes data/slalom_reserve.csv.

data/slalom.csv follows the same waypoints but reaches 2.99 of the 3 m/s^2
lateral limit, so any disturbance breaks it. Here every sample keeps RESERVE
rad/s of yaw rate free: |w| + RESERVE <= 0.6 and v (|w| + RESERVE) <= 3.
"""

from pathlib import Path
import numpy as np
from scipy.interpolate import make_interp_spline

WAYPOINTS = np.array(
    [[0, 0], [40, 0], [80, 14], [120, -14], [160, 14], [200, -14], [240, 0], [280, 0]],
    dtype=float,
)
RESERVE, CRUISE, ACCEL = 0.3, 7.0, 1.5
YAW_RATE, LATERAL, DT = 0.6, 3.0, 0.1


def plan():
    chords = np.diff(WAYPOINTS, axis=0)
    lengths = np.linalg.norm(chords, axis=1)
    knots = np.r_[0, lengths.cumsum()]
    ends = chords[[0, -1]] / lengths[[0, -1], None]
    spline = make_interp_spline(
        knots, WAYPOINTS, bc_type=([(1, ends[0])], [(1, ends[1])])
    )

    def geometry(q):
        d, dd = spline(q, 1), spline(q, 2)
        bend = (d[:, 0] * dd[:, 1] - d[:, 1] * dd[:, 0]) / np.linalg.norm(
            d, axis=1
        ) ** 3
        return bend, np.arctan2(d[:, 1], d[:, 0])

    q = np.linspace(0, knots[-1], int(knots[-1] * 20))
    bend = np.maximum(abs(geometry(q)[0]), 1e-9)
    speed = np.minimum(CRUISE, (YAW_RATE - RESERVE) / bend)
    speed = np.minimum(
        speed, (np.sqrt(RESERVE**2 + 4 * bend * LATERAL) - RESERVE) / (2 * bend)
    )
    ds = np.linalg.norm(np.diff(spline(q), axis=0), axis=1)
    for i in range(1, len(q)):
        speed[i] = min(speed[i], np.sqrt(speed[i - 1] ** 2 + 2 * ACCEL * ds[i - 1]))
    for i in range(len(q) - 2, -1, -1):
        speed[i] = min(speed[i], np.sqrt(speed[i + 1] ** 2 + 2 * ACCEL * ds[i]))
    time = np.r_[0, (2 * ds / (speed[:-1] + speed[1:])).cumsum()]
    # Stretch time slightly so the last waypoint falls on a whole step.
    n = int(np.ceil(time[-1] / DT))
    stretch = n * DT / time[-1]
    t = np.arange(n + 1) * DT / stretch
    at = np.interp(t, time, q)
    bend, heading = geometry(at)
    v = np.interp(t, time, speed) / stretch
    w = bend * v
    return np.c_[
        spline(at), v, heading, w, np.r_[np.diff(v), 0] / DT, np.r_[np.diff(w), 0] / DT
    ]


if __name__ == "__main__":
    np.savetxt(
        Path(__file__).resolve().parents[1] / "data" / "slalom_reserve.csv",
        plan(),
        delimiter=",",
        header="x,y,v,psi,omega,a,alpha",
        comments="",
    )
