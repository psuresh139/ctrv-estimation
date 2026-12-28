"""NumPy reference for the filters and the limit stage, separate from the C++ core.

It takes a different route to the same numbers where it can: derivatives come
from complex steps instead of finite differences, and updates use the
information form instead of the Joseph form.
"""

import numpy as np

DT, FLOOR = 0.1, 1e-9
NODES, WEIGHTS = np.polynomial.legendre.leggauss(8)
GATE = {1: 6.6348966010212145, 2: 9.21034037197618, 3: 11.344866730144373}
SD = np.array([1.0, 1.0, np.deg2rad(5), 0.1, 0.01])  # x, y, heading, speed, yaw rate
STATE = np.array([0, 1, 3, 2, 4])  # state observed by each column of z


def wrap(a):
    return a - 2 * np.pi * np.floor((np.real(a) + np.pi) / (2 * np.pi))


def step(x, u):
    """One step from states with shape (..., 5). Works on complex input."""
    v, heading, w = x[..., 2], x[..., 3], x[..., 4]
    a, alpha = u
    braking = np.real(a) < 0
    stop = np.clip(-np.real(v) / np.real(a), 0, DT) if braking else DT
    # The stopping time moves with speed, but speed is zero there, so holding it
    # fixed does not change the first derivative.
    t = np.multiply.outer(np.broadcast_to(stop, v.shape), 0.5 * (1 + NODES))
    speed = v[..., None] + a * t
    speed = np.where(np.real(speed) > 0, speed, 0)
    angle = heading[..., None] + w[..., None] * t + 0.5 * alpha * t * t
    half = 0.5 * np.broadcast_to(stop, v.shape)
    end = v + a * DT
    return np.stack(
        [
            x[..., 0] + half * (speed * np.cos(angle) @ WEIGHTS),
            x[..., 1] + half * (speed * np.sin(angle) @ WEIGHTS),
            np.where(np.real(end) > 0, end, 0),
            wrap(heading + w * DT + 0.5 * alpha * DT * DT),
            w + alpha * DT,
        ],
        axis=-1,
    )


def process(heading, accel=2.0, angular=0.05):
    c, s = np.cos(heading), np.sin(heading)
    along, across = np.array([c, s, 0, 0, 0]), np.array([-s, c, 0, 0, 0])
    q = np.zeros((5, 5))
    q += accel * DT**3 * (np.outer(along, along) / 3 + np.outer(across, across) / 30)
    q[:2, 2] = q[2, :2] = accel * DT**2 / 2 * along[:2]
    q[2, 2] = accel * DT
    q[3:, 3:] = angular * np.array([[DT**3 / 3, DT**2 / 2], [DT**2 / 2, DT]])
    return q


def clean(p):
    p = 0.5 * (p + p.T)
    values, vectors = np.linalg.eigh(p)
    return p if values[0] > FLOOR else (vectors * np.maximum(values, FLOOR)) @ vectors.T


def start(x):
    mean = x + [2, 2, 0.5, 0.1, 0.05]
    mean[3] = wrap(mean[3])
    return mean, np.diag([25, 25, 1, np.deg2rad(5) ** 2, np.deg2rad(1) ** 2])


def slope(x, u):
    """Derivatives of step() with respect to state and input, by complex step."""
    by_state = step(x + 1e-30j * np.eye(5), u)
    by_input = [step(x + 0j, u + 1e-30j * e) for e in np.eye(2)]
    return np.imag(by_state).T / 1e-30, np.imag(by_input).T / 1e-30


def design(path):
    """Finite-horizon LQR gains, solved without the C++ core."""
    q, r = np.diag([25.0, 25, 2, 25, 12]), np.diag([5 + 1e-9, 50 + 1e-9])
    cost, gains = q, []
    for ref in path[-2::-1]:
        a, b = slope(ref[:5], ref[5:])
        s = np.linalg.inv(cost)
        # Matrix inversion lemma: cost-to-go after the best input.
        cost = np.linalg.inv(s + b @ np.linalg.solve(r, b.T))
        gains.append(np.linalg.solve(r, b.T) @ cost @ a)
        cost = q + a.T @ cost @ a
        cost = 0.5 * (cost + cost.T)
    return np.array(gains[::-1])


def predict(x, p, u, method):
    q = process(x[3])
    if method == "ekf":
        f = slope(x, u)[0]
        return step(x, u), clean(f @ p @ f.T + q)
    # Scaled sigma points with alpha=0.1, beta=2, kappa=0. The result depends on
    # which covariance square root is used, so this has to be the Cholesky factor.
    root = np.linalg.cholesky(0.05 * clean(p)).T
    points = step(np.r_[x[None], x + root, x - root], u)
    weight = np.r_[1 - 100.0, np.full(10, 10.0)]
    offset = points - points[0]
    offset[:, 3] = wrap(offset[:, 3])
    mean = points[0] + weight @ offset
    mean[3] = wrap(mean[3])
    spread = points - mean
    spread[:, 3] = wrap(spread[:, 3])
    weight[0] += 1 - 0.1**2 + 2
    return mean, clean((spread.T * weight) @ spread + q)


def update(x, p, z, columns, gated):
    """Fuse the listed columns of z. Returns the belief, NIS, size and rejection."""
    index = STATE[columns]
    residual = z[columns] - x[index]
    residual[index == 3] = wrap(residual[index == 3])
    variance = SD[columns] ** 2
    s = p[np.ix_(index, index)] + np.diag(variance)
    nis = residual @ np.linalg.solve(s, residual)
    if gated and nis > GATE[len(columns)]:
        return x, p, nis, len(columns), True
    information = np.linalg.inv(p)
    information[index, index] += 1 / variance
    p = clean(np.linalg.inv(information))
    x = x + p[:, index] @ (residual / variance)
    x[3] = wrap(x[3])
    return x, p, nis, len(columns), False


def advance(x, p, u, z, method, gated):
    x, p = predict(x, p, u, method)
    if np.isfinite(z[3]):
        x, p = update(x, p, z, [3, 4], False)[:2]
    gps, compass = np.isfinite(z[0]), np.isfinite(z[2])
    groups = [[0, 1] * gps + [2] * compass]
    if gated == 2 and compass:
        groups = [[2], [0, 1] * gps]
    total, size, rejected = 0.0, 0, False
    for columns in filter(None, groups):
        test = gated == 1 or gated == 2 and columns != [2]
        x, p, nis, m, bad = update(x, p, z, columns, test)
        total, size, rejected = total + nis, size + m, rejected or bad
    return x, p, total if size else np.nan, size, rejected


def limit(u, x, p, planned):
    """Pick speed, then yaw rate, so the next state keeps its margins."""
    a, alpha = np.clip(u, [-5, -1.5], [3, 1.5])
    v, w = max(x[2], 0), x[4]
    dv, dw = np.sqrt(p[2, 2] + 2 * DT), 3 * np.sqrt(p[4, 4] + 0.05 * DT)
    wanted = w + alpha * DT
    ceiling = max(3 / (min(abs(wanted), 0.6) + dw) - dv, min(4.5, planned))
    a = np.clip(min(a, (min(ceiling, 15 - dv) - v) / DT), -5, 3)
    speed = max(v + a * DT, 0)
    rolling = max(speed, 0.1)
    most = max(min(0.6, 3 / max(speed + dv, 0.1)) - dw, 0)
    most = min(most, rolling * np.tan(np.deg2rad(35)) / 2.7)
    angle = np.arctan(2.7 * w / max(v, 0.1))
    reach = np.clip(angle + np.deg2rad(45) * 0.9 * DT * np.array([-1, 1]), -1.5, 1.5)
    wanted = np.clip(np.clip(wanted, -most, most), *(rolling * np.tan(reach) / 2.7))
    return np.array([a, np.clip((wanted - w) / DT, -1.5, 1.5)])


def kick(heading, draws):
    """Random state change from five standard normals, in the core's body frame."""
    c, s = np.cos(heading), np.sin(heading)
    a, b = np.sqrt(2 * DT), np.sqrt(0.05 * DT)
    along = a * DT * (draws[0] / 2 + draws[1] / np.sqrt(12))
    across = a * DT * draws[2] / np.sqrt(30)
    turn = b * DT * (draws[3] / 2 + draws[4] / np.sqrt(12))
    return np.array(
        [
            c * along - s * across,
            s * along + c * across,
            a * draws[0],
            turn,
            b * draws[3],
        ]
    )


def drive(path, gains, draws, method, gated, limited):
    """Closed loop in Python. Returns the trace and the state kicks it used."""
    truth = path[0, :5].copy()
    x, p = start(truth)
    rows = {k: [] for k in ("truth", "estimate", "p", "u", "nis", "rejected", "kicks")}
    for ref, after, gain, d in zip(path, path[1:], gains, draws):
        error = x - ref[:5]
        error[3] = wrap(error[3])
        u = ref[5:] - gain @ error
        u = limit(u, x, p, after[2]) if limited else np.clip(u, [-5, -1.5], [3, 1.5])
        kicks = kick(truth[3], d)
        truth = step(truth, u) + kicks
        truth[2], truth[3] = max(truth[2], 0), wrap(truth[3])
        z = np.full(5, np.nan)
        z[:2] = truth[:2] + d[5:7] if d[8] else np.nan
        z[2] = wrap(truth[3] + d[7]) if d[9] else np.nan
        if len(d) == 12:
            z[3:] = truth[[2, 4]] + d[10:]
        x, p, nis, _, rejected = advance(x, p, u, z, method, gated)
        for key, value in zip(rows, (truth, x, p, u, nis, rejected, kicks)):
            rows[key].append(value)
    return {k: np.array(v) for k, v in rows.items()}
