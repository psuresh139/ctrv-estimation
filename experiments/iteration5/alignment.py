"""Signed local alignment from current estimated state and known route."""
import math

import numpy as np


def assess(path, index, x, p):
    """Estimate current and one-second cross-track errors, positive to the left."""
    x, p = np.asarray(x, float), np.asarray(p, float)
    route = np.asarray(path["states"])[:, :2]
    arc = np.asarray(path["arc"])
    if (x.shape != (8,) or p.shape != (8, 8) or not np.isfinite(x).all()
            or not np.isfinite(p[:2, :2]).all() or len(route) < 2
            or len(arc) != len(route) or not 0 <= index < len(route)):
        raise ValueError("Invalid vehicle belief or route")
    speed = math.hypot(x[2], x[5])
    # Bound both searches locally. Include one segment beyond either endpoint.
    i = max(0, int(np.searchsorted(arc, arc[index] - 12.0)) - 1)
    j = min(len(route), int(np.searchsorted(arc, arc[index] + speed + 12.0)) + 1)
    d = np.diff(route[i:j], axis=0)
    length2 = np.einsum("ij,ij->i", d, d)
    keep = length2 > 1e-14
    starts = route[i:j-1][keep]
    d, length2 = d[keep], length2[keep]
    if not len(d) or not np.isfinite(length2).all():
        raise ValueError("No usable local route segment")

    def project(point):
        delta = point - starts
        f = np.clip(np.einsum("ij,ij->i", delta, d) / length2, 0., 1.)
        diff = delta - f[:, None] * d
        k = np.argmin(np.einsum("ij,ij->i", diff, diff))
        normal = np.array([-d[k, 1], d[k, 0]]) / math.sqrt(length2[k])
        return float(normal @ diff[k]), normal

    lateral, n = project(x[:2])
    tangent = math.atan2(-n[0], n[1])
    course = x[3] + math.atan2(x[5], max(0.5, x[2]))
    heading = (course - tangent + math.pi) % (2 * math.pi) - math.pi
    sigma = math.sqrt(max(0., float(n @ p[:2, :2] @ n)))
    # Integrate constant yaw and speed over one second, including sideslip.
    half = 0.5 * x[4]
    chord = speed * (math.sin(half) / half if half else 1.)
    point = x[:2] + chord * np.array([math.cos(course + half), math.sin(course + half)])
    predicted, _ = project(point)
    return dict(lateral_m=lateral, heading_rad=float(heading), sigma_m=sigma,
                predicted_m=predicted)
