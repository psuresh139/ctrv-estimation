"""Causal recovery logic. No access to truth, fault schedule or future observations."""

from dataclasses import dataclass
import numpy as np
from ctrv.model import wrap_to_pi
from ctrv.vehicle_estimation import stabilize_covariance


@dataclass
class Recovery:
    lost: bool = False
    reanchor: bool = False
    limit: float = 15.0

    def observe(self, available, rejected):
        if not available:
            self.lost = True
        elif self.lost and not rejected:
            self.reanchor = True
            self.lost = False

    def index(self, path, current, estimate):
        # Retreat at most 20 sampled vertices on the first accepted fix.
        start = max(0, current - 20) if self.reanchor else current
        self.reanchor = False
        pts = path["states"][start : current + 40, :2]
        return start + int(np.argmin(np.sum((pts - estimate[:2]) ** 2, axis=1)))

    def cap(self, base, estimate, covariance):
        # Limit forward dead reckoning as horizontal uncertainty accumulates.
        # Limit the additional governor's slew, retaining the original stricter caps.
        if self.lost:
            sigma = np.sqrt(np.linalg.eigvalsh(covariance[:2, :2])[-1])
            target = max(2.0, 6.0 / np.sqrt(1 + (sigma / 3.0) ** 2))
            self.limit = max(target, min(self.limit, max(0.0, estimate[2])) - 0.15)
        else:
            self.limit = min(15.0, self.limit + 0.10)
        return min(base, self.limit)


def wheel_update(x, p, reading):
    # Independent synthetic longitudinal-speed sensor, sigma 0.20 m/s.
    k = p[:, 2] / (p[2, 2] + 0.04)
    x = x + k * (reading - x[2])
    x[3] = wrap_to_pi(x[3])
    m = np.eye(8)
    m[:, 2] -= k
    return x, stabilize_covariance(m @ p @ m.T + 0.04 * np.outer(k, k))
