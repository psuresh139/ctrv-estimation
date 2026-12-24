"""Post-fix speed policies. Preview geometry is known. Future fixes are not."""

import numpy as np
from ctrv.constants import DT
from ctrv.model import wrap_to_pi


class ReturnPath:
    def __init__(self, policy):
        self.policy = policy
        self.elapsed = None
        self.limit = None
        self.stable = 0

    def update(self, path, index, x, cap, accepted, lost):
        if lost:
            self.elapsed = None
        if accepted:
            self.elapsed = 0
            self.limit = cap
            self.stable = 0
        if self.elapsed is None or self.policy is None:
            return cap
        arc = path["arc"]
        end = np.searchsorted(arc, arc[index] + max(8.0, 1.5 * x[2]), side="right")
        k = max(1e-6, float(np.max(np.abs(path["curvature"][index:end]))))
        target = np.sqrt(1.2 / k)
        if self.policy == "settle":
            course = x[3] + np.arctan2(x[5], max(0.5, x[2]))
            angle = abs(wrap_to_pi(course - path["path_heading"][index]))
            distance = np.linalg.norm(path["states"][index, :2] - x[:2])
            self.stable = (
                self.stable + 1 if distance < 1.0 and angle < 0.08 and k < 0.025 else 0
            )
            if self.stable < 10:
                target = min(target, 4.5)
            else:
                self.elapsed = 80
        if self.elapsed >= 80:
            target = cap
        self.elapsed += 1
        self.limit = min(
            cap, float(np.clip(target, self.limit - 1.5 * DT, self.limit + DT))
        )
        if self.elapsed > 80 and self.limit >= cap:
            self.elapsed = None
        return self.limit
