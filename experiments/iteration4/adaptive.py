"""One causal switch per GPS outage. Requires simultaneous speed samples."""
from collections import deque
import math

import numpy as np

from bias import AnchoredBias, ANCHOR_R, INITIAL_VAR
from ctrv.constants import DT
from ctrv.vehicle_estimation import stabilize_covariance
from perception import R, fuse

PAIR_SD = math.sqrt(R + ANCHOR_R)
MIN_PAIRS = 3
THRESHOLD = 3.1
WINDOW = 10


class Adaptive:
    def __init__(self):
        self.joint = AnchoredBias()
        self.active = False
        self.evidence = 0.0
        self.pairs = deque(maxlen=WINDOW)
        self.travel = np.zeros(2)
        self.previous = None

    def _candidate(self):
        # Bounded two-sided scan of suffixes. This is a decision statistic,
        # not a p-value. All records are available at the current tick.
        total = best = 0.0
        count = 0
        for n, (contrast, _, _) in enumerate(reversed(self.pairs), 1):
            total += np.clip(contrast / PAIR_SD, -3.0, 3.0)
            score = abs(total) / math.sqrt(n)
            if n >= MIN_PAIRS and score > best:
                best = float(score)
                count = n
        self.evidence = best
        return list(self.pairs)[-count:] if best >= THRESHOLD else None

    def _initialize(self, state, cov, selected):
        # Fit the held-out anchors against wheel-conditioned velocity. Raw
        # wheel samples served the robust update and are never fused again.
        n = len(selected)
        var = 1.0 / (1.0 / INITIAL_VAR + n / PAIR_SD**2)
        residuals = np.clip([q[1] for q in selected], -3 * PAIR_SD, 3 * PAIR_SD)
        mean = float(var * residuals.sum() / PAIR_SD**2)
        # First-order correction for accumulated velocity error since the
        # first supporting observation. Preserve the prior path history.
        g = np.zeros(8)
        g[:2] = self.travel - selected[0][2]
        g[2] = 1.0
        self.joint.mean = mean
        self.joint.var = var
        self.joint.cross = -var
        self.joint.started = True
        self.active = True
        return state - mean * g, stabilize_covariance(cov + var * np.outer(g, g))

    def update(self, x, p, z, anchor=None):
        if self.active:
            state, cov, diag = self.joint.update(x, p, z, anchor)
        else:
            state, cov, diag = fuse(x, p, z)
            if self.previous is not None:
                self.travel += DT * self.previous
            self.previous = np.array([math.cos(state[3]), math.sin(state[3])])
            if anchor is not None and not diag["rejected"]:
                contrast = float(z) - float(anchor)
                if abs(contrast) <= 5 * PAIR_SD:
                    self.pairs.append(
                        (contrast, float(state[2]) - float(anchor), self.travel.copy())
                    )
                    selected = self._candidate()
                    if selected:
                        state, cov = self._initialize(state, cov, selected)
            diag.update(bias_mps=self.joint.mean, bias_var=self.joint.var)
        diag.update(active=self.active, evidence=self.evidence)
        return state, cov, diag
