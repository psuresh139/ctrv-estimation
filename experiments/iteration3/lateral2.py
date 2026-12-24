"""Opt-in nonlinear one-step screen for sustained high-load turns."""
import math
import numpy as np

from ctrv.constants import DT
from ctrv.limits import DEFAULT_LIMITS as LIMITS
from ctrv.vehicle import step_vehicle
from ctrv.vehicle_estimation import VehicleNoise

SIGMA = np.sqrt(np.diag(VehicleNoise().command_covariance(DT)))


class Shield:
    def apply(self, x, p, u, previous, cap, mu):
        x, p, u = (np.asarray(a, float) for a in (x, p, u))
        if (x.shape != (8,) or p.shape != (8, 8) or u.shape != (2,)
                or not all(np.isfinite(a).all() for a in (x, p, u))
                or np.any(p.diagonal() < 0) or not math.isfinite(mu) or mu <= 0):
            raise ValueError("Expected finite vehicle belief and positive friction")
        sd = np.sqrt(p.diagonal())
        s = math.copysign(1., u[1])
        speed = max(0., x[2]) + 2 * sd[2]
        budget = min(LIMITS.max_lateral_accel, mu * 9.81)
        # Require a confirmed turn and independently high yaw and curvature loads.
        yaw_load = speed * (s * x[4] + 2 * sd[4])
        curve_load = speed**2 * math.tan(abs(u[1])) / LIMITS.wheelbase
        if (s * x[4] <= 3 * sd[4] or s * x[7] <= 3 * sd[7]
                or yaw_load < .75 * budget or curve_load < .7 * budget
                or abs(u[1] - x[7]) > .5 * DT * LIMITS.max_steering_rate):
            return u.copy(), dict(modified=False, predicted_ay=float(s * curve_load),
                                  evaluated=False)

        # Stress in the direction of the turn. Keep the observed lateral speed.
        # Include both nominal and disturbed longitudinal commands.
        state = x.copy()
        state[2] = speed
        state[4] += s * sd[4]
        state[7] = np.clip(state[7] + s * sd[7], -LIMITS.max_steering, LIMITS.max_steering)
        trims = np.linspace(0., min(.03, .4 * abs(u[1])), 13)
        actions = np.broadcast_to(u, (2, len(trims), 2)).copy()
        actions[1, :, 0] += SIGMA[0]
        actions[:, :, 1] += s * (3 * SIGMA[1] - trims)
        states = np.broadcast_to(state, actions.shape[:-1] + (8,))
        _, info = step_vehicle(states, actions, DT, mu)
        ay = np.asarray(info["actual_lateral_acceleration"])
        risk = np.abs(ay).max(axis=0)
        chosen = 0
        if risk[0] > budget:
            # A small buffer limits immediate recurrence without forcing large
            # changes when the incoming stress already fits the envelope.
            feasible = np.flatnonzero(risk <= .95 * budget)
            chosen = int(feasible[0]) if len(feasible) else int(np.argmin(risk))
        out = u.copy()
        out[1] -= s * trims[chosen]
        worst = int(np.argmax(np.abs(ay[:, 0])))
        return out, dict(modified=chosen != 0, predicted_ay=float(ay[worst, 0]),
                         evaluated=True)
