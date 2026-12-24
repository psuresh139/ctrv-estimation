"""Regenerate the 10 Hz reference fixtures using the original Python package."""

from pathlib import Path
import numpy as np
from ctrv.constants import WAYPOINTS_SOFT, SEGMENT_COMMANDS_SOFT
from ctrv.trajectory import build_reference_from_waypoints

ROOT = Path(__file__).resolve().parents[1]
slalom = np.array(
    [[0, 0], [40, 0], [80, 14], [120, -14], [160, 14], [200, -14], [240, 0], [280, 0]]
)
routes = {
    "cota": (WAYPOINTS_SOFT, SEGMENT_COMMANDS_SOFT),
    "slalom": (slalom, np.tile([9.0, 0.0], (len(slalom) - 1, 1))),
}
if __name__ == "__main__":
    for name, args in routes.items():
        r = build_reference_from_waypoints(*args)
        print(name, len(r["times"]) - 1, r["arc_length"], r["times"][-1])
        np.savetxt(
            ROOT / "data" / f"{name}.csv",
            np.c_[r["states"], r["u_ref"]],
            delimiter=",",
            header="x,y,v,psi,omega,a,alpha",
            comments="",
        )
