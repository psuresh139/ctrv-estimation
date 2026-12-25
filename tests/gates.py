"""The split update must preserve usable heading when GPS is rejected."""

import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import lab

path = lab.route()[:2]
gains = lab.design(path)


def run(gate, gps, compass, outlier):
    draws = np.zeros((1, 10))
    draws[:, 8:] = [gps, compass]
    draws[:, 5] = outlier
    return lab.simulate(path, gains, draws, gated=gate)


bad = run(2, 1, 1, 500)
heading = run(0, 0, 1, 0)
joint = run(1, 1, 1, 500)
missing = run(0, 0, 0, 0)
assert bad["rejected"][0] and joint["rejected"][0]
for key in ("estimate", "p"):
    np.testing.assert_array_equal(bad[key], heading[key])
    np.testing.assert_array_equal(joint[key], missing[key])
for key in ("estimate", "p", "nis"):
    np.testing.assert_allclose(
        run(2, 1, 1, 0)[key], run(0, 1, 1, 0)[key], atol=1e-12, rtol=0
    )
print("Conditional GPS update and rejection checks passed")
