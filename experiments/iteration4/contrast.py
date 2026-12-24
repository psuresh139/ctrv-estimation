"""Idealized detector-only Monte Carlo. No vehicle dynamics or upstream rejection."""

from pathlib import Path
import os, sys, json
import numpy as np
from adaptive import PAIR_SD, MIN_PAIRS, WINDOW, THRESHOLD


def detect(contrasts):
    """Vectorized check of the suffix rule, with all 10 speed pairs available."""
    n, m = contrasts.shape
    sums = np.zeros((n, WINDOW + 1))
    count = np.zeros(n, dtype=int)
    first = np.full(n, -1)
    for i in range(m):
        z = contrasts[:, i] / PAIR_SD
        use = abs(z) <= 5.0
        sums[use, 1:] = sums[use, :-1] + np.clip(z[use, None], -3, 3)
        count += use
        length = np.arange(MIN_PAIRS, WINDOW + 1)
        hit = (
            (abs(sums[:, MIN_PAIRS:]) >= THRESHOLD * np.sqrt(length))
            & (length <= count[:, None])
        ).any(axis=1)
        first[(first < 0) & hit] = i
    return first


def run(out):
    n = 20000
    rng = np.random.default_rng(814031)
    z = rng.normal(0, PAIR_SD, (n, 10))
    phase = rng.integers(0, 10, size=n)
    t = np.arange(10) * 10 + phase[:, None]
    rows = []
    for name, shift, start in [
        ("clean", 0, 0),
        ("burst", 4.0 * ((t >= 30) & (t < 35)), 0),
        ("small", 0.2, 0),
        ("positive", 0.4, 0),
        ("negative", -0.4, 0),
        ("delayed", 0.4 * (t >= 40), 40),
    ]:
        first = detect(z + shift)
        tick = first * 10 + phase
        hit = tick >= start
        rows.append(
            dict(
                fault=name,
                activations=int((first >= 0).sum()),
                premature=int(((tick < start) & (first >= 0)).sum()),
                on_or_after=int(hit.sum()),
                median_delay_s=(
                    float(np.median(tick[hit] - start) / 10) if hit.any() else None
                ),
            )
        )
    out.mkdir(parents=True, exist_ok=False)
    (out / "contrast.json").write_text(
        json.dumps(
            dict(commit=os.environ["REVISION"], n=n, seed=814031, results=rows),
            indent=2,
        )
    )
    for r in rows:
        print(r)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
