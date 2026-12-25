"""Paired times and tracking from the audited fresh cases."""

import csv
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

out = Path(sys.argv[1])
with (out / "runs.csv").open() as f:
    rows = list(csv.DictReader(f))
versions = list(dict.fromkeys(r["variant"] for r in rows))
assert versions[:2] == ["baseline", "stack"] and len(versions) == 3
index = {(r["case"], r["seed"], r["fault"], r["variant"]): r for r in rows}
keys = sorted(set(k[:3] for k in index))
assert len(index) == 48 and len(keys) == 16
ink, gray, blue, green, red = "#183446", "#536B7B", "#4265AC", "#007568", "#B5492E"
fig, axes = plt.subplots(1, 3, figsize=(14, 8))
fig.subplots_adjust(left=0.185, right=0.97, top=0.735, bottom=0.15, wspace=0.23)
fig.text(0.038, 0.923, "First test of GPS recovery", size=23, weight="bold", color=ink)
fig.text(
    0.038,
    0.869,
    "Four fresh seeds  /  16 matched cases  /  48 desktop runs                  Further left is better in each panel.",
    size=12,
    color=gray,
)
symbols = [("x", gray, "Baseline"), ("o", blue, "Round 4"), ("D", green, "First candidate")]
handles = [
    Line2D([], [], marker=m, ls="", color=c, label=s, ms=7) for m, c, s in symbols
]
fig.legend(
    handles=handles,
    loc="upper right",
    bbox_to_anchor=(0.975, 0.974),
    frameon=False,
    ncol=3,
    labelcolor=ink,
    fontsize=11,
)
y = np.arange(16) + np.repeat([0.0, 0.7], 8)
labels = {
    "negative": "−0.4 m/s",
    "burst": "Slip",
    "clean": "Clean",
    "delayed": "Delayed",
}
for j, (ax, (k, title)) in enumerate(
    zip(
        axes,
        [
            ("duration_s", "Route duration  ·  s"),
            ("unsettled_s", "Outside tolerance  ·  s"),
            ("next40m_rmse_m", "Next 40 m RMSE  ·  m"),
        ],
    )
):
    vals = np.array([[float(index[key + (v,)][k]) for v in versions] for key in keys])
    ax.set_title(title, loc="left", color=ink, weight="bold", size=13, pad=12)
    ax.set_axisbelow(True)
    ax.grid(axis="x", color="#DCE6EB", lw=0.8)
    for i, yy in enumerate(y):
        if i % 2 == 0:
            ax.axhspan(yy - 0.49, yy + 0.49, color="#F3F7F9", zorder=-3)
        ax.plot(vals[i, 1:], [yy - 0.12, yy + 0.12], color="#9CAEB8", lw=1.7)
        if j == 0:
            ax.text(
                -0.035,
                yy,
                keys[i][1] + "   " + labels[keys[i][2]],
                transform=ax.get_yaxis_transform(),
                ha="right",
                va="center",
                color=ink,
                fontsize=10,
            )
    for i, (m, c, _) in enumerate(symbols):
        ax.scatter(
            vals[:, i],
            y + [-0.23, -0.12, 0.12][i],
            color=c,
            marker=m,
            s=[30, 42, 38][i],
            lw=1,
            zorder=4,
        )
    ax.set_ylim(y[-1] + 0.6, -0.6)
    ax.set_yticks([])
    ax.tick_params(length=0, colors=gray, pad=7)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.axhline(7.85, color="#BBC9D1")
    ax.margins(x=0.08)
    if j == 1:
        ax.set_xlim(-0.42, 10.4)
    a, b, c = vals.mean(axis=0)
    ax.text(0, -0.14, "Mean", color=gray, transform=ax.transAxes)
    for i, v in enumerate([a, b, c]):
        ax.text(
            0.26 + 0.28 * i,
            -0.14,
            f"{v:.2f}",
            color=symbols[i][1],
            transform=ax.transAxes,
            weight="bold",
            size=11,
        )
for yy, label in zip([3.5, 12.2], ["5–15 s loss", "15–25 s loss"]):
    axes[0].text(
        -0.72,
        yy,
        label,
        transform=axes[0].get_yaxis_transform(),
        rotation=90,
        ha="center",
        va="center",
        color=blue,
        weight="bold",
        size=11,
    )
fig.text(
    0.038,
    0.025,
    "Outside tolerance counts the first 10 s from the accepted fix whenever position error or distance from the route exceeds 2 m.",
    size=10,
    color=gray,
)
fig.savefig(out / "overview.png", dpi=180)
