"""Round four, the initial speed and steering change and the guarded revision."""

import csv
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

root = Path(sys.argv[1])


def read(path):
    with path.open() as f:
        return {
            (r["seed"], r["case"], r["fault"], r["variant"]): r
            for r in csv.DictReader(f)
        }


index = read(root / "runs.csv")
for path in ["guard", "validation"]:
    for k, r in read(root / path / "runs.csv").items():
        if k in index:
            assert index[k] == r
        index[k] = r
cases = sorted(
    set(k[:3] for k in index), key=lambda k: (k[0] >= "6000", k[1], k[0], k[2])
)
assert len(cases) == 24
ink, gray, blue, orange, green, red = (
    "#142F42",
    "#52687B",
    "#335EAA",
    "#C77D24",
    "#00736B",
    "#B33623",
)
symbols = [
    ("stack", "o", blue, "Round 4"),
    ("half", "^", orange, "First candidate"),
    ("guard", "D", green, "Guarded"),
]
fig, axes = plt.subplots(
    1, 4, figsize=(14.4, 11), gridspec_kw={"width_ratios": [1, 1, 1, 0.64]}
)
fig.subplots_adjust(left=0.202, right=0.98, top=0.829, bottom=0.106, wspace=0.22)
fig.text(0.045, 0.938, "GPS recovery on the desktop", weight="bold", size=22, color=ink)
fig.text(
    0.045,
    0.898,
    "Each row uses the same outage, sensor fault and noise seed. Lower values are better in the first three panels.",
    size=11.5,
    color=gray,
)
handles = [
    Line2D([], [], marker=m, ls="", color=c, label=l, ms=7) for _, m, c, l in symbols
]
fig.legend(
    handles=handles,
    loc="upper right",
    bbox_to_anchor=(0.982, 0.97),
    frameon=False,
    ncol=3,
    labelcolor=ink,
    fontsize=11,
)
labels = {
    "negative": "−0.4 m/s",
    "burst": "Slip",
    "clean": "Clean",
    "delayed": "Delayed",
}
y = np.arange(24) + np.repeat([0.0, 0.5, 2.0, 2.5], [8, 8, 4, 4])
for j, (ax, metric, name) in enumerate(
    zip(
        axes,
        ["duration_s", "unsettled_s", "next40m_rmse_m", None],
        [
            "Route duration  ·  s",
            "Outside tolerance  ·  s",
            "Next 40 m RMSE  ·  m",
            "Strict pass",
        ],
    )
):
    ax.set_title(name, loc="left", weight="bold", size=12, pad=14, color=ink)
    ax.set_axisbelow(True)
    ax.set_ylim(y[-1] + 0.65, -0.65)
    ax.set_yticks([])
    ax.tick_params(length=0, colors=gray, pad=8)
    for s in ax.spines.values():
        s.set_visible(False)
    for i, (k, yy) in enumerate(zip(cases, y)):
        if i % 2 == 0:
            ax.axhspan(yy - 0.49, yy + 0.49, color="#F1F6F8", zorder=-3)
        if j == 0:
            ax.text(
                -0.04,
                yy,
                k[0] + "   " + labels[k[2]],
                transform=ax.get_yaxis_transform(),
                ha="right",
                va="center",
                color=ink,
                fontsize=10,
            )
        rows = [index.get(k + (v,)) for v, *_ in symbols]
        assert all(rows) if i < 16 else (rows[1] is None and rows[0] and rows[2])
        if metric:
            vals = [float(r[metric]) if r else np.nan for r in rows]
            ax.plot(
                [vals[0], vals[2]],
                [yy - 0.17, yy + 0.17],
                lw=1.6,
                color="#9FB2BB",
                zorder=1,
            )
        for h, (_, marker, color, _) in enumerate(symbols):
            if metric:
                if rows[h]:
                    ax.scatter(
                        vals[h],
                        yy + (h - 1) * 0.17,
                        color=color,
                        marker=marker,
                        s=32,
                        zorder=4,
                    )
            else:
                if rows[h] is None:
                    ax.text(h, yy, "–", color=gray, ha="center", va="center")
                else:
                    ok = rows[h]["success"] == "True"
                    ax.scatter(
                        h,
                        yy,
                        color=color if ok else red,
                        marker=marker if ok else "x",
                        lw=1.8 if not ok else 0.6,
                        s=30 if ok else 50,
                    )
    for t in [7.75, 21.75]:
        ax.axhline(t, color="#BCCBD4")
    ax.axhline(16.75, color=gray, lw=1.4)
    if metric:
        ax.grid(axis="x", color="#DDE6EB", lw=0.8)
        ax.margins(x=0.075)
        if j == 1:
            ax.set_xlim(-0.4, 10.4)
    else:
        ax.set_xlim(-0.45, 2.45)
        ax.set_xticks([0, 1, 2], ["R4", "First", "Guard"])
        for tick, (_, _, c, _) in zip(ax.get_xticklabels(), symbols):
            tick.set_color(c)
for yy, label in zip([3.5, 12, 19.5, 24], ["Early", "Late", "Early", "Late"]):
    axes[0].text(
        -0.59,
        yy,
        label,
        transform=axes[0].get_yaxis_transform(),
        rotation=90,
        ha="center",
        va="center",
        color=gray,
        weight="bold",
    )
for yy, label in [
    (7.75, "First test  /  guard development"),
    (21.75, "New validation"),
]:
    axes[0].text(
        -0.79,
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
    0.045,
    0.048,
    "A red × indicates a failed route. A dash indicates an untested setting. Early loss spans 5–15 s and late loss spans 15–25 s.",
    color=ink,
    size=10.5,
)
fig.text(
    0.045,
    0.023,
    "Outside tolerance counts time with position or tracking error above 2 m in the first 10 s from the accepted fix.",
    color=gray,
    size=10.5,
)
fig.savefig(root / "comparison.png", dpi=170)
