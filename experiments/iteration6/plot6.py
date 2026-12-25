"""Show the original penalty, the two reversal cases and every new pair."""

import csv
from pathlib import Path
import sys
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

root = Path(sys.argv[1])


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


r = rows(root / "regression" / "runs.csv")
old = [t for t in r if int(t["seed"]) < 5900]
prev = rows(Path(__file__).resolve().parents[2] / "results/iteration5/prior/runs.csv")
fresh = rows(root / "fresh" / "runs.csv")
colors = ["#375fa1", "#007667"]
ink, gray, orange, grid = "#173848", "#546d7d", "#bd4829", "#dfE7ec"
plt.rcParams.update(
    {
        "font.size": 10,
        "text.color": ink,
        "axes.labelcolor": gray,
        "xtick.color": gray,
        "ytick.color": gray,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "axes.spines.bottom": False,
        "xtick.major.size": 0,
        "ytick.major.size": 0,
    }
)
fig = plt.figure(figsize=(14, 10.7))
fig.text(
    0.04, 0.947, "Driving time and yaw after GPS recovery", fontsize=21, weight="bold"
)
fig.legend(
    handles=[
        Line2D([], [], color=c, marker=m, ls="", ms=7, label=l)
        for c, m, l in zip(colors, ["o", "D"], ["Previous + centering", "Revised"])
    ],
    loc="upper right",
    bbox_to_anchor=(0.976, 0.979),
    frameon=False,
    ncol=2,
    fontsize=11,
)
fig.text(
    0.04,
    0.905,
    "Original course and known violations",
    weight="bold",
    color=gray,
    size=12,
)


def make(bounds, title):
    a = fig.add_axes(bounds)
    a.set_title(title, weight="bold", loc="left", pad=12, size=12, color=ink)
    a.set_axisbelow(True)
    a.grid(axis="x", color=grid)
    return a


ax = make([0.164, 0.693, 0.303, 0.145], "Route time  ·  16 original cases  ·  s")
x = []
for src, tag in (
    (prev, "baseline"),
    (prev, "stack"),
    (old, "previous"),
    (old, "combined"),
):
    v = [float(t["duration_s"]) for t in src if t["variant"] == tag]
    assert len(v) == 16
    x.append(np.mean(v))
x.append(
    np.mean([float(r["duration_s"]) for r in rows(root / "bends" / "composite.csv")])
)
ax.axvline(x[0], color=gray, lw=1.2, ls="--")
for i, (v, col) in enumerate(zip(x, [gray, "#899bac", *colors, "#57558a"])):
    ax.plot([x[0], v], [i, i], color=col, lw=3)
    ax.scatter(v, i, color=col, marker="D" if i == 3 else "o", s=56, zorder=4)
    ax.annotate(
        f"{v:.2f}",
        (v, i),
        xytext=(22 if i == 4 else 9, -4),
        textcoords="offset points",
        weight="bold",
        color=col,
    )
ax.set_xlim(min(x) - 0.55, max(x) + 1.2)
ax.set_ylim(4.5, -0.5)
ax.set_yticks(
    range(5),
    [
        "Original baseline",
        "Round 4",
        "Previous + centering",
        "Revised",
        "Bend composite",
    ],
)
b = make([0.63, 0.693, 0.334, 0.145], "Peak absolute yaw acceleration  ·  rad/s²")
b.axvline(1.5, color=orange, ls="--", lw=1.3)
b.set_ylim(1.6, -0.6)
b.set_xlim(1.385, 1.615)
b.set_yticks([0, 1], ["5903   Slip", "5903   Delayed"])
for i, f in enumerate(["burst", "delayed"]):
    v = [float(t["yaw_peak"]) for t in r if t["seed"] == "5903" and t["fault"] == f]
    b.plot(v, [i, i], lw=2, color="#adbcc7")
    for j, m in enumerate(["o", "D"]):
        b.scatter(v[j], i, marker=m, s=55, color=colors[j], zorder=4)
        b.annotate(
            f"{v[j]:.3f}",
            (v[j], i),
            xytext=((9 if j == 0 else -9), -4),
            ha=("left" if j == 0 else "right"),
            textcoords="offset points",
            weight="bold",
            color=colors[j],
        )
b.text(1.503, 1.46, "Limit", color=orange)
fig.text(
    0.04,
    0.618,
    "Fresh comparison   /   Four seeds, two outage windows, 16 matched cases",
    size=12,
    weight="bold",
    color=gray,
)
pairs = sorted(
    zip(fresh[::2], fresh[1::2]),
    key=lambda p: (p[0]["case"], p[0]["seed"], p[0]["fault"]),
)
assert len(pairs) == 16
y = np.arange(16) + np.repeat([0.0, 0.6], 8)
names = {
    "clean": "Clean",
    "negative": "−0.4 m/s",
    "burst": "Slip",
    "delayed": "Delayed",
}
for j, (left, width, metric, title) in enumerate(
    [
        (0.174, 0.235, "duration_s", "Route time  ·  s"),
        (0.44, 0.206, "next40m_rmse_m", "Next 40 m RMSE  ·  m"),
        (0.686, 0.162, "unsettled_s", "Outside tolerance  ·  s"),
        (0.878, 0.092, None, "Strict pass"),
    ]
):
    a = make([left, 0.108, width, 0.445], title)
    a.set_ylim(y[-1] + 0.6, -0.6)
    a.set_yticks([])
    a.axhline(7.8, color="#acbcc6")
    for i, (pair, t) in enumerate(zip(pairs, y)):
        if i % 2 == 0:
            a.axhspan(t - 0.49, t + 0.49, color="#f2f6f8", zorder=-3)
        if j == 0:
            a.text(
                -0.045,
                t,
                pair[0]["seed"] + "   " + names[pair[0]["fault"]],
                ha="right",
                va="center",
                transform=a.get_yaxis_transform(),
            )
        if metric:
            v = [float(row[metric]) for row in pair]
            a.plot(v, [t - 0.12, t + 0.12], lw=1.7, color="#a3b4be")
        for h, row in enumerate(pair):
            ok = metric or row["success"] == "True"
            a.scatter(
                v[h] if metric else h,
                t + (h - 0.5) * 0.24 if metric else t,
                marker=(["o", "D"][h] if ok else "x"),
                s=26 if ok else 46,
                color=colors[h] if ok else orange,
                zorder=4,
            )
    if j == 0:
        for t, label in [(3.5, "5–15 s loss"), (12.1, "15–25 s loss")]:
            a.text(
                -0.48,
                t,
                label,
                ha="center",
                va="center",
                weight="bold",
                rotation=90,
                transform=a.get_yaxis_transform(),
                color=gray,
            )
    if metric:
        a.margins(x=0.085)
    else:
        a.set_xticks([0, 1], ["Prev.", "New"])
        a.set_xlim(-0.4, 1.4)
fig.text(
    0.04,
    0.047,
    "Outside tolerance counts samples with tracking or position error above 2 m in the 10 s from GPS acceptance. A red × marks a failed route.",
    color=gray,
)
fig.savefig(root / "overview.png", dpi=170)
