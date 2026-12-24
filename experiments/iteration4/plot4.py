"""Plot yaw and matched GPS-return outcomes, including every new paired case."""

import sys, csv
from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from ctrv.vehicle import derivative

root, out = map(Path, sys.argv[1:])
rows = list(csv.DictReader((out / "pairs.csv").open()))
ink, blue, red, teal, gray = "#183446", "#3569AA", "#B54726", "#077568", "#567288"
plt.rcParams.update(
    {
        "font.size": 10,
        "text.color": ink,
        "axes.labelcolor": ink,
        "axes.spines.top": False,
        "axes.spines.left": False,
        "axes.spines.right": False,
        "axes.edgecolor": "#ADBDCA",
        "xtick.color": gray,
        "ytick.color": gray,
        "xtick.major.size": 0,
        "ytick.major.size": 0,
        "legend.frameon": False,
        "axes.titleweight": "bold",
        "axes.titlecolor": ink,
    }
)
fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.3))
fig.subplots_adjust(
    left=0.066, right=0.966, top=0.8, bottom=0.108, wspace=0.2, hspace=0.67
)
fig.text(
    0.066, 0.932, "GPS recovery and steering reversals", fontsize=22, weight="bold"
)
fig.text(
    0.066,
    0.885,
    "Desktop simulations   /   24 development replays   /   16 fresh pairs across two seeds and two outage windows",
    fontsize=11,
    color=gray,
)
for ax in axes.flat:
    ax.grid(axis="y", color="#DFE6ED", lw=0.8)
    ax.set_axisbelow(True)


def setup(ax, title, label):
    ax.set_title(title, loc="left", pad=12, fontsize=12)
    ax.set_xlabel(label, labelpad=7)


a, b, c, d = axes.flat
for folder, v, col, label in [
    ("fallback-12bd02d", "limited", red, "Prior controller"),
    ("dev4-b29f56a", "yaw_limit", teal, "Reversal limiter"),
]:
    with np.load(root / folder / ("early-5700-delayed-" + v + ".npz")) as z:
        yaw = derivative(z["true_states"][1:], z["applied_commands"], 0.9)[:, 4]
        t = z["times"][1:]
        ix = (t >= 25.3) & (t <= 26.3)
        a.plot(t[ix], yaw[ix], color=col, lw=1.8, label=label, marker="o", ms=4)
a.axhline(1.5, color=gray, ls="--", lw=1.2)
a.text(26.28, 1.57, "Limit", color=gray, ha="right")
a.set_ylim(-1.4, 2.22)
a.legend(ncol=2, loc="upper left", fontsize=9)
setup(
    a,
    "01   Yaw acceleration (rad/s²)",
    "Time (s)   /   Delayed offset on early seed 5700",
)
for folder, v, col, label in [
    ("extra-1697982", "shield", red, "Original release"),
    ("dev4-b29f56a", "settle", teal, "Alignment check"),
]:
    with np.load(root / folder / ("early-5601-clean-" + v + ".npz")) as z:
        b.plot(z["times"][1:] - 15, z["cross"], color=col, lw=2.0, label=label)
b.set_xlim(-1, 15)
b.set_ylim(0, 5.45)
b.axvline(0, color=gray, ls="--", lw=1)
b.legend(ncol=2, loc="upper right", fontsize=9)
setup(
    b,
    "02   Distance from the route (m)",
    "Seconds from GPS return   /   Clean wheel on early seed 5601",
)
for ax, key, name in [
    (c, "outage_pos_rmse_m", "03   Outage position RMSE (m)"),
    (d, "next40m_rmse_m", "04   First 40 m back on GPS · tracking RMSE (m)"),
]:
    for i, f in enumerate(("clean", "burst", "negative", "delayed")):
        r = [row for row in rows if row["group"] == "fresh" and row["fault"] == f]
        for j in range(0, len(r), 2):
            x, y = r[j : j + 2]
            assert (
                x["role"] == "base"
                and y["role"] == "trial"
                and (x["case"], x["seed"]) == (y["case"], y["seed"])
            )
            vals = [float(z[key]) for z in (x, y)]
            ax.plot([i - 0.17, i + 0.17], vals, color="#B0BDCA", lw=1.25)
            for k, (col, label) in enumerate(((red, "Baseline"), (teal, "Combined"))):
                ax.scatter(
                    i - 0.17 + k * 0.34,
                    vals[k],
                    s=28,
                    color=col,
                    zorder=3,
                    label=label if i == j == 0 else None,
                )
    ax.set_xticks(range(4), ["Clean", "Slip burst", "−0.4 m/s", "Delayed +0.4 m/s"])
    ax.set_ylim(0, ax.get_ylim()[1] * 1.2)
    ax.set_xlim(-0.42, 3.42)
    ax.legend(ncol=2, loc="upper left", fontsize=9)
    setup(ax, name, "Each line pairs one seed and outage window   /   Lower is better")
fig.savefig(out / "overview.png", dpi=165)
