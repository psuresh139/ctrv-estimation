"""Render the desktop trace evidence from the two round-two archives."""

import sys
from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

folder, gpu, out = map(Path, sys.argv[1:])
ink, orange, teal, gray = "#182F45", "#B44020", "#006D6B", "#577188"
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
fig, axes = plt.subplots(2, 2, figsize=(12, 7.45))
fig.subplots_adjust(
    left=0.07, right=0.97, top=0.79, bottom=0.105, wspace=0.23, hspace=0.68
)
fig.text(
    0.07, 0.935, "Control and perception during GPS loss", fontsize=21, weight="bold"
)
fig.text(
    0.07,
    0.882,
    "Desktop simulations    /    10 Hz bicycle model    /    10 s without GPS    /    Synthetic wheel speed",
    fontsize=11,
    color=gray,
)
for ax in axes.flat:
    ax.grid(axis="y", color="#DCE4EB", lw=0.8)
    ax.set_axisbelow(True)


def setup(ax, title, label):
    ax.set_title(title, loc="left", pad=12, fontsize=12)
    ax.set_xlabel(label)
    ax.legend(
        ncol=2, loc="upper left", fontsize=9, handlelength=1.6, borderaxespad=0.15
    )


a, b, c, d = axes.flat
for v, name, col in [("legacy", "Original", orange), ("guard", "Startup guard", teal)]:
    with np.load(folder / f"early-5401-clean-{v}.npz") as r:
        a.plot(r["times"][1:21], np.abs(r["lateral"][:20]), lw=2, label=name, color=col)
a.axhline(3, color=gray, ls="--", lw=1)
a.text(2, 3.15, "Limit", ha="right", color=gray)
a.set_ylim(0, 5.2)
setup(
    a,
    "01   Startup  ·  lateral acceleration magnitude (m/s²)",
    "Time (s)   /   replay 5401",
)
for v, name, col in [("legacy", "Original", orange), ("stall", "Restart only", teal)]:
    with np.load(folder / f"early-5401-clean-{v}.npz") as r:
        b.plot(r["times"], r["true_states"][:, 2], color=col, lw=2, label=name)
b.set_xlim(51, 65)
b.set_ylim(-0.3, 10)
b.axvline(54.3, color=gray, ls="--", lw=1)
b.text(54.6, 6.6, "First override", color=gray)
setup(
    b, "02   Stationary braking  ·  forward speed (m/s)", "Time (s)   /   replay 5401"
)
for i, f in enumerate(["clean", "burst", "bias"]):
    for seed in range(5600, 5604):
        case = "early" if seed < 5602 else "late"
        vals = []
        for v in ["guard", "robust"]:
            with np.load(folder / f"{case}-{seed}-{f}-{v}.npz") as r:
                e = (r["true_states"] - r["estimated_states"])[1:, :2][~r["gps"]]
                vals.append(np.sqrt((e * e).sum() / len(e)))
        c.plot([i - 0.18, i + 0.18], vals, color="#ADBCCC", lw=1.25)
        for j, (col, name) in enumerate([(orange, "Standard"), (teal, "Robust")]):
            c.scatter(
                i - 0.18 + j * 0.36,
                vals[j],
                s=27,
                color=col,
                label=name if i == 0 and seed == 5600 else None,
                zorder=3,
            )
c.set_xticks([0, 1, 2], ["Clean", "Slip burst", "Persistent bias"])
c.set_xlim(-0.45, 2.45)
c.set_ylim(0, c.get_ylim()[1] * 1.29)
setup(
    c,
    "03   Wheel fusion  ·  outage position RMSE (m)",
    "Each line pairs one seed   /   5600–5603",
)
for v, name, col in [
    ("reference", "Reference", orange),
    ("rounded_gpu", "Revised CPU and GPU", teal),
]:
    with np.load(gpu / f"{v}.npz") as r:
        d.plot(r["times"][:-1], r["commands"][:, 0], color=col, lw=1.15, label=name)
d.axvspan(5, 15, color=gray, alpha=0.1)
d.set_xlim(0, 18)
d.set_ylim(-5.4, 5.3)
d.text(10, -4.85, "GPS missing", color=gray, ha="center")
setup(
    d,
    "04   Controller comparison  ·  acceleration demand (m/s²)",
    "Time (s)   /   slip burst 5604",
)
fig.savefig(out, dpi=165)
