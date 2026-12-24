"""Rebuild the replay figure from the trace archives and audited tables."""

from pathlib import Path
import csv
import sys
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

archive, main, extra, out = map(Path, sys.argv[1:])
rows = list(csv.DictReader((out / "routes.csv").open()))
ink, blue, red, teal, gray = "#16334A", "#4269AC", "#BB482A", "#08776C", "#536982"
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
fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.2))
fig.subplots_adjust(
    left=0.066, right=0.966, top=0.8, bottom=0.112, wspace=0.2, hspace=0.67
)
fig.text(
    0.066,
    0.932,
    "When better position estimates change the path",
    fontsize=22,
    weight="bold",
)
fig.text(
    0.066,
    0.885,
    "Desktop replays   /   10 Hz vehicle simulation   /   Ten seconds without GPS   /   Development seeds 5600–5603",
    fontsize=11,
    color=gray,
)
for ax in axes.flat:
    ax.grid(axis="y", color="#DFE6ED", lw=0.8)
    ax.set_axisbelow(True)


def setup(ax, title, label):
    ax.set_title(title, loc="left", pad=12, fontsize=12)
    ax.set_xlabel(label, labelpad=7)


def trace(folder, name):
    with np.load(folder / (name + ".npz")) as data:
        return dict(data)


a, b, c, d = axes.flat
variants = ["robust", "model", "direct", "joint"]
vals = np.array(
    [
        [
            float(r["outage_pos_rmse_m"])
            for r in rows
            if r["fault"] == "bias" and r["variant"] == v
        ]
        for v in variants
    ]
)
bars = a.bar(
    range(4), vals.mean(axis=1), width=0.63, color=[gray, blue, blue, teal], zorder=2
)
a.bar_label(bars, fmt="%.2f", padding=4, weight="bold")
a.set_xticks(
    range(4),
    [
        "Wheel",
        "Wheel + bias\nmodel",
        "Wheel + 1 Hz\nreference",
        "Reference +\nbias model",
    ],
)
a.set_ylim(0, 2.78)
setup(
    a,
    "01   Mean outage position RMSE (m)",
    "Persistent +0.4 m/s wheel offset   /   Four matched seeds",
)
for folder, v, col, label in [
    (archive, "robust", red, "Original"),
    (main, "lateral", blue, "First trim"),
    (extra, "shield", teal, "Nonlinear trim"),
]:
    data = trace(folder, "late-5602-clean-" + v)
    t = data["times"][1:]
    mask = (t >= 6) & (t <= 7)
    b.plot(
        t[mask], data["lateral"][mask], lw=1.8, color=col, label=label, marker="o", ms=4
    )
b.axhline(3, color=gray, ls="--", lw=1.2)
b.text(6.99, 3.08, "Limit", color=gray, ha="right")
b.set_ylim(min(-0.1, b.get_ylim()[0]), 4.25)
b.legend(ncol=3, loc="upper center", fontsize=9)
setup(
    b,
    "02   Realized lateral acceleration (m/s²)",
    "Time (s)   /   Late outage 5602   /   GPS still available",
)
for folder, v, col, label, ls in [
    (archive, "clean-robust", gray, "Clean", "--"),
    (archive, "burst-guard", red, "Trust slip", "-"),
    (extra, "burst-position", blue, "Position shift", "-"),
    (archive, "burst-robust", teal, "Reject slip", "-"),
]:
    data = trace(folder, "early-5600-" + v)
    c.plot(
        data["times"][1:],
        data["cross"],
        color=col,
        lw=1.9 if ls == "-" else 1.6,
        label=label,
        ls=ls,
        zorder=4 if ls == "--" else 3,
    )
c.axvspan(5, 15, color=gray, alpha=0.09)
c.axvspan(8, 8.5, color=red, alpha=0.17)
c.set_xlim(4, 28)
c.set_ylim(0, 5.35)
c.text(10, 3.55, "GPS missing", ha="center", color=gray)
c.legend(ncol=4, loc="upper center", fontsize=8.7, handlelength=1.6, columnspacing=1.0)
setup(
    c,
    "03   Distance from the route (m)",
    "Time (s)   /   Early outage 5600   /   Slip at 8.0–8.5 s",
)
for s, off, col in [(5600, -0.16, teal), (5601, 0.16, blue)]:
    values = []
    for f, v in [
        ("burst", "guard"),
        ("clean", "robust"),
        ("burst", "robust"),
        ("burst", "brake"),
        ("burst", "position"),
    ]:
        r = next(
            r
            for r in rows
            if r["seed"] == str(s) and r["fault"] == f and r["variant"] == v
        )
        values.append(float(r["cross_track_rmse_m"]))
    bars = d.bar(np.arange(5) + off, values, width=0.3, color=col, label=str(s))
    d.bar_label(bars, fmt="%.2f", padding=3, fontsize=8.5)
d.set_xticks(
    range(5),
    [
        "Trust slip",
        "Clean",
        "Reject slip",
        "Reject +\nbrake",
        "Reject +\nposition shift",
    ],
)
d.set_ylim(0, 1.83)
d.legend(ncol=2, loc="upper left", fontsize=9)
setup(
    d,
    "04   Whole-route cross-track RMSE (m)",
    "Diagnostic interventions   /   Lower is better",
)
fig.savefig(out / "overview.png", dpi=165)
