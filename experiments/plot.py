"""Generate the desktop study figure from audited CSVs and GPU timings."""

import csv, json
from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FormatStrFormatter

root = Path(__file__).resolve().parents[1] / "results"
runs = list(csv.DictReader(open(root / "recovery/runs.csv")))
gpu = json.loads((root / "rtx3060/gpu.json").read_text())
names = {
    "mpc": "Base MPC",
    "speed": "Speed cap",
    "recover": "Recovery",
    "speed_wheel": "Speed cap + sensor",
    "recover_wheel": "Recovery + sensor",
    "uncertainty": "Tightened",
    "recover_tight": "Tightened + recovery",
    "uncertainty_wheel": "Tightened + sensor",
    "recover_tight_wheel": "All three",
}
ink = "#173042"
teal = "#00796B"
rust = "#AA4924"
blue = "#285B91"
plt.rcParams.update(
    {
        "font.size": 10,
        "text.color": ink,
        "axes.labelcolor": ink,
        "xtick.color": ink,
        "ytick.color": ink,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "axes.edgecolor": "#C8D0D8",
    }
)
fig = plt.figure(figsize=(13, 8.6))
fig.text(
    0.055,
    0.955,
    "Recovery, constraint violations and GPU speed",
    weight="bold",
    size=20,
)
fig.text(
    0.055,
    0.915,
    "Six matched runs per policy    /    dots show individual runs    /    vertical marks show means    /    lower is better",
    size=11,
)
gs = fig.add_gridspec(1, 3, left=0.26, right=0.97, bottom=0.49, top=0.84, wspace=0.28)
for i, (field, title) in enumerate(
    [
        ("outage_pos_rmse_m", "Position RMSE in outage (m)"),
        ("cross_track_rmse_m", "Route cross-track RMSE (m)"),
        ("physical_pct", "Steps over physical limits (%)"),
    ]
):
    ax = fig.add_subplot(gs[0, i])
    ax.set_title(title, loc="left", size=10.5, fontweight="bold", pad=9)
    for y, p in enumerate(names):
        vals = np.array([float(r[field]) for r in runs if r["policy"] == p])
        c = teal if "wheel" in p else blue
        ax.plot([vals.min(), vals.max()], [y, y], color=c, alpha=0.4)
        ax.scatter(
            vals,
            y + np.linspace(-0.14, 0.14, len(vals)),
            s=17,
            c=c,
            alpha=0.68,
            edgecolors="none",
        )
        ax.plot([vals.mean()] * 2, [y - 0.29, y + 0.29], lw=2.4, color=ink)
    ax.set_yticks(list(range(9)), list(names.values()) if not i else [""] * 9)
    ax.set_ylim(8.6, -0.6)
    ax.set_xlim(left=-ax.get_xlim()[1] * 0.02)
    ax.grid(axis="x", alpha=0.2)
    ax.tick_params(axis="y", length=0)
    ax.axhline(4.5, color="#c3d0da", lw=1)
fig.text(
    0.055,
    0.425,
    "Sensor = simulated speed during GPS loss. All three = recovery, sensing and tightening. One of these six runs stalled. All other runs finished.",
    fontsize=10,
)
fig.text(0.055, 0.353, "Time to predict command uncertainty", weight="bold", size=15)
fig.text(
    0.055,
    0.312,
    "First pass, 20 repetitions, median ms including transfers. Each horizon has 20 stages. Large-batch results varied on repeat.",
    size=10.5,
)
ax = fig.add_axes([0.26, 0.075, 0.71, 0.20])
labels = ["One stage", "One horizon", "8 horizons", "32 horizons", "128 horizons"]
for i, r in enumerate(gpu["summary"]):
    times = r["median_p95_ms"]
    cpu = times[str(r["fastest_cpu_workers"])][0]
    cuda = times["0"][0]
    ax.plot([cpu, cuda], [i, i], lw=1.4, color="#b3c0cc", zorder=1)
    for t, c in [(cpu, blue), (cuda, rust)]:
        ax.scatter(t, i, s=50, color=c, zorder=2)
        ax.annotate(
            f"{t:.2f}",
            (t, i),
            xytext=((-8 if t == min(cpu, cuda) else 8), 0),
            textcoords="offset points",
            ha="right" if t == min(cpu, cuda) else "left",
            va="center",
            color=c,
            fontsize=9,
        )
ax.set_yticks(range(5), labels)
ax.set_xscale("log")
ax.set_xlim(0.15, 180)
ax.set_xticks([0.2, 0.5, 1, 2, 5, 10, 20, 50, 100])
ax.xaxis.set_major_formatter(FormatStrFormatter("%g"))
ax.minorticks_off()
ax.tick_params(axis="y", length=0)
ax.invert_yaxis()
ax.grid(axis="x", alpha=0.22)
fig.text(0.055, 0.222, "●  Fastest CPU", color=blue, weight="bold")
fig.text(0.055, 0.184, "●  RTX 3060", color=rust, weight="bold")
fig.text(0.055, 0.102, "Logarithmic time axis", size=9)
fig.savefig(root / "recovery/overview.png", dpi=155)
