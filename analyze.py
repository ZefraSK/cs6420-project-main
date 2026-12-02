#!/usr/bin/env python3
import io
import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# 1. Load the newest benchmark CSV (benchmark_results3.csv if present)
csv_file = "benchmark_results3.csv" if os.path.exists("benchmark_results3.csv") else "benchmark_results2.csv"
with open(csv_file, "r") as f:
    lines = f.readlines()

exp1_header = next(i for i, l in enumerate(lines) if l.startswith("N,Density"))
exp2_banner = next(i for i, l in enumerate(lines) if "EXPERIMENT 2" in l)
exp2_header = next(i for i, l in enumerate(lines) if l.startswith("N,Heuristic"))

exp3_banners = [i for i, l in enumerate(lines) if "EXPERIMENT 3" in l]
has_exp3 = len(exp3_banners) > 0

df1 = pd.read_csv(io.StringIO("".join(lines[exp1_header:exp2_banner]).strip()))

if has_exp3:
    exp3_banner = exp3_banners[0]
    exp3_header = next(i for i in range(exp3_banner, len(lines)) if lines[i].startswith("N,Density"))
    df2 = pd.read_csv(io.StringIO("".join(lines[exp2_header:exp3_banner]).strip()))
    df3 = pd.read_csv(io.StringIO("".join(lines[exp3_header:]).strip()))
else:
    df2 = pd.read_csv(io.StringIO("".join(lines[exp2_header:]).strip()))
    df3 = None

# 2. ACM-friendly styling
plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans", "Arial"],
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "legend.fontsize": 9,
    "xtick.labelsize": 9,
    "ytick.labelsize": 9,
})

COLORS = {"Dijkstra": "#4E79A7", "A*_Manhattan": "#E15759", "A*_Euclidean": "#59A14F"}
LABELS = {"Dijkstra": "Dijkstra (h = 0)", "A*_Manhattan": "A* (Manhattan)", "A*_Euclidean": "A* (Euclidean)"}
MARKERS = {"Dijkstra": "o", "A*_Manhattan": "s", "A*_Euclidean": "^"}

# -------------------------------------------------------------------------
# FIGURE 1: Experiment 1 — Weighted Grid Scaling (N vs Runtime)
# -------------------------------------------------------------------------
fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0))

for ax, dens, label_txt in zip(axes, [0.20, 0.40], ["Moderate Obstacles (d = 0.20)", "High Obstacles (d = 0.40)"]):
    sub = df1[df1["Density"] == dens]
    for h in ["Dijkstra", "A*_Manhattan", "A*_Euclidean"]:
        h_df = sub[sub["Heuristic"] == h].sort_values("N")
        ax.plot(
            h_df["N"], h_df["AvgTime_us"] / 1000.0,
            marker=MARKERS[h], color=COLORS[h], label=LABELS[h],
            linewidth=2.0, markersize=6
        )
    ax.set_title(f"Weighted Runtime Scaling — {label_txt}")
    ax.set_xlabel("Grid Dimension N (N × N cells)")
    ax.set_ylabel("Average Runtime (ms)")
    ax.set_xticks([50, 100, 250, 500])
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend(frameon=True)

plt.tight_layout()
plt.savefig("fig1_scaling_runtime.png", dpi=300, bbox_inches="tight")
plt.close()

# -------------------------------------------------------------------------
# FIGURE 2: Experiment 1 — Obstacle Density Impact on N=500 Weighted Terrain
# -------------------------------------------------------------------------
fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0))
sub500 = df1[df1["N"] == 500]

for h in ["Dijkstra", "A*_Manhattan", "A*_Euclidean"]:
    h_df = sub500[sub500["Heuristic"] == h].sort_values("Density")
    axes[0].plot(
        h_df["Density"] * 100, h_df["AvgExpanded"] / 1000.0,
        marker=MARKERS[h], color=COLORS[h], label=LABELS[h],
        linewidth=2.0, markersize=6
    )
axes[0].set_title("Expanded Nodes vs. Obstacle Density (N = 500)")
axes[0].set_xlabel("Obstacle Density (%)")
axes[0].set_ylabel("Avg. Expanded Nodes (Thousands)")
axes[0].set_xticks([0, 10, 20, 30, 40])
axes[0].grid(True, linestyle="--", alpha=0.4)
axes[0].legend(frameon=True)

dijk500 = sub500[sub500["Heuristic"] == "Dijkstra"].set_index("Density")["AvgTime_us"]
for h in ["A*_Manhattan", "A*_Euclidean"]:
    h_df = sub500[sub500["Heuristic"] == h].set_index("Density")["AvgTime_us"]
    ratio = h_df / dijk500
    axes[1].plot(
        ratio.index * 100, ratio.values,
        marker=MARKERS[h], color=COLORS[h], label=f"{LABELS[h]} / Dijkstra",
        linewidth=2.0, markersize=6
    )
axes[1].axhline(1.0, color="#4E79A7", linestyle=":", linewidth=1.5, label="Dijkstra Baseline (1.0×)")
axes[1].set_title("Relative Runtime Ratio on Weighted Terrain (N = 500)")
axes[1].set_xlabel("Obstacle Density (%)")
axes[1].set_ylabel("Runtime Ratio (Lower = Faster than Dijkstra)")
axes[1].set_xticks([0, 10, 20, 30, 40])
axes[1].set_ylim(0.85, 1.22)
axes[1].grid(True, linestyle="--", alpha=0.4)
axes[1].legend(frameon=True)

plt.tight_layout()
plt.savefig("fig2_density_effect.png", dpi=300, bbox_inches="tight")
plt.close()

# -------------------------------------------------------------------------
# FIGURE 3: Experiment 2 — Uniform-Weight Concave U-Trap Comparison
# -------------------------------------------------------------------------
fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0))
sizes = [50, 100, 250]
x = np.arange(len(sizes))
width = 0.26

for idx, (col, ylabel, title) in enumerate([
    ("ExpandedNodes", "Expanded Nodes (Thousands)", "Concave U-Trap: Expanded Nodes"),
    ("Time_us", "Execution Time (ms)", "Concave U-Trap: Wall-Clock Runtime"),
]):
    ax = axes[idx]
    for i, h in enumerate(["Dijkstra", "A*_Manhattan", "A*_Euclidean"]):
        vals = [df2[(df2["N"] == n) & (df2["Heuristic"] == h)][col].values[0] / 1000.0 for n in sizes]
        bars = ax.bar(x + (i - 1) * width, vals, width, label=LABELS[h], color=COLORS[h])
        if idx == 1:
            for b, v in zip(bars, vals):
                ax.text(
                    b.get_x() + b.get_width() / 2, b.get_height() + 0.8,
                    f"{v:.1f}", ha="center", va="bottom", fontsize=7.5
                )
    ax.set_title(title)
    ax.set_xlabel("Grid Dimension N (N × N cells)")
    ax.set_ylabel(ylabel)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{n}×{n}" for n in sizes])
    ax.grid(True, axis="y", linestyle="--", alpha=0.4)
    ax.legend(frameon=True)

plt.tight_layout()
plt.savefig("fig3_concave_trap.png", dpi=300, bbox_inches="tight")
plt.close()

# -------------------------------------------------------------------------
# FIGURE 4: Experiment 3 — Uniform Weight (w = 1.0) Center-to-Corner Scaling
# -------------------------------------------------------------------------
if df3 is not None:
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0))

    # Panel A: Expanded Nodes vs Grid Size N at d = 0.20 (w = 1.0)
    sub_u20 = df3[df3["Density"] == 0.20]
    for h in ["Dijkstra", "A*_Manhattan", "A*_Euclidean"]:
        h_df = sub_u20[sub_u20["Heuristic"] == h].sort_values("N")
        axes[0].plot(
            h_df["N"], h_df["AvgExpanded"] / 1000.0,
            marker=MARKERS[h], color=COLORS[h], label=LABELS[h],
            linewidth=2.0, markersize=6
        )
    axes[0].set_title("Uniform Terrain (w = 1.0): Expanded Nodes (d = 0.20)")
    axes[0].set_xlabel("Grid Dimension N (N × N cells)")
    axes[0].set_ylabel("Avg. Expanded Nodes (Thousands)")
    axes[0].set_xticks([50, 100, 250, 500])
    axes[0].grid(True, linestyle="--", alpha=0.4)
    axes[0].legend(frameon=True)

    # Panel B: Speedup (Dijkstra Time / A* Time) across Obstacle Density at N = 500
    sub_u500 = df3[df3["N"] == 500]
    dijk_u500 = sub_u500[sub_u500["Heuristic"] == "Dijkstra"].set_index("Density")["AvgTime_us"]
    for h in ["A*_Manhattan", "A*_Euclidean"]:
        h_df = sub_u500[sub_u500["Heuristic"] == h].set_index("Density")["AvgTime_us"]
        speedup = dijk_u500 / h_df
        axes[1].plot(
            speedup.index * 100, speedup.values,
            marker=MARKERS[h], color=COLORS[h], label=f"{LABELS[h]} Speedup",
            linewidth=2.0, markersize=6
        )
    axes[1].axhline(1.0, color="#4E79A7", linestyle=":", linewidth=1.5, label="Dijkstra Baseline (1.0×)")
    axes[1].set_title("Uniform Terrain (w = 1.0): Runtime Speedup (N = 500)")
    axes[1].set_xlabel("Obstacle Density (%)")
    axes[1].set_ylabel("Speedup Factor (Higher = Faster than Dijkstra)")
    axes[1].set_xticks([0, 10, 20, 30, 40])
    axes[1].grid(True, linestyle="--", alpha=0.4)
    axes[1].legend(frameon=True)

    plt.tight_layout()
    plt.savefig("fig4_uniform_scaling.png", dpi=300, bbox_inches="tight")
    plt.close()

print(f"Parsed {csv_file} and generated all PNG figures successfully.")