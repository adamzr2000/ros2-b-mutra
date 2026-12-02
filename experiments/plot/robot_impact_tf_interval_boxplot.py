#!/usr/bin/env python3
"""
Boxplot of the robot's /tf inter-arrival time per condition: without
attestation and at each SSP (experiment_robot_impact.py: arrivals.csv, the
monotonic receive time of each message, all runs pooled). Boxes: quartiles
and median; whiskers: 1st-99th percentile (stable, unlike the min and max,
which one message sets); no individual outliers. Same boxes at the same
height: the sidecar's memory reads do not disturb the robot.

The robot and its sidecar share one CPU core in every condition (worst case;
meta.json "cores").

    python3 robot_impact_tf_interval_boxplot.py [--data DIR]
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_data
import plot_style

FONT_SCALE = 1.8
WHISKERS = (1, 99)                      # percentiles
# One colour for the attestation conditions (the x labels name them), grey for the reference.
# Solid boxes like the bars of the other figures, median in white.
STYLE_BASE = plot_style.LINE["grey"]
STYLE_SSP = plot_style.LINE["blue"]


def intervals_ms(runs):
    parts = []
    for run in runs:
        t = np.array(sorted(int(r["t_recv_ns"]) for r in run.csv("arrivals.csv")), dtype=np.int64)
        iv = np.diff(t) / 1e6
        parts.append(iv[iv > 0])
    return np.concatenate(parts) if parts else np.array([])


def ssp_label(ms):
    return f"{ms / 1000:g} s"


def main():
    data = plot_data.Data("robot-impact")
    conds = data.conditions()
    if "baseline" not in conds:
        raise SystemExit("no baseline runs")
    ssps = sorted((plot_data.field(n, "SSP") for n in conds if n.startswith("SSP")), reverse=True)

    groups = [("No\nattestation", intervals_ms(conds["baseline"]), STYLE_BASE)]
    for ssp in ssps:
        groups.append((ssp_label(ssp), intervals_ms(conds[f"SSP{ssp}"]), STYLE_SSP))
    rows = []
    for label, iv, _ in groups:
        q = np.percentile(iv, [WHISKERS[0], 25, 50, 75, WHISKERS[1]])
        rows.append([label.replace("\n", " "), f"{iv.size:,}"] + [f"{v:.3f}" for v in q])
    plot_data.table("/tf inter-arrival time (ms)",
                    ["Condition", "Intervals", f"p{WHISKERS[0]}", "p25", "p50", "p75", f"p{WHISKERS[1]}"], rows)

    plot_style.apply(FONT_SCALE)
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    bp = ax.boxplot([iv for _, iv, _ in groups], whis=WHISKERS, showfliers=False, widths=0.55,
                    patch_artist=True,
                    whiskerprops=dict(linewidth=1.2), capprops=dict(linewidth=1.2))
    for i, (_, _, color) in enumerate(groups):           # box, whiskers and caps in one colour
        bp["boxes"][i].set(facecolor=color, edgecolor=color, linewidth=1.2)
        for part in bp["whiskers"][2 * i:2 * i + 2] + bp["caps"][2 * i:2 * i + 2]:
            part.set(color=color)
        bp["medians"][i].set(color="white", linewidth=2.2)
    ax.set_xticks(range(1, len(groups) + 1), [g[0] for g in groups])
    ax.set_xlabel("Measurement period (SSP)")
    ax.set_ylabel("Inter-arrival time (ms)")
    ax.grid(axis="y", **plot_style.GRID_KW)
    ax.tick_params(axis="both", **plot_style.TICK_KW)
    ax.set_axisbelow(True)
    fig.tight_layout()
    data.save(fig, "robot_impact_tf_interval_boxplot")


if __name__ == "__main__":
    main()
