#!/usr/bin/env python3
"""
Mission progress over time: the distance the swarm centroid has travelled
toward the goal (along_track of formation.csv, experiment_tamper_impact.py),
one run per scenario (the attack scenarios: the run whose ife_compromise is
closest to the mean; the baseline: run01), at SSP 10 s, as the other
tamper-impact figures. Arrows: the attack and the isolation of the robot.

Unmitigated, the spinning robot holds the swarm back and the mission is not
completed; mitigated, the swarm resumes after the isolation and arrives late
by about the time to detection. Arrival: progress reaches 99% of the route.

    python3 tamper_impact_progress.py [--data DIR]
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.ticker import MultipleLocator

import plot_data
import plot_style

FONT_SCALE = 1.8
LW = 2.6
ARRIVED = 0.99
SSP_MS = 10000
C_BASELINE = plot_style.LINE["grey"]
C_UNMITIGATED = plot_style.LINE["orange"]
C_MITIGATED = plot_style.LINE["blue"]

DATA = plot_data.Data("tamper-impact")


def representative(runs):
    """The run whose ife_compromise is closest to the mean (run01 without it)."""
    vals = [r.json("metrics.json").get("ife_compromise") for r in runs]
    if any(v is None for v in vals):
        return min(runs, key=lambda r: str(r.path))
    return runs[int(np.argmin([abs(v - np.mean(vals)) for v in vals]))]


def main():
    conds = DATA.conditions()
    lines = []                       # (label, run, color, style)
    if "baseline" in conds:
        lines.append(("No attack (baseline)", representative(conds["baseline"]), C_BASELINE, "--"))
    for scenario, color in (("Unmitigated", C_UNMITIGATED), ("Mitigated", C_MITIGATED)):
        name = f"{scenario.lower()}-SSP{SSP_MS}"
        if name in conds:
            lines.append((scenario, representative(conds[name]), color, "-"))
    if not lines:
        raise SystemExit("no tamper-impact runs")

    rows, base_arrival = [], None
    attack_at = isolated_at = None
    plot_style.apply(FONT_SCALE)
    fig, ax = plt.subplots(figsize=(7.5, 4.6))
    for label, run, color, ls in lines:
        m = run.json("metrics.json")
        df = pd.read_csv(run.path / "formation.csv")
        t, along = df["t_rel_s"].values, df["along_track"].values
        goal = m["goal_distance_m"]
        hit = np.nonzero(along >= ARRIVED * goal)[0]
        arrival = float(t[hit[0]]) if hit.size else None
        if label.startswith("No attack"):
            base_arrival = arrival
        rows.append([label, str(run.path).split("tamper-impact/")[-1],
                     m.get("t_inject_s") or "-", m.get("t_detect_s") or "-",
                     f"{arrival:.1f}" if arrival else "not reached",
                     f"{arrival - base_arrival:+.1f}" if arrival and base_arrival and arrival != base_arrival else "-",
                     f"{m['progress_pct']:.1f}%"])
        ax.plot(t, along, color=color, ls=ls, lw=LW if ls == "-" else 2.2, label=label, zorder=3)
        if m.get("t_inject_s"):
            attack_at = (m["t_inject_s"], np.interp(m["t_inject_s"], t, along))
        if m.get("mitigation") and m.get("t_detect_s"):
            isolated_at = (m["t_detect_s"], np.interp(m["t_detect_s"] - 0.2, t, along))
    ax.set_xlim(0, max(float(pd.read_csv(r.path / "formation.csv")["t_rel_s"].iloc[-1]) for _, r, _, _ in lines))
    goal_m = lines[0][1].json("metrics.json")["goal_distance_m"]
    ax.axhline(goal_m, color="black", ls=":", lw=1.2, zorder=2)
    ax.text(395, goal_m + 0.6, "Goal", ha="right", va="bottom", fontsize=plt.rcParams["legend.fontsize"] * 0.9)
    ax.set_ylim(0, 66)
    ax.yaxis.set_major_locator(MultipleLocator(20))
    ax.xaxis.set_major_locator(MultipleLocator(100))
    ax.set_xlabel("Mission time (s)")
    ax.set_ylabel("Distance travelled (m)")
    ax.grid(True, **plot_style.GRID_KW)
    ax.tick_params(axis="both", **plot_style.TICK_KW)
    ax.set_axisbelow(True)
    # Attack and isolation, labelled on the curve (the attack is the same for both attacked runs).
    arrow = dict(arrowstyle="-|>", color="black", lw=0.9, mutation_scale=9)
    label_fs = plt.rcParams["legend.fontsize"] * 0.9
    if attack_at:
        ax.annotate("Attack", xy=attack_at, xytext=(attack_at[0] - 30, attack_at[1] + 8), ha="center",
                    va="bottom", fontsize=label_fs, arrowprops=dict(**arrow, shrinkB=1))
    if isolated_at:
        ax.annotate("Robot 3 isolated", xy=isolated_at, xytext=(isolated_at[0] + 30, isolated_at[1] - 9),
                    ha="left", va="center", fontsize=label_fs, arrowprops=dict(**arrow, shrinkB=1))
    ax.legend(loc="upper left", bbox_to_anchor=(0, 0.89), frameon=True, fancybox=False, edgecolor="black",
              fontsize=plt.rcParams["legend.fontsize"] * 0.9, handlelength=1.8)
    fig.tight_layout()
    DATA.save(fig, "tamper_impact_progress")
    plot_data.table(f"Mission progress (arrival: {ARRIVED:.0%} of the route)",
                    ["Scenario", "Run", "Attack (s)", "Detection (s)", "Arrival (s)", "Delay (s)", "Progress"], rows)


if __name__ == "__main__":
    main()
