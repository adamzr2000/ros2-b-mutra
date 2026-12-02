#!/usr/bin/env python3
"""
TOCTOU: share of tamper-run-restore attacks detected by attack duration, for
the fixed and the random (exponential) measurement interval
(experiment_toctou.py, trials.csv of <mode>-SSP<ms>/run*, complete trials
only, runs pooled). The attacker tampers right after a measurement and
restores the code after the attack duration.

Drawn: the durations shorter than the SSP, the ones an attacker who knows a
fixed schedule picks (with the fixed interval it is never caught; with the
random one it can be, however short the attack). With --all, also the longer
durations (the fixed interval catches all of them). Bars: detected share,
labelled. The theory (random: 1 - exp(-duration / SSP)) is printed, not drawn.

    python3 toctou_detection.py [--all] [--data DIR]
"""

import argparse
import math
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import PercentFormatter

import plot_data
import plot_style

FONT_SCALE = 1.8
BAR_W = 0.38
MODES = [("fixed", "Fixed interval", "orange"), ("exp", "Random interval", "blue")]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--all", action="store_true", help="also the durations from the SSP on")
    args, _ = p.parse_known_args()
    data = plot_data.Data("toctou")
    detected = defaultdict(lambda: defaultdict(list))   # mode -> duration (s) -> [0/1]
    ssps = set()
    for name, runs in data.conditions().items():
        mode = name.split("-")[0]
        ssps.add(plot_data.field(name, "SSP"))
        for run in runs:
            for t in run.csv("trials.csv"):
                if t["complete"] == "1":
                    detected[mode][int(t["tau_ms"]) / 1000].append(int(t["detected"]))
    if not detected:
        raise SystemExit("no TOCTOU trials")
    if len(ssps) != 1:
        raise SystemExit(f"one SSP expected, found {sorted(ssps)}")
    ssp_s = ssps.pop() / 1000
    measured = sorted({d for by_d in detected.values() for d in by_d})
    theory = {d: 1 - math.exp(-d / ssp_s) for d in measured}
    share_of = {m: {d: np.mean(detected[m][d]) if detected[m][d] else np.nan for d in measured} for m, _, _ in MODES}

    plot_data.table(f"Detected attacks (SSP = {ssp_s:g} s)",
                    ["Duration (s)"] + [f"{label} (detected/trials)" for _, label, _ in MODES] + ["Theory, random"],
                    [[f"{d:g}"] + [f"{sum(detected[m][d])}/{len(detected[m][d])} = {share_of[m][d]:.0%}"
                                   for m, _, _ in MODES] + [f"{theory[d]:.0%}"]
                     for d in measured])
    durations = measured if args.all else [d for d in measured if d < ssp_s]
    share = {m: [share_of[m][d] for d in durations] for m, _, _ in MODES}

    plot_style.apply(FONT_SCALE)
    fig, ax = plt.subplots(figsize=(7.5, 4.4))
    x = np.arange(len(durations))
    for j, (m, label, color) in enumerate(MODES):
        offset = (j - 0.5) * BAR_W
        ax.bar(x + offset, share[m], BAR_W, color=plot_style.LINE[color], label=label, zorder=3,
               **plot_style.BAR_KW)
        for xi, v in zip(x + offset, share[m]):           # value on each bar (an empty bar is a measured 0%)
            ax.text(xi, v + 0.01, f"{v:.0%}", ha="center", va="bottom", color=plot_style.LINE[color],
                    fontsize=plt.rcParams["legend.fontsize"] * 0.85)
    ax.set_xticks(x, [f"{d:g}" for d in durations])
    ax.set_xlabel("Attack duration (s)")
    ax.set_ylabel("Detected attacks")
    top = max(max(v for v in share[m] if not np.isnan(v)) for m, _, _ in MODES)
    ax.set_ylim(0, 1.1 if top > 0.6 else 0.5)
    ax.set_yticks(np.linspace(0, 1, 6) if top > 0.6 else np.linspace(0, 0.5, 6))
    ax.yaxis.set_major_formatter(PercentFormatter(1.0))
    ax.grid(axis="y", **plot_style.GRID_KW)
    ax.tick_params(axis="both", **plot_style.TICK_KW)
    ax.set_axisbelow(True)
    ax.legend( loc="upper left", frameon=True, fancybox=False, edgecolor="black",
              fontsize=plt.rcParams["legend.fontsize"] * 0.9, handlelength=1.4)
    fig.tight_layout()
    data.save(fig, "toctou_detection" + ("_all" if args.all else ""))


if __name__ == "__main__":
    main()
