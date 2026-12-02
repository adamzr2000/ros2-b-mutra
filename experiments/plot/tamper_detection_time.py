#!/usr/bin/env python3
"""
Time to detection by SSP (experiment_tamper_detection.py: latency_ms of the
detected trials of tamper-detection/SSP<ms>/run*): the time from tampering
to the failure verdict on chain, in the worst case (tampering right after a
measurement). Bars: mean; error bars: min-max over the trials.

With --with-impact, a line on a second axis: the formation error integrated
from the attack to the isolation of the robot (experiment_tamper_impact.py:
ife_compromise of tamper-impact/mitigated-SSP<ms>/run*/metrics.json; mean),
at the SSPs with a mitigated scenario.

    python3 tamper_detection_time.py [--with-impact] [--data DIR]
"""

import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import MaxNLocator

import plot_data
import plot_style

FONT_SCALE = 1.8
C_TTD = plot_style.LINE["blue"]
C_IFE = plot_style.LINE["orange"]
BAR_W = 0.5


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--with-impact", action="store_true",
                   help="add the formation error until isolation (tamper-impact) on a second axis")
    args, _ = p.parse_known_args()
    detection = plot_data.Data("tamper-detection")
    ttd_raw = {}
    for name, runs in detection.conditions().items():
        ttd_raw[plot_data.field(name, "SSP") / 1000] = [int(t["latency_ms"]) / 1000 for r in runs
                                                         for t in r.csv("trials.csv") if t["detected"] == "1"]
    ssps = sorted(ttd_raw, reverse=True)          # high -> low
    if not ssps:
        raise SystemExit("no tamper-detection trials")
    means = np.array([np.mean(ttd_raw[s]) for s in ssps])
    lows = np.array([min(ttd_raw[s]) for s in ssps])
    highs = np.array([max(ttd_raw[s]) for s in ssps])

    ife = {}
    if args.with_impact:
        impact = plot_data.Data("tamper-impact")
        for name, runs in impact.conditions().items():
            if name.startswith("mitigated-"):
                ife[plot_data.field(name, "SSP") / 1000] = np.mean([r.json("metrics.json")["ife_compromise"]
                                                                    for r in runs])
        detection.synthetic |= impact.synthetic

    headers = ["SSP (s)", "Trials", "Mean (s)", "Min (s)", "Max (s)"] + (["Formation error (m·s)"] if args.with_impact else [])
    plot_data.table("Time to detection" + (" and formation error until isolation" if args.with_impact else ""),
                    headers,
                    [[f"{s:g}", len(ttd_raw[s]), f"{m:.2f}", f"{lo:.2f}", f"{hi:.2f}"]
                     + ([f"{ife[s]:.2f}" if s in ife else "-"] if args.with_impact else [])
                     for s, m, lo, hi in zip(ssps, means, lows, highs)])

    plot_style.apply(FONT_SCALE)
    fig, ax = plt.subplots(figsize=(7.0, 4.2))
    x = np.arange(len(ssps))
    ax.bar(x, means, width=BAR_W, color=C_TTD, zorder=3, **plot_style.BAR_KW)
    ax.errorbar(x, means, yerr=[means - lows, highs - means], fmt="none", color="black", capsize=4,
                linewidth=1.2, zorder=4)
    ax.set_xticks(x, [f"{s:g}" for s in ssps])
    ax.set_xlabel("Measurement period, SSP (s)")
    ax.set_ylabel("Time to detection (s)")
    ax.set_ylim(0, highs.max() * 1.12)
    ax.yaxis.set_major_locator(MaxNLocator(5))
    ax.grid(axis="y", **plot_style.GRID_KW)
    ax.tick_params(axis="both", **plot_style.TICK_KW)
    ax.set_axisbelow(True)

    if args.with_impact and ife:
        ax2 = ax.twinx()
        xs = [i for i, s in enumerate(ssps) if s in ife]
        ax2.plot(xs, [ife[ssps[i]] for i in xs], color=C_IFE, linewidth=2.0, marker="o", markersize=8, zorder=4)
        ax2.set_ylabel("Cum. formation error (m·s)", color=C_IFE)
        ax2.tick_params(axis="y", colors=C_IFE, **plot_style.TICK_KW)
        ax2.set_ylim(0, max(ife.values()) * 2.4)
        ax2.spines["right"].set_color(C_IFE)
        ax.set_ylabel("Time to detection (s)", color=C_TTD)
        ax.tick_params(axis="y", colors=C_TTD)

    fig.tight_layout()
    detection.save(fig, "tamper_detection_time" + ("_with_impact" if args.with_impact else ""))


if __name__ == "__main__":
    main()
