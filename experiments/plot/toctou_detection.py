#!/usr/bin/env python3
"""
TOCTOU: share of tamper-run-restore attacks detected against the attack
duration in measurement periods (tau / SSP), for the fixed and the
exponential (random) measurement delay (experiment_toctou.py, trials.csv of
<mode>-SSP<ms>/run*, complete trials only). Points: detected share with its
95 % Wilson interval. Theory: 1 - exp(-tau/SSP) for the exponential delay;
for the fixed delay, nothing before tau = SSP and everything after.

POOL_SSP pools the SSPs of a mode (the result depends on tau / SSP only).
With a single SSP, the top axis gives the attack duration in seconds.

    python3 toctou_detection.py [--data DIR]
"""

import math
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.ticker
import numpy as np

import plot_data
import plot_style

FONT_SCALE = 1.6
POOL_SSP = True
C_MODE = {"fixed": "#C97A2B", "exp": "#2E72B8"}
LABEL = {"fixed": "fixed interval", "exp": "random interval"}
MARKER = {"fixed": "s", "exp": "o"}
X_LIM = (0.03, 3)


def wilson(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def main():
    data = plot_data.Data("toctou")
    points = defaultdict(lambda: defaultdict(list))     # (mode, ssp or None) -> ratio -> [detected]
    ssps = set()
    for name, runs in data.conditions().items():
        mode, ssp = name.split("-")[0], plot_data.field(name, "SSP")
        ssps.add(ssp)
        for run in runs:
            for t in run.csv("trials.csv"):
                if t["complete"] == "1":
                    points[(mode, None if POOL_SSP else ssp)][float(t["ratio"])].append(int(t["detected"]))
    if not points:
        raise SystemExit("no TOCTOU trials")

    plot_style.apply(FONT_SCALE)
    fig, ax = plt.subplots(figsize=(8, 5))
    x = np.logspace(np.log10(X_LIM[0]), np.log10(X_LIM[1]), 200)
    ax.plot(x, 1 - np.exp(-x), color=C_MODE["exp"], lw=1.2, ls="--", label="theory, random interval")
    ax.plot([X_LIM[0], 1, 1, X_LIM[1]], [0, 0, 1, 1], color=C_MODE["fixed"], lw=1.2, ls="--",
            label="theory, fixed interval")
    keys = sorted(points, key=lambda k: (k[0] != "exp", k[1] or 0))
    shown = {}                       # curve -> ratio -> "k/n = rate [95% CI]"
    for i, (mode, ssp) in enumerate(keys):
        by_ratio = points[(mode, ssp)]
        r = sorted(by_ratio)
        n = [len(by_ratio[q]) for q in r]
        k = [sum(by_ratio[q]) for q in r]
        rate = [a / b for a, b in zip(k, n)]
        lo, hi = zip(*(wilson(a, b) for a, b in zip(k, n)))
        shift = 1.06 ** (i - (len(keys) - 1) / 2)           # side by side on the log axis
        what = LABEL[mode] + ("" if ssp is None else f", SSP {ssp / 1000:g} s")
        ax.errorbar([q * shift for q in r], rate, yerr=[np.subtract(rate, lo), np.subtract(hi, rate)],
                    color=C_MODE[mode], marker=MARKER[mode], ms=7, lw=0, elinewidth=1.2, capsize=3,
                    label=f"{what} (n = {min(n)} per point)")
        shown[what] = {q: f"{a}/{b} = {a / b:.0%} [{l:.0%}, {h:.0%}]" for q, a, b, l, h in zip(r, k, n, lo, hi)}

    ratios = sorted({q for row in shown.values() for q in row})
    plot_data.table("Detected attacks: detected/trials = share [95% Wilson interval]",
                    ["Duration (SSP)"] + list(shown) + ["Theory, random", "Theory, fixed"],
                    [[f"{q:g}"] + [shown[c].get(q, "-") for c in shown]
                     + [f"{1 - np.exp(-q):.0%}", "100%" if q >= 1 else "0%"] for q in ratios])

    ax.set_xscale("log")
    ax.set_xlim(*X_LIM)
    ax.set_ylim(-0.03, 1.03)
    ax.set_xlabel("Attack duration (in measurement periods)")
    ax.set_ylabel("Detected attacks")
    ticks = sorted({q for by_ratio in points.values() for q in by_ratio})
    ax.set_xticks(ticks, [f"{q:g}" for q in ticks])
    ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0))
    if len(ssps) == 1:
        ssp_s = next(iter(ssps)) / 1000
        top = ax.secondary_xaxis("top", functions=(lambda v: v * ssp_s, lambda v: v / ssp_s))
        top.set_xticks([q * ssp_s for q in ticks], [f"{q * ssp_s:g}" for q in ticks])
        top.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
        top.set_xlabel(f"Attack duration (s), SSP = {ssp_s:g} s")
    ax.grid(axis="both", **plot_style.GRID_KW)
    ax.tick_params(axis="both", **plot_style.TICK_KW)
    ax.legend(fontsize="x-small", loc="upper left", frameon=False)
    fig.tight_layout()
    data.save(fig, "toctou_detection")


if __name__ == "__main__":
    main()
