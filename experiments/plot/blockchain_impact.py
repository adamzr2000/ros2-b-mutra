#!/usr/bin/env python3
"""
Blockchain growth per year (GB) by number of robots, one line per IterQ K
(experiment_blockchain_impact.py, SSP 10 s): the bytes of the blocks of the
window (exact), extrapolated to a year. Per day and per month are printed. The idle chain (no attestation, the
blocks QBFT seals every period) is not drawn: it is constant (~36 MB/day at
every N) and included in every value; it is printed.

With --cpu, a second panel: validator CPU (%), mean over the window and the
validators. Left out by default: at low load Besu's own bursts (compaction,
garbage collection) dominate a 10-minute window.

Not plotted: the validators' database growth (meta.json). It also holds
receipts and state, but RocksDB writes and compacts in bursts, so a
10-minute window over- or under-counts it.

    python3 blockchain_impact.py [--cpu] [--data DIR]
"""

import argparse
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import MaxNLocator

import plot_data
import plot_style
from plot_data import num

SSP_MS = 10000
FONT_SCALE = 1.8
LINEWIDTH, MARKERSIZE = 3.2, 11
# One blue ramp, dark to light, a marker each: readable in colour and in grayscale.
STYLES = {1: ("#0B3C7A", "s"), 5: ("#2C7FB8", "o"), 10: ("#7FB2DC", "^")}


def run_values(run):
    """(ledger GB/year, validator CPU %)."""
    per_year = 365 * 86400 / run.meta["window_measured_s"] / 1e9
    ledger = sum(num(b["size_bytes"]) for b in run.csv("blocks.csv")) * per_year
    cpu = np.mean([num(r["cpu_percent"]) for r in run.csv("validators.csv")])
    return ledger, cpu


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cpu", action="store_true", help="add the validator CPU panel")
    args, _ = p.parse_known_args()
    data = plot_data.Data("blockchain-impact")
    lines = defaultdict(dict)       # condition -> N -> (GB/year, CPU %)
    for name, runs in data.conditions().items():
        if plot_data.field(name, "SSP") != SSP_MS:
            continue
        cond = name.rsplit("-", 1)[1]
        lines[cond][plot_data.field(name, "N")] = tuple(np.mean([run_values(r) for r in runs], axis=0))
    ks = sorted(int(c[1:]) for c in lines if c != "idle")
    if not ks:
        raise SystemExit(f"no runs at SSP {SSP_MS} ms")
    all_n = sorted({n for by_n in lines.values() for n in by_n})
    cols = [f"K{k}" for k in ks] + (["idle"] if "idle" in lines else [])
    names = {c: "Idle (not drawn)" if c == "idle" else f"IterQ {c[1:]}" for c in cols}
    titles = ["Blockchain growth\n(GB/year)"] + (["Validator CPU (%)"] if args.cpu else [])
    plot_data.table("Blockchain growth per day (MB) / month (GB) / year (GB)", ["N"] + [names[c] for c in cols],
                    [[n] + [f"{lines[c][n][0] * 1000 / 365:.0f} / {lines[c][n][0] / 12:.1f} / {lines[c][n][0]:.1f}"
                            if n in lines[c] else "-" for c in cols] for n in all_n])
    for i in range(1, len(titles)):
        plot_data.table(titles[i], ["N"] + [names[c] for c in cols],
                        [[n] + [f"{lines[c][n][i]:.1f}" if n in lines[c] else "-" for c in cols] for n in all_n])

    plot_style.apply(FONT_SCALE)
    fig, axes = plt.subplots(1, len(titles), figsize=(7.5 * len(titles), 4.2), squeeze=False)
    for i, ax in enumerate(axes[0]):
        for k in ks:
            by_n = lines[f"K{k}"]
            ns = sorted(by_n)
            color, marker = STYLES.get(k, ("black", "s"))
            ax.plot(ns, [by_n[n][i] for n in ns], color=color, marker=marker, markersize=MARKERSIZE,
                    markeredgecolor=color, linewidth=LINEWIDTH, label=f"IterQ = {k}",
                    zorder=3)
        ax.set_xticks(all_n, [str(n) for n in all_n])
        ax.set_xlabel("Number of robots (N)")
        ax.set_ylabel(titles[i])
        ax.set_ylim(0, None)
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.grid(True, **plot_style.GRID_KW)
        ax.tick_params(axis="both", **plot_style.TICK_KW)
    axes[0][0].legend(loc="upper left", frameon=True, fancybox=False, edgecolor="black",
                      fontsize=plt.rcParams["legend.fontsize"], handlelength=2.4)
    fig.tight_layout(w_pad=2.0)
    data.save(fig, "blockchain_impact" + ("_cpu" if args.cpu else ""))


if __name__ == "__main__":
    main()
