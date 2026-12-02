#!/usr/bin/env python3
"""
Attestation load on the blockchain (experiment_blockchain_impact.py, SSP 10 s).

Top: throughput, attestations per second (rounds opened, one Prove and the
jury's Votes each, over the measured window; mean over runs) by number of
robots, one bar per IterQ K.
Bottom: block size over time at the largest N (run01; moving average over
SMOOTH_BLOCKS blocks: Proves and Votes fall in alternate blocks, so single
blocks jitter), one line per IterQ, and the idle chain (no attestation) dashed. QBFT seals a block every
period whatever the load: attestation makes the blocks bigger, not more.

    python3 blockchain_impact_throughput.py [--data DIR]
"""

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
LINEWIDTH = 2.4
# Same blue ramp as blockchain_impact.py: dark (IterQ 1) to light (IterQ 10).
COLORS = {1: "#0B3C7A", 5: "#2C7FB8", 10: "#7FB2DC"}
C_IDLE = plot_style.LINE["grey"]
SMOOTH_BLOCKS = 10                  # 20 s at a 2 s block period


def throughput(run):
    """Attestations per second in the measured window."""
    return len(run.csv("rounds.csv")) / run.meta["window_measured_s"]


def block_sizes(run):
    """(seconds since the window start, size of each block in KB)."""
    rows = sorted(run.csv("blocks.csv"), key=lambda b: int(b["block"]))
    t = np.array([int(b["timestamp"]) for b in rows], dtype=float)
    return t - t[0], np.array([num(b["size_bytes"]) for b in rows]) / 1000


def smooth(t, kb):
    """Moving average over SMOOTH_BLOCKS blocks (full windows only)."""
    w = SMOOTH_BLOCKS
    return t[w - 1:], np.convolve(kb, np.ones(w) / w, mode="valid")


def main():
    data = plot_data.Data("blockchain-impact")
    tput = defaultdict(dict)            # K -> N -> attestations/s
    runs_at = {}                        # (K or "idle", N) -> runs
    for name, runs in data.conditions().items():
        if plot_data.field(name, "SSP") != SSP_MS:
            continue
        cond, n = name.rsplit("-", 1)[1], plot_data.field(name, "N")
        k = "idle" if cond == "idle" else int(cond[1:])
        runs_at[(k, n)] = runs
        if k != "idle":
            tput[k][n] = np.mean([throughput(r) for r in runs])
    ks = sorted(tput)
    if not ks:
        raise SystemExit(f"no runs at SSP {SSP_MS} ms")
    ns = sorted({n for by_n in tput.values() for n in by_n})
    n_max = ns[-1]

    plot_data.table("Throughput (attestations/s)", ["N"] + [f"IterQ {k}" for k in ks],
                    [[n] + [f"{tput[k][n]:.2f}" if n in tput[k] else "-" for k in ks] for n in ns])
    sizes = {k: block_sizes(runs_at[(k, n_max)][0]) for k in ks + ["idle"] if (k, n_max) in runs_at}
    plot_data.table(f"Block size at N = {n_max} (KB)", ["Condition", "Blocks", "Median", "Min", "Max"],
                    [[f"IterQ {k}" if k != "idle" else "Idle", len(s), f"{np.median(s):.1f}",
                      f"{s.min():.1f}", f"{s.max():.1f}"] for k, (_, s) in sizes.items()])

    plot_style.apply(FONT_SCALE)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.5, 8.0))

    x = np.arange(len(ns))
    w = 0.8 / len(ks)
    for i, k in enumerate(ks):
        c = COLORS.get(k, "black")
        ax1.bar(x + (i - (len(ks) - 1) / 2) * w, [tput[k].get(n, 0) for n in ns], w,
                color=c, label=f"IterQ = {k}", zorder=3, **plot_style.BAR_KW)
    ax1.set_xticks(x, [str(n) for n in ns])
    ax1.set_xlabel("Number of robots (N)")
    ax1.set_ylabel("Throughput\n(attestations/s)")
    ax1.grid(axis="y", **plot_style.GRID_KW)

    for k in ks:
        if k in sizes:
            ax2.plot(*smooth(*sizes[k]), color=COLORS.get(k, "black"), linewidth=LINEWIDTH, label=f"IterQ = {k}", zorder=3)
    if "idle" in sizes:
        ax2.plot(*smooth(*sizes["idle"]), color=C_IDLE, linewidth=2.0, ls="--", label="No attestation", zorder=3)
    ax2.set_xlim(0, max(t[-1] for t, _ in sizes.values()))
    ax2.set_ylim(0, max(s.max() for _, s in sizes.values()) * 1.45)     # room for the legend
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel(f"Block size (KB)\nN = {n_max}")
    ax2.grid(True, **plot_style.GRID_KW)

    ax1.set_ylim(0, None)
    for ax in (ax1, ax2):
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.tick_params(axis="both", **plot_style.TICK_KW)
        ax.set_axisbelow(True)
    ax1.legend(loc="upper left", frameon=True, fancybox=False, edgecolor="black", handlelength=1.6)
    ax2.legend(loc="upper left", frameon=True, fancybox=False, edgecolor="black", handlelength=1.6, ncol=2,
               bbox_to_anchor=(0, 1.0))
    fig.tight_layout(h_pad=1.5)
    data.save(fig, "blockchain_impact_throughput")


if __name__ == "__main__":
    main()
