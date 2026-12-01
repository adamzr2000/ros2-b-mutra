#!/usr/bin/env python3
"""
What attestation adds to the blockchain by number of robots, one line per
IterQ K, the idle chain dashed (experiment_blockchain_impact.py, SSP 10 s).

  left   growth (MB/day): STORAGE = "blocks", the bytes of the blocks of the
         window (the ledger, exact); "db", the growth of a validator's database
         over the window (mean of the validators: what a node stores, with
         receipts and state, but noisy over short windows: compaction)
  right  validator CPU (%), mean over the window and the validators

    python3 blockchain_impact.py [--data DIR]
"""

from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_data
import plot_style
from plot_data import num

SSP_MS = 10000
STORAGE = "blocks"
FONT_SCALE = 1.8
LINEWIDTH, MARKERSIZE = 2.0, 8
STYLES = {1: ("#B89CDC", "o"), 5: ("#7A63B8", "s"), 10: ("#52408A", "^")}
C_IDLE = "gray"


def run_values(run):
    """(MB/day of STORAGE, validator CPU %, MB/day of the other storage measure)."""
    m = run.meta
    per_day = 86400 / m["window_measured_s"] / 1e6
    start, end = m["validator_db_bytes_start"], m["validator_db_bytes_end"]
    db = np.mean([end[v] - start[v] for v in start]) * per_day
    blocks = sum(num(b["size_bytes"]) for b in run.csv("blocks.csv")) * per_day
    cpu = np.mean([num(r["cpu_percent"]) for r in run.csv("validators.csv")])
    return (db, cpu, blocks) if STORAGE == "db" else (blocks, cpu, db)


def main():
    data = plot_data.Data("blockchain-impact")
    lines = defaultdict(dict)       # condition -> N -> (MB/day, CPU %)
    for name, runs in data.conditions().items():
        if plot_data.field(name, "SSP") != SSP_MS:
            continue
        cond = name.rsplit("-", 1)[1]
        vals = [run_values(r) for r in runs]
        lines[cond][plot_data.field(name, "N")] = tuple(np.mean(vals, axis=0))
    if not lines:
        raise SystemExit(f"no runs at SSP {SSP_MS} ms")
    for cond in sorted(lines, key=lambda c: (c != "idle", c)):
        other = "db" if STORAGE == "blocks" else "blocks"
        print(f"{cond:5s} " + "  ".join(f"N={n}: {v[0]:.1f} MB/day ({v[0] * 365 / 1000:.2f} GB/yr), "
                                        f"{other} {v[2]:.1f} MB/day, CPU {v[1]:.1f}%"
                                        for n, v in sorted(lines[cond].items())))

    plot_style.apply(FONT_SCALE)
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.2))
    ylabels = ["Storage growth (MB/day)" if STORAGE == "db" else "Ledger growth (MB/day)", "Validator CPU (%)"]
    conds = sorted(lines, key=lambda c: (c == "idle", int(c[1:]) if c != "idle" else 0))
    for i, ax in enumerate(axes):
        for cond in conds:
            by_n = lines[cond]
            ns = sorted(by_n)
            ys = [by_n[n][i] for n in ns]
            if cond == "idle":
                ax.plot(ns, ys, color=C_IDLE, linewidth=1.4, linestyle="--", label="Idle", zorder=2)
                continue
            k = int(cond[1:])
            color, marker = STYLES.get(k, ("black", "x"))
            ax.plot(ns, ys, color=color, marker=marker, markersize=MARKERSIZE, markeredgecolor="none",
                    linewidth=LINEWIDTH, label=f"IterQ = {k}", zorder=3)
        all_n = sorted({n for by_n in lines.values() for n in by_n})
        ax.set_xticks(all_n, [str(n) for n in all_n])
        ax.set_xlabel("Number of robots (N)")
        ax.set_ylabel(ylabels[i])
        ax.set_ylim(0, None)
        ax.grid(True, **plot_style.GRID_KW)
        ax.tick_params(axis="both", **plot_style.TICK_KW)
    axes[0].legend(loc="upper left", frameon=True, fancybox=False, edgecolor="black",
                   fontsize=plt.rcParams["axes.labelsize"] * 0.8)
    fig.tight_layout()
    data.save(fig, "blockchain_impact")


if __name__ == "__main__":
    main()
