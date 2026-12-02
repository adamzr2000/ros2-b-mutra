#!/usr/bin/env python3
"""
Resources of the attestation sidecar per robot, by number of robots, in the
continuous phase (resources.csv of experiment_attestation_protocol.py, one
sample per second per sidecar). Panels: CPU (% of one core); peak memory in
use (MB: the highest Go heap live after a garbage collection, per sidecar,
memory.csv), when the runs have it; network traffic (KB/s received and sent; the collector's counters
are cumulative, so a sidecar's rate is its last value over the sampled
time). The resident memory of resources.csv is not plotted: it also holds
garbage not yet collected, so it varies with when the garbage collector
runs (lower at 100 robots, where it runs more often).

Per run: the mean over all sidecars; bars: the mean of the per-run values,
error bars: their std (the run is the unit: per-second samples are not
independent). The SECaaS is left out: in continuous operation it does not
judge rounds (its load is given in the text).

    python3 attestation_protocol_resources.py [--phase continuous|bootstrap] [--data DIR]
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
ITERQ = 1
FONT_SCALE = 1.8
BAR_W = 0.55
EDGE = plot_style.LINE["blue"]
FILL = plot_style.FILL["blue"]
HATCH_SENT = "///"          # sent traffic: same blue, hatched (readable in grayscale print)
METRICS = ["cpu", "mem", "rx", "tx"]   # mem: Go heap in use (memory.csv), NaN without it


def run_values(run):
    """{metric: mean over the sidecars} of one run; rx, tx in KB/s."""
    cpu, mem = defaultdict(list), defaultdict(list)
    first, last = {}, {}
    for r in run.csv("resources.csv"):
        c = r["container"]
        if not c.endswith("-sidecar"):
            continue
        cpu[c].append(num(r["cpu_percent"]))          # % of one core
        t = int(r["t_ms"])
        first.setdefault(c, t)
        last[c] = (t, num(r["net_rx_kb"]), num(r["net_tx_kb"]))
    # The collector counts KiB (1024 bytes): converted to KB (1000 bytes).
    rates = {c: (rx * 1.024 / ((t - first[c]) / 1000), tx * 1.024 / ((t - first[c]) / 1000))
             for c, (t, rx, tx) in last.items() if t > first[c]}
    if (run.path / "memory.csv").exists():
        for r in run.csv("memory.csv"):
            if int(r["gc_cycles"]) > 0:                # the live heap is known after the first collection
                mem[r["robot"]].append(num(r["heap_live_mb"]))
    return {"cpu": np.mean([np.mean(v) for v in cpu.values()]),
            # peak per sidecar: the live heap is read at each garbage collection, so its mean depends on
            # whether a collection fell while the evidence buffer was in use; its peak does not
            "mem": np.mean([np.max(v) for v in mem.values()]) if mem else np.nan,
            "rx": np.mean([v[0] for v in rates.values()]),
            "tx": np.mean([v[1] for v in rates.values()])}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--phase", choices=["continuous", "bootstrap"], default="continuous")
    args, _ = p.parse_known_args()
    data = plot_data.Data("attestation-protocol")
    stats = {}                      # N -> metric -> (mean, std over runs)
    for name, runs in data.conditions(args.phase).items():
        if plot_data.field(name, "SSP") != SSP_MS or plot_data.field(name, "K") != ITERQ:
            continue
        per_run = [run_values(r) for r in runs]
        stats[plot_data.field(name, "N")] = {
            m: (np.mean([v[m] for v in per_run]),
                np.std([v[m] for v in per_run], ddof=1) if len(per_run) > 1 else 0.0) for m in METRICS}
    if not stats:
        raise SystemExit(f"no {args.phase} runs at SSP {SSP_MS} ms")
    n_values = sorted(stats)
    with_mem = all(not np.isnan(stats[n]["mem"][0]) for n in n_values)
    letters = iter("abc")
    cols = [(f"({next(letters)}) CPU (% of one core)", "cpu", 2)]
    if with_mem:
        cols.append((f"({next(letters)}) Peak memory in use (MB)", "mem", 1))
    net = next(letters)
    cols += [(f"({net}) Received (KB/s)", "rx", 2), (f"({net}) Sent (KB/s)", "tx", 2)]
    pm = lambda v, d: f"{v[0]:.{d}f} ± {v[1]:.{d}f}"
    plot_data.table("Sidecar resources per robot: mean ± SD over runs", ["N"] + [c[0] for c in cols],
                    [[n] + [pm(stats[n][m], d) for _, m, d in cols] for n in n_values])
    if not with_mem:
        print("(no memory.csv in every run: memory panel left out)")

    plot_style.apply(FONT_SCALE)
    panels = 3 if with_mem else 2
    fig, axes = plt.subplots(1, panels, figsize=(4.8 * panels, 4.4))
    x = np.arange(len(n_values))

    def bars(ax, metric, offset, width, hatch=None, label=None):
        vals = [stats[n][metric][0] for n in n_values]
        errs = [stats[n][metric][1] for n in n_values]
        ax.bar(x + offset, vals, width, color=FILL, edgecolor=EDGE, linewidth=plot_style.BAR_LW, hatch=hatch,
               label=label, zorder=3)
        ax.errorbar(x + offset, vals, yerr=errs, fmt="none", color="black", capsize=3, linewidth=1.0, zorder=4)
        return max(v + e for v, e in zip(vals, errs))

    tops = [bars(axes[0], "cpu", 0, BAR_W)] + ([bars(axes[1], "mem", 0, BAR_W)] if with_mem else [])
    w = BAR_W / 2
    tops.append(max(bars(axes[-1], "rx", -w / 2, w, label="Received"),
                    bars(axes[-1], "tx", w / 2, w, hatch=HATCH_SENT, label="Sent")))
    ylabels = ["CPU usage (% of one core)"] + (["Peak memory in use (MB)"] if with_mem else []) + ["Network traffic (KB/s)"]
    for ax, top, ylabel in zip(axes, tops, ylabels):
        ax.set_ylim(0, top * 1.18)
        ax.yaxis.set_major_locator(MaxNLocator(4))
        ax.set_xticks(x, [str(n) for n in n_values])
        ax.set_xlabel("Number of robots (N)")
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", **plot_style.GRID_KW)
        ax.tick_params(axis="both", **plot_style.TICK_KW)
        ax.set_axisbelow(True)
    axes[-1].legend(loc="upper left", frameon=True, fancybox=False, edgecolor="black",
                   fontsize=plt.rcParams["legend.fontsize"] * 0.9, handlelength=1.2)
    fig.tight_layout(w_pad=1.5)
    for ax, letter in zip(axes, "abc"):                  # panel letters, below the x-axis label
        ax.text(0.5, -0.27, f"({letter})", transform=ax.transAxes, ha="center", va="top")
    data.save(fig, "attestation_protocol_resources" + ("" if args.phase == "continuous" else "_bootstrap"))


if __name__ == "__main__":
    main()
