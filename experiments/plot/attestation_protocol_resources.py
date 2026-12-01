#!/usr/bin/env python3
"""
Resources of the attestation sidecar per robot, by number of robots, in the
continuous phase (resources.csv of experiment_attestation_protocol.py, one
sample per second per sidecar). Three panels: (a) CPU (vCPUs),
(b) RAM (MB) and (c) network traffic (KB/s received and sent; the
collector's counters are cumulative, so a sidecar's rate is its last value
over the sampled time).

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
METRICS = ["cpu", "mem", "rx", "tx"]


def run_values(run):
    """{metric: mean over the sidecars} of one run; rx, tx in KB/s."""
    cpu, mem = defaultdict(list), defaultdict(list)
    first, last = {}, {}
    for r in run.csv("resources.csv"):
        c = r["container"]
        if not c.endswith("-sidecar"):
            continue
        cpu[c].append(num(r["cpu_percent"]) / 100)    # vCPUs
        mem[c].append(num(r["mem_mb"]) * 1.048576)    # the collector counts MiB: to MB
        t = int(r["t_ms"])
        first.setdefault(c, t)
        last[c] = (t, num(r["net_rx_kb"]), num(r["net_tx_kb"]))
    # The collector counts KiB (1024 bytes): converted to KB (1000 bytes).
    rates = {c: (rx * 1.024 / ((t - first[c]) / 1000), tx * 1.024 / ((t - first[c]) / 1000))
             for c, (t, rx, tx) in last.items() if t > first[c]}
    return {"cpu": np.mean([np.mean(v) for v in cpu.values()]),
            "mem": np.mean([np.mean(v) for v in mem.values()]),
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
    for n in n_values:
        s = stats[n]
        print(f"N={n:3d}  CPU {s['cpu'][0]:.4f} vCPUs  RAM {s['mem'][0]:.1f} MB  "
              f"rx {s['rx'][0]:.2f} KB/s  tx {s['tx'][0]:.2f} KB/s")

    plot_style.apply(FONT_SCALE)
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.4))
    x = np.arange(len(n_values))

    def bars(ax, metric, offset, width, hatch=None, label=None):
        vals = [stats[n][metric][0] for n in n_values]
        errs = [stats[n][metric][1] for n in n_values]
        ax.bar(x + offset, vals, width, color=FILL, edgecolor=EDGE, linewidth=plot_style.BAR_LW, hatch=hatch,
               label=label, zorder=3)
        ax.errorbar(x + offset, vals, yerr=errs, fmt="none", color="black", capsize=3, linewidth=1.0, zorder=4)
        return max(v + e for v, e in zip(vals, errs))

    tops = [bars(axes[0], "cpu", 0, BAR_W), bars(axes[1], "mem", 0, BAR_W)]
    w = BAR_W / 2
    tops.append(max(bars(axes[2], "rx", -w / 2, w, label="Received"),
                    bars(axes[2], "tx", w / 2, w, hatch=HATCH_SENT, label="Sent")))
    for ax, top, ylabel in zip(axes, tops, ["CPU usage (vCPUs)", "RAM usage (MB)", "Network traffic (KB/s)"]):
        ax.set_ylim(0, top * 1.18)
        ax.yaxis.set_major_locator(MaxNLocator(4))
        ax.set_xticks(x, [str(n) for n in n_values])
        ax.set_xlabel("Number of robots (N)")
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", **plot_style.GRID_KW)
        ax.tick_params(axis="both", **plot_style.TICK_KW)
        ax.set_axisbelow(True)
    axes[2].legend(loc="upper left", frameon=True, fancybox=False, edgecolor="black",
                   fontsize=plt.rcParams["legend.fontsize"] * 0.9, handlelength=1.2)
    fig.tight_layout(w_pad=1.5)
    for ax, letter in zip(axes, "abc"):                  # panel letters, below the x-axis label
        ax.text(0.5, -0.27, f"({letter})", transform=ax.transAxes, ha="center", va="top")
    data.save(fig, "attestation_protocol_resources" + ("" if args.phase == "continuous" else "_bootstrap"))


if __name__ == "__main__":
    main()
