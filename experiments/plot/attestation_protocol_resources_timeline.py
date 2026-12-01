#!/usr/bin/env python3
"""
CPU and network traffic over time of one robot's attestation sidecar, in
one run of the continuous phase (resources.csv of
experiment_attestation_protocol.py, one sample per second): CPU (vCPUs);
with --network, also received and sent traffic below it (KB/s: the
difference of the collector's cumulative KiB counters between samples, in
KB). The traffic follows the blocks (every 2 s), not the robot's own
attestations, so it is left out by default. Shaded: the robot's own
attestation rounds, from its evidence generation to its verdict
(prover.csv). Shows that the load is periodic, a peak at the start of each
round, and the sidecar idle most of the time.

    python3 attestation_protocol_resources_timeline.py [--robots 4] [--run 1] [--robot robot1] [--network] [--data DIR]
"""

import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

import plot_data
import plot_style
from plot_data import num

SSP_MS = 10000
FONT_SCALE = 2.0
PLOT_END_S = None   # seconds shown; None: the whole run
C_LINE, C_ROUND = plot_style.LINE["blue"], plot_style.FILL["orange"]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--robots", type=int, default=4)
    p.add_argument("--run", type=int, default=1)
    p.add_argument("--robot", default="robot1")
    p.add_argument("--network", action="store_true", help="add received and sent traffic panels")
    args, _ = p.parse_known_args()
    data = plot_data.Data("attestation-protocol")
    runs = data.conditions("continuous").get(f"N{args.robots}-SSP{SSP_MS}-K1", [])
    run = next((r for r in runs if r.path.name == f"run{args.run:02d}"), None)
    if run is None:
        raise SystemExit(f"no continuous run{args.run:02d} at N={args.robots}")

    samples = [r for r in run.csv("resources.csv") if r["container"] == f"{args.robot}-sidecar"]
    if not samples:
        raise SystemExit(f"no samples of {args.robot}-sidecar")
    t0 = min(int(r["t_ms"]) for r in samples)
    samples.sort(key=lambda r: int(r["t_ms"]))
    pts = [((int(r["t_ms"]) - t0) / 1000, num(r["cpu_percent"]) / 100) for r in samples]
    traffic = {}                    # "rx"/"tx" -> [(t, KB/s)]
    for key in ("rx", "tx"):
        traffic[key] = [((int(b["t_ms"]) - t0) / 1000,
                         (num(b[f"net_{key}_kb"]) - num(a[f"net_{key}_kb"])) * 1.024
                         / ((int(b["t_ms"]) - int(a["t_ms"])) / 1000))
                        for a, b in zip(samples, samples[1:])]
    rounds = [((int(r["t_sent_ms"]) - num(r["evidence_ms"]) - num(r["presend_ms"]) - num(r["send_ms"]) - t0) / 1000,
               (int(r["t_sent_ms"]) + num(r["inclusion_ms"]) + num(r["judgement_ms"]) - t0) / 1000)
              for r in run.csv("prover.csv") if r["robot"] == args.robot]
    print(f"{args.robot}: {len(rounds)} rounds, "
          f"CPU mean {sum(c for _, c in pts) / len(pts):.4f}, max {max(c for _, c in pts):.4f} vCPUs")
    for key, vals in traffic.items():
        print(f"  {key}: mean {sum(v for _, v in vals) / len(vals):.2f}, max {max(v for _, v in vals):.2f} KB/s")

    plot_style.apply(FONT_SCALE)
    series = [(pts, "CPU (vCPUs)")]
    if args.network:
        series += [(traffic["rx"], "Received (KB/s)"), (traffic["tx"], "Sent (KB/s)")]
    fig, axes = plt.subplots(len(series), 1, figsize=(10, 1.1 + 2.1 * len(series)), sharex=True, squeeze=False)
    axes = axes[:, 0]
    for ax, (vals, ylabel) in zip(axes, series):
        for a, b in rounds:
            ax.axvspan(a, b, color=C_ROUND, alpha=0.8, zorder=1, linewidth=0)
        ax.plot([t for t, _ in vals], [v for _, v in vals], color=C_LINE, linewidth=2.0, zorder=3)
        ax.set_ylim(0, max(v for _, v in vals) * 1.15)
        ax.yaxis.set_major_locator(MaxNLocator(3 if args.network else 4))
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", **plot_style.GRID_KW)
        ax.tick_params(axis="both", **plot_style.TICK_KW)
    axes[-1].set_xlim(0, PLOT_END_S or pts[-1][0])
    axes[-1].set_xlabel("Time (s)")
    fig.align_ylabels(axes)
    # The curve is the y-axis quantity: only the shading needs a legend.
    handle = mpatches.Patch(facecolor=C_ROUND, alpha=0.8, edgecolor="none", label="Attestation round")
    fig.legend(handles=[handle], loc="upper center", bbox_to_anchor=(0.5, 1.05 if args.network else 1.1),
               frameon=True, fancybox=False,
               edgecolor="black")
    fig.tight_layout(h_pad=0.6)
    data.save(fig, f"attestation_protocol_resources_timeline_N{args.robots}_run{args.run}"
              + ("_network" if args.network else ""))


if __name__ == "__main__":
    main()
