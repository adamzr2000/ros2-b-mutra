#!/usr/bin/env python3
"""
CPU and network traffic over time of one robot's attestation sidecar, in
one run of the continuous phase (resources.csv of
experiment_attestation_protocol.py, one sample per second): CPU (% of one core);
with --network, also received and sent traffic below it (KB/s: the
difference of the collector's cumulative KiB counters between samples, in
KB). The traffic follows the blocks (every 2 s), not the robot's own
attestations, so it is left out by default. Shaded: for each of the
robot's rounds, the sampling interval holding its evidence generation (the
start of the round, prover.csv): the work behind each CPU peak, at the
1-second resolution of the samples. The rest of a round is waiting for the
blockchain, at negligible CPU. Shows that the load is periodic and the
sidecar idle most of the time.

    python3 attestation_protocol_resources_timeline.py [--robots 4] [--run 20] [--robot robot1] [--network] [--data DIR]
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
C_LINE, C_ROUND = plot_style.LINE["blue"], plot_style.FILL["grey"]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--robots", type=int, default=4)
    p.add_argument("--run", type=int, default=20)    # run 20: the clearest example at 4 robots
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
    pts = [((int(r["t_ms"]) - t0) / 1000, num(r["cpu_percent"])) for r in samples]
    traffic = {}                    # "rx"/"tx" -> [(t, KB/s)]
    for key in ("rx", "tx"):
        traffic[key] = [((int(b["t_ms"]) - t0) / 1000,
                         (num(b[f"net_{key}_kb"]) - num(a[f"net_{key}_kb"])) * 1.024
                         / ((int(b["t_ms"]) - int(a["t_ms"])) / 1000))
                        for a, b in zip(samples, samples[1:])]
    starts = [(int(r["t_sent_ms"]) - num(r["evidence_ms"]) - num(r["presend_ms"]) - num(r["send_ms"]) - t0) / 1000
              for r in run.csv("prover.csv") if r["robot"] == args.robot]
    # The sampling interval holding each evidence generation: from the sample
    # before it to the sample after it.
    ts = [t for t, _ in pts]
    rounds = []
    for st in starts:
        i = next((k for k, t in enumerate(ts) if t >= st), None)
        if i:
            rounds.append((ts[i - 1], ts[i]))
    plot_data.table(f"Evidence generations of {args.robot} and their sampling interval (shaded)",
                    ["Round", "Evidence at (s)", "Shaded from (s)", "to (s)"],
                    [[k, f"{st:.2f}", f"{a:.2f}", f"{b:.2f}"] for k, (st, (a, b)) in enumerate(zip(starts, rounds), 1)])
    headers, cols = ["Time (s)", "CPU (% of one core)"], [pts]
    if args.network:
        headers += ["Received (KB/s)", "Sent (KB/s)"]
        cols += [[(0.0, 0.0)] + traffic["rx"], [(0.0, 0.0)] + traffic["tx"]]   # no rate for the first sample
    plot_data.table(f"{args.robot}-sidecar, one sample per second", headers,
                    [[f"{pts[i][0]:.0f}"] + [f"{c[i][1]:.2f}" if j == 0 else f"{c[i][1]:.2f}" for j, c in enumerate(cols)]
                     for i in range(len(pts))])

    plot_style.apply(FONT_SCALE)
    series = [(pts, "CPU usage\n(% of one core)")]     # two lines: fits the panel height
    if args.network:
        series += [(traffic["rx"], "Received (KB/s)"), (traffic["tx"], "Sent (KB/s)")]
    fig, axes = plt.subplots(len(series), 1, figsize=(10, 1.3 + 2.3 * len(series)), sharex=True, squeeze=False)
    axes = axes[:, 0]
    for ax, (vals, ylabel) in zip(axes, series):
        for a, b in rounds:
            ax.axvspan(a, b, color=C_ROUND, alpha=0.8, zorder=1, linewidth=0)
        # A sample is the use over the interval since the previous one: drawn at
        # its middle, so a peak sits within half a sample of its round's start.
        ts = [t for t, _ in vals]
        mids = [t - (t - p) / 2 for p, t in zip([ts[0] - 1.0] + ts[:-1], ts)]
        ax.plot(mids, [v for _, v in vals], color=C_LINE, linewidth=2.2, zorder=3)
        ax.set_ylim(0, max(v for _, v in vals) * 1.3)          # room for the legend
        ax.yaxis.set_major_locator(MaxNLocator(3 if args.network else 4))
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", **plot_style.GRID_KW)
        ax.tick_params(axis="both", **plot_style.TICK_KW)
    axes[-1].set_xlim(0, PLOT_END_S or mids[-1])
    axes[-1].set_xlabel("Time (s)")
    fig.align_ylabels(axes)
    # The curve is the y-axis quantity: only the shading needs a legend.
    handle = mpatches.Patch(facecolor=C_ROUND, alpha=0.8, edgecolor="none", label="Attestation round")
    axes[0].legend(handles=[handle], loc="upper right", frameon=True, fancybox=False, edgecolor="black",
                   fontsize=plt.rcParams["legend.fontsize"])
    fig.tight_layout(h_pad=0.6)
    data.save(fig, f"attestation_protocol_resources_timeline_N{args.robots}_run{args.run}"
              + ("_network" if args.network else ""))


if __name__ == "__main__":
    main()
