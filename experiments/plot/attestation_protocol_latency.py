#!/usr/bin/env python3
"""
Attestation time per round by number of robots, from the prover's total
(experiment_attestation_protocol.py). Main panel (s): the whole attestation;
zoom panel (ms): the parts outside the blockchain.

  Evidence generation (SHA-256)  the prover reads its memory and hashes it
                                 (evidence_ms)
  Verification                   the slower of the two verifiers (the verdict
                                 needs both), from the notification of the
                                 proof to its vote sent (detect_ms + total_ms);
                                 the SECaaS in the bootstrap phase
  Blockchain confirmation        the rest of the prover's total: from sending
                                 the proof to receiving the verdict, minus the
                                 verification

Bars: mean over the attestations of all runs; error bars: std of the total
over the attestations (METRIC="mean"), or median and IQR (METRIC="median").

    python3 attestation_protocol_latency.py [--phase continuous|both] [--data DIR]
"""

import argparse
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import matplotlib.lines as mlines
import numpy as np

import plot_data
import plot_style
from plot_data import num

SSP_MS = 10000
ITERQ = 1
METRIC = "mean"

FONT_SCALE = 2.2
BAR_WIDTH = 0.42
HEADROOM = 1.10

HUE = dict(sha256="green", verifier="blue", blockchain="orange")
FILL = {k: plot_style.FILL[h] for k, h in HUE.items()}
EDGE = {k: plot_style.LINE[h] for k, h in HUE.items()}
LABELS = dict(sha256="Evidence generation (SHA-256)", verifier="Verification", blockchain="Blockchain confirmation")
ORDER = ["sha256", "verifier", "blockchain"]
ZOOM = ["sha256", "verifier"]
PANEL = {"bootstrap": "Initial Attestation", "continuous": "Continuous Attestation"}


def run_segments(run):
    """{segment: [ms per round]} of one run."""
    verdict = defaultdict(float)
    for v in run.csv("verifier.csv"):
        if v["role"] in ("juror", "secaas") and v["outcome"] == "sent":
            work = (num(v["detect_ms"]) or 0.0) + num(v["total_ms"])
            verdict[v["round_id"]] = max(verdict[v["round_id"]], work)
    segs = defaultdict(list)
    for p in run.csv("prover.csv"):
        if p["outcome"] != "success":
            continue
        ev, ver, total = num(p["evidence_ms"]), verdict.get(p["round_id"], 0.0), num(p["total_ms"])
        segs["sha256"].append(ev)
        segs["verifier"].append(ver)
        segs["blockchain"].append(max(0.0, total - ev - ver))
        segs["total"].append(total)
    return segs


def aggregate(runs):
    """{segment: central value (s)}, error (lo, hi) of the total over the attestations (s)."""
    per_run = [run_segments(r) for r in runs]
    stat = np.mean if METRIC == "mean" else np.median
    central = {k: stat(np.concatenate([s[k] for s in per_run])) / 1000 for k in ORDER + ["total"]}
    totals = np.concatenate([s["total"] for s in per_run]) / 1000
    if METRIC == "mean":
        sd = float(np.std(totals, ddof=1))
        return central, (sd, sd)
    c = float(np.median(totals))
    return central, (c - np.percentile(totals, 25), np.percentile(totals, 75) - c)


def draw_row(fig, ax, ax_z, conds, is_bottom, label=None):
    n_values = sorted(conds)
    stats = {n: aggregate(conds[n]) for n in n_values}
    max_top, max_z = 0.0, 0.0
    rows = []
    for i, n in enumerate(n_values):
        central, (lo, hi) = stats[n]
        bottom = 0.0
        for k in ORDER:
            ax.bar(i, central[k], bottom=bottom, width=BAR_WIDTH, color=FILL[k], edgecolor=EDGE[k],
                   linewidth=1.5, zorder=3)
            bottom += central[k]
        ax.errorbar(i, bottom, yerr=[[lo], [hi]], fmt="none", color="black", capsize=3.0, linewidth=1.2,
                    zorder=5)
        max_top = max(max_top, bottom + hi)
        zb = 0.0
        for k in ZOOM:
            ax_z.bar(i, central[k] * 1000, bottom=zb, width=BAR_WIDTH, color=FILL[k], edgecolor=EDGE[k],
                     linewidth=1.0, zorder=3)
            zb += central[k] * 1000
        max_z = max(max_z, zb)
        rows.append([n, f"{central['sha256'] * 1000:.1f}", f"{central['verifier'] * 1000:.1f}",
                     f"{central['blockchain']:.3f}", f"{central['total']:.3f}", f"{hi:.3f}"])
    plot_data.table(f"Attestation time per round{' (' + label + ')' if label else ''}: mean, and SD of the total",
                    ["N", "Evidence (ms)", "Verification (ms)", "Blockchain (s)", "Total (s)", "SD (s)"], rows)

    for a, top, unit in ((ax, max_top * HEADROOM, "s"), (ax_z, max_z * 1.04, "ms")):
        a.set_xticks(range(len(n_values)))
        a.set_xlim(-0.6, len(n_values) - 0.4)
        a.set_ylim(0, top)
        a.set_ylabel(f"Time ({unit})")
        a.tick_params(axis="both", **plot_style.TICK_KW)
        a.grid(axis="y", **plot_style.GRID_KW)
        a.set_axisbelow(True)
        if is_bottom:
            a.set_xticklabels([str(n) for n in n_values])
            a.set_xlabel("Number of robots (N)")
        else:
            a.tick_params(labelbottom=False)
    if label:
        ax.text(0.02, 0.97, label, transform=ax.transAxes, va="top", ha="left",
                fontsize=plt.rcParams.get("axes.titlesize", 10))

    # The zoomed range: shaded behind the bars of the main panel and joined by
    # two dashed lines to the corners of the zoom panel.
    zoom_top_s = ax_z.get_ylim()[1] / 1000
    xlim = ax.get_xlim()
    ax.add_patch(mpatches.Rectangle((xlim[0], 0), xlim[1] - xlim[0], zoom_top_s, facecolor="gray", alpha=0.15,
                                    linewidth=0, zorder=1))
    ax.add_patch(mpatches.Rectangle((xlim[0], 0), xlim[1] - xlim[0], zoom_top_s, fill=False, edgecolor="dimgray",
                                    linewidth=0.9, linestyle="--", zorder=2))
    # Two dashed lines from the band's corners toward the zoom panel's corners,
    # stopped before its y-axis label so they cross no text.
    top_frac = zoom_top_s / ax.get_ylim()[1]
    renderer = fig.canvas.get_renderer()
    to_fig = fig.transFigure.inverted()
    x_stop = to_fig.transform(ax_z.yaxis.get_tightbbox(renderer).p0)[0] - 0.008
    for y_main, y_zoom in ((top_frac, 1.0), (0.0, 0.0)):
        x0, y0 = to_fig.transform(ax.transAxes.transform((1, y_main)))
        x1, y1 = to_fig.transform(ax_z.transAxes.transform((0, y_zoom)))
        t = (x_stop - x0) / (x1 - x0)
        fig.add_artist(mlines.Line2D([x0, x_stop], [y0, y0 + t * (y1 - y0)], transform=fig.transFigure,
                                     color="dimgray", linestyle="--", linewidth=0.9))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--phase", choices=["continuous", "both"], default="continuous")
    args, _ = p.parse_known_args()
    data = plot_data.Data("attestation-protocol")
    phases = ["bootstrap", "continuous"] if args.phase == "both" else ["continuous"]
    rows = []
    for phase in phases:
        conds = {}
        for name, runs in data.conditions(phase).items():
            if plot_data.field(name, "SSP") == SSP_MS and plot_data.field(name, "K") == ITERQ:
                conds[plot_data.field(name, "N")] = runs
        if not conds:
            raise SystemExit(f"no {phase} runs at SSP {SSP_MS} ms, K {ITERQ}")
        rows.append((phase, conds))

    plot_style.apply(FONT_SCALE)
    fig = plt.figure(figsize=(11, 4.4 * len(rows) + 1.6))
    gs = fig.add_gridspec(len(rows), 2, width_ratios=[3, 2], hspace=0.12, wspace=0.45, left=0.10, right=0.96,
                          top=0.84 if len(rows) == 2 else 0.80, bottom=0.12 if len(rows) == 2 else 0.16)
    first = None
    for r, (phase, conds) in enumerate(rows):
        ax = fig.add_subplot(gs[r, 0], sharex=first)
        ax_z = fig.add_subplot(gs[r, 1])
        first = first or ax
        draw_row(fig, ax, ax_z, conds, r == len(rows) - 1, PANEL[phase] if len(rows) > 1 else None)
    handles = [mpatches.Patch(facecolor=FILL[k], edgecolor=EDGE[k], linewidth=1.0, label=LABELS[k]) for k in ORDER]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 0.99 if len(rows) == 2 else 0.93),
               ncol=3 if len(rows) == 1 else 2, frameon=True, fancybox=False, edgecolor="black", borderpad=0.4,
               handlelength=1.2, handletextpad=0.5, columnspacing=0.9,
               fontsize=plt.rcParams["legend.fontsize"] * (0.82 if len(rows) == 1 else 1))
    data.save(fig, "attestation_protocol_latency" + ("_both" if args.phase == "both" else ""))


if __name__ == "__main__":
    main()
