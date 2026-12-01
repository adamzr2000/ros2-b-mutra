#!/usr/bin/env python3
"""
ECDF of the robot's /tf inter-arrival time, at each SSP and without
attestation (experiment_robot_impact.py: arrivals.csv, the monotonic receive
time of each message, all runs pooled). Overlapping curves: the memory reads
of the sidecar do not disturb the robot. The x-axis spans p0.1-p99.9 of the
data; the inset zooms on the tail (p80-p95), where curves would separate.

    python3 robot_impact_tf_interval.py [--data DIR]
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_data
import plot_style

FONT_SCALE = 1.8
SSP_MS_LIST = [10000, 5000, 1000, 100, 10]
SSP_LABELS = ["10", "5", "1", "0.1", "0.01"]
_COLORS = ["#C6DBEF", "#9DC3E6", "#6BAED6", "#4F81BD", "#2E5F8A"]
SSP_STYLES = [dict(color=c, linewidth=2.0, linestyle="solid") for c in _COLORS]
BASELINE_STYLE = dict(color="#888888", linewidth=2.5, linestyle="solid")


def _intervals_ms(runs) -> np.ndarray:
    parts = []
    for run in runs:
        t = np.array(sorted(int(r["t_recv_ns"]) for r in run.csv("arrivals.csv")), dtype=np.int64)
        iv = np.diff(t) / 1e6
        parts.append(iv[iv > 0])
    return np.concatenate(parts) if parts else np.array([])


def _ecdf(iv: np.ndarray):
    xs = np.sort(iv)
    ys = np.arange(1, len(xs) + 1) / len(xs)
    return xs, ys


PERCENTILES = [0.1, 25, 50, 75, 80, 95, 99.9]   # the curves at these ECDF levels (axis: p0.1-p99.9, inset p80-p95)


def _row(label: str, iv: np.ndarray) -> list:
    if iv.size == 0:
        return [label, 0] + ["-"] * len(PERCENTILES)
    return [label, f"{iv.size:,}"] + [f"{v:.3f}" for v in np.percentile(iv, PERCENTILES)]


def main():
    data = plot_data.Data("robot-impact")
    conds = data.conditions()
    if "baseline" not in conds:
        raise SystemExit("no baseline runs")
    iv_baseline = _intervals_ms(conds["baseline"])
    rows = [_row("No attestation", iv_baseline)]

    ssp_data = []
    for ssp_ms, label in zip(SSP_MS_LIST, SSP_LABELS):
        iv = _intervals_ms(conds.get(f"SSP{ssp_ms}", []))
        rows.append(_row(f"SSP = {label} s", iv))
        ssp_data.append((label, iv))
    plot_data.table("/tf inter-arrival time (ms) at ECDF levels", ["Curve", "Intervals"]
                    + [f"p{p:g}" for p in PERCENTILES], rows)

    # ── x-axis zoom: p0.1 – p99.9 of all data combined ────────────────────────
    all_iv = np.concatenate(
        [iv_baseline] + [iv for _, iv in ssp_data if iv.size > 0]
    )
    x_lo = np.percentile(all_iv, 0.1)
    x_hi = np.percentile(all_iv, 99.9)
    margin = (x_hi - x_lo) * 0.08
    x_hi += margin

    # ── plot ────────────────────────────────────────────────────────────────────
    plot_style.apply(FONT_SCALE)

    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    plt.subplots_adjust(left=0.13, right=0.97, top=0.95, bottom=0.18)

    # baseline
    if iv_baseline.size:
        xs, ys = _ecdf(iv_baseline)
        ax.plot(xs, ys, label="No attestation", zorder=5, **BASELINE_STYLE)

    # one curve per SSP
    for (label, iv), style in zip(ssp_data, SSP_STYLES):
        if iv.size == 0:
            continue
        xs, ys = _ecdf(iv)
        ax.plot(xs, ys, label=f"SSP = {label} s", zorder=4, **style)

    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(-0.02, 1.05)
    ax.set_xlabel("Robot message inter-arrival time (ms)")
    ax.set_ylabel("ECDF")
    ax.tick_params(axis="both", which="major", length=6, width=1.0, direction="out")
    ax.grid(axis="both", **plot_style.GRID_KW)
    ax.set_axisbelow(True)

    ax.legend(loc="lower left", frameon=True, framealpha=0.9,
              fancybox=False, edgecolor="black",
              borderpad=0.5, handlelength=1.8, fontsize=plt.rcParams.get("axes.labelsize", 10) * 0.75)

    # ── zoom inset: right tail where curves separate ───────────────────────────
    # focus on the p80–p95 region (y = 0.80 – 0.95)
    z_lo = np.percentile(all_iv, 80)
    z_hi = np.percentile(all_iv, 95)
    z_margin = (z_hi - z_lo) * 0.12
    z_lo -= z_margin
    z_hi += z_margin

    # inset in lower-right corner
    axins = ax.inset_axes([0.54, 0.44, 0.44, 0.42])
    if iv_baseline.size:
        xs, ys = _ecdf(iv_baseline)
        axins.plot(xs, ys, zorder=5, **BASELINE_STYLE)
    for (label, iv), style in zip(ssp_data, SSP_STYLES):
        if iv.size == 0:
            continue
        xs, ys = _ecdf(iv)
        axins.plot(xs, ys, zorder=4, **style)

    axins.set_xlim(z_lo, z_hi)
    axins.set_ylim(0.79, 0.96)
    axins.tick_params(labelsize=plt.rcParams["font.size"] * 0.8,
                      length=4, width=0.8, direction="out")
    axins.grid(axis="both", **plot_style.GRID_KW)
    axins.set_axisbelow(True)
    axins.xaxis.set_major_locator(plt.MaxNLocator(4))
    axins.yaxis.set_major_locator(plt.MaxNLocator(4))

    # indicate_inset_zoom returns (rectangle, connectors) on older Matplotlib
    # and an InsetIndicator object with a .connectors attribute on 3.10+.
    result = ax.indicate_inset_zoom(
        axins, edgecolor="black", linewidth=1.0, linestyle="--", alpha=0.9
    )
    connectors = result.connectors if hasattr(result, "connectors") else result[1]
    # connectors order: [0] lower-left, [1] upper-left, [2] lower-right, [3] upper-right
    # keep only bottom-left and top-right (diagonal pair)
    for i, conn in enumerate(connectors):
        conn.set_visible(i in (0, 3))
        conn.set_linestyle("--")
        conn.set_color("black")
        conn.set_linewidth(1.0)

    data.save(fig, "robot_impact_tf_interval")


if __name__ == "__main__":
    main()
