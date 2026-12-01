#!/usr/bin/env python3
"""
Formation trajectory plot — D-MUTRA formation experiment.

3 rows (scenarios) × 1 column. Full trajectory from start (0 m) to goal (60 m).
Semantic colour coding: Robot 3 (attack target) in red, others in blue.
Text annotations removed — markers and legend are self-describing.
"""

from pathlib import Path
import glob, json, re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MultipleLocator
import numpy as np
import pandas as pd
import plot_data
import plot_style


FONT_SCALE  = 1.5
SSP_PICK    = 10
GOAL        = (60.0, 0.0)
D           = 2.0

C_HEALTHY   = "#2C7FB8"
C_TARGET    = "#E6862A"
C_YAW = "#FFD700"   # gold — rotation intensity overlay

RC = {
    "robot1": C_HEALTHY,
    "robot2": C_HEALTHY,
    "robot3": C_TARGET,
    "robot4": C_HEALTHY,
}
C_CENTROID  = "black"
C_SNAP_FILL = "#A0A0A0"
LW_ROBOT    = 2.2
LW_CENTROID = 2.2

SQ_ORDER  = ["robot1", "robot2", "robot3", "robot4"]
TRI_ORDER = ["robot1", "robot2", "robot4"]

plot_style.apply(FONT_SCALE)


# ── Helpers ───────────────────────────────────────────────────────────────────
DATA = plot_data.Data("tamper-impact")


def scenario_key(name):
    m = re.match(r"(baseline|unmitigated|mitigated)(?:-SSP(\d+))?$", name)
    return m.group(1), (int(m.group(2)) // 1000 if m.group(2) else None)


def load_metrics():
    """{(scenario, SSP s or None): [metrics.json of each run, run_tag = its folder]}."""
    out = {}
    for name, runs in DATA.conditions().items():
        for run in runs:
            d = run.json("metrics.json")
            d["run_tag"] = str(run.path)
            out.setdefault(scenario_key(name), []).append(d)
    return out


def has_yaw(tag):
    """True if the CSV for this run contains real yaw columns."""
    p = Path(tag) / "formation.csv"
    if not p.exists():
        return False
    with open(p) as f:
        return "yaw_robot3" in f.readline()


def representative(reps, key="ife_compromise", prefer_yaw=False):
    candidates = [r for r in reps if r.get(key) is not None]
    if not candidates:
        return reps[0]
    mean = np.mean([r[key] for r in candidates])
    if prefer_yaw:
        yaw_cands = [r for r in candidates if has_yaw(r["run_tag"])]
        if yaw_cands:
            candidates = yaw_cands
    return min(candidates, key=lambda r: abs(r[key] - mean))


def load_csv(tag):
    return pd.read_csv(Path(tag) / "formation.csv")


def robot_pos_at(df, t_s, robot):
    idx = (df["t_rel_s"] - t_s).abs().argmin()
    return float(df[f"x_{robot}"].iloc[idx]), float(df[f"y_{robot}"].iloc[idx])


def draw_snapshot(ax, df, t_s, active_robots, dot_ms=7, fill_alpha=0.3):
    pos = {r: robot_pos_at(df, t_s, r) for r in active_robots}
    pts = [pos[r] for r in active_robots]
    px, py = [p[0] for p in pts], [p[1] for p in pts]
    if fill_alpha > 0:
        ax.fill(px, py, color=C_SNAP_FILL, alpha=fill_alpha, zorder=7, edgecolor="none")
    for r in active_robots:
        ax.plot(*pos[r], "o", color=RC[r], ms=dot_ms, mew=0.7, zorder=9)



def plot_rotation_overlay(ax, df, robots, t_min=None, t_max=None, s=140, max_alpha=0.85):
    """Scatter where alpha encodes yaw deviation — bright when spinning, invisible when aligned.

    signal = |ψ| / π  (ψ wrapped to [-π, π]).
    0 when facing the goal (+x, ψ≈0) → invisible.
    1 when facing opposite (ψ=±π) → fully bright."""
    m = np.ones(len(df), dtype=bool)
    if t_min is not None:
        m &= df["t_rel_s"].values >= t_min
    if t_max is not None:
        m &= df["t_rel_s"].values <= t_max
    sub = df[m]
    if sub.empty:
        return
    rc, gc, bc = 1.0, 215 / 255, 0.0   # #FFD700
    for robot in robots:
        col = f"yaw_{robot}"
        if col not in sub.columns:
            continue
        yaw_wrap = np.angle(np.exp(1j * sub[col].values))
        signal   = np.abs(yaw_wrap) / np.pi
        norm     = np.clip(signal, 0.0, 1.0)
        rgba = np.column_stack([
            np.full(len(norm), rc),
            np.full(len(norm), gc),
            np.full(len(norm), bc),
            norm ** 0.5 * max_alpha,
        ])
        ax.scatter(sub[f"x_{robot}"].values, sub[f"y_{robot}"].values,
                   s=s, c=rgba, linewidths=0, edgecolors="none", zorder=2)


def add_path_arrows(ax, df, robot, color, t_lo, t_hi, n=3, step=5, ms=9):
    mask = (df["t_rel_s"] >= t_lo) & (df["t_rel_s"] <= t_hi)
    xcol = ("centroid_x" if robot == "centroid" else f"x_{robot}")
    ycol = ("centroid_y" if robot == "centroid" else f"y_{robot}")
    x = df.loc[mask, xcol].values
    y = df.loc[mask, ycol].values
    if len(x) < step + 2:
        return
    idxs = np.linspace(int(len(x) * 0.15), int(len(x) * 0.80), n).astype(int)
    for i in idxs:
        j = min(i + step, len(x) - 1)
        dx, dy = x[j] - x[i], y[j] - y[i]
        if np.hypot(dx, dy) < 0.02:
            continue
        ax.annotate("", xy=(x[i] + dx, y[i] + dy), xytext=(x[i], y[i]),
                    arrowprops=dict(arrowstyle="-|>", color=color,
                                    lw=0.9, mutation_scale=ms,
                                    connectionstyle="arc3,rad=0"),
                    zorder=7)


# ── Load data ─────────────────────────────────────────────────────────────────
metrics  = load_metrics()
mit_rep  = representative(metrics[("mitigated",   SSP_PICK)], prefer_yaw=True)
unm_rep  = representative(metrics[("unmitigated", SSP_PICK)], prefer_yaw=True)
_base_all = metrics[("baseline", None)]
_base_yaw = [r for r in _base_all if has_yaw(r["run_tag"])]
base_rep  = min(_base_yaw or _base_all, key=lambda r: r["run_tag"])

df_mit  = load_csv(mit_rep["run_tag"])
df_unm  = load_csv(unm_rep["run_tag"])
df_base = load_csv(base_rep["run_tag"])

ROWS = [
    ("Baseline",  df_base, base_rep, "square"),
    ("Unmitigated",    df_unm,  unm_rep,  "unmitigated"),
    ("Mitigated",      df_mit,  mit_rep,  "reconfig"),
]

# ── Figure ────────────────────────────────────────────────────────────────────
# Full 0→60 m trajectory. Equal aspect dropped (68 m × 10 m ratio is impractical
# at paper width); formation outlines are slightly compressed vertically but all
# paths and endpoints are faithfully shown.
fig, axes = plt.subplots(3, 1, figsize=(7.5, 5.0),
                         sharex=True, sharey=True)

XLO, XHI = -3.0, 63.0
YLO, YHI = -5.1,  3.6

for row, (title, df, rep, mode) in enumerate(ROWS):
    ax = axes[row]

    t_inj  = rep.get("t_inject_s")
    t_det  = rep.get("t_detect_s")
    t_last = float(df["t_rel_s"].iloc[-1])

    # ── Rotation intensity overlay (spin window only: t_inj → t_det/t_last) ──
    if mode != "square" and t_inj is not None:
        t_clip = t_det if mode == "reconfig" else None
        plot_rotation_overlay(ax, df, ["robot3"], t_min=t_inj, t_max=t_clip)

    # ── Robot paths ───────────────────────────────────────────────────────────
    for robot in SQ_ORDER:
        ls = "--" if robot == "robot3" else "-"
        if mode == "reconfig" and robot == "robot3":
            mask = df["t_rel_s"] <= t_det
            ax.plot(df.loc[mask, f"x_{robot}"], df.loc[mask, f"y_{robot}"],
                    color=RC[robot], lw=LW_ROBOT, ls=ls, alpha=0.85, zorder=3)
        else:
            ax.plot(df[f"x_{robot}"], df[f"y_{robot}"],
                    color=RC[robot], lw=LW_ROBOT, ls=ls, alpha=0.85, zorder=3)

    # ── Centroid ──────────────────────────────────────────────────────────────
    ax.plot(df["centroid_x"], df["centroid_y"],
            color=C_CENTROID, lw=LW_CENTROID, zorder=5)

    # ── Formation snapshots ───────────────────────────────────────────────────
    draw_snapshot(ax, df, 0.0, SQ_ORDER)          # start — always square

    if mode == "square":
        draw_snapshot(ax, df, t_last, SQ_ORDER)   # goal — square formation arrived
    elif mode == "unmitigated":
        draw_snapshot(ax, df, t_last, SQ_ORDER,   # stall — faded, robots anchored
                      fill_alpha=0.12)
    elif mode == "reconfig":
        draw_snapshot(ax, df, t_last, TRI_ORDER)  # goal — triangle formation arrived
        # Detection-moment dots: all 4 robots at the isolation instant
        if t_det is not None:
            for r in SQ_ORDER:
                xi, yi = robot_pos_at(df, t_det, r)
                ax.plot(xi, yi, "o", color=RC[r], ms=7, mew=0.7, zorder=15)

    # ── Text annotations ─────────────────────────────────────────────────────────
    # "Attack injected": ha="right" puts text LEFT of xytext so the arrow exits
    #   to the right toward robot3's inject position — never through the text box.
    # "D-MUTRA …": va="top" puts text BELOW xytext so all three arrows go upward
    #   to the healthy robots, also never through the text box.
    fs_ann = plt.rcParams.get("axes.labelsize", 10) * 0.8
    ap     = dict(arrowstyle="-|>", color="black", lw=0.9, mutation_scale=8)
    bb     = dict(boxstyle="round,pad=0.3", facecolor="white",
                  edgecolor="black", linewidth=0.8, alpha=0.92)

    if t_inj is not None:
        r3xi, r3yi = robot_pos_at(df, t_inj, "robot3")
        # ha="right" → text sits LEFT of x=10; arrow exits right-center toward robot3
        ax.annotate("Attack injection",
                    xy=(r3xi, r3yi), xycoords="data",
                    xytext=(16, -4), textcoords="data",
                    va="center", ha="right", fontsize=fs_ann,
                    arrowprops=dict(**ap, connectionstyle="arc3,rad=0.2"),
                    bbox=bb, zorder=14)

    if t_det is not None and mode == "reconfig":
        healthy = [r for r in SQ_ORDER if r != "robot3"]
        hx = [robot_pos_at(df, t_det, r)[0] for r in healthy]
        hy = [robot_pos_at(df, t_det, r)[1] for r in healthy]
        # ha="left" → text sits RIGHT of x=25; arrows exit left-center to healthy robots
        # r1, r2 (y≈+2): up-left;  r4 (y≈-2): down-left
        ax.text(28, -1.5, "Attack detected: Robot 3 isolated",
                va="center", ha="left", fontsize=fs_ann,
                bbox=bb, zorder=14)
        rads = [0.15, 0.0, -0.15]   # r1 up-left, r2 up-left, r4 down-left
        for (xi, yi), rad in zip(zip(hx, hy), rads):
            ax.annotate("", xy=(xi, yi), xycoords="data",
                        xytext=(27.7, -1.5), textcoords="data",
                        arrowprops=dict(**ap, connectionstyle=f"arc3,rad={rad}"),
                        zorder=14)

    # ── Goal and start markers ────────────────────────────────────────────────
    ax.plot(GOAL[0], GOAL[1], "*", color="black", ms=11, mew=0.7, zorder=8)
    ax.plot(0, 0, "o", color="black", ms=6, mew=0, zorder=8, alpha=0.70)

    # ── Axes styling ──────────────────────────────────────────────────────────
    ax.set_xlim(XLO, XHI)
    ax.set_ylim(YLO, YHI)
    ax.xaxis.set_major_locator(MultipleLocator(10))
    ax.xaxis.set_minor_locator(MultipleLocator(5))
    ax.yaxis.set_major_locator(MultipleLocator(2))
    ax.grid(axis="both", **plot_style.GRID_KW)
    ax.set_axisbelow(True)
    ax.set_ylabel("Y (m)", labelpad=2)
    ax.text(-0.12, 0.5, title, transform=ax.transAxes,
            rotation=90, va="center", ha="center",
            fontsize=plt.rcParams.get("axes.labelsize", 10),
            fontweight="semibold")

axes[2].set_xlabel("X (m)")

# ── Legend ────────────────────────────────────────────────────────────────────
legend_elements = [
    Line2D([0], [0], color=C_HEALTHY,   lw=LW_ROBOT,    label="Robots 1, 2, 4"),
    Line2D([0], [0], color=C_TARGET,    lw=LW_ROBOT, ls="--", label="Robot 3"),
    Line2D([0], [0], marker="o", color=C_YAW, ms=9, alpha=0.75, lw=0,
           label="Robot 3 orientation"),
    Line2D([0], [0], color=C_CENTROID,  lw=LW_ROBOT,    label="Swarm centroid"),
    Patch(facecolor=C_SNAP_FILL, alpha=0.55, edgecolor="none", label="Formation outline"),
    Line2D([0], [0], marker="*", color="black", ms=12, lw=0, label="Goal"),
]
fig.legend(handles=legend_elements,
           loc="upper center", bbox_to_anchor=(0.5, 1.0),
           ncol=3, frameon=True, framealpha=0.9, fancybox=False,
           edgecolor="black", handlelength=1.5,
           columnspacing=0.9, borderpad=0.6, handletextpad=0.5, fontsize=plt.rcParams.get("axes.labelsize", 10) * 0.8)

fig.subplots_adjust(top=0.84, bottom=0.08, left=0.15, right=0.99,
                    hspace=0.15)
DATA.save(fig, "tamper_impact_trajectory")
plot_data.table("Runs drawn (one per scenario)", ["Scenario", "Run", "Attack (s)", "Isolation (s)", "Progress"],
                [["Baseline", base_rep["run_tag"].split("tamper-impact/")[-1], "-", "-", f"{base_rep['progress_pct']:.1f}%"],
                 ["Unmitigated", unm_rep["run_tag"].split("tamper-impact/")[-1], f"{unm_rep.get('t_inject_s')}", "-",
                  f"{unm_rep['progress_pct']:.1f}%"],
                 ["Mitigated", mit_rep["run_tag"].split("tamper-impact/")[-1], f"{mit_rep.get('t_inject_s')}",
                  f"{mit_rep.get('t_detect_s')}", f"{mit_rep['progress_pct']:.1f}%"]])
