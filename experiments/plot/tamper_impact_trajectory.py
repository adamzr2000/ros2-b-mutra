#!/usr/bin/env python3
"""
Robot trajectories from the start (0 m) to the goal (60 m), one run per
scenario (experiment_tamper_impact.py, SSP 10 s): baseline,
unmitigated and mitigated. Robot 3 (tampered) in orange; the yellow trace
is its orientation after the attack, from its measured yaw (opacity grows
with the angle away from the goal direction): it spins in place. Mitigated:
robot 3 drawn until its isolation; the others finish as a triangle.

    python3 tamper_impact_trajectory.py [--data DIR]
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
C_YAW = "#FFD700"       # gold: robot 3 orientation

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


def robot_pos_at_centroid(df, t_s):
    idx = (df["t_rel_s"] - t_s).abs().argmin()
    return float(df["centroid_x"].iloc[idx]), float(df["centroid_y"].iloc[idx])


def draw_snapshot(ax, df, t_s, active_robots, dot_ms=7, fill_alpha=0.3):
    pos = {r: robot_pos_at(df, t_s, r) for r in active_robots}
    pts = [pos[r] for r in active_robots]
    px, py = [p[0] for p in pts], [p[1] for p in pts]
    if fill_alpha > 0:
        ax.fill(px, py, color=C_SNAP_FILL, alpha=fill_alpha, zorder=7, edgecolor="none")
    for r in active_robots:
        ax.plot(*pos[r], "o", color=RC[r], ms=dot_ms, mew=0.7, zorder=9)



def plot_rotation_overlay(ax, df, robot, t_min, t_max=None, size=140, max_alpha=0.85):
    """Robot orientation from its measured yaw: a point per sample, opacity |yaw| / pi
    (0 facing the goal, +x; 1 facing away)."""
    m = df["t_rel_s"].values >= t_min
    if t_max is not None:
        m &= df["t_rel_s"].values <= t_max
    sub = df[m]
    if sub.empty:
        return
    signal = np.abs(np.angle(np.exp(1j * sub[f"yaw_{robot}"].values))) / np.pi
    rgba = np.zeros((len(sub), 4))
    rgba[:, :3] = matplotlib.colors.to_rgb(C_YAW)
    rgba[:, 3] = np.clip(signal, 0, 1) ** 0.5 * max_alpha
    ax.scatter(sub[f"x_{robot}"].values, sub[f"y_{robot}"].values, s=size, c=rgba, linewidths=0,
               zorder=2, rasterized=True)      # thousands of points: keeps the PDF small


def turns(df, robot, t_lo, t_hi):
    """Full turns of the robot between t_lo and t_hi (unwrapped yaw)."""
    m = (df["t_rel_s"] >= t_lo) & (df["t_rel_s"] <= t_hi)
    yaw = np.unwrap(df.loc[m, f"yaw_{robot}"].values)
    return abs(yaw[-1] - yaw[0]) / (2 * np.pi) if yaw.size else 0.0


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
    ("Baseline",        df_base, base_rep, "square"),
    ("Unmitigated",     df_unm,  unm_rep,  "unmitigated"),
    ("Mitigated",       df_mit,  mit_rep,  "reconfig"),
]

# ── Figure ────────────────────────────────────────────────────────────────────
# Full 0→60 m trajectory. Equal aspect dropped (68 m × 10 m ratio is impractical
# at paper width); formation outlines are slightly compressed vertically but all
# paths and endpoints are faithfully shown.
fig, axes = plt.subplots(3, 1, figsize=(7.5, 5.6),
                         sharex=True, sharey=True)

XLO, XHI = -3.0, 63.0
YLO, YHI = -5.1,  3.6

for row, (title, df, rep, mode) in enumerate(ROWS):
    ax = axes[row]

    t_inj  = rep.get("t_inject_s")
    t_det  = rep.get("t_detect_s")
    t_last = float(df["t_rel_s"].iloc[-1])

    # Robot 3's orientation after the attack (until isolation when mitigated)
    if mode != "square" and t_inj is not None:
        plot_rotation_overlay(ax, df, "robot3", t_inj, t_det if mode == "reconfig" else None)

    # ── Robot paths ───────────────────────────────────────────────────────────
    for robot in SQ_ORDER:
        ls = "--" if robot == "robot3" else "-"
        if mode == "reconfig" and robot == "robot3":
            mask = df["t_rel_s"] <= t_det
            ax.plot(df.loc[mask, f"x_{robot}"], df.loc[mask, f"y_{robot}"],
                    color=RC[robot], lw=LW_ROBOT, ls=ls, alpha=0.85, zorder=4)
        else:
            ax.plot(df[f"x_{robot}"], df[f"y_{robot}"],       # robot 3 above robot 4, which shares its line
                    color=RC[robot], lw=LW_ROBOT, ls=ls, alpha=0.85, zorder=4 if robot == "robot3" else 3)

    # ── Centroid ──────────────────────────────────────────────────────────────
    ax.plot(df["centroid_x"], df["centroid_y"],
            color=C_CENTROID, lw=LW_CENTROID, zorder=5)

    # ── Formation snapshots ───────────────────────────────────────────────────
    draw_snapshot(ax, df, 0.0, SQ_ORDER)          # start — always square

    if mode == "square":
        draw_snapshot(ax, df, t_last, SQ_ORDER)   # goal — square formation arrived
    elif mode == "unmitigated":
        draw_snapshot(ax, df, t_last, SQ_ORDER)   # stall
    elif mode == "reconfig":
        draw_snapshot(ax, df, t_last, TRI_ORDER)  # goal — triangle formation arrived
        # Detection-moment dots: all 4 robots at the isolation instant
        if t_det is not None:
            for r in SQ_ORDER:
                xi, yi = robot_pos_at(df, t_det, r)
                ax.plot(xi, yi, "o", color=RC[r], ms=7, mew=0.7, zorder=15)

    # Labels: the attack (at robot 3) and, mitigated, the isolation (at the centroid, where the swarm reforms)
    fs_ann = plt.rcParams.get("axes.labelsize", 10) * 0.8
    ap     = dict(arrowstyle="-|>", color="black", lw=0.9, mutation_scale=8)
    bb     = dict(boxstyle="square,pad=0.1", facecolor="white", edgecolor="none")   # keeps text readable over lines

    if t_inj is not None:
        r3xi, r3yi = robot_pos_at(df, t_inj, "robot3")
        ax.annotate("Attack",
                    xy=(r3xi, r3yi), xycoords="data",
                    xytext=(r3xi - 6, -4.1), textcoords="data",
                    va="center", ha="right", fontsize=fs_ann,
                    arrowprops=dict(**ap, connectionstyle="arc3,rad=0.2", shrinkB=6),
                    bbox=bb, zorder=14)

    if t_det is not None and mode == "reconfig":
        cx, cy = robot_pos_at_centroid(df, t_det + 1.0)
        ax.annotate("Robot 3 isolated", xy=(cx, cy), xycoords="data",
                    xytext=(26, -1.2), textcoords="data", va="center", ha="left", fontsize=fs_ann,
                    arrowprops=dict(**ap, connectionstyle="arc3,rad=-0.2"), bbox=bb, zorder=14)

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
    ax.set_title(title, loc="left", pad=3, fontsize=plt.rcParams.get("axes.labelsize", 10) * 0.9)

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

fig.subplots_adjust(top=0.82, bottom=0.08, left=0.10, right=0.99,
                    hspace=0.32)
DATA.save(fig, "tamper_impact_trajectory")
t_unm_end = float(df_unm["t_rel_s"].iloc[-1])
plot_data.table("Runs drawn (one per scenario); robot 3 turns from the attack",
                ["Scenario", "Run", "Attack (s)", "Isolation (s)", "Robot 3 turns", "Progress"],
                [["Baseline", base_rep["run_tag"].split("tamper-impact/")[-1], "-", "-", "-", f"{base_rep['progress_pct']:.1f}%"],
                 ["Unmitigated", unm_rep["run_tag"].split("tamper-impact/")[-1], f"{unm_rep.get('t_inject_s')}", "-",
                  f"{turns(df_unm, 'robot3', unm_rep['t_inject_s'], t_unm_end):.1f} in "
                  f"{t_unm_end - unm_rep['t_inject_s']:.0f} s", f"{unm_rep['progress_pct']:.1f}%"],
                 ["Mitigated", mit_rep["run_tag"].split("tamper-impact/")[-1], f"{mit_rep.get('t_inject_s')}",
                  f"{mit_rep.get('t_detect_s')}",
                  f"{turns(df_mit, 'robot3', mit_rep['t_inject_s'], mit_rep['t_detect_s']):.1f} until isolation",
                  f"{mit_rep['progress_pct']:.1f}%"]])
