#!/usr/bin/env python3
"""
Time to detection (bars) and cumulative formation error (line) by SSP.

Left axis:  time from tampering to the failure verdict on chain
            (experiment_tamper_detection.py: latency_ms of the detected trials
            of tamper-detection/SSP<ms>/run*; bars: mean, error bars: min-max).
Right axis: formation error integrated from the attack to the isolation of
            the robot (experiment_tamper_impact.py: ife_compromise of
            tamper-impact/mitigated-SSP<ms>/run*/metrics.json; mean). Only the
            SSPs with a mitigated scenario have a point.

    python3 tamper_detection_time.py [--data DIR]
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_data
import plot_style

FONT_SCALE = 1.8
C_TTD = "#2C7FB8"        # blue: time to detection (left axis)
C_TTD_FILL = "#B7D8EE"
C_IFE = "#E6862A"        # orange: formation error (right axis)
BAR_W = 0.5

plot_style.apply(FONT_SCALE)

detection = plot_data.Data("tamper-detection")
impact = plot_data.Data("tamper-impact")
ttd_raw, ife_raw = {}, {}
for name, runs in detection.conditions().items():
    s = plot_data.field(name, "SSP") / 1000
    ttd_raw[s] = [int(t["latency_ms"]) / 1000 for r in runs for t in r.csv("trials.csv") if t["detected"] == "1"]
for name, runs in impact.conditions().items():
    if name.startswith("mitigated-"):
        s = plot_data.field(name, "SSP") / 1000
        ife_raw[s] = [r.json("metrics.json")["ife_compromise"] for r in runs]
detection.synthetic |= impact.synthetic
SSP_S = sorted(ttd_raw, reverse=True)        # high -> low
if not SSP_S:
    raise SystemExit("no tamper-detection trials")

x = np.arange(len(SSP_S), dtype=float)
labels = [f"{s:g}" for s in SSP_S]
ife_means = np.array([np.mean(ife_raw[s]) if s in ife_raw else np.nan for s in SSP_S])
ife_sds = np.array([np.std(ife_raw[s]) if s in ife_raw else np.nan for s in SSP_S])
ttd_means = np.array([np.mean(ttd_raw[s]) for s in SSP_S])
ttd_mins = np.array([min(ttd_raw[s]) for s in SSP_S])
ttd_maxs = np.array([max(ttd_raw[s]) for s in SSP_S])

# ── Figure ─────────────────────────────────────────────────────────────────────
fig, ax1 = plt.subplots(figsize=(7.5, 4.8))
ax2 = ax1.twinx()

# ── TTD bars — left, blue ────────────────────────────────────────────────────
ax1.bar(x, ttd_means, width=BAR_W, color=C_TTD_FILL,
        edgecolor=C_TTD, linewidth=1.5, zorder=3)
ax1.errorbar(x, ttd_means, yerr=[ttd_means - ttd_mins, ttd_maxs - ttd_means], fmt="none",
             color="black", elinewidth=1.3, capsize=4, capthick=1.3, zorder=4)

# ── IFE line — right, red ────────────────────────────────────────────────────
has_ife = ~np.isnan(ife_means)
ax2.plot(x[has_ife], ife_means[has_ife], color=C_IFE, linewidth=2.0, zorder=4)
ax2.plot(x[has_ife], ife_means[has_ife], "o",
         color=C_IFE, markersize=8,
         markerfacecolor=C_IFE, markeredgecolor=C_IFE, 
         zorder=6)

# ── Axis colouring ─────────────────────────────────────────────────────────────

# Main axis (ax1) - Handles Left (Blue), Top (Black), Bottom (Black)
ax1.set_ylabel("Time to Detection (s)", color=C_TTD)
ax1.tick_params(axis="y", colors=C_TTD, which="both", length=6, width=1.0)

ax1.spines["left"].set_color(C_TTD)
ax1.spines["left"].set_linewidth(1.2)
ax1.spines["bottom"].set_linewidth(1.2) # Match thickness to sides
ax1.spines["top"].set_linewidth(1.2)    # Match thickness to sides
ax1.spines["right"].set_visible(False)  # Hide so ax2's red spine renders cleanly

# Twin axis (ax2) - Handles Right (Red)
ax2.set_ylabel("Cum. Formation Error (m·s)", color=C_IFE)
ax2.tick_params(axis="y", colors=C_IFE, which="both", length=6, width=1.0)

ax2.spines["right"].set_color(C_IFE)
ax2.spines["right"].set_linewidth(1.2)
ax2.spines["bottom"].set_visible(False) # Prevent double-drawing over ax1
ax2.spines["top"].set_visible(False)    # Prevent double-drawing over ax1
ax2.spines["left"].set_visible(False)   # Prevent double-drawing over ax1

ax1.set_xlabel("SSP (s)")
ax1.set_xticks(x)
ax1.set_xticklabels(labels)
ax1.set_xlim(-0.55, x[-1] + 0.55)

# ── Axis Limits ────────────────────────────────────────────────────────────────
ax1.set_ylim(0, np.nanmax(ttd_maxs) * 1.12)
ax2.set_ylim(0, (np.nanmax(ife_means) if has_ife.any() else 1) * 2.4)   # the line below the bars

ax1.grid(axis="y", **plot_style.GRID_KW)
ax1.set_axisbelow(True)

plt.subplots_adjust(left=0.11, right=0.89, top=0.97, bottom=0.13)
detection.save(fig, "tamper_detection_time")
plot_data.table("Time to detection (bars) and formation error until isolation (line)",
                ["SSP (s)", "TTD mean (s)", "TTD min (s)", "TTD max (s)", "Formation error (m·s)"],
                [[f"{s:g}", f"{tm:.2f}", f"{tmin:.2f}", f"{tmax:.2f}", "-" if np.isnan(im) else f"{im:.2f}"]
                 for s, tm, tmin, tmax, im in zip(SSP_S, ttd_means, ttd_mins, ttd_maxs, ife_means)])
