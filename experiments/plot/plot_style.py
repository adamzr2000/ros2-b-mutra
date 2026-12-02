#!/usr/bin/env python3
"""
Shared matplotlib/seaborn style for all paper plots.

Usage in each plot script:
    import plot_style
    plot_style.apply(FONT_SCALE)

    ax.grid(axis="y", **plot_style.GRID_KW)
    ax.tick_params(axis="both", **plot_style.TICK_KW)
    ax.bar(..., color=plot_style.LINE["blue"], **plot_style.BAR_KW)
    ax.plot(..., color=plot_style.LINE["orange"])
"""

import matplotlib.pyplot as plt
import seaborn as sns

GRID_KW = dict(which="major", linestyle="-", linewidth=0.7, alpha=0.45)
TICK_KW = dict(which="major", length=6, width=1.0, direction="out")
BAR_KW  = dict(linewidth=0)       # bars: solid saturated colour, no outline (seaborn adds a white one)

# One palette for every figure: the saturated version for bars, lines and
# markers; the light one for background areas (bands, outlines of regions).
FILL = dict(blue="#B7D8EE", orange="#F5CAA0", green="#B6DEBF", purple="#D3C0EA", grey="#D9D9D9")
LINE = dict(blue="#2C7FB8", orange="#E6862A", green="#3A9D5D", purple="#8A5FBF", grey="#7F7F7F")


def apply(font_scale: float) -> None:
    """Apply shared paper style. Call once before creating any figure."""
    sns.set_theme(
        context="paper", style="ticks",
        rc={"xtick.direction": "out", "ytick.direction": "out"},
        font_scale=font_scale,
    )
    plt.rcParams.update({
        "font.family": "serif",
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
    })
