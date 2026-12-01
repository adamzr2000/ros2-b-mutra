#!/usr/bin/env python3
"""
Shared data access for the paper plots.

Every plot reads an experiment folder in the layout the experiment scripts
write: <data>/<experiment>/<condition>/runNN/ with meta.json and CSVs.
<data> is experiments/data by default; --data experiments/data-synthetic
plots the synthetic data of make_synthetic_data.py instead.

A plot that read any synthetic run gets a "SYNTHETIC DATA" watermark and is
saved as <name>_synthetic.pdf, so it cannot be mistaken for a result.

    import plot_data
    data = plot_data.Data("attestation-protocol")      # parses --data
    for cond, runs in data.conditions("continuous").items():
        for run in runs:
            run.meta, run.csv("prover.csv")
    data.save(fig, "attestation_protocol_latency")
"""

import argparse
import csv
import json
import re
from functools import cached_property
from pathlib import Path

PLOT_DIR = Path(__file__).resolve().parent
DEFAULT_DATA = PLOT_DIR.parent / "data"


def num(v):
    """CSV cell to float, None when empty."""
    return float(v) if v not in ("", None) else None


class Run:
    def __init__(self, path: Path):
        self.path = path

    @cached_property
    def meta(self) -> dict:
        with open(self.path / "meta.json") as f:
            return json.load(f)

    def csv(self, name: str) -> list:
        with open(self.path / name, newline="") as f:
            return list(csv.DictReader(f))

    def json(self, name: str) -> dict:
        with open(self.path / name) as f:
            return json.load(f)


class Data:
    def __init__(self, experiment: str, argv=None):
        p = argparse.ArgumentParser()
        p.add_argument("--data", default=str(DEFAULT_DATA), help="data root (default: experiments/data)")
        args, _ = p.parse_known_args(argv)
        self.root = Path(args.data).resolve() / experiment
        if not self.root.is_dir():
            raise SystemExit(f"no data: {self.root}")
        self.synthetic = False

    def runs(self, condition_dir: Path) -> list:
        """The complete runs of a condition (runNN/, not the .runNN.tmp/ in progress)."""
        runs = [Run(d) for d in sorted(condition_dir.glob("run[0-9]*")) if (d / "meta.json").exists()]
        self.synthetic |= any(r.meta.get("synthetic") for r in runs)
        return runs

    def conditions(self, sub: str = "") -> dict:
        """{condition folder name: [Run]}, conditions without runs left out."""
        base = self.root / sub if sub else self.root
        out = {}
        for d in sorted(base.iterdir()) if base.is_dir() else []:
            if d.is_dir() and not d.name.startswith("."):
                runs = self.runs(d)
                if runs:
                    out[d.name] = runs
        return out

    def save(self, fig, name: str):
        if self.synthetic:
            fig.text(0.5, 0.5, "SYNTHETIC DATA", transform=fig.transFigure, ha="center", va="center",
                     rotation=25, fontsize=44, color="red", alpha=0.18, zorder=100)
            name += "_synthetic"
        out = PLOT_DIR / f"{name}.pdf"
        fig.savefig(out, dpi=300, bbox_inches="tight")
        print(f"→ {out.relative_to(PLOT_DIR.parent.parent)}" + ("  (synthetic data)" if self.synthetic else ""))


def field(name: str, key: str):
    """Integer after key in a condition name: field('N16-SSP10000-K1', 'N') == 16."""
    m = re.search(rf"(?:^|-){key}(\d+)", name)
    return int(m.group(1)) if m else None


def table(title: str, headers: list, rows: list):
    """Prints the values a figure shows, as an aligned table."""
    cells = [[str(h) for h in headers]] + [[str(c) for c in r] for r in rows]
    widths = [max(len(r[i]) for r in cells) for i in range(len(headers))]
    line = lambda r: "  ".join(c.rjust(w) for c, w in zip(r, widths))
    print(f"\n{title}")
    print(line(cells[0]))
    print("  ".join("-" * w for w in widths))
    for r in cells[1:]:
        print(line(r))
