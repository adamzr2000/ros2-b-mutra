#!/usr/bin/env python3
"""
Storage per day, month and year, as a LaTeX table (experiment_blockchain_impact.py,
SSP 10 s): for every number of robots N and IterQ K, the growth of the ledger
(the bytes of the blocks of the window, exact, extrapolated), and the size of
the SECaaS database (it does not grow: the service keeps the references only,
every attestation is on the ledger). Ledger values include the idle chain's
own growth (empty blocks), printed below the table. Writes
blockchain_impact_table.tex.

    python3 blockchain_impact_table.py [--data DIR]
"""

from collections import defaultdict

import numpy as np

import plot_data
from plot_data import num

SSP_MS = 10000
DAYS_PER_MONTH = 365 / 12


def main():
    data = plot_data.Data("blockchain-impact")
    mb_day = defaultdict(dict)                      # condition -> N -> ledger MB/day
    service = {}                                    # N -> SECaaS database MB (end of the K runs)
    for name, runs in data.conditions().items():
        if plot_data.field(name, "SSP") != SSP_MS:
            continue
        cond, n = name.rsplit("-", 1)[1], plot_data.field(name, "N")
        mb_day[cond][n] = np.mean([sum(num(b["size_bytes"]) for b in r.csv("blocks.csv"))
                                   * 86400 / r.meta["window_measured_s"] / 1e6 for r in runs])
        service[n] = max(service.get(n, 0), max(r.meta["secaas_db_bytes_end"] for r in runs) / 1e6)
        grew = [r.meta["secaas_db_bytes_end"] - r.meta["secaas_db_bytes_start"] for r in runs]
        if any(grew):
            print(f"note: the SECaaS database grew in {name}: {grew} bytes")
    ks = sorted(int(c[1:]) for c in mb_day if c != "idle")
    if not ks:
        raise SystemExit(f"no runs at SSP {SSP_MS} ms")
    all_n = sorted({n for by_n in mb_day.values() for n in by_n})

    def cells(v):                                   # day (MB), month (GB), year (GB)
        return [f"{v:.0f}", f"{v * DAYS_PER_MONTH / 1000:.1f}", f"{v * 365 / 1000:.1f}"]

    rows = [[n] + sum((cells(mb_day[f"K{k}"][n]) if n in mb_day[f"K{k}"] else ["-"] * 3 for k in ks), [])
            + [f"{service[n]:.1f}"] for n in all_n]
    headers = ["N"] + [f"IterQ {k}: {p}" for k in ks for p in ("day (MB)", "month (GB)", "year (GB)")] + ["SECaaS (MB)"]
    plot_data.table("Ledger growth per day, month and year; SECaaS database size", headers, rows)
    if "idle" in mb_day:
        idle = np.mean(list(mb_day["idle"].values()))
        print(f"idle chain (included above): {idle:.1f} MB/day, {idle * DAYS_PER_MONTH / 1000:.1f} GB/month, "
              f"{idle * 365 / 1000:.1f} GB/year")

    cols = "r" + "rrr" * len(ks) + "r"
    lines = [rf"\begin{{tabular}}{{{cols}}}", r"\toprule",
             " & " + " & ".join(rf"\multicolumn{{3}}{{c}}{{IterQ = {k}}}" for k in ks) + r" & SECaaS \\",
             " ".join(rf"\cmidrule(lr){{{2 + 3 * i}-{4 + 3 * i}}}" for i in range(len(ks))),
             "$N$ & " + " & ".join(["Day (MB) & Month (GB) & Year (GB)"] * len(ks)) + r" & (MB) \\", r"\midrule"]
    lines += [" & ".join(str(c) for c in r) + r" \\" for r in rows]
    lines += [r"\bottomrule", r"\end{tabular}"]
    name = "blockchain_impact_table" + ("_synthetic" if data.synthetic else "")
    out = plot_data.PLOT_DIR / f"{name}.tex"
    out.write_text("\n".join(lines) + "\n")
    print(f"→ {out.relative_to(plot_data.PLOT_DIR.parent.parent)}")


if __name__ == "__main__":
    main()
