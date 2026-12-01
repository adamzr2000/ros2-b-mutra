#!/usr/bin/env python3
"""
Gas and transaction size of one attestation, per contract function, as a
LaTeX table: Prove (the prover) and Vote (the two verifiers' calls, summed;
each is printed), and the total. Gas: experiment_attestation_sc.py
(gas.csv, every agent eligible). Transaction size: the signed transactions
of the testbed (experiment_blockchain_impact.py, transactions.csv). Each value is the median over all numbers
of agents: gas does not depend on them (the spread over N is printed).
Writes attestation_sc_gas_table.tex.

    python3 attestation_sc_gas_table.py [--data DIR]
"""

from collections import defaultdict

import numpy as np

import plot_data

ROWS = [  # (function, called by, [(scenario, function, path) in gas.csv]: one per call, summed)
    ("Prove", "Prover", [("steady", "Prove", "to_jury")]),
    ("Vote", "2 verifiers", [("steady", "Vote", "first"), ("steady", "Vote", "closing")]),
]


def main():
    data = plot_data.Data("attestation-sc")
    runs = [r for runs in data.conditions().values() for r in runs]
    if not runs:
        raise SystemExit("no gas data")
    run = max(runs, key=lambda r: r.path.name)            # the latest run
    gas = defaultdict(lambda: defaultdict(list))           # (scenario, function, path) -> agents -> [gas]
    for row in run.csv("gas.csv"):
        gas[(row["scenario"], row["function"], row["path"])][int(row["agents"])].append(int(row["gas"]))

    # Transaction size: the signed transactions of the testbed (experiment_blockchain_impact.py,
    # transactions.csv of every condition), median per function.
    sizes = defaultdict(list)
    bi = plot_data.Data("blockchain-impact")
    for runs_ in bi.conditions().values():
        for r in runs_:
            for t in r.csv("transactions.csv"):
                sizes[t["function"]].append(int(t["tx_bytes"]))
    data.synthetic |= bi.synthetic

    rows, total, total_size = [], 0, 0
    for label, sender, keys in ROWS:
        calls = []
        for key in keys:
            if not gas[key]:
                raise SystemExit(f"no {key} in {run.path}")
            calls.append(int(round(np.median([g for v in gas[key].values() for g in v]))))
            per_n = {n: np.median(v) for n, v in gas[key].items()}
            print(f"{label} {key[2]}: {calls[-1]:,} gas (median over N {min(per_n)}-{max(per_n)}, spread of the "
                  f"per-N medians {max(per_n.values()) - min(per_n.values()):.0f} gas)")
        size = int(np.median(sizes[label])) * len(keys) if sizes[label] else 0
        print(f"{label}: tx size {sorted(set(sizes[label]))[:5]} bytes per call ({len(sizes[label])} transactions)")
        rows.append([label, sender, f"{sum(calls):,}", f"{size:,}"])
        total += sum(calls)
        total_size += size
    rows.append(["Attestation (total)", "", f"{total:,}", f"{total_size:,}"])
    plot_data.table("Gas and transaction size per attestation", ["Function", "Called by", "Gas", "Tx size (bytes)"], rows)

    # IEEEtran style: caption above, \hline rules (no extra package), wider rows.
    lines = [r"\begin{table}[!t]", r"\renewcommand{\arraystretch}{1.3}",
             r"\caption{Gas and Transaction Size per Attestation}", r"\label{tab:gas}", r"\centering",
             r"\begin{tabular}{llrr}", r"\hline", r"Function & Called by & Gas & Tx size (bytes) \\", r"\hline"]
    lines += [rf"\texttt{{{t}}} & {s} & {g} & {b} \\" for t, s, g, b in rows[:-1]]
    lines += [r"\hline", rf"\textbf{{Attestation (total)}} & & \textbf{{{rows[-1][2]}}} & \textbf{{{rows[-1][3]}}} \\",
              r"\hline",
              r"\end{tabular}", r"\end{table}"]
    tex = "\n".join(lines).replace(",", "{,}")
    name = "attestation_sc_gas_table" + ("_synthetic" if data.synthetic else "")
    out = plot_data.PLOT_DIR / f"{name}.tex"
    out.write_text(tex + "\n")
    print(f"→ {out.relative_to(plot_data.PLOT_DIR.parent.parent)}")


if __name__ == "__main__":
    main()
