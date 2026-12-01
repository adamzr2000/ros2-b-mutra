#!/usr/bin/env python3
"""
Gas per attestation path (experiment_attestation_sc.py, gas.csv), as a
LaTeX table: the paths the paper explains, with every agent eligible.

  Attestation judged by the jury     Prove + first Vote (draws the jury) + closing Vote
  Attestation judged by the SECaaS   Prove + VerifyBySECaaS (bootstrap)
  Attestation judged as failed       Prove + first Vote + closing Vote, both against
  Robot onboarding (once)            RegisterAgent + the admins' SetReference approvals

Each transaction: the median over all numbers of agents (the gas does not
depend on them: the spread over N is printed). The transactions of RANGED,
whose gas depends on the contract's state (the first entries of its lists),
are given as their range. Writes attestation_sc_gas_table.tex.

    python3 attestation_sc_gas_table.py [--data DIR]
"""

from collections import defaultdict

import numpy as np

import plot_data

RANGED = {("bootstrap", "VerifyBySECaaS", "bootstrap"), ("setup", "RegisterAgent", "register")}
ROWS = [
    ("Attestation judged by the jury", [("steady", "Prove", "to_jury"), ("steady", "Vote", "first"),
                                        ("steady", "Vote", "closing")]),
    ("Attestation judged by the SECaaS", [("bootstrap", "Prove", "to_secaas"),
                                          ("bootstrap", "VerifyBySECaaS", "bootstrap")]),
    ("Attestation judged as failed", [("failure", "Prove", "to_jury"), ("failure", "Vote", "first_against"),
                                      ("failure", "Vote", "closing_against")]),
    ("Robot onboarding (once)", [("setup", "RegisterAgent", "register"), ("setup", "SetReference", "approval"),
                                 ("setup", "SetReference", "final_approval")]),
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

    lines = [r"\begin{tabular}{lll}", r"\toprule", r"Path & Transactions & Gas \\", r"\midrule"]
    for label, parts in ROWS:
        values, names = [], []                             # values: (low, high)
        for key in parts:
            per_n = {n: np.median(v) for n, v in gas[key].items()}
            if not per_n:
                raise SystemExit(f"no {key} in {run.path}")
            every = [g for v in gas[key].values() for g in v]
            med = int(round(np.median(every)))
            spread = max(per_n.values()) - min(per_n.values())
            print(f"{label:34s} {key[1]:15s} {key[2]:16s} {med:8,d}  [{min(every):,}-{max(every):,}]  "
                  f"(spread of the median over N {min(per_n)}-{max(per_n)}: {spread:,.0f})")
            values.append((min(every), max(every)) if key in RANGED else (med, med))
            names.append(key[1])
        names = [f"{names.count(n)} {n}s" if names.count(n) > 1 else n for n in dict.fromkeys(names)]
        fmt = lambda lo, hi: f"{lo:,}" if lo == hi else f"{lo:,}--{hi:,}"
        terms = " + ".join(fmt(*v) for v in values)
        total = fmt(sum(v[0] for v in values), sum(v[1] for v in values))
        lines.append(f"{label} & {' + '.join(names)} & {terms} = \\textbf{{{total}}} \\\\")
    lines += [r"\bottomrule", r"\end{tabular}"]
    tex = "\n".join(lines).replace(",", "{,}")
    name = "attestation_sc_gas_table" + ("_synthetic" if data.synthetic else "")
    out = plot_data.PLOT_DIR / f"{name}.tex"
    out.write_text(tex + "\n")
    print(tex)
    print(f"→ {out.relative_to(plot_data.PLOT_DIR.parent.parent)}")


if __name__ == "__main__":
    main()
