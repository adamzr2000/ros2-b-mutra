#!/usr/bin/env python3
"""
Synthetic data for preparing the paper plots before the final runs.

Writes experiments/data-synthetic/<experiment>/... in the exact layout and
columns of the experiment scripts, with values drawn to approximate what the
preliminary runs measured (contract V3, jury of 2, 2 s blocks, SSP 10 s).
Every meta.json has "synthetic": true, so the plots mark their output.

Not synthesized, copied from experiments/data when present (real runs):
attestation-sc (gas is deterministic) and tamper-impact (without the bags).

    python3 make_synthetic_data.py            # then: python3 <plot>.py --data ../data-synthetic
"""

import csv
import json
import math
import shutil
from pathlib import Path

import numpy as np

PLOT_DIR = Path(__file__).resolve().parent
REAL = PLOT_DIR.parent / "data"
OUT = PLOT_DIR.parent / "data-synthetic"
RNG = np.random.default_rng(7)

N_VALUES = [4, 10, 25, 50, 100]
SSP_MS = 10000
BLOCK_MS = 2000
T0_MS = 1_800_000_000_000
COMMON = {"contract": "AttestationManagerV3", "jury_size": 2, "jury_threshold": 2, "jury_timeout_blocks": 5,
          "block_period_s": 2, "sidecar_cpu_limit": "0.4", "synthetic": True, "problems": [],
          "gas_estimate_retries": 0, "git_commit": "synthetic"}
# Gas and signed bytes of the V3 transactions (experiment_attestation_sc.py, Besu).
GAS = {"Prove": 114865, "Vote1": 115637, "Vote2": 48656}
TX_BYTES = {"Prove": 233, "Vote": 169}
EMPTY_BLOCK_BYTES = 840


def write(folder: Path, meta: dict, files: dict):
    folder.mkdir(parents=True, exist_ok=True)
    for name, (columns, rows) in files.items():
        with open(folder / name, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
    with open(folder / "meta.json", "w") as f:
        json.dump(meta, f, indent=2)


def pos(x, lo=0.0):
    return max(lo, float(x))


def r3(x):
    return round(float(x), 3)


# ---------------------------------------------------------------- attestation protocol

PROVER_COLUMNS = ["round_id", "robot", "t_sent_ms", "evidence_ms", "presend_ms", "send_ms", "inclusion_ms",
                  "judgement_ms", "total_ms", "outcome"]
VERIFIER_COLUMNS = ["round_id", "verifier", "role", "t_detected_ms", "detect_ms", "queue_ms", "check_ms",
                    "read_ms", "compute_ms", "send_ms", "total_ms", "attempts", "verdict", "outcome"]
ROUND_COLUMNS = ["round_id", "prover", "prove_block", "close_block", "blocks_to_close", "closed_by", "verdict",
                 "votes"]
RESOURCE_COLUMNS = ["t_ms", "container", "cpu_percent", "mem_mb", "net_rx_kb", "net_tx_kb"]


def juror_row(rid, who, t, n, role):
    detect = pos(RNG.lognormal(math.log(3 + 0.12 * n), 0.4), 1)
    queue = 0.0 if RNG.random() < 1.2 / n else pos(RNG.exponential(1.4 * n))
    check = pos(RNG.normal(6 + 0.08 * n, 2), 2)
    row = {"round_id": rid, "verifier": who, "role": role, "t_detected_ms": int(t), "detect_ms": r3(detect),
           "queue_ms": r3(queue), "check_ms": r3(check)}
    if role == "candidate":
        row.update(total_ms=r3(detect + queue + check), outcome="not_drawn")
        return row
    read = pos(RNG.normal(4 + 0.12 * n, 1.5), 2)
    send = pos(RNG.normal(8 + 0.1 * n, 2), 4)
    row.update(read_ms=r3(read), compute_ms=0.015, send_ms=r3(send),
               total_ms=r3(detect + queue + check + read + 0.015 + send), attempts=1, verdict="success",
               outcome="sent")
    return row


def resources(containers, t_start, seconds, n, secaas_cpu):
    """Per-second samples; net_*_kb are cumulative since sampling started, as the collector writes them."""
    rows = []
    sent = {c: [0.0, 0.0] for c in containers}
    for s in range(int(seconds)):
        for c in containers:
            if c == "secaas":
                cpu, mem = pos(RNG.normal(secaas_cpu, 0.15)), 62 + 0.04 * n
                rx, tx = 3 + 0.4 * n, 2 + 0.1 * n
            else:
                spike = RNG.random() < 0.1
                cpu, mem = pos(RNG.normal(0.12 + 0.004 * n + (1.5 if spike else 0), 0.05)), 58 + 0.05 * n
                rx, tx = 2.4 + 0.175 * n, 1.6 + 0.054 * n     # KB/s, the preliminary runs
            if s:
                sent[c][0] += pos(RNG.normal(rx, 0.3 * rx))
                sent[c][1] += pos(RNG.normal(tx, 0.3 * tx))
            rows.append({"t_ms": t_start + 1000 * s + int(RNG.integers(0, 15)), "container": c,
                         "cpu_percent": round(cpu, 2), "mem_mb": round(mem + RNG.normal(0, 0.3), 2),
                         "net_rx_kb": round(sent[c][0], 1), "net_tx_kb": round(sent[c][1], 1)})
    return rows


def protocol_run(phase, n, run_no, rounds_per_robot=10):
    t_start = T0_MS + run_no * 10_000_000
    robots = [f"robot{i}" for i in range(1, n + 1)]
    prover, verifier, rounds = [], [], []
    first_block = 100
    if phase == "bootstrap":
        inclusion = RNG.uniform(150, 1900)       # all robots send at one point of the block period
        order = RNG.permutation(n)
        secaas_done = 0.0
        for k, i in enumerate(order):
            rid = f"attestation{RNG.integers(1 << 62):016x}"
            evidence, send = RNG.normal(9, 0.8), pos(RNG.lognormal(math.log(8), 0.3), 4)
            incl = inclusion + RNG.normal(0, 3)
            detect = pos(RNG.normal(10 + 1.4 * n, 3), 3)
            work = pos(RNG.normal(36, 6), 20)
            queue = secaas_done if k else 0.0
            secaas_done = queue + work
            total_secaas = detect + queue + work
            extra_blocks = int((total_secaas + 150) // BLOCK_MS)
            judgement = BLOCK_MS * (1 + extra_blocks) + RNG.normal(2, 8)
            t = t_start + k * 3
            prover.append({"round_id": rid, "robot": robots[i], "t_sent_ms": t, "evidence_ms": r3(evidence),
                           "presend_ms": 0.05, "send_ms": r3(send), "inclusion_ms": r3(incl),
                           "judgement_ms": r3(judgement), "total_ms": r3(evidence + send + incl + judgement + 1),
                           "outcome": "success"})
            verifier.append({"round_id": rid, "verifier": "secaas", "role": "secaas", "t_detected_ms": t + int(incl),
                             "detect_ms": r3(detect), "queue_ms": r3(queue), "check_ms": r3(work * 0.25),
                             "read_ms": r3(work * 0.3), "compute_ms": 0.03, "send_ms": r3(work * 0.45),
                             "total_ms": r3(total_secaas), "attempts": 1, "verdict": "success", "outcome": "sent"})
            rounds.append({"round_id": rid, "prover": robots[i], "prove_block": first_block,
                           "close_block": first_block + 1 + extra_blocks, "blocks_to_close": 1 + extra_blocks,
                           "closed_by": "secaas", "verdict": "success", "votes": 0})
        duration = 8
    else:
        offsets = RNG.uniform(0, SSP_MS, n)
        for r in range(rounds_per_robot):
            for i, robot in enumerate(robots):
                rid = f"attestation{RNG.integers(1 << 62):016x}"
                t = int(t_start + offsets[i] + r * (SSP_MS + 3100))
                evidence, send = RNG.normal(9, 0.8), pos(RNG.lognormal(math.log(7), 0.25), 4)
                incl = RNG.uniform(100, 1990)
                judgement = RNG.normal(2004 + 0.08 * n, 12)
                prover.append({"round_id": rid, "robot": robot, "t_sent_ms": t, "evidence_ms": r3(evidence),
                               "presend_ms": 0.05, "send_ms": r3(send), "inclusion_ms": r3(incl),
                               "judgement_ms": r3(judgement),
                               "total_ms": r3(evidence + 0.05 + send + incl + judgement + RNG.uniform(0.5, 3)),
                               "outcome": "success"})
                others = [x for x in robots if x != robot]
                jury = set(RNG.choice(len(others), 2, replace=False))
                for j, who in enumerate(others):
                    verifier.append(juror_row(rid, who, t + incl, n, "juror" if j in jury else "candidate"))
                block = first_block + int((t - t_start) // BLOCK_MS)
                rounds.append({"round_id": rid, "prover": robot, "prove_block": block, "close_block": block + 1,
                               "blocks_to_close": 1, "closed_by": "jury", "verdict": "success", "votes": 2})
        duration = rounds_per_robot * (SSP_MS + 3100) / 1000 + 10
    containers = ["secaas"] + [f"{r}-sidecar" for r in robots]
    secaas_cpu = 0.5 + (0.27 if phase == "bootstrap" else 0.1) * n   # decodes every event, judges or not
    meta = {**COMMON, "phase": phase, "robots": n, "ssp_ms": SSP_MS, "iterq": 1, "freshness_blocks": 15,
            "dummy": True, "deploy_mode": "remote", "hosts": ["10.5.1.20"], "ssp_mode": "fixed",
            "rounds_per_robot": 1 if phase == "bootstrap" else rounds_per_robot, "first_block": first_block,
            "last_block": first_block + int(duration * 1000 // BLOCK_MS), "duration_s": round(duration, 1),
            "all_success": True}
    write(OUT / "attestation-protocol" / phase / f"N{n}-SSP{SSP_MS}-K1" / f"run{run_no:02d}", meta, {
        "prover.csv": (PROVER_COLUMNS, prover),
        "verifier.csv": (VERIFIER_COLUMNS, sorted(verifier, key=lambda v: v["t_detected_ms"])),
        "resources.csv": (RESOURCE_COLUMNS, resources(containers, t_start, duration, n, secaas_cpu)),
        "rounds.csv": (ROUND_COLUMNS, rounds),
        "memory.csv": (["t_ms", "robot", "heap_live_mb", "heap_alloc_mb", "gc_cycles"], memory(robots, t_start, duration, n)),
    })


def memory(robots, t_start, seconds, n):
    """Go heap samples per sidecar (GET /memory): live heap after the last collection, allocated now."""
    rows = []
    for robot in robots:
        cycles = 0
        for s in range(int(seconds)):
            cycles += int(RNG.random() < 0.05 + 0.002 * n)
            live = 9 + 0.04 * n + RNG.normal(0, 0.3)
            rows.append({"t_ms": t_start + 1000 * s, "robot": robot, "heap_live_mb": round(live, 2),
                         "heap_alloc_mb": round(live + RNG.uniform(0, 12), 2), "gc_cycles": cycles})
    return rows


# ---------------------------------------------------------------- blockchain impact

BLOCK_COLUMNS = ["block", "timestamp", "tx_count", "gas_used", "gas_limit", "size_bytes"]
TX_COLUMNS = ["block", "sender", "function", "round_id", "gas_used", "status", "calldata_bytes", "tx_bytes",
              "log_bytes", "events"]
BI_ROUND_COLUMNS = ROUND_COLUMNS + ["gas_prove", "gas_votes", "gas_secaas", "gas_expire", "gas_reverted"]
VALIDATORS = [f"quorum-test-network-validator{i}-1" for i in range(1, 5)]


def blockchain_run(n, condition, window_s=600):
    k = None if condition == "idle" else int(condition[1:])
    blocks_n = window_s * 1000 // BLOCK_MS
    first = 1000
    per_block = [[] for _ in range(blocks_n)]
    rounds = []
    if k:
        cycle_ms = k * SSP_MS
        offsets = RNG.uniform(0, cycle_ms, n)
        for i in range(n):
            t = offsets[i]
            while t < window_s * 1000 - BLOCK_MS:
                b = int(t // BLOCK_MS)
                rid = f"attestation{RNG.integers(1 << 62):016x}"
                jurors = RNG.choice([x for x in range(n) if x != i], 2, replace=False)
                per_block[b].append(("Prove", f"robot{i + 1}", rid))
                per_block[b + 1].append(("Vote", f"robot{jurors[0] + 1}", rid))
                per_block[b + 1].append(("Vote", f"robot{jurors[1] + 1}", rid))
                rounds.append({"round_id": rid, "prover": f"robot{i + 1}", "prove_block": first + b,
                               "close_block": first + b + 1, "blocks_to_close": 1, "closed_by": "jury",
                               "verdict": "success", "votes": 2, "gas_prove": GAS["Prove"],
                               "gas_votes": GAS["Vote1"] + GAS["Vote2"], "gas_secaas": 0, "gas_expire": 0,
                               "gas_reverted": 0})
                t += cycle_ms + 3000          # a round lasts ~1.5 blocks before the next batch starts
    blocks, txs, tx_bytes_total = [], [], 0
    for b, items in enumerate(per_block):
        votes_seen, gas, size = {}, 0, EMPTY_BLOCK_BYTES
        for fn, sender, rid in items:
            if fn == "Prove":
                g, tb, cd, lb, ev = GAS["Prove"], TX_BYTES["Prove"], 132, 64, "ReadyForEvaluation"
            else:
                first_vote = votes_seen.setdefault(rid, 0) == 0
                votes_seen[rid] += 1
                g = GAS["Vote1"] if first_vote else GAS["Vote2"]
                tb, cd = TX_BYTES["Vote"], 68
                lb, ev = (128, "VoteCast") if first_vote else (192, "VoteCast|AttestationCompleted")
            gas += g
            size += tb
            tx_bytes_total += tb
            txs.append({"block": first + b, "sender": sender, "function": fn, "round_id": rid, "gas_used": g,
                        "status": 1, "calldata_bytes": cd, "tx_bytes": tb, "log_bytes": lb, "events": ev})
        blocks.append({"block": first + b, "timestamp": 1_800_000_000 + 2 * b, "tx_count": len(items),
                       "gas_used": gas, "gas_limit": 16234336, "size_bytes": size})
    tx_rate = len(txs) / window_s
    validators = []
    sent = {v: [0.0, 0.0] for v in VALIDATORS}          # cumulative, as the collector writes them
    for s in range(window_s):
        for v in VALIDATORS:
            if s:
                sent[v][0] += pos(RNG.normal(1 + 0.6 * tx_rate, 0.3))
                sent[v][1] += pos(RNG.normal(1 + 0.6 * tx_rate, 0.3))
            validators.append({"t_ms": T0_MS + 1000 * s, "container": v,
                               "cpu_percent": round(pos(RNG.normal(4 + 0.9 * tx_rate, 1 + 0.1 * tx_rate)), 2),
                               "mem_mb": round(455 + 0.02 * s + RNG.normal(0, 1), 2),
                               "net_rx_kb": round(sent[v][0], 1), "net_tx_kb": round(sent[v][1], 1)})
    db_growth = int(2.2 * EMPTY_BLOCK_BYTES * blocks_n + 24 * tx_bytes_total)
    db_start = {v: 50_000_000 for v in VALIDATORS}
    meta = {**COMMON, "robots": n, "ssp_ms": SSP_MS, "freshness_blocks": 105, "deploy_mode": "remote",
            "hosts": ["10.5.1.20"], "window_s": window_s, "cooldown_s": 20, "condition": condition, "iterq": k,
            "first_block": first, "last_block": first + blocks_n - 1, "window_measured_s": float(window_s),
            "validator_db_bytes_start": db_start,
            "validator_db_bytes_end": {v: db_start[v] + int(db_growth * RNG.normal(1, 0.03)) for v in VALIDATORS},
            "secaas_db_bytes_start": 8_000_000, "secaas_db_bytes_end": 8_000_000, "rounds": len(rounds)}
    write(OUT / "blockchain-impact" / f"N{n}-SSP{SSP_MS}-{condition}" / "run01", meta, {
        "blocks.csv": (BLOCK_COLUMNS, blocks), "transactions.csv": (TX_COLUMNS, txs),
        "rounds.csv": (BI_ROUND_COLUMNS, rounds), "validators.csv": (RESOURCE_COLUMNS, validators)})


# ---------------------------------------------------------------- robot impact

def robot_impact_run(condition, ssp_ms, run_no, window_s=60, tf_hz=30):
    period_ms = 1000 / tf_hz
    reads_per_s = 0 if not ssp_ms else 1000 / (ssp_ms + 10)
    jitter = 0.08 + 0.0006 * reads_per_s          # more memory reads, slightly more jitter
    n = int(window_s * tf_hz)
    gaps = period_ms + RNG.normal(0, jitter, n) + RNG.exponential(0.05 + 0.0015 * reads_per_s, n)
    t_recv = (T0_MS * 1_000_000 + np.cumsum(gaps) * 1e6).astype(np.int64)
    stamps = (np.arange(n) * period_ms * 1e6).astype(np.int64)
    arrivals = [{"t_recv_ns": int(a), "ros_stamp_ns": int(b)} for a, b in zip(t_recv, stamps)]
    res = []
    for s in range(window_s):
        res.append({"t_ms": T0_MS + 1000 * s, "container": "robot1",
                    "cpu_percent": round(pos(RNG.normal(12, 1)), 2), "mem_mb": 95.0, "net_rx_kb": 0, "net_tx_kb": 0})
        res.append({"t_ms": T0_MS + 1000 * s, "container": "robot1-sidecar",
                    "cpu_percent": round(pos(RNG.normal(0.1 + 0.9 * reads_per_s, 0.05)), 2), "mem_mb": 60.0,
                    "net_rx_kb": 0, "net_tx_kb": 0})
    k = None if not ssp_ms else max(1, int(5000 // (ssp_ms + 10)))
    meta = {**COMMON, "dummy": False, "robots": 1, "gazebo_world": "empty", "window_s": window_s, "settle_s": 10,
            "cooldown_s": 10, "iterq": 500, "condition": condition, "ssp_ms": ssp_ms,
            "measurements_per_round": k, "measurement_ms": 10.0, "window_measured_s": float(window_s),
            "arrivals": n, "memory_reads": int(reads_per_s * window_s),
            "memory_reads_per_s": round(reads_per_s, 2), "rounds_succeeded": 0 if not ssp_ms else 12}
    write(OUT / "robot-impact" / condition / f"run{run_no:02d}", meta, {
        "arrivals.csv": (["t_recv_ns", "ros_stamp_ns"], arrivals), "resources.csv": (RESOURCE_COLUMNS, res)})


# ---------------------------------------------------------------- tamper detection

TRIAL_COLUMNS = ["trial", "t_tamper_ms", "t_restore_ms", "round_id", "t_measure_ms", "wait_ms", "evidence_ms",
                 "presend_ms", "send_ms", "inclusion_ms", "judgement_ms", "round_ms", "latency_ms", "verdict",
                 "closed_by", "votes", "detected", "recovered"]


def tamper_detection_run(ssp_ms, trials=10):
    rows = []
    t = T0_MS
    for i in range(1, trials + 1):
        wait = ssp_ms - RNG.uniform(120, 260)          # tampering right after a measurement
        ev, send = RNG.normal(9, 0.8), RNG.normal(8, 1.5)
        incl, judg = RNG.uniform(100, 1990), RNG.normal(2005, 10)
        round_ms = ev + 0.05 + send + incl + judg
        rows.append({"trial": i, "t_tamper_ms": t, "t_restore_ms": int(t + wait + round_ms + 200),
                     "round_id": f"attestation{RNG.integers(1 << 62):016x}", "t_measure_ms": int(t + wait),
                     "wait_ms": int(wait), "evidence_ms": r3(ev), "presend_ms": 0.05, "send_ms": r3(send),
                     "inclusion_ms": r3(incl), "judgement_ms": r3(judg), "round_ms": r3(round_ms),
                     "latency_ms": int(wait + round_ms), "verdict": "failure", "closed_by": "jury", "votes": 2,
                     "detected": 1, "recovered": 1})
        t += 3 * ssp_ms + 30000
    meta = {**COMMON, "robots": 4, "target": "robot_state_publisher", "gazebo_world": "empty", "iterq": 1,
            "cooldown_s": 10, "ssp_ms": ssp_ms, "trials": trials, "detected": trials, "freshness_blocks": 15}
    write(OUT / "tamper-detection" / f"SSP{ssp_ms}" / "run01", meta, {"trials.csv": (TRIAL_COLUMNS, rows)})


# ---------------------------------------------------------------- TOCTOU

TOCTOU_COLUMNS = ["trial", "ratio", "tau_ms", "t_anchor_ms", "t_tamper_ms", "t_restore_ms", "measurements",
                  "failures", "successes", "stale", "other", "verdicts", "detected", "complete"]
RATIOS = [0.05, 0.1, 0.25, 0.5, 1.0, 2.0]


def toctou_run(mode, robot, trials=40):
    plan = [r for r in RATIOS for _ in range(trials)]
    RNG.shuffle(plan)
    rows, t = [], T0_MS
    for i, ratio in enumerate(plan, 1):
        tau = ratio * SSP_MS
        if mode == "fixed":
            m = int(tau // SSP_MS)                       # the next measurement is one SSP after the anchor
        else:
            m = int(RNG.poisson(tau / SSP_MS))
        rows.append({"trial": i, "ratio": ratio, "tau_ms": int(tau), "t_anchor_ms": t, "t_tamper_ms": t + 170,
                     "t_restore_ms": int(t + 170 + tau), "measurements": m, "failures": m, "successes": 0,
                     "stale": 0, "other": 0, "verdicts": "|".join(["failure"] * m), "detected": int(m > 0),
                     "complete": 1})
        t += int(tau + 3 * SSP_MS)
    meta = {**COMMON, "robots": 4, "target": "robot_state_publisher", "gazebo_world": "empty",
            "freshness_blocks": 15, "iterq": 1, "ratios": RATIOS, "trials_per_ratio": trials, "robot": robot,
            "ssp_ms": SSP_MS, "mode": mode, "trials": len(rows), "detected": sum(r["detected"] for r in rows)}
    write(OUT / "toctou" / f"{mode}-SSP{SSP_MS}" / "run01", meta, {"trials.csv": (TOCTOU_COLUMNS, rows)})


# ---------------------------------------------------------------- real data copied

def copy_real():
    sc = REAL / "attestation-sc"
    if sc.is_dir():
        shutil.copytree(sc, OUT / "attestation-sc")
    ti = REAL / "tamper-impact"
    if ti.is_dir():
        shutil.copytree(ti, OUT / "tamper-impact", ignore=shutil.ignore_patterns("bag", "start.log", ".*"))


def main():
    if OUT.exists():
        shutil.rmtree(OUT)
    for n in N_VALUES:
        for run_no in (1, 2, 3):
            protocol_run("continuous", n, run_no)
            protocol_run("bootstrap", n, run_no)
        for cond in ("idle", "K1", "K5", "K10"):
            blockchain_run(n, cond)
        print(f"protocol and blockchain impact: N={n}")
    for run_no in (1, 2, 3):
        robot_impact_run("baseline", None, run_no)
        for ssp in (10000, 5000, 1000, 100, 10):
            robot_impact_run(f"SSP{ssp}", ssp, run_no)
    for ssp in (5000, 10000, 20000, 40000):
        tamper_detection_run(ssp)
    toctou_run("fixed", "robot1")
    toctou_run("exp", "robot2")
    copy_real()
    print(f"→ {OUT.relative_to(PLOT_DIR.parent.parent)}")


if __name__ == "__main__":
    main()
