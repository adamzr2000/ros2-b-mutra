# Experiments

How to run each experiment for the final results (contract V3). Each one is a script
`experiment_<name>.py` that writes to `experiments/data/<name>/`.

## Data status

| # | Experiment | Data | To do |
|---|---|---|---|
| 1 | Attestation protocol | removed | rerun (sidecar changed: streamed hash) |
| 2 | Robot impact | removed | rerun (streamed hash; robot and sidecar now share one core) |
| 3 | Blockchain impact | valid | - |
| 4 | Smart contract gas | valid | - |
| 5 | Tamper detection | valid | - |
| 6 | Tamper impact | valid (SSP 10, 40 s) | optional: add SSP 5, 20 s |
| 7 | TOCTOU | valid | optional: more random-schedule trials |

The streamed hash reads the attested memory in 64 KB chunks instead of one buffer: same
digest, less sidecar memory. It changes what 1 and 2 measure, not 3 to 7 (ledger, gas, and
detection, which depends on the digest and on seconds-scale timing).

## Before running

- Robots run on nextnet (`nextnet@10.5.1.20`); update it first: `git pull`, then
  `cd dockerfiles && make all`. Check the GPU: `docker info | grep -i nvidia`.
- Where each experiment runs:
  - 1 and 3 (dummy robots): from d-mutra, with `--remote` (robots and sidecars on nextnet;
    Besu, the SECaaS and monitoring on d-mutra; nextnet must reach d-mutra's ports
    21001-21004 and 22001-22004).
  - 2, 5, 6 and 7 (Gazebo): on nextnet. Copy their `experiments/data/` folders back to d-mutra.
  - 4: anywhere (no stack).
- One experiment at a time per host (a second one refuses to start). Never run one on d-mutra
  while a Gazebo one runs on nextnet.
- After rebuilding the sidecar image, deploy again (`./start.sh`, or the scripts that deploy
  themselves): the references must match the new binary.
- Long runs survive a closed SSH session if detached:
  `setsid nohup python3 -u experiment_<name>.py ... > experiments/data/.<name>.log 2>&1 < /dev/null &`
- Each run writes a `meta.json`: `problems` must be empty; `gas_estimate_retries` flags runs
  slowed by Besu retries (~100 ms each).
- 100 robots: `start.sh --remote` checks nextnet's memory (~150 MB per robot + 2 GB) and
  neighbour table (`gc_thresh3` ≥ 2 x robots², at least 8192; it prints the `sysctl`; use 65536).

## 1. Attestation protocol: latency and resources (~40 min per N, from d-mutra)

```bash
for n in 4 10 25 50 100; do
  ./stop.sh; ./start.sh --dummy --robots $n --remote &&
  python3 experiment_attestation_protocol.py --phase continuous --runs 20 --rounds 10
done
```

## 2. Robot impact: effect of the measurement rate on the robot (~25 min, on nextnet)

```bash
python3 experiment_robot_impact.py --runs 3 --window 60 --gpu
```

Deploys its own stack (1 Gazebo robot, sidecar without CPU cap). Measures the /tf intervals of
`robot_state_publisher`, the attested process, without attestation and at SSP 10 s, 1 s,
100 ms, 10 ms. The robot and its sidecar share one core (the host's last; `--cores C`): the
worst case, where measuring competes with the attested process. Gazebo is not pinned.

## 3. Blockchain impact: ledger growth (~50 min per N, from d-mutra)

```bash
for n in 4 10 25 50 100; do
  ./stop.sh; ./start.sh --dummy --robots $n --ssp 10000 --iterq 10 --remote &&
  python3 experiment_blockchain_impact.py
done
```

Idle, IterQ 1, 5, 10 at SSP 10 s, 600 s each.

## 4. Smart contract: gas per function and path (~2 min)

```bash
python3 experiment_attestation_sc.py
```

## 5. Tamper detection: time to detection (~25 min, on nextnet)

```bash
./start.sh --robots 4 --iterq 1 --gpu
python3 experiment_tamper_detection.py
```

SSP 5, 10, 20, 40 s; 10 trials each.

## 6. Tamper impact: formation mission (~3.3 h, on nextnet)

```bash
python3 experiment_tamper_impact.py --reps 3 --gpu
```

Deploys its own stack for every run. Baseline, unmitigated (SSP 10 s), mitigated (SSP 5, 10, 20,
40 s). To add only the missing mitigated SSPs (existing folders are kept):

```bash
python3 experiment_tamper_impact.py --reps 3 --scenarios mitigated --mitigated-ssp 5000,20000 --gpu
```

## 7. TOCTOU: tamper-run-restore attacks (~2 h, on nextnet)

```bash
./start.sh --robots 4 --iterq 1 --gpu
python3 experiment_toctou.py
```

SSP 10 s, fixed and random schedule, attacks of 0.5 to 20 s, 40 trials each. More precision on
the plotted durations (shorter than the SSP; ~3.3 h, added as a new run):

```bash
python3 experiment_toctou.py --modes exp --ratios 0.05,0.1,0.25,0.5 --trials 100
```

## Plots

In `experiments/plot/`; each script reads `experiments/data/` and writes `<script>.pdf`
(the gas table: `.tex`).

| # | Scripts |
|---|---|
| 1 | `attestation_protocol_latency.py`, `attestation_protocol_resources.py`, `attestation_protocol_resources_timeline.py` |
| 2 | `robot_impact_tf_interval_boxplot.py`, `robot_impact_tf_interval.py` (ECDF) |
| 3 | `blockchain_impact.py`, `blockchain_impact_table.py` (optional LaTeX table) |
| 4 | `attestation_sc_gas_table.py` |
| 5, 6 | `tamper_detection_time.py` (`--with-impact`: formation error on a second axis), `tamper_impact_trajectory.py`, `tamper_impact_formation_error.py`, `tamper_impact_progress.py` |
| 7 | `toctou_detection.py` (`--all`: also attacks of one SSP or more) |

`make_synthetic_data.py` writes approximate data to `experiments/data-synthetic/` for testing
the plots (`--data ../data-synthetic`); those plots are watermarked and saved as `*_synthetic.pdf`.

## After

```bash
./stop.sh
```
