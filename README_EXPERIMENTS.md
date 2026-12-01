# Experiments

How to run each experiment for the final results (contract V3). Each one is a
script `experiment_<name>.py` whose data goes to `experiments/data/<name>/`.

## Before the final runs

- Delete the test data: `rm -rf experiments/data/{attestation-protocol,blockchain-impact,robot-impact,tamper-detection,tamper-impact,toctou}`
  (keep `attestation-sc/`: gas is deterministic, its run is final).
- If the sidecar image was rebuilt (`cd dockerfiles && make attestation-sidecar`), run `./start.sh` again:
  the references must match the new binary.
- One experiment at a time: a second one refuses to start.
- Every run writes a `meta.json`. Check `problems` (empty when the run is consistent) and
  `gas_estimate_retries` (Besu estimates retried, +~100 ms each: flag the run if needed).
- Long runs survive a closed SSH session if started detached:
  `setsid nohup python3 -u experiment_<name>.py ... > experiments/data/.<name>.log 2>&1 < /dev/null &`
- Where they run: robots always run on nextnet (`nextnet@10.5.1.20`).
  - Experiments 1 and 3 (dummy robots) run from d-mutra with `--remote`: robots and sidecars on
    nextnet, Besu, the SECaaS and monitoring on d-mutra. Check that nextnet reaches d-mutra's
    ports 21001-21004 and 22001-22004.
  - Experiments 2, 5, 6 and 7 (Gazebo) run entirely on nextnet, with `--gpu`: update the repo
    there (`git pull`), build the images (`cd dockerfiles && make all`) and check that Docker sees the GPU
    (`docker info | grep -i nvidia`). Copy their `experiments/data/` folders back to d-mutra.
  - Experiment 4 runs anywhere (no stack).
  - Never run an experiment on d-mutra while a Gazebo one runs on nextnet: the lock is per host.
- Robots: at most 100 (one agent account each), all on nextnet. With `--remote`, `start.sh`
  refuses to start if nextnet lacks memory (~150 MB per robot + 2 GB) or its neighbour table
  is too small (`gc_thresh3` < 2 x robots^2, at least 8192: every robot's ROS 2 discovery reaches
  every other robot; it prints the `sysctl` to apply). For 100 robots set it to 65536 for good.

## 1. Attestation protocol: latency and resources (~40 min per N)

```bash
for n in 4 10 25 50 100; do
  ./stop.sh; ./start.sh --dummy --robots $n --remote &&
  python3 experiment_attestation_protocol.py --phase continuous --runs 20 --rounds 10
done
```

`--phase bootstrap|both` adds the first rounds after a chain reset, judged by the SECaaS.

## 2. Robot impact: effect of the measurement rate on the robot (~25 min, on nextnet)

```bash
./start.sh --robots 1 --no-cpu-limit --ssp 10 --iterq 500 --gpu
python3 experiment_robot_impact.py --runs 3 --window 60
```

Baseline and SSP 10 s, 5 s, 1 s, 100 ms, 10 ms.

## 3. Blockchain impact: ledger growth and validators (~50 min per N)

```bash
for n in 4 10 25 50 100; do
  ./stop.sh; ./start.sh --dummy --robots $n --ssp 10000 --iterq 10 --remote &&
  python3 experiment_blockchain_impact.py
done
```

Conditions idle, K1, K5, K10 at SSP 10 s, 600 s each. `--iterq` in `start.sh` is the largest K:
it sizes the contract's freshness window.

## 4. Smart contract: gas per function and path (~2 min, no stack needed)

```bash
python3 experiment_attestation_sc.py
```

## 5. Tamper detection: latency (~25 min, on nextnet)

```bash
./start.sh --robots 4 --iterq 1 --gpu
python3 experiment_tamper_detection.py
```

SSP 5, 10, 20, 40 s; 10 trials each.

## 6. Tamper impact: formation mission (~2 h, on nextnet)

```bash
python3 experiment_tamper_impact.py --reps 3 --gpu
```

Redeploys the stack itself for every run. Scenarios: baseline, unmitigated (SSP 10 s),
mitigated (SSP 10 s and 40 s).

## 7. TOCTOU: tamper-run-restore attacks (~1.5 h, on nextnet)

```bash
./start.sh --robots 4 --iterq 1 --gpu
python3 experiment_toctou.py
```

SSP 10 s, fixed and random (exp) schedule; attack duration 0.05 to 2 SSP (0.5 to 20 s); 40 trials each.

## Plots

In `experiments/plot/`, one script per figure named after its experiment, reading
`experiments/data/` directly; each writes `<script name>.pdf` (the gas table: `.tex`):

| Experiment | Scripts |
|---|---|
| 1 | `attestation_protocol_latency.py`, `attestation_protocol_resources.py`, `attestation_protocol_resources_timeline.py` |
| 2 | `robot_impact_tf_interval.py` |
| 3 | `blockchain_impact.py` (ledger growth per year), `blockchain_impact_table.py` (optional LaTeX table: per day, month, year) |
| 4 | `attestation_sc_gas_table.py` |
| 5 + 6 | `tamper_detection_time.py`, `tamper_impact_formation_error.py`, `tamper_impact_trajectory.py` |
| 7 | `toctou_detection.py` |

Before the final data exists, `python3 make_synthetic_data.py` writes approximate data in the same
format to `experiments/data-synthetic/`; run a script with `--data ../data-synthetic`. Plots of
synthetic data are watermarked and saved as `*_synthetic.pdf` (not tracked by git).

## After

```bash
./stop.sh
```
