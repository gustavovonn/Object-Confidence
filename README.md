# Object Confidence

Per-object confidence for CAM and CPM motion vectors. Each report is associated to a fused track (Hungarian
algorithm, gated by the vehicles' boxes), checked against the track's projection (UKF-CTRA; OLS-CTRA without the
filter), and scored on the track and its author (Beta reputation).

## Setup

```sh
git submodule update --init
cmake -S . -B build && cmake --build build -j2
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

The ground truth comes from `libs/dataset-generator` (VeReMi Extension network and demand): `veremi-val`
(15:30–15:45, calibration) and `veremi-test` (08:00–08:15, evaluation).

## Reproducing the paper

```sh
.venv/bin/python reproduce_paper.py   # simulates what is missing, calibrates on val, evaluates on test
```

| Step | Script | Output |
|---|---|---|
| V1 | `tuning_ukf` | UKF Q and P0: `<val>/raw/tuning-ukf.md` |
| V2 | `calibration_predictive_check.py` | predictive bound quantiles: `<val>/veremi/calibration.md` |
| V3 | `sensitivity.py` | frozen, retire and maxPosDev sweeps: `<val>/veremi/sensitivity.md` |
| 1 | `verification_kalman.py` | Kalman vs OLS-CTRA per position noise: `<test>/verification-kalman.md`, records in `<test>/<condition>/verification-kalman/<variant>/` |
| 2 | `eval_association.py` | association quality: `<test>/<condition>/eval-association/<variant>.md` |
| 3 | `ablation_score_paradigms.py` | detection and ROC on Honest and the 8 faults, per paradigm: `<test>/veremi/eval-detection-veremi/` |

The calibration only writes reports; the values are fixed in `include/Traits.h`. Calibration
scripts refuse the test window. `SKIP_VALIDATION=1` skips V1–V3; `JOBS=N` sets the parallel workers (default 3).
Each script's docstring has its details.

Inputs live in `data/<dataset>/` (git-ignored): `groundtruth/` and `sumo/` (the generator),
`subsets/veremi-<profile>/` and `subsets/white-noise-s<σ>/` (the injected subsets); every run dir also holds its per-vehicle `receivers/` and
`poses/` (the generator's `derive_tables.py`), which the replay reads. `results/` keeps only conclusions, as
`results/<dataset>/<condition>/<experiment>/`: `<dataset>` the generator's run (`veremi-test-seed-0`,
`veremi-val-seed-0`), `<condition>` the subsets replayed (`veremi`: the VeReMi Extension subsets, sensor errors and one profile;
`white-noise-s0`, `-s0.1`, `-s0.3`: Honest with white position noise of σ m only; `raw`: the ground truth, for
`tuning_ukf`). Tables across conditions sit at the
dataset's root; run logs in `results/logs/`.

## Cost on the VisionFive 2

```sh
S=data/veremi-test-seed-0/subsets/veremi-Honest
build/replay $S /dev/null --latency-out latency.csv   # neighbourhood per receiver
scripts/select_receivers.py $S latency.csv $S-bench --receivers 20   # run dir of the chosen receivers
./vf2-setup/vf2_setup.sh --data $S-bench   # cross-compiles, builds the initramfs, netboots
# on the board:
cd /bench && ./run_benchmarks_riscv.sh --core 1 --repeat 3
```

`--bands` prints the latency per band of live tracks, per stage:

| Stage | Work |
|---|---|
| retire | drop stale tracks |
| plausibility | finite-value check |
| associate | linked sources keep their track; the rest by Hungarian, gated |
| checks | projection; speed, frozen, predictive |
| update | the predictor takes the accepted report (kalman-ctra: UKF predict and update) |
| score | Beta update of track and author |
