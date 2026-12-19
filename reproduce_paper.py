#!/usr/bin/env python3
"""Reproduces the paper's experiments, one step after the other, at the lowest CPU and I/O priority: the
calibration on the validation window, then the evaluation on the test window.

Usage: [CONFIG=veremi-test] [RUN=0] [BUILD=build] [SKIP_VALIDATION=1] ./reproduce_paper.py
       [ground truth dir]
Default ground truth: the generator's config CONFIG, run RUN, data/<CONFIG>-seed-<RUN>/groundtruth; when missing,
it is simulated first with the generator's run.sh (docker setup, build, run). A given ground truth dir must exist.
A ground truth without its per-vehicle files (receivers/, poses/) gets them from the generator's derive_tables.py.
The validation window (veremi-val, run RUN) is simulated the same way when missing.

Before the steps: the submodules are checked, .venv is made from requirements.txt when missing (the scoring
scripts need matplotlib), and replay and tuning_ukf are built.

Validation (veremi-val; skipped with SKIP_VALIDATION=1). Every parameter of the engine is calibrated or chosen
here, never on the test window, which these scripts refuse:
  V1 build/tuning_ukf                    UKF Q and P0 (include/Traits.h, Traits<KalmanCtraPredictor>):
                                         results/<val>/raw/tuning-ukf.md
  V2 scripts/calibration_predictive_check.py residual quantiles behind Traits<Checker>::Predictive::MAX_POS_DEV:
                                         results/<val>/veremi/calibration.md
  V3 scripts/sensitivity.py              frozen bound, retirement time and maxPosDev sweeps:
                                         results/<val>/veremi/sensitivity.md
  The reports do not change the constants: the values chosen from them are fixed in include/Traits.h
  with their reason. Compare the reports with them before reading the test results.
Test (default CONFIG veremi-test):
  1 scripts/verification_kalman.py       Kalman x no Kalman on Honest, per level of white position noise
  2 scripts/eval_association.py          association quality of the cells in CELLS, written to
                                         <condition>/eval-association/<variant>.md
  3 scripts/ablation_score_paradigms.py  detection (table.md), fate, association and ROC on Honest and the 8
                                         VeReMi subsets with the VeReMi sensor errors
                                         (scripts/eval_detection_veremi.py), per confidence paradigm (object,
                                         min(object, author), min(object, author x kind)) and variant of
                                         DETECTION; ablation-score-paradigms-<variant>.md. Each subset made once and
                                         replayed per paradigm: the object paradigm is
                                         eval_detection_veremi.py's own run
Standard condition, everything but step 1's noise levels: the VeReMi Extension sensor errors, R from their jitter
(scripts/eval_detection_veremi.py STANDARD).
Outputs: under results/<dataset>/<condition>/ (common.results_dir): <dataset> veremi-test-seed-0, <condition> veremi
or white-noise-s<sigma> (raw for tuning_ukf, on the ground truth); tables across conditions at the dataset's root (verification-kalman.md).
Every subset replayed is kept, with its receivers/, under data/<dataset>/subsets/ (veremi-<profile>/, white-noise-s<sigma>/).
"""
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "scripts"))  # the experiment scripts

import verification_kalman  # noqa: E402
from common import (DATA, GENERATOR, PYTHON, ROOT, VALIDATION_CONFIG, build, default_gt, low_priority,  # noqa: E402
                    VEREMI, condition_of, results_dir, run, validation_gt)

DETECTION = ["kalman-ctra"]  # variants of step 3
CELLS = [("windowed-ctra", 0.0), ("kalman-ctra", 0.3)]  # (variant, sigma [m]) cells of verification_kalman.py, step 2
SEED = os.environ.get("RUN", "0")


def derived(gt):
    """gt with its per-vehicle files (receivers/, poses/), written by the generator's derive_tables.py when missing."""
    if not (gt / "receivers").is_dir() or not (gt / "poses").is_dir():
        print(f"{gt}: writing receivers/ and poses/", flush=True)
        run(["python3", GENERATOR / "scripts" / "derive_tables.py", gt], stdout=subprocess.DEVNULL)
    return gt


def simulate(gt, config):
    """gt, simulated first with the generator (config, run SEED) when missing, with its per-vehicle files."""
    if gt.is_dir():
        return derived(gt)
    print(f"missing {gt}: simulating config {config}, run {SEED}", flush=True)
    DATA.mkdir(parents=True, exist_ok=True)
    run([GENERATOR / "run.sh", "-c", config, "-r", SEED], env={**os.environ, "DATA_DIR": str(DATA)})
    if not gt.is_dir():
        sys.exit(f"the generator did not write {gt}")
    return derived(gt)


def prepare(given):
    """Submodules, virtual environment, builds and the test ground truth; returns the build dir and that dir."""
    if not (GENERATOR / "scripts" / "inject_profiles.py").is_file() or not (ROOT / "libs" / "ukf" / "ukf.cpp").is_file():
        sys.exit("submodules missing: git submodule update --init (the generator also needs its own, see its README)")
    if not PYTHON.is_file():
        print("making .venv from requirements.txt", flush=True)
        run([sys.executable, "-m", "venv", ROOT / ".venv"])
        run([PYTHON, "-m", "pip", "install", "-r", ROOT / "requirements.txt"])
    build_dir = Path(os.environ.get("BUILD", ROOT / "build")).resolve()
    build(build_dir)
    build(build_dir, "tuning_ukf")

    if given is not None:
        gt = Path(given).resolve()
        if not gt.is_dir():
            sys.exit(f"missing ground truth {gt}")
        return build_dir, derived(gt)
    return build_dir, simulate(default_gt(), os.environ.get("CONFIG", "veremi-test"))


def validate(build_dir):
    """Steps V1-V3 on the validation window."""
    gt = simulate(validation_gt(), VALIDATION_CONFIG)
    report = results_dir(gt, "raw") / "tuning-ukf.md"
    report.parent.mkdir(parents=True, exist_ok=True)

    print("V1/3 UKF calibration (tuning_ukf)", flush=True)
    run([build_dir / "tuning_ukf", gt, report], stdout=subprocess.DEVNULL)
    print("V2/3 calibration", flush=True)
    run([PYTHON, ROOT / "scripts" / "calibration_predictive_check.py", gt], stdout=subprocess.DEVNULL)
    print("V3/3 sensitivity", flush=True)
    run([PYTHON, ROOT / "scripts" / "sensitivity.py", gt], stdout=subprocess.DEVNULL)
    print(f"validation reports: {report}, {results_dir(gt, VEREMI)}; "
          "compare them with include/Traits.h", flush=True)


def main():
    if len(sys.argv) > 2:
        sys.exit(__doc__)
    low_priority()
    build_dir, gt = prepare(sys.argv[1] if len(sys.argv) == 2 else None)
    if os.environ.get("SKIP_VALIDATION") != "1":
        validate(build_dir)
    sigmas = sorted({sigma for _, sigma in CELLS} | set(verification_kalman.SIGMAS))

    print("1/3 verification_kalman", flush=True)
    run([PYTHON, ROOT / "scripts" / "verification_kalman.py", gt, "--sigmas", ",".join(f"{s:g}" for s in sigmas)])

    for variant, sigma in CELLS:
        print(f"2/3 eval_association {variant} s={sigma:g}", flush=True)
        run([PYTHON, ROOT / "scripts" / "eval_association.py", verification_kalman.cell_dir(gt, variant, sigma),
             results_dir(gt, condition_of(sigma)) / "eval-association" / f"{variant}.md"],
            stdout=subprocess.DEVNULL)

    for variant in DETECTION:
        print(f"3/3 ablation_score_paradigms {variant}", flush=True)
        run([PYTHON, ROOT / "scripts" / "ablation_score_paradigms.py", gt, "--variant", variant])


if __name__ == "__main__":
    main()
