#!/usr/bin/env python3
"""Kalman against no Kalman on the fault-free run, at several levels of white position noise.

Usage: [BUILD=build] verification_kalman.py [ground truth dir] [--sigmas 0,0.1,0.3]
Default ground truth: the test window (common.default_gt, veremi-test).

Per sigma, the Honest subset under white position noise of sigma m (common.receptions: the generator's
[white_noise], subsets/Honest-<condition>/), replayed by both variants with --meas-noise sigma (the UKF's position R
follows the injected noise; the variant without the filter ignores it) and --state (track state per vector).
Runs one process at a time, at the lowest CPU and I/O priority.

Writes, under results/<dataset>/ (common.results_dir):
  <condition>/verification-kalman/<variant>/records.csv   build/replay, condition raw (sigma 0) or s<sigma>
  verification-kalman.md   per cell: vectors, % rejected, % flagged (common.counts), at the dataset's root
"""
import subprocess
import sys

from common import (ROOT, compress, condition_of, counts, dataset_name, ground_truth_dir, option, receptions, results_dir,
                    run, setup, stream)

SIGMAS = [0.0, 0.1, 0.3]  # white position noise per axis [m]
VARIANTS = [("kalman-ctra", ["--predictor", "kalman-ctra"]), ("windowed-ctra", ["--predictor", "windowed-ctra"])]


def tag(sigma):
    return f"s{sigma:g}"


def cell_dir(gt, variant, sigma):
    return results_dir(gt, condition_of(sigma)) / "verification-kalman" / variant


def honest_rates(path):
    """(vectors, rejected, flagged) of a records.csv, dropped vectors left out; streaming."""
    tp, fp, tn, fn = counts(stream(path))
    rejected = sum(r["outcome"] == "rejected" for r in stream(path))
    return tp + fp + tn + fn, rejected, tp + fp


def main():
    args = sys.argv[1:]
    sigmas = [float(s) for s in option(args, "--sigmas", ",".join(map(str, SIGMAS))).split(",")]
    gt = ground_truth_dir(args)
    out = results_dir(gt)
    replay = setup()

    rows = ["| sigma [m] | variant | vectors | rejected % | flagged % |", "|---|---|---|---|---|"]
    for sigma in sigmas:
        noisy = receptions(gt, "Honest", condition_of(sigma))
        for name, flags in VARIANTS:
            cell = cell_dir(gt, name, sigma)
            cell.mkdir(parents=True, exist_ok=True)
            records = cell / "records.csv"
            run([replay, noisy, records, *flags, "--meas-noise", sigma, "--state"], stdout=subprocess.DEVNULL)
            n, rejected, flagged = honest_rates(records)
            compress(records)
            rows.append(f"| {sigma:g} | {name} | {n} | {100 * rejected / n:.3f} | {100 * flagged / n:.3f} |")
            print(rows[-1], flush=True)

    commit = subprocess.run(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True)
    head = [f"# Kalman x no Kalman under white position noise: {dataset_name(gt)}, Honest", "",
            f"Commit {commit.stdout.strip()}; dropped vectors left out.", ""]
    out.mkdir(parents=True, exist_ok=True)
    (out / "verification-kalman.md").write_text("\n".join(head + rows) + "\n")


if __name__ == "__main__":
    main()
