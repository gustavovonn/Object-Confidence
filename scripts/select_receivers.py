#!/usr/bin/env python3
"""Receivers for the latency benchmark, stratified by neighbourhood size: whole receivers, never the first messages
of a run (the engine's state, and with it the neighbourhood, builds up over a receiver's own history).

Usage: select_receivers.py <run dir> <latency.csv> <out run dir> [--receivers N]
  run dir      a subset or ground truth with its receivers/ (the generator's derive_tables.py)
  latency.csv  build/replay <run dir> /dev/null --latency-out <latency.csv>, on the same run
  out run dir  a run dir of the chosen receivers only: metadata.json, vehicles.jsonl and their receivers/ files
               (hard links when possible; a .jsonl.zst is decompressed, the board has no zstd); replayed as any run
The receivers are sorted by their mean live tracks per message and one is taken at each of N evenly spaced
quantiles ((i + 0.5) / N), so sparse, median and dense neighbourhoods are all present. Default N: 20.
"""
import csv
import os
import shutil
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

from common import option


def place(src, dst):
    """dst as a hard link to src, or a copy across file systems."""
    try:
        os.link(src, dst)
    except OSError:
        shutil.copyfile(src, dst)


def receiver_file(run, receiver):
    for ext in (".jsonl", ".jsonl.zst"):
        path = run / "receivers" / f"{receiver}{ext}"
        if path.exists():
            return path
    sys.exit(f"{run}/receivers/{receiver}.jsonl[.zst] missing")


def main():
    args = sys.argv[1:]
    n = int(option(args, "--receivers", "20"))
    if len(args) != 3:
        sys.exit(__doc__)
    run, latency, out = Path(args[0]), args[1], Path(args[2])

    tracks, messages = defaultdict(int), defaultdict(int)
    with open(latency) as f:
        for r in csv.DictReader(f):
            tracks[r["receiver"]] += int(r["liveTracks"])
            messages[r["receiver"]] += 1
    ranked = sorted(messages, key=lambda rcv: tracks[rcv] / messages[rcv])
    chosen = sorted({ranked[min(len(ranked) - 1, int((i + 0.5) * len(ranked) / n))] for i in range(n)},
                    key=lambda rcv: tracks[rcv] / messages[rcv])

    shutil.rmtree(out, ignore_errors=True)
    (out / "receivers").mkdir(parents=True)
    for name in ("metadata.json", "vehicles.jsonl"):
        place(run / name, out / name)
    for rcv in chosen:
        src = receiver_file(run, rcv)
        if src.suffix == ".zst":
            subprocess.run(["zstd", "-dqf", src, "-o", out / "receivers" / f"{rcv}.jsonl"], check=True)
        else:
            place(src, out / "receivers" / src.name)

    print("| Receiver | Messages | Mean live tracks |\n|---|---|---|")
    for rcv in chosen:
        print(f"| {rcv} | {messages[rcv]} | {tracks[rcv] / messages[rcv]:.1f} |")
    print(f"\n{len(chosen)} of {len(ranked)} receivers, {sum(messages[r] for r in chosen)} messages -> {out}")


if __name__ == "__main__":
    main()
