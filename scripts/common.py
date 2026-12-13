"""Paths, constants, subset making, build, metric and process helpers shared by the experiment scripts."""
import csv
import gzip
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GENERATOR = ROOT / "libs" / "dataset-generator"
sys.path.insert(0, str(GENERATOR / "scripts"))
from sumo_clock import sumo_clock  # noqa: E402,F401  the generator's SUMO clock of a run or subset
# Data, outside the submodules (which a re-clone would wipe) and apart from results/: the generator's ground truth and
# SUMO logs (its container mounts this as its data/, run.sh DATA_DIR) and the fault-injected
# subsets, each run with its per-vehicle files (the replay's input). results/ holds only what the experiments conclude
DATA = ROOT / "data"
PYTHON = ROOT / ".venv" / "bin" / "python"  # eval_detection_veremi.py needs matplotlib (requirements.txt)
SUBSETS = ["Honest", "ConstPos", "ConstPosOffset", "RandomPos", "RandomPosOffset",
           "ConstSpeed", "ConstSpeedOffset", "RandomSpeed", "RandomSpeedOffset"]  # the fault-free baseline first

# The generator's SUMO clock: vehicle_pose every STEP; the state recorded at dataset time t is the latest SUMO step
# at or before it, t0 + floor(t / STEP) * STEP, t0 the SUMO time of dataset time 0 (sumo_clock)
STEP = 0.1  # SUMO step and vehicle_pose interval (generator poseInterval) [s]


def engine_constant(name):
    """A constexpr double of include/Traits.h by its unique name (RETIRE_AFTER, MAX_POS_DEV), so the scripts follow
    the engine."""
    text = (ROOT / "include" / "Traits.h").read_text()
    found = re.findall(rf"constexpr double {name} = ([-0-9.eE+]+);", text)
    if len(found) != 1:
        raise KeyError(f"{name}: {len(found)} definitions in include/Traits.h, expected 1")
    return float(found[0])


RETIRE_AFTER = engine_constant("RETIRE_AFTER")  # Traits<Tracker>, track retirement [s]

# Detection as paper 1: one decision per received vector, flagged when the confidence after the vector is below
# THRESHOLD; positive when the vector's content was falsified (attackType > 0; a CPM object takes its message's)
THRESHOLD = 0.5


def records_path(path):
    """A records.csv, or its gzip (records.csv.gz, see compress) when only that exists; None when neither."""
    path = Path(path)
    gz = path.with_name(path.name + ".gz")
    return path if path.is_file() else gz if gz.is_file() else None


def open_records(path):
    """Text handle on a records.csv or on its gzip."""
    found = records_path(path)
    if found is None:
        raise FileNotFoundError(path)
    return gzip.open(found, "rt", newline="") if found.suffix == ".gz" else open(found, newline="")


# Confidence paradigm (replay --confidence) -> author column its confidence takes the lower of with the track's
PARADIGM_COLUMNS = {"object": None, "author": "authorConfidence", "author-kind": "authorKindConfidence"}


def with_paradigm(r, paradigm):
    """r with its confidence as paradigm reports it, from the three the replay records whatever its --confidence:
    the track's, or the lower of the track's and the author's (author and kind's), as the engine combines them."""
    column = PARADIGM_COLUMNS[paradigm]
    if r["outcome"] != "dropped":
        r["confidence"] = r["objectConfidence"] if column is None else min(r["objectConfidence"], r[column], key=float)
    return r


def stream(path, paradigm=None):
    """The rows of a records.csv (or its gzip), one at a time; with paradigm, its confidence (with_paradigm)."""
    with open_records(path) as f:
        for r in csv.DictReader(f):
            yield r if paradigm is None else with_paradigm(r, paradigm)


class Rows:
    """The rows of a records.csv, streamed again on every iteration: several passes without holding the file
    in memory (a test-window run has ~10^7 rows); keep filters them, paradigm as in stream."""

    def __init__(self, path, keep=None, paradigm=None):
        self.path, self.keep, self.paradigm = path, keep, paradigm

    def __iter__(self):
        return (r for r in stream(self.path, self.paradigm) if self.keep is None or self.keep(r))


def load(path, paradigm=None):
    return Rows(path, paradigm=paradigm)


def compress(path):
    """Replaces a records.csv by its gzip, read back transparently by stream/open_records (disk: ~1 GB per
    test-window replay uncompressed)."""
    run(["gzip", "-1", "-f", path])


def counts(rows, origin=None):
    """(tp, fp, tn, fn) over the vectors that reached the checks, of one origin (cam, cpm) or all."""
    tp = fp = tn = fn = 0
    for r in rows:
        if r["outcome"] == "dropped" or origin not in (None, r["origin"]):
            continue
        flagged = float(r["confidence"]) < THRESHOLD
        faulty = r["attackType"] != "0"
        tp += flagged and faulty
        fp += flagged and not faulty
        tn += not flagged and not faulty
        fn += not flagged and faulty
    return tp, fp, tn, fn


def metrics(tp, fp, tn, fn):
    """(F1, FPR, accuracy, precision, recall): rates in %, F1 in [0, 1]; None when undefined."""
    precision = 100.0 * tp / (tp + fp) if tp + fp else None
    recall = 100.0 * tp / (tp + fn) if tp + fn else None
    fpr = 100.0 * fp / (fp + tn) if fp + tn else None
    accuracy = 100.0 * (tp + tn) / (tp + fp + tn + fn) if tp + fp + tn + fn else None
    f1 = 2 * precision * recall / (precision + recall) / 100.0 if precision and recall else None
    if f1 is None and recall is not None:
        f1 = 0.0
    return f1, fpr, accuracy, precision, recall


def option(args, name, default):
    """The value after `name` in args, both removed from args; default when absent."""
    if name in args:
        i = args.index(name)
        value = args[i + 1]
        del args[i:i + 2]
        return value
    return default


# Evaluation protocol: every parameter is calibrated or chosen on the validation window and the results are measured
# on the test window, never the other way (generator omnetpp.ini [Config veremi-val], [Config veremi-test])
TEST_CONFIG = "veremi-test"        # 08:00-08:15, evaluation
VALIDATION_CONFIG = "veremi-val"   # 15:30-15:45, calibration and parameter choice


def default_gt():
    """The generator's ground truth of config CONFIG (default TEST_CONFIG), run RUN (default 0)."""
    config, seed = os.environ.get("CONFIG", TEST_CONFIG), os.environ.get("RUN", "0")
    return DATA / f"{config}-seed-{seed}" / "groundtruth"


def validation_gt():
    """The generator's ground truth of VALIDATION_CONFIG, run RUN (default 0)."""
    return DATA / f"{VALIDATION_CONFIG}-seed-{os.environ.get('RUN', '0')}" / "groundtruth"


def ground_truth_dir(args):
    """The ground truth dir given as the only argument left in args, else default_gt()."""
    return Path(args[0]).resolve() if args else default_gt()


def calibration_dir(args):
    """The ground truth dir to calibrate on: the only argument left in args, else validation_gt(); exits on a
    test-window run (or a subset of one), which is never used to calibrate."""
    gt = Path(args[0]).resolve() if args else validation_gt()
    meta = gt / "metadata.json"
    config = json.loads(meta.read_text()).get("configName") if meta.is_file() else None
    if config == TEST_CONFIG:
        raise SystemExit(f"{gt} is the test window ({TEST_CONFIG}): calibrate on the validation window "
                         f"({VALIDATION_CONFIG}) only")
    return gt


def run(cmd, **kw):
    subprocess.run([str(c) for c in cmd], check=True, **kw)


JOBS = int(os.environ.get("JOBS", "3"))  # parallel workers of the per-subset work (scripts/eval_detection_veremi.py)
MIN_FREE_MB = 800  # a worker starts its next unit only with this much memory available


def wait_for_memory():
    """Blocks while MemAvailable is below MIN_FREE_MB, so parallel workers never push the machine into swap."""
    import time
    while True:
        with open("/proc/meminfo") as f:
            free = next(int(line.split()[1]) // 1024 for line in f if line.startswith("MemAvailable:"))
        if free >= MIN_FREE_MB:
            return
        time.sleep(10)


def low_priority():
    """Lowest CPU and I/O priority for this process and its children."""
    os.nice(19)
    subprocess.run(["ionice", "-c3", "-p", str(os.getpid())], check=False)


def setup():
    """Lowest priority, then replay built in BUILD (default build/); returns its path."""
    low_priority()
    return build(Path(os.environ.get("BUILD", ROOT / "build")).resolve())


def build(build_dir, target="replay"):
    """Configures and builds target (default replay) in build_dir, two jobs at most; returns its path."""
    run(["cmake", "-S", ROOT, "-B", build_dir], stdout=subprocess.DEVNULL)
    run(["cmake", "--build", build_dir, "--target", target, "-j2"], stdout=subprocess.DEVNULL)
    return build_dir / target


# results/<dataset>/<condition>/<experiment>: the dataset is the generator's run (veremi-test-seed-0), the condition
# the error model the experiment replays: raw (no error, white noise sigma 0), s<sigma> (white position noise of
# sigma m) or default-errors (the VeReMi Extension sensor errors, R from their jitter: eval_detection_veremi.STANDARD).
# Tables across conditions sit at the dataset's root
DEFAULT_ERRORS = "default-errors"


def dataset_name(gt):
    """The dataset of a ground-truth dir: data/veremi-test-seed-0/groundtruth -> veremi-test-seed-0 (a dir of the
    earlier layout, veremi-test-run0, maps to the same name)."""
    gt = Path(gt)
    return gt.parent.name if gt.name == "groundtruth" else re.sub(r"-run(\d+)$", r"-seed-\1", gt.name)


def dataset_dir(gt):
    """data/<dataset>/: groundtruth/ and sumo/ (the generator), subsets/<fault>-<condition>/."""
    return DATA / dataset_name(gt)


def condition_of(sigma):
    return "raw" if sigma == 0 else f"s{sigma:g}"


def results_dir(gt, condition=None):
    out = ROOT / "results" / dataset_name(gt)
    return out / condition if condition else out


def subset_dir(gt, fault, condition):
    """data/<dataset>/subsets/<fault>-<condition>/: the fault (Honest, ConstPos, ...) under the condition's error
    model, as in results/; the run dir is the replay's input."""
    return dataset_dir(gt) / "subsets" / f"{fault}-{condition}"


def receptions(gt, fault, condition="raw"):
    """Makes the subset of ground truth gt (the generator's inject_profiles.py, which also writes its receivers/ and
    poses/); condition raw (no error), s<sigma> (white position noise of sigma m, [white_noise] of its profile_injection.toml)
    or DEFAULT_ERRORS (the VeReMi Extension sensor errors, its [sensor_errors]). Returns the subset dir, the replay's
    input."""
    sensor_errors = condition == DEFAULT_ERRORS
    sigma = re.fullmatch(r"s([0-9.]+)", condition)
    target = subset_dir(gt, fault, condition)
    shutil.rmtree(target, ignore_errors=True)
    target.mkdir(parents=True)
    text = (GENERATOR / "config" / "profile_injection.toml").read_text()
    text = re.sub(r'^input = .*$', f'input = "{gt}"', text, flags=re.M)
    text = re.sub(r'^output = .*$', f'output = "{target}"', text, flags=re.M)
    types = "[]" if fault == "Honest" else f'["{fault}"]'
    text = re.sub(r'^types = \[.*?\]', f'types = {types}', text, flags=re.M | re.S)
    if not sensor_errors:
        text = re.sub(r'\[sensor_errors\].*?(?=\n\[)', '', text, flags=re.S)
    if sigma:
        text += f"\n[white_noise]\nsigma = {float(sigma.group(1))}\n"
    faults = target / "faults.toml"
    faults.write_text(text)
    quiet = {"stdout": subprocess.DEVNULL}
    run(["python3", GENERATOR / "scripts" / "inject_profiles.py", faults], **quiet)
    return target
