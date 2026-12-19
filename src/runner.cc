// Replays a run of the dataset generator (its receivers/, libs/dataset-generator/scripts/derive_tables.py) through one
// engine per receiver, in the run's local plane (metadata geo.origin). Receivers ascending, receptions in order.
// Usage: replay <run dir> <records.csv> [--profile] [--max-msgs N] [--csv-out <file>] [--latency-out <file>] [--dataset <name>]
//               [--retire-after S] [--frozen-scale K] [--max-pos-dev D] [--predictor P] [--no-consistency]
//               [--no-predictive] [--no-frozen] [--meas-noise S] [--confidence M] [--state]
//               [--std-jerk J] [--std-yawdd Y] [--p0-scale K]
//   --profile       per-stage latency report
//   --max-msgs      stop after N messages
//   --csv-out       append the per-stage latency rows to <file> (header when new); implies --profile
//   --latency-out   one row per message to <file>: its live tracks (the receiver's neighbourhood) and time per
//                   stage [us], for cost against neighbourhood size; implies --profile
//   --bands         prints latency per band of live tracks (mean, p50, p99 and mean per stage) and the slope per
//                   live track, on the terminal (the board's report); implies --profile
//   --dataset       name in those rows; default: the run dir's name
//   --retire-after  track retirement [s]; default Traits<Tracker>::RETIRE_AFTER
//   --max-pos-dev   predictive check bound [m]; default Traits<Checker>::Predictive::MAX_POS_DEV
//                   (scripts/calibration_predictive_check.py)
//   --frozen-scale  frozen position below K * v_avg * dt; default Traits<Checker>::Consistency::Frozen::SCALE
//   --predictor P   kalman-ctra (default), windowed-ctra or pontual-ctra: how the tracks are kept and
//                   projected
//                   (Tracker::Params::predictor, tracker/Predictor.h)
//   --no-<check>    turns one check off (Checker::Params, enable), for ablations
//   --meas-noise S  white part of the position error in the receptions, sigma per axis [m] (e.g. the VeReMi
//                   sensor-error jitter): the UKF's position R becomes
//                   sqrt(S^2 + POS_NOISE_FLOOR^2); default: the UKF's own value (kalman-ctra only)
//   --confidence M  object (default), author or author-kind: the vector's confidence is its track's, or the lower
//                   of its track's and its author's (author-kind: per CAM and CPM objects);
//                   ObjectConfidenceEngine::Params::confidence
//   --std-jerk      UKF process noise, jerk [m/s^3]; default Traits<KalmanCtraPredictor>::STD_JERK
//   --std-yawdd     UKF process noise, yaw acceleration [rad/s^2]; default Traits<KalmanCtraPredictor>::STD_YAW_ACCEL
//   --p0-scale      multiplies both initial covariances, Traits<KalmanCtraPredictor>::P0 and P0_NO_VELOCITY; default 1
//   --state         also the track state per vector (measurement, prediction, state after it, NIS of the
//                   kalman-ctra predictor), whether the predictor took it, and the message's sendTime and the
//                   vector's speed, acceleration and yaw rate, for diagnosis (scripts/verification_projection.cc)

#include "ObjectConfidenceEngine.h"
#include "reader/RunMetadata.h"
#include "reader/Reader.h"
#include "replay/Latency.h"
#include "records/Records.h"

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace {

// last component of a directory path
std::string baseName(std::string path)
{
    while (path.size() > 1 && path.back() == '/') {
        path.pop_back();
    }
    const std::size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

int usage(const char* program)
{
    std::fprintf(stderr,
                 "usage: %s <run dir> <records.csv> [--profile] [--max-msgs N] [--csv-out <file>] [--latency-out <file>] [--bands] "
                 "[--dataset <name>] [--retire-after S] [--frozen-scale K] [--max-pos-dev D] [--predictor P] "
                 "[--no-consistency] [--no-predictive] [--no-frozen] [--meas-noise S] [--confidence M] [--state] "
                 "[--std-jerk J] [--std-yawdd Y] [--p0-scale K]\n",
                 program);
    return EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3) {
        return usage(argv[0]);
    }
    bool profile = false;
    std::size_t maxMsgs = 0;  // 0: all
    std::string csvOut;
    std::string latencyOut;
    bool bands = false;
    std::string dataset = baseName(argv[1]);
    ObjectConfidenceEngine::Params params;
    KalmanCtraPredictor::Params& kalman = params.tracker.kalman;

    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--profile") {
            profile = true;
        } else if (arg == "--max-msgs" && i + 1 < argc) {
            maxMsgs = std::strtoull(argv[++i], nullptr, 10);
        } else if (arg == "--csv-out" && i + 1 < argc) {
            csvOut = argv[++i];
            profile = true;
        } else if (arg == "--latency-out" && i + 1 < argc) {
            latencyOut = argv[++i];
            profile = true;
        } else if (arg == "--bands") {
            bands = true;
            profile = true;
        } else if (arg == "--dataset" && i + 1 < argc) {
            dataset = argv[++i];
        } else if (arg == "--max-pos-dev" && i + 1 < argc) {
            params.checker.predictive.maxPosDev = std::strtod(argv[++i], nullptr);
        } else if (arg == "--retire-after" && i + 1 < argc) {
            params.tracker.retireAfter = std::strtod(argv[++i], nullptr);
        } else if (arg == "--frozen-scale" && i + 1 < argc) {
            params.checker.consistency.frozen.scale = std::strtod(argv[++i], nullptr);
        } else if (arg == "--predictor" && i + 1 < argc) {
            const std::string kind = argv[++i];
            if (kind == "kalman-ctra") {
                params.tracker.predictor = PredictorKind::KalmanCtra;
            } else if (kind == "windowed-ctra") {
                params.tracker.predictor = PredictorKind::WindowedCtra;
            } else if (kind == "pontual-ctra") {
                params.tracker.predictor = PredictorKind::PontualCtra;
            } else {
                return usage(argv[0]);
            }
        } else if (arg == "--no-consistency") {
            params.checker.consistency.enable = false;
        } else if (arg == "--no-predictive") {
            params.checker.predictive.enable = false;
        } else if (arg == "--no-frozen") {
            params.checker.consistency.frozen.enable = false;
        } else if (arg == "--meas-noise" && i + 1 < argc) {
            kalman.measNoise = std::strtod(argv[++i], nullptr);
        } else if (arg == "--confidence" && i + 1 < argc) {
            const std::string mode = argv[++i];
            if (mode == "object") {
                params.confidence = ConfidenceMode::Object;
            } else if (mode == "author") {
                params.confidence = ConfidenceMode::MinAuthor;
            } else if (mode == "author-kind") {
                params.confidence = ConfidenceMode::MinAuthorKind;
            } else {
                return usage(argv[0]);
            }
        } else if (arg == "--std-jerk" && i + 1 < argc) {
            kalman.stdJerk = std::strtod(argv[++i], nullptr);
        } else if (arg == "--std-yawdd" && i + 1 < argc) {
            kalman.stdYawAccel = std::strtod(argv[++i], nullptr);
        } else if (arg == "--p0-scale" && i + 1 < argc) {
            const double k = std::strtod(argv[++i], nullptr);
            for (std::size_t j = 0; j < kalman.p0.size(); ++j) {
                kalman.p0[j] *= k;
                kalman.p0NoVelocity[j] *= k;
            }
        } else if (arg == "--state") {
            params.recordState = true;
        } else {
            return usage(argv[0]);
        }
    }

    std::unique_ptr<reader::RunMetadata> run;

    try {
        run = std::make_unique<reader::RunMetadata>(argv[1]);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return EXIT_FAILURE;
    }

    const std::vector<uint64_t> receivers = run->getReceiversIds();
    const GeographicLib::LocalCartesian plane = run->getLocalPlane();

    records::RecordWriter records(argv[2], params.recordState, plane);
    if (!records.ok()) {
        std::fprintf(stderr, "cannot open %s\n", argv[2]);
        return EXIT_FAILURE;
    }

    StageTimer timer(profile ? replay::countVectors(*run, receivers, plane) : 0);
    replay::LatencyLog latency;
    if (!latencyOut.empty() && !latency.open(latencyOut)) {
        std::fprintf(stderr, "cannot open %s\n", latencyOut.c_str());
        return EXIT_FAILURE;
    }
    if (bands) {
        latency.keepForBands();
    }

    std::size_t messages = 0;
    std::size_t vectors = 0;
    reader::Reception reception;

    // Reproduce the recepetions of each vehicle
    for (uint64_t receiver_id : receivers) {
        if (maxMsgs > 0 && messages >= maxMsgs) {
            break;
        }

        ObjectConfidenceEngine engine(params);

        if (profile) {
            engine.setStageTimer(&timer);
        }

        reader::Reader reader(run->getReceiverFile(receiver_id), plane);
    
        // Reads each reception in order
        while (reader.nextReception(reception)) {
            if (maxMsgs > 0 && messages >= maxMsgs) {
                break;
            }

            // a CPM without objects or reference position carries no motion vector: not a message for the engine
            const std::vector<MotionVector>& motion_vectors = reception.vectors;
            if (motion_vectors.empty()) {
                continue;
            }

            const double now = reception.rcvTime;
            const std::vector<std::size_t> before = latency.mark(timer);

            // ENGINE PROCESSING
            const std::vector<EngineReport> reports = engine.onMotionVectors(motion_vectors, receiver_id, now);
            
            if (latency.active()) {
                latency.record(timer, before, receiver_id, now, motion_vectors.front().origin == Origin::Cam ? "cam" : "cpm",
                               motion_vectors.size(), engine.getLiveTracks());
            }

            // Writes each vector reports into the records CSV for later analysis
            for (std::size_t i = 0; i < reports.size(); ++i) {
                records.write(reports[i], now, motion_vectors[i], reception.attackType, reception.sendTime);
            }

            ++messages;
            vectors += motion_vectors.size();
        }
    }

    latency.finish();
    std::printf("%zu messages, %zu motion vectors\n", messages, vectors);

    if (profile) {
        timer.report("per-stage latency", 100000.0);
    }

    if (!csvOut.empty() && !replay::appendStageCsv(csvOut, timer, dataset)) {
        std::fprintf(stderr, "cannot open %s\n", csvOut.c_str());
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
