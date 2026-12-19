// Verifies the engine's projections against the ground truth: for each vector compared with a track, the track's
// projection to the vector's time against the same projection of the truth of the track's state.
// Usage: verification_projection <run dir> <records.csv>
//   run         the replayed run: its local plane (metadata geo.origin, as the replay's), poses/ and vehicles.jsonl
//               (the truth)
//   records     build/replay --predictor pontual-ctra --state: the state of a track is its latest taken report, and
//               the projection a CTRA with that report's acceleration and yaw rate, so both sides are rebuilt from
//               the records alone
// Prints the error [m] (engine projection against the truth projection) per origin: percentiles, max and the
// vectors above THRESHOLD, as a markdown table.
// The truth side: the vehicle of the state report at that report's sendTime (getParallelGtVector), moved to its centre by
// MessageAdapter::frontToCentre, with the report's time and only the velocity, acceleration and yaw rate it carried, projected by
// the engine's Tracker (PontualCtraPredictor). Equal inputs give equal projections; what differs is the adapter,
// time and unit handling, and the resolution of the received report.

#include "tracker/Tracker.h"
#include "reader/RunMetadata.h"
#include "reader/Reader.h"
#include "records/Records.h"

#include <GeographicLib/Math.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double THRESHOLD = 1.0;  // [m]
constexpr double PERCENTILES[] = {0.5, 0.9, 0.99, 0.998, 0.9985, 0.999, 0.9995, 0.9999};

// ================================================================================================
// Ground truth
// ================================================================================================

// a station's poses (sorted by time) and length
struct StationTruth {
    double length = 0.0;  // [m]
    std::vector<reader::Pose> poses;
};

using VehiclesGt = std::map<int64_t, StationTruth>;

/**
 * @brief Fills every registered vehicle's truth data
 */
void parseVehiclesGt(const reader::RunMetadata& run, VehiclesGt& truth)
{
    // Iterates through each vehicle registered pose files
    for (uint64_t station : run.getVehiclePosesIds()) {
 
        const double length = run.getDimensions(station).length;
        if (!std::isfinite(length)) {
            continue;
        }

        reader::Pose pose;
        reader::Reader reader(run.getVehiclePoseFile(station));
        
        // Fills every pose of a vehicle
        while (reader.nextPose(pose)) {
            const double fields[] = {pose.time, pose.lat, pose.lon, pose.heading, pose.speed, pose.accel,
                                     pose.yawRate};

            if (!std::all_of(std::begin(fields), std::end(fields), [](double f) { return std::isfinite(f); })) {
                continue;
            }

            StationTruth& station_truth = truth[static_cast<int64_t>(station)];
            station_truth.length = length;
            station_truth.poses.push_back(pose);
        }
    }
}

// The report that is a track's state: the latest one its predictor took
struct StateReport {
    int64_t station = -1;
    double t = 0.0;         // [s]
    double sendTime = NAN;  // its message's [s]
    double speed = NAN;
    double accel = NAN;
    double yawRate = NAN;
};

/**
 * @brief Get the parallel ground truth vector at the equivalent report time,
 * i. e. the lower round of the report's sendTime to the SUMO step.
 */
bool getParallelGtVector(const VehiclesGt& truth,
                const StateReport& report,
                const GeographicLib::LocalCartesian& plane,
                double sumoStep,
                MotionVector& out)
{
    const auto found = truth.find(report.station);
    if (!std::isfinite(report.sendTime) || found == truth.end()) {
        return false;
    }
    const std::vector<reader::Pose>& poses = found->second.poses;
    const double length = found->second.length;


    // Corresponding pose at the report sendTime
    const double step = std::floor(report.sendTime / sumoStep + 1e-9) * sumoStep;

    auto first = std::lower_bound(poses.begin(), poses.end(), step,
                                  [](const reader::Pose& p, double t) { return p.time < t; });

    // no pose in that step (e.g. its first step after insertion): a later pose is another state
    if (first == poses.end() || first->time >= step + sumoStep - 1e-9) {
        return false;
    }
    const reader::Pose& pose = *first;

    // ALL MOTION VECTORS ARE IN THE SAME CONVENTION TO BE COMPARED: CENTRE pos
    const PlanarVector centre = MessageAdapter::frontToCentre(pose.lat, pose.lon, pose.heading, length, plane);

    out = MotionVector();
    out.t = report.t;
    out.trueStation = report.station;
    out.x = centre.east;
    out.y = centre.north;

    if (std::isfinite(report.speed)) {
        out.speed = pose.speed;
        out.heading = Angles::wrapPi(pose.heading * GeographicLib::Math::degree());
    }
    if (std::isfinite(report.accel)) {
        out.accel = pose.accel;
    }
    if (std::isfinite(report.yawRate)) {
        out.yawRate = -pose.yawRate * GeographicLib::Math::degree();  // the heading's rate, as MessageAdapter's
    }
    out.length = length;
    return true;
}

// percentiles (nearest rank), max and the count above THRESHOLD of the errors, as a table row
void printRow(const char* name, std::vector<double>& errors)
{
    if (errors.empty()) {
        return;
    }
    std::sort(errors.begin(), errors.end());
    const std::size_t above = errors.end() - std::upper_bound(errors.begin(), errors.end(), THRESHOLD);
    std::printf("| %s | %zu |", name, errors.size());
    for (double q : PERCENTILES) {
        std::printf(" %.3f |", errors[std::min(errors.size() - 1, static_cast<std::size_t>(q * errors.size()))]);
    }
    std::printf(" %.3f | %zu (%.3f %%) |\n", errors.back(), above, 100.0 * above / errors.size());
}

int usage(const char* program)
{
    std::fprintf(stderr, "usage: %s <run dir> <records.csv>\n",
                 program);
    return EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 3) {
        return usage(argv[0]);
    }

    VehiclesGt truth;

    std::unique_ptr<GeographicLib::LocalCartesian> planeOfRun;
    double sumoStep = 0.0;  // [s] the run's SUMO step (metadata sumoStep)

    try {
        const reader::RunMetadata run(argv[1]);
        planeOfRun = std::make_unique<GeographicLib::LocalCartesian>(run.getLocalPlane());
        sumoStep = run.getSumoStep();
        parseVehiclesGt(run, truth);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return EXIT_FAILURE;
    }

    const GeographicLib::LocalCartesian& plane = *planeOfRun;

    std::unique_ptr<records::RecordReader> recordReader;
    try {
        recordReader = std::make_unique<records::RecordReader>(argv[2]);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return EXIT_FAILURE;
    }
    if (!recordReader->hasState()) {
        std::fprintf(stderr, "%s has no state columns: replay with --state\n", argv[2]);
        return EXIT_FAILURE;
    }

    Tracker::Params params;
    params.predictor = PredictorKind::PontualCtra;
    const Tracker tracker(params);
    const std::unique_ptr<Predictor> predictor = createPredictor(params);

    uint64_t receiver = 0;
    std::map<TrackId, StateReport> stateOf;  // the receiver's track -> its state report
    
    std::size_t noTruth = 0;
    std::vector<double> camErrors, cpmErrors;
    
    records::Record i_record;

    // Iterates through every Engine output record, which is a vector compared with a track. 
    // The track's state is the latest report its predictor took.
    while (recordReader->nextRecord(i_record)) {

        if (i_record.receiver != receiver) {
            // a new receiver, a new engine: track ids start again
            receiver = i_record.receiver;
            stateOf.clear();
        }

        // state -> the track's state at the vector's time
        const records::RecordState& i_engine_state = *i_record.state;

        // a vector compared with a track: its projection, before the vector, against the truth's
        if (i_record.outcome == Outcome::Accepted || i_record.outcome == Outcome::Rejected) {

            const auto engine_previous_state = stateOf.find(i_record.trackId);

            // every track starts with a taken vector: a missing one means broken records
            if (engine_previous_state == stateOf.end()) {
                std::fprintf(stderr, "track %llu of receiver %llu has no started vector\n",
                             static_cast<unsigned long long>(i_record.trackId),
                             static_cast<unsigned long long>(i_record.receiver));
                return EXIT_FAILURE;
            }

            MotionVector parallel_gt_vector;

            if (!getParallelGtVector(truth, engine_previous_state->second, plane, sumoStep, parallel_gt_vector)) {
                ++noTruth;
            } else {

                ObjectTrack parallel_gt_track;

                // Engine Track i timestamp == GT Track i timestamp 
                parallel_gt_track.t = engine_previous_state->second.t;
        
                // Projection comes from engine state parallel GT 
                parallel_gt_track.state = predictor->init(parallel_gt_vector);

                // Do the projection at the event time
                const TrackEstimate gt_projection = tracker.project(parallel_gt_track, i_record.t);

                double engineX = 0.0, engineY = 0.0, up = 0.0;
                // Engine predicted lat/lon -> local ENU plane
                plane.Forward(i_engine_state.predLat, i_engine_state.predLon, 0.0, engineX, engineY, up);

                // Euclidean distance GT projection vs Engine projection at report t
                const double error = std::hypot(engineX - gt_projection.x, engineY - gt_projection.y);

                (i_record.origin == Origin::Cam ? camErrors : cpmErrors).push_back(error);
            }
        }

        // Update the Track most recent state when the report is taken by the predictor
        if (i_engine_state.taken) {
            StateReport report;
            report.station = i_record.trueStation;
            report.t = i_record.t;
            report.sendTime = i_engine_state.sendTime;
            report.speed = i_engine_state.measSpeed;
            report.accel = i_engine_state.measAccel;
            report.yawRate = i_engine_state.measYawRate;

            stateOf[i_record.trackId] = report;
        }
    }

    // FINAL ANALYSIS
    std::vector<double> allErrors = camErrors;
    allErrors.insert(allErrors.end(), cpmErrors.begin(), cpmErrors.end());

    std::printf("Error [m] of the engine's projection against the truth's, %zu vectors without truth for the "
                "track's state\n\n| Origin | Vectors |", noTruth);

    for (double q : PERCENTILES) {
        std::printf(" p%g |", 100.0 * q);
    }

    std::printf(" Max | Above %g m |\n|---|---|", THRESHOLD);
    for (std::size_t i = 0; i < std::size(PERCENTILES) + 2; ++i) {
        std::printf("---|");
    }

    std::printf("\n");
    printRow("cam", camErrors);
    printRow("cpm", cpmErrors);
    printRow("all", allErrors);

    return EXIT_SUCCESS;
}
