#ifndef ENGINE_REPORT_H_
#define ENGINE_REPORT_H_

#include "MotionVector.h"
#include "tracker/ObjectTrack.h"
#include "tracker/Predictor.h"

#include <cmath>
#include <cstdint>
#include <optional>

enum class Outcome : uint8_t {
    Dropped,       // failed plausibility
    StartedTrack,  // matched no track
    Accepted,      // passed the checks, taken by the track: hit
    Rejected       // failed a check, not taken: miss
};

// The track the vector met: started, or associated (accepted or rejected)
struct TrackerReport {
    TrackId trackId = 0;
    bool taken = false;  // the predictor took the vector: the track started from it, or was updated with it
    // ObjectConfidenceEngine::Params::recordState only (diagnosis and calibration)
    std::optional<TrackEstimate> projection;  // the track projected to the vector's time, before it
    std::optional<TrackEstimate> state;       // the track after it, at stateT
    double stateT = NAN;                      // [s]
    std::optional<double> nis;                // the predictor's normalized innovation squared of its update
};

// The checks against the projected track: an associated vector (accepted or rejected)
struct CheckerReport {
    double residual = 0.0;           // position residual to the projected track [m]
    bool predictiveFailed = false;   // residual above maxPosDev
    bool consistencyFailed = false;
};

// Confidence after the vector (ObjectConfidenceEngine::Params::confidence): the track's, or the lower of the track's and the
// author's (or author and kind's); all three are reported whatever the paradigm
struct ScorerReport {
    double confidence = 0.0;
    double objectConfidence = 0.0;      // its track's
    double authorConfidence = 0.0;      // its author's
    double authorKindConfidence = 0.0;  // its author and container kind's
};

// Engine output, one per received motion vector; a part is absent where its stage did not run (Outcome)
struct EngineReport {
    double t = 0.0;
    uint64_t receiver = 0;
    uint64_t author = 0;
    int64_t objectId = -1;
    Origin origin = Origin::Cam;
    int64_t trueStation = -1;  // oracle

    Outcome outcome = Outcome::Dropped;
    std::optional<TrackerReport> tracker;  // all but Dropped
    std::optional<CheckerReport> checker;  // Accepted and Rejected
    std::optional<ScorerReport> scorer;    // all but Dropped
};

#endif  // ENGINE_REPORT_H_
