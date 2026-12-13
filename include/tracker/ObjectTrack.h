#ifndef OBJECT_TRACK_H_
#define OBJECT_TRACK_H_

#include "tracker/Predictor.h"

#include <cstdint>
#include <memory>

using TrackId = uint64_t;

// Reference state of one object: what every predictor shares, and the predictor's own state
struct ObjectTrack {
    TrackId id = 0;
    double t = 0.0;  // time of the state: its latest accepted report [s]
    bool lastHasVelocity = false;  // an accepted report carried a velocity: the track has a speed to check against
    double length = 0.0, width = 0.0;  // [m], of the latest accepted (or starting) report that carried them; 0 unknown
    std::unique_ptr<TrackState> state;  // the Tracker's predictor's
};

#endif  // OBJECT_TRACK_H_
