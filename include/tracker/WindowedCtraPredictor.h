#ifndef WINDOWED_CTRA_PREDICTOR_H_
#define WINDOWED_CTRA_PREDICTOR_H_

#include "MotionVector.h"
#include "tracker/Predictor.h"

#include <deque>

// History-aware CTRA (libs/v2x-misc): the track is its latest accepted report, projected with the acceleration and
// yaw rate smoothed by OLS over its latest reports
class WindowedCtraPredictor : public Predictor
{
public:
    // the OLS window: the latest Traits<WindowedCtraPredictor>::HISTORY_WINDOW reports, from the first one with a
    // velocity; speed and heading 0 in a report without one
    struct State : TrackState {
        std::deque<MotionVector> history;
        bool hasVelocity = false;  // a report in the window carried a velocity
    };

    std::unique_ptr<TrackState> init(const MotionVector& v) const override;
    void update(TrackState& state, const MotionVector& v) const override;
    TrackEstimate project(const TrackState& state, double dt) const override;
    TrackEstimate getState(const TrackState& state) const override;
};

#endif  // WINDOWED_CTRA_PREDICTOR_H_
