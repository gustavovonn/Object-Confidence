#ifndef PONTUAL_CTRA_PREDICTOR_H_
#define PONTUAL_CTRA_PREDICTOR_H_

#include "tracker/Predictor.h"

// CTRA from the latest accepted report alone, with its reported acceleration and yaw rate: the track is that report
class PontualCtraPredictor : public Predictor
{
public:
    // the latest accepted report; each term 0 when it did not have it
    struct State : TrackState {
        double x = 0.0, y = 0.0;  // [m]
        double speed = 0.0;       // [m/s]
        double heading = 0.0;     // clockwise from north [rad]
        double accel = 0.0;       // longitudinal [m/s^2]
        double yawRate = 0.0;     // heading rate, clockwise [rad/s]
    };

    std::unique_ptr<TrackState> init(const MotionVector& v) const override;
    void update(TrackState& state, const MotionVector& v) const override;
    TrackEstimate project(const TrackState& state, double dt) const override;
    TrackEstimate getState(const TrackState& state) const override;
};

#endif  // PONTUAL_CTRA_PREDICTOR_H_
