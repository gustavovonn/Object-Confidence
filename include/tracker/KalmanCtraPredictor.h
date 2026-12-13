#ifndef KALMAN_CTRA_PREDICTOR_H_
#define KALMAN_CTRA_PREDICTOR_H_

#include "Traits.h"
#include "tracker/Predictor.h"
#include "ukf.h"

#include <array>

// UKF over CTRA (libs/ukf): the reports are smoothed by the filter, the projection is its prediction
class KalmanCtraPredictor : public Predictor
{
public:
    // filter.x_ = [px, py, v, yaw, yaw rate, a]; yaw counter-clockwise from east
    struct State : TrackState {
        UKF filter;
    };

    // the generic layer plus the filter's own noise, defaults from Traits<KalmanCtraPredictor>
    struct Params : Predictor::Params {
        double stdJerk = Traits<KalmanCtraPredictor>::STD_JERK;           // [m/s^3]
        double stdYawAccel = Traits<KalmanCtraPredictor>::STD_YAW_ACCEL;  // [rad/s^2]
        std::array<double, 6> p0 = toArray(Traits<KalmanCtraPredictor>::P0);
        std::array<double, 6> p0NoVelocity = toArray(Traits<KalmanCtraPredictor>::P0_NO_VELOCITY);
    };

    explicit KalmanCtraPredictor(const Params& params);

    std::unique_ptr<TrackState> init(const MotionVector& v) const override;
    void update(TrackState& state, const MotionVector& v) const override;
    TrackEstimate project(const TrackState& state, double dt) const override;
    TrackEstimate getState(const TrackState& state) const override;
    std::optional<double> getNis(const TrackState& state) const override;

private:
    static std::array<double, 6> toArray(const double (&a)[6]) { return {a[0], a[1], a[2], a[3], a[4], a[5]}; }

    Params m_params;
};

#endif  // KALMAN_CTRA_PREDICTOR_H_
