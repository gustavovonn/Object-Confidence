#include "tracker/KalmanCtraPredictor.h"

#include "measurement_package.h"

#include <algorithm>
#include <cmath>

namespace {

long long microseconds(double t)
{
    return std::llround(t * 1e6);
}

// the UKF's position R from the white measurement noise (Predictor::Params::measNoise) over the reports' noise floor;
// unset: the UKF's own value
void setPositionNoiseR(UKF& filter, double measNoise)
{
    if (measNoise < 0.0) {
        return;
    }
    const double sigma = std::hypot(measNoise, Traits<KalmanCtraPredictor>::POS_NOISE_FLOOR);
    filter.std_laspx_ = sigma;
    filter.std_laspy_ = sigma;
}

MeasurementPackage laserOf(const MotionVector& v, long long timestamp)
{
    MeasurementPackage m;
    m.sensor_type_ = MeasurementPackage::LASER;
    m.raw_measurements_ = Eigen::VectorXd(4);
    m.raw_measurements_ << v.x, v.y, v.speed, compassToEnuYaw(v.heading);
    m.timestamp_ = timestamp;
    return m;
}

TrackEstimate estimateOf(const UKF& filter)
{
    TrackEstimate e;
    e.x = filter.x_(0);
    e.y = filter.x_(1);
    e.speed = filter.x_(2);
    e.yaw = filter.x_(3);
    return e;
}

}  // namespace

KalmanCtraPredictor::KalmanCtraPredictor(const Params& params)
    : m_params(params)
{
}

/**
 * @brief Starts the UKF with the first measurement
 */
std::unique_ptr<TrackState> KalmanCtraPredictor::init(const MotionVector& v) const
{
    auto state = std::make_unique<State>();
    UKF& filter = state->filter;
    filter.std_jerk_ = m_params.stdJerk;
    filter.std_yawdd_ = m_params.stdYawAccel;

    // the UKF initialises from its first measurement
    MeasurementPackage first = laserOf(v, microseconds(v.t));
    const std::array<double, 6>& p0 = std::isfinite(v.speed) ? m_params.p0 : m_params.p0NoVelocity;
    filter.P0_diag_ = Eigen::Map<const Eigen::VectorXd>(p0.data(), 6);

    if (!std::isfinite(v.speed)) {
        // at rest, as the UKF's own RADAR initialisation
        first.raw_measurements_(2) = 0.0;
        first.raw_measurements_(3) = 0.0;
    }

    setPositionNoiseR(filter, m_params.measNoise);
    // the position starts from the first vector, so its P0 is the effective position R (measNoise), as the
    // constant P0 is the default R for the other measured states
    filter.P0_diag_(0) = filter.std_laspx_ * filter.std_laspx_;
    filter.P0_diag_(1) = filter.std_laspy_ * filter.std_laspy_;
    filter.ProcessMeasurement(first);
    return state;
}

// projects the filter to the reported time and fuses the measurement
void KalmanCtraPredictor::update(TrackState& state, const MotionVector& v) const
{
    static_cast<State&>(state).filter.ProcessMeasurement(laserOf(v, microseconds(v.t)));
}

TrackEstimate KalmanCtraPredictor::project(const TrackState& state, double dt) const
{
    // plain copy: UKF_copy() leaves std_laspx_ uninitialised
    UKF projected = static_cast<const State&>(state).filter;
    // same stepping as the fusion in ProcessMeasurement
    projected.Predict(std::max(0.0, dt));
    return estimateOf(projected);
}

TrackEstimate KalmanCtraPredictor::getState(const TrackState& state) const
{
    return estimateOf(static_cast<const State&>(state).filter);
}

std::optional<double> KalmanCtraPredictor::getNis(const TrackState& state) const
{
    return static_cast<const State&>(state).filter.NIS_laser_;
}
