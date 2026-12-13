#ifndef PREDICTOR_H_
#define PREDICTOR_H_

#include "Angles.h"
#include "MotionVector.h"
#include "Traits.h"

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>

// How a track is kept and projected: UKF over CTRA, history-aware CTRA over the latest accepted reports, or CTRA with
// the reported acceleration and yaw rate of the latest accepted report
enum class PredictorKind : uint8_t { KalmanCtra, WindowedCtra, PontualCtra };

// A track's kinematics at one time, in the local plane: x east, y north [m]; yaw counter-clockwise from east [rad]
struct TrackEstimate {
    double x = NAN;
    double y = NAN;
    double speed = NAN;  // [m/s]
    double yaw = NAN;
};

// What a predictor keeps of one track; each predictor derives its own
struct TrackState {
    virtual ~TrackState() = default;
};

// How a track's state starts, takes a report and is projected in time. Stateless: one per Tracker, the state of
// each track lives in its ObjectTrack::state, created by init(). The Tracker decides which reports reach update()
// (with a velocity, in sequence)
class Predictor
{
public:
    // what every predictor may know of the reports
    struct Params {
        // white part of the position error in the reports, sigma per axis [m], whatever its source (the generator's
        // [white_noise], or the jitter of the VeReMi sensor errors); negative: unknown
        double measNoise = -1.0;
    };

    virtual ~Predictor() = default;

    virtual std::unique_ptr<TrackState> init(const MotionVector& v) const = 0;
    virtual void update(TrackState& state, const MotionVector& v) const = 0;
    // the state moved dt >= 0 [s] ahead
    virtual TrackEstimate project(const TrackState& state, double dt) const = 0;
    virtual TrackEstimate getState(const TrackState& state) const = 0;
    // normalized innovation squared of the latest update, when the predictor has one
    virtual std::optional<double> getNis(const TrackState&) const { return std::nullopt; }
};

// compass angle (clockwise from north) -> ENU yaw (counter-clockwise from east), wrapped to [-pi, pi]
inline double compassToEnuYaw(double compassRad)
{
    return Angles::wrapPi(M_PI / 2.0 - compassRad);
}

#endif  // PREDICTOR_H_
