#ifndef TRAITS_H_
#define TRAITS_H_

#include <cstddef>

// Defaults of the object-trajectory confidence mechanism, one specialization per component; every value names its
// source. Layered: a component's traits inherit its parent's (Traits<KalmanCtraPredictor> : Traits<Predictor>) and
// may redefine a value. The runtime Params of each component (Tracker::Params, Checker::Params, Scorer::Params)
// default from these; a value no run overrides is read from here directly.
// "Paper 1": A Lightweight Mechanism to Attribute Confidence to V2X Messages based on Physical Plausibility
// (CP-Artery, include/MechanismConstants.h).

class Tracker;
class Predictor;
class KalmanCtraPredictor;
class WindowedCtraPredictor;
class Checker;
class Scorer;

template <class Component>
struct Traits;

// ---- tracker: association and track lifetime

template <>
struct Traits<Tracker> {
    // Association gate along the projected track heading, semi-axis [m]
    static constexpr double GATE_ALONG = 4.3506;
    // Association gate across the projected track heading, semi-axis [m]: half the 3.2 m SUMO default lane width,
    // so vehicles side by side in adjacent lanes are not associated
    static constexpr double GATE_ACROSS = 1.6;
    // Track retired after this long without an accepted report [s]
    static constexpr double RETIRE_AFTER = 1.5;
};

// ---- predictors: how a track is kept and projected

template <>
struct Traits<Predictor> {
    // Measurement-noise floor of the reports' position [m]: the spread of the generator's own reports about the
    // ground truth with no noise injected (CAM/CPM reference points, lat/lon rounding; p95 0.06 m CAM, 0.11 m CPM)
    static constexpr double POS_NOISE_FLOOR = 0.1;
};

// UKF over CTRA. Calibrated on simulator ground truth of the validation window (scripts/calibration_ukf.cc); the test window
// is never used to calibrate
template <>
struct Traits<KalmanCtraPredictor> : Traits<Predictor> {
    // CTRA process noise: standard deviations of the noise drawn at every UKF Prediction() call, which
    // UKF::Predict makes at most 0.1 s long (0.05 s pieces, then the remainder); valid for that scheme only.
    // Maximum likelihood on the error of v and yaw predicted from exact truth states, over the intervals
    // between reports of a station (0.1-1 s)
    static constexpr double STD_JERK = 11.1;      // longitudinal jerk [m/s^3]
    static constexpr double STD_YAW_ACCEL = 2.1;  // yaw acceleration [rad/s^2]

    // Initial state covariance, diagonal over [px, py, v, yaw, yaw rate, a]
    // [m^2, m^2, (m/s)^2, rad^2, (rad/s)^2, (m/s^2)^2]: the measured states start from the first vector, so
    // the squares of the UKF laser noise (0.15 m, 0.15 m, 0.29 m/s, 0.12 rad); yaw rate and a start at 0, so
    // their truth second moments at report times. KalmanCtraPredictor::init replaces px, py by the effective
    // position R (Predictor::Params::measNoise)
    static constexpr double P0[6] = {0.0225, 0.0225, 0.0841, 0.0144, 0.0753, 3.50};
    // same, for a first vector without velocity: v and yaw start at 0, so the truth second moment of v and
    // the variance of a uniform yaw, pi^2 / 3
    static constexpr double P0_NO_VELOCITY[6] = {0.0225, 0.0225, 114.3, 3.29, 0.0753, 3.50};
};

template <>
struct Traits<WindowedCtraPredictor> : Traits<Predictor> {
    // OLS window of the history-aware CTRA, the latest accepted reports of a track
    static constexpr std::size_t HISTORY_WINDOW = 8;
};

// ---- checker: the checks of a vector against its projected track

template <>
struct Traits<Checker> {
    // reported speed against the track's speed projected to the report time
    struct Consistency {
        static constexpr double SPEED_TOLERANCE = 2.0;  // [m/s]

        // a moving object reported too close to the track's position at its latest update
        struct Frozen {
            static constexpr double SPEED = 2.0;  // moving above this mean speed [m/s]
            // closer than SCALE * v_avg * dt, a share of the displacement the speed implies;
            // @see scripts/sensitivity.py
            static constexpr double SCALE = 0.25;
            // reports closer in time to the track's latest update are not judged (two sources of one instant) [s]
            static constexpr double MIN_DT = 0.05;
        };
    };

    // position residual to the track projected to the report time
    struct Predictive {
        // largest residual [m], static d_max_0 of paper 1; @see scripts/calibration_predictive_check.py
        static constexpr double MAX_POS_DEV = 4.3506;
    };
};

// ---- scorer: confidence from the checks' verdicts

template <>
struct Traits<Scorer> {
    // Beta reputation with forgetting (Josang & Ismail, Bled 2002, Sec. 2.6); lambda = 0.9 as paper 1
    static constexpr double FORGETTING = 0.9;
};

#endif  // TRAITS_H_
