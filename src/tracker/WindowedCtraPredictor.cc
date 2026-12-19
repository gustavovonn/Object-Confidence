#include "tracker/WindowedCtraPredictor.h"

#include "CtraKinematics.h"
#include "KinematicRegression.h"

#include <cmath>

namespace {

// appends the report to the OLS window, trimmed to its HISTORY_WINDOW latest reports
void append(WindowedCtraPredictor::State& s, const MotionVector& v)
{
    const bool velocity = std::isfinite(v.speed);
    if (velocity && !s.hasVelocity) {
        // positions only so far: the window starts at the first report with a velocity
        s.history.clear();
    }
    MotionVector k = v;
    k.speed = velocity ? v.speed : 0.0;
    k.heading = velocity ? v.heading : 0.0;
    s.history.push_back(k);
    while (s.history.size() > Traits<WindowedCtraPredictor>::HISTORY_WINDOW) {
        s.history.pop_front();
    }
    s.hasVelocity = s.hasVelocity || velocity;
}

}  // namespace

std::unique_ptr<TrackState> WindowedCtraPredictor::init(const MotionVector& v) const
{
    auto state = std::make_unique<State>();
    append(*state, v);
    return state;
}

// the report replaces the state, and joins the window
void WindowedCtraPredictor::update(TrackState& state, const MotionVector& v) const
{
    append(static_cast<State&>(state), v);
}

// history-aware CTRA from the latest accepted report (OLS-smoothed acceleration and yaw rate over the window)
TrackEstimate WindowedCtraPredictor::project(const TrackState& state, double dt) const
{
    const std::deque<MotionVector>& history = static_cast<const State&>(state).history;
    const MotionVector& last = history.back();

    // dt 0: the report itself
    TrackEstimate e;
    e.x = last.x;
    e.y = last.y;
    e.speed = last.speed;
    double heading = last.heading;

    if (dt > 0.0) {
        // acceleration and yaw rate fitted over the window (paper Eq. 1 and 2; 0 below 3 reports), then the CTRA step
        double a_hat = 0.0;
        double w_hat = 0.0;
        KinematicRegression::fitOLS(history, 0.0, 0.0, a_hat, w_hat);

        const LocalDisplacement step = integrateCtra(last.speed, last.heading, a_hat, w_hat, dt);
        e.x += step.dx;
        e.y += step.dy;
        e.speed = step.speed;
        heading = step.heading;
    }
    e.yaw = compassToEnuYaw(heading);

    return e;
}

TrackEstimate WindowedCtraPredictor::getState(const TrackState& state) const
{
    const MotionVector& last = static_cast<const State&>(state).history.back();
    TrackEstimate e;
    e.x = last.x;
    e.y = last.y;
    e.speed = last.speed;
    e.yaw = compassToEnuYaw(last.heading);
    return e;
}
