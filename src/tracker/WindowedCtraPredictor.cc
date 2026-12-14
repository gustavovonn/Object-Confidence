#include "tracker/WindowedCtraPredictor.h"

#include "MotionModels.h"

#include <GeographicLib/Math.hpp>

#include <algorithm>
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
    KinematicState k;
    k.lon = v.x;
    k.lat = v.y;
    k.speed = velocity ? v.speed : 0.0;
    k.heading = velocity ? v.heading / GeographicLib::Math::degree() : 0.0;
    k.time = v.t;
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
    const std::deque<KinematicState>& history = static_cast<const State&>(state).history;
    const KinematicState& last = history.back();
    PredictedState next{last.lat, last.lon, last.speed, last.heading};  // dt 0: the report itself
    CartesianHistoryAwareCtraModel().predict(history, last, next, std::max(0.0, dt));
    TrackEstimate e;
    e.x = next.lon;
    e.y = next.lat;
    e.speed = next.speed;
    e.yaw = compassToEnuYaw(next.heading * GeographicLib::Math::degree());

    return e;
}

TrackEstimate WindowedCtraPredictor::getState(const TrackState& state) const
{
    const KinematicState& last = static_cast<const State&>(state).history.back();
    TrackEstimate e;
    e.x = last.lon;
    e.y = last.lat;
    e.speed = last.speed;
    e.yaw = Angles::wrapPi(Angles::compassToCartesianDeg(last.heading) * GeographicLib::Math::degree());
    return e;
}
