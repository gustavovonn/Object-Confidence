#include "tracker/PontualCtraPredictor.h"

#include "CtraKinematics.h"

#include <GeographicLib/Math.hpp>

#include <algorithm>
#include <cmath>

namespace {

void take(PontualCtraPredictor::State& s, const MotionVector& v)
{
    s.x = v.x;
    s.y = v.y;
    const bool velocity = std::isfinite(v.speed);
    s.speed = velocity ? v.speed : 0.0;
    s.heading = velocity ? v.heading : 0.0;
    s.accel = std::isfinite(v.accel) ? v.accel : 0.0;
    s.yawRate = std::isfinite(v.yawRate) ? v.yawRate : 0.0;
}

}  // namespace

std::unique_ptr<TrackState> PontualCtraPredictor::init(const MotionVector& v) const
{
    auto state = std::make_unique<State>();
    take(*state, v);
    return state;
}

// the report replaces the state
void PontualCtraPredictor::update(TrackState& state, const MotionVector& v) const
{
    take(static_cast<State&>(state), v);
}

TrackEstimate PontualCtraPredictor::project(const TrackState& state, double dt) const
{
    const State& s = static_cast<const State&>(state);
    KinematicState start;
    start.speed = s.speed;
    start.heading = s.heading / GeographicLib::Math::degree();
    const LocalDisplacement step = integrateCtra(start, s.accel, s.yawRate, std::max(0.0, dt));
    TrackEstimate e;
    e.x = s.x + step.dx;
    e.y = s.y + step.dy;
    e.speed = step.speed;
    e.yaw = compassToEnuYaw(step.heading * GeographicLib::Math::degree());
    return e;
}

TrackEstimate PontualCtraPredictor::getState(const TrackState& state) const
{
    return project(state, 0.0);
}
