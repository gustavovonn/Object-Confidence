#include "checker/Checker.h"

#include <cmath>

bool Checker::plausible(const MotionVector& v) const
{
    const bool position = std::isfinite(v.t) && std::isfinite(v.x) && std::isfinite(v.y);
    // no velocity (NaN), or a finite one
    const bool velocity = std::isnan(v.speed) || (std::isfinite(v.speed) && std::isfinite(v.heading) && v.speed >= 0.0);
    return position && velocity;
}

std::optional<CheckerReport> Checker::check(const Tracker& tracker, const ObjectTrack& track, const MotionVector& v,
                                            const TrackEstimate& projection) const
{
    const double residual = std::hypot(v.x - projection.x, v.y - projection.y);

    if (!std::isfinite(residual)) {
        return std::nullopt;
    }

    CheckerReport c;
    c.residual = residual;
    c.consistencyFailed = !consistent(tracker, track, v, projection);
    c.predictiveFailed = !predictive(residual);
    return c;
}

/**
 * @brief Consistency against the track: the reported speed against the track's speed projected to the report
 * time (speed check), and a moving object reported too close to the track's position at its latest update
 * (frozen rule). Needs a velocity in the report and in the track; passes without one
 * @return true when passed
 */
bool Checker::consistent(const Tracker& tracker, const ObjectTrack& track, const MotionVector& v,
                         const TrackEstimate& projection) const
{
    using Frozen = Traits<Checker>::Consistency::Frozen;
    const Params::Consistency& p = m_params.consistency;
    if (!p.enable || !std::isfinite(v.speed) || !track.lastHasVelocity) {
        return true;
    }
    if (std::abs(v.speed - projection.speed) > p.speedTolerance) {
        return false;
    }
    const double dt = std::abs(v.t - track.t);
    if (!p.frozen.enable || dt < Frozen::MIN_DT) {
        return true;
    }
    const TrackEstimate state = tracker.getState(track);
    const double speed = 0.5 * (v.speed + state.speed);
    const bool frozen = speed > Frozen::SPEED && std::hypot(v.x - state.x, v.y - state.y) < p.frozen.scale * speed * dt;
    return !frozen;
}

bool Checker::predictive(double residual) const
{
    return !m_params.predictive.enable || residual <= m_params.predictive.maxPosDev;
}
