#ifndef CHECKER_H_
#define CHECKER_H_

#include "EngineReport.h"
#include "MotionVector.h"
#include "Traits.h"
#include "tracker/ObjectTrack.h"
#include "tracker/Tracker.h"

#include <optional>

// The checks of a vector, each a sub-check with its own Traits<Checker> layer:
//   plausibility  finite values; before association (stage 1)
//   consistency   against the track: the reported speed against the projected one, and the frozen rule (stage 3)
//   predictive    against the track: the position residual to the projection (stage 3)
class Checker
{
public:
    // defaults from Traits<Checker>; enable: replay --no-<check> turns one off, for ablations
    struct Params {
        struct Consistency {
            bool enable = true;
            double speedTolerance = Traits<Checker>::Consistency::SPEED_TOLERANCE;  // [m/s]
            struct Frozen {
                bool enable = true;
                double scale = Traits<Checker>::Consistency::Frozen::SCALE;  // share of v_avg * dt
            } frozen;
        } consistency;
        struct Predictive {
            bool enable = true;
            double maxPosDev = Traits<Checker>::Predictive::MAX_POS_DEV;  // d_max_0 [m]
        } predictive;
    };

    explicit Checker(const Params& params) : m_params(params) {}

    bool plausible(const MotionVector& v) const;

    // v against its track projected to v's time; none when the residual is not finite (v starts a track)
    std::optional<CheckerReport> check(const Tracker& tracker, const ObjectTrack& track, const MotionVector& v,
                                       const TrackEstimate& projection) const;

    bool consistent(const Tracker& tracker, const ObjectTrack& track, const MotionVector& v,
                    const TrackEstimate& projection) const;
    bool predictive(double residual) const;

    const Params& getParams() const { return m_params; }

private:
    Params m_params;
};

#endif  // CHECKER_H_
