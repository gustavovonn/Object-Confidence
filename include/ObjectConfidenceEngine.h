#ifndef OBJECT_CONFIDENCE_ENGINE_H_
#define OBJECT_CONFIDENCE_ENGINE_H_

#include "EngineReport.h"
#include "MotionVector.h"
#include "StageTimer.h"
#include "checker/Checker.h"
#include "scorer/Scorer.h"
#include "tracker/Tracker.h"

#include <cstdint>
#include <vector>

// Receiver-local confidence of object trajectories.
//   0 retireStaleTracks   tracks without an accepted report for retireAfter, before association
//   1 plausibility        finite values (Checker)
//   2 associate           per message: bound source keeps its track; unbound sources jointly,
//                         one per track, inside the gate (Hungarian)
//   3 checks              per vector with a track, all against the track projected to the vector time (Checker):
//                         consistency (speed, frozen position) and predictive (position residual)
//   4 update              only vectors that passed the checks (accepted), through the Tracker's predictor
//   5 score               hit or miss on the track, and on the author (Params::confidence)
class ObjectConfidenceEngine
{
public:
    // each component's own, defaulting from its Traits
    struct Params {
        Tracker::Params tracker;
        Checker::Params checker;
        Scorer::Params scorer;
        ConfidenceMode confidence = ConfidenceMode::Object;
        bool recordState = false;  // fill TrackerReport's track-state fields (diagnosis)
    };

    ObjectConfidenceEngine();
    explicit ObjectConfidenceEngine(const Params& params);

    // Vectors of one received message, in any container
    std::vector<EngineReport> onMotionVectors(const std::vector<MotionVector>& vectors, uint64_t receiver, double now);

    const Tracker& getTracker() const { return m_tracker; }
    const Checker& getChecker() const { return m_checker; }
    const Scorer& getScorer() const { return m_scorer; }
    const Params& getParams() const { return m_params; }

    // Per-stage timing; null disables it
    void setStageTimer(StageTimer* timer) { m_timer = timer; }

    // tracks the latest message was associated against (after retirement): the receiver's neighbourhood
    std::size_t getLiveTracks() const { return m_liveTracks; }

private:
    void process(const MotionVector& v, TrackId trackId, EngineReport& engine_report);
    void score(const MotionVector& v, TrackId trackId, bool passed, ScorerReport& r);
    static uint64_t getAuthorKindKey(const MotionVector& v);
    double combine(const ScorerReport& r) const;

    Params m_params;
    StageTimer* m_timer = nullptr;
    std::size_t m_liveTracks = 0;

    Tracker m_tracker;
    Checker m_checker;

    Scorer m_scorer;        // per track
    Scorer m_authorScorer;      // per author
    Scorer m_authorKindScorer;  // per author and container kind
};

#endif  // OBJECT_CONFIDENCE_ENGINE_H_
