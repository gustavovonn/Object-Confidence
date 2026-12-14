#include "ObjectConfidenceEngine.h"

#include <algorithm>
#include <cmath>

ObjectConfidenceEngine::ObjectConfidenceEngine()
    : ObjectConfidenceEngine(Params{})
{
}

ObjectConfidenceEngine::ObjectConfidenceEngine(const Params& params)
    : m_params(params), m_tracker(params.tracker), m_checker(params.checker), m_scorer(params.scorer),
      m_authorScorer(params.scorer), m_authorKindScorer(params.scorer)
{
}

std::vector<EngineReport> ObjectConfidenceEngine::onMotionVectors(const std::vector<MotionVector>& vectors,
                                                                  uint64_t receiver, double now)
{
    MaybeStage whole(m_timer, "onMotionVectors");

    // stale tracks leave before association, so no vector is compared with a dead track
    {
        MaybeStage s(m_timer, "0 retire");
        // Paradigm choice: a retired track's evidence is erased, an author's never is (the author scorer grows
        // with the authors this receiver has heard; forgetting decays it only when new evidence arrives)
        for (TrackId id : m_tracker.retireStaleTracks(now)) {
            m_scorer.forget(id);
        }
    }

    // projections of the previous message are stale: tracks were updated and time moved on
    m_tracker.clearProjections();
    m_liveTracks = m_tracker.getTracks().size();

    std::vector<EngineReport> engine_report(vectors.size());
    std::vector<const MotionVector*> plausibleVectors;
    std::vector<std::size_t> plausibleIndex;
    {
        MaybeStage s(m_timer, "1 plausibility");
        for (std::size_t i = 0; i < vectors.size(); ++i) {
            const MotionVector& v = vectors[i];
            EngineReport& r = engine_report[i];
            r.t = v.t;
            r.receiver = receiver;
            r.author = v.author;
            r.objectId = v.objectId;
            r.origin = v.origin;
            r.trueStation = v.trueStation;

            if (m_checker.plausible(v)) {
                plausibleVectors.push_back(&v);
                plausibleIndex.push_back(i);
            } else {
                r.outcome = Outcome::Dropped;
            }
        }
    }

    std::vector<TrackId> trackIds;
    {
        MaybeStage s(m_timer, "2 associate");
        trackIds = m_tracker.associate(plausibleVectors);
    }

    for (std::size_t k = 0; k < plausibleVectors.size(); ++k) {
        process(*plausibleVectors[k], trackIds[k], engine_report[plausibleIndex[k]]);
    }

    return engine_report;
}

/**
 * @brief The vector's verdict as evidence on its track, its author and its author and kind, whatever the paradigm:
 * the paradigms differ only in the confidence they report (combine), so one run records all three
 */
void ObjectConfidenceEngine::score(const MotionVector& v, TrackId trackId, bool passed, ScorerReport& r)
{
    r.objectConfidence = passed ? m_scorer.hit(trackId) : m_scorer.miss(trackId);
    r.authorConfidence = passed ? m_authorScorer.hit(v.author) : m_authorScorer.miss(v.author);
    const uint64_t kindKey = getAuthorKindKey(v);
    r.authorKindConfidence = passed ? m_authorKindScorer.hit(kindKey) : m_authorKindScorer.miss(kindKey);
    r.confidence = combine(r);
}

// the author and the container kind (CAM 0, CPM 1) in the lowest bit
uint64_t ObjectConfidenceEngine::getAuthorKindKey(const MotionVector& v)
{
    return (v.author << 1) | (v.origin == Origin::Cpm ? 1u : 0u);
}

// the confidence of Params::confidence: the track's, or the lower of the track's and the author's (or author
// and kind)
double ObjectConfidenceEngine::combine(const ScorerReport& r) const
{
    switch (m_params.confidence) {
        case ConfidenceMode::MinAuthor: return std::min(r.objectConfidence, r.authorConfidence);
        case ConfidenceMode::MinAuthorKind: return std::min(r.objectConfidence, r.authorKindConfidence);
        default: return r.objectConfidence;
    }
}

/**
 * @brief Pipeline for each single state motion vector: check, associate,
 * update, score
 */
void ObjectConfidenceEngine::process(const MotionVector& v, TrackId trackId, EngineReport& engine_report)
{
    ObjectTrack* track = trackId != 0 ? m_tracker.getObjectTrack(trackId) : nullptr;
    std::optional<CheckerReport> checker;  // set when the track was projected
    TrackEstimate projection;
    if (track != nullptr) {
        MaybeStage s(m_timer, "3 checks");
        projection = m_tracker.getProjection(*track, v.t);
        checker = m_checker.check(m_tracker, *track, v, projection);
    }

    TrackerReport tracker;
    ScorerReport scorer;

    // New track
    if (!checker) {
        // Creates the new track, its state starting from this vector
        const ObjectTrack& started = m_tracker.initiateTrack(v);

        m_tracker.setBind(v, started.id);
        tracker.trackId = started.id;
        tracker.taken = true;
        // a new track starts trusted and adds no evidence: its confidence is its author's
        scorer.objectConfidence = 1.0;
        scorer.authorConfidence = m_authorScorer.getConfidence(v.author);
        scorer.authorKindConfidence = m_authorKindScorer.getConfidence(getAuthorKindKey(v));
        scorer.confidence = combine(scorer);
        // the track's state after the vector, as its predictor keeps it
        if (m_params.recordState) {
            tracker.stateT = started.t;
            tracker.state = m_tracker.getState(started);
        }
        engine_report.outcome = Outcome::StartedTrack;
        engine_report.tracker = tracker;
        engine_report.scorer = scorer;
        return;
    }

    const bool passed = !checker->predictiveFailed && !checker->consistencyFailed;
    // a source that lost its track to another object of its message is bound again where it is accepted
    const bool bound = m_tracker.getTrackId(v) == track->id;
    tracker.trackId = track->id;

    if (m_params.recordState) {
        tracker.projection = projection;
    }

    // If the object passed the checks, update the known track with the measurement
    if (passed) {
        MaybeStage s(m_timer, "4 update");
    
        tracker.taken = m_tracker.update(*track, v);

        if (m_params.recordState && tracker.taken) {
            tracker.nis = m_tracker.getNis(*track);
        }

        if (!bound) {
            m_tracker.setBind(v, track->id);
        }
    }

    {
        MaybeStage s(m_timer, "5 score");
        score(v, tracker.trackId, passed, scorer);
    }

    if (m_params.recordState) {
        tracker.stateT = track->t;
        tracker.state = m_tracker.getState(*track);
    }

    engine_report.outcome = passed ? Outcome::Accepted : Outcome::Rejected;
    engine_report.tracker = tracker;
    engine_report.checker = checker;
    engine_report.scorer = scorer;
}
