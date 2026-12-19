#ifndef TRACKER_H_
#define TRACKER_H_

#include "MotionVector.h"
#include "Traits.h"
#include "tracker/KalmanCtraPredictor.h"
#include "tracker/Predictor.h"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

using TrackId = uint64_t;

// Reference state of one object: what every predictor shares, and the predictor's own state
struct ObjectTrack {
    TrackId id = 0;
    double t = 0.0;  // time of the state: its latest accepted report [s]
    bool lastHasVelocity = false;  // an accepted report carried a velocity: the track has a speed to check against
    double length = 0.0, width = 0.0;  // [m], of the latest accepted (or starting) report that carried them; 0 unknown
    std::unique_ptr<TrackState> state;  // the Tracker's predictor's
};

// A source is one (author, objectId) stream; a CAM author is its own object
struct SourceKey {
    uint64_t author = 0;
    int64_t objectId = -1;

    bool operator<(const SourceKey& o) const
    {
        return author != o.author ? author < o.author : objectId < o.objectId;
    }
};

// Owns the tracks, the source -> track association and the predictor that keeps and projects them
class Tracker
{
public:
    // defaults from Traits<Tracker>; the predictor's from its own traits
    struct Params {
        double gateAlong = Traits<Tracker>::GATE_ALONG;      // [m]
        double gateAcross = Traits<Tracker>::GATE_ACROSS;    // [m]
        double retireAfter = Traits<Tracker>::RETIRE_AFTER;  // [s]
        PredictorKind predictor = PredictorKind::KalmanCtra;
        KalmanCtraPredictor::Params kalman;  // PredictorKind::KalmanCtra; its measNoise is the generic layer's
    };

    explicit Tracker(const Params& params);

    // Track moved to time t, also back to a time before its state; the track itself is not modified
    TrackEstimate project(const ObjectTrack& track, double t) const;

    // project(), cached per (track, t) for one message: association and checks project the same tracks to the
    // same report times. Valid until clearProjections(): within a message a track is updated only by its own
    // vector (the objects of one message never share a track), after its projection was taken
    const TrackEstimate& getProjection(const ObjectTrack& track, double t) const;
    void clearProjections() { m_projections.clear(); }

    // Track projected to v's time and v's position residual to it [m], optionally split along and
    // across the projected yaw; false when not finite
    bool residual(const ObjectTrack& track, const MotionVector& v, double& residual, double* along = nullptr,
                  double* across = nullptr) const;

    // Track id per vector of one message, 0 when none
    std::vector<TrackId> associate(const std::vector<const MotionVector*>& vectors);
    ObjectTrack* getObjectTrack(TrackId id);
    // an accepted report; true when it reached the predictor (with a velocity, in sequence)
    bool update(ObjectTrack& track, const MotionVector& v);
    ObjectTrack& initiateTrack(const MotionVector& v);
    std::vector<TrackId> retireStaleTracks(double now);

    // the track's state at track.t, and the predictor's NIS of its latest update when it has one
    TrackEstimate getState(const ObjectTrack& track) const;
    std::optional<double> getNis(const ObjectTrack& track) const;

    TrackId getTrackId(const MotionVector& v) const;
    void setBind(const MotionVector& v, TrackId trackId);

    const std::vector<ObjectTrack>& getTracks() const { return m_tracks; }

private:
    // association gate on v's residual to the projected track, along and across its yaw [m]
    bool insideGate(const ObjectTrack& track, const MotionVector& v, double along, double across) const;

    std::vector<ObjectTrack> m_tracks;
    std::map<SourceKey, TrackId> m_bindings;  // source -> the track it is associated with

    Params m_params;
    std::unique_ptr<Predictor> m_predictor;
    TrackId m_nextId = 1;

    mutable std::map<std::pair<TrackId, double>, TrackEstimate> m_projections;  // getProjection(), one message
};

// The predictor of Tracker::Params::predictor
std::unique_ptr<Predictor> createPredictor(const Tracker::Params& params);

#endif  // TRACKER_H_
