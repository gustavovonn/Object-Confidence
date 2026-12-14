#include "tracker/Tracker.h"

#include "Hungarian.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace {

SourceKey keyOf(const MotionVector& v)
{
    return SourceKey{v.author, v.objectId};
}

}  // namespace

Tracker::Tracker(const Params& params)
    : m_params(params), m_predictor(createPredictor(params))
{
}

/**
 * @brief Projects the track to time t; the track itself is not modified
 */
TrackEstimate Tracker::project(const ObjectTrack& track, double t) const
{
    const double dt = t - track.t;
    TrackEstimate e = m_predictor->project(*track.state, std::max(0.0, dt));
    // FIX: a report older than the track state (a CPM object measured before a newer report of the same object was
    // accepted) was compared with the newer state: an honest report off by v * |dt|, rejected at speed. The
    // predictors do not run backwards, so the state is moved back along its velocity to the report time
    if (dt < 0.0) {
        e.x += e.speed * std::cos(e.yaw) * dt;
        e.y += e.speed * std::sin(e.yaw) * dt;
    }
    return e;
}

/**
 * @brief Returns the already computed Track projection or computes
 * for the first time
 */
const TrackEstimate& Tracker::getProjection(const ObjectTrack& track, double t) const
{
    const auto key = std::make_pair(track.id, t);
    auto it = m_projections.find(key);

    // not found, compute the projection and store it
    if (it == m_projections.end()) {
        it = m_projections.emplace(key, project(track, t)).first;
    }

    return it->second;
}

TrackEstimate Tracker::getState(const ObjectTrack& track) const
{
    return m_predictor->getState(*track.state);
}

std::optional<double> Tracker::getNis(const ObjectTrack& track) const
{
    return m_predictor->getNis(*track.state);
}

bool Tracker::residual(const ObjectTrack& track, const MotionVector& v, double& residual, double* along,
                       double* across) const
{
    const TrackEstimate& predicted = getProjection(track, v.t);
    const double dx = v.x - predicted.x;
    const double dy = v.y - predicted.y;
    residual = std::hypot(dx, dy);
    if (along != nullptr && across != nullptr) {
        // components along and across the projected track yaw (ENU)
        const double yaw = predicted.yaw;
        *along = dx * std::cos(yaw) + dy * std::sin(yaw);
        *across = -dx * std::sin(yaw) + dy * std::cos(yaw);
    }
    return std::isfinite(residual);
}

bool Tracker::insideGate(const ObjectTrack& track, const MotionVector& v, double along, double across) const
{
    if (track.length > 0.0 && track.width > 0.0 && v.length > 0.0 && v.width > 0.0) {
        return std::abs(along) <= 0.5 * (track.length + v.length) && std::abs(across) <= 0.5 * (track.width + v.width);
    }
    return std::hypot(along / m_params.gateAlong, across / m_params.gateAcross) <= 1.0;
}

std::vector<TrackId> Tracker::associate(const std::vector<const MotionVector*>& vectors)
{
    std::vector<TrackId> trackOf(vectors.size(), 0);

    // the objects of one message are distinct (ETSI TS 103 324): they never share a
    // track. heldBy: track -> vector of this message holding it
    std::map<TrackId, std::size_t> heldBy;
    std::vector<std::size_t> unbound;

    for (std::size_t i = 0; i < vectors.size(); ++i) {
        auto b = m_bindings.find(keyOf(*vectors[i]));
        ObjectTrack* track = b != m_bindings.end() ? getObjectTrack(b->second) : nullptr;
        if (track == nullptr) {
            // do not have any associated track for this object.
            // the object id may be retired, switched in the font or
            // it is a new vehicle
            unbound.push_back(i);
            continue;
        }
        // the engine still has the tracking for this author object id
        auto held = heldBy.find(track->id);
        if (held == heldBy.end()) {
            heldBy[track->id] = i;
            trackOf[i] = track->id;
            continue;
        }
        // two bound objects of this message on one track: the closer keeps it, the other is associated again
        double di = 0.0;
        double dh = 0.0;
        residual(*track, *vectors[i], di);
        residual(*track, *vectors[held->second], dh);
        if (di < dh) {
            trackOf[held->second] = 0;
            unbound.push_back(held->second);
            held->second = i;
            trackOf[i] = track->id;
        } else {
            unbound.push_back(i);
        }
    }

    // all objects ids are bounded to a track or there are no tracks yet
    if (unbound.empty() || m_tracks.empty()) {
        return trackOf;
    }

    // a CAM object is the station itself, where the objectId was setted -1
    std::set<TrackId> withCam;
    for (const auto& b : m_bindings) {
        if (b.first.objectId < 0) {
            withCam.insert(b.second);
        }
    }

    // outside the gate: finite but above any sum of gated costs, so feasible matches come first
    const double infeasible = 1e6;

    // Cost matrix, i. e. the residuals between each unbound object and the existing tracks.
    // Paradigm choice: feasible when the two bounding boxes overlap, centre to centre along and across the projected
    // track yaw within half the sum of their lengths and widths: one object, solid bodies do not interpenetrate. No
    // margin for the position error. Without both sizes, the ellipse of gateAlong (maxPosDev) along and gateAcross
    // (half a SUMO lane) across
    std::vector<std::vector<double>> cost(unbound.size(), std::vector<double>(m_tracks.size(), infeasible));
    for (std::size_t r = 0; r < unbound.size(); ++r) {
        const MotionVector& v = *vectors[unbound[r]];
        for (std::size_t c = 0; c < m_tracks.size(); ++c) {
            // a track already held by another object of this message, or a second CAM source
            if (heldBy.count(m_tracks[c].id) || (v.objectId < 0 && withCam.count(m_tracks[c].id))) {
                continue;
            }
            double d = 0.0;
            double along = 0.0;
            double across = 0.0;
            // euclidean distance between tracks projected in delta time and
            // the incoming object
            if (residual(m_tracks[c], v, d, &along, &across) && insideGate(m_tracks[c], v, along, across)) {
                cost[r][c] = d;
            }
        }
    }

    std::vector<int> assignment;

    // Hungarian attribution solve O(n³). It looks for the minimum sum of the costs,
    // i. e. the best association between unbound objects and existing tracks
    HungarianAlgorithm().Solve(cost, assignment);
    for (std::size_t r = 0; r < unbound.size(); ++r) {
        const int c = assignment[r];
        if (c >= 0 && cost[r][c] < infeasible) {
            trackOf[unbound[r]] = m_tracks[c].id;
        }
    }
    return trackOf;
}

// the size of the latest report that carried one: the track's box in the association gate
static void registerDimensions(ObjectTrack& track, const MotionVector& v)
{
    if (v.length > 0.0 && v.width > 0.0) {
        track.length = v.length;
        track.width = v.width;
    }
}

bool Tracker::update(ObjectTrack& track, const MotionVector& v)
{
    registerDimensions(track, v);  // every report that passed the checks, also one the predictor does not take below

    // a report without velocity is not taken (the UKF has no position-only measurement), whatever the predictor
    if (!std::isfinite(v.speed)) {
        return false;
    }

    // Paradigm choice: a report older than the track state (out of sequence: a CPM object measured before a newer
    // report of the same object was accepted) is checked and scored, but not taken. The predictors do not run
    // backwards, so taking it at the state time would pull the track back by v * |dt|
    if (v.t < track.t) {
        return false;
    }

    m_predictor->update(*track.state, v);

    track.t = v.t;
    track.lastHasVelocity = true;

    return true;
}

/**
 * @brief Creates a new track, its predictor state starting from the first vector
 */
ObjectTrack& Tracker::initiateTrack(const MotionVector& v)
{
    ObjectTrack track;
    track.id = m_nextId++;  // local ids!
    registerDimensions(track, v);
    track.t = v.t;
    track.lastHasVelocity = std::isfinite(v.speed);
    track.state = m_predictor->init(v);

    m_tracks.push_back(std::move(track));
    return m_tracks.back();
}

std::vector<TrackId> Tracker::retireStaleTracks(double now)
{
    std::vector<TrackId> retired;
    for (const ObjectTrack& t : m_tracks) {
        if (now - t.t > m_params.retireAfter) {
            retired.push_back(t.id);
        }
    }
    if (retired.empty()) {
        return retired;
    }

    auto isRetired = [&retired](TrackId id) {
        return std::find(retired.begin(), retired.end(), id) != retired.end();
    };
    m_tracks.erase(std::remove_if(m_tracks.begin(), m_tracks.end(),
                                  [&](const ObjectTrack& t) { return isRetired(t.id); }),
                   m_tracks.end());
    for (auto it = m_bindings.begin(); it != m_bindings.end();) {
        it = isRetired(it->second) ? m_bindings.erase(it) : std::next(it);
    }
    return retired;
}

TrackId Tracker::getTrackId(const MotionVector& v) const
{
    auto it = m_bindings.find(keyOf(v));
    return it != m_bindings.end() ? it->second : 0;
}

void Tracker::setBind(const MotionVector& v, TrackId trackId)
{
    m_bindings[keyOf(v)] = trackId;
}

ObjectTrack* Tracker::getObjectTrack(TrackId id)
{
    for (ObjectTrack& t : m_tracks) {
        if (t.id == id) {
            return &t;
        }
    }
    return nullptr;
}
