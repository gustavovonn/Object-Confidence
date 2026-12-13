// records.csv: one row per motion vector, the engine's report on it; with the state part (replay --state) also the
// vector, the track's projection and state (lat/lon, so the ground truth can be compared without the local plane)
#pragma once

#include "EngineReport.h"

#include <GeographicLib/LocalCartesian.hpp>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace records {

// the column names, in file order
inline const std::vector<std::string> BASE_COLUMNS = {
    "receiver", "rcvTime", "t", "author", "objectId", "origin", "trueStation", "outcome", "trackId", "residual",
    "consistencyFailed", "predictiveFailed", "confidence", "attackType", "objectConfidence", "authorConfidence",
    "authorKindConfidence"};
inline const std::vector<std::string> STATE_COLUMNS = {
    "measLat", "measLon", "predLat", "predLon", "vhat", "stateT", "stateLat", "stateLon", "stateV", "stateYaw", "nis",
    "taken", "sendTime", "measSpeed", "measAccel", "measYawRate"};

// the vector and its track (replay --state); NaN where absent
struct RecordState {
    double measLat = NAN, measLon = NAN;  // the vector [deg]
    double predLat = NAN, predLon = NAN;  // the track projected to the vector's time, before it [deg]
    double vhat = NAN;                    // the projection's speed [m/s]
    double stateT = NAN;                  // [s]
    double stateLat = NAN, stateLon = NAN;  // the track after the vector [deg]
    double stateV = NAN, stateYaw = NAN;
    double nis = NAN;
    bool taken = false;
    double sendTime = NAN;  // the vector's message [s]
    double measSpeed = NAN;    // the vector's [m/s]
    double measAccel = NAN;    // [m/s^2]
    double measYawRate = NAN;  // heading rate, clockwise [rad/s]
};

// one row; the sentinels of an absent engine part: residual -1, confidence -1, the other confidences NaN
struct Record {
    uint64_t receiver = 0;
    double rcvTime = 0.0;
    double t = 0.0;
    uint64_t author = 0;
    int64_t objectId = -1;
    Origin origin = Origin::Cam;
    int64_t trueStation = -1;
    Outcome outcome = Outcome::Dropped;
    TrackId trackId = 0;
    double residual = -1.0;
    bool consistencyFailed = false;
    bool predictiveFailed = false;
    double confidence = -1.0;
    int attackType = 0;
    double objectConfidence = NAN;
    double authorConfidence = NAN;
    double authorKindConfidence = NAN;
    std::optional<RecordState> state;
};

inline const char* outcomeName(Outcome o)
{
    switch (o) {
        case Outcome::Dropped: return "dropped";
        case Outcome::StartedTrack: return "started";
        case Outcome::Accepted: return "accepted";
        case Outcome::Rejected: return "rejected";
    }
    return "?";
}

class RecordWriter {
public:
    RecordWriter(const std::string& path, bool state, const GeographicLib::LocalCartesian& plane)
        : m_out(path), m_state(state), m_plane(plane)
    {
        if (!m_out) {
            return;
        }
        writeNames(BASE_COLUMNS, true);
        if (m_state) {
            writeNames(STATE_COLUMNS, false);
        }
        m_out << '\n';
    }

    bool ok() const { return static_cast<bool>(m_out); }

    // the engine's report on one vector, received at now
    void write(const EngineReport& r, double now, const MotionVector& vector, int attackType, double sendTime)
    {
        Record record;
        record.receiver = r.receiver;
        record.rcvTime = now;
        record.t = r.t;
        record.author = r.author;
        record.objectId = r.objectId;
        record.origin = r.origin;
        record.trueStation = r.trueStation;
        record.outcome = r.outcome;
        record.attackType = attackType;
        const TrackerReport tracker = r.tracker.value_or(TrackerReport());
        record.trackId = tracker.trackId;

        if (r.checker) {
            record.residual = r.checker->residual;
            record.consistencyFailed = r.checker->consistencyFailed;
            record.predictiveFailed = r.checker->predictiveFailed;
        }

        if (r.scorer) {
            record.confidence = r.scorer->confidence;
            record.objectConfidence = r.scorer->objectConfidence;
            record.authorConfidence = r.scorer->authorConfidence;
            record.authorKindConfidence = r.scorer->authorKindConfidence;
        }

        if (m_state) {
            const TrackEstimate projection = tracker.projection.value_or(TrackEstimate());
            const TrackEstimate state = tracker.state.value_or(TrackEstimate());
            RecordState s;
            toLatLon(vector.x, vector.y, s.measLat, s.measLon);
            toLatLon(projection.x, projection.y, s.predLat, s.predLon);
            s.vhat = projection.speed;
            s.stateT = tracker.stateT;
            toLatLon(state.x, state.y, s.stateLat, s.stateLon);
            s.stateV = state.speed;
            s.stateYaw = state.yaw;
            s.nis = tracker.nis.value_or(NAN);
            s.taken = tracker.taken;
            s.sendTime = sendTime;
            s.measSpeed = vector.speed;
            s.measAccel = vector.accel;
            s.measYawRate = vector.yawRate;
            record.state = s;
        }
        write(record);
    }

    // times and lat/lon with 10 digits, the rest with 6
    void write(const Record& r)
    {
        m_out << r.receiver << ',' << r.rcvTime << ',' << fine(r.t) << ',' << r.author << ',' << r.objectId << ','
              << (r.origin == Origin::Cam ? "cam" : "cpm") << ',' << r.trueStation << ',' << outcomeName(r.outcome)
              << ',' << r.trackId << ',' << r.residual << ',' << r.consistencyFailed << ',' << r.predictiveFailed
              << ',' << r.confidence << ',' << r.attackType << ',' << r.objectConfidence << ',' << r.authorConfidence
              << ',' << r.authorKindConfidence;
        if (m_state && r.state) {
            const RecordState& s = *r.state;
            m_out << ',' << fine(s.measLat) << ',' << fine(s.measLon) << ',' << fine(s.predLat) << ','
                  << fine(s.predLon) << ',' << s.vhat << ',' << fine(s.stateT) << ',' << fine(s.stateLat) << ','
                  << fine(s.stateLon) << ',' << s.stateV << ',' << s.stateYaw << ',' << s.nis << ',' << s.taken << ','
                  << fine(s.sendTime) << ',' << s.measSpeed << ',' << s.measAccel << ',' << s.measYawRate;
        }
        m_out << '\n';
    }

private:
    void writeNames(const std::vector<std::string>& names, bool first)
    {
        for (const std::string& name : names) {
            if (!first) {
                m_out << ',';
            }
            m_out << name;
            first = false;
        }
    }

    void toLatLon(double x, double y, double& lat, double& lon) const
    {
        if (!std::isfinite(x)) {
            return;  // stays NaN
        }
        double height = 0.0;
        m_plane.Reverse(x, y, 0.0, lat, lon, height);
    }

    // a value printed with 10 digits
    struct Fine {
        double value;
    };
    static Fine fine(double value) { return Fine{value}; }
    friend std::ostream& operator<<(std::ostream& out, Fine f)
    {
        return out << std::setprecision(10) << f.value << std::setprecision(6);
    }

    std::ofstream m_out;
    bool m_state;
    GeographicLib::LocalCartesian m_plane;
};

// reads the columns by their header names; the state part only when the file has all its columns
class RecordReader {
public:
    explicit RecordReader(const std::string& path) : m_in(path)
    {
        if (!m_in) {
            throw std::runtime_error("cannot open " + path);
        }
        std::string line;
        std::getline(m_in, line);
        const std::vector<std::string> header = split(line);
        for (const std::string& name : BASE_COLUMNS) {
            m_base.push_back(indexOf(header, name));
            if (m_base.back() < 0) {
                throw std::runtime_error(path + " has no " + name + " column");
            }
        }
        for (const std::string& name : STATE_COLUMNS) {
            m_stateColumns.push_back(indexOf(header, name));
            m_hasState = m_hasState && m_stateColumns.back() >= 0;
        }
    }

    bool hasState() const { return m_hasState; }

    bool nextRecord(Record& r)
    {
        std::string line;
        if (!std::getline(m_in, line)) {
            return false;
        }
        m_cells = split(line);
        const auto base = [&](int i) { return m_cells.at(m_base[i]).c_str(); };
        r = Record();
        r.receiver = std::strtoull(base(0), nullptr, 10);
        r.rcvTime = std::strtod(base(1), nullptr);
        r.t = std::strtod(base(2), nullptr);
        r.author = std::strtoull(base(3), nullptr, 10);
        r.objectId = std::strtoll(base(4), nullptr, 10);
        r.origin = std::string(base(5)) == "cam" ? Origin::Cam : Origin::Cpm;
        r.trueStation = std::strtoll(base(6), nullptr, 10);
        r.outcome = outcomeOf(base(7));
        r.trackId = std::strtoull(base(8), nullptr, 10);
        r.residual = std::strtod(base(9), nullptr);
        r.consistencyFailed = std::string(base(10)) == "1";
        r.predictiveFailed = std::string(base(11)) == "1";
        r.confidence = std::strtod(base(12), nullptr);
        r.attackType = static_cast<int>(std::strtol(base(13), nullptr, 10));
        r.objectConfidence = std::strtod(base(14), nullptr);
        r.authorConfidence = std::strtod(base(15), nullptr);
        r.authorKindConfidence = std::strtod(base(16), nullptr);
    
        if (m_hasState) {
            const auto cell = [&](int i) { return m_cells.at(m_stateColumns[i]).c_str(); };
            const auto number = [&](int i) { return std::strtod(cell(i), nullptr); };
            RecordState s;
            s.measLat = number(0);
            s.measLon = number(1);
            s.predLat = number(2);
            s.predLon = number(3);
            s.vhat = number(4);
            s.stateT = number(5);
            s.stateLat = number(6);
            s.stateLon = number(7);
            s.stateV = number(8);
            s.stateYaw = number(9);
            s.nis = number(10);
            s.taken = std::string(cell(11)) == "1";
            s.sendTime = number(12);
            s.measSpeed = number(13);
            s.measAccel = number(14);
            s.measYawRate = number(15);
            r.state = s;
        }
        return true;
    }

private:
    static std::vector<std::string> split(const std::string& line)
    {
        std::vector<std::string> cells;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            cells.push_back(cell);
        }
        return cells;
    }

    static int indexOf(const std::vector<std::string>& header, const std::string& name)
    {
        for (std::size_t i = 0; i < header.size(); ++i) {
            if (header[i] == name) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    static Outcome outcomeOf(const std::string& name)
    {
        if (name == "started") return Outcome::StartedTrack;
        if (name == "accepted") return Outcome::Accepted;
        if (name == "rejected") return Outcome::Rejected;
        return Outcome::Dropped;
    }

    std::ifstream m_in;
    std::vector<int> m_base;
    std::vector<int> m_stateColumns;
    bool m_hasState = true;
    std::vector<std::string> m_cells;
};

}  // namespace records
