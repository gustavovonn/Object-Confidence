// replay's latency profiling (--profile, --csv-out, --latency-out, --bands): time per stage of the engine, per
// message and against the receiver's neighbourhood (live tracks)
#pragma once

#include "StageTimer.h"
#include "reader/RunMetadata.h"
#include "reader/Reader.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace replay {

// the engine's stages, the whole call last
constexpr const char* STAGES[] = {"0 retire", "1 plausibility", "2 associate", "3 checks", "4 update", "5 score",
                                  "onMotionVectors"};
constexpr std::size_t NUM_STAGES = sizeof(STAGES) / sizeof(STAGES[0]);
constexpr std::size_t WHOLE = NUM_STAGES - 1;

struct MessageLatency {
    std::size_t liveTracks = 0;
    double us[NUM_STAGES] = {};
};

// nearest rank, as StageStats::percentile
inline double percentileOf(std::vector<double> v, double q)
{
    if (v.empty()) {
        return 0.0;
    }
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<std::size_t>(q * static_cast<double>(v.size() - 1) + 0.5))];
}

// least-squares slope of y on x
inline double slopeOf(const std::vector<MessageLatency>& m, std::size_t stage)
{
    double n = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (const MessageLatency& r : m) {
        const double x = static_cast<double>(r.liveTracks), y = r.us[stage];
        n += 1.0;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    const double d = n * sxx - sx * sx;
    return d != 0.0 ? (n * sxy - sx * sy) / d : 0.0;
}

// latency per band of live tracks [lo, hi), the last open: markdown, to be copied from the board's terminal
inline void printBands(const std::vector<MessageLatency>& m)
{
    const std::size_t edges[] = {0, 1, 6, 11, 21, 41};
    const std::size_t numEdges = sizeof(edges) / sizeof(edges[0]);
    std::printf("\nlatency per band of live tracks [us]\n\n");
    std::printf("| Live tracks | Messages | Mean | p50 | p99 | retire | plausibility | associate | checks | update "
                "| score |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (std::size_t b = 0; b < numEdges; ++b) {
        const std::size_t lo = edges[b];
        const bool last = b + 1 == numEdges;
        const std::size_t hi = last ? 0 : edges[b + 1];
        std::vector<double> whole;
        double sums[NUM_STAGES] = {};
        for (const MessageLatency& r : m) {
            if (r.liveTracks >= lo && (last || r.liveTracks < hi)) {
                whole.push_back(r.us[WHOLE]);
                for (std::size_t k = 0; k < NUM_STAGES; ++k) {
                    sums[k] += r.us[k];
                }
            }
        }
        if (whole.empty()) {
            continue;
        }
        const double n = static_cast<double>(whole.size());
        char name[32];
        if (last) {
            std::snprintf(name, sizeof(name), "%zu+", lo);
        } else if (hi == lo + 1) {
            std::snprintf(name, sizeof(name), "%zu", lo);
        } else {
            std::snprintf(name, sizeof(name), "%zu-%zu", lo, hi - 1);
        }
        std::printf("| %s | %zu | %.1f | %.1f | %.1f", name, whole.size(), sums[WHOLE] / n,
                    percentileOf(whole, 0.50), percentileOf(whole, 0.99));
        for (std::size_t k = 0; k < WHOLE; ++k) {
            std::printf(" | %.1f", sums[k] / n);
        }
        std::printf(" |\n");
    }
    std::size_t maxTracks = 0;
    double meanTracks = 0.0;
    for (const MessageLatency& r : m) {
        maxTracks = std::max(maxTracks, r.liveTracks);
        meanTracks += static_cast<double>(r.liveTracks);
    }
    std::printf("\nslope over %zu messages: whole call %.2f us per live track, association %.2f us per live track; "
                "live tracks mean %.1f, max %zu\n",
                m.size(), slopeOf(m, WHOLE), slopeOf(m, 2), m.empty() ? 0.0 : meanTracks / static_cast<double>(m.size()),
                maxTracks);
}

// motion vectors of the whole run: a stage takes at most one sample per vector, so reserving that many keeps
// reallocation out of the timed regions
inline std::size_t countVectors(const reader::RunMetadata& run, const std::vector<uint64_t>& receivers,
                                const GeographicLib::LocalCartesian& plane)
{
    std::size_t rows = 0;
    for (uint64_t receiver : receivers) {
        reader::Reader in(run.getReceiverFile(receiver), plane);
        reader::Reception r;
        while (in.nextReception(r)) {
            rows += r.vectors.size();
        }
    }
    return rows;
}

// per message: neighbourhood and time per stage (--latency-out file, --bands table); recorded between messages,
// outside the timed regions
class LatencyLog {
public:
    ~LatencyLog()
    {
        if (m_file != nullptr) {
            std::fclose(m_file);
        }
    }

    // --latency-out: one row per message
    bool open(const std::string& path)
    {
        m_file = std::fopen(path.c_str(), "w");
        if (m_file == nullptr) {
            return false;
        }
        std::fprintf(m_file, "receiver,rcvTime,kind,vectors,liveTracks,retire_us,plausibility_us,associate_us,"
                             "checks_us,update_us,score_us,total_us\n");
        return true;
    }

    // --bands: keeps every message for the table
    void keepForBands() { m_bands = true; }

    bool active() const { return m_file != nullptr || m_bands; }

    // the timer's counts before the message; empty when inactive
    std::vector<std::size_t> mark(const StageTimer& timer) const
    {
        return active() ? timer.counts() : std::vector<std::size_t>();
    }

    void record(const StageTimer& timer, const std::vector<std::size_t>& before, uint64_t receiver, double now,
                const char* kind, std::size_t vectors, std::size_t liveTracks)
    {
        if (m_bands) {
            MessageLatency m;
            m.liveTracks = liveTracks;
            for (std::size_t k = 0; k < NUM_STAGES; ++k) {
                m.us[k] = timer.sumSince(before, STAGES[k]);
            }
            m_messages.push_back(m);
        }
        if (m_file != nullptr) {
            std::fprintf(m_file, "%llu,%.6f,%s,%zu,%zu", static_cast<unsigned long long>(receiver), now, kind, vectors,
                         liveTracks);
            for (const char* stage : STAGES) {
                std::fprintf(m_file, ",%.3f", timer.sumSince(before, stage));
            }
            std::fputc('\n', m_file);
        }
    }

    // closes the file; prints the bands table
    void finish()
    {
        if (m_file != nullptr) {
            std::fclose(m_file);
            m_file = nullptr;
        }
        if (m_bands) {
            printBands(m_messages);
        }
    }

private:
    std::FILE* m_file = nullptr;
    bool m_bands = false;
    std::vector<MessageLatency> m_messages;
};

// --csv-out: appends the per-stage rows (header when the file is new)
inline bool appendStageCsv(const std::string& path, const StageTimer& timer, const std::string& dataset)
{
    std::FILE* csv = std::fopen(path.c_str(), "a");
    if (csv == nullptr) {
        return false;
    }
    std::fseek(csv, 0, SEEK_END);
    if (std::ftell(csv) == 0) {
        std::fprintf(csv, "%s\n", StageTimer::csvHeader());
    }
    timer.writeCsv(csv, dataset.c_str());
    std::fclose(csv);
    return true;
}

}  // namespace replay
