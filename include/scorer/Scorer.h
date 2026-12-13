#ifndef SCORER_H_
#define SCORER_H_

#include "Traits.h"

#include <cstdint>
#include <unordered_map>

// Confidence of a vector: its track's (Object), or the lower of its track's and its author's (MinAuthor), or of its
// track's and its author's for that container kind, CAM or CPM objects (MinAuthorKind)
enum class ConfidenceMode : uint8_t { Object, MinAuthor, MinAuthorKind };

// Confidence per key (a track, or an author): Beta reputation with forgetting
// An accepted report is a hit, a rejected one a miss
class Scorer
{
public:
    // defaults from Traits<Scorer>
    struct Params {
        double forgetting = Traits<Scorer>::FORGETTING;  // lambda
    };

    explicit Scorer(const Params& params) : m_lambda(params.forgetting) {}

    double hit(uint64_t trackId) { return add(trackId, 1.0, 0.0); }
    double miss(uint64_t trackId) { return add(trackId, 0.0, 1.0); }

    // Expectation of Beta(r + 1, s + 1); 0.5 without evidence
    double getConfidence(uint64_t trackId) const
    {
        auto it = m_evidence.find(trackId);
        return it != m_evidence.end() ? expectation(it->second) : 0.5;
    }

    void forget(uint64_t trackId) { m_evidence.erase(trackId); }

private:
    struct Evidence {
        double r = 0.0;  // positive
        double s = 0.0;  // negative
    };

    static double expectation(const Evidence& e) { return (e.r + 1.0) / (e.r + e.s + 2.0); }

    double add(uint64_t trackId, double r, double s)
    {
        Evidence& e = m_evidence[trackId];
        e.r = m_lambda * e.r + r;
        e.s = m_lambda * e.s + s;
        return expectation(e);
    }

    double m_lambda;
    std::unordered_map<uint64_t, Evidence> m_evidence;
};

#endif  // SCORER_H_
