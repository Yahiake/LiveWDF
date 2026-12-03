#pragma once

#include <limits>

#include "wdf/DenseTopology.h"

namespace wdf {
struct WorkCounters {
    long long evals = 0, iters = 0, rejects = 0, truncated = 0, recoveries = 0, cutBlocks = 0;
    WorkCounters& operator+=(const WorkCounters& o) noexcept {
        evals += o.evals, iters += o.iters, rejects += o.rejects;
        truncated += o.truncated, recoveries += o.recoveries, cutBlocks += o.cutBlocks;
        return *this;
    }
};
}  // namespace wdf

namespace wdf::state {

class DenseDiagnostics {
public:
    mutable long long newtonIters_ = 0;
    mutable long long deviceEvals_ = 0;
    mutable long long lineTrials_ = 0;
    mutable long long limitHits_ = 0;
    mutable long long gridLimitHits_ = 0;

    mutable long long jfetFallbacks_ = 0;
    bool jfetSolveFailed_ = false;
    mutable long long mosfetFallbacks_ = 0;
    bool mosfetSolveFailed_ = false;
    mutable long long opAmpSatFallbacks_ = 0;

    static constexpr long long kNoBudget = std::numeric_limits<long long>::max();
    WorkCounters work_{};
    long long evalLimit_ = kNoBudget, evalCap_ = kNoBudget;
    bool blockCut_ = false, sampleCut_ = false;
    double cutAccept_ = 0.;

    bool profileOn_ = false;
    PhaseProfile prof_{};

    void resetPhaseProfile() { prof_ = PhaseProfile{}; }
    void resetDiagnostics() {
        newtonIters_ = 0;
        deviceEvals_ = 0;
        lineTrials_ = 0;
        limitHits_ = 0;
        gridLimitHits_ = 0;
        jfetFallbacks_ = 0;
        jfetSolveFailed_ = false;
        mosfetFallbacks_ = 0;
        mosfetSolveFailed_ = false;
        opAmpSatFallbacks_ = 0;
        prof_ = PhaseProfile{};
    }
};

}  // namespace wdf::state
