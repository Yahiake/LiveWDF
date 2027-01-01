#pragma once

#include "wdf/DenseTopology.h"

namespace wdf::state {

class DenseDiagnostics {
public:
    mutable long long newtonIters_ = 0;
    mutable long long deviceEvals_ = 0;
    // Work since construction in multiply-adds: the junction screen chooses by it, as a clock would let other load decide.
    // The weights are a least-squares fit to CPU time over the factory sheets' replays: a device law, a table read, a node.
    mutable long long work_ = 0;
    long long mapWork_ = 0; // the state maps' share, which the junction screen leaves out
    static constexpr int lawWork = 300, tableWork = 90, nodeWork = 36;
    mutable long long lineTrials_ = 0;
    mutable long long limitHits_ = 0;
    mutable long long gridLimitHits_ = 0;

    bool fetSolveFailed_ = false;
    mutable long long opAmpSatFallbacks_ = 0;

    bool profileOn_ = false;
    PhaseProfile prof_{};

    void resetPhaseProfile() { prof_ = PhaseProfile{}; }
    void resetDiagnostics() {
        newtonIters_ = 0;
        deviceEvals_ = 0;
        lineTrials_ = 0;
        limitHits_ = 0;
        gridLimitHits_ = 0;
        fetSolveFailed_ = false;
        opAmpSatFallbacks_ = 0;
        prof_ = PhaseProfile{};
    }
};

}  // namespace wdf::state
