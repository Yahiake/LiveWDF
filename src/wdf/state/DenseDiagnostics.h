#pragma once

#include "wdf/DenseTopology.h"

namespace wdf::state {

class DenseDiagnostics {
public:
    mutable long long newtonIters_ = 0;
    mutable long long deviceEvals_ = 0;
    // Arithmetic since construction, in multiply-adds. The load-time screens choose routes by it: a clock would make the
    // choice depend on the machine and on what else it runs.
    mutable long long work_ = 0;
    static constexpr int lawWork = 32, tableWork = 8;  // a device law with its exponentials, a junction table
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
