#include <catch2.hpp>

#include <cmath>
#include <string>
#include <vector>

#include "wdf/Engine.h"
#include "support/CircuitCases.h"

// Coverage for the shared `CircuitCases` fixtures.
//
// Why these exist: `rc_lowpass` is N=1, P=2, K=0 -- it has no nonlinear root, no
// Newton, and nothing worth calling a network, so it cannot support a decision
// about the compiler or the engine. Every fixture here must build, reach a DC
// operating point, and run a few thousand samples with every one converging.
// Two multi-device shapes are carried because they are opposites: the cascade
// has two roots that *can* be split (the coupling enters a zero-current grid, so
// the closed forms run in sequence), while the shared-cathode pair has two roots
// that cannot (the coupling enters a current-carrying cathode node), so it is the
// one that prices the joint multiport Newton.

namespace {
constexpr double kFs = 48000.0;
constexpr int kSamples = 4800;
}  // namespace

TEST_CASE("every fixture solves DC and runs every sample converged", "[circuits]") {
    for (const auto& tc : lwdf_test::circuitCases()) {
        CAPTURE(tc.name);

        const wdf::Circuit c = (*tc.build)();
        wdf::Engine e(c, kFs);

        std::vector<double> node, rootV;
        REQUIRE(e.solveDc(node, rootV));

        e.reset();

        std::vector<double> out;
        for (int n = 0; n < kSamples; ++n) {
            out = e.step(lwdf_test::sampleSources(c, tc, n));
            REQUIRE(e.lastConverged());
        }
    }
}

