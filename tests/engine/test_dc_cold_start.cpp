#include <catch2.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "format/Document.h"
#include "wdf/Engine.h"

// The cold operating-point search on the class-AB output cards (JRC4558, RC4558,
// TL082, LM741). A class-AB stage carries no conductance of its own, and its steering
// law has no slope wherever the open-circuit start saturates an output. These pedals
// found no operating point from there, or a runaway one that passed as converged, and
// every sample then paid the search again.

namespace {

constexpr double kFs = 48000.0;

wdf::Circuit pedal(const char* path) {
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile(path, error));
    return document.toCircuit();
}

std::vector<double> sourcesOf(const wdf::Circuit& circuit) {
    std::vector<double> sources;
    for (const auto& source : circuit.src)
        sources.push_back(source.dc);
    return sources;
}

}

TEST_CASE("A class-AB output whose DC paths all run through roots finds a finite operating point",
          "[dc][classab]") {
    // The SD-1's output chip sees only diodes at DC. Without the stage's idle conductance in the
    // transfer its port came back at -1e20 ohm, the search ran away to 1e18 V, and the relative
    // op-amp acceptance passed the runaway as converged.
    const auto circuit = pedal("schematics/pedals_fx/Boss SD-1 Super OverDrive.livewdf");
    wdf::Engine engine(circuit, kFs);
    auto sources = sourcesOf(circuit);
    for (int n = 0; n < 16; ++n) {
        const auto& nodes = engine.step(sources);
        REQUIRE(std::all_of(nodes.begin(), nodes.end(), [](double v) { return std::abs(v) < 100.0; }));
    }
    REQUIRE(engine.stateRejectCount() == 0);
    REQUIRE(engine.lastConverged());
}

TEST_CASE("The cold search on class-AB stages finds the operating point of a BBD pedal",
          "[dc][classab]") {
    // Each of these found no operating point from the open-circuit start, which left no recovery
    // state, so every eighth rejected sample ran the whole cold search again.
    const auto* path = GENERATE("schematics/pedals_fx/EHX Deluxe Memory Man.livewdf",
                                "schematics/pedals_fx/Boss DM-2 Analog Delay.livewdf",
                                "schematics/pedals_fx/Boss HM-2 Heavy Metal.livewdf");
    const auto circuit = pedal(path);
    wdf::Engine engine(circuit, kFs);
    auto sources = sourcesOf(circuit);
    for (int n = 0; n < 64; ++n) {
        engine.step(sources);
        REQUIRE(engine.lastConverged());
    }
    REQUIRE(engine.stateRejectCount() == 0);
}
