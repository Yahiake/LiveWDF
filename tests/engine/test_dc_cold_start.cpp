#include <catch2.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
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

struct Pedal {
    wdf::LiveWDFDocument document;
    wdf::Circuit circuit;
    std::vector<double> sources;
    size_t input = 0;
    double voltsPerFullScale = 1.0;

    explicit Pedal(const char* path) {
        std::string error;
        REQUIRE(document.loadFromFile(path, error));
        circuit = document.toCircuit();
        for (const auto& source : circuit.src)
            sources.push_back(source.dc);
        const auto it = std::find_if(circuit.src.begin(), circuit.src.end(),
                                    [&](const auto& source) { return source.name == document.inputId(); });
        REQUIRE(it != circuit.src.end());
        input = static_cast<size_t>(it - circuit.src.begin());
        voltsPerFullScale = document.inputVoltsPerFullScale();
    }
};

/// White noise at half full scale from a fixed seed: every sample a different
/// voltage across the whole band, so the solve is pushed off its warm start each
/// time, and the same push on every run.
struct Noise {
    std::uint64_t state = 0x9e3779b97f4a7c15ull;
    double next() {
        state = state * 6364136223846793005ull + 1442695040888963407ull;
        return 2.0 * static_cast<double>(state >> 11) * (1.0 / 9007199254740992.0) - 1.0;
    }
};

void requireHoldsUnderNoise(Pedal& pedal, wdf::Engine& engine) {
    for (int n = 0; n < 64; ++n) {
        engine.step(pedal.sources);
        REQUIRE(engine.lastConverged());
    }
    Noise noise;
    for (int n = 0; n < 1024; ++n) {
        pedal.sources[pedal.input] = noise.next() * 0.5 * pedal.voltsPerFullScale;
        engine.step(pedal.sources);
        REQUIRE(engine.lastConverged());
    }
    REQUIRE(engine.stateRejectCount() == 0);
}

}

TEST_CASE("A class-AB output whose DC paths all run through roots finds a finite operating point",
          "[dc][classab]") {
    // The SD-1's output chip sees only diodes at DC. Without the stage's idle conductance in the
    // transfer its port came back at -1e20 ohm, the search ran away to 1e18 V, and the relative
    // op-amp acceptance passed the runaway as converged.
    Pedal pedal("schematics/pedals_fx/Boss SD-1 Super OverDrive.livewdf");
    wdf::Engine engine(pedal.circuit, kFs);
    for (int n = 0; n < 64; ++n) {
        const auto& nodes = engine.step(pedal.sources);
        REQUIRE(std::all_of(nodes.begin(), nodes.end(), [](double v) { return std::abs(v) < 100.0; }));
        REQUIRE(engine.lastConverged());
    }
}

TEST_CASE("The cold search on class-AB stages finds the operating point of a BBD pedal",
          "[dc][classab]") {
    // Each of these found no operating point from the open-circuit start, which left no recovery
    // state, so every eighth rejected sample ran the whole cold search again.
    const auto* path = GENERATE("schematics/pedals_fx/EHX Deluxe Memory Man.livewdf",
                                "schematics/pedals_fx/Boss DM-2 Analog Delay.livewdf",
                                "schematics/pedals_fx/Boss HM-2 Heavy Metal.livewdf");
    Pedal pedal(path);
    wdf::Engine engine(pedal.circuit, kFs);
    for (int n = 0; n < 64; ++n) {
        engine.step(pedal.sources);
        REQUIRE(engine.lastConverged());
    }
    REQUIRE(engine.stateRejectCount() == 0);
}

TEST_CASE("A class-AB pedal holds under noise", "[dc][classab][noise]") {
    // A saturated class-AB branch has no slope, so the joint Newton had nothing to follow on
    // that row and the sample was rejected: on the main branch each of these pedals rejected
    // samples at this level. With the output law unchanged, every sample now converges.
    const auto* path = GENERATE("schematics/pedals_fx/Ibanez TS_808.livewdf",
                                "schematics/pedals_fx/Nobels ODR-1 Natural Overdrive.livewdf",
                                "schematics/pedals_fx/Boss SD-1 Super OverDrive.livewdf");
    Pedal pedal(path);
    wdf::Engine engine(pedal.circuit, kFs);
    requireHoldsUnderNoise(pedal, engine);
}

TEST_CASE("Factory output-stage choices hold under noise", "[dc][classab][noise]") {
    // Accurate solves the output law named by each document. HM-2 explicitly uses linear
    // outputs; the others keep their class-AB cards. Every sample converges either way.
    const auto* path = GENERATE("schematics/pedals_fx/EHX Deluxe Memory Man.livewdf",
                                "schematics/pedals_fx/Boss DM-2 Analog Delay.livewdf",
                                "schematics/pedals_fx/Boss HM-2 Heavy Metal.livewdf",
                                "schematics/pedals_fx/Ibanez TS_808.livewdf");
    Pedal pedal(path);
    wdf::Engine engine(pedal.circuit, kFs);
    requireHoldsUnderNoise(pedal, engine);
}

TEST_CASE("HM-2 chooses its linear output stage explicitly", "[dc][classab]") {
    Pedal pedal("schematics/pedals_fx/Boss HM-2 Heavy Metal.livewdf");
    for (const auto& part : pedal.document.components) {
        if (part.type != "opamp")
            continue;
        REQUIRE(part.properties.at(wdf::kOpAmpOutputStageProperty) == wdf::kOpAmpLinearOutputStage);
    }
    REQUIRE_FALSE(pedal.circuit.hasClassABOutputs());
    wdf::Engine engine(pedal.circuit, kFs);
    for (int n = 0; n < 64; ++n) {
        engine.step(pedal.sources);
        REQUIRE(engine.lastConverged());
    }
    for (auto& part : pedal.document.components)
        if (part.type == "opamp")
            part.properties[wdf::kOpAmpOutputStageProperty] = wdf::kOpAmpClassABOutputStage;
    REQUIRE(pedal.document.toCircuit().hasClassABOutputs());
    wdf::LiveWDFDocument roundTrip;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::fromJson(pedal.document.toJson(), roundTrip, error));
    for (const auto& part : roundTrip.components)
        if (part.type == "opamp")
            REQUIRE(part.properties.at(wdf::kOpAmpOutputStageProperty) == wdf::kOpAmpClassABOutputStage);
}

TEST_CASE("A class-AB output that meets nothing but roots still loads", "[dc][classab]") {
    // The dbx 902's 4558 output meets two diodes and nothing else. The linear cards put
    // their output resistance into the passive network, which gives such a node its path;
    // the class-AB cards carry none, and the constructor refused the circuit as singular.
    Pedal pedal("schematics/studio/dynamics/dbx 902 De-Esser.livewdf");
    wdf::Engine engine(pedal.circuit, kFs);
    engine.step(pedal.sources);
    REQUIRE(engine.lastConverged());
}
