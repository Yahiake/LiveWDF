#include "../source/PluginProcessor.h"

#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace livewdf {

struct ClassABFallbackTestAccess {
    static void seedRejection(LiveWDFPluginProcessor& processor) {
        processor.classABHeld_.store(true, std::memory_order_relaxed);
        processor.classABRejected_.store(true, std::memory_order_relaxed);
    }

    static bool held(const LiveWDFPluginProcessor& processor) {
        return processor.classABHeld_.load(std::memory_order_relaxed);
    }

    static bool pending(const LiveWDFPluginProcessor& processor) {
        return processor.classABRejected_.load(std::memory_order_relaxed);
    }

    static bool build(LiveWDFPluginProcessor& processor, const wdf::LiveWDFDocument& doc,
                      std::unique_ptr<wdf::Engine>& left) {
        std::array<double, LiveWDFPluginProcessor::numPorts> portPositions{};
        std::array<std::string, LiveWDFPluginProcessor::numPorts> fixtureNames;
        std::unique_ptr<wdf::Engine> right;
        int input = -1, output = -1;
        double outputBias = 0.0;
        std::vector<double> sources;
        std::vector<LiveWDFPluginProcessor::AcSource> acSources;
        wdf::Circuit settled;
        std::optional<bool> previewPentodePairs;
        processor.buildEngineFromDoc(doc, 48000.0, portPositions, fixtureNames, left, right,
                                     input, output, outputBias, sources, acSources, settled,
                                     previewPentodePairs);
        return left && right && input >= 0 && output >= 0;
    }

    static bool hasClassAB(const std::unique_ptr<wdf::Engine>& engine) {
        for (int i = 0; i < engine->opAmpCount(); ++i)
            if (engine->opAmpModel(static_cast<size_t>(i)).hasClassABOutput())
                return true;
        return false;
    }
};

} // namespace livewdf

namespace {

void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

} // namespace

int main() {
    juce::ScopedJuceInitialiser_GUI initialise;
    try {
        wdf::LiveWDFDocument doc;
        std::string error;
        require(doc.loadFromFile("schematics/pedals_fx/Ibanez TS_808.livewdf", error),
                "TS-808 document did not load");
        require(doc.toCircuit().hasClassABOutputs(), "TS-808 fixture lost its class-AB card");

        livewdf::LiveWDFPluginProcessor processor(false);
        processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(0.f);
        std::unique_ptr<wdf::Engine> engine;

        // A rejection selects the linear law for this build. The linear build must not
        // remain armed for another class-AB fallback if a different device rejects.
        livewdf::ClassABFallbackTestAccess::seedRejection(processor);
        require(livewdf::ClassABFallbackTestAccess::build(processor, doc, engine),
                "fallback build failed");
        require(!livewdf::ClassABFallbackTestAccess::pending(processor),
                "fallback rejection was not consumed");
        require(!livewdf::ClassABFallbackTestAccess::hasClassAB(engine),
                "fallback did not select linear outputs");
        require(!livewdf::ClassABFallbackTestAccess::held(processor),
                "linear fallback remains armed for another fallback");

        // The next clean rebuild starts from the document again, not the temporary fallback.
        require(livewdf::ClassABFallbackTestAccess::build(processor, doc, engine),
                "clean rebuild failed");
        require(livewdf::ClassABFallbackTestAccess::held(processor),
                "clean rebuild did not re-arm the class-AB fallback");
        require(livewdf::ClassABFallbackTestAccess::hasClassAB(engine),
                "clean rebuild did not restore the document's class-AB law");

        // A later rejection follows the same cycle without carrying stale state forward.
        livewdf::ClassABFallbackTestAccess::seedRejection(processor);
        require(livewdf::ClassABFallbackTestAccess::build(processor, doc, engine),
                "second fallback build failed");
        require(!livewdf::ClassABFallbackTestAccess::held(processor),
                "second linear fallback remains armed");
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
