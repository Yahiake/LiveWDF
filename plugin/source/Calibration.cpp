#include "Calibration.h"

#include "FactorySchematics.h"
#include "format/Document.h"
#include "format/PortImpedance.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

namespace livewdf {

namespace {

// The JCM800 preamp on a loud sine, timed per 128-sample block on the machine the cost table
// was measured on (an idle P-core of a Core Ultra 7 155H).
constexpr double referenceUs = 162.0;
constexpr int blockSize = 128, blocks = 150;

// The slowest of five short runs, so the budgets hold when other work slows this computer down.
double microsPerBlock(const wdf::LiveWDFDocument& document) {
    const auto circuit = wdf::circuitWithPortImpedances(document);
    wdf::Engine engine(circuit, 48000.);
    const auto input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name);
    if (input == circuit.src.end())
        return 0.;
    auto sources = engine.dcValues();
    const auto at = static_cast<size_t>(input - circuit.src.begin());
    double slowest = 0.;
    // One warm-up run first, so the slowest counted run is not just cold caches.
    for (int run = -1; run < 5; ++run) {
        const auto begin = std::chrono::steady_clock::now();
        for (int sample = 0; sample < blockSize * blocks; ++sample) {
            sources[at] = document.inputVoltsPerFullScale() * .5 * std::sin(.05 * sample);
            engine.step(sources);
        }
        if (run >= 0)
            slowest = std::max(slowest, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count() / blocks);
    }
    return slowest;
}

} // namespace

juce::File Calibration::store() {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
        .getChildFile("LiveWDF").getChildFile("calibration.txt");
}

void Calibration::start(bool again) {
    if (running_.exchange(true))
        return;
    if (const auto saved = juce::StringArray::fromTokens(store().loadFileAsString(), false); !again && saved.size() == 2) {
        factor_.store(std::max(.1, saved[0].getDoubleValue()));
        threads_.store(std::max(1, saved[1].getIntValue()));
        running_.store(false);
        return;
    }
    std::thread([] {
        measure();
        running_.store(false);
    }).detach();
}

void Calibration::measure() {
    wdf::LiveWDFDocument full, preamp;
    std::string error;
    const auto file = FactorySchematics::folder().getChildFile("amps").getChildFile("Marshall JCM800 2203 - High Input.livewdf");
    if (!FactorySchematics::ensureInstalled().wasOk() || !full.loadFromFile(file.getFullPathName().toStdString(), error)
        || !full.makePreampDocument(preamp, error))
        return;
    const double alone = microsPerBlock(preamp);
    if (alone <= 0.)
        return;
    // Side by side every thread runs the same work; the ones that keep near the best speed are usable for stages.
    // Half the hardware threads, so two siblings of one core do not slow each other into the count.
    const int candidates = static_cast<int>(std::clamp(std::thread::hardware_concurrency() / 2, 1u, 16u));
    std::vector<double> together(static_cast<size_t>(candidates));
    std::vector<std::thread> workers;
    for (int i = 0; i < candidates; ++i)
        workers.emplace_back([&, i] { together[static_cast<size_t>(i)] = microsPerBlock(preamp); });
    for (auto& worker : workers)
        worker.join();
    // All cores loaded run slower than one alone, so the fast class is measured against the best of them.
    const double best = std::ranges::min(together);
    const auto usable = static_cast<int>(std::ranges::count_if(together, [&](double us) { return us <= 1.3 * best; }));
    factor_.store(alone / referenceUs);
    threads_.store(std::max(1, usable));
    store().create();
    store().replaceWithText(juce::String(factor()) + " " + juce::String(threads()));
}

} // namespace livewdf
