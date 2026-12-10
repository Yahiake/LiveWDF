#include "Bench.h"

namespace {


// ==============================================================================
// Direct-engine audit (1x only)
//
// The question this answers is narrow and concrete: when the plugin is at 1x,
// does the real `processBlock` produce the same samples as the circuit stepped
// directly, as `tools` and the editor's session step it? The reference below is
// built the way `buildEngineFromDoc` builds the plugin's engine -- `toCircuit`,
// `Engine(fs)`, `solveDc`, `reset`, the same input-source lookup, the same
// output net -- and given the same pot positions and switch throws the plugin
// is actually using. Any difference is therefore the plugin's integration, not
// the engine's maths.
// ==============================================================================

constexpr int kAuditSamples = 98304;  // 2.048 s at 48 kHz; divisible by 16..1024.

struct AuditCase {
    const char* name;
    double freq;
    float peak;
};

struct Reference {
    std::unique_ptr<wdf::Engine> engine;
    int inIdx = -1;
    int outIdx = -1;
    std::vector<double> base;
    std::vector<wdf::LiveWDFDocument::SourceAc> acSources;
    double inputScale = 1.0;
    double fullScale = 1.0;
    std::string inputName;
};

/// Build the direct engine exactly as `buildEngineFromDoc` does, then apply the
/// live controls the processor says are in force. Returns false with `why` set
/// when the document does not build.
bool buildReference(const wdf::LiveWDFDocument& doc, double fs,
                    const std::map<std::string, double>& pots,
                    const std::map<std::string, bool>& switches,
                    Reference& ref, std::string& why) {
    wdf::Circuit c;
    try {
        c = wdf::circuitWithPortImpedances(doc);
    } catch (const std::exception& e) {
        why = e.what();
        return false;
    }

    ref.inIdx = -1;
    const std::string inputId = doc.inputId();
    if (!inputId.empty()) {
        for (size_t i = 0; i < c.src.size(); ++i) {
            if (c.src[i].name == inputId) {
                ref.inIdx = static_cast<int>(i);
                ref.inputName = c.src[i].name;
                break;
            }
        }
    }
    if (ref.inIdx == -1) {
        for (size_t i = 0; i < c.src.size(); ++i) {
            if (c.src[i].name == "Vin" || c.src[i].name == "in" || c.src[i].ac != 0.0) {
                ref.inIdx = static_cast<int>(i);
                ref.inputName = c.src[i].name;
                break;
            }
        }
    }
    if (ref.inIdx == -1 && !c.src.empty()) {
        ref.inIdx = 0;
        ref.inputName = c.src[0].name;
    }

    ref.base.resize(c.src.size());
    for (size_t i = 0; i < c.src.size(); ++i)
        ref.base[i] = c.src[i].dc;
    for (const auto& source : c.isrc)
        ref.base.push_back(source.dc);
    ref.acSources = doc.sourceAcSettings(c);
    ref.inputScale = doc.inputVoltsPerFullScale();
    ref.fullScale = doc.outputFullScaleVolts();

    try {
        ref.engine = std::make_unique<wdf::Engine>(c, fs);

        auto startupSources = ref.base;
        const bool hasAcSupply = doc.hasAcPowerSupply();
        const int warmup = hasAcSupply ? static_cast<int>(fs / 4.) : 64;
        for (int sample = -warmup; sample < 0; ++sample) {
            if (hasAcSupply) {
                for (size_t i = 0; i < ref.acSources.size(); ++i) {
                    const auto& source = ref.acSources[i];
                    startupSources[i] = wdf::sourceValueAt(ref.base[i], source.ac, source.freq, fs, sample);
                }
            }
            ref.engine->step(startupSources);
        }
    } catch (const std::exception& e) {
        why = e.what();
        return false;
    }

    ref.outIdx = ref.engine->nodeIndex(doc.outputNet());
    if (ref.outIdx < 0) {
        why = "output net not found: " + doc.outputNet();
        return false;
    }

    // Match the plug-in's single transfer rebuild at document load.
    std::vector<std::pair<int, double>> potUpdates, varResUpdates, resistorUpdates;
    for (const auto& [id, position] : pots) {
        if (const int pot = ref.engine->potIndexByName(id); pot >= 0)
            potUpdates.emplace_back(pot, position);
        else if (const int varRes = ref.engine->varResIndexByName(id); varRes >= 0)
            varResUpdates.emplace_back(varRes, position);
    }

    // The same SPDT throws: one label is one switch, both resistor branches.
    for (const auto& [id, throwB] : switches) {
        const int resA = ref.engine->resIndexByName(id + "_A");
        const int resB = ref.engine->resIndexByName(id + "_B");
        if (resA < 0 || resB < 0)
            continue;
        resistorUpdates.emplace_back(resA, throwB ? wdf::kSpdtOpenOhms : wdf::kSpdtClosedOhms);
        resistorUpdates.emplace_back(resB, throwB ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms);
    }
    if (!ref.engine->setParametersByIndex(potUpdates, varResUpdates, resistorUpdates)) {
        why = "reference control settings could not be applied";
        return false;
    }

    return true;
}

/// With Stereo circuits on, the mono sheet plays both lanes as one linked circuit: a hit on the left alone ducks the
/// right in Full, Preview, Lite and both oversamplers, and identical lanes play as the mono device does.
bool checkStereoLink(const juce::File& file) {
    constexpr int block = 128, n = 576 * block, hit = n / 3;
    const auto play = [&](const std::vector<std::pair<const char*, float>>& settings, bool stereo, bool burstRight) {
        livewdf::LiveWDFPluginProcessor unit;
        unit.setNonRealtime(true);
        for (const auto& [id, value] : settings) {
            auto* parameter = unit.getAPVTS().getParameter(id);
            parameter->setValueNotifyingHost(parameter->convertTo0to1(value));
        }
        unit.getAPVTS().getParameter("stereo")->setValueNotifyingHost(stereo ? 1.f : 0.f);
        unit.setPlayConfigDetails(2, 2, kSampleRate, block);
        unit.prepareToPlay(kSampleRate, block);
        std::array<std::vector<float>, 2> out;
        juce::AudioBuffer<float> buffer(2, block);
        juce::MidiBuffer midi;
        if (!unit.loadCircuitFromFile(file))
            return out;
        for (int at = 0; at < n; at += block) {
            for (int i = 0, k = at; i < block; ++i, ++k)
                for (int ch = 0; ch < 2; ++ch)
                    buffer.setSample(ch, i, static_cast<float>(std::pow(10., (ch == 0 || burstRight) && k >= hit && k < 2 * hit ? 0. : -1.5)
                                                              * std::sin(2. * kPi * 1000. * k / kSampleRate)));
            unit.processBlock(buffer, midi);
            for (int ch = 0; ch < 2; ++ch)
                out[static_cast<size_t>(ch)].insert(out[static_cast<size_t>(ch)].end(), buffer.getReadPointer(ch), buffer.getReadPointer(ch) + block);
        }
        return out;
    };
    const auto rmsDb = [](const std::vector<float>& x, int from) {
        double power = 1e-30;
        for (int i = from; i < from + 4800; ++i)
            power += x[static_cast<size_t>(i)] * x[static_cast<size_t>(i)];
        return 10. * std::log10(power / 4800);
    };
    const std::pair<const char*, std::vector<std::pair<const char*, float>>> modes[] = {
        {"Accurate", {{"solve_quality", 0.f}}},
        {"Preview Full", {{"lite_dynamics", 0.f}}},
        {"Preview Lite", {{"lite_dynamics", 2.f}}},
        {"Full, 2x polyphase", {{"lite_dynamics", 0.f}, {"oversampling", 1.f}}},
        {"Full, 2x half-band", {{"lite_dynamics", 0.f}, {"oversampling", 4.f}}},
    };
    bool linked = true;
    for (const auto& [name, settings] : modes) {
        auto all = settings;
        all.insert(all.end(), {{"accurate_export", 0.f}, {"export_4x", 0.f}});
        const auto leftHit = play(all, true, false), bothHit = play(all, true, true), mono = play(all, false, true);
        if (leftHit[1].size() != static_cast<size_t>(n) || mono[0].size() != static_cast<size_t>(n))
            return false;
        const int before = hit - 4800, during = 2 * hit - 4800;
        const double ducked = rmsDb(leftHit[1], before) - rmsDb(leftHit[1], during);
        const double quietDb = rmsDb(bothHit[0], before) - rmsDb(mono[0], before), hitDb = rmsDb(bothHit[0], during) - rmsDb(mono[0], during);
        float apart = 0.f;
        for (int i = 0; i < n; ++i)
            apart = std::max(apart, std::abs(bothHit[0][static_cast<size_t>(i)] - bothHit[1][static_cast<size_t>(i)]));
        const double monoDucked = 30. - (rmsDb(mono[0], during) - rmsDb(mono[0], before));
        std::printf("%s: mono hit ducks %.2f dB; left-only hit ducks right %.2f dB; L=R vs mono %+.2f dB quiet, %+.2f dB in the hit, lanes %.0f dBFS apart\n",
                    name, monoDucked, ducked, quietDb, hitDb, 20. * std::log10(apart + 1e-15));
        linked = linked && ducked > 1. && std::abs(quietDb) < 1. && std::abs(hitDb) < 1.;
    }
    return linked;
}

struct AuditStats {
    double maxDiff = 0.0;
    long long firstDiff = -1;
    double firstPlugin = 0.0;
    double firstRef = 0.0;
    double rmsDiff = 0.0;
    double pluginPeak = 0.0;
    double refPeak = 0.0;
    bool finite = true;
    long long convergedFailures = 0;
    long long blockFallbacks = 0;
    std::string error;
};

struct AuditInfo {
    bool filled = false;
    int sources = 0;
    int inIdx = -1;
    int outIdx = -1;
    double fullScale = 1.0;
    std::string inName;
    std::string outNet;
    int potGroups = 0;
    int switchGroups = 0;
    int potMismatches = 0;
    int switchMismatches = 0;
};

AuditStats runOne(const juce::File& file, int blockSize, const AuditCase& testCase,
                  std::vector<float>& pluginOut, AuditInfo* infoToFill, bool contend = false) {
    AuditStats st;
    pluginOut.assign(kAuditSamples, 0.0f);

    livewdf::LiveWDFPluginProcessor processor;
    processor.timedFallback_ = false;
    setOversampling(processor, 0);
    // The direct reference steps with the engine's Accurate tolerance.
    auto* quality = processor.getAPVTS().getParameter("solve_quality");
    quality->setValueNotifyingHost(quality->convertTo0to1(0.0f));
    auto* outputGain = processor.getAPVTS().getParameter("output_master");
    outputGain->setValueNotifyingHost(outputGain->convertTo0to1(0.0f));
    processor.prepareToPlay(kSampleRate, blockSize);
    if (!processor.loadCircuitFromFile(file)) {
        st.error = "load failed: " + processor.lastError();
        return st;
    }

    const auto pots = processor.getLivePotPositions();
    const auto switches = processor.getLiveSwitchStates();
    const auto& doc = processor.getCurrentDocument();

    Reference ref;
    std::string why;
    if (!buildReference(doc, kSampleRate, pots, switches, ref, why)) {
        st.error = "reference build failed: " + why;
        return st;
    }

    if (infoToFill != nullptr && !infoToFill->filled) {
        infoToFill->filled = true;
        infoToFill->sources = static_cast<int>(ref.base.size());
        infoToFill->inIdx = ref.inIdx;
        infoToFill->outIdx = ref.outIdx;
        infoToFill->fullScale = ref.fullScale;
        infoToFill->inName = ref.inputName;
        infoToFill->outNet = doc.outputNet();
        infoToFill->potGroups = static_cast<int>(processor.getPotGroups().size());
        infoToFill->switchGroups = static_cast<int>(processor.getSwitchGroups().size());

        for (const auto& comp : doc.components) {
            if (comp.type == "pot" || comp.type == "varres") {
                const auto it = pots.find(comp.id);
                if (it == pots.end())
                    continue;
                const auto posIt = comp.values.find("pos");
                const double docPos = posIt != comp.values.end() ? posIt->second : 0.5;
                if (std::abs(docPos - it->second) > 1.0e-9)
                    ++infoToFill->potMismatches;
            } else if (comp.type == "switch_res") {
                const auto it = switches.find(comp.id);
                if (it != switches.end() && it->second != wdf::switchResSelectsB(comp))
                    ++infoToFill->switchMismatches;
            }
        }
    }

    const float outputScale = 1.0f / static_cast<float>(ref.fullScale > 0.0 ? ref.fullScale : 1.0);
    const int numBlocks = kAuditSamples / blockSize;
    const double twoPi = juce::MathConstants<double>::twoPi;
    const double dPhase = twoPi * testCase.freq / kSampleRate;

    // Simulate the editor's 30 Hz timer, but at 1 kHz so the race is easy to
    // hit. These are exactly the calls `LiveWDFPluginEditor::timerCallback`
    // makes while audio is running.
    std::atomic<bool> stopPolling { false };
    std::thread poller;
    if (contend) {
        poller = std::thread([&processor, &stopPolling] {
            while (!stopPolling.load(std::memory_order_relaxed)) {
                (void) processor.getPotGroups();
                (void) processor.getSwitchGroups();
                (void) processor.getLivePotPositions();
                (void) processor.getLiveSwitchStates();
                (void) processor.getLiveProbeVoltages();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
    }

    juce::AudioBuffer<float> buffer(2, blockSize);
    juce::MidiBuffer midi;
    std::vector<float> blockIn(static_cast<size_t>(blockSize));
    std::vector<double> sv = ref.base;
    const auto& acSources = ref.acSources;

    double phase = 0.0;
    double sumSq = 0.0;
    long long compared = 0;

    for (int b = 0; b < numBlocks; ++b) {
        for (int i = 0; i < blockSize; ++i) {
            const float v = static_cast<float>(testCase.peak * std::sin(phase));
            blockIn[static_cast<size_t>(i)] = v;
            buffer.setSample(0, i, v);
            buffer.setSample(1, i, v);
            phase += dPhase;
            if (phase >= twoPi)
                phase -= twoPi;
        }

        processor.processBlock(buffer, midi);

        juce::ScopedNoDenormals noDenormals;
        for (int i = 0; i < blockSize; ++i) {
            const int n = b * blockSize + i;
            for (size_t source = 0; source < std::min(acSources.size(), sv.size()); ++source) {
                const auto& ac = acSources[source];
                if (ac.ac != 0.0 && ac.freq != 0.0)
                    sv[source] = wdf::sourceValueAt(ref.base[source], ac.ac, ac.freq, kSampleRate, n);
            }
            sv[static_cast<size_t>(ref.inIdx)] = ref.inputScale * blockIn[static_cast<size_t>(i)];

            const auto& nodes = ref.engine->step(sv);
            if (!ref.engine->lastConverged())
                ++st.convergedFailures;
            if (ref.engine->lastBlockFallback())
                ++st.blockFallbacks;

            const float refOut = static_cast<float>(nodes[static_cast<size_t>(ref.outIdx)]) * outputScale;
            const float plugOut = buffer.getSample(0, i);
            pluginOut[static_cast<size_t>(n)] = plugOut;

            if (!std::isfinite(plugOut) || !std::isfinite(refOut))
                st.finite = false;

            const double pa = static_cast<double>(plugOut);
            const double pr = static_cast<double>(refOut);
            const double d = std::abs(pa - pr);
            sumSq += d * d;
            ++compared;
            st.pluginPeak = std::max(st.pluginPeak, std::abs(pa));
            st.refPeak = std::max(st.refPeak, std::abs(pr));
            if (d > st.maxDiff)
                st.maxDiff = d;
            if (st.firstDiff < 0 && d > 1.0e-6) {
                st.firstDiff = n;
                st.firstPlugin = pa;
                st.firstRef = pr;
            }
        }
    }

    stopPolling.store(true, std::memory_order_relaxed);
    if (poller.joinable())
        poller.join();

    st.rmsDiff = compared > 0 ? std::sqrt(sumSq / static_cast<double>(compared)) : 0.0;
    return st;
}

// A 2:1 resistive divider has a known wet voltage for every incoming sample.
// Check both conversion directions at a partial mix so wrong dry units are audible.
bool checkPhysicalRouting() {
    wdf::LiveWDFDocument doc;
    constexpr double inputRef = .25, matchedRef = 2.;
    doc.components = {
        {"IN1", "in", {{"sig", "in"}}, {{"referenceMillivoltsRms", inputRef * doc.kReferenceMillivolts}}, {}, {}},
        {"R1", "res", {{"a", "in"}, {"b", "out"}}, {{"value", 1000.}}, {}, {}},
        {"R2", "res", {{"a", "out"}, {"b", "0"}}, {{"value", 1000.}}, {}, {}},
        {"OUT1", "out", {{"sig", "out"}}, {{"fullScaleVolts", matchedRef}}, {}, {}},
    };
    livewdf::LiveWDFPluginProcessor processor;
    auto set = [&](const char* id, float value) {
        auto* parameter = processor.getAPVTS().getParameter(id);
        parameter->setValueNotifyingHost(parameter->convertTo0to1(value));
    };
    set("solve_quality", 0);
    set("mix", 50);
    set("output_master", 0);
    constexpr int frames = 16;
    processor.prepareToPlay(kSampleRate, frames);
    if (!processor.loadCircuitDocument(doc))
        return false;
    juce::AudioBuffer<float> audio(2, frames);
    juce::MidiBuffer midi;
    for (bool receive : {false, true}) {
        set("chain_input", receive);
        set("match_output", receive);
        constexpr float sample = .125f;
        for (int ch = 0; ch < audio.getNumChannels(); ++ch)
            std::fill_n(audio.getWritePointer(ch), frames, sample);
        processor.processBlock(audio, midi);
        const double inputVolts = sample * (receive ? doc.kChainVoltsPerFullScale : inputRef);
        // The rig's amp always ends level matched.
        const bool matched = receive || livewdf::chain::rig;
        const double dry = inputVolts / (matched ? inputRef : doc.kChainVoltsPerFullScale);
        const double wet = .5 * inputVolts / (matched ? matchedRef : doc.kChainVoltsPerFullScale);
        if (!(std::abs(audio.getSample(0, frames - 1) - .5 * (dry + wet)) < 1e-6))
            return false;
    }
    return true;
}

// Every factory rig and device loads with its Lites on a worker thread whose stack is 512 KB, the macOS default.
bool checkRigsLoadOnPhoneStack(const juce::File& folder) {
    livewdf::LiveWDFPluginProcessor processor;
    processor.getAPVTS().getParameter("compiled_preview")->setValueNotifyingHost(1.f);
    processor.prepareToPlay(48000.0, 192);
    struct Loader final : juce::Thread {
        explicit Loader(std::function<bool()> job) : juce::Thread("Rig load", 512 << 10), load(std::move(job)) {}
        void run() override { loaded = load(); }
        std::function<bool()> load;
        bool loaded = false;
    };
    auto files = folder.findChildFiles(juce::File::findFiles, false, "*.rig");
    bool all = !files.isEmpty();
    for (const auto* devices : {"amps", "pedals_fx"})
        files.addArray(folder.getSiblingFile(devices).findChildFiles(juce::File::findFiles, false, "*.livewdf"));
    for (const auto& file : files)
        if (Loader loader(file.hasFileExtension("rig") ? processor.rigPresetLoad(file) : [&processor, file] { return processor.loadCircuitFromFile(file); });
            !loader.startThread() || !loader.waitForThreadToExit(-1) || !loader.loaded) {
            std::printf("cannot load %s\n", file.getFileName().toRawUTF8());
            all = false;
        }
    return all;
}

// A divider biased by a second source exposes the physical drive at its scope while
// its wet output should stay constant through the entire matched pad transition.
bool checkPreviewPad(const juce::File& factoryPreset) {
    wdf::LiveWDFDocument doc;
    doc.previewPadDb = 12.;
    doc.components = {
        {"IN1", "in", {{"sig", "in"}}, {{"referenceMillivoltsRms", doc.kReferenceMillivolts}}, {}, {}},
        {"REF", "src", {{"pos", "ref"}, {"neg", "0"}}, {{"dc", .5}}, {}, {}},
        {"R1", "res", {{"a", "in"}, {"b", "out"}}, {{"value", 1000.}}, {}, {}},
        {"R2", "res", {{"a", "out"}, {"b", "ref"}}, {{"value", 1000.}}, {}, {}},
        {"OUT1", "out", {{"sig", "out"}}, {{"fullScaleVolts", 2.}}, {}, {}},
        {"P", "scope", {{"probe", "out"}}, {}, {}, {}},
    };
    constexpr int frames = 128;
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, frames);
    if (!processor.loadCircuitDocument(doc)) return false;
    auto& state = processor.getAPVTS();
    const auto set = [&](const char* id, float value) {
        auto* param = state.getParameter(id);
        param->setValueNotifyingHost(param->convertTo0to1(value));
    };
    set("compiled_preview", 1);
    set("stereo", 1);
    set("mix", 50);
    set("output_master", 0);
    set("export_4x", 0);
    juce::AudioBuffer<float> block(2, frames);
    juce::MidiBuffer midi;
    const auto render = [&]() {
        for (int ch = 0; ch < 2; ++ch)
            std::fill_n(block.getWritePointer(ch), frames, .25f * (ch + 1));
        processor.processBlock(block, midi);
        for (int ch = 0; ch < 2; ++ch) {
            const double input = .25 * (ch + 1);
            const double expected = .5 * input + .5 * (.25 + .5 * input) / 2.;
            for (int i = 0; i < frames; ++i)
                if (std::abs(block.getSample(ch, i) - expected) > 1.e-6) return false;
        }
        return true;
    };
    const auto probe = [&] { return processor.getLiveProbeVoltages().at("out"); };
    if (!render() || std::abs(probe() - .375) > 1.e-6) return false;
    set("preview_pad", 1);
    const double padded = .25 + .125 * std::pow(10., -.6);
    if (!render() || !(probe() < .375 && probe() > padded)) return false;
    for (int i = 0; i < 6; ++i) if (!render()) return false;
    if (std::abs(probe() - padded) > 1.e-6) return false;
    processor.setNonRealtime(true);
    if (!render() || std::abs(probe() - .375) > 1.e-6) return false;
    set("accurate_export", 0);
    if (!render() || std::abs(probe() - padded) > 1.e-6) return false;
    doc.previewPadDb = 0.;
    auto* pad = state.getParameter("preview_pad");
    if (!processor.loadCircuitDocument(doc) || pad->getValue() != 0.f ||
        !render() || std::abs(probe() - .375) > 1.e-6) return false;

    // Restore the player's choice on an actual wired factory document, including
    // when an older session is recalled into an instance that previously used a pad.
    if (!processor.loadCircuitFromFile(factoryPreset)) return false;
    set("preview_pad", 1);
    juce::MemoryBlock saved;
    processor.getStateInformation(saved);
    if (!processor.loadCircuitDocument(doc) || pad->getValue() != 0.f) return false;
    processor.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    if (pad->getValue() != 1.f || processor.getDocumentSnapshot().previewPadDb <= 0.) return false;
    auto xml = juce::AudioProcessor::getXmlFromBinary(saved.getData(), static_cast<int>(saved.getSize()));
    auto old = juce::ValueTree::fromXml(*xml);
    old.removeChild(old.getChildWithProperty("id", "preview_pad"), nullptr);
    juce::AudioProcessor::copyXmlToBinary(*old.createXml(), saved);
    processor.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    return pad->getValue() == 0.f;
}

bool checkExternalImpedanceDefaults() {
    wdf::LiveWDFDocument doc;
    doc.components = {
        {"IN1", "in", {{"sig", "in"}}, {{"referenceMillivoltsRms", doc.kReferenceMillivolts},
            {"externalMinOhms", 100.}, {"externalMaxOhms", 100000.}, {"externalDefaultOhms", 5900.}}, {}, {0, 0}},
        {"R1", "res", {{"a", "in"}, {"b", "out"}}, {{"value", 1000.}}, {}, {6, 2}},
        {"R2", "res", {{"a", "out"}, {"b", "0"}}, {{"value", 1000.}}, {}, {6, 8}},
        {"OUT1", "out", {{"sig", "out"}}, {{"fullScaleVolts", 1.}, {"externalMinOhms", 100.},
            {"externalMaxOhms", 100000.}, {"externalDefaultOhms", 1500.}}, {}, {14, 4}},
        {"GND", "gnd", {{"sig", "0"}}, {}, {}, {6, 14}},
    };
    doc.wires = {{"", {{2, 0}, {6, 0}}}, {"", {{6, 4}, {6, 6}}},
                 {"", {{6, 4}, {12, 4}}}, {"", {{6, 10}, {6, 12}}}};
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, 16);
    auto& parameters = processor.getAPVTS();
    auto* outputGain = parameters.getParameter("output_master");
    outputGain->setValueNotifyingHost(outputGain->convertTo0to1(0.0f));
    const auto output = [&] {
        juce::AudioBuffer<float> block(2, 16);
        juce::MidiBuffer midi;
        for (int ch = 0; ch < 2; ++ch) std::fill_n(block.getWritePointer(ch), 16, .125f);
        processor.processBlock(block, midi);
        return block.getSample(0, 15) / .125;
    };
    if (!processor.loadCircuitDocument(doc)) return false;
    // The native 1k shunt in parallel with 1.5k gives 600 ohms.
    const auto checkGain = [&](const char* stage, double expected) {
        const double measured = output();
        if (std::abs(measured - expected) <= 1.e-6) return true;
        std::fprintf(stderr, "%s gain %.8f, expected %.8f\n", stage, measured, expected);
        return false;
    };
    if (!checkGain("Factory external impedances", 600. / (5900. + 1000. + 600.))) return false;
    parameters.getParameter("source_impedance")->setValueNotifyingHost(0.f);
    parameters.getParameter("load_impedance")->setValueNotifyingHost(.6f);
    juce::MemoryBlock saved;
    processor.getStateInformation(saved);
    if (!processor.loadCircuitDocument(doc)) return false;
    processor.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    const double position = parameters.getRawParameterValue("load_impedance")->load();
    const double load = wdf::portImpedanceRange(doc, false)->ohmsAt(position);
    const double parallel = 1000. * load / (1000. + load);
    if (*parameters.getRawParameterValue("source_impedance") != 0.f || std::abs(position - .6) > 1.e-6 ||
        !checkGain("Restored impedances", parallel / (1000. + parallel))) return false;
    // A named resistor is already present in the drawing and stays at its marked value.
    doc.components.front().properties["externalResistor"] = "R1";
    doc.components[3].properties["externalResistor"] = "R2";
    if (!processor.loadCircuitDocument(doc) || !checkGain("Original named resistors", .5)) return false;
    const auto source = *wdf::portImpedanceRange(doc, true);
    auto* knob = parameters.getParameter("source_impedance");
    if (!source.atDefault(knob->getValue())) return false;
    parameters.getParameter("export_4x")->setValueNotifyingHost(0.f);
    processor.setNonRealtime(true);
    for (const double position : {.6, source.defaultPosition, .2, 0.}) {
        knob->setValueNotifyingHost(static_cast<float>(position));
        for (int i = 0; i < 64; ++i) output();
        const double resistance = position > 0. ? source.ohmsAt(knob->getValue()) : source.wiredOhms;
        if (!checkGain("Automated named resistor", 1000. / (resistance + 1000.))) return false;
    }
    return true;
}


int runAudit(const juce::File& file) {
    if (!checkPhysicalRouting()) {
        std::fprintf(stderr, "Physical voltage routing failed at 50%% wet/dry\n");
        return 1;
    }
    const AuditCase cases[] = {
        { "sine 440 Hz, peak 0.001", 440.0, 0.001f },
        { "sine 440 Hz, peak 0.02", 440.0, 0.02f },
        { "sine 440 Hz, peak 0.25", 440.0, 0.25f },
        { "sine 1 kHz, peak 0.90", 1000.0, 0.90f },
    };
    const int kNumCases = static_cast<int>(sizeof(cases) / sizeof(cases[0]));
    const int blockSizes[] = { 16, 32, 64, 128, 256, 512, 1024 };
    constexpr int kNumSizes = static_cast<int>(sizeof(blockSizes) / sizeof(blockSizes[0]));

    std::printf("LiveWDF plugin audit  1x  fs=%.0f Hz  circuit=%s\n", kSampleRate,
                file.getFileName().toRawUTF8());
    std::printf("  reference: doc.toCircuit -> Engine(fs) -> solveDc -> reset -> same in/out lookup\n");

    AuditInfo info;
    std::vector<float> outs[4][kNumSizes];
    bool allOk = true;

    for (int ci = 0; ci < kNumCases; ++ci) {
        const AuditCase& testCase = cases[ci];
        std::printf("\n  case: %s\n", testCase.name);
        std::printf("  block   p_peak     r_peak     max|d|       first>1e-6   rmsd         verdict\n");
        std::printf("  ------------------------------------------------------------------------------\n");

        long long lastConv = 0;
        long long lastFall = 0;
        for (int bi = 0; bi < kNumSizes; ++bi) {
            const int bs = blockSizes[bi];
            AuditStats st = runOne(file, bs, testCase, outs[ci][bi], (ci == 0 && bi == 0) ? &info : nullptr);
            if (!st.error.empty()) {
                std::printf("  %5d   ERROR: %s\n", bs, st.error.c_str());
                allOk = false;
                continue;
            }
            lastConv = st.convergedFailures;
            lastFall = st.blockFallbacks;

            const bool exact = st.maxDiff == 0.0;
            const bool pass = st.finite && st.maxDiff <= 1.0e-6;
            allOk = allOk && pass;

            std::printf("  %5d   %.9f  %.9f  %.3e   %11lld   %.3e   %s\n",
                        bs, st.pluginPeak, st.refPeak, st.maxDiff, st.firstDiff, st.rmsDiff,
                        exact ? "PASS (bit-exact)" : (pass ? "PASS" : "FAIL"));

            if (!pass && st.firstDiff >= 0) {
                const double n = static_cast<double>(st.firstDiff) / kSampleRate;
                std::printf("          first divergence n=%lld (%.6f s): plugin=%.9g ref=%.9g ratio=%.9g\n",
                            st.firstDiff, n, st.firstPlugin, st.firstRef,
                            st.firstRef != 0.0 ? st.firstPlugin / st.firstRef : 0.0);
            }
            if (st.convergedFailures != 0 || st.blockFallbacks != 0) {
                std::printf("          reference solver: convergedFailures=%lld blockFallbacks=%lld\n",
                            st.convergedFailures, st.blockFallbacks);
            }
        }

        std::printf("  solver: convergedFailures=%lld blockFallbacks=%lld\n", lastConv, lastFall);

        // Waveform snapshot from block size 16: DC mean, AC rms, zero crossings.
        {
            const auto& w = outs[ci][0];
            double mean = 0.0;
            for (const float f : w)
                mean += static_cast<double>(f);
            mean /= static_cast<double>(w.size());
            double ac = 0.0;
            int zc = 0;
            for (size_t n = 0; n < w.size(); ++n) {
                const double v = static_cast<double>(w[n]) - mean;
                ac += v * v;
                if (n > 0) {
                    const double p = static_cast<double>(w[n - 1]) - mean;
                    if ((p < 0.0) != (v < 0.0))
                        ++zc;
                }
            }
            ac = std::sqrt(ac / static_cast<double>(w.size()));
            std::printf("  waveform: mean=%.6g acRms=%.6g zeroCross=%d (~%.1f Hz)\n", mean, ac, zc,
                        zc * 0.5 * kSampleRate / static_cast<double>(w.size()));
        }

        // Block-size invariance: same input, fresh state, same sample indices.
        std::printf("  invariance vs block 16:");
        bool anyBad = false;
        for (int bi = 1; bi < kNumSizes; ++bi) {
            double worst = 0.0;
            long long first = -1;
            for (int n = 0; n < kAuditSamples; ++n) {
                const double d = std::abs(static_cast<double>(outs[ci][bi][static_cast<size_t>(n)]) -
                                          static_cast<double>(outs[ci][0][static_cast<size_t>(n)]));
                if (d > worst)
                    worst = d;
                if (first < 0 && d > 1.0e-6)
                    first = n;
            }
            if (worst > 1.0e-6)
                anyBad = true;
            std::printf(" %d:%.1e/", blockSizes[bi], worst);
            if (first >= 0)
                std::printf("%lld ", first);
        }
        std::printf("%s\n", anyBad ? "FAIL" : "PASS");
        allOk = allOk && !anyBad;
    }

    // The editor timer polls pots/switches/probes while audio is running. If
    // those polls take the same lock the audio thread holds for a block, the
    // audio thread's try_lock fails and the block is replaced by dry input.
    // This is the plugin-only failure the engine path cannot have.
    {
        std::printf("\n  contention check: editor polling at 1 kHz, block 128, case 0\n");
        std::vector<float> contended;
        AuditStats st = runOne(file, 128, cases[0], contended, nullptr, true);
        if (!st.error.empty()) {
            std::printf("    ERROR: %s\n", st.error.c_str());
            allOk = false;
        } else {
            const bool pass = st.finite && st.maxDiff <= 1.0e-6;
            allOk = allOk && pass;
            std::printf("    max|d|=%.3e  first>1e-6=%lld  rmsd=%.3e  %s\n", st.maxDiff,
                        st.firstDiff, st.rmsDiff, pass ? "PASS" : "FAIL (dropped blocks)");
            if (!pass && st.firstDiff >= 0) {
                std::printf("    first divergence n=%lld: plugin=%.9g ref=%.9g\n", st.firstDiff,
                            st.firstPlugin, st.firstRef);
            }
        }
    }

    if (info.filled) {
        std::printf("\n  reference detail\n");
        std::printf("    sources=%d  input='%s' (idx %d)  output='%s' (idx %d)  fullScale=%g V\n",
                    info.sources, info.inName.c_str(), info.inIdx, info.outNet.c_str(), info.outIdx,
                    info.fullScale);
        std::printf("    pot groups=%d (document mismatches=%d)  switch groups=%d (document mismatches=%d)\n",
                    info.potGroups, info.potMismatches, info.switchGroups, info.switchMismatches);
    }

    std::printf("\n  RESULT: %s\n", allOk ? "PASS" : "FAIL");
    return allOk ? 0 : 1;
}

}  // namespace

namespace livewdf {

// Each factory amp's Preamp position into its own Power amp position plays as loud as the amp in Both, so a cut
// calibration that went stale when its tap or circuit changed fails here.
bool checkAmpCuts(const juce::File& amps, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(2, 750 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    clip.copyFrom(1, 0, clip, 0, 0, clip.getNumSamples());
    using Section = LiveWDFPluginProcessor::AmpSection;
    bool ok = true;
    for (const auto& amp : amps.findChildFiles(juce::File::findFiles, false, "*.livewdf")) {
        const auto play = [&](Section section, juce::AudioBuffer<float> audio) {
            LiveWDFPluginProcessor processor(false);
            prepareCalibrationProcessor(processor, false, false, static_cast<float>(section), false, 128);
            if (!processor.loadCircuitFromFile(amp) || processor.getCurrentDocument().preampTap() == nullptr)
                return juce::AudioBuffer<float>();
            setCalibrationLevels(processor, false, false);
            juce::MidiBuffer midi;
            for (int at = 0; at < audio.getNumSamples(); at += 128) {
                juce::AudioBuffer<float> block(audio.getArrayOfWritePointers(), 2, at, 128);
                processor.processBlock(block, midi);
            }
            return audio;
        };
        const auto both = play(Section::both, clip);
        if (both.getNumSamples() == 0)
            continue;
        const auto chain = play(Section::powerAmp, play(Section::preamp, clip));
        const double db = chain.getNumSamples() == 0 ? 99. : juce::Decibels::gainToDecibels(chain.getRMSLevel(0, 0, chain.getNumSamples()))
            - juce::Decibels::gainToDecibels(both.getRMSLevel(0, 0, both.getNumSamples()));
        std::printf("%-40s Preamp into Power amp %+.2f dB against Both\n", amp.getFileNameWithoutExtension().toRawUTF8(), db);
        ok &= std::abs(db) <= .5;
    }
    return ok;
}

bool checkPowerAmp(const juce::File& file) {
    LiveWDFPluginProcessor processor;
    if (processor.getCurrentDocument().name != "Marshall JCM800 2203")
        return false;
    // The Lite switches act in Preview only.
    processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
    processor.getAPVTS().getParameter("compiled_preview")->setValueNotifyingHost(1.f);
    processor.getAPVTS().getParameter("lite_preamp")->setValueNotifyingHost(1.f);
    processor.getAPVTS().getParameter("lite_power_amp")->setValueNotifyingHost(1.f);
    processor.setPlayConfigDetails(2, 2, kSampleRate, 128);
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(file)) {
        std::fprintf(stderr, "%s\n", processor.lastError().c_str());
        return false;
    }
    const auto& doc = processor.getCurrentDocument();
    const auto* tap = doc.preampTap();
    if (tap == nullptr)
        return false;
    wdf::LiveWDFDocument preamp;
    wdf::LiveWDFDocument powerAmpDoc;
    std::string error;
    if (!doc.makePreampDocument(preamp, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return false;
    }
    if (!doc.makePowerAmpDocument(powerAmpDoc, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return false;
    }
    const auto activeDevices = [](const wdf::Circuit& circuit) {
        return std::array{circuit.tri.size(), circuit.pent.size(), circuit.bjt.size(), circuit.opamp.size()};
    };
    const auto fullDevices = activeDevices(doc.toCircuit());
    const auto preampDevices = activeDevices(preamp.toCircuit());
    const auto powerAmpDevices = activeDevices(powerAmpDoc.toCircuit());
    const auto devicesMatch = [](const auto& actual, const auto& expected) {
        return actual[0] == expected[0] && actual[2] == expected[2] && actual[3] == expected[3] &&
               (actual[1] == expected[1] || (expected[1] % 2 == 0 && actual[1] == expected[1] / 2));
    };

    const auto checkMode = [&](LiveWDFPluginProcessor::AmpSection section, bool profiled = false) {
        const auto& expected = profiled ? preamp
            : section == LiveWDFPluginProcessor::AmpSection::both ? doc
            : section == LiveWDFPluginProcessor::AmpSection::preamp ? preamp : powerAmpDoc;
        const auto expectedDevices = profiled ? preampDevices
            : section == LiveWDFPluginProcessor::AmpSection::both ? fullDevices
            : section == LiveWDFPluginProcessor::AmpSection::preamp ? preampDevices : powerAmpDevices;
        const auto& circuit = processor.settledControlCircuit_;
        if (devicesMatch(activeDevices(circuit), expectedDevices) &&
            processor.outNodeIndex_ >= 0 &&
            processor.leftEngine_->nodeIndex(expected.outputNet()) == processor.outNodeIndex_ &&
            processor.getCircuitOutputFullScaleVolts() == (profiled ? doc : expected).outputFullScaleVolts() &&
            processor.inputVoltsPerFullScale_.load() == expected.inputVoltsPerFullScale())
            return true;
        std::fprintf(stderr, "Unexpected topology or level in amp section %d\n", static_cast<int>(section));
        return false;
    };
    const bool hasProfile = !doc.powerAmpProfile.empty();
    if (!checkMode(LiveWDFPluginProcessor::AmpSection::both, hasProfile)
        || processor.powerAmpProfileActive_ != hasProfile)
        return false;
    if (std::ranges::any_of(preamp.components, [](const auto& part) { return part.values.contains("voltsPerPower"); })) {
        juce::AudioBuffer<float> loud(2, 128);
        juce::MidiBuffer midi;
        for (int block = 0; block < 200; ++block) {
            for (int i = 0; i < 128; ++i)
                loud.setSample(0, i, .5f * std::sin(.05f * static_cast<float>(block * 128 + i)));
            loud.copyFrom(1, 0, loud, 0, 0, 128);
            processor.processBlock(loud, midi);
        }
        if (processor.railFollow_.size() != 1 || !(processor.railFollow_[0].volts < processor.railFollow_[0].rest - 1.)) {
            std::fprintf(stderr, "The preamp cut's rail does not sag with the power profile\n");
            return false;
        }
    }
    const auto sections = doc.sections();
    if (const auto preampSection = std::ranges::find_if(sections, [](const auto& s) { return s.type == "preamp" && !s.detected; });
        preampSection != sections.end() && !preampSection->switches.empty()) {
        const auto switches = processor.getSwitchGroups();
        const int index = static_cast<int>(std::ranges::find(switches, preampSection->switches.front(), &wdf::LiveControlGroup::name) - switches.begin());
        const int drawn = processor.getSwitchGroupPosition(index);
        const auto other = [](int position) { return position == 0 ? 1 : 0; };
        const bool variant = std::ranges::any_of(doc.profileSections, [&](const wdf::ProfileSection& section) {
            const auto fitted = section.when.find(preampSection->switches.front());
            return section.type == "preamp" && fitted != section.when.end() && fitted->second == other(drawn);
        });
        const auto preampLiteAt = [&](int position) {
            processor.setSwitchGroupPosition(index, position);
            processor.applyPendingCircuitOptions();
            return processor.preampLight_;
        };
        if (!processor.preampLight_ || preampLiteAt(other(drawn)) != variant || !preampLiteAt(drawn)) {
            std::fprintf(stderr, "The preamp Lite plays off the throws it was fitted at\n");
            return false;
        }
        // The drawn model as a placeholder variant fitted "at" one, then two moved switches, the parts they gate included.
        const auto drawnPreamp = std::ranges::find(doc.profileSections, "preamp", &wdf::ProfileSection::type);
        const auto& names = preampSection->switches;
        for (size_t count = 1; !variant && drawnPreamp != doc.profileSections.end() && count <= std::min<size_t>(2, names.size()); ++count) {
            LiveWDFPluginProcessor fresh;
            fresh.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
            fresh.getAPVTS().getParameter("compiled_preview")->setValueNotifyingHost(1.f);
            fresh.getAPVTS().getParameter("lite_preamp")->setValueNotifyingHost(1.f);
            fresh.getAPVTS().getParameter("lite_power_amp")->setValueNotifyingHost(1.f);
            fresh.setPlayConfigDetails(2, 2, kSampleRate, 128);
            fresh.prepareToPlay(kSampleRate, 128);
            auto placeholder = *drawnPreamp;
            std::vector<int> at;
            for (size_t i = 0; i < count; ++i) {
                at.push_back(static_cast<int>(std::ranges::find(switches, names[i], &wdf::LiveControlGroup::name) - switches.begin()));
                placeholder.when[names[i]] = other(processor.getSwitchGroupPosition(at.back()));
            }
            auto withVariant = doc;
            withVariant.profileSections.push_back(placeholder);
            const auto variantPlaysAt = [&](bool moved) {
                for (size_t i = 0; i < count; ++i)
                    fresh.setSwitchGroupPosition(at[i], moved ? placeholder.when[names[i]] : other(placeholder.when[names[i]]));
                fresh.applyPendingCircuitOptions();
                const auto played = fresh.getCurrentDocument().sections();
                return fresh.preampLight_ && !std::ranges::find(played, "preamp", &wdf::ProfileSection::type)->when.empty();
            };
            if (!fresh.loadCircuitDocument(withVariant) || !variantPlaysAt(true) || variantPlaysAt(false)) {
                std::fprintf(stderr, "A variant fitted at %zu moved switches is not the one played exactly there\n", count);
                return false;
            }
        }
    }

    auto& parameters = processor.getAPVTS();
    auto* powerAmp = parameters.getParameter("power_amp");
    auto* powerAmpProfile = parameters.getParameter("lite_power_amp");
    const bool preampLite = processor.preampLight_;
    powerAmpProfile->setValueNotifyingHost(0.f);
    processor.timerCallback();
    if (processor.preampLight_ != preampLite || processor.loopSplit_ != preampLite
        || (preampLite && processor.slots_[chain::ampSlot]->powerAmpProfileActive_)) {
        std::fprintf(stderr, "The chosen preamp Lite does not play before the exact power amp\n");
        return false;
    }
    parameters.getParameter("lite_preamp")->setValueNotifyingHost(0.f);
    processor.applyPendingCircuitOptions();
    if (!checkMode(LiveWDFPluginProcessor::AmpSection::both) || processor.powerAmpProfileActive_)
        return false;
    auto* volume = parameters.getParameter("pot_0");
    volume->setValueNotifyingHost(.42f);
    const float savedVolume = volume->getValue();
    const auto select = [&](LiveWDFPluginProcessor::AmpSection section) {
        powerAmp->setValueNotifyingHost(powerAmp->convertTo0to1(static_cast<float>(section)));
        processor.applyPendingCircuitOptions();
    };
    select(LiveWDFPluginProcessor::AmpSection::preamp);
    if (!checkMode(LiveWDFPluginProcessor::AmpSection::preamp) ||
        processor.getCurrentCircuitFile() != file || volume->getValue() != savedVolume)
        return false;

    juce::MemoryBlock preampState;
    processor.getStateInformation(preampState);
    select(LiveWDFPluginProcessor::AmpSection::powerAmp);
    if (!checkMode(LiveWDFPluginProcessor::AmpSection::powerAmp))
        return false;
    select(LiveWDFPluginProcessor::AmpSection::both);
    if (!checkMode(LiveWDFPluginProcessor::AmpSection::both))
        return false;

    processor.setStateInformation(preampState.getData(), static_cast<int>(preampState.getSize()));
    if (!checkMode(LiveWDFPluginProcessor::AmpSection::preamp) || powerAmp->getValue() != 0.f ||
        volume->getValue() != savedVolume)
        return false;

    juce::MemoryBlock state;
    processor.getStateInformation(state);
    auto legacy = processor.getXmlFromBinary(state.getData(), static_cast<int>(state.getSize()));
    legacy->removeAttribute("power_amp_selector");
    for (auto* child : legacy->getChildIterator())
        if (child->getStringAttribute("id") == "power_amp")
            child->setAttribute("value", 1.0);
        else if (child->getStringAttribute("id") == "compiled_preview")
            child->setAttribute("value", 0.0); // Accurate: the dropped switches come back Auto, which plays the Lite in Preview.
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        legacy->removeChildElement(legacy->getChildByAttribute("id", id), true);
    auto* profile = legacy->createNewChildElement("PARAM");
    profile->setAttribute("id", "power_amp_profile");
    profile->setAttribute("value", 0.0);
    processor.copyXmlToBinary(*legacy, state);
    processor.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
    return checkMode(LiveWDFPluginProcessor::AmpSection::both) && powerAmp->getValue() == 1.f
        && parameters.getParameter("lite_eqs")->getValue() == .5f;
}

bool checkLivePreviewCapture(const juce::File& file) {
    LiveWDFPluginProcessor processor;
    const auto set = [&](const char* id, float value) {
        processor.getAPVTS().getParameter(id)->setValueNotifyingHost(value);
    };
    set("solve_quality", 0.f);
    set("compiled_preview", 0.f);
    processor.setPlayConfigDetails(2, 2, 48000, 128);
    processor.prepareToPlay(48000, 128);
    if (!processor.loadCircuitFromFile(file))
        return false;
    set("solve_quality", 1.f);
    set("compiled_preview", 1.f);

    // A running Preview job owns the preparation slot. Polling the separate
    // affine solver here would take the mutex and could make the audio block dry.
    {
        std::promise<LiveWDFPluginProcessor::SettledTransfer> busy;
        processor.settledTransferJob_ = busy.get_future();
        processor.timerCallback();
        processor.settledTransferJob_ = {};
        if (processor.observedAffineKey_) return false;
    }
    // An active stream captures settings at the next audio block. Even if the
    // mutex happens to be free at this instant, the timer must leave it alone.
    processor.audioTransferRevision_.store(processor.leftEngine_->linearRebuilds());
    processor.timerCallback();
    if (processor.captureState_.load() != LiveWDFPluginProcessor::CaptureState::requested)
        return false;

    // Reproduce a saturated callback that owns the engine for every timer tick.
    // The worker may take any number of blocks to finish its numerical screen.
    std::barrier blockBoundary(2);
    bool stop = false, installed = false;
    std::thread audio([&] {
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        for (;;) {
            {
                const std::lock_guard hold(processor.engineMutex_);
                blockBoundary.arrive_and_wait();
                blockBoundary.arrive_and_wait();
            }
            if (stop) break;
            block.clear();
            processor.processBlock(block, midi);
            installed = processor.previewPrepared_;
            blockBoundary.arrive_and_wait();
        }
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    for (;;) {
        blockBoundary.arrive_and_wait();
        stop = installed || std::chrono::steady_clock::now() >= deadline;
        if (!stop) processor.timerCallback();
        blockBoundary.arrive_and_wait();
        if (stop) break;
        blockBoundary.arrive_and_wait();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    audio.join();
    std::printf("Compiled Preview under continuous engine contention: %s\n", installed ? "PASS" : "FAIL");
    // A switch that gates parts leaves the playing circuit alone, then swaps in the new one with its Preview ready.
    const auto groups = processor.getSwitchGroups();
    const auto gating = std::ranges::find_if(groups, [&](const auto& group) {
        return std::ranges::any_of(processor.currentDoc_.components, [&](const auto& part) {
            const auto gate = part.properties.find("enabledBy");
            return gate != part.properties.end() && std::ranges::any_of(group.members, [&](const auto& member) {
                return gate->second == member.id || gate->second == "!" + member.id;
            });
        });
    });
    if (installed && gating != groups.end()) {
        const int index = static_cast<int>(gating - groups.begin());
        processor.setSwitchGroupPosition(index, 1 - processor.getSwitchGroupPosition(index));
        const bool untouched = processor.previewLinearRevision_ == processor.leftEngine_->linearRebuilds();
        processor.applyPendingCircuitOptions();
        installed = untouched && processor.previewPrepared_;
        std::printf("Gated switch swaps in a prepared Preview: %s\n", installed ? "PASS" : "FAIL");
    }
    return installed;
}

// Exercise the audio-rate control path while the background compiler is idle.
bool checkLivePreviewPotMotion(const juce::File& file) {
    LiveWDFPluginProcessor processor;
    auto& parameters = processor.getAPVTS();
    parameters.getParameter("solve_quality")->setValueNotifyingHost(0.f);
    processor.setPlayConfigDetails(2, 2, 48000, 128);
    processor.prepareToPlay(48000, 128);
    if (!processor.loadCircuitFromFile(file)) return false;

    const auto switches = processor.getSwitchGroups();
    const auto pots = processor.getPotGroups();
    const auto band = std::find_if(switches.begin(), switches.end(),
        [](const auto& control) { return control.name == "Upper Presence"; });
    const auto gain = std::find_if(pots.begin(), pots.end(),
        [](const auto& control) { return control.name == "Upper Presence Gain"; });
    if (band == switches.end() || gain == pots.end()) {
        std::fprintf(stderr, "Missing the presence EQ controls in the regression fixture.\n");
        return false;
    }
    processor.setSwitchGroupPosition(static_cast<int>(band - switches.begin()), 1);
    auto* knob = parameters.getParameter("pot_" + juce::String(static_cast<int>(gain - pots.begin())));
    parameters.getParameter("solve_quality")->setValueNotifyingHost(1.f);
    parameters.getParameter("compiled_preview")->setValueNotifyingHost(1.f);
    parameters.getParameter("lite_eqs")->setValueNotifyingHost(0.f);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto render = [&] {
        for (int i = 0; i < block.getNumSamples(); ++i) {
            const float sample = .15f * std::sin(i * juce::MathConstants<float>::twoPi / 32);
            block.setSample(0, i, sample);
            block.setSample(1, i, sample);
        }
        processor.processBlock(block, midi);
    };
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (!processor.leftEngine_->bipolarPreviewActive()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            std::fprintf(stderr, "Compiled Preview did not become active.\n");
            return false;
        }
        processor.timerCallback();
        render();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    for (int i = 0; i < 64; ++i) render();
    for (const float target : {.55f, .45f, .50f}) {
        const juce::AudioBuffer<float> before(block);
        knob->setValueNotifyingHost(target);
        render();
        if (!processor.leftEngine_->bipolarPreviewActive()) {
            std::fprintf(stderr, "Compiled Preview fell back while moving gain to %.2f.\n", target);
            return false;
        }
        float peakChange = 0.f;
        for (int i = 0; i < block.getNumSamples(); ++i) {
            const float sample = block.getSample(0, i);
            if (!std::isfinite(sample)) return false;
            peakChange = std::max(peakChange, std::abs(sample - before.getSample(0, i)));
        }
        if (peakChange <= 1e-4f) {
            std::fprintf(stderr, "Gain %.2f had no measurable effect during the first block.\n", target);
            return false;
        }
    }
    return true;
}

// A steady sine above threshold: the meter settles on the drop in output against the same sine below it.
bool checkGainReduction(const juce::File& file) {
    LiveWDFPluginProcessor processor;
    processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(0.f);
    processor.setPlayConfigDetails(2, 2, kSampleRate, 128);
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(file) || !processor.showsGainReduction())
        return false;
    const auto switches = processor.getSwitchGroups();
    const auto release = std::find_if(switches.begin(), switches.end(),
        [](const auto& control) { return control.name == "Release"; });
    if (release != switches.end())
        processor.setSwitchGroupPosition(static_cast<int>(release - switches.begin()), 0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!std::isfinite(processor.staticGainDb_.load())) {
        if (std::chrono::steady_clock::now() > deadline)
            return false;
        processor.measureStaticGain();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    long long sample = 0;
    const auto play = [&](double dbfs) {
        const int blocks = static_cast<int>(3. * kSampleRate) / 128, measured = static_cast<int>(kSampleRate) / 128;
        double power = 0.;
        float low = 0.f, high = -100.f;
        for (int b = 0; b < blocks; ++b) {
            for (int i = 0; i < 128; ++i, ++sample)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, static_cast<float>(std::pow(10., dbfs / 20.) *
                                                              std::sin(2. * kPi * 1000. * sample / kSampleRate)));
            processor.processBlock(block, midi);
            if (b < blocks - measured)
                continue;
            for (int i = 0; i < 128; ++i)
                power += block.getSample(0, i) * block.getSample(0, i);
            low = std::min(low, processor.getGainReductionDb());
            high = std::max(high, processor.getGainReductionDb());
        }
        return std::tuple{10. * std::log10(power / (measured * 128)), low, high};
    };
    const auto [quietOut, quietLow, quietHigh] = play(-40.);
    bool ok = quietLow > -.5f;
    float compressed = 0.f;
    double compressedDrop = 0.;
    for (const double dbfs : {-20., 0.}) {
        const auto [out, low, high] = play(dbfs);
        const double drop = out - quietOut - (dbfs + 40.);
        std::printf("%+.0f dBFS: meter %.2f to %.2f dB, output drop %.2f dB\n", dbfs, low, high, drop);
        if (dbfs == 0.) {
            ok = ok && high < -1.f && high - low < .5f && std::abs(high - drop) < 1.;
            compressed = processor.getGainReductionDb();
            compressedDrop = drop;
        }
    }

    const auto pots = processor.getPotGroups();
    const auto makeup = std::find_if(pots.begin(), pots.end(),
        [](const auto& control) { return control.name == "Make-up"; });
    if (makeup == pots.end())
        return false;
    auto* knob = processor.getAPVTS().getParameter("pot_" + juce::String(static_cast<int>(makeup - pots.begin())));
    knob->setValueNotifyingHost(0.f);
    const auto [movingOut, movingLow, movingHigh] = play(0.);
    juce::ignoreUnused(movingOut);
    ok = ok && std::abs(movingLow - compressed) < .01f && std::abs(movingHigh - compressed) < .01f;

    processor.timerCallback();
    processor.timerCallback();
    const auto referenceDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (processor.gainReductionHeld_.load(std::memory_order_relaxed)) {
        if (std::chrono::steady_clock::now() > referenceDeadline)
            return false;
        processor.timerCallback();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto [makeupQuietOut, makeupQuietLow, makeupQuietHigh] = play(-40.);
    const auto [settledOut, settledLow, settledHigh] = play(0.);
    const double makeupDrop = settledOut - makeupQuietOut - 40.;
    ok = ok && makeupQuietLow > -.5f && std::abs(makeupDrop - compressedDrop) < .1
        && std::abs(settledLow - compressed) < .5f && std::abs(settledHigh - compressed) < .5f;
    std::printf("Make-up down: moving meter %.2f to %.2f dB, settled meter %.2f to %.2f dB, output drop %.2f dB\n",
        movingLow, movingHigh, settledLow, settledHigh, makeupDrop);
    juce::ignoreUnused(makeupQuietHigh);
    std::printf("-40 dBFS: meter %.2f to %.2f dB\nGain reduction meter: %s\n", quietLow, quietHigh, ok ? "PASS" : "FAIL");
    return ok;
}

// A dynamics Lite reduces gain as Full does: a 1 kHz tone at -40 then at `loud` dBFS, after `settings` (name=position,
// a switch's throw or a pot's travel), reduces within 2 dB of Full, which reduces by more than 3 dB.
bool checkDynamicsLite(const juce::File& file, double loud, const juce::String& settings) {
    const auto reduction = [&](bool lite) {
        LiveWDFPluginProcessor device(false);
        device.timedFallback_ = false;
        device.forcedFallback_ = [](int) { return false; };
        device.getAPVTS().getParameter("lite_dynamics")->setValueNotifyingHost(lite ? 1.f : 0.f);
        device.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!device.loadCircuitFromFile(file))
            return 0.;
        const auto switches = device.getSwitchGroups();
        const auto pots = device.getPotGroups();
        for (const auto& setting : juce::StringArray::fromTokens(settings, ",", "")) {
            const auto name = setting.upToFirstOccurrenceOf("=", false, false).toStdString();
            const auto value = setting.fromFirstOccurrenceOf("=", false, false).getFloatValue();
            if (const auto sw = std::ranges::find(switches, name, &wdf::LiveControlGroup::name); sw != switches.end())
                device.setSwitchGroupPosition(static_cast<int>(sw - switches.begin()), static_cast<int>(value));
            else if (const auto pot = std::ranges::find(pots, name, &wdf::LiveControlGroup::name); pot != pots.end())
                device.getAPVTS().getParameter("pot_" + juce::String(static_cast<int>(pot - pots.begin())))->setValueNotifyingHost(value);
        }
        device.applyPendingCircuitOptions();
        if (!waitForBenchmarkPlan(device, block, midi, true) || device.litePlaying() != lite)
            return 0.;
        long long sample = 0;
        const auto play = [&](double dbfs) {
            double power = 0.;
            for (int b = 0; b < 750; ++b) {
                for (int i = 0; i < 128; ++i, ++sample)
                    for (int ch = 0; ch < 2; ++ch)
                        block.setSample(ch, i, static_cast<float>(std::pow(10., dbfs / 20.) * std::sin(2. * kPi * 1000. * sample / kSampleRate)));
                device.processBlock(block, midi);
                for (int i = 0; b >= 562 && i < 128; ++i)
                    power += block.getSample(0, i) * block.getSample(0, i);
            }
            return 10. * std::log10(power / (188 * 128) + 1e-30);
        };
        const double quiet = play(-40.);
        return loud + 40. - (play(loud) - quiet);
    };
    const double full = reduction(false), lite = reduction(true);
    std::printf("%s at %+.0f dBFS: Full reduces %.2f dB, Lite %.2f dB\n", settings.toRawUTF8(), loud, full, lite);
    return full > 3. && std::abs(lite - full) < 2.;
}

// A gate's detector jack, cabled from the rig input or the host's sidechain bus, opens the gate on a tone the input
// trim leaves too quiet to open it: the Decimator's Guitar In, while the chain plays its Device In, or the DS201's Key.
bool checkKeyedGate(const juce::File& file) {
    LiveWDFPluginProcessor processor(false);
    // A loaded machine would cut the gate at its wall-clock cutoff, so the levels would measure the cut, not the key.
    processor.timedFallback_ = false;
    auto& apvts = processor.getAPVTS();
    apvts.getParameter("solve_quality")->setValueNotifyingHost(0.f);
    apvts.getParameter("input_trim")->setValueNotifyingHost(0.f);
    processor.setPlayConfigDetails(2, 2, kSampleRate, 128);
    processor.prepareToPlay(kSampleRate, 128);
    constexpr int slot = 3;
    auto& gate = processor.slot(slot);
    if (!gate.loadCircuitFromFile(file))
        return false;
    const auto pots = gate.getPotGroups();
    const auto threshold = std::ranges::find(pots, std::string("Threshold"), &wdf::LiveControlGroup::name);
    const auto jacks = gate.inputJacks();
    const auto key = std::ranges::find_if(jacks, &LiveWDFPluginProcessor::Jack::detector);
    if (threshold == pots.end() || key == jacks.end())
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    long long sample = 0;
    const auto play = [&](int from) {
        processor.setCables({{from, slot, key->name}});
        double power = 0.;
        for (int b = 0; b < 375; ++b) {
            for (int i = 0; i < 128; ++i, ++sample)
                for (int ch = 0; ch < block.getNumChannels(); ++ch)
                    block.setSample(ch, i, static_cast<float>(.05 * std::sin(2. * kPi * 220. * sample / kSampleRate)));
            processor.processBlock(block, midi);
            for (int i = 0; b >= 250 && i < 128; ++i)
                power += block.getSample(0, i) * block.getSample(0, i);
        }
        return 10. * std::log10(power / (125 * 128) + 1e-20);
    };
    // Where a gate's threshold sits differs per device; the first setting that separates the two levels is the one.
    for (const float position : {.005f, .01f, .025f, .1f, .2f, .4f, .6f, .8f, 1.f}) {
        gate.knobParameters().getParameter(gate.potParameterId(static_cast<int>(threshold - pots.begin())))->setValueNotifyingHost(position);
        // Without its bus the sidechain cable plays unplugged.
        const double unkeyed = play(LiveWDFPluginProcessor::hostSidechain), keyed = play(LiveWDFPluginProcessor::rigInput);
        std::printf("Threshold %.3f: unkeyed %.1f dB, keyed by the rig input %.1f dB\n", position, unkeyed, keyed);
        if (keyed - unkeyed < 20.)
            continue;
        processor.enableAllBuses();
        block.setSize(4, 128);
        const double sidechain = play(LiveWDFPluginProcessor::hostSidechain);
        std::printf("Keyed by the sidechain bus %.1f dB\n", sidechain);
        return sidechain - unkeyed > 20.;
    }
    return false;
}

// The amp's jacks play what the chain plays without them: Power Amp In cabled from the rig input is the amp's power
// section alone, and Loop Send into a device and the device into Loop Return is that device in the amp's loop. Cabled
// (the loop's device, or a pedal into Power Amp In), the realtime pipeline plays what one thread plays offline.
bool checkAmpJacks(const juce::File& amp, const juce::File& wav, const juce::File& device, bool loop) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    constexpr int blocks = 375;
    juce::AudioBuffer<float> clip(1, blocks * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    const int slot = loop ? chain::modulationSlot : 1;
    enum class Run { offline, serial, pipelined };
    long long misses = 0, allocs = 0;
    bool realtime = true;
    // Setup 0 plays without cables, 1 with the contract's cables, 2 the cabled device on its own thread.
    const auto render = [&](Run run, bool preview, int setup) {
        std::vector<float> out;
        std::thread([&] {
            sched_param priority{};
            priority.sched_priority = 10;
            if (run == Run::pipelined && pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority) != 0) {
                realtime = false;
                return;
            }
            LiveWDFPluginProcessor processor(false);
            // Accurate here checks that the threads play the offline render exactly, so no wall-clock cut may change it.
            processor.timedFallback_ = preview;
            auto& parameters = processor.getAPVTS();
            parameters.getParameter("solve_quality")->setValueNotifyingHost(preview ? 1.f : 0.f);
            parameters.getParameter("compiled_preview")->setValueNotifyingHost(preview ? 1.f : 0.f);
            parameters.getParameter("export_4x")->setValueNotifyingHost(0.f);
            for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
                parameters.getParameter(id)->setValueNotifyingHost(0.f);
            processor.setPlayConfigDetails(2, 2, kSampleRate, 128);
            processor.prepareToPlay(kSampleRate, 128);
            processor.setNonRealtime(run == Run::offline);
            const bool pedal = loop || setup == 2;
            if (!processor.loadCircuitFromFile(amp) || (pedal && !processor.slot(slot).loadCircuitFromFile(device)))
                return;
            if (setup == 0 && !loop) {
                auto* section = parameters.getParameter("power_amp");
                section->setValueNotifyingHost(section->convertTo0to1(static_cast<float>(LiveWDFPluginProcessor::AmpSection::powerAmp)));
            } else if (setup > 0 && loop) {
                auto order = processor.chainOrder();
                const auto moved = std::ranges::find(order, slot);
                std::rotate(std::ranges::find(order, chain::ampSlot), moved, moved + 1);
                processor.setChainOrder(order);
                processor.plug(slot, "Input", LiveWDFPluginProcessor::sendSource + chain::ampSlot);
                processor.plug(chain::ampSlot, "Loop Return", slot);
            } else if (setup > 0) {
                processor.plug(chain::ampSlot, "Power Amp In", setup == 2 ? slot : LiveWDFPluginProcessor::rigInput);
            }
            for (const int unit : {chain::ampSlot, slot})
                processor.slot(unit).costUs_ = 1000;
            processor.timerCallback();
            juce::AudioBuffer<float> block(2, 128);
            juce::MidiBuffer midi;
            if (preview && !(waitForBenchmarkPlan(processor, block, midi, true) && (!pedal || waitForBenchmarkPlan(processor.slot(slot), block, midi, true))))
                return;
            for (int b = 0; b < blocks; ++b) {
                for (int ch = 0; ch < 2; ++ch)
                    block.copyFrom(ch, 0, clip, 0, b * 128, 128);
                const auto before = threadUsage().allocs;
                processor.processBlock(block, midi);
                allocs += run == Run::pipelined && b >= 50 ? threadUsage().allocs - before : 0;
                out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
            }
            const auto [unclaimed, late] = processor.twoCoreMisses();
            misses += unclaimed + late;
        }).join();
        return out;
    };
    // How far below the signal the difference is, at the shift a worker's fixed latency would leave.
    const auto below = [](const std::vector<float>& expected, const std::vector<float>& played) {
        std::pair best{0, 1e30};
        for (int shift = -8; shift <= 8 && played.size() == expected.size() && !expected.empty(); ++shift) {
            double signal = 0., error = 0.;
            for (size_t i = expected.size() / 2; i + 8 < expected.size(); ++i) {
                signal += expected[i] * expected[i];
                error += std::pow(played[static_cast<size_t>(static_cast<long>(i) + shift)] - expected[i], 2.f);
            }
            if (const double db = 10. * std::log10((error + 1e-30) / (signal + 1e-30)); db < best.second)
                best = {shift, db};
        }
        return best;
    };
    const auto cabled = render(Run::offline, false, 1);
    const auto contract = below(render(Run::offline, false, 0), cabled);
    const auto twoCore = below(loop ? cabled : render(Run::offline, false, 2), render(Run::pipelined, false, 2));
    // Preview is not exact across threads without cables either, so the uncabled chain is the bar.
    const auto preview = below(render(Run::serial, true, 2), render(Run::pipelined, true, 2));
    const auto uncabled = below(render(Run::serial, true, 0), render(Run::pipelined, true, 0));
    std::printf("%s: difference %.1f dB below the signal\n", loop ? "Loop cables" : "Power Amp In", -contract.second);
    if (!realtime)
        std::printf("no realtime priority, so the pipeline is not checked\n");
    else
        std::printf("Pipeline, Accurate: shift %d, difference %.1f dB below the offline render\nPipeline, Preview: shift %d, "
                    "difference %.1f dB below one thread (uncabled: %.1f dB)\nWorker misses %lld, audio thread allocations %lld\n",
                    twoCore.first, -twoCore.second, preview.first, -preview.second, -uncabled.second, misses, allocs);
    return contract.second < -60. && (!realtime || (twoCore.second < -60. && misses == 0 && allocs == 0));
}

} // namespace livewdf

namespace livewdf {

// A preparing or reloaded chain plans its all-Lite threads afresh, even with the same units playing.
bool checkLiteReplan(const juce::File& amp, const juce::File& drive) {
    LiveWDFPluginProcessor processor(false);
    processor.prepareToPlay(48000., 128);
    if (!processor.loadCircuitFromFile(amp) || !processor.slot(1).loadCircuitFromFile(drive))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    processor.timerCallback();
    processor.processBlock(block, midi);
    processor.litePlan_.pipelined = true;
    processor.litePlan_.blocks = 0;
    processor.prepareToPlay(48000., 128);
    processor.timerCallback();
    processor.processBlock(block, midi);
    return !processor.litePlan_.pipelined;
}
// A gate + comp + amp + modulation chain whose pedals are cut mid-block plays their inputs from there with no step on
// either channel, never cuts the amp, plays them again the next block, and is unchanged up to the cut: all Lite, and
// Full at 2x oversampling. A compressor cut from its first sample passes its input. At 16 samples and 96 kHz a unit
// still gets a cutoff.
bool checkLiteChainCut(const juce::File& amp, const juce::File& gate, const juce::File& comp, const juce::File& modulation) {
    constexpr int blocks = 60, cutBlock = 50, cutAt = 32;
    enum Chain { lite, full2x };
    const auto render = [&](Chain chain, bool cut, std::array<long long, 3>& cutSamples) {
        LiveWDFPluginProcessor processor(false);
        selectMode(processor, BenchMode::CompiledPreview);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(chain == lite || std::string_view(id) == "lite_preamp"
                                                                         || std::string_view(id) == "lite_power_amp" ? 1.f : 0.f);
        processor.getAPVTS().getParameter("oversampling")->setValueNotifyingHost(chain == lite ? 0.f : 1.f);
        processor.prepareToPlay(48000., 128);
        std::vector<float> out;
        if (!processor.loadCircuitFromFile(amp) || !processor.slot(3).loadCircuitFromFile(gate) || !processor.slot(0).loadCircuitFromFile(comp)
            || !processor.slot(5).loadCircuitFromFile(modulation))
            return out;
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!waitForBenchmarkPlan(processor, block, midi, true))
            return out;
        for (const int unit : {3, 0, 5})
            if (!waitForBenchmarkPlan(processor.slot(unit), block, midi, true))
                return out;
        int at = 0;
        for (const int unit : {3, 0, 5})
            processor.slot(unit).forcedAbort_ = [&](int sample) { return cut && at == cutBlock && sample >= cutAt; };
        for (; at < blocks; ++at) {
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .2f * std::sin(juce::MathConstants<float>::twoPi * (220.f + 110.f * ch) * static_cast<float>(at * 128 + i) / 48000.f));
            processor.processBlock(block, midi);
            for (int ch = 0; ch < 2; ++ch)
                out.insert(out.end(), block.getReadPointer(ch), block.getReadPointer(ch) + 128);
        }
        for (size_t k = 0; const int unit : {3, 0, 5})
            cutSamples[k++] = processor.slot(unit).cutSamples_;
        return out;
    };
    const size_t cutSample = cutBlock * 256u + cutAt;
    // Blocks are stored as 128 left samples then 128 right ones.
    const auto maxStep = [](const std::vector<float>& v, size_t ch) {
        const auto sample = [&](size_t n) { return v[n / 128 * 256 + ch * 128 + n % 128]; };
        float step = 0.f;
        for (size_t n = (cutBlock - 2) * 128u; n < (cutBlock + 3) * 128u; ++n)
            step = std::max(step, std::abs(sample(n) - sample(n - 1)));
        return step;
    };
    bool passed = true;
    for (const Chain chain : {lite, full2x}) {
        std::array<long long, 3> none{}, cuts{};
        const auto plain = render(chain, false, none), cut = render(chain, true, cuts);
        const bool rendered = plain.size() == blocks * 256u && cut.size() == plain.size();
        const float plainStep = rendered ? std::max(maxStep(plain, 0), maxStep(plain, 1)) : 0.f, cutStep = rendered ? std::max(maxStep(cut, 0), maxStep(cut, 1)) : 0.f;
        std::printf("chain %d: cut samples gate %lld comp %lld mod %lld (none %lld %lld %lld); max step %.4f cut vs %.4f plain\n", chain, cuts[0],
                    cuts[1], cuts[2], none[0], none[1], none[2], cutStep, plainStep);
        const long long expected = 128 - cutAt;
        const bool same = std::equal(plain.begin(), plain.begin() + static_cast<std::ptrdiff_t>(cutSample), cut.begin());
        std::printf("chain %d: %s up to the cut\n", chain, same ? "same" : "different");
        // Full plans install on a worker, so two Full renders differ before any cut.
        passed &= rendered && (chain != lite || same)
            && none == std::array<long long, 3>{} && cutStep <= 2.f * plainStep
            // On Full a pedal whose later units cannot be budgeted stays uncut.
            && (chain == lite ? cuts == std::array{expected, expected, expected}
                              : std::ranges::all_of(cuts, [&](long long n) { return n == 0 || n == expected; }) && std::ranges::count(cuts, expected) > 0);
    }
    {
        LiveWDFPluginProcessor processor(false);
        selectMode(processor, BenchMode::CompiledPreview);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
        processor.prepareToPlay(48000., 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!processor.loadCircuitFromFile(amp) || !processor.slot(0).loadCircuitFromFile(comp) || !waitForBenchmarkPlan(processor, block, midi, true)
            || !waitForBenchmarkPlan(processor.slot(0), block, midi, true))
            return false;
        const auto place = std::ranges::find(processor.order_, 0) - processor.order_.begin();
        float compIn = 0.f, compOut = 0.f;
        processor.unitTap_ = [&](int at, const juce::AudioBuffer<float>& tap) {
            if (at == place - 1)
                compIn = tap.getRMSLevel(0, 0, 128);
            if (at == place)
                compOut = tap.getRMSLevel(0, 0, 128);
        };
        processor.slot(0).forcedAbort_ = [](int) { return true; };
        for (int i = 0; i < 128; ++i)
            block.setSample(0, i, .2f * std::sin(.0288f * static_cast<float>(i))), block.setSample(1, i, block.getSample(0, i));
        processor.processBlock(block, midi);
        std::printf("compressor cut from its first sample: in %.4f out %.4f rms\n", compIn, compOut);
        passed &= compIn > 0.f && std::abs(compOut / compIn - 1.f) < .01f;
    }
    LiveWDFPluginProcessor processor(false);
    selectMode(processor, BenchMode::CompiledPreview);
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
    processor.prepareToPlay(96000., 16);
    juce::AudioBuffer<float> block(2, 16);
    juce::MidiBuffer midi;
    if (!processor.loadCircuitFromFile(amp) || !processor.slot(3).loadCircuitFromFile(gate) || !waitForBenchmarkPlan(processor, block, midi, true))
        return false;
    for (int at = 0; at < 200; ++at)
        processor.processBlock(block, midi);
    // Measured costs swing with the test machine's load; fixed ones that the old unscaled reserve could not fit keep it a check of the reserve.
    processor.outputSampleCost_ = 1e-6;
    processor.liveLoad_ = .15f;
    const double share = processor.slot(3).unitCutoffShare(16, false);
    std::printf("16 samples at 96 kHz: cutoff %.0f us of %.0f\n", share * 1e6, 16 / 96000. * 1e6);
    return passed && share > 0.;
}

} // namespace livewdf

// A drive pedal with a fitted profile plays the profile on Lite, following its knob, and its circuit on Full.
static bool checkDeviceLite(const juce::File& pedalFile) {
    livewdf::LiveWDFPluginProcessor processor(false);
    auto& pedal = processor.slot(1);
    processor.prepareToPlay(kSampleRate, 128);
    if (!pedal.loadCircuitFromFile(pedalFile))
        return false;
    auto doc = pedal.getCurrentDocument();
    doc.profileSections.clear();
    doc.profileSections.push_back({"drive", "drive", {}, {}, "", R"({"branches": 1, "kernel_size": 1, "num_layers": 1, "gain_scale": 0.01,
        "knobs": [{"name": "Gain", "default": 0.5, "curve": [0, 0.25, 0.5, 0.75, 1]}],
        "layers": [{"layer_mode": "biquad", "branch_gain": [1], "branch_bias": [0], "fir_taps": [[1]],
                    "biquad_sections": [{"type": "peak", "freq_hz": 1000, "q": 0.7, "knob_gain_db": [24]}]}]})", ""});
    const auto play = [&](float choice, float gain) {
        processor.getAPVTS().getParameter("lite_drives")->setValueNotifyingHost(choice);
        processor.prepareToPlay(kSampleRate, 128);
        if (!pedal.loadCircuitDocument(doc))
            return -200.f;
        processor.getAPVTS().getParameter(pedal.potParameterId(0))->setValueNotifyingHost(gain);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        float level = 0.f;
        for (int at = 0; at < 80 * 128; at += 128) {
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .1f * std::sin(juce::MathConstants<float>::twoPi * 1000.f * static_cast<float>(at + i) / static_cast<float>(kSampleRate)));
            pedal.processBlock(block, midi);
            level = block.getRMSLevel(0, 0, 128);
        }
        return juce::Decibels::gainToDecibels(level, -200.f);
    };
    const float liteHigh = play(1.f, 1.f), liteLow = play(1.f, 0.f), full = play(0.f, 1.f);
    std::printf("lite gain 1: %.1f dB, lite gain 0: %.1f dB, full gain 1: %.1f dB\n", liteHigh, liteLow, full);
    return std::abs(liteHigh - liteLow - 24.f) < 1.f && full - liteHigh > 20.f;
}

// A drive pedal's Lite, fitted at 48 kHz, plays quiet tones at 44.1 kHz as loud as at 48 kHz.
static bool checkLiteRate(const juce::File& pedalFile) {
    const auto levels = [&](double rate) {
        livewdf::LiveWDFPluginProcessor processor(false);
        processor.getAPVTS().getParameter("lite_drives")->setValueNotifyingHost(1.f);
        processor.prepareToPlay(rate, 128);
        const bool loaded = processor.slot(1).loadCircuitFromFile(pedalFile);
        std::vector<double> db;
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        for (const double hz : {100., 400., 1600., 3200., 6400.}) {
            double sum = 1e-30;
            for (int at = 0; loaded && at < rate; at += 128) {
                for (int n = 0; n < 256; ++n)
                    block.setSample(n % 2, n / 2, static_cast<float>(.003 * std::sin(2. * kPi * hz * (at + n / 2) / rate)));
                processor.slot(1).processBlock(block, midi);
                sum += at * 2 >= rate ? std::pow(block.getRMSLevel(0, 0, 128), 2.) : 0.;
            }
            db.push_back(10. * std::log10(sum));
        }
        return loaded ? db : std::vector<double>{};
    };
    const auto fitted = levels(48000.), host = levels(44100.);
    double worst = fitted.empty() || host.empty() ? 99. : 0.;
    for (size_t i = 0; i < fitted.size() && i < host.size(); ++i)
        worst = std::max(worst, std::abs(fitted[i] - host[i]));
    std::printf("Lite at 44.1 vs 48 kHz, worst tone level difference %.2f dB\n", worst);
    return worst < .5;
}

namespace livewdf {
// An amp on Full adapts its fallback Lite on the worker; switched to Lite it plays the shipped profile and starts none.
bool checkLiteNoAdapt(const juce::File& amp, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    LiveWDFPluginProcessor processor;
    const auto lite = [&](float on) {
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(on);
    };
    for (const auto* id : {"solve_quality", "compiled_preview"})
        processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
    lite(0.f);
    processor.prepareToPlay(kSampleRate, 128);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    if (reader == nullptr || !processor.loadCircuitFromFile(amp) || !waitForBenchmarkPlan(processor, block, midi, true))
        return false;
    for (int at = 0; at < 100 * 128; at += 128) {
        reader->read(&block, 0, 128, at, true, false);
        processor.processBlock(block, midi);
    }
    processor.timerCallback();
    const bool adaptsOnFull = processor.liteAdapt_->worker_.started();
    lite(1.f);
    processor.timerCallback();  // reloads on Lite after the worker step, so the next tick is the one that could start it
    processor.timerCallback();
    return adaptsOnFull && processor.powerAmpProfileActive_ && !processor.liteAdapt_->worker_.started();
}

// A drive pedal, or an amp its Vibrato's lamp keeps on one core, hands a late block on Full to its Lite and back smoothly.
bool checkDeviceFallback(const juce::File& pedalFile, const juce::File& wav, bool accurate) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(1, 750 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    double lfoGap = 0.;
    const auto render = [&](bool misses) {
        livewdf::LiveWDFPluginProcessor processor;
        for (const auto* id : {"solve_quality", "compiled_preview"})
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(accurate ? 0.f : 1.f);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
        int at = 0;
        double cost = 1.;
        processor.timedFallback_ = misses;
        if (!misses)
            processor.forcedFallback_ = [](int) { return false; };  // the fallback's delay, never a miss
        processor.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        std::vector<float> out;
        bool ready = processor.loadCircuitFromFile(pedalFile);
        const auto groups = processor.getSwitchGroups();
        if (const auto vibrato = std::ranges::find(groups, "Vibrato", &wdf::LiveControlGroup::name); vibrato != groups.end())
            processor.setSwitchGroupPosition(static_cast<int>(vibrato - groups.begin()), 1);
        processor.applyPendingCircuitOptions();
        for (ready = ready && (accurate || livewdf::waitForBenchmarkPlan(processor, block, midi, true)); ready && at < clip.getNumSamples(); at += 128) {
            for (int ch = 0; ch < 2; ++ch)
                block.copyFrom(ch, 0, clip, 0, at, 128);
            // The clock reads one block as late.
            if (misses && (at == 300 * 128 || at == 301 * 128))
                std::swap(processor.fallbackSampleCost_, cost);
            processor.processBlock(block, midi);
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        // The stand-in reads Full's LFO node while Full is in time and steps the shadow LFO from Full's state after a cut,
        // so one step of each from the same state has to make the same control.
        if (auto& lfo = processor.lfoEngine_; !misses && lfo) {
            auto& full = *processor.leftEngine_;
            for (const auto& [shadow, at] : processor.lfoCaps_)
                lfo->setCapacitorState(shadow, full.getCapacitorState(at));
            for (const auto& [shadow, at] : processor.lfoOpAmps_)
                lfo->opAmpPole(shadow) = full.opAmpPole(at);
            const double tolerance = processor.previewTolerance_.load();
            lfoGap = std::abs(full.step(processor.svLeft_, wdf::Engine::kDefaultMaxIterations, tolerance)[static_cast<size_t>(processor.lfoFullOut_)]
                              - lfo->step(processor.lfoSources_, wdf::Engine::kDefaultMaxIterations, tolerance)[static_cast<size_t>(processor.lfoOut_)]);
        }
        return out;
    };
    const auto step = [](const std::vector<float>& x) {
        return std::transform_reduce(x.begin() + 1, x.end(), x.begin(), 0.f, [](float a, float b) { return std::max(a, b); },
                                     [](float a, float b) { return std::abs(a - b); });
    };
    const auto full = render(false), fell = render(true);
    if (full.empty() || fell.size() != full.size())
        return false;
    // Only the fades around block 300's stretch: the Lite alone between them is steeper than Full in places.
    const auto fades = [&](int from, int to) { return step(std::vector<float>(fell.begin() + from * 128, fell.begin() + to * 128)); };
    const float handOvers = std::max(fades(299, 301), fades(320, 324));
    std::printf("largest step full %g, at the hand-overs %g, Full's LFO node vs the shadow's %g V\n", step(full), handOvers, lfoGap);
    return fell != full && handOvers <= step(full) && lfoGap < 1e-3;
}

// The audio thread never waits past the cutoff for the amp's stage 1: with its worker held for over two blocks, the block
// still returns, the Lite plays its rest, and once released the amp is back on two cores without a larger step than Full
// takes. 77 (skipped) without realtime priority, as then no worker takes stage 1.
int checkHeldHelper(const juce::File& amp, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    constexpr int blocks = 300, held = 200;
    juce::AudioBuffer<float> clip(1, blocks * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return 1;
    static std::atomic<bool> hold{false};
    static std::atomic<int> stalls{0};
    struct Render {
        std::vector<float> out;
        std::vector<long long> standIn;
        double heldMs = 0.;
        bool realtime = true, twoCores = false;
    };
    const auto render = [&](bool holding) {
        Render r;
        std::thread([&] {
            sched_param priority{};
            priority.sched_priority = 10;
            if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority) != 0) {
                r.realtime = false;
                return;
            }
            LiveWDFPluginProcessor processor;
            for (const auto* id : {"solve_quality", "compiled_preview"})
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
            for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
            processor.prepareToPlay(kSampleRate, 128);
            juce::AudioBuffer<float> block(2, 128);
            juce::MidiBuffer midi;
            if (!processor.loadCircuitFromFile(amp) || !waitForBenchmarkPlan(processor, block, midi, true))
                return;
            processor.timerCallback();
            // Held until released, or for 50 ms, so a waiting audio thread comes back too.
            processor.earlyStall_ = [] {
                const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
                for (bool counted = false; hold.load() && std::chrono::steady_clock::now() < until; counted = true) {
                    stalls += !counted;
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                }
            };
            for (int b = 0; b < blocks; ++b) {
                for (int ch = 0; ch < 2; ++ch)
                    block.copyFrom(ch, 0, clip, 0, b * 128, 128);
                hold = holding && b == held;
                const auto start = std::chrono::steady_clock::now();
                processor.processBlock(block, midi);
                if (b == held) {
                    r.heldMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                    std::this_thread::sleep_for(std::chrono::microseconds(6000));
                    hold = false;
                    // Off the clock from here, so a loaded machine's own late blocks never keep the Lite playing.
                    processor.timedFallback_ = false;
                    processor.forcedFallback_ = [](int) { return false; };
                }
                r.out.insert(r.out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
                r.standIn.push_back(processor.standInLog()[1]);
            }
            r.twoCores = !processor.rightBusy_ && !processor.leftEngine_->pipelinePaused();
        }).join();
        return r;
    };
    const auto step = [](const float* from, const float* to) {
        float largest = 0.f;
        for (const float* x = from + 1; x < to; ++x)
            largest = std::max(largest, std::abs(*x - x[-1]));
        return largest;
    };
    const auto full = render(false), heldRender = render(true);
    if (!full.realtime || !heldRender.realtime) {
        std::printf("no realtime priority, so no worker takes stage 1\n");
        return 77;
    }
    if (full.out.size() != static_cast<size_t>(clip.getNumSamples()) || heldRender.out.size() != full.out.size())
        return 1;
    const auto& in = heldRender.standIn;
    const long long heldStandIn = in[held] - in[held - 1];
    bool backOnFull = false;
    for (int b = held + 40; b < blocks; ++b)
        backOnFull |= in[static_cast<size_t>(b)] == in[static_cast<size_t>(b - 1)];
    const float handOvers = step(heldRender.out.data() + (held - 1) * 128, heldRender.out.data() + (held + 40) * 128);
    const float fullStep = step(full.out.data(), full.out.data() + full.out.size());
    std::printf("held stage 1 %d times, held block %.2f ms, its stand-in samples %lld, back on Full %d on two cores %d, "
                "largest step at the hand-overs %g, in Full %g\n", stalls.load(), heldRender.heldMs, heldStandIn, backOnFull,
                heldRender.twoCores, handOvers, fullStep);
    return stalls > 0 && heldRender.heldMs < 20. && heldStandIn > 0 && backOnFull && heldRender.twoCores && handOvers <= fullStep ? 0 : 1;
}

// A helper never holds a stage that plays its Lite in a rig with a Full stage: with the chain's workers held inside a chunk
// across callbacks, every callback still returns and plays as loud as without the hold. 77 without realtime priority.
int checkHeldLiteStage(const juce::File& amp, const juce::File& drive, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    constexpr int blocks = 200, held = 100, heldBlocks = 4;
    juce::AudioBuffer<float> clip(1, blocks * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return 1;
    static std::atomic<bool> hold{false};
    static std::atomic<int> stalls{0};
    const auto render = [&](bool holding, double& slowestMs) {
        std::vector<float> out;
        bool realtime = true;
        std::thread([&] {
            sched_param priority{};
            priority.sched_priority = 10;
            if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority) != 0) {
                realtime = false;
                return;
            }
            LiveWDFPluginProcessor processor;
            for (const auto* id : {"solve_quality", "compiled_preview", "two_cores"})
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
            for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
            processor.prepareToPlay(kSampleRate, 128);
            juce::AudioBuffer<float> block(2, 128);
            juce::MidiBuffer midi;
            auto& lite = *processor.slot(1).getAPVTS().getParameter("lite_block");
            lite.setValueNotifyingHost(lite.convertTo0to1(3.f));
            if (!processor.loadCircuitFromFile(amp) || !processor.slot(1).loadCircuitFromFile(drive)
                || !waitForBenchmarkPlan(processor, block, midi, true) || !waitForBenchmarkPlan(processor.slot(1), block, midi, true))
                return;
            processor.timerCallback();
            processor.chainStall_ = [](int, int, bool claimed) {
                const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
                for (bool counted = false; claimed && hold.load() && std::chrono::steady_clock::now() < until; counted = true) {
                    stalls += !counted;
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                }
            };
            for (int b = 0; b < blocks; ++b) {
                for (int ch = 0; ch < 2; ++ch)
                    block.copyFrom(ch, 0, clip, 0, b * 128, 128);
                hold = holding && b >= held && b < held + heldBlocks;
                const auto start = std::chrono::steady_clock::now();
                processor.processBlock(block, midi);
                if (b >= held && b < held + heldBlocks)
                    slowestMs = std::max(slowestMs, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
                out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
            }
            hold = false;
        }).join();
        return realtime ? out : std::vector<float>{1.f};
    };
    double freeMs = 0., heldMs = 0.;
    const auto free = render(false, freeMs), heldOut = render(true, heldMs);
    if (free.size() == 1 || heldOut.size() == 1) {
        std::printf("no realtime priority, so no worker takes a stage\n");
        return 77;
    }
    if (free.size() != static_cast<size_t>(clip.getNumSamples()) || heldOut.size() != free.size())
        return 1;
    const auto rms = [](const std::vector<float>& x, int b) {
        return std::sqrt(std::transform_reduce(x.begin() + b * 128, x.begin() + (b + 1) * 128, 0.f, std::plus<>(), [](float v) { return v * v; }) / 128.f);
    };
    float worst = 1.f;
    for (int b = held; b < held + 2 * heldBlocks; ++b)
        if (rms(free, b) > 1e-4f)
            worst = std::min(worst, std::min(rms(heldOut, b) / rms(free, b), rms(free, b) / std::max(rms(heldOut, b), 1e-9f)));
    std::printf("workers held %d times, slowest held callback %.2f ms (unheld %.2f), quietest held block vs unheld %.2f\n",
                stalls.load(), heldMs, freeMs, worst);
    return heldMs < 20. && worst > .5f ? 0 : 1;
}
} // namespace livewdf

// A drive pedal plays Full, its stand-in and its Lite at the same latency in every oversampling setting.
static bool checkLiteLatency(const juce::File& pedalFile, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(1, 300 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    const auto render = [&](int oversampling, float lite, bool standIn) {
        livewdf::LiveWDFPluginProcessor processor;
        for (const auto* id : {"solve_quality", "compiled_preview"})
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
        for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(lite);
        setOversampling(processor, oversampling);
        processor.timedFallback_ = false;
        processor.forcedFallback_ = [standIn](int) { return standIn; };
        processor.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        std::vector<float> out;
        bool ready = processor.loadCircuitFromFile(pedalFile) && livewdf::waitForBenchmarkPlan(processor, block, midi, true);
        for (int at = 0; ready && at < clip.getNumSamples(); at += 128) {
            for (int ch = 0; ch < 2; ++ch)
                block.copyFrom(ch, 0, clip, 0, at, 128);
            processor.processBlock(block, midi);
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        return out;
    };
    // How many samples b lags a, from the cross-correlation's peak past the warm-up.
    const auto lag = [](const std::vector<float>& a, const std::vector<float>& b) {
        int best = 0;
        double peak = -1e30;
        for (int l = -32; l <= 32; ++l) {
            double sum = 0.;
            for (int n = 100 * 128; n < 290 * 128; ++n)
                sum += a[static_cast<size_t>(n)] * b[static_cast<size_t>(n + l)];
            std::tie(peak, best) = sum > peak ? std::pair{sum, l} : std::pair{peak, best};
        }
        return best;
    };
    bool aligned = true;
    for (int oversampling = 0; oversampling < 6; ++oversampling) {
        const auto full = render(oversampling, 0.f, false), standIn = render(oversampling, 0.f, true), lite = render(oversampling, 1.f, false);
        if (full.size() != static_cast<size_t>(clip.getNumSamples()) || lite.size() != full.size() || standIn.size() != full.size())
            return false;
        const int liteLag = lag(full, lite), standInLag = lag(full, standIn);
        std::printf("oversampling %d: stand-in %d and Lite %d samples after Full\n", oversampling, standInLag, liteLag);
        aligned &= std::abs(liteLag) <= 1 && std::abs(standInLag) <= 1;
    }
    return aligned;
}

// A card whose document asks for 2x plays Accurate at the chain's 1x as at the chain's 2x, and Preview at 1x with the warp undone.
static bool checkCardOversampling(const juce::File& cardFile, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(1, 100 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    juce::AudioBuffer<float> tone(1, clip.getNumSamples());
    for (int i = 0; i < tone.getNumSamples(); ++i)
        tone.setSample(0, i, .003f * static_cast<float>(std::sin(2. * std::numbers::pi * 20000. * i / kSampleRate)));
    const auto render = [&](int oversampling, float card, float preview, bool withTone = false) {
        const auto& in = withTone ? tone : clip;
        livewdf::LiveWDFPluginProcessor processor;
        for (const auto* id : {"solve_quality", "compiled_preview"})
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(preview);
        for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
        setOversampling(processor, oversampling);
        auto& own = *processor.getAPVTS().getParameter("card_oversampling");
        own.setValueNotifyingHost(own.convertTo0to1(card));
        processor.timedFallback_ = false;
        processor.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        std::vector<float> out;
        const bool ready = processor.loadCircuitFromFile(cardFile) && livewdf::waitForBenchmarkPlan(processor, block, midi, preview > .5f);
        for (int at = 0; ready && at < in.getNumSamples(); at += 128) {
            for (int ch = 0; ch < 2; ++ch)
                block.copyFrom(ch, 0, in, 0, at, 128);
            processor.processBlock(block, midi);
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        return out;
    };
    const auto card = render(0, 0.f, 0.f), chain = render(1, 1.f, 0.f), before = render(0, 1.f, 0.f);
    const auto apart = [](const std::vector<float>& one, const std::vector<float>& other) {
        double peak = 0., residue = 0.;
        for (size_t i = 0; i < one.size() && i < other.size(); ++i)
            peak = std::max(peak, std::abs(double(one[i]))), residue = std::max(residue, std::abs(double(one[i]) - other[i]));
        return residue / std::max(peak, 1e-12);
    };
    // Preview's Card plays 1x with the warp undone, so its top end is the 4x one.
    const auto level = [](const std::vector<float>& y) {
        std::complex<double> sum;
        for (size_t i = y.size() / 2; i < y.size(); ++i)
            sum += double(y[i]) * std::polar(1., -2. * std::numbers::pi * 20000. * static_cast<double>(i) / kSampleRate);
        return 20. * std::log10(std::abs(sum) + 1e-30);
    };
    const double fine = level(render(0, 3.f, 1.f, true));
    const double corrected = level(render(0, 0.f, 1.f, true)) - fine, plain = level(render(0, 1.f, 1.f, true)) - fine;
    std::printf("card 2x vs chain 2x residue %.3g, vs card 1x %.3g of peak; Preview 20 kHz against 4x: card %.2f dB, 1x %.2f dB\n",
                apart(card, chain), apart(card, before), corrected, plain);
    return card.size() == static_cast<size_t>(clip.getNumSamples()) && chain.size() == card.size() && apart(card, chain) < 1e-5 && apart(card, before) > 1e-3
        && std::abs(corrected) < .1 && std::abs(plain) > 1.;
}

// An EQ's output stage behind a switch's open throw is still in series: on Lite it clips there, as loud as Full at max boost.
static bool checkEqLiteClip(const juce::File& eqFile) {
    const auto play = [&](float lite) {
        livewdf::LiveWDFPluginProcessor eq;
        auto& parameters = eq.getAPVTS();
        eq.setNonRealtime(true);
        for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
            parameters.getParameter(id)->setValueNotifyingHost(id == std::string("lite_eqs") ? lite : 0.f);
        eq.prepareToPlay(kSampleRate, 128);
        if (!eq.loadCircuitFromFile(eqFile))
            return -200.;
        for (size_t knob = 0; knob < eq.getPotGroups().size(); ++knob)
            parameters.getParameter(eq.potParameterId(static_cast<int>(knob)))->setValueNotifyingHost(1.f);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        double power = 0.;
        for (int at = 0; at < 200 * 128; at += 128) {
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .5f * std::sin(juce::MathConstants<float>::twoPi * 100.f * static_cast<float>(at + i) / static_cast<float>(kSampleRate)));
            eq.processBlock(block, midi);
            for (int i = 0; at >= 160 * 128 && i < 128; ++i)
                power += block.getSample(0, i) * block.getSample(0, i);
        }
        return eq.lastError().empty() ? 10. * std::log10(power / (40. * 128.)) : -200.;
    };
    const double full = play(0.f), lite = play(1.f);
    std::printf("EQ at max boost: Full %.2f dB, Lite %.2f dB\n", full, lite);
    return full > -100. && std::abs(lite - full) < 1.;
}

static bool checkEqLiteFailedMove(const juce::File& eqFile) {
    auto play = [&, midi = juce::MidiBuffer()](float lite, int moveAt) mutable {
        livewdf::LiveWDFPluginProcessor eq;
        const auto set = [&](const char* id, float value) { auto* p = eq.getAPVTS().getParameter(id); p->setValueNotifyingHost(p->convertTo0to1(value)); };
        eq.setNonRealtime(true), set("lite_eqs", lite), set("export_4x", 0.f), set("oversampling", 0.f);
        set("accurate_export", 0.f), set("solve_quality", 1.f), set("compiled_preview", 1.f);
        eq.prepareToPlay(kSampleRate, 128);
        eq.loadCircuitFromFile(eqFile);
        set("pot_0", 1.f), set("pot_2", 1.f), set("pot_1", 0.f);
        juce::AudioBuffer<float> block(2, 128);
        for (int at = 0; at < 1500; ++at) {
            if (at == moveAt) set("pot_3", 0.f);
            for (int i = 0; i < 256; ++i) block.setSample(i / 128, i % 128, static_cast<float>(.2 * (std::sin(.013 * (128 * at + i % 128)) + std::sin(.13 * (128 * at + i % 128)))));
            eq.processBlock(block, midi);
        }
        return std::pair{eq.lastError().empty(), juce::Decibels::gainToDecibels(block.getRMSLevel(0, 0, 128))};
    };
    // Whether this setting derives is a rounding edge (it fails on x86-64, not on arm64), so the move must end where a start
    // there ends: on Full with the failure reported, or on that same Lite.
    const auto [movedLite, moved] = play(2.f, 375);
    const auto [freshLite, fresh] = play(2.f, 0);
    return movedLite == freshLite && std::abs(moved - (movedLite ? fresh : play(0.f, 0).second)) < 1.f;
}

// A modulation pedal switched to Lite mid-play takes over without a reload, follows the Rate turned just before, and comes
// back to Full. In stereo (the right input lagging the left by 5 ms) each channel's Lite follows that channel's Full.
namespace livewdf {
bool checkModulationLite(const juce::File& pedalFile) {
    constexpr int second = static_cast<int>(kSampleRate);
    const auto play = [&](bool lite, bool stereo) {
        livewdf::LiveWDFPluginProcessor pedal(false);
        pedal.timedFallback_ = false;
        pedal.forcedFallback_ = [](int) { return false; };  // the fallback's delay, never a miss
        auto& parameters = pedal.getAPVTS();
        parameters.getParameter("lite_modulation")->setValueNotifyingHost(0.f);
        parameters.getParameter("stereo")->setValueNotifyingHost(stereo ? 1.f : 0.f);
        pedal.prepareToPlay(kSampleRate, 128);
        std::array<std::vector<float>, 2> out;
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!pedal.loadCircuitFromFile(pedalFile) || !livewdf::waitForBenchmarkPlan(pedal, block, midi, true))
            return out;
        parameters.getParameter("pot_0")->setValueNotifyingHost(1.f);
        for (int at = 0; at < 5 * second; at += 128) {
            if (lite && (at == second || at == 2 * second))
                parameters.getParameter("lite_modulation")->setValueNotifyingHost(at == second ? 1.f : 0.f);
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .05f * (std::sin(.0144f * static_cast<float>(at + i - 240 * ch)) + std::sin(.0216f * static_cast<float>(at + i - 240 * ch))));
            pedal.processBlock(block, midi);
            for (int ch = 0; ch < 2; ++ch)
                out[static_cast<size_t>(ch)].insert(out[static_cast<size_t>(ch)].end(), block.getReadPointer(ch), block.getReadPointer(ch) + 128);
        }
        return out;
    };
    const auto full = play(false, false), lite = play(true, false), stereoFull = play(false, true), stereoLite = play(true, true);
    if (full[0].empty() || full[0].size() != lite[0].size() || stereoFull[1].size() != stereoLite[1].size())
        return false;
    const auto db = [](const std::vector<float>& a, const std::vector<float>& b, int from) {
        double power = 0., difference = 0.;
        for (size_t i = static_cast<size_t>(from); i < static_cast<size_t>(from + second / 2); ++i) {
            power += b[i] * b[i];
            difference += (a[i] - b[i]) * (a[i] - b[i]);
        }
        return 10. * std::log10(difference / power);
    };
    const auto follows = [&](const std::vector<float>& lite, const std::vector<float>& full) {
        const double inLite = db(lite, full, 3 * second / 2), back = db(lite, full, 9 * second / 2);
        std::printf("modulation Lite vs Full: %.1f dB in Lite, %.1f dB back in Full\n", inLite, back);
        return inLite < -10. && inLite > -80. && back < -30.;
    };
    return follows(lite[0], full[0]) & follows(stereoLite[0], stereoFull[0]) & follows(stereoLite[1], stereoFull[1]);
}

// The Small Stone's bypass is inside its fitted Lite and plays Full while moved; Color is conditioned and stays Lite.
bool checkLiteSwitchMoves(const juce::File& pedalFile) {
    livewdf::LiveWDFPluginProcessor pedal(false);
    pedal.getAPVTS().getParameter("lite_modulation")->setValueNotifyingHost(1.f);
    pedal.prepareToPlay(kSampleRate, 128);
    if (!pedal.loadCircuitFromFile(pedalFile))
        return false;
    const auto groups = pedal.getSwitchGroups();
    const auto liteWhileMoved = [&](const std::string& name) {
        const int index = static_cast<int>(std::ranges::find(groups, name, &wdf::LiveControlGroup::name) - groups.begin());
        const int drawn = pedal.getSwitchGroupPosition(index);
        pedal.setSwitchGroupPosition(index, 1 - drawn);
        pedal.applyPendingCircuitOptions();
        const bool lite = pedal.litePlaying();
        pedal.setSwitchGroupPosition(index, drawn);
        pedal.applyPendingCircuitOptions();
        return lite && pedal.litePlaying();
    };
    return pedal.litePlaying() && !liteWhileMoved("Effect / Bypass") && liteWhileMoved("Color") && pedal.litePlaying();
}

// A throw on Full re-arms the fallback with the Lite fitted at the new throws: the Triple Rectifier's Red Lites on Red, its
// Orange ones back on Orange, the Red ones from a preset on Red, none with the Red power Lite taken out, where the block
// offers only the preamp's, and with only the Red Lites in the document those on Red and none on Orange.
bool checkLiteFittedSwitch(const juce::File& ampFile) {
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(ampFile.getFullPathName().toStdString(), doc, error))
        return false;
    const auto onRed = [](const wdf::LiveWDFDocument& sheet, bool red) {
        LiveWDFPluginProcessor amp(false);
        amp.prepareToPlay(kSampleRate, 128);
        if (!amp.loadCircuitDocument(sheet))
            return std::string("not loaded");
        const auto groups = amp.getSwitchGroups();
        const int index = static_cast<int>(std::ranges::find(groups, "RED", &wdf::LiveControlGroup::name) - groups.begin());
        amp.setSwitchGroupPosition(index, 1);
        amp.applyPendingCircuitOptions();
        if (!red) {
            amp.setSwitchGroupPosition(index, 0);
            amp.applyPendingCircuitOptions();
        }
        return std::to_string(amp.liteFitted()) + (amp.profileLoaded_ ? " armed " : " none ") + amp.litePick_;
    };
    auto noRedPower = doc;
    std::erase_if(noRedPower.profileSections, [](const wdf::ProfileSection& s) { return s.type == "power-amp" && !s.when.empty(); });
    auto onlyRed = doc;
    std::erase_if(onlyRed.profileSections, [](const wdf::ProfileSection& s) { return s.when.empty(); });
    onlyRed.powerAmpProfile.clear();
    const auto red = onRed(doc, true), orange = onRed(doc, false), none = onRed(noRedPower, true);
    const auto onlyOnRed = onRed(onlyRed, true), onlyOnOrange = onRed(onlyRed, false);
    LiveWDFPluginProcessor rig(false);
    rig.prepareToPlay(kSampleRate, 128);
    const bool korn = rig.rigPresetLoad(ampFile.getParentDirectory().getSiblingFile("rigs/Korn.rig"))();
    rig.applyPendingCircuitOptions();
    const auto preset = std::to_string(korn) + (rig.profileLoaded_ ? " armed " : " none ") + rig.litePick_;
    std::printf("Red: %s\nOrange: %s\nRed without its power Lite: %s\nKorn preset: %s\nOnly Red Lites, Red: %s\nOnly Red Lites, Orange: %s\n",
                red.c_str(), orange.c_str(), none.c_str(), preset.c_str(), onlyOnRed.c_str(), onlyOnOrange.c_str());
    return red == "7 armed mesa-boogie-triple-rectifier-red-1.json1mesa-boogie-triple-rectifier-red-1-preamp.json1"
        && preset == "1 armed mesa-boogie-triple-rectifier-red-1.json1mesa-boogie-triple-rectifier-red-1-preamp.json1"
        && onlyOnRed == red && onlyOnOrange == "0 none "
        && orange == "7 armed mesa-boogie-triple-rectifier.json1mesa-boogie-triple-rectifier-preamp.json1"
        && none == "6 none mesa-boogie-triple-rectifier.json0mesa-boogie-triple-rectifier-red-1-preamp.json1";
}
} // namespace livewdf

// A delay's first echo of a burst played on Full still comes when it switches to Lite before the echo is due.
namespace livewdf {
bool checkBbdHandover(const juce::File& pedalFile) {
    constexpr int burst = 188 * 128, switchAt = burst + 1280, from = burst + 13000, to = burst + 17000;
    const auto play = [&](bool lite) {
        livewdf::LiveWDFPluginProcessor pedal(false);
        pedal.timedFallback_ = false;
        pedal.forcedFallback_ = [](int) { return false; };
        pedal.getAPVTS().getParameter("lite_modulation")->setValueNotifyingHost(0.f);
        pedal.getAPVTS().getParameter("stereo")->setValueNotifyingHost(0.f);
        pedal.prepareToPlay(kSampleRate, 128);
        std::vector<float> out;
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!pedal.loadCircuitFromFile(pedalFile) || !livewdf::waitForBenchmarkPlan(pedal, block, midi, true))
            return out;
        for (int at = 0; at < to; at += 128) {
            if (lite && at == switchAt)
                pedal.getAPVTS().getParameter("lite_modulation")->setValueNotifyingHost(1.f);
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, at + i >= burst && at + i < burst + 480 ? .3f * std::sin(.13f * static_cast<float>(at + i)) : 0.f);
            pedal.processBlock(block, midi);
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        return out;
    };
    const auto full = play(false), lite = play(true);
    if (full.size() != lite.size() || full.empty())
        return false;
    double power = 0., litePower = 0., difference = 0.;
    for (int i = from; i < to; ++i) {
        power += full[static_cast<size_t>(i)] * full[static_cast<size_t>(i)];
        litePower += lite[static_cast<size_t>(i)] * lite[static_cast<size_t>(i)];
        difference += (lite[static_cast<size_t>(i)] - full[static_cast<size_t>(i)]) * (lite[static_cast<size_t>(i)] - full[static_cast<size_t>(i)]);
    }
    const double level = 10. * std::log10(litePower / power), left = 10. * std::log10(difference / power);
    std::printf("first echo after switching to Lite: level %+.1f dB, difference %.1f dB re Full\n", level, left);
    return std::abs(level) < 3. && left < -6.;
}
} // namespace livewdf

// A knob curve given at 17 points plays as the same taper given at 5.
static bool checkKnobCurveLength() {
    const auto profile = [](const std::string& curve) {
        return R"({"branches": 1, "kernel_size": 1, "num_layers": 1, "knobs": [{"name": "Gain", "default": 0.5, "curve": [)" + curve
            + R"(]}], "layers": [{"layer_mode": "biquad", "branch_gain": [1], "branch_bias": [0], "fir_taps": [[1]],
                "biquad_sections": [{"type": "peak", "freq_hz": 1000, "q": 0.7, "knob_gain_db": [24]}]}]})";
    };
    livewdf::SuperSimplePowerAmp five, seventeen;
    if (!five.load(profile("0, 0.25, 0.5, 0.75, 1")) || !seventeen.load(profile(
            "0, 0.0625, 0.125, 0.1875, 0.25, 0.3125, 0.375, 0.4375, 0.5, 0.5625, 0.625, 0.6875, 0.75, 0.8125, 0.875, 0.9375, 1")))
        return false;
    std::vector<float> expected(4800), actual(4800);
    for (size_t i = 0; i < expected.size(); ++i)
        expected[i] = actual[i] = .1f * std::sin(juce::MathConstants<float>::twoPi * 1000.f * static_cast<float>(i) / static_cast<float>(kSampleRate));
    five.setKnob(0, .3f);
    seventeen.setKnob(0, .3f);
    five.process(expected.data(), 4800);
    seventeen.process(actual.data(), 4800);
    float worst = 0.f;
    for (size_t i = 0; i < expected.size(); ++i)
        worst = std::max(worst, std::abs(expected[i] - actual[i]));
    std::printf("knob curve 5 vs 17 points: worst difference %g of the input peak\n", worst / .1f);
    return worst <= 1e-6f;
}

// The rect stage plays its closed form, and with no diode gain it passes the input bit for bit.
static bool checkLiteRectifier() {
    const auto profile = [](const char* rect) {
        return std::string(R"({"branches": 1, "kernel_size": 1, "num_layers": 1, "layers": [{"layer_mode": "rect",
            "branch_gain": [1], "branch_bias": [0], "fir_taps": [[1]], "rect": [)") + rect + "]}]}";
    };
    const double gp = 2.05, gn = 2.05, tp = .615e-3, tn = -.615e-3, w = 8.1e-3;
    const auto k = [w](double u) { return .5 * (u + std::sqrt(u * u + w * w)); };
    livewdf::SuperSimplePowerAmp diodes, identity;
    if (!diodes.load(profile("2.05, 2.05, 0.000615, -0.000615, 0.0081, 0")) || !identity.load(profile("0, 0, 0, 0, 0.0081, 1")))
        return false;
    bool ok = true;
    for (const double level : {1e-3, 1e-2, 1e-1}) {
        std::vector<float> samples(4800);
        for (size_t i = 0; i < samples.size(); ++i)
            samples[i] = static_cast<float>(
                level * std::sin(juce::MathConstants<double>::twoPi * 330. * static_cast<double>(i) / kSampleRate));
        auto played = samples, passed = samples;
        diodes.process(played.data(), static_cast<int>(played.size()));
        identity.process(passed.data(), static_cast<int>(passed.size()));
        double worst = 0., peak = 0.;
        for (size_t i = 0; i < samples.size(); ++i) {
            const double x = samples[i], y = gp * (k(x - tp) - k(-tp)) + gn * (k(-x - tn) - k(-tn));
            worst = std::max(worst, std::abs(played[i] - y));
            peak = std::max(peak, std::abs(y));
        }
        std::printf("rect at %g: worst %g of the output peak\n", level, worst / peak);
        ok = ok && worst <= 2e-5 * peak && passed == samples;
    }
    return ok;
}

// A session from before the chain restores as the amp alone, even over a chain that held a pedal.
static bool checkAmpOnlySession(const juce::File& amp, const juce::File& pedal) {
    const auto render = [](livewdf::LiveWDFPluginProcessor& processor) {
        processor.timedFallback_ = false;
        processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(0.f);
        processor.prepareToPlay(48000., 128);
        juce::AudioBuffer<float> result(2, 9600);
        for (int i = 0; i < result.getNumSamples(); ++i)
            for (int ch = 0; ch < 2; ++ch)
                result.setSample(ch, i, 0.3f * std::sin(0.06f * static_cast<float>(i)));
        juce::MidiBuffer midi;
        for (int offset = 0; offset < result.getNumSamples(); offset += 128) {
            juce::AudioBuffer<float> block(result.getArrayOfWritePointers(), 2, offset, 128);
            processor.processBlock(block, midi);
        }
        return result;
    };
    livewdf::LiveWDFPluginProcessor ampOnly(false), restored(false);
    juce::MemoryBlock saved;
    if (!ampOnly.loadCircuitFromFile(amp) || !restored.slot(1).loadCircuitFromFile(pedal))
        return false;
    ampOnly.getStateInformation(saved);
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    const auto expected = render(ampOnly), actual = render(restored);
    for (int ch = 0; ch < 2; ++ch)
        if (!std::equal(expected.getReadPointer(ch), expected.getReadPointer(ch) + expected.getNumSamples(), actual.getReadPointer(ch))) {
            std::fprintf(stderr, "restored session differs from the amp alone\n");
            return false;
        }
    return true;
}

/// A session saved on a card since merged or renamed opens the new card at the position its old file stood for, or
/// with `toggle` (an old switch that was on) at the position that toggle picked.
static bool checkMergedSession(const juce::File& merged, const juce::String& old, const juce::String& group, int position,
                               const juce::String& toggle) {
    livewdf::LiveWDFPluginProcessor saved(false), restored(false);
    juce::MemoryBlock state;
    if (!saved.loadCircuitFromFile(merged))
        return false;
    saved.getStateInformation(state);
    auto xml = juce::AudioProcessor::getXmlFromBinary(state.getData(), static_cast<int>(state.getSize()));
    xml->setAttribute("livewdf_file", old);
    if (toggle.isNotEmpty()) {
        wdf::LiveWDFDocument doc;
        std::string error;
        if (!wdf::LiveWDFDocument::fromJson(xml->getStringAttribute("livewdf_json").toStdString(), doc, error))
            return false;
        std::erase_if(doc.components, [&](const auto& part) {
            return part.properties.contains("label") && part.properties.at("label") == group.toStdString();
        });
        auto& onToggle = doc.components.emplace_back();
        onToggle.id = toggle.toStdString();
        onToggle.type = "switch_res";
        onToggle.properties["select"] = "1";
        xml->setAttribute("livewdf_json", juce::String(doc.toJson()));
    }
    juce::AudioProcessor::copyXmlToBinary(*xml, state);
    restored.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
    const auto groups = restored.getSwitchGroups();
    const auto found = std::ranges::find(groups, group.toStdString(), &wdf::LiveControlGroup::name);
    if (restored.getCurrentCircuitFile().getFileName() != merged.getFileName() || found == groups.end()
        || restored.getSwitchGroupPosition(static_cast<int>(found - groups.begin())) != position) {
        std::fprintf(stderr, "a session of %s does not open %s at %s %d\n", old.toRawUTF8(),
                     merged.getFileName().toRawUTF8(), group.toRawUTF8(), position);
        return false;
    }
    return true;
}

static bool checkOutputEffectsState() {
    constexpr double sampleRate = 48000.0;
    constexpr int blockSize = 128;
    constexpr int echoSample = 12000;
    constexpr int lateSample = 3000;
    const auto render = [=](livewdf::LiveWDFPluginProcessor& processor) {
        juce::AudioBuffer<float> result(2, 2 * echoSample + blockSize);
        result.clear();
        result.setSample(0, 0, 0.25f);
        result.setSample(1, 0, 0.25f);
        juce::MidiBuffer midi;
        for (int offset = 0; offset < result.getNumSamples(); offset += blockSize) {
            juce::AudioBuffer<float> block(result.getArrayOfWritePointers(), 2, offset,
                std::min(blockSize, result.getNumSamples() - offset));
            processor.processBlock(block, midi);
        }
        return result;
    };

    juce::MemoryBlock saved;
    juce::String irName;
    {
        juce::TemporaryFile file(".wav");
        irName = file.getFile().getFileName();
        juce::AudioBuffer<float> ir(2, lateSample + 2);
        ir.clear();
        ir.setSample(0, 0, 0.5f);
        ir.setSample(1, 0, 0.5f);
        ir.setSample(0, lateSample, 0.25f);
        ir.setSample(1, lateSample + 1, 0.25f);
        juce::WavAudioFormat format;
        std::unique_ptr<juce::OutputStream> stream = file.getFile().createOutputStream();
        auto writer = format.createWriterFor(stream, juce::AudioFormatWriterOptions{}
            .withSampleRate(sampleRate).withNumChannels(2).withBitsPerSample(24));
        if (!writer || !writer->writeFromAudioSampleBuffer(ir, 0, ir.getNumSamples()))
            return false;
        writer.reset();

        livewdf::LiveWDFPluginProcessor source(false);
        if (!source.loadOutputImpulse(false, file.getFile()) || !source.loadOutputImpulse(true, file.getFile()))
            return false;
        source.getAPVTS().getParameter("cab_enabled")->setValueNotifyingHost(1.0f);
        source.getAPVTS().getParameter("reverb_mix")->setValueNotifyingHost(1.0f);
        source.getStateInformation(saved);
    }
    auto old = juce::ValueTree::fromXml(*juce::AudioProcessor::getXmlFromBinary(saved.getData(), static_cast<int>(saved.getSize())));
    for (const auto* id : {"output_master", "reverb_size", "reverb_predelay", "circuit_bypass"})
        old.removeChild(old.getChildWithProperty("id", id), nullptr);
    juce::AudioProcessor::copyXmlToBinary(*old.createXml(), saved);
    livewdf::LiveWDFPluginProcessor restored(false);
    restored.getAPVTS().getParameter("circuit_bypass")->setValueNotifyingHost(1.0f);
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    restored.setNonRealtime(true);
    restored.prepareToPlay(sampleRate, blockSize);
    const auto audio = render(restored);
    const auto close = [](float value, float expected) { return std::abs(value - expected) < 1e-5f; };
    // A user cab plays at its loudness makeup, and a session saved with it restores to the same sound.
    const float makeup = audio.getSample(0, 0) / 0.1875f;
    juce::MemoryBlock again;
    restored.getStateInformation(again);
    livewdf::LiveWDFPluginProcessor reopened(false);
    reopened.setStateInformation(again.getData(), static_cast<int>(again.getSize()));
    reopened.setNonRealtime(true);
    reopened.prepareToPlay(sampleRate, blockSize);
    const auto same = render(reopened);
    const bool customRestored = restored.getAPVTS().getRawParameterValue("circuit_bypass")->load() < 0.5f
        && restored.outputImpulseName(false) == irName && restored.outputImpulseName(true) == irName
        && restored.getTailLengthSeconds() > 0.0 && restored.getLatencySamples() == 0
        && makeup > 1.f && close(same.getSample(0, 0), audio.getSample(0, 0))
        && close(audio.getSample(0, lateSample), 0.125f * makeup)
        && close(audio.getSample(1, lateSample), 0.0f)
        && close(audio.getSample(1, lateSample + 1), 0.125f * makeup)
        && close(audio.getSample(0, 2 * lateSample), 0.015625f * makeup);
    if (!customRestored)
        return false;

    restored.resetOutputImpulse(true);
    restored.getAPVTS().getParameter("cab_enabled")->setValueNotifyingHost(0.0f);
    const auto hall = render(restored);
    const auto* wet = hall.getReadPointer(0);
    return close(wet[0], 0.25f) && std::any_of(wet + 1, wet + hall.getNumSamples(),
        [](float sample) { return std::abs(sample) > 1e-4f; });
}

static bool checkOutputEffectControls() {
    constexpr double rate = 48000.0;
    constexpr int blockSize = 128;
    constexpr int frames = 22000;
    constexpr int echoDelay = 3840;
    constexpr int preDelay = 2400;
    constexpr int onset = 4800;
    constexpr int reflection = 6000;
    constexpr int late = 12000;

    using Processor = livewdf::LiveWDFPluginProcessor;
    const auto set = [](Processor& processor, const char* id, float value) {
        auto& parameter = *processor.getAPVTS().getParameter(id);
        parameter.setValueNotifyingHost(parameter.convertTo0to1(value));
    };
    const auto render = [=](Processor& processor) {
        juce::AudioBuffer<float> output(2, frames);
        output.clear();
        for (int channel = 0; channel < output.getNumChannels(); ++channel)
            output.setSample(channel, 0, 0.25f);
        juce::MidiBuffer midi;
        for (int offset = 0; offset < frames; offset += blockSize) {
            juce::AudioBuffer<float> block(output.getArrayOfWritePointers(), 2, offset,
                                           std::min(blockSize, frames - offset));
            processor.processBlock(block, midi);
        }
        return output;
    };
    const auto close = [](float value, float expected) { return std::abs(value - expected) < 1.e-5f; };

    // A session from before the echo was a Delay slot device plays it there, as it played on its own.
    Processor echo(false);
    echo.setNonRealtime(true);
    set(echo, "output_master", 0.0f);
    {
        juce::MemoryBlock old;
        echo.getStateInformation(old);
        auto xml = juce::AudioProcessor::getXmlFromBinary(old.getData(), static_cast<int>(old.getSize()));
        xml->removeAttribute("chain_order");
        for (const auto& [id, value] : {std::pair{"echo_mix", 100.0}, std::pair{"echo_delay", 80.0}, std::pair{"echo_feedback", 55.0}}) {
            auto* parameter = xml->createNewChildElement("PARAM");
            parameter->setAttribute("id", id);
            parameter->setAttribute("value", value);
        }
        juce::AudioProcessor::copyXmlToBinary(*xml, old);
        if (livewdf::FactorySchematics::ensureInstalled().failed())
            return false;
        echo.setStateInformation(old.getData(), static_cast<int>(old.getSize()));
    }
    echo.prepareToPlay(rate, blockSize);
    const auto repeats = render(echo);
    if (!close(repeats.getSample(0, 0), 0.25f) ||
        !close(repeats.getSample(0, echoDelay - 1), 0.0f) ||
        !close(repeats.getSample(0, echoDelay), 0.25f) ||
        !close(repeats.getSample(0, 2 * echoDelay), 0.1375f) ||
        !close(repeats.getSample(0, 3 * echoDelay), 0.075625f))
        return false;

    juce::MemoryBlock state;
    {
        juce::TemporaryFile file(".wav");
        juce::AudioBuffer<float> ir(1, late + 1000);
        ir.clear();
        ir.setSample(0, onset, 0.5f);
        ir.setSample(0, reflection, 0.25f);
        ir.setSample(0, late, 0.5f);
        juce::WavAudioFormat format;
        std::unique_ptr<juce::OutputStream> stream = file.getFile().createOutputStream();
        auto writer = format.createWriterFor(stream, juce::AudioFormatWriterOptions{}
            .withSampleRate(rate).withNumChannels(1).withBitsPerSample(24));
        if (!writer || !writer->writeFromAudioSampleBuffer(ir, 0, ir.getNumSamples()))
            return false;
        writer.reset();
        if (!echo.loadOutputImpulse(true, file.getFile()))
            return false;
        set(echo, "reverb_mix", 50.0f);
        set(echo, "reverb_predelay", 50.0f);
        set(echo, "reverb_size", 150.0f);
        echo.getStateInformation(state);
    }

    Processor room(false);
    room.setNonRealtime(true);
    room.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
    if (!close(room.getAPVTS().getRawParameterValue("reverb_size")->load(), 150.0f) ||
        !close(room.getAPVTS().getRawParameterValue("reverb_predelay")->load(), 50.0f))
        return false;
    set(room, "delay_bypass", 1.0f);
    room.prepareToPlay(rate, blockSize);
    const auto stretched = render(room);
    if (room.getLatencySamples() != 0 ||
        !close(stretched.getSample(0, 0), 0.25f) ||
        !close(stretched.getSample(0, onset), 0.0f) ||
        !close(stretched.getSample(0, onset + preDelay), 0.0625f) ||
        !close(stretched.getSample(0, reflection + preDelay), 0.03125f) ||
        !close(stretched.getSample(0, late + preDelay), 0.0f) ||
        !close(stretched.getSample(0, 16080), 0.0625f))
        return false;

    set(room, "reverb_size", 50.0f);
    const auto shortened = render(room);

#if defined(__GLIBC__)
    livewdf::OutputEffects live;
    live.prepare({rate, blockSize, 2}, 1.0f);
    live.applyReverbSize(1.5f, true);
    juce::AudioBuffer<float> scratch(2, blockSize);
    scratch.clear();
    const auto allocations = threadUsage().allocs;
    livewdf::OutputEffects::Settings settings;
    settings.echoLevel = settings.reverbLevel = 0.5f;
    settings.preDelayMs = 50.0f;
    for (int i = 0; i < 16; ++i)
        live.process(juce::dsp::AudioBlock<float>(scratch), settings, false);
    if (threadUsage().allocs != allocations)
        return false;
#endif

    return close(shortened.getSample(0, 0), 0.25f) &&
           close(shortened.getSample(0, onset + preDelay), 0.0625f) &&
           close(shortened.getSample(0, reflection + preDelay), 0.03125f) &&
           close(shortened.getSample(0, 12720), 0.0625f) &&
           close(shortened.getSample(0, 16080), 0.0f);
}

static bool checkFactoryOutputIrState(const juce::File& amp) {
    livewdf::LiveWDFPluginProcessor source;
    for (bool reverb : {false, true}) {
        for (const auto& preset : source.factoryOutputImpulses(reverb)) {
            if (!source.selectFactoryOutputImpulse(reverb, preset.id)
                || source.outputImpulseId(reverb) != preset.id
                || source.outputImpulseName(reverb) != preset.name) {
                std::fprintf(stderr, "Could not select bundled IR %s\n", preset.id);
                return false;
            }
        }
    }
    if (!source.loadCircuitFromFile(amp) || !source.reloadCircuit()
        || source.suggestedCabinetId() != "air-orange-ppc412-sm57"
        || !source.selectSuggestedCabinet()
        || !source.selectFactoryOutputImpulse(true, "spring-combo"))
        return false;

    juce::MemoryBlock saved;
    source.getStateInformation(saved);
    livewdf::LiveWDFPluginProcessor restored;
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    if (restored.outputImpulseId(false) != "air-orange-ppc412-sm57"
        || restored.outputImpulseId(true) != "spring-combo"
        || restored.suggestedCabinetId() != source.suggestedCabinetId()
        || !restored.cabinetFollowsSuggestion())
        return false;

    const auto champ = amp.getSiblingFile("Fender Tweed Champ 5F1.livewdf");
    if (!restored.loadCircuitFromFile(champ) || restored.outputImpulseId(false) != "air-champ-g8c-or57")
        return false;

    auto unnamed = restored.getDocumentSnapshot();
    unnamed.name = "Other Circuit";
    if (!restored.loadCircuitDocument(unnamed) || restored.outputImpulseId(false) != "air-champ-g8c-or57"
        || !restored.cabinetFollowsSuggestion()
        || !restored.loadCircuitFromFile(amp) || restored.outputImpulseId(false) != "air-orange-ppc412-sm57")
        return false;

    if (restored.outputImpulseId(true) != "spring-combo"
        || !restored.selectFactoryOutputImpulse(false, "air-v30-212-sm57")
        || restored.cabinetFollowsSuggestion()
        || !restored.loadCircuitFromFile(champ)
        || restored.outputImpulseId(false) != "air-v30-212-sm57")
        return false;

    juce::MemoryBlock retired;
    restored.getStateInformation(retired);
    auto xml = juce::AudioProcessor::getXmlFromBinary(retired.getData(), static_cast<int>(retired.getSize()));
    xml->setAttribute("cabinet_ir_factory", "jensen-e606");
    juce::AudioProcessor::copyXmlToBinary(*xml, retired);
    livewdf::LiveWDFPluginProcessor upgraded;
    upgraded.setStateInformation(retired.getData(), static_cast<int>(retired.getSize()));
    return upgraded.outputImpulseId(false) == "air-champ-g8c-or57";
}

static bool checkEmptyStart(const juce::File& amp) {
    livewdf::LiveWDFPluginProcessor fresh(false);
    fresh.setNonRealtime(true);
    fresh.prepareToPlay(48000.0, 256);
    juce::AudioBuffer<float> buffer(2, 256);
    juce::MidiBuffer midi;
    for (int block = 0; block < 4; ++block) {
        for (int i = 0; i < 256; ++i)
            for (int ch = 0; ch < 2; ++ch)
                buffer.setSample(ch, i, 0.5f * std::sin(0.05f * static_cast<float>(block * 256 + i)));
        auto input = buffer;
        fresh.processBlock(buffer, midi);
        for (int ch = 0; ch < 2; ++ch)
            for (int i = 0; i < 256; ++i)
                if (std::abs(buffer.getSample(ch, i) - input.getSample(ch, i)) > 1e-6f)
                    return false;
    }
    juce::MemoryBlock empty, withAmp;
    fresh.getStateInformation(empty);
    livewdf::LiveWDFPluginProcessor loaded;
    loaded.setStateInformation(empty.getData(), static_cast<int>(empty.getSize()));
    livewdf::LiveWDFPluginProcessor older;
    older.getStateInformation(withAmp);
    livewdf::LiveWDFPluginProcessor restored(false);
    restored.setStateInformation(withAmp.getData(), static_cast<int>(withAmp.getSize()));
    return !fresh.hasCircuit() && fresh.getLatencySamples() == 0 && !loaded.hasCircuit()
        && restored.hasCircuit() && restored.getCurrentCircuitFile().getFileName() == amp.getFileName();
}

static bool checkSingleLegPot() {
    wdf::Circuit circuit;
    circuit.addSrc("in", "0", 1.0);
    circuit.addPot("in", "out", "out", 100e3, .5, wdf::PotTaper::Linear, "Level");
    std::erase_if(circuit.res, [](const auto& resistor) { return resistor.name == "Level_2"; });
    circuit.addRes("out", "0", 10e3);
    wdf::Engine engine(circuit, 48000.0);
    engine.prepareLiveControls();
    const int leg = engine.resIndexByName("Level_1");
    const auto expected = wdf::Pot::resistances(100e3, .75, wdf::PotTaper::Linear).first;
    return leg >= 0 && engine.setLiveControls({{0, .75}}, {})
        && engine.resistors()[static_cast<size_t>(leg)].value == expected;
}

namespace {

int ok(bool passed) { return passed ? 0 : 1; }

const BenchCommand commands[] = {
    {"--check-output-effect-controls", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkOutputEffectControls()); }},
    {"--check-output-effects-state", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkOutputEffectsState()); }},
    {"--check-external-impedance-defaults", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkExternalImpedanceDefaults()); }},
    {"--check-rigs-load-on-phone-stack", false, 3, 3, [](const juce::File&, int, char** a) { return ok(checkRigsLoadOnPhoneStack(juce::File(a[2]))); }},
    {"--check-amp-cuts", false, 4, 4, [](const juce::File&, int, char** a) { return ok(livewdf::checkAmpCuts(juce::File(a[2]), juce::File(a[3]))); }},
    {"--check-single-leg-pot", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkSingleLegPot()); }},
    {"--check-knob-curve-length", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkKnobCurveLength()); }},
    {"--check-lite-rectifier", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkLiteRectifier()); }},
    {"--audit", true, 3, 3, [](const juce::File& f, int, char**) { return runAudit(f); }},
    {"--check-stereo-link", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkStereoLink(f)); }},
    {"--check-preview-pad", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkPreviewPad(f)); }},
    {"--check-live-preview-pot-motion", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLivePreviewPotMotion(f)); }},
    {"--check-live-preview-capture", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLivePreviewCapture(f)); }},
    {"--check-factory-output-irs", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkFactoryOutputIrState(f)); }},
    {"--check-empty-start", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEmptyStart(f)); }},
    {"--check-lite-chain-cut", true, 6, 6, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLiteChainCut(f, juce::File(a[3]), juce::File(a[4]), juce::File(a[5]))); }},
    {"--check-lite-replan", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLiteReplan(f, juce::File(a[3]))); }},
    {"--check-amp-only-session", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(checkAmpOnlySession(f, juce::File(a[3]))); }},
    {"--check-merged-session", true, 6, 7, [](const juce::File& f, int n, char** a) { return ok(checkMergedSession(f, a[3], a[4], std::atoi(a[5]), n == 7 ? a[6] : "")); }},
    {"--check-device-lite", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkDeviceLite(f)); }},
    {"--check-lite-rate", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkLiteRate(f)); }},
    {"--check-lite-no-adapt", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLiteNoAdapt(f, juce::File(a[3]))); }},
    {"--check-held-helper", true, 4, 4, [](const juce::File& f, int, char** a) { return livewdf::checkHeldHelper(f, juce::File(a[3])); }},
    {"--check-held-lite-stage", true, 5, 5, [](const juce::File& f, int, char** a) { return livewdf::checkHeldLiteStage(f, juce::File(a[3]), juce::File(a[4])); }},
    {"--check-device-fallback", true, 4, 5, [](const juce::File& f, int n, char** a) {
        return n == 5 && std::string_view(a[4]) != "--accurate" ? 1 : ok(livewdf::checkDeviceFallback(f, juce::File(a[3]), n == 5)); }},
    {"--check-card-oversampling", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(checkCardOversampling(f, juce::File(a[3]))); }},
    {"--check-lite-latency", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(checkLiteLatency(f, juce::File(a[3]))); }},
    {"--check-eq-lite-failed-move", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEqLiteFailedMove(f)); }},
    {"--check-eq-lite-clip", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEqLiteClip(f)); }},
    {"--check-modulation-lite", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkModulationLite(f)); }},
    {"--check-lite-switch-moves", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLiteSwitchMoves(f)); }},
    {"--check-lite-fitted-switch", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLiteFittedSwitch(f)); }},
    {"--check-bbd-handover", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkBbdHandover(f)); }},
    {"--check-power-amp", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkPowerAmp(f)); }},
    {"--check-keyed-gate", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkKeyedGate(f)); }},
    {"--check-power-amp-in", true, 5, 5, [](const juce::File& f, int, char** a) { return ok(livewdf::checkAmpJacks(f, juce::File(a[3]), juce::File(a[4]), false)); }},
    {"--check-loop-cables", true, 5, 5, [](const juce::File& f, int, char** a) { return ok(livewdf::checkAmpJacks(f, juce::File(a[3]), juce::File(a[4]), true)); }},
    {"--check-gain-reduction", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkGainReduction(f)); }},
    {"--check-dynamics-lite", true, 4, 5, [](const juce::File& f, int n, char** a) { return ok(livewdf::checkDynamicsLite(f, std::stod(a[3]), n == 5 ? a[4] : "")); }},
};

}  // namespace

std::span<const BenchCommand> checkCommands() { return commands; }
