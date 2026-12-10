// The direct engine beside the plugin: the audit and its references, the SPICE export, the probes, validation,
// wiring and sweep dumps, and the runtime facade check.
#include "Bench.h"

#include "source/VoiceLite.h"

#include "format/MidiCv.h"
#include "runtime/Runtime.h"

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

// An instrument has no audio input to compare, so it plays one held note in Accurate instead.
int auditInstrument(const juce::File& file) {
    std::printf("LiveWDF plugin audit  instrument  fs=%.0f Hz  circuit=%s\n", kSampleRate, file.getFileName().toRawUTF8());
    constexpr int blockSize = 128, noteOff = static_cast<int>(kSampleRate * 0.75);
    livewdf::LiveWDFPluginProcessor processor;
    selectMode(processor, BenchMode::Accurate);
    processor.prepareToPlay(kSampleRate, blockSize);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("  load failed: %s\n", processor.lastError().c_str());
        return 1;
    }
    juce::AudioBuffer<float> block(2, blockSize);
    juce::MidiBuffer midi;
    double peak = 0.0;
    bool finite = true;
    for (int start = 0; start < static_cast<int>(kSampleRate); start += blockSize) {
        block.clear();
        midi.clear();
        if (start == 0)
            midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
        if (start <= noteOff && noteOff < start + blockSize)
            midi.addEvent(juce::MidiMessage::noteOff(1, 60), noteOff - start);
        processor.processBlock(block, midi);
        for (int i = 0; i < blockSize; ++i) {
            finite = finite && std::isfinite(block.getSample(0, i));
            peak = std::max(peak, std::abs(static_cast<double>(block.getSample(0, i))));
        }
    }
    const long long rejects = processor.engineWork()[1];
    const bool pass = finite && rejects == 0 && peak > 1e-4 && peak < 4.0;
    std::printf("  note 60 held 0.75 s of 1 s: peak %.6f  rejects %lld  finite %s  %s\n", peak, rejects,
                finite ? "yes" : "no", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

int runAudit(const juce::File& file) {
    wdf::LiveWDFDocument doc;
    std::string error;
    if (wdf::LiveWDFDocument::loadFromFile(file.getFullPathName().toStdString(), doc, error) && doc.instrument)
        return auditInstrument(file);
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



// ==============================================================================
// SPICE export and probes (--spice, --probe, --plugin-probe)
//
// `doc.toCircuit()` is the exact flat circuit the engine solves. These modes
// write that same circuit as an ngspice netlist (quadric triode law, VCVS plus
// its output resistance), plus the engine's own DC and transient node values.
// `--plugin-probe` runs the real processor on the same 1 kHz / 1 mV sine.
// ==============================================================================

std::string spiceSafe(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (const unsigned char c : s)
        out += std::isalnum(c) ? static_cast<char>(c) : '_';
    return out.empty() ? std::string("x") : out;
}

std::string spiceNum(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return std::string(buf);
}

std::string spiceUnique(const std::string& base, std::set<std::string>& used) {
    std::string name = base;
    int n = 2;
    while (used.count(name) != 0)
        name = base + "_" + std::to_string(n++);
    used.insert(name);
    return name;
}

struct SpiceProbePlan {
    std::vector<std::string> nets;
    std::vector<int> engineIndex;  // -1 when the engine has no variable for the net
    int inputSrc = -1;
    std::string inputNet;
    std::string outputNet;
    double fullScale = 1.0;
};

SpiceProbePlan makeSpiceProbePlan(const wdf::LiveWDFDocument& doc, const wdf::Circuit& c,
                                  const wdf::Engine& engine) {
    SpiceProbePlan p;
    p.fullScale = doc.outputFullScaleVolts();
    p.outputNet = doc.outputNet();

    const std::string inputId = doc.inputId();
    for (size_t i = 0; i < c.src.size(); ++i) {
        if (!inputId.empty() && c.src[i].name == inputId) {
            p.inputSrc = static_cast<int>(i);
            break;
        }
    }
    if (p.inputSrc < 0) {
        for (size_t i = 0; i < c.src.size(); ++i) {
            if (c.src[i].name == "Vin" || c.src[i].name == "in" || c.src[i].ac != 0.0) {
                p.inputSrc = static_cast<int>(i);
                break;
            }
        }
    }
    if (p.inputSrc < 0 && !c.src.empty())
        p.inputSrc = 0;
    if (p.inputSrc >= 0)
        p.inputNet = c.src[static_cast<size_t>(p.inputSrc)].a;

    const auto add = [&](const std::string& net) {
        if (net.empty() || net == "0")
            return;
        if (std::find(p.nets.begin(), p.nets.end(), net) != p.nets.end())
            return;
        p.nets.push_back(net);
        p.engineIndex.push_back(engine.nodeIndex(net));
    };
    add(p.inputNet);
    add(p.outputNet);
    for (const auto& t : c.tri) {
        add(t.p);
        add(t.k);
        add(t.g);
        add(t.gi);
    }
    for (const auto& v : c.vcvs) {
        add(v.outA);
        add(v.inA);
        add(v.inB);
    }
    return p;
}

int runSpice(const juce::File& file, const std::string& outDir) {
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, 512);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("load failed: %s\n", std::string(processor.lastError()).c_str());
        return 1;
    }
    const auto& doc = processor.getCurrentDocument();

    wdf::Circuit c;
    try {
        c = wdf::circuitWithPortImpedances(doc);
    } catch (const std::exception& e) {
        std::printf("toCircuit failed: %s\n", e.what());
        return 1;
    }

    std::unique_ptr<wdf::Engine> engine;
    try {
        engine = std::make_unique<wdf::Engine>(c, kSampleRate);
    } catch (const std::exception& e) {
        std::printf("engine build failed: %s\n", e.what());
        return 1;
    }
    std::vector<double> dc, root;
    bool haveDc = false;
    try {
        engine->solveDc(dc, root);
        haveDc = true;
    } catch (const std::exception& e) {
        std::printf("spice: DC solve failed: %s\n", e.what());
    }

    const SpiceProbePlan plan = makeSpiceProbePlan(doc, c, *engine);

    const juce::File dir(outDir);
    const juce::Result made = dir.createDirectory();
    if (made.failed() && !dir.isDirectory()) {
        std::printf("spice: cannot create output directory %s\n", outDir.c_str());
        return 1;
    }

    const std::string cirPath = outDir + "/livewdf_preamp.cir";
    std::ofstream f(cirPath);
    if (!f) {
        std::printf("spice: cannot write %s\n", cirPath.c_str());
        return 1;
    }

    f << "* LiveWDF netlist extracted from " << file.getFileName().toRawUTF8() << "\n";
    f << ".title " << spiceSafe(file.getFileNameWithoutExtension().toRawUTF8()) << "\n";
    f << "* ngspice's adaptive trapezoidal run stalls on the 0.25 pF / 0.01 ohm node in\n";
    f << "* this document; Gear is used for the exported transient. The engine itself\n";
    f << "* integrates with trapezoidal at 48 kHz.\n";
    f << ".options method=gear maxord=2 reltol=1e-4 abstol=1e-9 vntol=1e-5 chgtol=1e-12 trtol=7\n";
    if (haveDc) {
        for (size_t i = 0; i < plan.nets.size(); ++i) {
            const int idx = plan.engineIndex[i];
            if (idx >= 0 && idx < static_cast<int>(dc.size()) && std::isfinite(dc[static_cast<size_t>(idx)]))
                f << ".nodeset v(" << plan.nets[i] << ")=" << spiceNum(dc[static_cast<size_t>(idx)]) << "\n";
            else if (plan.nets[i] == plan.inputNet)
                f << ".nodeset v(" << plan.nets[i] << ")=0\n";
        }
    }

    std::set<std::string> used;
    for (size_t i = 0; i < c.res.size(); ++i) {
        const auto& r = c.res[i];
        const std::string base = r.name.empty() ? ("R" + std::to_string(i)) : r.name;
        f << spiceUnique("R_" + spiceSafe(base), used) << " " << r.a << " " << r.b << " "
          << spiceNum(r.value) << "\n";
    }
    for (size_t i = 0; i < c.cap.size(); ++i) {
        const auto& e = c.cap[i];
        const std::string base = e.name.empty() ? ("C" + std::to_string(i)) : e.name;
        f << spiceUnique("C_" + spiceSafe(base), used) << " " << e.a << " " << e.b << " "
          << spiceNum(e.value) << "\n";
    }

    std::map<std::string, std::string> indNames;
    for (size_t i = 0; i < c.ind.size(); ++i) {
        const auto& e = c.ind[i];
        const std::string base = e.name.empty() ? ("L" + std::to_string(i)) : e.name;
        const std::string name = spiceUnique("L_" + spiceSafe(base), used);
        indNames[e.name] = name;
        f << name << " " << e.a << " " << e.b << " " << spiceNum(e.value) << "\n";
    }
    for (const auto& m : c.mutual) {
        std::vector<std::string> ls;
        for (const auto& n : m.indNames) {
            const auto it = indNames.find(n);
            if (it != indNames.end())
                ls.push_back(it->second);
        }
        if (ls.size() < 2)
            continue;
        const std::string kn = spiceUnique("K_" + spiceSafe(m.name.empty() ? "k" : m.name), used);
        f << kn;
        for (const auto& n : ls)
            f << " " << n;
        f << " " << spiceNum(m.k) << "\n";
    }

    for (size_t i = 0; i < c.src.size(); ++i) {
        const auto& s = c.src[i];
        const std::string base = s.name.empty() ? ("V" + std::to_string(i)) : s.name;
        const std::string name = spiceUnique("V_" + spiceSafe(base), used);
        if (static_cast<int>(i) == plan.inputSrc) {
            f << name << " " << s.a << " " << s.b << " DC 0 AC 1 SIN(0 0.001 1000)\n";
        } else {
            f << name << " " << s.a << " " << s.b << " DC " << spiceNum(s.dc);
            if (s.ac != 0.0)
                f << " AC " << spiceNum(s.ac);
            f << "\n";
        }
    }
    for (size_t i = 0; i < c.isrc.size(); ++i) {
        const auto& s = c.isrc[i];
        const std::string base = s.name.empty() ? ("I" + std::to_string(i)) : s.name;
        const std::string name = spiceUnique("I_" + spiceSafe(base), used);
        f << name << " " << s.a << " " << s.b << " DC " << spiceNum(s.dc);
        if (s.ac != 0.0)
            f << " AC " << spiceNum(s.ac);
        f << "\n";
    }

    for (size_t i = 0; i < c.vcvs.size(); ++i) {
        const auto& v = c.vcvs[i];
        const std::string base = v.name.empty() ? ("E" + std::to_string(i)) : v.name;
        const std::string en = spiceUnique("E_" + spiceSafe(base), used);
        const std::string rn = spiceUnique("R_" + spiceSafe(base) + "_ro", used);
        std::string mid = "x_" + spiceSafe(base) + "_out";
        while (engine->nodeIndex(mid) >= 0)
            mid += "_";
        f << en << " " << mid << " " << v.outB << " " << v.inA << " " << v.inB << " "
          << spiceNum(v.gain) << "\n";
        f << rn << " " << mid << " " << v.outA << " " << spiceNum(v.ro) << "\n";
    }

    for (size_t i = 0; i < c.tri.size(); ++i) {
        const auto& t = c.tri[i];
        const std::string base = t.name.empty() ? ("B" + std::to_string(i)) : t.name;
        const std::string bn = spiceUnique("B_" + spiceSafe(base), used);
        const auto& p = t.model.p;
        const double cg = p.kPg / (2.0 * p.kP2);
        const double c0 = p.kP / (2.0 * p.kP2);
        const std::string q = "V(" + t.p + "," + t.k + ") + " + spiceNum(cg) + "*V(" + t.gi + "," +
                              t.k + ") + " + spiceNum(c0);
        f << bn << " " << t.p << " " << t.k << " I = {" << spiceNum(p.kP2)
          << " * pow(0.5*(" << q << " + abs(" << q << ")), 2)}\n";
    }

    if (!c.pent.empty())
        std::printf("spice: %zu pentode(s) not exported\n", c.pent.size());
    if (!c.opamp.empty())
        std::printf("spice: %zu opamp(s) not exported\n", c.opamp.size());
    if (!c.diode.empty())
        std::printf("spice: %zu diode(s) not exported\n", c.diode.size());
    if (!c.jfet.empty() || !c.mosfet.empty() || !c.bjt.empty())
        std::printf("spice: transistor devices not exported\n");

    f << "\n.control\nset wr_singlescale\nset wr_vecnames\nop\nwrdata dc.csv";
    for (const auto& n : plan.nets)
        f << " v(" << n << ")";
    if (!plan.outputNet.empty())
        f << "\nac dec 10 100 10000\nwrdata ac.csv mag(v(" << plan.outputNet << ")) ph(v("
          << plan.outputNet << "))";
    f << "\ntran " << spiceNum(1.0 / kSampleRate) << " 0.2 0 " << spiceNum(1.0 / kSampleRate)
      << "\nlinearize\nwrdata tran.csv";
    for (const auto& n : plan.nets)
        f << " v(" << n << ")";
    f << "\n.endc\n.end\n";
    f.close();

    {
        std::ofstream df(outDir + "/engine_dc.csv");
        df << "net,volts\n";
        for (size_t i = 0; i < plan.nets.size(); ++i) {
            double v = std::numeric_limits<double>::quiet_NaN();
            const int idx = plan.engineIndex[i];
            if (haveDc && idx >= 0 && idx < static_cast<int>(dc.size()))
                v = dc[static_cast<size_t>(idx)];
            else if (plan.nets[i] == plan.inputNet)
                v = 0.0;
            if (std::isfinite(v))
                df << plan.nets[i] << "," << spiceNum(v) << "\n";
        }
    }

    std::printf("spice: wrote %s (%zu probe nets, DC %s)\n", cirPath.c_str(), plan.nets.size(),
                haveDc ? "ok" : "failed");
    return 0;
}

int runProbe(const juce::File& file, const std::string& outCsv, double fs, double drive = 0.001, double freq = 1000.0) {
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(fs, 512);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("load failed: %s\n", std::string(processor.lastError()).c_str());
        return 1;
    }
    const auto& doc = processor.getCurrentDocument();

    wdf::Circuit c;
    try {
        c = wdf::circuitWithPortImpedances(doc);
    } catch (const std::exception& e) {
        std::printf("toCircuit failed: %s\n", e.what());
        return 1;
    }

    std::unique_ptr<wdf::Engine> engine;
    try {
        engine = std::make_unique<wdf::Engine>(c, fs);
        std::vector<double> dc, root;
        engine->solveDc(dc, root);
        engine->reset();
    } catch (const std::exception& e) {
        std::printf("engine setup failed: %s\n", e.what());
        return 1;
    }

    const SpiceProbePlan plan = makeSpiceProbePlan(doc, c, *engine);
    if (plan.inputSrc < 0) {
        std::printf("probe: no input source found\n");
        return 1;
    }

    std::vector<double> sv(c.src.size());
    for (size_t i = 0; i < c.src.size(); ++i)
        sv[i] = c.src[i].dc;

    const int samples = static_cast<int>(0.2 * fs);  // 0.2 s at the requested rate
    std::ofstream f(outCsv);
    if (!f) {
        std::printf("probe: cannot write %s\n", outCsv.c_str());
        return 1;
    }
    f << "time";
    for (const auto& n : plan.nets)
        f << "," << n;
    f << "\n";

    double phase = 0.0;
    const double dphase = 2.0 * kPi * freq / fs;
    long long failures = 0;
    long long fallbacks = 0;
    for (int n = 0; n < samples; ++n) {
        const double vin = drive * std::sin(phase);
        sv[static_cast<size_t>(plan.inputSrc)] = vin;
        const auto& nodes = engine->step(sv);
        if (!engine->lastConverged())
            ++failures;
        if (engine->lastBlockFallback())
            ++fallbacks;

        f << spiceNum(n / fs);
        for (size_t i = 0; i < plan.nets.size(); ++i) {
            double v = std::numeric_limits<double>::quiet_NaN();
            const int idx = plan.engineIndex[i];
            if (plan.nets[i] == plan.inputNet)
                v = vin;
            else if (idx >= 0 && idx < static_cast<int>(nodes.size()))
                v = nodes[static_cast<size_t>(idx)];
            f << "," << (std::isfinite(v) ? spiceNum(v) : "nan");
        }
        f << "\n";

        phase += dphase;
        if (phase >= 2.0 * kPi)
            phase -= 2.0 * kPi;
    }

    std::printf("probe: %s: %d samples, drive=%.4g V, freq=%.1f Hz, %lld non-converged, %lld block fallbacks\n",
                outCsv.c_str(), samples, drive, freq, failures, fallbacks);
    return 0;
}

int runPluginProbe(const juce::File& file, const std::string& outCsv, double drive = 0.001, double freq = 1000.0) {
    std::vector<float> pluginOut;
    AuditInfo info;
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!doc.loadFromFile(file.getFullPathName().toStdString(), doc, error)) {
        std::printf("plugin probe: %s\n", error.c_str());
        return 1;
    }
    const AuditCase tc{ "probe", freq, static_cast<float>(drive / doc.inputVoltsPerFullScale()) };
    const AuditStats st = runOne(file, 64, tc, pluginOut, &info);
    if (!st.error.empty()) {
        std::printf("plugin probe: %s\n", st.error.c_str());
        return 1;
    }

    constexpr int kSamples = 9600;
    std::ofstream f(outCsv);
    if (!f) {
        std::printf("plugin probe: cannot write %s\n", outCsv.c_str());
        return 1;
    }
    f << "time,in,plugin_volts\n";
    for (int n = 0; n < kSamples; ++n) {
        const double t = n / kSampleRate;
        const double vin = drive * std::sin(2.0 * kPi * freq * t);
        const double pv = (n < static_cast<int>(pluginOut.size()))
                              ? static_cast<double>(pluginOut[static_cast<size_t>(n)]) * info.fullScale
                              : std::numeric_limits<double>::quiet_NaN();
        f << spiceNum(t) << "," << spiceNum(vin) << "," << spiceNum(pv) << "\n";
    }

    std::printf("plugin probe: %s: %d samples, drive=%.4g V, freq=%.1f Hz, fullScale=%g, non-converged (full run)=%lld\n",
                outCsv.c_str(), kSamples, drive, freq, info.fullScale, st.convergedFailures);
    return 0;
}

int runRuntimeCheck(const juce::File& file);

int runValidation(const juce::File& file) {
    std::printf("\n==============================================================================\n");
    std::printf("LIVEWDF UNIFIED VALIDATION PLATFORM (PHASE 3)\n");
    std::printf("Circuit: %s\n", file.getFileName().toRawUTF8());
    std::printf("==============================================================================\n");

    bool allPassed = true;

    // 1. DC Operating Point Verification
    std::printf("\n[1/5] DC Operating Point Check:\n");
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, 512);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("  FAIL: could not load circuit\n");
        return 1;
    }
    const auto& doc = processor.getCurrentDocument();
    wdf::Circuit c = wdf::circuitWithPortImpedances(doc);
    auto engine = std::make_unique<wdf::Engine>(c, kSampleRate);
    std::vector<double> dc, root;
    bool dcOk = engine->solveDc(dc, root);
    bool finiteDc = true;
    for (double v : dc) if (!std::isfinite(v)) finiteDc = false;
    for (double v : root) if (!std::isfinite(v)) finiteDc = false;

    if (dcOk && finiteDc) {
        std::printf("  PASS: DC operating point converged (%zu nodes, %zu roots, all finite)\n",
                    dc.size(), root.size());
    } else {
        std::printf("  FAIL: DC solve failed or produced non-finite values\n");
        allPassed = false;
    }

    // 2. Multi-Rate Continuous AC & Sample-Rate Convergence (48k, 96k, 192k)
    std::printf("\n[2/5] Multi-Rate AC & Discretization Convergence (48 kHz / 96 kHz / 192 kHz):\n");
    const double rates[] = { 48000.0, 96000.0, 192000.0 };
    double fundamentalGain[3] = {0.0, 0.0, 0.0};
    double fundamentalPhase[3] = {0.0, 0.0, 0.0};
    const SpiceProbePlan plan = makeSpiceProbePlan(doc, c, *engine);
    const int outNodeIdx = engine->nodeIndex(doc.outputNet());

    for (int ri = 0; ri < 3; ++ri) {
        double fs = rates[ri];
        auto engRate = std::make_unique<wdf::Engine>(c, fs);
        std::vector<double> rdc, rroot;
        engRate->solveDc(rdc, rroot);
        engRate->reset();

        std::vector<double> sv(c.src.size());
        for (size_t i = 0; i < c.src.size(); ++i) sv[i] = c.src[i].dc;

        const int samples = static_cast<int>(0.2 * fs);
        const double dphase = 2.0 * kPi * 1000.0 / fs;
        double phase = 0.0;
        const int startSample = static_cast<int>(0.15 * fs);

        double real = 0.0, imag = 0.0;
        int count = 0;
        long long misses = 0;

        for (int n = 0; n < samples; ++n) {
            const double vin = 0.001 * std::sin(phase);
            if (plan.inputSrc >= 0) sv[static_cast<size_t>(plan.inputSrc)] = vin;
            const auto& nodes = engRate->step(sv);
            if (!engRate->lastConverged()) ++misses;

            if (n >= startSample && outNodeIdx >= 0 &&
                outNodeIdx < static_cast<int>(nodes.size())) {
                double outV = nodes[static_cast<size_t>(outNodeIdx)];
                real += outV * std::cos(phase);
                imag += outV * std::sin(phase);
                ++count;
            }

            phase += dphase;
            if (phase >= 2.0 * kPi) phase -= 2.0 * kPi;
        }

        double amp = count > 0 ? (2.0 / count) * std::hypot(real, imag) : 0.0;
        double ph = count > 0 ? std::atan2(-real, imag) * (180.0 / kPi) : 0.0;
        fundamentalGain[ri] = amp / 0.001;
        fundamentalPhase[ri] = ph;

        std::printf("  Rate %6.0f Hz: Gain = %10.3f V/V (%7.2f dB), Phase = %+7.2f deg, Misses = %lld\n",
                    fs, fundamentalGain[ri], 20.0 * std::log10(std::max(1e-6, fundamentalGain[ri])),
                    fundamentalPhase[ri], misses);
    }

    double gainDiffDb = std::abs(20.0 * std::log10(fundamentalGain[2] / fundamentalGain[0]));
    bool rateConvPass = gainDiffDb < 0.25;
    std::printf("  Sample-Rate Variation (48k vs 192k): %.4f dB (%s, threshold < 0.25 dB)\n",
                gainDiffDb, rateConvPass ? "PASS" : "FAIL");
    if (!rateConvPass) allPassed = false;

    // 3. Large-Signal High Drive (10 mV, 100 mV, 1.0 V at 48k/96k/192k)
    std::printf("\n[3/5] Large-Signal High-Drive Stability Suite:\n");
    std::printf("  Drive (V)    Rate (Hz)    Out Peak (V)    Out RMS (V)    Finite?    Conv Misses    Verdict\n");
    std::printf("  ------------------------------------------------------------------------------------------\n");

    const double highDrives[] = { 0.010, 0.100, 1.000 };
    bool highDrivePass = true;

    for (double drive : highDrives) {
        for (double fs : rates) {
            auto engRate = std::make_unique<wdf::Engine>(c, fs);
            std::vector<double> rdc, rroot;
            engRate->solveDc(rdc, rroot);
            engRate->reset();

            std::vector<double> sv(c.src.size());
            for (size_t i = 0; i < c.src.size(); ++i) sv[i] = c.src[i].dc;

            const int samples = static_cast<int>(0.05 * fs);
            const double dphase = 2.0 * kPi * 1000.0 / fs;
            double phase = 0.0;
            double peakV = 0.0;
            double sumSq = 0.0;
            bool finite = true;
            long long misses = 0;

            for (int n = 0; n < samples; ++n) {
                const double vin = drive * std::sin(phase);
                if (plan.inputSrc >= 0) sv[static_cast<size_t>(plan.inputSrc)] = vin;
                const auto& nodes = engRate->step(sv);
                if (!engRate->lastConverged()) ++misses;

                if (outNodeIdx >= 0 && outNodeIdx < static_cast<int>(nodes.size())) {
                    double v = nodes[static_cast<size_t>(outNodeIdx)];
                    if (!std::isfinite(v)) finite = false;
                    peakV = std::max(peakV, std::abs(v));
                    sumSq += v * v;
                }

                phase += dphase;
                if (phase >= 2.0 * kPi) phase -= 2.0 * kPi;
            }

            double rmsV = samples > 0 ? std::sqrt(sumSq / samples) : 0.0;
            // High drive regression threshold: require finite output (no NaN/Inf) and
            // zero misses at <= 100 mV; extreme 1.0 V overdrive on full amp allows up to 5 misses
            // with best-kept state active.
            bool stepPass = finite && (drive <= 0.1 ? (misses == 0) : (misses <= 5));
            if (!stepPass) highDrivePass = false;

            std::printf("  %8.3f     %6.0f    %12.4f   %12.4f    %-7s    %11lld    %s\n",
                        drive, fs, peakV, rmsV, finite ? "YES" : "NO", misses,
                        stepPass ? "PASS" : "FAIL");
        }
    }
    if (!highDrivePass) allPassed = false;

    // 4. Plugin vs Reference Parity Suite across Block Sizes
    std::printf("\n[4/5] Plugin vs Reference Parity across Block Sizes:\n");
    int auditRes = runAudit(file);
    if (auditRes != 0) {
        std::printf("  FAIL: Plugin audit failed\n");
        allPassed = false;
    } else {
        std::printf("  PASS: Plugin audit verified bit-exact / sub-microvolt parity\n");
    }

    // 5. Runtime Facade Check
    std::printf("\n[5/5] Runtime Facade Check:\n");
    int runtimeRes = runRuntimeCheck(file);
    if (runtimeRes != 0) {
        std::printf("  FAIL: Runtime check failed\n");
        allPassed = false;
    } else {
        std::printf("  PASS: Runtime check confirmed BIT-IDENTICAL parity\n");
    }

    std::printf("\n==============================================================================\n");
    std::printf("FINAL VALIDATION VERDICT: %s\n", allPassed ? "ALL TESTS PASSED" : "FAILED");
    std::printf("==============================================================================\n");

    return allPassed ? 0 : 1;
}

// ==============================================================================
// Wiring dump (--wiring)
//
// For every pentode in the document: its four terminal nets, the DC voltage at
// each net, and every circuit element that touches each net. This answers
// directly what drives the tube ports and where the bias network sits.
// ==============================================================================

int runWiring(const juce::File& file) {
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, 512);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("load failed: %s\n", std::string(processor.lastError()).c_str());
        return 1;
    }
    const auto& doc = processor.getCurrentDocument();

    wdf::Circuit c;
    try {
        c = wdf::circuitWithPortImpedances(doc);
    } catch (const std::exception& e) {
        std::printf("toCircuit failed: %s\n", e.what());
        return 1;
    }

    std::unique_ptr<wdf::Engine> engine;
    std::vector<double> node, root;
    try {
        engine = std::make_unique<wdf::Engine>(c, kSampleRate);
        engine->solveDc(node, root);
    } catch (const std::exception& e) {
        std::printf("engine build failed: %s\n", e.what());
        return 1;
    }

    auto volts = [&](const std::string& net) -> double {
        const int idx = engine->nodeIndex(net);
        if (idx >= 0 && idx < static_cast<int>(node.size()))
            return node[static_cast<size_t>(idx)];
        return std::numeric_limits<double>::quiet_NaN();
    };
    auto fmt = [](double x) {
        char buf[40];
        std::snprintf(buf, sizeof buf, "%.6g", x);
        return std::string(buf);
    };
    auto neighbours = [&](const std::string& net) {
        std::vector<std::string> out;
        for (const auto& e : c.res)
            if (e.a == net || e.b == net) out.push_back(e.name + " res " + fmt(e.value));
        for (const auto& e : c.cap)
            if (e.a == net || e.b == net) out.push_back(e.name + " cap " + fmt(e.value));
        for (const auto& e : c.ind)
            if (e.a == net || e.b == net)
                out.push_back(e.name + " ind " + fmt(e.value) + " [" + e.a + "," + e.b + "]");
        for (const auto& e : c.isrc)
            if (e.a == net || e.b == net) out.push_back(e.name + " isrc " + fmt(e.dc));
        for (const auto& e : c.src)
            if (e.a == net || e.b == net)
                out.push_back(e.name + " src dc=" + fmt(e.dc) + " ac=" + fmt(e.ac) + " [" + e.a + "," + e.b + "]");
        for (const auto& e : c.ctrlRes)
            if (e.a == net || e.b == net) out.push_back(e.name + " ctrlres " + fmt(e.initialOhms));
        for (const auto& e : c.diode)
            if (e.a == net || e.b == net) out.push_back(e.name + " diode [" + e.a + "," + e.b + "]");
        for (const auto& e : c.pots)
            if (e.n1 == net || e.wiper == net || e.n2 == net)
                out.push_back(e.name + " pot " + fmt(e.totalResistance) + " pos=" + fmt(e.position));
        for (const auto& e : c.tri)
            if (e.g == net || e.p == net || e.k == net || e.gi == net)
                out.push_back(e.name + " triode");
        for (const auto& e : c.pent)
            if (e.p == net || e.s == net || e.g == net || e.k == net)
                out.push_back(e.name + " pentode");
        for (const auto& e : c.opamp)
            if (e.out == net || e.neg == net || e.pos == net || e.vcc == net || e.vee == net)
                out.push_back(e.name + " opamp");
        for (const auto& e : c.vcvs)
            if (e.outA == net || e.outB == net || e.inA == net || e.inB == net)
                out.push_back(e.name + " vcvs");
        for (const auto& e : c.jfet)
            if (e.d == net || e.g == net || e.s == net || e.dExt == net || e.gExt == net ||
                e.sExt == net)
                out.push_back(e.name + " jfet");
        for (const auto& e : c.bjt)
            if (e.c == net || e.b == net || e.e == net) out.push_back(e.name + " bjt");
        return out;
    };

    std::printf("\n=== WIRING: pentode ports, DC voltages, net neighbours ===\n");
    std::printf("input='%s'  output='%s'  fullScale=%g V\n", doc.inputId().c_str(),
                doc.outputNet().c_str(), doc.outputFullScaleVolts());
    std::printf("DC: input net=%s V  output net=%s V\n", fmt(volts(doc.inputId())).c_str(),
                fmt(volts(doc.outputNet())).c_str());
    std::printf("elements: res=%zu cap=%zu ind=%zu src=%zu tri=%zu pent=%zu diode=%zu pot=%zu\n",
                c.res.size(), c.cap.size(), c.ind.size(), c.src.size(), c.tri.size(),
                c.pent.size(), c.diode.size(), c.pots.size());

    for (const auto& t : c.pent) {
        std::printf("\ntube %s\n", t.name.c_str());
        const std::pair<const char*, const std::string*> ends[] = {
            {"plate", &t.p}, {"screen", &t.s}, {"grid", &t.g}, {"cathode", &t.k}};
        for (const auto& e : ends) {
            const std::string& net = *e.second;
            std::printf("  %-8s %-6s DC=%-12s  ", e.first, net.c_str(), fmt(volts(net)).c_str());
            const auto ns = neighbours(net);
            for (size_t i = 0; i < ns.size(); ++i)
                std::printf("%s%s", i ? ", " : "", ns[i].c_str());
            std::printf("\n");
        }
    }

    if (!c.mutual.empty()) {
        std::printf("\ncouplings:\n");
        for (const auto& m : c.mutual) {
            std::printf("  %s k=%s inductors:", m.name.c_str(), fmt(m.k).c_str());
            for (const auto& n : m.indNames)
                for (const auto& e : c.ind)
                    if (e.name == n)
                        std::printf(" %s(L=%s [%s,%s])", n.c_str(), fmt(e.value).c_str(),
                                    e.a.c_str(), e.b.c_str());
            std::printf("\n");
        }
    }

    std::printf("\ninductors:\n");
    for (const auto& e : c.ind)
        std::printf("  %s L=%s [%s,%s]\n", e.name.c_str(), fmt(e.value).c_str(), e.a.c_str(),
                    e.b.c_str());

    std::printf("\nvcvs (op-amps / controlled sources):\n");
    for (const auto& e : c.vcvs)
        std::printf("  %s out=[%s,%s](%s V) in=[%s,%s] gain=%s ro=%s\n", e.name.c_str(),
                    e.outA.c_str(), e.outB.c_str(), fmt(volts(e.outA) - volts(e.outB)).c_str(),
                    e.inA.c_str(), e.inB.c_str(), fmt(e.gain).c_str(), fmt(e.ro).c_str());

    std::printf("\nsources:\n");
    for (const auto& e : c.src)
        std::printf("  %s dc=%s ac=%s [%s,%s]\n", e.name.c_str(), fmt(e.dc).c_str(),
                    fmt(e.ac).c_str(), e.a.c_str(), e.b.c_str());

    std::printf("\ntriodes:\n");
    for (const auto& e : c.tri)
        std::printf("  %s g=%s(%s) p=%s(%s) k=%s(%s) gi=%s(%s)\n", e.name.c_str(), e.g.c_str(),
                    fmt(volts(e.g)).c_str(), e.p.c_str(), fmt(volts(e.p)).c_str(), e.k.c_str(),
                    fmt(volts(e.k)).c_str(), e.gi.c_str(), fmt(volts(e.gi)).c_str());

    std::printf("\npots:\n");
    for (const auto& e : c.pots)
        std::printf("  %s %s-[w:%s]-%s R=%s pos=%s\n", e.name.c_str(), e.n1.c_str(),
                    e.wiper.c_str(), e.n2.c_str(), fmt(e.totalResistance).c_str(),
                    fmt(e.position).c_str());

    std::printf("\nresistors touching a pentode grid net or a vcvs output:\n");
    {
        std::vector<std::string> interesting;
        for (const auto& t : c.pent) interesting.push_back(t.g);
        for (const auto& e : c.vcvs) interesting.push_back(e.outA);
        for (const auto& e : interesting)
            for (const auto& r : c.res)
                if (r.a == e || r.b == e)
                    std::printf("  net %s: %s R=%s [%s,%s]\n", e.c_str(), r.name.c_str(),
                                fmt(r.value).c_str(), r.a.c_str(), r.b.c_str());
    }

    // Full net table: every net with the elements on it and its DC voltage.
    {
        std::map<std::string, std::vector<std::string>> nets;
        auto add = [&](const std::string& net, const std::string& what) {
            nets[net].push_back(what);
        };
        for (const auto& e : c.res) {
            add(e.a, e.name + "(R=" + fmt(e.value) + ")");
            add(e.b, e.name + "(R=" + fmt(e.value) + ")");
        }
        for (const auto& e : c.cap) {
            add(e.a, e.name + "(C=" + fmt(e.value) + ")");
            add(e.b, e.name + "(C=" + fmt(e.value) + ")");
        }
        for (const auto& e : c.ind) {
            add(e.a, e.name + "(L=" + fmt(e.value) + ")");
            add(e.b, e.name + "(L=" + fmt(e.value) + ")");
        }
        for (const auto& e : c.src) {
            add(e.a, e.name + "(V dc=" + fmt(e.dc) + ")");
            add(e.b, e.name + "(V dc=" + fmt(e.dc) + ")");
        }
        for (const auto& e : c.pots) {
            add(e.n1, e.name + "(pot1 R=" + fmt(e.totalResistance) + ")");
            add(e.wiper, e.name + "(potW pos=" + fmt(e.position) + ")");
            add(e.n2, e.name + "(pot2 R=" + fmt(e.totalResistance) + ")");
        }
        for (const auto& e : c.tri) {
            add(e.g, e.name + "(tri grid)");
            add(e.p, e.name + "(tri plate)");
            add(e.k, e.name + "(tri cath)");
            add(e.gi, e.name + "(tri gridInt)");
        }
        for (const auto& e : c.pent) {
            add(e.p, e.name + "(pent plate)");
            add(e.s, e.name + "(pent screen)");
            add(e.g, e.name + "(pent grid)");
            add(e.k, e.name + "(pent cath)");
        }
        for (const auto& e : c.vcvs) {
            add(e.outA, e.name + "(vcvs out+)");
            add(e.outB, e.name + "(vcvs out-)");
            add(e.inA, e.name + "(vcvs in+)");
            add(e.inB, e.name + "(vcvs in-)");
        }
        std::printf("\nnet table (%zu nets):\n", nets.size());
        for (const auto& [net, list] : nets) {
            std::printf("  %-6s %-12s :", net.c_str(), fmt(volts(net)).c_str());
            for (const auto& s : list) std::printf(" %s", s.c_str());
            std::printf("\n");
        }
    }

    return 0;
}

// ==============================================================================
// Small-signal frequency sweep (--sweep)
//
// Drives the reference engine with a 0.1 mV sine at each third-octave-ish point
// and reports the steady-state output peak. At 1 mV the chain is linear, so
// this is the amp's electrical transfer function (tone stack, coupling caps,
// transformer) without clipping. It is not the acoustic sound: the load is an
// 8 ohm resistor, not a speaker, and there is no cabinet.
// ==============================================================================

int runSweep(const juce::File& file) {
    const double freqs[] = { 20,   30,   50,   80,   110,  160,  220,  330,  470,  680,
                             1000, 1500, 2200, 3300, 4700, 6800, 10000, 15000, 20000 };
    constexpr float kPeak = 0.0001f;

    std::printf("\n=== FREQUENCY SWEEP: %.4f V peak sine, 1x, block 16, reference engine ===\n",
                kPeak);
    std::printf("  freq Hz   out peak (norm)   node peak V    gain dB\n");

    std::vector<float> outs;
    AuditInfo info;
    for (const double f : freqs) {
        AuditCase tc{ "sweep", f, kPeak };
        AuditStats st = runOne(file, 16, tc, outs, info.filled ? nullptr : &info);
        if (!st.error.empty()) {
            std::printf("  %7.1f   ERROR: %s\n", f, st.error.c_str());
            continue;
        }
        const double nodePeak = st.refPeak * info.fullScale;
        const double db = 20.0 * std::log10(std::max(nodePeak, 1e-12) / kPeak);
        std::printf("  %7.1f   %14.6f   %12.6f   %8.2f\n", f, st.refPeak, nodePeak, db);
    }
    return 0;
}

// ==============================================================================
// Runtime facade parity on a real document (--runtime-check)
//
// The unit parity test compares `DenseRuntime` with `Engine` on the fixture
// corpus. This answers the same question on the document that actually ships:
// same netlist, same live pots/rheostats/switch throws, same source, bit-exact
// node voltages and solve diagnostics. Any difference is the facade, not the
// file.
// ==============================================================================

std::uint64_t doubleBits(double value) noexcept {
    return std::bit_cast<std::uint64_t>(value);
}

int runRuntimeCheck(const juce::File& file) {
    livewdf::LiveWDFPluginProcessor processor;
    setOversampling(processor, 0);
    processor.prepareToPlay(kSampleRate, 512);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("load failed: %s\n", processor.lastError().c_str());
        return 1;
    }

    const auto& doc = processor.getCurrentDocument();
    wdf::Circuit circuit;
    try {
        circuit = wdf::circuitWithPortImpedances(doc);
    } catch (const std::exception& e) {
        std::printf("toCircuit failed: %s\n", e.what());
        return 1;
    }

    const auto compiled = livewdf::compiler::Compiler{}.compile(circuit);
    for (const auto& diagnostic : compiled.diagnostics) {
        const char* severity = diagnostic.severity == livewdf::compiler::Severity::Error
                                   ? "error"
                                   : diagnostic.severity == livewdf::compiler::Severity::Warning
                                         ? "warning"
                                         : "info";
        std::printf("compile %s: %s [%s] %s\n", severity, diagnostic.code.c_str(),
                    diagnostic.part.c_str(), diagnostic.message.c_str());
    }
    if (!compiled.ok()) {
        std::printf("runtime-check: compile failed\n");
        return 1;
    }

    std::unique_ptr<wdf::Engine> engine;
    try {
        engine = std::make_unique<wdf::Engine>(circuit, kSampleRate);
    } catch (const std::exception& e) {
        std::printf("engine setup failed: %s\n", e.what());
        return 1;
    }

    livewdf::runtime::RuntimeConfig config;
    config.sampleRate = kSampleRate;
    auto runtime = livewdf::runtime::makeDenseRuntime(compiled.circuit, config);

    const int outIdx = runtime->nodes().index(doc.outputNet());
    if (outIdx < 0 || engine->nodeIndex(doc.outputNet()) != outIdx) {
        std::printf("output net mismatch: runtime %d, engine %d (%s)\n", outIdx,
                    engine->nodeIndex(doc.outputNet()), doc.outputNet().c_str());
        return 1;
    }

    int inIdx = -1;
    const std::string inputId = doc.inputId();
    if (!inputId.empty()) {
        for (std::size_t i = 0; i < circuit.src.size(); ++i) {
            if (circuit.src[i].name == inputId) {
                inIdx = static_cast<int>(i);
                break;
            }
        }
    }
    if (inIdx < 0) {
        for (std::size_t i = 0; i < circuit.src.size(); ++i) {
            if (circuit.src[i].name == "Vin" || circuit.src[i].name == "in" ||
                circuit.src[i].ac != 0.0) {
                inIdx = static_cast<int>(i);
                break;
            }
        }
    }
    if (inIdx < 0 && !circuit.src.empty())
        inIdx = 0;
    if (inIdx < 0) {
        std::printf("runtime-check: document has no input source\n");
        return 1;
    }

    // The same live controls the plugin applies every block.
    const auto pots = processor.getLivePotPositions();
    const auto switches = processor.getLiveSwitchStates();

    for (const auto& comp : doc.components) {
        if (comp.type == "pot") {
            const auto it = pots.find(comp.id);
            if (it != pots.end() && !engine->setPotPosition(comp.id, it->second)) {
                std::printf("runtime-check: engine refused pot %s\n", comp.id.c_str());
                return 1;
            }
        } else if (comp.type == "varres") {
            const auto it = pots.find(comp.id);
            if (it != pots.end() && !engine->setVarResPosition(comp.id, it->second)) {
                std::printf("runtime-check: engine refused rheostat %s\n", comp.id.c_str());
                return 1;
            }
        }
    }

    std::vector<std::pair<std::string, double>> switchUpdates;
    std::vector<livewdf::compiler::ParameterValue> batch;
    int missingHandles = 0;

    for (const auto& comp : doc.components) {
        if (comp.type == "pot" || comp.type == "varres") {
            const auto it = pots.find(comp.id);
            if (it == pots.end())
                continue;
            const auto handle = runtime->parameters().find(comp.id);
            if (!handle) {
                ++missingHandles;
                continue;
            }
            batch.push_back({*handle, it->second});
        } else if (comp.type == "switch_res") {
            const auto it = switches.find(comp.id);
            if (it == switches.end())
                continue;
            const bool throwB = it->second;
            const double a = throwB ? wdf::kSpdtOpenOhms : wdf::kSpdtClosedOhms;
            const double b = throwB ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms;
            switchUpdates.emplace_back(comp.id + "_A", a);
            switchUpdates.emplace_back(comp.id + "_B", b);

            if (const auto handleA = runtime->parameters().find(comp.id + "_A"))
                batch.push_back({*handleA, a});
            else
                ++missingHandles;
            if (const auto handleB = runtime->parameters().find(comp.id + "_B"))
                batch.push_back({*handleB, b});
            else
                ++missingHandles;
        }
    }

    if (!switchUpdates.empty())
        engine->setResistances(switchUpdates);
    if (!runtime->setParameters(batch)) {
        std::printf("runtime-check: parameter batch rejected\n");
        return 1;
    }

    const int samples = 4096;
    constexpr double peak = 0.25;
    const double twoPi = juce::MathConstants<double>::twoPi;
    const double dPhase = twoPi * 440.0 / kSampleRate;

    std::vector<double> sources(circuit.src.size(), 0.0);
    for (std::size_t i = 0; i < circuit.src.size(); ++i)
        sources[i] = circuit.src[i].dc;

    double phase = 0.0;
    double maxDiff = 0.0;
    long long bitDifferences = 0;
    long long residualDifferences = 0;
    long long convergenceFailures = 0;
    long long fallbackDifferences = 0;

    for (int n = 0; n < samples; ++n) {
        sources[static_cast<std::size_t>(inIdx)] = peak * std::sin(phase);
        phase += dPhase;
        if (phase >= twoPi)
            phase -= twoPi;

        const auto& engineNodes = engine->step(sources);
        const auto runtimeNodes = runtime->step(sources);
        if (engineNodes.size() != runtimeNodes.size()) {
            std::printf("runtime-check: node count changed at sample %d\n", n);
            return 1;
        }
        for (std::size_t i = 0; i < engineNodes.size(); ++i) {
            const double diff = std::abs(engineNodes[i] - runtimeNodes[i]);
            maxDiff = std::max(maxDiff, diff);
            if (doubleBits(engineNodes[i]) != doubleBits(runtimeNodes[i]))
                ++bitDifferences;
        }

        const auto diagnostics = runtime->diagnostics();
        if (!engine->lastConverged())
            ++convergenceFailures;
        if (engine->lastBlockFallback() != diagnostics.lastBlockFallback)
            ++fallbackDifferences;
        if (doubleBits(engine->lastResidual()) != doubleBits(diagnostics.lastResidual))
            ++residualDifferences;
    }

    const auto diagnostics = runtime->diagnostics();
    const bool parity = bitDifferences == 0 && fallbackDifferences == 0 &&
                        residualDifferences == 0 &&
                        engine->blockFallbackCount() == diagnostics.blockFallbacks &&
                        engine->stateRejectCount() == diagnostics.stateRejections;

    std::printf("\n=== RUNTIME FACADE PARITY: %s ===\n", file.getFileName().toRawUTF8());
    std::printf("  revision          %s\n", std::string(compiled.circuit->revision()).c_str());
    std::printf("  nodes/ports       %zu / %d\n", compiled.circuit->nodes().size(),
                compiled.circuit->topology().rootLayout().K);
    std::printf("  devices/controls  %zu / %zu\n", compiled.circuit->devices().size(),
                compiled.circuit->parameters().size());
    std::printf("  missing handles   %d\n", missingHandles);
    std::printf("  samples           %d at %.0f Hz, %.3f V peak\n", samples, kSampleRate, peak);
    std::printf("  bit differences   %lld (max |diff| = %.17g)\n", bitDifferences, maxDiff);
    std::printf("  residual diffs    %lld\n", residualDifferences);
    std::printf("  fallback diffs    %lld\n", fallbackDifferences);
    std::printf("  converged misses  %lld\n", convergenceFailures);
    std::printf("  block fallbacks   engine %lld, runtime %lld\n",
                engine->blockFallbackCount(), diagnostics.blockFallbacks);
    std::printf("  linear rebuilds   engine %lld, runtime %lld (batch)\n",
                engine->linearRebuilds(), diagnostics.linearRebuilds);
    std::printf("  verdict           %s\n", parity ? "BIT-IDENTICAL" : "MISMATCH");
    return parity ? 0 : 2;
}

// --probe and --plugin-probe take their sine as [--probe-rate <hz>] [--probe-drive <volts>] [--probe-freq <hz>].
struct Probe {
    double rate = kSampleRate, drive = 0.001, freq = 1000.0;
};

std::optional<Probe> probeOptions(int argc, char** argv) {
    Probe probe;
    for (int i = 4; i < argc; i += 2) {
        const std::string_view flag(argv[i]);
        double* value = flag == "--probe-rate" ? &probe.rate : flag == "--probe-drive" ? &probe.drive : flag == "--probe-freq" ? &probe.freq : nullptr;
        if (value == nullptr || i + 1 >= argc)
            return {};
        *value = std::stod(argv[i + 1]);
    }
    return probe;
}

// <document> --voice-lite <out.wav>: plays a phrase (notes 48 55 60 67 55, 0.4 s each, Cutoff swept 0.5 -> 0.85) through the
// document's voice Lite (its "voice" profile section, schematics/power-profiles) fed by the plugin's MidiCv; prints the
// per-block cost and writes the output (volts over the document's full scale) as 16-bit WAV.
int voiceLiteBench(const juce::File& document, const char* outPath) {
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!doc.loadFromFile(document.getFullPathName().toStdString(), error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    const auto section = std::ranges::find(doc.profileSections, "voice", &wdf::ProfileSection::type);
    const auto json = section == doc.profileSections.end() ? std::string()
        : !section->modelInline.empty() ? section->modelInline
        : juce::File::getCurrentWorkingDirectory().getChildFile("schematics/power-profiles").getChildFile(section->modelFile).loadFileAsString().toStdString();
    constexpr double fs = 48000.;
    constexpr int block = 128;
    livewdf::voicelite::Voice voice;
    if (!voice.load(json, fs)) {
        std::fprintf(stderr, "no voice Lite profile\n");
        return 1;
    }
    const auto circuit = doc.toCircuit();
    wdf::MidiCv cv(doc, circuit.src, fs);
    const int notes[] = {48, 55, 60, 67, 55}, noteSamples = static_cast<int>(0.4 * fs), total = noteSamples * 6;
    std::vector<float> out(static_cast<size_t>(total));
    std::vector<double> volts(block), cost;
    std::vector<float> velocity(static_cast<size_t>(block), 1.f);
    for (int start = 0; start < total; start += block) {
        for (int i = 0; i < 5; ++i)
            for (const auto [at, on] : {std::pair{i * noteSamples, true}, std::pair{i * noteSamples + noteSamples * 9 / 10, false}})
                if (at >= start && at < start + block) {
                    const std::uint8_t bytes[] = {static_cast<std::uint8_t>(on ? 0x90 : 0x80), static_cast<std::uint8_t>(notes[i]), 100};
                    cv.play(at - start, bytes, 3);
                }
        cv.finish(block);
        const float* midi[6]{};
        for (const auto& port : cv.ports()) {
            midi[static_cast<size_t>(port.kind)] = port.buffer.data();
            if (port.kind == wdf::MidiCv::Kind::velocity) // the voice Lite takes velocity as 0..1, each drawn port has its own volts
                for (size_t n = 0; n < velocity.size(); ++n)
                    velocity[n] = port.buffer[n] / static_cast<float>(port.volts);
        }
        midi[static_cast<size_t>(wdf::MidiCv::Kind::velocity)] = velocity.data();
        voice.setKnob("Cutoff", 0.5 + 0.35 * start / total);
        const auto t0 = std::chrono::steady_clock::now();
        voice.process(midi, volts.data(), block);
        cost.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
        for (int n = 0; n < block && start + n < total; ++n)
            out[static_cast<size_t>(start + n)] = static_cast<float>(volts[static_cast<size_t>(n)] / doc.outputFullScaleVolts());
    }
    std::ranges::sort(cost);
    std::printf("voice Lite per %d-sample block: p50 %.1f us p99 %.1f us (%.1f ns/sample)\n", block, cost[cost.size() / 2],
                cost[cost.size() * 99 / 100], cost[cost.size() / 2] * 1e3 / block);
    juce::AudioBuffer<float> buffer(1, total);
    buffer.copyFrom(0, 0, out.data(), total);
    const juce::File file = juce::File::getCurrentWorkingDirectory().getChildFile(outPath);
    file.deleteFile();
    std::unique_ptr<juce::AudioFormatWriter> writer(juce::WavAudioFormat().createWriterFor(new juce::FileOutputStream(file), fs, 1, 16, {}, 0));
    return writer != nullptr && writer->writeFromAudioSampleBuffer(buffer, 0, total) ? 0 : 1;
}

const BenchCommand commands[] = {
    {"--check-external-impedance-defaults", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkExternalImpedanceDefaults()); }},
    {"--check-rigs-load-on-phone-stack", false, 3, 3, [](const juce::File&, int, char** a) { return ok(checkRigsLoadOnPhoneStack(juce::File(a[2]))); }},
    {"--audit", true, 3, 3, [](const juce::File& f, int, char**) { return runAudit(f); }},
    {"--check-stereo-link", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkStereoLink(f)); }},
    {"--check-preview-pad", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkPreviewPad(f)); }},
    {"--voice-lite", true, 4, 4, [](const juce::File& f, int, char** a) { return voiceLiteBench(f, a[3]); }},
    {"--spice", true, 4, 4, [](const juce::File& f, int, char** a) { return runSpice(f, a[3]); }},
    {"--probe", true, 4, std::numeric_limits<int>::max(), [](const juce::File& f, int n, char** a) {
        const auto p = probeOptions(n, a);
        return p ? runProbe(f, a[3], p->rate, p->drive, p->freq) : 1; }},
    {"--plugin-probe", true, 4, std::numeric_limits<int>::max(), [](const juce::File& f, int n, char** a) {
        const auto p = probeOptions(n, a);
        return p ? runPluginProbe(f, a[3], p->drive, p->freq) : 1; }},
    {"--validate", true, 3, 3, [](const juce::File& f, int, char**) { return runValidation(f); }},
    {"--wiring", true, 3, 3, [](const juce::File& f, int, char**) { return runWiring(f); }},
    {"--sweep", true, 3, 3, [](const juce::File& f, int, char**) { return runSweep(f); }},
    {"--runtime-check", true, 3, 3, [](const juce::File& f, int, char**) { return runRuntimeCheck(f); }},
};

}  // namespace

std::span<const BenchCommand> engineCommands() { return commands; }
