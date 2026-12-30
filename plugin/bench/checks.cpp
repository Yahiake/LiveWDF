#include "Bench.h"

#include <array>
#include <complex>
#include <numeric>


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
            prepareCalibrationProcessor(processor, false, static_cast<float>(section), false, 128);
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
    sectionsApart::on = false;
    if (processor.getCurrentDocument().name != "Marshall JCM800 2203")
        return false;
    // The Lite switches act in Preview only.
    processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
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
            (!processor.leftEngine_ || processor.leftEngine_->nodeIndex(expected.outputNet()) == processor.outNodeIndex_) &&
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
    // An amp with a whole-amp Lite plays it in place of its preamp Lite, at the same throws.
    const auto preampLitePlays = [&] { return processor.preampLight_ || processor.wholeLite_; };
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
            return preampLitePlays();
        };
        if (!preampLitePlays() || preampLiteAt(other(drawn)) != variant || !preampLiteAt(drawn)) {
            std::fprintf(stderr, "The preamp Lite plays off the throws it was fitted at\n");
            return false;
        }
        // The drawn model as a placeholder variant fitted "at" one, then two moved switches, the parts they gate included.
        const auto drawnPreamp = std::ranges::find(doc.profileSections, "preamp", &wdf::ProfileSection::type);
        const auto& names = preampSection->switches;
        for (size_t count = 1; !variant && drawnPreamp != doc.profileSections.end() && count <= std::min<size_t>(2, names.size()); ++count) {
            LiveWDFPluginProcessor fresh;
            fresh.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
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
    const bool preampLite = preampLitePlays();
    // A switch hands over on the audio thread, so the throws moved above finish before the next one.
    juce::AudioBuffer<float> quiet(2, 128);
    juce::MidiBuffer none;
    for (int block = 0; block < 8; ++block)
        quiet.clear(), processor.processBlock(quiet, none);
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

    sectionsApart::on = true;
    processor.setUnits({76489}, {76489});
    processor.applyPendingCircuitOptions();
    if (!processor.loopSplit_ || !processor.slots_[chain::ampSlot]->leftEngine_ || processor.slots_[chain::ampSlot]->powerAmpProfileActive_
        || processor.slots_[chain::ampSlot]->playingUnits_[0].serial != 76489)
        return false;
    parameters.getParameter("solve_quality")->setValueNotifyingHost(0.f);
    processor.applyPendingCircuitOptions();
    if (processor.loopSplit_ || !checkMode(LiveWDFPluginProcessor::AmpSection::both))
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
        else if (child->getStringAttribute("id") == "solve_quality")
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
    processor.setPlayConfigDetails(2, 2, 48000, 128);
    processor.prepareToPlay(48000, 128);
    if (!processor.loadCircuitFromFile(file))
        return false;
    set("solve_quality", 1.f);

    // A running Preview job owns the preparation slot. Polling the separate
    // affine solver here would take the mutex and could make the audio block dry.
    {
        std::promise<LiveWDFPluginProcessor::SettledTransfer> busy;
        processor.settledTransferJob_ = busy.get_future();
        processor.timerCallback();
        processor.settledTransferJob_ = {};
        if (processor.observedAffineKey_) return false;
    }
    // Auto can start the split power amp's Preview on the shared worker during the first tick.
    if (auto* power = processor.slots_[chain::ampSlot].get(); power && power->settledTransferJob_.valid())
        power->settledTransferJob_.wait();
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
    while (!processor.measureStaticGain()) {
        if (std::chrono::steady_clock::now() > deadline)
            return false;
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
    const auto threshold = std::ranges::find(pots, "Threshold", &wdf::LiveControlGroup::name);
    if (threshold == pots.end())
        return false;
    auto* dragged = processor.getAPVTS().getParameter("pot_" + juce::String(static_cast<int>(threshold - pots.begin())));
    const float from = dragged->getValue();
    int moves = 0;
    constexpr int ticks = 30;
    for (int tick = 0; tick < ticks; ++tick) {
        const float before = processor.getGainReductionDb();
        for (int b = 0; b < 38; ++b) {
            dragged->setValueNotifyingHost(from + (from > .5f ? -.4f : .4f) * static_cast<float>(tick * 38 + b) / (ticks * 38));
            for (int i = 0; i < 128; ++i, ++sample)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, static_cast<float>(std::sin(2. * kPi * 1000. * sample / kSampleRate)));
            processor.processBlock(block, midi);
        }
        LikeApp::tick(processor);
        moves += std::abs(processor.getGainReductionDb() - before) > .01f;
    }
    std::printf("Threshold dragged for 3 s: the meter moved in %d of %d ticks\n", moves, ticks);
    ok = ok && moves >= ticks * 3 / 4;
    dragged->setValueNotifyingHost(from);
    const auto makeup = std::find_if(pots.begin(), pots.end(),
        [](const auto& control) { return control.name == "Make-up"; });
    if (makeup == pots.end())
        return false;
    auto* knob = processor.getAPVTS().getParameter("pot_" + juce::String(static_cast<int>(makeup - pots.begin())));
    knob->setValueNotifyingHost(0.f);
    play(0.);
    const auto referenceDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!processor.measureStaticGain()) {
        if (std::chrono::steady_clock::now() > referenceDeadline)
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto [makeupQuietOut, makeupQuietLow, makeupQuietHigh] = play(-40.);
    const auto [settledOut, settledLow, settledHigh] = play(0.);
    const double makeupDrop = settledOut - makeupQuietOut - 40.;
    ok = ok && makeupQuietLow > -.5f && std::abs(makeupDrop - compressedDrop) < .1
        && std::abs(settledLow - compressed) < .5f && std::abs(settledHigh - compressed) < .5f;
    std::printf("Make-up down: meter %.2f to %.2f dB, output drop %.2f dB\n", settledLow, settledHigh, makeupDrop);
    juce::ignoreUnused(makeupQuietHigh);
    std::printf("-40 dBFS: meter %.2f to %.2f dB\nGain reduction meter: %s\n", quietLow, quietHigh, ok ? "PASS" : "FAIL");
    return ok;
}

// The device at `settings` (name=position, a switch's throw or a pot's travel) with its Full or its Lite playing
bool openDynamics(LiveWDFPluginProcessor& device, const juce::File& file, const juce::String& settings, bool lite) {
    device.timedFallback_ = false;
    device.forcedFallback_ = [](int) { return false; };
    device.getAPVTS().getParameter("lite_dynamics")->setValueNotifyingHost(lite ? 1.f : 0.f);
    device.prepareToPlay(kSampleRate, 128);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    if (!device.loadCircuitFromFile(file))
        return false;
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
    return waitForBenchmarkPlan(device, block, midi, true) && device.litePlaying() == lite;
}

// A step of a switch returns at once and plays on as a device loaded at that throw, on the Lite and on Full.
bool checkSteps(const juce::File& file) {
    bool ok = true;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto level = [&](LiveWDFPluginProcessor& device) {
        double power = 0.;
        for (int i = 0; i < 375 * 128; ++i) {
            block.setSample(0, i % 128, .3f * static_cast<float>(std::sin(2. * kPi * 1000. * i / kSampleRate))), block.setSample(1, i % 128, block.getSample(0, i % 128));
            if (i % 128 == 127)
                device.processBlock(block, midi), power += std::pow(block.getRMSLevel(0, 0, 128), 2.);
        }
        return 10. * std::log10(power / 375. + 1e-20);
    };
    for (const bool lite : {true, false}) {
        LiveWDFPluginProcessor device(false);
        if (!openDynamics(device, file, {}, lite))
            return false;
        for (int i = 0; i < static_cast<int>(device.getSwitchGroups().size()); ++i) {
            const int from = device.getSwitchGroupPosition(i);
            const auto start = std::chrono::steady_clock::now();
            device.setSwitchGroupPosition(i, from == 0 ? 1 : 0);
            device.timerCallback();
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            juce::MemoryBlock state;
            device.getStateInformation(state);
            LiveWDFPluginProcessor fresh(false);
            fresh.timedFallback_ = false;
            fresh.prepareToPlay(kSampleRate, 128);
            fresh.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
            const bool same = waitForBenchmarkPlan(fresh, block, midi, true) && fresh.litePlaying() == lite && device.litePlaying() == lite;
            // The detector's slow capacitor (the G bus's Auto release) still holds the old throw's reduction, for seconds.
            double stepped = 0., loaded = 1.;
            int seconds = 0;
            for (; seconds < 30 && (seconds < 2 || std::abs(stepped - loaded) >= .1); ++seconds)
                stepped = level(device), loaded = level(fresh);
            std::printf("%s %s %d to %d: %.2f ms, %.2f dB, loaded there %.2f dB after %d s\n", lite ? "Lite" : "Full", device.getSwitchGroups()[static_cast<size_t>(i)].name.c_str(),
                        from, from == 0 ? 1 : 0, ms, stepped, loaded, seconds);
            ok = ok && same && (!lite || device.lightLeft_->sidechain()->parameters == fresh.lightLeft_->sidechain()->parameters) && ms < 50. && std::abs(stepped - loaded) < .1;
            device.setSwitchGroupPosition(i, from);
            level(device);
        }
    }
    return ok;
}

// A dynamics Lite reduces gain as Full does: a 1 kHz tone at -40 then at `loud` dBFS, after `settings`, reduces within 2 dB of Full,
// which reduces by more than 3 dB.
bool checkDynamicsLite(const juce::File& file, double loud, const juce::String& settings) {
    const auto reduction = [&](bool lite) {
        LiveWDFPluginProcessor device(false);
        if (!openDynamics(device, file, settings, lite))
            return 0.;
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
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

// At `from` dBFS nothing is reduced; at `to` the published reduction is what the output loses against the input, and stays so in silence.
bool checkReductionMeter(const juce::File& file, double from, double to, bool lite, const juce::String& settings) {
    LiveWDFPluginProcessor device(false);
    if (!openDynamics(device, file, settings, lite))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    long long sample = 0;
    const auto play = [&](double dbfs) {
        double power = 0., mean = 0.;
        for (int b = 0; b < 1500; ++b) {
            for (int i = 0; i < 128; ++i, ++sample)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, static_cast<float>(std::pow(10., dbfs / 20.) * std::sin(2. * kPi * 1000. * sample / kSampleRate)));
            device.processBlock(block, midi);
            for (int i = 0; b >= 1312 && i < 128; ++i)
                power += block.getSample(0, i) * block.getSample(0, i), mean += block.getSample(0, i);
        }
        mean /= 188 * 128;
        return 10. * std::log10(std::max(power / (188 * 128) - mean * mean, 1e-30));
    };
    play(from);
    for (int wait = 0; wait < 6000 && !device.measureStaticGain(); ++wait) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const double before = play(from), rest = -device.getGainReductionDb();
    const double lost = to - from - (play(to) - before), meter = -device.getGainReductionDb();
    play(-200.);
    const double silent = -device.getGainReductionDb();
    std::printf("%s: %+.0f dBFS meter %.2f dB; %+.0f dBFS output loses %.2f dB, meter %.2f dB, in silence %.2f dB\n", settings.toRawUTF8(), from, rest, to, lost, meter, silent);
    return lost > 3. && std::abs(meter - std::min(lost, 90.)) < 1. && std::abs(silent - meter) < 1.;
}

// Recalling a session with another device drops the first one's reference and measures the new one's; until then a gate reads 0.
bool checkRecalledReference(const juce::File& first, const juce::File& second) {
    LiveWDFPluginProcessor device(false), fresh(false);
    juce::MidiBuffer midi;
    const auto play = [&](LiveWDFPluginProcessor& unit) {
        juce::AudioBuffer<float> silence(2, 128);
        for (int b = 0; b < 400; ++b)
            silence.clear(), unit.processBlock(silence, midi);
    };
    const auto measure = [&](LiveWDFPluginProcessor& unit) {
        play(unit);
        for (int wait = 0; wait < 6000 && !unit.measureStaticGain(); ++wait)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        return unit.staticGainDb_.load();
    };
    if (!openDynamics(device, first, {}, true) || !openDynamics(fresh, second, {}, true))
        return false;
    const double before = measure(device), expected = measure(fresh);
    juce::MemoryBlock state;
    fresh.getStateInformation(state);
    device.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
    play(device);
    const bool dropped = !std::isfinite(device.staticGainDb_.load());
    const float waiting = device.getGainReductionDb();
    const double after = measure(device);
    std::printf("reference %.2f dB, recalled %.2f dB for %.2f dB; meter before it %.2f dB\n", before, after, expected, static_cast<double>(waiting));
    return dropped && std::abs(waiting) < .01f && std::abs(before - expected) > .1 && std::abs(after - expected) < .1;
}

// A fitted dynamics Lite follows Full's gain on programme its fit never heard: 10 ms levels within 20 dB of the loudest, 1 dB rms.
bool checkDynamicsLiteProgramme(const juce::File& file, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(2, 3000 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, true))
        return false;
    const auto levels = [&](bool lite) {
        LiveWDFPluginProcessor device(false);
        std::vector<double> db;
        if (!openDynamics(device, file, {}, lite))
            return db;
        juce::AudioBuffer<float> audio(clip);
        juce::MidiBuffer midi;
        for (int at = 0; at < audio.getNumSamples(); at += 128) {
            juce::AudioBuffer<float> block(audio.getArrayOfWritePointers(), 2, at, 128);
            device.processBlock(block, midi);
        }
        for (int at = 0; at < audio.getNumSamples(); at += 512)
            db.push_back(juce::Decibels::gainToDecibels(static_cast<double>(audio.getRMSLevel(0, at, 512)), -120.));
        return db;
    };
    const auto full = levels(false), lite = levels(true);
    if (full.empty() || lite.size() != full.size())
        return false;
    double sum = 0.;
    int frames = 0;
    for (size_t i = 0; i < full.size(); ++i)
        if (full[i] > *std::ranges::max_element(full) - 20.)
            sum += (lite[i] - full[i]) * (lite[i] - full[i]), ++frames;
    const double off = std::sqrt(sum / frames);
    std::printf("Lite %.2f dB rms off Full's level over %d frames\n", off, frames);
    return off < 1.;
}

// A note-off in a block that misses the engine lock still closes the gate: the next block plays it.
bool checkHeldMidi(const juce::File& voice) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(0.f);
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(voice))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    double held = 0., released = 0.;
    for (int b = 0; b < 500; ++b) {
        juce::MidiBuffer midi;
        if (b == 10)
            midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
        if (b == 200)
            midi.addEvent(juce::MidiMessage::noteOff(1, 60), 64);
        std::atomic<bool> busy{false}, done{false};
        std::thread loader;
        if (b == 200)
            loader = std::thread([&] { const std::lock_guard lock(processor.engineMutex_); busy = true; while (!done) std::this_thread::yield(); });
        while (b == 200 && !busy)
            std::this_thread::yield();
        block.clear();
        processor.processBlock(block, midi);
        done = true;
        if (loader.joinable())
            loader.join();
        const double level = block.getRMSLevel(0, 0, 128);
        held += b >= 150 && b < 200 ? level : 0.;
        released += b >= 450 ? level : 0.;
    }
    std::printf("held %.1f dB, released %.1f dB\n", 20. * std::log10(held / 50. + 1e-20), 20. * std::log10(released / 50. + 1e-20));
    return released < .1 * held;
}

// A section of a split amp the control side holds for a block, the power section and then the preamp, is counted and
// leaves no step at either edge; on the chain's helpers where the priority is allowed.
bool checkHeldPowerSection(const juce::File& amp) {
    const sched_param realtime{10};
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &realtime);
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    sectionsApart::on = true;
    processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
    processor.prepareToPlay(kSampleRate, 64);
    juce::AudioBuffer<float> block(2, 64);
    juce::MidiBuffer midi;
    if (!processor.loadCircuitFromFile(amp) || !waitForBenchmarkPlan(processor, block, midi, true) || !processor.apart_)
        return false;
    constexpr int blocks = 500, held = 300, heldPreamp = 400;
    float last = 0.f, normal = 0.f, atHold = 0.f, atPreamp = 0.f;
    int powerSkips = 0;
    for (int b = 0; b < blocks; ++b) {
        for (int i = 0; i < 64; ++i)
            for (int ch = 0; ch < 2; ++ch)
                block.setSample(ch, i, .1f * std::sin(static_cast<float>(juce::MathConstants<double>::twoPi * 110. / kSampleRate * (b * 64 + i))));
        std::unique_lock<std::mutex> control;
        if (b == held)
            control = std::unique_lock(processor.slots_[chain::ampSlot]->engineMutex_);
        if (b == heldPreamp) {
            powerSkips = processor.cpuMeter().locked;
            control = std::unique_lock(processor.engineMutex_);
        }
        processor.processBlock(block, midi);
        for (int i = 0; i < 64; ++i) {
            const float step = std::abs(block.getSample(0, i) - std::exchange(last, block.getSample(0, i)));
            float& largest = b == held || b == held + 1 ? atHold : b == heldPreamp || b == heldPreamp + 1 ? atPreamp : normal;
            largest = b >= held / 2 ? std::max(largest, step) : 0.f;
        }
    }
    const int preampSkips = processor.cpuMeter().locked - powerSkips;
    std::printf("largest step %g, around the held power section %g (skipped %d), the held preamp %g (skipped %d)\n", normal, atHold, powerSkips, atPreamp, preampSkips);
    return normal > 0.f && std::max(atHold, atPreamp) <= 1.5f * normal && powerSkips > 0 && preampSkips > 0;
}

// Six held notes and a seventh that takes over the oldest voice: the take-over keeps that voice's level, so no step
// at the hand-over is larger than the chord's own steps, and after all keys are up every voice releases to silence.
bool checkVoiceSteal(const juce::File& instrument) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(instrument))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    constexpr int notes[] = {48, 52, 55, 59, 62, 65, 69};
    float before = 0.f, during = 0.f;
    double held = 0., released = 0.;
    for (int b = 0; b < 1600; ++b) {
        juce::MidiBuffer midi;
        for (int k = 0; k < 7; ++k) {
            if ((k < 6 && b == 10 + k) || (k == 6 && b == 400))
                midi.addEvent(juce::MidiMessage::noteOn(1, notes[k], static_cast<juce::uint8>(100)), 64);
            if (b == 800)
                midi.addEvent(juce::MidiMessage::noteOff(1, notes[k]), 0);
        }
        block.clear();
        processor.processBlock(block, midi);
        const float* out = block.getReadPointer(0);
        float step = 0.f;
        for (int i = 1; i < 128; ++i)
            step = std::max(step, std::abs(out[i] - out[i - 1]));
        if (b == 400)
            during = step;
        else if (b >= 300 && b < 400)
            before = std::max(before, step);
        held += b >= 300 && b < 400 ? block.getRMSLevel(0, 0, 128) : 0.;
        released += b >= 1500 ? block.getRMSLevel(0, 0, 128) : 0.;
    }
    std::printf("largest step held %.4f, at the take-over %.4f; held %.1f dB, released %.1f dB\n", before, during,
                20. * std::log10(held / 100. + 1e-20), 20. * std::log10(released / 100. + 1e-20));
    return held > 0. && during <= 2.f * before && released < .01 * held;
}

// The first drum hit after a load starts as the second one does, and a note after a rest as in a voice a stray controller keeps
// awake; a third with a knob turned down does not, and no callback allocates, on Full and on Lite. A voice's pitch, LFO and noise
// move on while it rests.
bool checkVoiceRest(const juce::File& instrument) {
    using Kind = wdf::MidiCv::Kind;
    wdf::LiveWDFDocument sheet, shared;
    std::vector<wdf::LiveWDFDocument> voices;
    std::string error;
    if (!wdf::LiveWDFDocument::fromJson(instrument.loadFileAsString().toStdString(), sheet, error) || (!sheet.instrument->voices.empty() && !sheet.makeVoiceDocuments(shared, voices, error)))
        return false;
    bool sweeps = false;
    for (const auto& voice : voices) {
        wdf::MidiCv played(voice, voice.toCircuit().src, kSampleRate);
        for (const auto& port : played.ports())
            for (const auto label : port.knobs) // a copy
                played.setKnob(label, 1.);
        for (const std::uint8_t key : {48, 60}) {
            const std::uint8_t on[] = {0x90, key, 100}, off[] = {0x80, key, 0};
            played.play(0, on, 3), played.play(0, off, 3);
        }
        played.delayLfo(0);
        auto rested = played;
        for (int b = 0; b < 20; ++b)
            played.finish(128), rested.rest(128);
        played.finish(128), rested.finish(128);
        for (size_t p = 0; p < played.ports().size(); ++p) {
            const auto &port = played.ports()[p], &other = rested.ports()[p];
            sweeps |= port.kind == Kind::lfo;
            for (size_t s = 0; s < 128 && (port.kind == Kind::pitch || port.kind == Kind::lfo || port.kind == Kind::noise); ++s)
                if (std::abs(port.buffer[s] - other.buffer[s]) > 1e-4f || std::abs(port.opening - other.opening) > 1e-6) {
                    std::printf("source %zu is at %.5f V after a rest, %.5f V without\n", p, other.buffer[s], port.buffer[s]);
                    return false;
                }
        }
    }
    if (sweeps) // a free running LFO makes every note its own
        return true;
    bool same = true;
    std::vector<float> awake;
    for (const auto [lite, rests] : {std::pair{0, false}, {0, true}, {2, false}, {2, true}}) {
        LiveWDFPluginProcessor processor(false);
        processor.timedFallback_ = false;
        processor.prepareToPlay(kSampleRate, 128);
        processor.setBlockLite(false, lite);
        if (!processor.loadCircuitFromFile(instrument))
            return false;
        juce::AudioBuffer<float> block(2, 128);
        std::array<std::vector<float>, 3> hits;
        long long allocations = 0;
        constexpr int apart = 4500; // blocks, past the time the shared part takes to rest
        for (int b = 0; b < 3 * apart; ++b) {
            const int at = b % apart;
            if (b == 2 * apart)
                processor.getAPVTS().getParameter("pot_3")->setValueNotifyingHost(0.f);
            auto& hit = hits[static_cast<size_t>(b / apart)];
            juce::MidiBuffer midi;
            if (at == 10)
                midi.addEvent(juce::MidiMessage::noteOn(1, 36, static_cast<juce::uint8>(100)), 0);
            if (at == 30)
                midi.addEvent(juce::MidiMessage::noteOff(1, 36), 0);
            if (!rests && b % 400 == 0)
                midi.addEvent(juce::MidiMessage::controllerEvent(1, 20, 0), 0);
            block.clear();
            const auto before = threadUsage().allocs;
            processor.processBlock(block, midi);
            allocations += threadUsage().allocs - before;
            if (at == 10 || at == 11)
                hit.insert(hit.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        if (!rests) {
            awake = hits[1];
            continue;
        }
        const auto& other = processor.voices_ ? hits[0] : awake;
        float first = 0.f, turned = 0.f, peak = 1e-20f;
        for (size_t i = 0; i < hits[1].size(); ++i) {
            first = std::max(first, std::abs(other[i] - hits[1][i]));
            turned = std::max(turned, std::abs(hits[2][i] - hits[1][i]));
            peak = std::max(peak, std::abs(hits[1][i]));
        }
        const double firstDb = juce::Decibels::gainToDecibels(first / peak, -200.f), turnedDb = juce::Decibels::gainToDecibels(turned / peak, -200.f);
        std::printf("%s: against the second hit, the first or an awake one %.1f dB, a turned one %.1f dB; %lld allocations\n", lite ? "Lite" : "Full", firstDb, turnedDb, allocations);
        same = same && firstDb < (processor.voices_ || !lite ? -90. : -30.) && turnedDb > -40. && allocations == 0;
    }
    return same;
}

// A second after its key is up a Lite's voice sleeps, and 10 s later so does the part the voices share.
bool checkNoteRests(const juce::File& instrument) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 128);
    processor.setBlockLite(false, 2);
    if (!processor.loadCircuitFromFile(instrument) || !processor.voices_)
        return false;
    juce::AudioBuffer<float> block(2, 128);
    int sounding = 0;
    for (int b = 0; b < 13 * 375; ++b) {
        juce::MidiBuffer midi;
        if (b == 0)
            midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
        if (b == 200)
            midi.addEvent(juce::MidiMessage::noteOff(1, 60), 0);
        block.clear();
        processor.processBlock(block, midi);
        if (b == 200 || b == 575)
            sounding = 10 * sounding + processor.voices_->sounding();
    }
    std::printf("voices sounding at the key's release and a second later: %02d, shared part still for %d samples\n", sounding, processor.sharedQuiet_);
    return sounding == 10 && processor.sharedQuiet_ >= 10 * kSampleRate;
}

// A session keeps the knobs its sheet gained later, and one saved before them opens with those as drawn.
bool checkAddedKnobs(const juce::File& instrument) {
    LiveWDFPluginProcessor source(false);
    wdf::LiveWDFDocument sheet, chosen;
    std::string error;
    if (!source.loadCircuitFromFile(instrument) || !wdf::LiveWDFDocument::fromJson(instrument.loadFileAsString().toStdString(), sheet, error))
        return false;
    std::map<juce::String, float> added;
    for (int i = 0; const auto& group : wdf::potControlGroups(sheet)) {
        const auto& part = *std::ranges::find(sheet.components, group.members.front().id, &wdf::SchematicComponent::id);
        if (part.properties.contains("added"))
            added["pot_" + juce::String(i)] = static_cast<float>(part.values.at("pos"));
        ++i;
    }
    bool right = !added.empty();
    for (const auto& [id, drawn] : added)
        source.getAPVTS().getParameter(id)->setValueNotifyingHost(.75f);
    juce::MemoryBlock state;
    source.getStateInformation(state);
    const auto opens = [&](bool older) {
        LiveWDFPluginProcessor restored(false);
        restored.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
        for (const auto& [id, drawn] : added)
            right &= std::abs(restored.getAPVTS().getParameter(id)->getValue() - (older ? drawn : .75f)) < 1e-4f;
    };
    opens(false);
    auto xml = LiveWDFPluginProcessor::readState(state.getData(), static_cast<int>(state.getSize()));
    if (!wdf::LiveWDFDocument::fromJson(xml->getStringAttribute("livewdf_chosen").toStdString(), chosen, error))
        return false;
    std::erase_if(chosen.components, [](const auto& part) { return part.properties.contains("added"); });
    xml->setAttribute("livewdf_chosen", juce::String(chosen.toJson()));
    juce::AudioProcessor::copyXmlToBinary(*xml, state);
    opens(true);
    return right;
}

// Unison puts every voice on the lowest held key without striking it again, and turning it on or off keeps the held keys.
// A voice at rest glides on beside the ones that play.
bool checkUnison(const juce::File& instrument) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(instrument) || !processor.voices_)
        return false;
    const auto groups = wdf::switchControlGroups(processor.getCurrentDocument());
    const auto unison = static_cast<int>(std::ranges::find(groups, "Unison", &wdf::LiveControlGroup::name) - groups.begin());
    juce::AudioBuffer<float> block(2, 128);
    bool right = true, struck = false;
    const auto play = [&](std::initializer_list<juce::MidiMessage> messages, std::vector<int> expected) {
        juce::MidiBuffer midi;
        for (const auto& message : messages)
            midi.addEvent(message, 0);
        processor.processBlock(block, midi);
        std::vector<int> notes;
        struck = false;
        for (const auto& voice : processor.voices_->voices_) {
            notes.push_back(voice->note);
            const auto& gate = *std::ranges::find(voice->cv.ports(), wdf::MidiCv::Kind::gate, &wdf::MidiCv::Port::kind);
            struck |= std::ranges::find(gate.buffer.begin(), gate.buffer.begin() + 128, 0.f) != gate.buffer.begin() + 128;
        }
        std::ranges::sort(notes);
        for (const int note : notes)
            std::printf("%d ", note);
        std::printf("%s\n", struck ? "struck" : "held");
        right &= notes == expected;
    };
    const auto on = [](int note) { return juce::MidiMessage::noteOn(1, note, static_cast<juce::uint8>(100)); };
    play({on(64), on(57)}, {-1, -1, -1, 57, 64});
    processor.setSwitchGroupPosition(unison, 1);
    play({}, {57, 57, 57, 57, 57});
    play({on(52), on(60)}, {52, 52, 52, 52, 52});
    right &= !struck;
    play({juce::MidiMessage::noteOff(1, 52)}, {57, 57, 57, 57, 57});
    right &= !struck;
    auto& pool = *processor.voices_;
    auto &awake = *pool.voices_[0], &rested = *pool.voices_[1];
    for (auto* voice : {&awake, &rested}) { // heard at the glide
        voice->liteVoice = std::make_unique<voicelite::Voice>();
        right &= voice->liteVoice->load(juce::String(pool.sets_[0].liteJson).replace("\"vca.out\"", "\"glide.pitch\"").toStdString(), kSampleRate);
    }
    const auto pots = processor.getPotGroups();
    setParameter(processor, ("pot_" + std::to_string(std::ranges::find(pots, "Glide", &wdf::LiveControlGroup::name) - pots.begin())).c_str(), 1.f);
    juce::MidiBuffer none;
    const auto wait = [&](int blocks) { for (int b = 0; b < blocks; ++b) processor.processBlock(block, none); };
    const auto off = [](int note) { return juce::MidiMessage::noteOff(1, note); };
    wait(100);
    play({on(45)}, {45, 45, 45, 45, 45});
    play({off(64), off(60), off(57), off(45)}, {-1, -1, -1, -1, -1});
    rested.idle = true;
    wait(375);
    right &= rested.idle && !awake.idle;
    play({on(45)}, {45, 45, 45, 45, 45});
    std::printf("glide after a second: %.4f V played, %.4f V rested, towards -1.25 V\n", awake.liteOutput[0], rested.liteOutput[0]);
    right &= std::abs(awake.liteOutput[0] - rested.liteOutput[0]) < 1e-3 && awake.liteOutput[0] > -.75;
    play({off(45), on(57), on(60), on(64)}, {57, 57, 57, 57, 57});
    processor.setSwitchGroupPosition(unison, 0);
    play({}, {-1, -1, 57, 60, 64});
    return right;
}

// A voice's Lite starts where the loaded knobs leave its capacitors, so the first note carries no thump.
bool checkFirstNote(const juce::File& instrument) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 960);
    if (!processor.loadCircuitFromFile(instrument))
        return false;
    juce::AudioBuffer<float> block(2, 960);
    juce::MidiBuffer midi;
    midi.addEvent(juce::MidiMessage::noteOn(1, 57, static_cast<juce::uint8>(100)), 0);
    block.clear();
    processor.processBlock(block, midi);
    const float* out = block.getReadPointer(0);
    const float mean = std::accumulate(out, out + 960, 0.f) / 960.f, peak = block.getMagnitude(0, 0, 960);
    std::printf("first 20 ms: mean %.4f, peak %.4f\n", mean, peak);
    return peak > .01f && std::abs(mean) < .1f * peak;
}

// The first key after none starts the LFO's delay in every voice, sounding or idle; a second one while it is held does not.
bool checkLfoDelay(const juce::File& synth) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(synth) || !processor.voices_)
        return false;
    const auto pots = processor.getPotGroups();
    setParameter(processor, ("pot_" + std::to_string(std::ranges::find(pots, "LFO Delay", &wdf::LiveControlGroup::name) - pots.begin())).c_str(), .1f);
    juce::AudioBuffer<float> block(2, 128);
    const auto play = [&](int blocks, std::initializer_list<juce::MidiMessage> keys) {
        for (int b = 0; b < blocks; ++b) {
            juce::MidiBuffer midi;
            for (const auto& key : keys)
                if (b == 0)
                    midi.addEvent(key, 0);
            block.clear();
            processor.processBlock(block, midi);
        }
        double least = 1., most = 0.;
        for (const auto& voice : processor.voices_->voices_)
            for (const auto& port : voice->cv.ports())
                if (port.kind == wdf::MidiCv::Kind::lfo)
                    least = std::min(least, port.opening), most = std::max(most, port.opening);
        return std::pair(least, most);
    };
    const auto on = [](int note) { return juce::MidiMessage::noteOn(1, note, static_cast<juce::uint8>(100)); };
    const auto off = [](int note) { return juce::MidiMessage::noteOff(1, note); };
    play(50, {});
    const auto first = play(1, {on(60)}), open = play(150, {}), second = play(1, {on(64)});
    play(10, {off(60), off(64)});
    const auto again = play(1, {on(60)});
    std::printf("LFO open at most %.3f after the first key, at least %.3f later, %.3f after a second, at most %.3f after the next first\n",
                first.second, open.first, second.first, again.second);
    return first.second < .1 && open.first == 1. && second.first == 1. && again.second < .1;
}

// Every held note sounds at its own pitch, in whichever octave the panel sets: the phase its strongest octave gains between
// two windows, against the note's.
bool checkVoiceTune(const juce::File& instrument) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitFromFile(instrument))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    bool tuned = true;
    for (const int note : {45, 57, 69}) {
        constexpr int window = 8192, later = 512; // half a semitone at 440 Hz turns the phase by a seventh
        std::vector<double> out;
        for (int b = 0; b < 600; ++b) {
            juce::MidiBuffer midi;
            if (b == 0 || b == 400)
                midi.addEvent(b == 0 ? juce::MidiMessage::noteOn(1, note, static_cast<juce::uint8>(100)) : juce::MidiMessage::noteOff(1, note), 0);
            block.clear();
            processor.processBlock(block, midi);
            if (b >= 200)
                out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        double level = 0., cents = 1e3;
        for (int octave = -2; octave <= 2; ++octave) {
            const double turn = 2. * std::numbers::pi * juce::MidiMessage::getMidiNoteInHertz(note + 12 * octave) / kSampleRate;
            std::array<std::complex<double>, 2> tone;
            for (int i = 0; i < 2 * window; ++i) {
                const int at = i % window + i / window * later;
                tone[static_cast<size_t>(i / window)] += out[static_cast<size_t>(at)] * std::polar(.5 - .5 * std::cos(2. * std::numbers::pi * i / window), -turn * at);
            }
            if (std::exchange(level, std::max(level, std::abs(tone[1]))) < std::abs(tone[1]))
                cents = 1200. * std::log2(1. + std::arg(tone[1] / tone[0]) / (turn * later));
        }
        std::printf("note %d: %.1f cents, %.1f dB\n", note, cents, 20. * std::log10(level * 4. / window + 1e-20));
        tuned = tuned && level * 4. / window > 1e-3 && std::abs(cents) < 10.;
    }
    return tuned;
}

bool checkBendAndVelocity(const juce::File& synth) {
    LiveWDFPluginProcessor::synthParameters = true;
    struct Heard { double hz, rms, bright; };
    const auto play = [&](bool lite, float cutoff, int velocity, int wheel, float level, float opens) {
        LiveWDFPluginProcessor p(false);
        p.timedFallback_ = false;
        p.prepareToPlay(kSampleRate, 128);
        p.setBlockLite(false, lite ? 2 : 0);
        if (!p.loadCircuitFromFile(synth))
            return Heard{};
        const auto pots = p.getPotGroups();
        for (const auto& [name, to] : {std::pair("Cutoff", cutoff), std::pair("Vel to level", 0.f)})
            setParameter(p, ("pot_" + std::to_string(std::ranges::find(pots, name, &wdf::LiveControlGroup::name) - pots.begin())).c_str(), to);
        for (const auto& [id, to] : {std::pair("velocity_level", level), std::pair("velocity_cutoff", opens)})
            if (p.getAPVTS().getParameter(id))
                setParameter(p, id, to);
        juce::AudioBuffer<float> block(2, 128);
        double power = 0., slope = 0., before = 0.;
        int first = -1, last = 0, rises = 0;
        for (int b = 0; b < 400; ++b) {
            juce::MidiBuffer midi;
            if (b == 20) {
                midi.addEvent(juce::MidiMessage::pitchWheel(1, wheel), 0);
                midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(velocity)), 0);
            }
            block.clear();
            p.processBlock(block, midi);
            for (int i = 0; i < 128; before = block.getSample(0, i++))
                if (const double x = block.getSample(0, i); b >= 200) {
                    power += x * x, slope += (x - before) * (x - before);
                    if (before < 0. && x >= 0.)
                        first = first < 0 ? b * 128 + i : first, last = b * 128 + i, ++rises;
                }
        }
        return Heard{(rises - 1) * kSampleRate / std::max(last - first, 1), std::sqrt(power), std::sqrt(slope / power)};
    };
    const auto near = [](double a, double b, double share) { return std::abs(a / b - 1.) < share; };
    bool good = true;
    for (const bool lite : {false, true}) {
        const auto plain = play(lite, .3f, 127, 8192, 0.f, 0.f), soft = play(lite, .3f, 64, 8192, 0.f, 0.f), bent = play(lite, .3f, 64, 16383, 0.f, 0.f),
                   quiet = play(lite, .3f, 64, 8192, 100.f, 0.f), opened = play(lite, .3f, 64, 8192, 0.f, 100.f), turned = play(lite, .3f + 64.f / 127.f, 64, 8192, 0.f, 0.f);
        std::printf("%s: bend x%.4f; velocity 64 with no amounts x%.4f, to level x%.4f; brightness %.4f, to cutoff %.4f, with the knob there %.4f\n", lite ? "Lite" : "Full",
                    bent.hz / soft.hz, soft.rms / plain.rms, quiet.rms / soft.rms, soft.bright, opened.bright, turned.bright);
        good &= near(bent.hz / soft.hz, std::exp2(2. / 12.), .003) && near(soft.rms, plain.rms, .001) && near(quiet.rms / soft.rms, 64. / 127., .01)
            && opened.bright > 1.1 * soft.bright && near(opened.bright, turned.bright, .01) && near(opened.rms, turned.rms, .01);
    }
    return good;
}

// A cable from the modulation generator into the oscillators' frequency jack bends a held note, whose envelope there rests at
// 0 V without it; the device loaded again plays unplugged, as before.
bool checkPatchCable(const juce::File& synth) {
    LiveWDFPluginProcessor::synthParameters = true;
    const auto play = [&](bool cable, bool reload) {
        LiveWDFPluginProcessor p(false);
        p.prepareToPlay(kSampleRate, 128);
        std::vector<float> out;
        if (!p.loadCircuitFromFile(synth) || !p.voices_->whole()) // a stale fingerprint puts the shared part on Full
            return std::pair(1e9, out);
        LikeApp::tick(p);
        if (auto* jack = p.getAPVTS().getParameter("jack_3"); cable && jack) {
            jack->setValueNotifyingHost(jack->convertTo0to1(8.f));
            std::printf("%s: %s\n", jack->getName(64).toRawUTF8(), jack->getCurrentValueAsText().toRawUTF8());
            if (reload && !p.loadCircuitFromFile(synth))
                return std::pair(1e9, out);
        }
        const auto pots = p.getPotGroups();
        for (const auto& [name, to] : {std::pair("VCO MIXER VCO2 LEVEL", 0.f), std::pair("FREQUENCY MODULATION EG1/EXT", .5f), std::pair("MG FREQUENCY", .8f)})
            setParameter(p, ("pot_" + std::to_string(std::ranges::find(pots, name, &wdf::LiveControlGroup::name) - pots.begin())).c_str(), to);
        juce::AudioBuffer<float> block(2, 128);
        size_t last = 0, shortest = 1u << 30, longest = 1;
        for (int b = 0; b < 600; ++b) {
            juce::MidiBuffer midi;
            if (b == 10)
                midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
            block.clear();
            p.processBlock(block, midi);
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
            for (size_t i = out.size() - 128; b >= 300 && i < out.size(); ++i)
                if (out[i - 1] < 0.f && out[i] >= 0.f)
                    if (const size_t from = std::exchange(last, i); from != 0)
                        shortest = std::min(shortest, i - from), longest = std::max(longest, i - from);
        }
        return std::pair(1200. * std::log2(static_cast<double>(longest) / static_cast<double>(shortest)), out);
    };
    const auto off = play(false, false), cabled = play(true, false), again = play(true, true);
    std::printf("pitch wobble %.0f cents unplugged, %.0f with the cable, %.0f unplugged again\n", off.first, cabled.first, again.first);
    return std::abs(off.first) < 30. && cabled.first > 200.
        && std::ranges::equal(again.second, off.second, [](float a, float b) { return std::abs(a - b) < 1e-6f; });
}

// The SEM's Mix EXT brings in the plugin's input, or noise once it is plugged in, and neither at its centre.
bool checkExtInput(const juce::File& synth) {
    LiveWDFPluginProcessor::synthParameters = true;
    const auto play = [&](bool noise, float input, float mix) {
        LiveWDFPluginProcessor p(false);
        p.prepareToPlay(kSampleRate, 128);
        if (!p.loadCircuitFromFile(synth))
            return 0.;
        const auto pots = p.getPotGroups();
        for (const auto& [name, to] : {std::pair("Mix VCO 1", .5f), std::pair("Mix VCO 2", .5f), std::pair("Filter Frequency", 1.f), std::pair("Mix EXT", mix)})
            setParameter(p, ("pot_" + std::to_string(std::ranges::find(pots, name, &wdf::LiveControlGroup::name) - pots.begin())).c_str(), to);
        setParameter(p, "ext_noise", noise);
        juce::AudioBuffer<float> block(2, 128);
        double power = 0.;
        for (int b = 0; b < 600; ++b) {
            juce::MidiBuffer midi;
            if (b == 10)
                midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, input * static_cast<float>(std::sin(2. * std::numbers::pi * 440. * (b * 128 + i) / kSampleRate)));
            p.processBlock(block, midi);
            power += b >= 300 ? block.getRMSLevel(0, 0, 128) * block.getRMSLevel(0, 0, 128) : 0.;
        }
        return 10. * std::log10(power / 300. + 1e-30);
    };
    const double off = play(true, 1.f, .5f), noise = play(true, 0.f, 1.f), input = play(false, 1.f, 1.f), left = play(false, 1.f, 0.f);
    std::printf("Mix EXT at its centre %.1f dB, noise %.1f dB, input %.1f dB, on the left %.1f dB\n", off, noise, input, left);
    return off < -100. && noise > -40. && input > -40. && std::abs(input - left) < .1;
}

// A note held while the block goes Full, Lite, Full plays the voice Lite in between and stays one note: no 256-sample
// window past the attack falls below a third of the held level, as one would after a retrigger or a Lite that missed the note.
bool checkVoiceLiteSwitch(const juce::File& voice) {
    const auto play = [&](bool switched) {
        LiveWDFPluginProcessor processor(false);
        processor.timedFallback_ = false;
        processor.prepareToPlay(kSampleRate, 128);
        processor.setBlockLite(false, 0);
        std::vector<float> out;
        if (!processor.loadCircuitFromFile(voice))
            return out;
        juce::AudioBuffer<float> block(2, 128);
        for (int b = 0; b < 1500; ++b) {
            juce::MidiBuffer midi;
            if (b == 0)
                midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
            if (switched && (b == 375 || b == 750))
                processor.setBlockLite(false, b == 375 ? 2 : 0);
            block.clear();
            processor.processBlock(block, midi);
            if (b == 600 && processor.litePlaying() != switched)
                return std::vector<float>{};
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        return out;
    };
    const auto full = play(false), switched = play(true);
    if (full.empty() || switched.size() != full.size())
        return false;
    std::vector<double> levels;
    double difference = 0., power = 0.;
    for (size_t at = 5120; at + 256 <= switched.size(); at += 256)
        levels.push_back(std::sqrt(std::inner_product(&switched[at], &switched[at] + 256, &switched[at], 0.) / 256));
    for (size_t i = 62400; i < 91200; ++i)
        difference += (switched[i] - full[i]) * (switched[i] - full[i]), power += full[i] * full[i];
    auto sorted = levels;
    std::ranges::sort(sorted);
    const double lowest = sorted.front() / sorted[sorted.size() / 2], inLite = 10. * std::log10(difference / power + 1e-30);
    std::printf("held note through Full, Lite, Full: lowest window %.2f of the median, Lite vs Full %.1f dB\n", lowest, inLite);
    return lowest > .3 && inLite > -40.;
}

// The drum kit plays on its Lites alone: every instrument sounds on its own note, with more energy when accented, and dies away.
bool checkKitLite(const juce::File& kit) {
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.prepareToPlay(kSampleRate, 128);
    processor.setBlockLite(false, 2);
    if (!processor.loadCircuitFromFile(kit) || !processor.voices_ || !processor.voices_->lite())
        return false;
    bool good = true;
    juce::AudioBuffer<float> block(2, 128);
    for (const auto& set : processor.getCurrentDocument().instrument->voices) {
        std::array<float, 3> peaks{}, energy{}; // a soft hit, a loud one, and what is left of it
        for (int b = 0; b < 1500; ++b) {
            juce::MidiBuffer midi;
            if (b % 500 == 0 && b < 1000)
                midi.addEvent(juce::MidiMessage::noteOn(1, set.notes.front(), static_cast<juce::uint8>(b ? 110 : 30)), 0);
            else if (b % 500 == 20)
                midi.addEvent(juce::MidiMessage::noteOff(1, set.notes.front()), 0);
            block.clear();
            processor.processBlock(block, midi);
            auto& peak = peaks[static_cast<size_t>(b / 500)];
            peak = std::max(peak, block.getMagnitude(0, 128));
            energy[static_cast<size_t>(b / 500)] += juce::square(block.getRMSLevel(0, 0, 128));
        }
        std::printf("%s: soft %.4f, loud %.4f, after %.6f\n", set.out.c_str(), peaks[0], peaks[1], peaks[2]);
        good = good && peaks[0] > .003f && energy[1] > 1.1f * energy[0] && peaks[1] < 1.f && peaks[2] < .1f * peaks[1];
    }
    if (!kit.getFileName().startsWith("TR-808"))
        return good;
    // An open hat rings on, but not past a closed one.
    std::array<float, 2> ring{};
    for (int choked = 0; choked < 2; ++choked)
        for (int b = 0; b < 1500; ++b) {
            juce::MidiBuffer midi;
            if (b == 0 || (choked && b == 20))
                midi.addEvent(juce::MidiMessage::noteOn(1, b ? 42 : 46, static_cast<juce::uint8>(80)), 0);
            block.clear();
            processor.processBlock(block, midi);
            if (b >= 100 && b < 140)
                ring[static_cast<size_t>(choked)] = std::max(ring[static_cast<size_t>(choked)], block.getMagnitude(0, 128));
        }
    std::printf("open hat after 0.3 s: %.4f, choked %.4f\n", ring[0], ring[1]);
    good = good && ring[1] < .5f * ring[0];
    return good;
}

// A synth's voice sets play as copies of one compiled voice: overlapping notes sound on different voices at once,
// the sums reach the output, and nothing crashes or corrupts. An instrument with no voice sets is made polyphonic
// with one set of four voices, so the test exercises the pool with any synth schematic.
bool checkPolyphony(const juce::File& voice) {
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(voice.getFullPathName().toStdString(), doc, error))
        return false;
    if (!doc.instrument)
        return false;
    if (doc.instrument->voices.empty()) {
        // The output terminal names its net "out", a reserved name makeVoiceDocuments' net_label cannot join.
        // Two coupling resistors bridge the gap: one in the voice parts connects the circuit's output to the
        // VOICE_OUT terminal's "voice_sum" net; one in the shared parts connects the VOICES source's "voice_sum"
        // net to OUT1's "out" net, giving each engine a solvable circuit with a named output node.
        constexpr const char* sumName = "voice_sum";
        const auto place = [](wdf::SchematicComponent& part, int x, int y) {
            part.visual.x = part.visual.y = 0.f;
            const auto pin = livewdf::editor::pinAt(part, 0);
            part.visual.x = static_cast<float>(x - pin.x);
            part.visual.y = static_cast<float>(y - pin.y);
        };
        if (const auto* out = doc.terminal("out")) {
            const auto outPin = livewdf::editor::pinAt(*out, 0);
            // Voice-side coupler: pin 0 at the circuit output, pin 1 on "voice_sum".
            auto voiceCoupler = wdf::SchematicComponent{};
            voiceCoupler.id = "VOICE_COUPLER";
            voiceCoupler.type = "res";
            voiceCoupler.values["value"] = 1000.0;
            place(voiceCoupler, outPin.x, outPin.y);
            const auto voicePin1 = livewdf::editor::pinAt(voiceCoupler, 1);
            auto voiceSumLabel = wdf::SchematicComponent{};
            voiceSumLabel.id = "VOICE_SUM_LABEL";
            voiceSumLabel.type = "net_label";
            voiceSumLabel.properties["name"] = sumName;
            place(voiceSumLabel, voicePin1.x, voicePin1.y);
            doc.components.push_back(std::move(voiceCoupler));
            doc.components.push_back(std::move(voiceSumLabel));
            // Shared-side coupler: pin 0 at the output pin (on "out" with OUT1), pin 1 on "voice_sum".
            auto sharedCoupler = wdf::SchematicComponent{};
            sharedCoupler.id = "SHARED_COUPLER";
            sharedCoupler.type = "res";
            sharedCoupler.values["value"] = 1000.0;
            place(sharedCoupler, outPin.x, outPin.y);
            const auto sharedPin1 = livewdf::editor::pinAt(sharedCoupler, 1);
            auto sharedSumLabel = wdf::SchematicComponent{};
            sharedSumLabel.id = "SHARED_SUM_LABEL";
            sharedSumLabel.type = "net_label";
            sharedSumLabel.properties["name"] = sumName;
            place(sharedSumLabel, sharedPin1.x, sharedPin1.y);
            doc.components.push_back(std::move(sharedCoupler));
            doc.components.push_back(std::move(sharedSumLabel));
        }
        doc.instrument->voices.resize(1);
        auto& set = doc.instrument->voices.front();
        set.count = 4;
        set.rotate = true;
        set.out = sumName;
        for (const auto& part : doc.components)
            if (part.type != "rail" && part.type != "gnd" && part.type != "net_label"
                && part.type != "out" && part.type != "in" && part.id != "SHARED_COUPLER")
                set.parts.push_back(part.id);
        wdf::LiveWDFDocument shared;
        std::vector<wdf::LiveWDFDocument> voiceDocs;
        if (!doc.makeVoiceDocuments(shared, voiceDocs, error))
            return false;
    }
    LiveWDFPluginProcessor processor(false);
    processor.timedFallback_ = false;
    processor.setNonRealtime(true);
    processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(0.f);
    processor.prepareToPlay(kSampleRate, 128);
    if (!processor.loadCircuitDocument(doc)) {
        std::fprintf(stderr, "%s\n", processor.lastError().c_str());
        return false;
    }
    if (!processor.voices_)
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    bool finite = true;
    int maxSounding = 0;
    double maxLevel = 0.;
    long long allocations = 0;
    std::vector<int> reused, assigned;
    for (int b = 0; b < 500; ++b) {
        midi.clear();
        if (b == 10)
            midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
        if (b == 20)
            midi.addEvent(juce::MidiMessage::noteOn(1, 64, static_cast<juce::uint8>(100)), 0);
        if (b == 30)
            midi.addEvent(juce::MidiMessage::noteOn(1, 67, static_cast<juce::uint8>(100)), 0);
        if (b == 40)
            midi.addEvent(juce::MidiMessage::noteOn(1, 72, static_cast<juce::uint8>(100)), 0);
        if (b == 45)
            midi.addEvent(juce::MidiMessage::noteOff(1, 64), 0);
        if (b == 50)
            midi.addEvent(juce::MidiMessage::noteOn(1, 76, static_cast<juce::uint8>(100)), 0);
        if (b == 60)
            midi.addEvent(juce::MidiMessage::noteOn(1, 79, static_cast<juce::uint8>(100)), 0);
        if (b == 70)
            midi.addEvent(juce::MidiMessage::noteOn(1, 84, static_cast<juce::uint8>(100)), 0);
        if (b == 80)
            midi.addEvent(juce::MidiMessage::noteOn(1, 88, static_cast<juce::uint8>(100)), 0);
        if (b == 200) {
            for (int n : {60, 64, 67, 72, 76, 79, 84, 88})
                midi.addEvent(juce::MidiMessage::noteOff(1, n), 0);
        }
        if (b == 100)
            processor.getAPVTS().getParameter("pot_0")->setValueNotifyingHost(.2f);
        block.clear();
#if defined(__GLIBC__)
        const auto before = threadUsage().allocs;
#endif
        processor.processBlock(block, midi);
#if defined(__GLIBC__)
        allocations += b >= 10 ? threadUsage().allocs - before : 0;
#endif
        if (processor.voices_)
            maxSounding = std::max(maxSounding, processor.voices_->sounding());
        if (b == 50 || b == 80) {
            auto& notes = b == 50 ? reused : assigned;
            for (const auto& voice : processor.voices_->voices_)
                if (voice->note >= 0)
                    notes.push_back(voice->note);
            std::ranges::sort(notes);
        }
        const double level = block.getRMSLevel(0, 0, 128);
        maxLevel = std::max(maxLevel, level);
        for (int ch = 0; ch < 2; ++ch)
            for (int i = 0; i < 128; ++i)
                finite = finite && std::isfinite(static_cast<double>(block.getSample(ch, i)));
    }
    // Forced late with the first knob turned down, a Full pool plays every voice's Lite at that knob: its sums are the
    // Lite pool's, sample for sample, and going there and back takes no larger step.
    std::array<float, 3> steps{};
    const auto lateSums = [&](int lite) {
        float last = 0.f;
        LiveWDFPluginProcessor unit(false);
        unit.timedFallback_ = false;
        unit.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
        unit.prepareToPlay(kSampleRate, 128);
        unit.setBlockLite(false, lite);
        std::vector<float> sums;
        if (!unit.loadCircuitDocument(doc) || !unit.voices_ || unit.voices_->lite() != (lite == 2))
            return sums;
        unit.getAPVTS().getParameter("pot_0")->setValueNotifyingHost(.2f);
        bool late = false;
        unit.forcedFallback_ = [&](int) { return late; };
        juce::AudioBuffer<float> block(2, 128);
        for (int b = 0; b < 120; ++b) {
            juce::MidiBuffer midi;
            for (int n : {60, 64, 67, 72})
                if (b == 10)
                    midi.addEvent(juce::MidiMessage::noteOn(1, n, static_cast<juce::uint8>(100)), 0);
            late = b >= 100 && b < 116;
            block.clear();
            unit.processBlock(block, midi);
            const auto& port = *std::ranges::find(unit.midiCv_.ports(), wdf::MidiCv::Kind::voices, &wdf::MidiCv::Port::kind);
            for (size_t i = 0; i < 128; ++i)
                if (const float x = port.buffer[i], from = std::exchange(last, x); b >= 90)
                    steps[static_cast<size_t>(lite)] = std::max(steps[static_cast<size_t>(lite)], std::abs(x - from));
            if (b >= 110 && late) // past the fade to the Lite
                sums.insert(sums.end(), port.buffer.begin(), port.buffer.begin() + 128);
        }
        return sums;
    };
    const auto full = lateSums(0), lite = lateSums(2);
    double difference = 0., power = 0.;
    for (size_t i = 0; i < full.size() && full.size() == lite.size(); ++i)
        difference += (full[i] - lite[i]) * (full[i] - lite[i]), power += lite[i] * lite[i];
    const double late = !full.empty() && full.size() == lite.size() && power > 0. ? 10. * std::log10(difference / power + 1e-30) : 0.;
    doc.instrument->voices.front().count = 10;
    LiveWDFPluginProcessor capped(false);
    capped.timedFallback_ = false;
    capped.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(0.f);
    capped.prepareToPlay(kSampleRate, 128);
    int leastDone = 0;
    if (capped.loadCircuitDocument(doc) && capped.voices_) {
        juce::AudioBuffer<float> cappedBlock(2, 128);
        juce::MidiBuffer tenNotes;
        for (int note = 60; note < 70; ++note)
            tenNotes.addEvent(juce::MidiMessage::noteOn(1, note, static_cast<juce::uint8>(100)), 0);
        capped.processBlock(cappedBlock, tenNotes);
        leastDone = 128;
        for (const auto& voice : capped.voices_->voices_)
            leastDone = std::min(leastDone, voice->done.load(std::memory_order_relaxed));
    }
    std::printf("polyphony: max %d voices sounding, peak %.6f, finite %s, allocations %lld, reused %d %d %d %d, notes %d %d %d %d, "
                "late Full blocks vs the Lite pool %.1f dB, largest step %.2f of its, ten voices at least %d samples\n", maxSounding, maxLevel, finite ? "yes" : "no", allocations,
                reused.size() > 0 ? reused[0] : -1, reused.size() > 1 ? reused[1] : -1,
                reused.size() > 2 ? reused[2] : -1, reused.size() > 3 ? reused[3] : -1,
                assigned.size() > 0 ? assigned[0] : -1, assigned.size() > 1 ? assigned[1] : -1,
                assigned.size() > 2 ? assigned[2] : -1, assigned.size() > 3 ? assigned[3] : -1, late, steps[0] / steps[2], leastDone);
    return finite && maxSounding >= 2 && maxLevel > 1e-6 && allocations == 0
        && reused == std::vector<int>({60, 67, 72, 76})
        && assigned == std::vector<int>({76, 79, 84, 88}) && late < -60. && steps[0] < 1.2f * steps[2] && leastDone >= 32;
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
    // Set by hand with no cable in its jack, the switch comes back as it was saved.
    const auto switched = std::ranges::find_if(jacks, [](const auto& jack) { return jack.switchName.isNotEmpty(); });
    const auto switches = gate.getSwitchGroups();
    const int link = static_cast<int>(std::ranges::find(switches, switched->switchName.toStdString(), &wdf::LiveControlGroup::name) - switches.begin());
    gate.setSwitchGroupPosition(link, 1);
    juce::MemoryBlock saved;
    processor.getStateInformation(saved);
    LiveWDFPluginProcessor restored(false);
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    LikeApp::tick(restored);
    std::printf("%s saved at 1 comes back at %d\n", switched->switchName.toRawUTF8(), restored.slot(slot).getSwitchGroupPosition(link));
    if (restored.slot(slot).getSwitchGroupPosition(link) != 1)
        return false;
    gate.setSwitchGroupPosition(link, 0);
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
    long long allocs = 0;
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
                    "difference %.1f dB below one thread (uncabled: %.1f dB)\nAudio thread allocations %lld\n",
                    twoCore.first, -twoCore.second, preview.first, -preview.second, -uncabled.second, allocs);
    return contract.second < -60. && (!realtime || (twoCore.second < -60. && allocs == 0));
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
// Auto in Preview on fake costs: with room the amp, both sections at once, and then the drive take Full one at a time; a drive too heavy to keep goes back to its Lite at once and the amp keeps Full; a drive that fits only without
// the promotion margin neither takes nor drops Full for a minute; one that fits once but not twice, as its copy plays
// beside it while it warms up, is not taken; a late callback sends the heaviest block back. A modulation block cut on
// Full after every take settles on its Lite within a few takes, and a knob move lets it take Full again at once.
bool checkAutoFull(const juce::File& amp, const juce::File& drive, const juce::File& modulation) {
    LiveWDFPluginProcessor processor(false);
    selectMode(processor, BenchMode::CompiledPreview);
    processor.prepareToPlay(48000., 128);
    auto& pedal = processor.slot(1);
    if (!processor.loadCircuitFromFile(amp) || !pedal.loadCircuitFromFile(drive))
        return false;
    int driveUs = 100;
    // Bits: 1 power amp, 2 preamp, 4 drive. A reload sets the table's costs again, so each tick sets the fake ones.
    const auto tick = [&] {
        processor.costUs_ = 100, processor.powerUs_ = 100, processor.liteUs_ = 20, pedal.costUs_ = driveUs, pedal.liteUs_ = 10;
        processor.planAutoFull();
        return processor.autoFull_.load() | pedal.autoFull_.load() << 2;
    };
    std::vector<int> steps;
    for (int t = 0, last = 0; t < 100; ++t)
        if (const int now = tick(); now != std::exchange(last, now))
            steps.push_back(now);
    driveUs = 1'000'000;
    const int overloaded = tick();
    // The heaviest drive whose chain still fits with every block Full.
    int fit = 100;
    for (int step = 1 << 20; step > 0; step /= 2) {
        processor.costUs_ = 100, processor.powerUs_ = 100, pedal.costUs_ = fit + step;
        fit += processor.overloaded(processor.chainThreads(-1, nullptr, true)).isEmpty() ? step : 0;
    }
    driveUs = static_cast<int>(fit / 1.07);
    int changes = 0, last = tick();
    for (int t = 0; t < 1200; ++t) {
        if (t == 600)
            pedal.autoFull_ = 1, last = tick();
        const int now = tick();
        changes += now != std::exchange(last, now);
    }
    const auto fitsAt = [&](int us, unsigned doubled) {
        processor.costUs_ = 100, processor.powerUs_ = 100, pedal.costUs_ = us;
        auto threads = processor.chainThreads(-1, nullptr, true, {}, 0, doubled);
        for (auto& thread : threads)
            thread.us *= 1.15 * (*processor.apvts_.getRawParameterValue("stereo") > .5f ? 2. : 1.);
        return processor.overloaded(threads).isEmpty();
    };
    int once = 100, twice = 100;
    for (int step = 1 << 20; step > 0; step /= 2)
        once += fitsAt(once + step, 0) ? step : 0, twice += fitsAt(twice + step, 2) ? step : 0;
    driveUs = (once + twice) / 2;
    pedal.autoFull_ = 0, pedal.autoPlan_ = {};
    bool takenTwice = false;
    for (int t = 0; t < 100; ++t)
        takenTwice |= (tick() & 4) != 0;
    driveUs = 100, pedal.autoFull_ = 1;
    processor.recentPeak_ = 1.f, pedal.recentPeak_ = 0.f, ++processor.cpu_.thread[0].misses;
    const int late = tick();
    auto& chorus = processor.slot(5);
    if (!chorus.loadCircuitFromFile(modulation))
        return false;
    // The chorus alone on Auto, so only its own tries count.
    for (auto [circuit, id, value] : {std::tuple(&chorus, "lite_block", 2.f), {&processor, "lite_block", 3.f}, {&processor, "lite_block_preamp", 3.f}, {&pedal, "lite_block", 3.f}})
        circuit->getAPVTS().getParameter(id)->setValueNotifyingHost(circuit->getAPVTS().getParameter(id)->convertTo0to1(value));
    pedal.autoFull_ = 0, processor.autoFull_ = 0, processor.recentPeak_ = 0.f;
    int takes = 0, retaken = -1;
    for (int t = 0, since = 0; t < 6600; ++t) {
        if (t == 6000)
            chorus.knobParameters().getRawParameterValue(chorus.potParameterId(0))->store(.9f);
        chorus.costUs_ = 100, chorus.liteUs_ = 50;
        tick();
        if (chorus.autoFull_.load() == 0)
            since = -1;
        else if (since < 0)
            since = t, takes += t < 6000, retaken = t >= 6000 && retaken < 0 ? t - 6000 : retaken;
        chorus.cutSamples_ += since >= 0 && (t - since == 30 || t - since == 31);
    }
    for (const int step : steps)
        std::printf("Auto Full bits %d\n", step);
    std::printf("overloaded %d, border drive changed %d times, drive fitting once (%d us, twice %d) taken %d, after a late callback %d, "
                "modulation cut on Full taken %d times in 600 s, again %.1f s after a knob move\n",
                overloaded, changes, once, twice, takenTwice, late, takes, retaken / 10.);
    return steps == std::vector{3, 7} && overloaded == 3 && changes == 0 && once > twice && !takenTwice && late == 4 && takes <= 10
        && retaken >= 0 && retaken <= 30;
}

// A stereo modulation pedal going to its Lite, different tones left and right, plays on without a step or a drift on either
// side and solves neither Full again: from Full with no stand-in running, with every block cut on its first sample while
// the stand-in releases, and while Full fades back in after a turn on the Lite.
bool checkModulationToLite(const juce::File& modulation) {
    enum From { cold, releasing, recovering };
    bool passed = true;
    for (const From from : {cold, releasing, recovering}) {
        LiveWDFPluginProcessor rig(false);
        selectMode(rig, BenchMode::CompiledPreview);
        rig.prepareToPlay(kSampleRate, 128);
        auto& pedal = rig.slot(5);
        for (auto* circuit : {&rig, &pedal})
            setParameter(*circuit, "stereo", 1.f);
        pedal.setBlockLite(false, 0);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!pedal.loadCircuitFromFile(modulation) || !waitForBenchmarkPlan(pedal, block, midi, true) || !pedal.rightEngine_)
            return false;
        rig.timedFallback_ = from == releasing;  // off, no stand-in runs beside Full and no clock cuts it
        bool late = false;
        pedal.forcedAbort_ = [&](int) { return late; };
        if (from == releasing)
            pedal.forcedFallback_ = [](int) { return false; };  // only the forced aborts are late, never the clock
        std::array<std::vector<double>, 2> out;
        long long sample = 0;
        const auto play = [&](int blocks) {
            for (int b = 0; b < blocks; ++b) {
                for (int i = 0; i < 128; ++i, ++sample)
                    for (int ch = 0; ch < 2; ++ch)
                        block.setSample(ch, i, static_cast<float>(.2 * std::sin(2. * kPi * (200. + 100. * ch) * static_cast<double>(sample) / kSampleRate)));
                rig.processBlock(block, midi);
                for (int ch = 0; ch < 2; ++ch)
                    out[static_cast<size_t>(ch)].insert(out[static_cast<size_t>(ch)].end(), block.getReadPointer(ch), block.getReadPointer(ch) + 128);
            }
        };
        const auto within = [](double share) { return share > 0. && share < 1.; };
        play(80);
        if (from == releasing) {
            late = true, play(2), late = false;
            for (int b = 0; b < 100 && !within(pedal.fallbackPhase_); ++b)
                play(1);
            passed &= within(pedal.fallbackPhase_);
        } else if (from == recovering) {
            pedal.setBlockLite(false, 2), play(40), pedal.setBlockLite(false, 0);
            for (int b = 0; b < 1000 && !within(pedal.modulationLanes_[0].mix); ++b)
                play(1);
            passed &= within(pedal.modulationLanes_[0].mix);
        }
        const auto fulls = [&] {
            std::array<double, 8> volts;
            for (size_t k = 0; k < volts.size(); ++k)
                volts[k] = (k % 2 ? pedal.rightEngine_ : pedal.leftEngine_)->getCapacitorState(k / 2);
            return volts;
        };
        const auto at = out[0].size();
        const auto before = fulls();
        const auto cutsBefore = pedal.cutSamples_;
        late = from == releasing;
        pedal.setBlockLite(false, 2), play(100);
        const bool stopped = fulls() == before, eased = pedal.easeOffset_ == std::array<float, 2>{};
        for (const auto& side : out) {
            // Both tones repeat within 10 ms, so a mean over that is what drifts under them.
            const auto drift = [&](size_t end) { return std::accumulate(side.begin() + static_cast<std::ptrdiff_t>(end) - 480, side.begin() + static_cast<std::ptrdiff_t>(end), 0.) / 480.; };
            double step = 0., slow = 0.;
            for (size_t i = at; i < side.size(); ++i) {
                step = std::max(step, std::abs(side[i] - side[i - 1]));
                slow = i < at + 960 ? 0. : std::max(slow, std::abs(drift(i)));  // the ease itself is over by then
            }
            std::printf("to Lite, case %d: step %.4f, drift %.4f, Full %s, ease %s\n", from, step, slow, stopped ? "stopped" : "solving", eased ? "over" : "left");
            passed &= step < .01 && slow < .01;
        }
        passed &= stopped && eased && pedal.cutSamples_ - cutsBefore == (from == releasing ? 100 * 128 : 0);
    }
    return passed;
}

// A gate + comp + amp + modulation chain whose pedals are late mid-block plays with no step on either channel, never cuts
// the amp, and is unchanged up to the cut: all Lite, where the compressor's solves no circuit and is not cut, and Full at
// 4x oversampling. At 16 samples and 96 kHz a unit still gets a cutoff.
bool checkLiteChainCut(const juce::File& amp, const juce::File& gate, const juce::File& comp, const juce::File& modulation) {
    constexpr int blocks = 60, cutBlock = 50, cutAt = 32;
    enum Chain { lite, full4x };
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
            // Whether a pedal may be cut follows the measured loads, so fixed ones have every pedal cut on any machine. The
            // blocks after have no time left for the pedals, and the way back still has to play out.
            processor.outputSampleCost_ = at > cutBlock ? 1. : 0.;
            for (const int unit : {3, 0, chain::ampSlot, 5})
                processor.slot(unit).liveLoad_ = 0.f;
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
    for (const Chain chain : {lite, full4x}) {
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
            && cuts == std::array{expected, chain == lite ? 0LL : expected, expected};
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
        if (choice == 0.f && !livewdf::waitForBenchmarkPlan(pedal, block, midi, true, false))
            return -200.f;
        double power = 0.;
        for (int at = 0; at < 80 * 128; at += 128) {
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .1f * std::sin(juce::MathConstants<float>::twoPi * 1000.f * static_cast<float>(at + i) / static_cast<float>(kSampleRate)));
            pedal.processBlock(block, midi);
            power += at < 40 * 128 ? 0. : std::pow(block.getRMSLevel(0, 0, 128), 2) / 40.;
        }
        return juce::Decibels::gainToDecibels(static_cast<float>(std::sqrt(power)), -200.f);
    };
    const float liteHigh = play(1.f, 1.f), liteLow = play(1.f, 0.f), full = play(0.f, 1.f), fullLow = play(0.f, 0.f);
    std::printf("lite gain 1: %.1f dB, lite gain 0: %.1f dB, full gain 1: %.1f dB, full gain 0: %.1f dB\n", liteHigh, liteLow, full, fullLow);
    return std::abs(liteHigh - liteLow - 24.f) < 1.f && full - liteHigh > 20.f && full - fullLow > 20.f;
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
// An amp's power section and a drive pedal adapt their fallback Lite on Full and never while they play it.
bool checkLiteNoAdapt(const juce::File& amp, const juce::File& wav, const juce::File& pedal) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    const auto adaptsOnFullOnly = [&](const juce::File& device, std::unique_ptr<LiteAdapt> LiveWDFPluginProcessor::*adapt) {
        LiveWDFPluginProcessor processor;
        const auto lite = [&](float on) {
            for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(on);
        };
        processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
        lite(0.f);
        processor.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (reader == nullptr || !processor.loadCircuitFromFile(device) || !waitForBenchmarkPlan(processor, block, midi, true))
            return false;
        for (int at = 0; at < 100 * 128; at += 128) {
            reader->read(&block, 0, 128, at, true, false);
            processor.processBlock(block, midi);
        }
        processor.timerCallback();
        const bool adaptsOnFull = (processor.*adapt)->started();
        lite(1.f);
        // The switch hands over to the Lite on the audio thread, the tick after reloads on it, and the next could start it.
        processor.timerCallback();
        for (int at = 100 * 128; at < 108 * 128; at += 128) {
            reader->read(&block, 0, 128, at, true, false);
            processor.processBlock(block, midi);
        }
        processor.timerCallback();
        processor.timerCallback();
        return adaptsOnFull && (processor.powerAmpProfileActive_ || processor.preampLight_) && !((processor.*adapt) && (processor.*adapt)->started());
    };
    return adaptsOnFullOnly(amp, &LiveWDFPluginProcessor::liteAdapt_) && adaptsOnFullOnly(pedal, &LiveWDFPluginProcessor::preampAdapt_);
}

// A drive pedal, an amp its Vibrato's lamp keeps on one core, a Full preamp before a power Lite or a Full power section
// after a preamp Lite hands a late block on Full to its Lite and back smoothly, in stereo on each channel. With the Lite fallback off every block is late and plays
// Full, without the fallback's delay.
bool checkDeviceFallback(const juce::File& pedalFile, const juce::File& wav, bool accurate, bool stereo, bool powerLite, bool preampLite) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(1, 750 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    double lfoGap = 0.;
    bool delayed = false;
    const auto render = [&](bool misses, bool lite = true) {
        liteFallback::on = lite;
        livewdf::LiveWDFPluginProcessor processor;
        sectionsApart::on = false;
        processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(accurate ? 0.f : 1.f);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
        // Split by its preamp Lite, the amp block's Full plays the exact power section whatever the chain's power switch.
        processor.getAPVTS().getParameter(LiveWDFPluginProcessor::liteSwitches[1])->setValueNotifyingHost(preampLite ? misses ? 1.f : .5f : powerLite ? 1.f : 0.f);
        if (preampLite)
            processor.setBlockLite(false, 0);
        auto* preampBlock = processor.getAPVTS().getParameter("lite_block_preamp");
        preampBlock->setValueNotifyingHost(preampBlock->convertTo0to1(preampLite ? 3.f : 0.f));
        processor.getAPVTS().getParameter("stereo")->setValueNotifyingHost(stereo ? 1.f : 0.f);
        int at = 0;
        double cost = 1.;
        processor.timedFallback_ = misses;
        if (!misses)
            processor.forcedFallback_ = [lite](int) { return !lite; };  // on: the fallback's delay, never a miss
        processor.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        std::array<std::vector<float>, 2> out;
        bool ready = processor.loadCircuitFromFile(pedalFile);
        const auto groups = processor.getSwitchGroups();
        if (const auto vibrato = std::ranges::find(groups, "Vibrato", &wdf::LiveControlGroup::name); vibrato != groups.end())
            processor.setSwitchGroupPosition(static_cast<int>(vibrato - groups.begin()), 1);
        processor.applyPendingCircuitOptions();
        for (ready = ready && processor.loopSplit_ == preampLite && (accurate || livewdf::waitForBenchmarkPlan(processor, block, midi, true)); ready && at < clip.getNumSamples(); at += 128) {
            for (int ch = 0; ch < 2; ++ch)
                block.copyFrom(ch, 0, clip, 0, at, 128);
            // The clock reads one block as late.
            if (misses && (at == 300 * 128 || at == 301 * 128))
                std::swap((preampLite ? *processor.slots_[chain::ampSlot] : processor).fallbackSampleCost_, cost);
            processor.processBlock(block, midi);
            for (int ch = 0; ch < 2; ++ch)
                out[ch].insert(out[ch].end(), block.getReadPointer(ch), block.getReadPointer(ch) + 128);
        }
        if (misses && !processor.standbyPots_.empty()) {
            const auto [group, index] = processor.standbyPots_.front();
            processor.getAPVTS().getParameter(processor.potParameterId(group))->setValueNotifyingHost(.357f);
            const auto shift = std::ranges::find(groups, "Treble Shift", &wdf::LiveControlGroup::name);
            if (shift != groups.end())
                processor.setSwitchGroupPosition(static_cast<int>(shift - groups.begin()), 1);
            for (int i = 0; i < processor.glideLength_ + block.getNumSamples(); i += block.getNumSamples()) {
                processor.processBlock(block, midi);
                processor.waitStandby();
            }
            if (processor.standbyEngine_->pots()[static_cast<size_t>(index)].position != .357f)
                return decltype(out){};
            if (shift != groups.end()) {
                const int contact = processor.standbyEngine_->resIndexByName("TREBLE SHIFT_B");
                if (contact < 0 || processor.standbyEngine_->resistors()[static_cast<size_t>(contact)].value != wdf::kSpdtClosedOhms)
                    return decltype(out){};
            }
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
        delayed = processor.fallbackDelayed_.load();
        return out;
    };
    const auto step = [](const std::vector<float>& x) {
        return std::transform_reduce(x.begin() + 1, x.end(), x.begin(), 0.f, [](float a, float b) { return std::max(a, b); },
                                     [](float a, float b) { return std::abs(a - b); });
    };
    const auto full = render(false), fell = render(true);
    const int pad = delayed ? LiveWDFPluginProcessor::kFallbackCheck : 0;
    const auto alone = render(false, false);
    liteFallback::on = true;
    if (preampLite) {
        LiveWDFPluginProcessor lite;
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            lite.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
        lite.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
        lite.setBlockLite(false, 2);
        lite.prepareToPlay(kSampleRate, 128);
        if (!lite.loadCircuitFromFile(pedalFile) || !lite.powerAmpProfileActive_)
            return false;
    }
    if (full[0].empty() || fell[0].size() != full[0].size() || alone[0].size() != full[0].size())
        return false;
    bool smooth = lfoGap < 1e-3 && !delayed;
    for (int ch = 0; ch < 2; ++ch) {
        // Only the fades around block 300's stretch: the Lite alone between them is steeper than Full in places.
        const auto fades = [&](int from, int to) { return step(std::vector<float>(fell[ch].begin() + from * 128, fell[ch].begin() + to * 128)); };
        const float handOvers = std::max(fades(299, 301), fades(320, 324));
        std::printf("channel %d largest step full %g, at the hand-overs %g, Full's LFO node vs the shadow's %g V\n", ch, step(full[ch]), handOvers, lfoGap);
        smooth = smooth && fell[ch] != full[ch] && handOvers <= step(full[ch])
            && std::equal(alone[ch].begin(), alone[ch].end() - pad, full[ch].begin() + pad);
    }
    return smooth;
}

// A helper never holds a stage that plays its Lite in a rig with a Full stage, nor a Full drive, whose stand-in plays
// while its helper finishes on its own: with the chain's workers held inside a chunk across callbacks, every callback
// still returns and plays as loud as without the hold; also while the drive's Lite is swapped (the drive plays its input,
// so no block 20 dB down), a control-side engine lock waits and a gate's sidechain gets a cable from the held drive.
// 77 without realtime priority.
int checkHeldLiteStage(const juce::File& amp, const juce::File& drive, const juce::File& wav, bool full) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    constexpr int blocks = 200, held = 100, heldBlocks = 4;
    juce::AudioBuffer<float> clip(1, blocks * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return 1;
    static std::atomic<bool> hold{false};
    static std::atomic<int> stalls{0}, playing{0}, lockedAt{blocks};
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
            for (const auto* id : {"solve_quality", "two_cores"})
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
            for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
                processor.getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
            processor.prepareToPlay(kSampleRate, 128);
            juce::AudioBuffer<float> block(2, 128);
            juce::MidiBuffer midi;
            auto& lite = *processor.slot(1).getAPVTS().getParameter("lite_block");
            lite.setValueNotifyingHost(lite.convertTo0to1(full ? 1.f : 3.f));
            liteFallback::on = true;
            auto& gateLite = *processor.slot(2).getAPVTS().getParameter("lite_block");
            gateLite.setValueNotifyingHost(gateLite.convertTo0to1(3.f));
            if (!processor.loadCircuitFromFile(amp) || !processor.slot(1).loadCircuitFromFile(drive)
                || (full && !processor.slot(2).loadCircuitFromFile(drive.getSiblingFile("Boss NS-2 Noise Suppressor.livewdf")))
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
            std::thread control;
            for (int b = 0; b < blocks; ++b) {
                for (int ch = 0; ch < 2; ++ch)
                    block.copyFrom(ch, 0, clip, 0, b * 128, 128);
                hold = holding && b >= held && b < held + heldBlocks;
                if (full && holding && b == held + 1) {
                    processor.setCables({{1, 2, processor.slot(2).inputJacks().back().name}});
                    control = std::thread([&] {
                        { const std::lock_guard swap(processor.slot(1).tailMutex_); std::this_thread::sleep_for(std::chrono::milliseconds(3)); }
                        const auto lock = processor.lockEngines();
                        lockedAt = playing.load();
                    });
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                playing = b;
                const auto start = std::chrono::steady_clock::now();
                processor.processBlock(block, midi);
                if (b >= held && b < held + heldBlocks)
                    slowestMs = std::max(slowestMs, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
                out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
            }
            hold = false;
            if (control.joinable())
                control.join();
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
    // The blocks the control side holds the engine lock in miss it, as on any lock; it must not take it before the hold ends.
    float worst = 1.f;
    int quietest = -1;
    for (int b = held; b < held + 2 * heldBlocks; ++b)
        if (const float level = std::min(rms(heldOut, b) / std::max(rms(free, b), 1e-9f), rms(free, b) / std::max(rms(heldOut, b), 1e-9f));
            rms(free, b) > 1e-4f && (b < lockedAt - 1 || b > lockedAt) && level < worst)
            worst = level, quietest = b;
    std::printf("workers held %d times, slowest held callback %.2f ms (unheld %.2f), quietest held block vs unheld %.2f at %d, engine locked in %d\n",
                stalls.load(), heldMs, freeMs, worst, quietest, lockedAt.load());
    return heldMs < 20. && worst > (full ? .1f : .5f) && (!full || (stalls > 0 && lockedAt >= held + heldBlocks)) ? 0 : 1;
}

// With LIVEWDF_NO_HELPERS=1, Full and Lite alike, the chain plays every stage on the calling thread and starts no worker.
int checkNoHelpers(const juce::File& amp, const juce::File& drive, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(1, 200 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return 1;
    static std::thread::id caller;
    static std::atomic<int> elsewhere{0};
    caller = std::this_thread::get_id();
    LiveWDFPluginProcessor processor;
    for (const auto* id : {"solve_quality", "stereo"})
        processor.getAPVTS().getParameter(id)->setValueNotifyingHost(1.f);
    processor.prepareToPlay(kSampleRate, 128);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    auto& pedal = processor.slot(1);
    if (!processor.loadCircuitFromFile(amp) || !pedal.loadCircuitFromFile(drive)
        || !waitForBenchmarkPlan(processor, block, midi, true) || !waitForBenchmarkPlan(pedal, block, midi, true))
        return 1;
    processor.chainStall_ = [](int, int, bool) { elsewhere += std::this_thread::get_id() != caller; };
    bool started = false;
    for (const float choice : {1.f, 3.f}) { // Full, then Lite
        for (auto* unit : {&processor, &pedal})
            for (const auto* id : {"lite_block", "lite_block_preamp"}) {
                auto& parameter = *unit->getAPVTS().getParameter(id);
                parameter.setValueNotifyingHost(parameter.convertTo0to1(choice));
            }
        for (int b = 0; b < 200; ++b) {
            if (b % 10 == 0)
                processor.timerCallback(), pedal.timerCallback();
            for (int ch = 0; ch < 2; ++ch)
                block.copyFrom(ch, 0, clip, 0, b * 128, 128);
            processor.processBlock(block, midi);
        }
        for (auto* unit : {&processor, &pedal})
            started = started || unit->rightWorker_.started() || unit->standbyWorker_.started() || (unit->liteAdapt_ && unit->liteAdapt_->started())
                || (unit->preampAdapt_ && unit->preampAdapt_->started()) || std::ranges::any_of(unit->chainWorkers_, &BlockWorker::started);
    }
    std::printf("stages played elsewhere %d, a worker started %d\n", elsewhere.load(), int(started));
    return elsewhere == 0 && !started ? 0 : 1;
}

// A Lite fit's pool plays its processors on a thread of its own while the chain plays: the audio thread's core, which no
// helper may take, stays the one the audio thread runs on. 77 without two cores to put them on, or no calibrated core.
int checkPoolKeepsAudioCpu(const juce::File& pedal) {
    Calibration::start();
    while (Calibration::running())
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    const auto allowed = Calibration::allowedCpus();
    std::vector<int> cpus;
    for (int cpu = 0; cpu < 64 && cpus.size() < 2; ++cpu)
        if (allowed[static_cast<size_t>(cpu)])
            cpus.push_back(cpu);
    wdf::LiveWDFDocument doc;
    std::string error;
    if (cpus.size() < 2 || Calibration::threads() == 0 || !Calibration::pin(pthread_self(), cpus[0]))
        return 77;
    LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, 128);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    processor.processBlock(block, midi);
    const int audio = Calibration::audioCpu();
    std::vector<float> in(4096), out(4096);
    const std::atomic<bool> cancel{false};
    if (!Calibration::pin(pthread_self(), cpus[1]) || !wdf::LiveWDFDocument::loadFromFile(pedal.getFullPathName().toStdString(), doc, error)
        || !litefit::renderJobs({{&doc, {}, in.data(), out.data()}}, {}, 4096, 1, true, cancel))
        return 1;
    std::printf("audio thread noted on cpu %d (it runs on %d); after a pool render on cpu %d: %d\n", audio, cpus[0], cpus[1], Calibration::audioCpu());
    return audio == cpus[0] && Calibration::audioCpu() == cpus[0] ? 0 : 1;
}

// An Auto try plays the amp's Lite while Full warms up unheard beside it: it sounds as the Lite alone, and no callback
// before Full's Preview is ready runs late for it.
bool checkAutoTryInTime(const juce::File& amp, const juce::File& wav) {
    juce::AudioFormatManager formats;
    formats.registerBasicFormats();
    const std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(wav));
    juce::AudioBuffer<float> clip(2, 2000 * 128);
    if (reader == nullptr || !reader->read(&clip, 0, clip.getNumSamples(), 0, true, false))
        return false;
    LiveWDFPluginProcessor trying, lite;
    juce::AudioBuffer<float> block(2, 128), alone(2, 128);
    juce::MidiBuffer midi;
    const auto choose = [](LiveWDFPluginProcessor& processor, float choice) {
        for (const auto* id : {"lite_block", "lite_block_preamp"})
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(processor.getAPVTS().getParameter(id)->convertTo0to1(choice));
    };
    for (auto* processor : {&trying, &lite}) {
        selectMode(*processor, BenchMode::CompiledPreview);
        processor->prepareToPlay(kSampleRate, 128);
        choose(*processor, 3.f);
        if (!processor->loadCircuitFromFile(amp) || !waitForBenchmarkPlan(*processor, block, midi, true))
            return false;
    }
    choose(trying, 2.f); // only now, or a fast machine takes Full during the load
    int warming = 0, late = 0;
    double error = 0., signal = 0.;
    for (int b = 0; b < 2000 && (warming == 0 || trying.sideState_.load() == 1); ++b) {
        // Fake costs that fit, as checkAutoFull's: a reload sets the table's again.
        if (b % 37 == 0)
            trying.costUs_ = trying.powerUs_ = 100, trying.timerCallback(), lite.timerCallback();
        for (int ch = 0; ch < 2; ++ch)
            block.copyFrom(ch, 0, clip, ch, b * 128, 128), alone.copyFrom(ch, 0, clip, ch, b * 128, 128);
        const bool side = trying.sideState_.load() == 1, warm = side && !trying.previewPrepared_;
        const auto start = std::chrono::steady_clock::now();
        trying.processBlock(block, midi);
        warming += warm;
        late += warm && std::chrono::steady_clock::now() - start > std::chrono::duration<double>(128 / kSampleRate);
        lite.processBlock(alone, midi);
        for (int i = 0; side && i < 128; ++i)
            error += std::pow(block.getSample(0, i) - alone.getSample(0, i), 2.f), signal += std::pow(alone.getSample(0, i), 2.f);
    }
    const double db = 10. * std::log10((error + 1e-30) / (signal + 1e-30));
    std::printf("%d blocks played the Lite while Full's Preview loaded, %d of them late; the try %.1f dB off the Lite alone\n", warming,
                late, db);
    return warming > 0 && late < 2 && db < -60.;
}

// A power amp on Full beside a chosen preamp Lite plays split at the cut, which the chain's pipeline plays as a head
// and a tail stage: the player's pick of its Lite there reaches the Lite. 77 without real-time priority for the helpers.
int checkSplitAmpToLite(const juce::File& amp, const juce::File& drive) {
    int result = 77;
    std::thread([&] {
        if (const sched_param priority{10}; pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority) != 0)
            return;
        result = 1;
        LiveWDFPluginProcessor processor(false);
        selectMode(processor, BenchMode::CompiledPreview);
        processor.prepareToPlay(kSampleRate, 128);
        auto& pedal = processor.slot(1);
        const auto choose = [](LiveWDFPluginProcessor& circuit, const char* id, float choice) {
            auto& parameter = *circuit.getAPVTS().getParameter(id);
            parameter.setValueNotifyingHost(parameter.convertTo0to1(choice));
        };
        choose(processor, "lite_block_preamp", 3.f);
        choose(processor, "lite_block", 1.f);
        choose(pedal, "lite_block", 3.f);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (!processor.loadCircuitFromFile(amp) || !pedal.loadCircuitFromFile(drive) || !waitForBenchmarkPlan(processor, block, midi, true)
            || !waitForBenchmarkPlan(pedal, block, midi, true))
            return;
        long long split = 0;
        // Fake costs too big for one thread, so the pipeline plays the chain; a reload sets the table's again.
        const auto play = [&](int ticks) {
            for (int t = 0; t < ticks; ++t) {
                LikeApp::tick(processor);
                for (int b = 0; b < 37; ++b) {
                    for (auto* unit : {&processor, processor.slots_[chain::ampSlot].get(), &pedal})
                        unit->costUs_ = 2000;
                    const auto blocks = processor.planThreadBlocks_;
                    block.clear();
                    processor.processBlock(block, midi);
                    split += processor.chainBlock_->split && processor.planThreadBlocks_ != blocks;
                }
            }
        };
        play(10);
        choose(processor, "lite_block", 3.f);
        play(30);
        std::printf("%lld blocks played the amp split into pipeline stages; after the player picked the power amp's Lite: on its Lite %d, "
                    "switch state %d\n", split, processor.playingLite() & 1, processor.sideState_.load());
        result = split > 0 && (processor.playingLite() & 1) != 0 ? 0 : 1;
    }).join();
    if (result == 77)
        std::printf("no real-time priority, so no helper plays a stage\n");
    return result;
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
        processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(1.f);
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

// A card whose document asks for 2x plays Accurate at the chain's 1x as at the chain's 2x, and Preview at 1x with the warp undone:
// by the filter on Full, by its fit on a Lite alone.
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
    const auto render = [&](int oversampling, float card, float preview, bool withTone = false, float lite = 0.f) {
        const auto& in = withTone ? tone : clip;
        livewdf::LiveWDFPluginProcessor processor;
        processor.getAPVTS().getParameter("solve_quality")->setValueNotifyingHost(preview);
        for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
            processor.getAPVTS().getParameter(id)->setValueNotifyingHost(lite);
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
    // A move to a throw whose Lite was fitted without the filter fades it, to its end within the block and not back.
    // Such a Lite plays alike on Auto, beside its engine, and on Lite.
    wdf::LiveWDFDocument fitted;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(cardFile.getFullPathName().toStdString(), fitted, error))
        return false;
    const auto lastBlock = [&](float choice, bool unmark) {
        livewdf::LiveWDFPluginProcessor processor;
        const auto choose = [&](float lite) {
            for (const auto* id : livewdf::LiveWDFPluginProcessor::liteSwitches)
                setParameter(processor, id, lite);
        };
        prepareCalibrationProcessor(processor, true, 2.f, false, 512);
        choose(1.f);
        livewdf::LikeApp::keepAutoOnLite(processor);
        juce::AudioBuffer<float> block(2, 512);
        juce::MidiBuffer midi;
        if (!processor.loadCircuitDocument(fitted) || !livewdf::waitForBenchmarkPlan(processor, block, midi, true))
            return std::vector<float>{};
        for (int at = 0; at < 16 * 512; at += 512) {
            if (at == 15 * 512)
                choose(choice), livewdf::LikeApp::tick(processor), unmark ? livewdf::LikeApp::unmark(processor) : void();
            for (int ch = 0; ch < 2; ++ch)
                block.copyFrom(ch, 0, tone, 0, at, 512);
            processor.processBlock(block, midi);
        }
        return std::vector<float>(block.getReadPointer(0), block.getReadPointer(0) + 512);
    };
    const auto stays = lastBlock(1.f, false), moves = lastBlock(1.f, true);
    float first = 1.f, most = 0.f, faded = 0.f;
    for (size_t i = 0; i < std::min(stays.size(), moves.size()); ++i) {
        const float off = std::abs(moves[i] - stays[i]);
        first = i == 0 ? off : first, most = std::max(most, off), faded = i < 384 ? 0.f : std::max(faded, off);
    }
    for (auto& section : fitted.profileSections)
        section.modelInline = livewdf::FactorySchematics::folder().getChildFile("power-profiles").getChildFile(section.modelFile).loadFileAsString()
                                  .replace("\"fit_warped\": true", "\"fit_warped\": false").toStdString();
    const auto onAuto = lastBlock(1.f, false), onLite = lastBlock(2.f, false);
    std::printf("Unmarked Lite: first sample %.3g off, at most %.3g, faded %.3g; Auto %s Lite\n", first, most, faded, onAuto == onLite ? "as" : "unlike");
    const double fine = level(render(0, 3.f, 1.f, true));
    const double corrected = level(render(0, 0.f, 1.f, true)) - fine, plain = level(render(0, 1.f, 1.f, true)) - fine,
                 lite = level(render(0, 0.f, 1.f, true, 1.f)) - fine;
    std::printf("card 2x vs chain 2x residue %.3g, vs card 1x %.3g of peak; Preview 20 kHz against 4x: card %.2f dB, 1x %.2f dB, Lite %.2f dB\n",
                apart(card, chain), apart(card, before), corrected, plain, lite);
    return card.size() == static_cast<size_t>(clip.getNumSamples()) && chain.size() == card.size() && apart(card, chain) < 1e-5 && apart(card, before) > 1e-3
        && std::abs(corrected) < .1 && std::abs(plain) > 1. && std::abs(lite) < 1. && first < .1f * most && faded > .9f * most && onAuto == onLite;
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

template <class Interface>
static Interface* hostInterface(livewdf::LiveWDFPluginProcessor& device, const Steinberg::TUID iid) {
    void* found = nullptr;
    device.getVST3ClientExtensions()->queryIAudioProcessor(iid, &found);
    return static_cast<Interface*>(found);
}

static std::uint32_t askForCurve(livewdf::LiveWDFPluginProcessor& device, const std::function<std::uint32_t()>& ask, std::uint32_t after = 0) {
    std::uint32_t counter = 0;
    for (int i = 0; i < 600 && (counter = ask()) <= after; ++i) {
        livewdf::LikeApp::tick(device);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return counter > after ? counter : 0;
}

// A host's EQ curve is what Preview Full plays, and goes with the device. `knobs`: a knob and its 0..1, or a switch and its throw.
static bool checkEqCurve(const juce::File& eqFile, int count, char** knobs) {
    livewdf::LiveWDFPluginProcessor eq;
    const auto set = [&](const juce::String& id, float value) { eq.getAPVTS().getParameter(id)->setValueNotifyingHost(value); };
    eq.timedFallback_ = false;
    for (const char* id : {"lite_eqs", "chain_input"})
        set(id, 0.f);
    eq.prepareToPlay(kSampleRate, 128);
    livewdf::EqCurve curve{};
    if (!eq.loadCircuitFromFile(eqFile))
        return false;
    auto* host = hostInterface<livewdf::IEqCurve>(eq, livewdf::IEqCurve_iid);
    const auto ask = [&] { return host->eqCurve(curve); };
    const auto before = askForCurve(eq, ask);
    for (int i = 0; i + 1 < count; i += 2) {
        const auto named = [&](const auto& group) { return group.name == knobs[i]; };
        const auto pots = eq.getPotGroups();
        const auto switches = eq.getSwitchGroups();
        if (const auto pot = std::ranges::find_if(pots, named); pot != pots.end())
            set("pot_" + juce::String(static_cast<int>(pot - pots.begin())), std::stof(knobs[i + 1]));
        else if (const auto sw = std::ranges::find_if(switches, named); sw != switches.end())
            eq.setSwitchGroupPosition(static_cast<int>(sw - switches.begin()), std::stoi(knobs[i + 1]));
        else
            return false;
    }
    if (before == 0 || (count > 0 && askForCurve(eq, ask, before) == 0))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    if (!livewdf::waitForBenchmarkPlan(eq, block, midi, true))
        return false;
    constexpr int settle = 48000, sweep = 5 * 48000, total = settle + sweep + 48000;
    std::vector<double> in(total), out(total);
    for (int n = 0; n < sweep; ++n) {
        const double at = n / static_cast<double>(sweep), octaves = std::log(23000. / 10.);
        in[static_cast<size_t>(settle + n)] = .01 * std::sin(2. * kPi * 10. * sweep / kSampleRate / octaves * (std::exp(at * octaves) - 1.))
            * std::min({1., at * 20., (1. - at) * 200.});
    }
    for (int at = 0; at < total; at += 128) {
        if (at < settle)
            livewdf::LikeApp::tick(eq);
        for (int i = 0; i < 256; ++i)
            block.setSample(i / 128, i % 128, static_cast<float>(in[static_cast<size_t>(at + i % 128)]));
        eq.processBlock(block, midi);
        for (int i = 0; i < 128; ++i)
            out[static_cast<size_t>(at + i)] = block.getSample(0, i);
    }
    const double scale = 20. * std::log10(eq.getCircuitOutputFullScaleVolts() / eq.getCurrentDocument().inputVoltsPerFullScale());
    double worst = 0.;
    std::printf("hz,curve_db,played_db\n");
    for (int i = 0; i < livewdf::EqCurve::points; ++i) {
        const auto w = std::polar(1., -2. * kPi * curve.hz[i] / kSampleRate);
        std::complex<double> x, y;
        for (size_t n = static_cast<size_t>(total); n-- > static_cast<size_t>(settle);)
            x = x * w + in[n], y = y * w + out[n] - out[static_cast<size_t>(settle) - 1];
        const double played = 20. * std::log10(std::abs(y / x)) + scale;
        std::printf("%.2f,%.3f,%.3f\n", curve.hz[i], curve.db[i], played);
        worst = std::max(worst, std::abs(played - curve.db[i]));
    }
    std::printf("worst difference %.3f dB\n", worst);
    eq.clearCircuit();
    return worst <= .2 && ask() == 0;
}

// A host's compressor curve is where Preview Full settles, its input level reads true, and the curve goes with the device.
static bool checkCompressorCurve(const juce::File& file, const juce::String& settings, double within) {
    using namespace livewdf;
    LiveWDFPluginProcessor device(false);
    if (!openDynamics(device, file, settings, false))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    device.processBlock(block, midi);
    CompressorCurve curve{};
    auto* host = hostInterface<ICompressorCurve>(device, ICompressorCurve_iid);
    const auto ask = [&] { return host->compressorCurve(curve); };
    if (askForCurve(device, ask) == 0)
        return false;
    std::printf("attack %.2f to %.2f ms, release %.0f to %.0f ms\nin,curve_db,played_db,envelope,gain_reduction\n", curve.attackMs[0], curve.attackMs[1], curve.releaseMs[0], curve.releaseMs[1]);
    double worst = 0.;
    long long sample = 0;
    for (const double dbfs : {-40., -30., -20., -12., -6., 0.}) {
        double power = 0.;
        for (int b = 0; b < 1500; ++b) {
            for (int i = 0; i < 128; ++i, ++sample)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, static_cast<float>(std::pow(10., dbfs / 20.) * std::sin(2. * kPi * 1000. * sample / kSampleRate)));
            if (b % 38 == 0)
                LikeApp::tick(device);
            device.processBlock(block, midi);
            for (int i = 0; b >= 1125 && i < 128; ++i)
                power += block.getSample(0, i) * block.getSample(0, i);
        }
        const double played = 10. * std::log10(2. * power / (375 * 128) + 1e-30);
        const double at = (dbfs + 60.) / 72. * (CompressorCurve::points - 1);
        const auto below = static_cast<size_t>(at);
        const double drawn = std::lerp(curve.outDb[below], curve.outDb[below + 1], at - static_cast<double>(below));
        float reduction, envelope;
        host->meters(reduction, envelope);
        std::printf("%.0f,%.2f,%.2f,%.2f,%.2f\n", dbfs, drawn, played, envelope, reduction);
        worst = std::max({worst, std::abs(drawn - played), std::abs(static_cast<double>(envelope) - dbfs)});
    }
    std::printf("worst difference %.2f dB\n", worst);
    device.clearCircuit();
    return worst <= within && ask() == 0;
}

static bool checkEqLiteFailedMove(const juce::File& eqFile) {
    auto play = [&, midi = juce::MidiBuffer()](float lite, int moveAt) mutable {
        livewdf::LiveWDFPluginProcessor eq;
        const auto set = [&](const char* id, float value) { auto* p = eq.getAPVTS().getParameter(id); p->setValueNotifyingHost(p->convertTo0to1(value)); };
        eq.timedFallback_ = false, set("lite_eqs", lite), set("oversampling", 0.f), set("solve_quality", 1.f);
        eq.prepareToPlay(kSampleRate, 128);
        eq.loadCircuitFromFile(eqFile);
        set("pot_0", 1.f), set("pot_2", 1.f), set("pot_1", 0.f);
        juce::AudioBuffer<float> block(2, 128);
        for (int at = 0; at < 1500; ++at) {
            if (at == moveAt) set("pot_3", 0.f);
            for (int i = 0; i < 256; ++i) block.setSample(i / 128, i % 128, static_cast<float>(.2 * (std::sin(.013 * (128 * at + i % 128)) + std::sin(.13 * (128 * at + i % 128)))));
            livewdf::LikeApp::tick(eq);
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

// An EQ whose circuit needs more biquads than one player layer holds plays its Lite.
static bool checkEqLiteManySections(const juce::File& eqFile) {
    livewdf::LiveWDFPluginProcessor eq;
    setParameter(eq, "lite_eqs", 2.f);
    eq.prepareToPlay(44100., 256);
    if (!eq.loadCircuitFromFile(eqFile))
        return false;
    for (size_t knob = 0; knob < eq.getPotGroups().size(); ++knob)
        setParameter(eq, eq.potParameterId(static_cast<int>(knob)).toRawUTF8(), .74f);
    const auto switches = eq.getSwitchGroups();
    for (int i = 0; i < static_cast<int>(switches.size()); ++i)
        eq.setSwitchGroupPosition(i, switches[static_cast<size_t>(i)].name != "EQ Bypass");
    juce::AudioBuffer<float> block(2, 256);
    juce::MidiBuffer midi;
    for (int i = 0; i < 600 && eq.lastError().empty(); ++i) {
        livewdf::LikeApp::tick(eq);
        block.clear();
        eq.processBlock(block, midi);
        if (livewdf::LikeApp::litePlays(eq))
            return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::fprintf(stderr, "%s\n", eq.lastError().c_str());
    return false;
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

// An EQ on Lite holds no engine, and one restored from its state plays the saved Lite, bit for bit as an instance on Auto
// that keeps its engine, from the first block and through a knob move.
bool checkEqLiteRestored(const juce::File& device) {
    juce::MemoryBlock state;
    std::vector<float> expected;
    for (int unit = 0; unit < 3; ++unit) { // Auto, Lite, and Lite restored
        LiveWDFPluginProcessor p(false);
        p.timedFallback_ = false;
        if (unit == 2) {
            for (int other = 0; other < 64; ++other) // leaves only the state to bring the Lite
                LiveWDFPluginProcessor::keptEq({static_cast<std::uint64_t>(other), 0., {}}, std::make_shared<LiveWDFPluginProcessor::EqDerivation>());
            p.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
            if (!p.eqDerived_)
                return std::fprintf(stderr, "the state brought no Lite\n"), false;
            p.prepareToPlay(kSampleRate, 128);
        } else {
            setParameter(p, "lite_eqs", unit == 0 ? 1.f : 2.f);
            setParameter(p, "stereo", 1.f);
            p.prepareToPlay(kSampleRate, 128);
            if (!p.loadCircuitFromFile(device))
                return false;
            p.getStateInformation(state);
        }
        juce::Random random(1);
        juce::MidiBuffer midi;
        juce::AudioBuffer<float> block(2, 128);
        std::vector<float> played;
        for (int b = 0; b < 200; ++b) {
            if (!p.eqDerived_ || (p.leftEngine_ != nullptr) != (unit == 0))
                return std::fprintf(stderr, "unit %d block %d: Lite %d, engine %d\n", unit, b, p.eqDerived_, p.leftEngine_ != nullptr), false;
            for (int i = 0; i < 256; ++i)
                block.setSample(i / 128, i % 128, .2f * (random.nextFloat() - .5f));
            if (b == 100)
                setParameter(p, "pot_0", .8f);
            if (b > 0)
                p.deriveEqLight(true);
            p.processBlock(block, midi);
            for (int ch = 0; ch < 2; ++ch)
                played.insert(played.end(), block.getReadPointer(ch), block.getReadPointer(ch) + 128);
        }
        if (unit == 0)
            expected = played;
        else if (played != expected)
            return std::fprintf(stderr, "unit %d plays something else\n", unit), false;
    }
    // Both run the circuit at 96 kHz, but only the second needs its top end corrected.
    for (const bool oversampled : {true, false}) {
        LiveWDFPluginProcessor p(false);
        setParameter(p, "oversampling", oversampled ? 1.f : 0.f);
        p.prepareToPlay(oversampled ? 48000. : 96000., 128);
        if (!p.loadCircuitFromFile(device) || !p.eqTaken_.second || (p.eqTaken_.second->warp != nullptr) != (p.warpCorrected_ && !oversampled))
            return std::fprintf(stderr, "the correction does not follow the oversampling\n"), false;
    }
    return true;
}

// A linked compressor on Lite holds no engine, also when Stereo circuits comes on after the load, and plays bit for bit as
// one on Auto, which keeps its engine.
bool checkLinkedLiteAlone(const juce::File& device) {
    std::vector<float> expected;
    for (int unit = 0; unit < 3; ++unit) { // Auto, Lite, and Lite linked after the load
        LiveWDFPluginProcessor p(false);
        p.timedFallback_ = false;
        setParameter(p, "lite_dynamics", unit == 0 ? 1.f : 2.f);
        setParameter(p, "stereo", unit == 2 ? 0.f : 1.f);
        p.prepareToPlay(kSampleRate, 128);
        if (!p.loadCircuitFromFile(device))
            return false;
        setParameter(p, "stereo", 1.f);
        p.applyPendingCircuitOptions();
        if (!p.dynamicsWhole_ || p.linkOut_ < 0 || (p.leftEngine_ != nullptr) != (unit == 0))
            return std::fprintf(stderr, "unit %d: Lite %d, link %d, engine %d\n", unit, p.dynamicsWhole_, p.linkOut_, p.leftEngine_ != nullptr), false;
        juce::Random random(1);
        juce::MidiBuffer midi;
        juce::AudioBuffer<float> block(2, 128);
        std::vector<float> played;
        for (int b = 0; b < 200; ++b) {
            for (int i = 0; i < 256; ++i)
                block.setSample(i / 128, i % 128, (i < 128 ? 1.f : .1f) * (random.nextFloat() - .5f));
            p.processBlock(block, midi);
            for (int ch = 0; ch < 2; ++ch)
                played.insert(played.end(), block.getReadPointer(ch), block.getReadPointer(ch) + 128);
        }
        if (unit == 0)
            expected = played;
        else if (played != expected)
            return std::fprintf(stderr, "unit %d plays something else\n", unit), false;
    }
    // In a slot and in the amp's place: what a host writes again after restoring a state loads nothing, Stereo circuits reloads
    // the Lite alone, and the copy a moved switch crosses over to is a Lite alone too.
    for (const int place : {0, chain::ampSlot}) {
        LiveWDFPluginProcessor saved(false), rig(false);
        setParameter(saved, "stereo", 0.f);
        if (!saved.slot(place).loadCircuitFromFile(device))
            return false;
        saved.slot(place).setBlockLite(false, 2);
        juce::MemoryBlock state;
        saved.getStateInformation(state);
        rig.prepareToPlay(kSampleRate, 128);
        rig.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
        auto& unit = rig.slot(place);
        const auto loads = [&] { return LikeApp::tick(rig), unit.engineGeneration_; };
        const auto liteAlone = [&] { return unit.dynamicsWhole_ && !unit.leftEngine_ && (!unit.copy_ || !unit.copy_->leftEngine_); };
        const auto restored = loads();
        setParameter(rig, place == 0 ? "compressor_quality" : "lite_block", 3.f);
        setParameter(rig, "lite_block_preamp", 3.f);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            setParameter(rig, id, 2.f);
        const bool idle = loads() == restored && unit.sideState_ == 0 && liteAlone();
        setParameter(rig, "stereo", 1.f);
        const bool linked = loads() == restored + 1 && unit.linkOut_ >= 0 && unit.sideState_ == 0 && liteAlone();
        const auto groups = unit.getSwitchGroups();
        const auto inOut = static_cast<int>(std::ranges::find(groups, "Compressor In / Out", &wdf::LiveControlGroup::name) - groups.begin());
        // The Lite follows this switch without a load; gating a part, here one off at both throws, still takes one.
        auto& gated = unit.currentDoc_.components.emplace_back();
        gated.id = "GATED", gated.type = "res";
        gated.properties = {{"enabledBy", groups[static_cast<size_t>(inOut)].members.front().id}, {"enabledAt", ""}};
        unit.setSwitchGroupPosition(inOut, 1 - unit.getSwitchGroupPosition(inOut));
        loads();
        if (!idle || !linked || !liteAlone() || (unit.copy_ != nullptr) != (place == 0))
            return std::fprintf(stderr, "place %d: idle %d, linked %d, Lite alone %d, copy %d\n", place, idle, linked, liteAlone(), unit.copy_ != nullptr), false;
    }
    return true;
}

// A path saved in an older build's factory folder names this version's file, and a user's own path stays as it is.
bool checkOlderFactoryPath(const juce::File& device) {
    if (FactorySchematics::ensureInstalled().failed())
        return false;
    const auto sheet = device.getRelativePathFrom(device.getParentDirectory().getParentDirectory());
    const auto own = FactorySchematics::userFolder().getChildFile(sheet);
    return FactorySchematics::current(FactorySchematics::userFolder().getChildFile("Factory").getChildFile(sheet)) == FactorySchematics::folder().getChildFile(sheet)
        && FactorySchematics::current(own) == own;
}

// An EQ's shipped network is the one its sheet makes now, and at any knobs and switches it steps as the engine does.
// With `writeTo` it writes the network there instead.
bool checkEqNetwork(const juce::File& eq, const juce::File& writeTo) {
    LiveWDFPluginProcessor p(false);
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        setParameter(p, id, 2.f);
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(eq))
        return false;
    const auto section = p.currentDoc_.sections().front();
    const auto input = static_cast<size_t>(p.inSourceIndex_);
    std::string error;
    auto network = EqNetwork::of(p.settledControlCircuit_, p.baseSourceValues_, input, p.outNodeIndex_, error);
    if (!network)
        return std::fprintf(stderr, "%s\n", error.c_str()), false;
    network->fingerprint = p.currentDoc_.sectionFingerprint(section);
    if (writeTo != juce::File())
        return writeTo.replaceWithText(network->json(), false, false, "\n");
    const auto shipped = FactorySchematics::folder().getChildFile("power-profiles").getChildFile(section.modelFile).loadFileAsString().toStdString();
    if (network->json() != shipped || !(network = EqNetwork::load(shipped)))
        return std::fprintf(stderr, "%s is not this sheet's: write it again with --write-eq-network\n", section.modelFile.c_str()), false;
    juce::Random random(1);
    double worst = 0.;
    for (int setting = 0; setting < 8; ++setting) {
        EqLight::Moves pots, varRes, resistors;
        p.controlMoves(pots, varRes, resistors);
        for (auto* knobs : {&pots, &varRes})
            for (auto& [index, position] : *knobs)
                position = setting < 2 ? setting : random.nextDouble();
        resistors.clear();
        for (const auto& contacts : p.switchTargets_)
            for (const int closed = contacts.resistors[static_cast<size_t>(random.nextInt(static_cast<int>(contacts.resistors.size())))]; const int resistor : contacts.resistors)
                if (resistor >= 0) resistors.emplace_back(resistor, resistor == closed ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms);
        const auto exact = EqLight::engineStep(p.settledControlCircuit_, kSampleRate, pots, varRes, resistors, p.baseSourceValues_, input, p.outNodeIndex_, error);
        const auto step = network->at(kSampleRate, pots, varRes, resistors, error);
        if (!exact || !step)
            return std::fprintf(stderr, "%s\n", error.c_str()), false;
        for (size_t i = 0; i < exact->jacobian.size(); ++i)
            worst = std::max(worst, std::abs(step->jacobian[i] - exact->jacobian[i]));
        worst = std::max(worst, std::abs(step->outputDc - exact->outputDc));
    }
    std::printf("worst difference from the engine's step %.2e\n", worst);
    auto edited = p.currentDoc_;
    std::ranges::find(edited.components, "pot", &wdf::SchematicComponent::type)->properties["taper"] = "W";
    return worst < 1e-6 && p.loadCircuitDocument(edited, false) && p.eqNetworks_[0] && p.eqNetworks_[0]->sameTapers(p.settledControlCircuit_);
}

// An export derives a moving card's correction once per fade, so a knob that stops within one still ends on its own.
bool checkExportKnobStop(const juce::File& device) {
    LiveWDFPluginProcessor p(false);
    prepareCalibrationProcessor(p, false, 2.f, false, 64);
    setParameter(p, "accurate_export", 0.f);
    setParameter(p, "solve_quality", 1.f);
    if (!p.loadCircuitFromFile(device))
        return false;
    juce::AudioBuffer<float> block(2, 64);
    juce::MidiBuffer midi;
    const auto settled = [&] {
        block.clear();
        p.processBlock(block, midi);
        EqLight::Moves pots, varRes, resistors;
        return p.eqDerivedKey_ == p.controlMoves(pots, varRes, resistors);
    };
    bool stopped = true;
    for (int move = 0; move < 20; ++move) {
        setParameter(p, "pot_0", .2f + .02f * static_cast<float>(move));
        stopped = settled();
    }
    for (int still = 0; still < 10; ++still)
        settled();
    return !stopped && settled();
}

// Live, an EQ's Lite takes a drag's positions more often than the tick's ten times a second and ends on the last, moved on
// the message thread or by a host's audio thread, and with nothing moving its thread never wakes.
bool checkEqLiteFollows(const juce::File& eq) {
    LiveWDFPluginProcessor p(false);
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        setParameter(p, id, 2.f);
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(eq))
        return false;
    const auto tick = [&](int count) {
        for (int i = 0; i < count; ++i, juce::Thread::sleep(100))
            p.timerCallback();
    };
    bool follows = true;
    for (const bool onAudio : {false, true}) {
        int models = 0;
        std::atomic<bool> dragged{false};
        const auto drag = [&] {
            juce::AudioBuffer<float> block(2, 128);
            juce::MidiBuffer midi;
            std::vector<double> taken;
            for (int move = 0; move <= 400; ++move, juce::Thread::sleep(3)) {
                setParameter(p, "pot_0", static_cast<float>(move) / 400.f);
                if (onAudio)
                    block.clear(), p.processBlock(block, midi);
                if (const std::lock_guard lock(p.loadMutex_); std::exchange(taken, std::get<2>(p.eqTaken_.first)) != taken)
                    ++models;
            }
            dragged = true;
        };
        if (onAudio) {
            std::thread host(drag);
            while (!dragged)
                tick(1);
            host.join();
        } else
            drag();
        tick(15);
        const auto wakes = p.movement_.knobs->wakes();
        tick(10);
        EqLight::Moves pots, varRes, resistors;
        const bool ends = std::get<2>(p.eqTaken_.first) == p.controlMoves(pots, varRes, resistors), sleeps = p.movement_.knobs->wakes() == wakes;
        std::printf("%s thread: %d models in a drag, ends %d, sleeps %d\n", onAudio ? "audio" : "message", models, ends, sleeps);
        follows = follows && models > 20 && ends && sleeps;
    }
    // A first move off the message thread is followed without a tick.
    std::thread([&p] { setParameter(p, "pot_0", .5f); }).join();
    const auto followed = [&p] {
        const std::lock_guard lock(p.loadMutex_);
        EqLight::Moves pots, varRes, resistors;
        return std::get<2>(p.eqTaken_.first) == p.controlMoves(pots, varRes, resistors);
    };
    for (int ms = 0; ms < 10000 && !followed(); ms += 10)
        juce::Thread::sleep(10);
    follows = follows && followed();
    // Closed while it loads, with a knob on the move.
    for (int ms = 0; ms < 40; ms += 2) {
        LiveWDFPluginProcessor closing(false);
        closing.prepareToPlay(kSampleRate, 128);
        closing.loadAsync([&closing, &eq] { return closing.loadCircuitFromFile(eq); }, {}, nullptr);
        setParameter(closing, "pot_0", .3f);
        juce::Thread::sleep(ms);
    }
    return follows;
}

// A Lite that rested on silence goes on as one that never did, after a block missed or a knob turned meanwhile too.
bool checkLiteRest(const juce::File& device) {
    LiveWDFPluginProcessor rests(false), plays(false);
    for (auto* p : {&rests, &plays}) {
        p->setBlockLite(false, 2);
        p->timedFallback_ = false;
        p->prepareToPlay(kSampleRate, 128);
        if (!p->loadCircuitFromFile(device))
            return false;
        p->deriveEqLight(true);
    }
    constexpr int second = 375, silence = 60 * second; // blocks: a slow release needs most of them
    juce::Random random(1);
    juce::MidiBuffer midi;
    float worst = 0.f;
    bool rested = false;
    for (int b = 0; b < 2 * silence + 3 * second; ++b) {
        const int at = b % (silence + second);
        juce::AudioBuffer<float> heard(2, 128), expected(2, 128);
        for (int i = 0; i < 256; ++i)
            heard.setSample(i / 128, i % 128, at < second ? random.nextFloat() - .5f : 0.f);
        expected.makeCopyOf(heard);
        if (b == 2 * silence + second)
            for (auto* p : {&rests, &plays})
                setParameter(*p, "pot_0", .3f), p->deriveEqLight(true);
        plays.sharedQuiet_ = 0;
        const auto held = b == silence ? rests.lockEngines() : std::unique_lock<std::mutex>(); // a block missed while it rests
        std::async(held ? std::launch::async : std::launch::deferred, [&] { rests.processBlock(heard, midi); }).wait();
        plays.processBlock(expected, midi);
        rested |= b == silence + second - 1 && rests.sharedQuiet_ >= LiveWDFPluginProcessor::kSettleSeconds * kSampleRate;
        for (int ch = 0; ch < 2; ++ch)
            expected.addFrom(ch, 0, heard, ch, 0, 128, -1.f);
        worst = std::max(worst, expected.getMagnitude(0, 128));
    }
    std::printf("rested %d, at most %.2e off\n", rested, worst);
    return rested && worst < 1e-6f;
}

// The reduced matrix a sweep solves gives the step's own response at every frequency.
bool checkEqSweep(const juce::File& eq) {
    LiveWDFPluginProcessor p(false);
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(eq))
        return false;
    EqLight::Moves pots, varRes, resistors;
    p.controlMoves(pots, varRes, resistors);
    std::string error;
    const auto step = EqLight::engineStep(p.settledControlCircuit_, 4. * kSampleRate, pots, varRes, resistors, p.baseSourceValues_,
                                          static_cast<size_t>(p.inSourceIndex_), p.outNodeIndex_, error);
    if (!step)
        return std::fprintf(stderr, "%s\n", error.c_str()), false;
    const size_t n = step->n;
    std::vector<double> a, b, c(step->jacobian.end() - static_cast<std::ptrdiff_t>(n + 1), step->jacobian.end() - 1);
    for (size_t i = 0; i < n * (n + 1); ++i)
        (i % (n + 1) == n ? b : a).push_back(step->jacobian[i]);
    auto reducedA = a, reducedB = b, reducedC = c;
    toHessenberg(reducedA, reducedB, std::array{reducedC.data()}, n);
    double worst = 0.;
    for (double hz = 20.; hz < 20000.; hz *= 1.05) {
        const auto z = std::polar(1., juce::MathConstants<double>::twoPi * hz / (4. * kSampleRate));
        const auto x = resolvent(a, b, n, z), y = resolvent(reducedA, reducedB, n, z, 1);
        const std::complex<double> direct = step->jacobian.back();
        const auto exact = std::inner_product(x.begin(), x.end(), c.begin(), direct), reduced = std::inner_product(y.begin(), y.end(), reducedC.begin(), direct);
        worst = std::max(worst, std::abs(reduced - exact) / std::abs(exact));
    }
    std::printf("worst difference from the unreduced step %.1f dB\n", 20. * std::log10(worst));
    return worst < 1e-6;
}

// On Lite a throw the fitted Lite does not have is heard within half a second, whatever the switch for an amp's preamp is on.
bool checkSwitchHeard(const juce::File& eq) {
    LiveWDFPluginProcessor p(false);
    p.quickRig_ = true; // reloads in place, as LiveWDF and the Synth do; a playing Rig builds the throw beside it
    p.timedFallback_ = false;
    setParameter(p, "lite_eqs", 2.f);
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(eq))
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto play = [&] {
        for (int i = 0; i < 188; ++i) {
            if (i % 37 == 0)
                p.timerCallback();
            block.clear();
            p.processBlock(block, midi);
        }
    };
    play();
    const auto switches = p.getSwitchGroups();
    const auto trough = std::ranges::find(switches, std::string("Mid Trough"), &wdf::LiveControlGroup::name);
    if (trough == switches.end())
        return false;
    p.setSwitchGroupPosition(static_cast<int>(trough - switches.begin()), 1);
    play();
    return p.eqLight_ && p.sideState_.load() == 0;
}

// On Lite every throw of a device's switches plays a Lite and builds no Full engine; a reversed phase turns the Lite's output over.
bool checkLiteEveryThrow(const juce::File& device) {
    LiveWDFPluginProcessor p(false);
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        setParameter(p, id, 2.f);
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(device))
        return false;
    juce::AudioBuffer<float> drawn(2, 128), moved(2, 128);
    const auto play = [&](juce::AudioBuffer<float>& block) {
        juce::MidiBuffer midi;
        for (int b = 0; b < 400; ++b) {
            LikeApp::tick(p);
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .05f * std::sin(juce::MathConstants<float>::twoPi * static_cast<float>(i) / 128.f));
            p.processBlock(block, midi);
        }
    };
    play(drawn);
    const auto groups = p.getSwitchGroups();
    for (int g = 0; g < static_cast<int>(groups.size()); ++g) {
        const int from = p.getSwitchGroupPosition(g);
        for (int at = 0; at < p.getSwitchGroupThrowCount(g); ++at) {
            p.setSwitchGroupPosition(g, at);
            play(moved);
            double product = 0.;
            for (int i = 0; i < 128; ++i)
                product += static_cast<double>(drawn.getSample(0, i)) * moved.getSample(0, i);
            if (p.leftEngine_ || !p.litePlaying() || (groups[static_cast<size_t>(g)].name == "Phase" && (product > 0.) != (at == from))) {
                std::fprintf(stderr, "%s: %s throw %d plays no Lite of its own\n", device.getFileName().toRawUTF8(), groups[static_cast<size_t>(g)].name.c_str(), at);
                return false;
            }
        }
        p.setSwitchGroupPosition(g, from);
    }
    return true;
}

// The host's full_ready: 1 on an empty instance, 0 from a load on Full until its plan is in, 1 at once on the device's
// Lite, which holds no Full engine until Full is asked for, and 0 while a load runs.
bool checkFullReady(const juce::File& device) {
    LiveWDFPluginProcessor p(false);
    p.prepareToPlay(kSampleRate, 128);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto ready = [&] {
        p.timerCallback();
        return p.getAPVTS().getParameter("full_ready")->getValue() > .5f;
    };
    const auto settles = [&] {
        for (const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30); std::chrono::steady_clock::now() < until;
             std::this_thread::sleep_for(std::chrono::milliseconds(2))) {
            if (ready())
                return true;
            block.clear();
            p.processBlock(block, midi);
        }
        return false;
    };
    const auto choose = [&](float choice) {
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            setParameter(p, id, choice);
    };
    const auto lite = [&](float choice) {
        choose(choice);
        return p.loadCircuitFromFile(device);
    };
    if (!ready() || !lite(0.f) || ready() || !settles() || !lite(2.f) || !ready() || p.leftEngine_ || !lite(1.f))
        return false;
    // Lite asked for while Auto plays it drops the engine without a reload, which would click.
    const auto generation = LikeApp::generation(p);
    choose(2.f);
    if (!ready() || p.leftEngine_ || LikeApp::generation(p) != generation)
        return false;
    choose(0.f);
    if (ready() || !settles() || !p.leftEngine_ || p.litePlaying())
        return false;
    std::promise<void> gate;
    p.loadAsync([opened = gate.get_future().share()] {
        opened.wait();
        return true;
    });
    const bool midLoad = ready();
    gate.set_value();
    return !midLoad && settles();
}

// In a HOME without stored core speeds, a host that opens the editor hears the device from its first block.
bool checkPlaysWithEditor(const juce::File& device) {
    juce::AudioProcessor::setTypeOfNextNewPlugin(juce::AudioProcessor::wrapperType_VST3);
    LiveWDFPluginProcessor p(false);
    juce::AudioProcessor::setTypeOfNextNewPlugin(juce::AudioProcessor::wrapperType_Undefined);
    const auto canPlay = [&] {
        LikeApp::tick(p);
        const auto* parameter = p.getAPVTS().getParameter("can_play");
        return parameter != nullptr && parameter->getValue() > .5f;
    };
    const bool early = canPlay();
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(device))
        return false;
    const std::unique_ptr<juce::AudioProcessorEditor> editor(p.createEditorAndMakeActive());
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto start = std::chrono::steady_clock::now();
    const auto seconds = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
    int blocks = 0;
    do {
        for (int i = 0; i < 128; ++i)
            for (int ch = 0; ch < 2; ++ch)
                block.setSample(ch, i, .1f * std::sin(.03f * static_cast<float>(i)));
        p.processBlock(block, midi);
    } while (++blocks && block.getMagnitude(0, 128) < 1e-4f && seconds() < 30.);
    std::printf("first sound in block %d, %.3f s after the editor opened\n", blocks, seconds());
    return blocks == 1 && !early && canPlay();
}

// Offline with Accurate export off a block on Lite plays its Lite and any other Full; with it on every block plays Full.
bool checkOfflineFull(const std::vector<juce::File>& devices) {
    const auto play = [](const juce::File& device, float choice, bool offline, bool& back, float accurate = 0.f, float fourTimes = 0.f, bool apart = false) {
        LiveWDFPluginProcessor p(false);
        sectionsApart::on = apart;
        p.timedFallback_ = false;
        setParameter(p, "accurate_export", accurate), setParameter(p, "export_4x", fourTimes);
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            setParameter(p, id, choice);
        p.prepareToPlay(kSampleRate, 128);
        std::vector<float> out;
        if (!p.loadCircuitFromFile(device))
            return out;
        p.setNonRealtime(offline && !apart);
        p.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        if (apart) {
            if (!waitForBenchmarkPlan(p, block, midi, true))
                return out;
            p.setNonRealtime(offline);
        }
        for (int at = 0; at < 200 * 128; at += 128) {
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .1f * std::sin(.03f * static_cast<float>(at + i)));
            p.processBlock(block, midi);
            out.insert(out.end(), block.getReadPointer(0), block.getReadPointer(0) + 128);
        }
        if (apart && !LikeApp::apart(p))
            return std::vector<float>{};
        p.setNonRealtime(false);
        for (int i = 0; i < 1000 && !(back = p.litePlaying() == (choice > 0.f)); ++i)
            LikeApp::tick(p), p.processBlock(block, midi);
        return out;
    };
    bool passed = true;
    for (const auto& device : devices) {
        std::array<bool, 6> back{};
        const auto full = play(device, 0.f, true, back[0]), automatic = play(device, 1.f, true, back[1]), lite = play(device, 2.f, true, back[2], 0.f, 1.f);
        const auto live = play(device, 2.f, false, back[3]);
        const auto exact = play(device, 0.f, true, back[4], 1.f), exactLite = play(device, 2.f, true, back[5], 1.f);
        const auto db = [](const std::vector<float>& x, const std::vector<float>& of) {
            double power = 1e-30, difference = 0.;
            for (size_t i = 0; i < of.size() && x.size() == of.size(); ++i)
                power += of[i] * of[i], difference += (x[i] - of[i]) * (x[i] - of[i]);
            return x.size() == of.size() && power > 1e-3 ? 10. * std::log10(difference / power + 1e-30) : 0.;
        };
        std::printf("%s offline: Auto against Full %.1f dB, Lite against Full %.1f dB, against the live Lite %.1f dB, accurate %.1f dB against Full; live again Full %d, Lite %d\n",
                    device.getFileName().toRawUTF8(), db(automatic, full), db(lite, full), db(lite, live), db(exactLite, exact), back[0], back[2]);
        if (devices.size() > 1 && device == devices[1]) {
            bool unused = false;
            const auto heard = play(device, 0.f, false, unused, 0.f, 0.f, true);
            const auto exported = play(device, 0.f, true, unused, 0.f, 0.f, true);
            std::printf("split export against live %.1f dB\n", db(exported, heard));
            passed &= db(exported, heard) == -300.;
        }
        passed &= db(automatic, full) < -120. && db(lite, full) > -60. && db(lite, live) < -100. && db(exactLite, exact) < -100. && back[0] && back[2];
    }
    return passed;
}

// A host's eq_quality is the EQ slot's own block choice: Full there plays that slot Full, full_ready 0 until its plan is in,
// while the same EQ in slot 1 stays on its kind's Lite; a state with the choice only in the slot's own state brings it back.
bool checkSlotQuality(const juce::File& eq) {
    LiveWDFPluginProcessor p(false);
    p.prepareToPlay(kSampleRate, 128);
    setParameter(p, "lite_eqs", 2.f);
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto ready = [&] {
        LikeApp::tick(p);
        return p.getAPVTS().getParameter("full_ready")->getValue() > .5f;
    };
    const auto settles = [&] {
        for (const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30); std::chrono::steady_clock::now() < until;
             std::this_thread::sleep_for(std::chrono::milliseconds(2))) {
            if (ready())
                return true;
            block.clear();
            p.processBlock(block, midi);
        }
        return false;
    };
    LikeApp::tick(p); // the slots tick empty first, as in a rig the user fills
    if (!p.slot(1).loadCircuitFromFile(eq) || !p.slot(6).loadCircuitFromFile(eq) || !settles() || !p.slot(6).litePlaying())
        return false;
    setParameter(p, "eq_quality", 1.f);
    const bool compiling = !ready();
    if (!compiling || !settles() || p.slot(6).litePlaying() || !p.slot(1).litePlaying())
        return false;
    juce::MemoryBlock saved;
    p.getStateInformation(saved);
    LiveWDFPluginProcessor restored(false);
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    // Hosts find parameters by their names: the ten block choices are told apart by name alone.
    std::set<juce::String> names;
    for (const auto* id : {"lite_block", "lite_block_preamp"})
        names.insert(p.getAPVTS().getParameter(id)->getName(64));
    for (const auto& slot : chain::circuitSlots)
        if (auto* quality = p.getAPVTS().getParameter(juce::String(slot.id) + "_quality"))
            names.insert(quality->getName(64));
    return names.size() == 10 && restored.slot(6).blockLite(false) == 0 && restored.getAPVTS().getParameter("eq_quality")->getValue() == p.getAPVTS().getParameter("eq_quality")->getValue();
}

// A removed instance does not wait for its running load or for the Full plan built after one.
bool checkRemoval(const juce::File& device) {
    double slowest = 0.;
    for (const bool loading : {true, false})
        for (const int ms : {0, 30, 100, 300}) {
            auto p = std::make_unique<LiveWDFPluginProcessor>(false);
            p->prepareToPlay(kSampleRate, 128);
            for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
                setParameter(*p, id, 0.f);
            if (loading)
                p->loadAsync([&unit = *p, &device] { return unit.loadCircuitFromFile(device); });
            else if (!p->loadCircuitFromFile(device))
                return false;
            else
                LikeApp::tick(*p);
            std::this_thread::sleep_for(std::chrono::milliseconds(ms));
            const auto began = std::chrono::steady_clock::now();
            p.reset();
            const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count();
            std::printf("removed %3d ms into the %s: %.0f ms\n", ms, loading ? "load" : "plan", took);
            slowest = std::max(slowest, took);
        }
    return slowest < 500.;
}

// Hosts may index parameters by place, so the released list only grows at its end; others match the name, spaces as underscores.
bool checkParameterOrder(const juce::File& frozen) {
    const LiveWDFPluginProcessor p(false);
    const auto ids = juce::StringArray::fromLines(frozen.loadFileAsString().trim());
    for (int i = 0; i < ids.size(); ++i)
        if (const auto* parameter = dynamic_cast<juce::AudioProcessorParameterWithID*>(p.getParameters()[i]); !parameter || parameter->paramID != ids[i]) {
            std::printf("parameter %d is %s, released as %s\n", i, parameter ? parameter->paramID.toRawUTF8() : "missing", ids[i].toRawUTF8());
            return false;
        }
    std::set<juce::String> names;
    for (const auto* parameter : p.getParameters())
        if (const auto name = parameter->getName(128).toLowerCase().replaceCharacter(' ', '_'); !names.insert(name).second) {
            std::printf("two parameters are named %s\n", name.toRawUTF8());
            return false;
        }
    return ids.size() > 1;
}

// A host moves a slot's switch with `<slot>_switch_i`: on Lite a throw fitted on its own swaps its Lite in without a reload and
// the sound follows, the text names the throw, a switch the device lacks stays 0, the editor's move shows in the parameter,
// and a saved state brings the throw back, also into the running instance. An amp restored on Lite keeps its drawn Lead Lite.
bool checkSwitchParameters(const juce::File& drive) {
    LiveWDFPluginProcessor p(false), restored(false), amp(false), restoredAmp(false);
    amp.prepareToPlay(kSampleRate, 128);
    restoredAmp.prepareToPlay(kSampleRate, 128);
    if (!amp.loadCircuitFromFile(drive.getParentDirectory().getChildFile("../../amps/Mesa Boogie Mark IIC+.livewdf")))
        return false;
    amp.setBlockLite(false, 2), amp.setBlockLite(true, 2);
    juce::MemoryBlock ampState;
    amp.getStateInformation(ampState);
    restoredAmp.setStateInformation(ampState.getData(), static_cast<int>(ampState.getSize()));
    for (int k = 0; k < 3; ++k)
        LikeApp::tick(restoredAmp);
    if (restoredAmp.getSwitchGroupPosition(0) != 1 || !(restoredAmp.liteFitted() & 4) || !restoredAmp.litePlaying())
        return false;
    p.prepareToPlay(kSampleRate, 128);
    restored.prepareToPlay(kSampleRate, 128);
    auto& unit = p.slot(1);
    if (!unit.loadCircuitFromFile(drive))
        return false;
    unit.setBlockLite(false, 2), unit.setBlockLite(true, 2);
    const auto groups = unit.getSwitchGroups();
    const int at = static_cast<int>(std::ranges::find(groups, "Line sensitivity", &wdf::LiveControlGroup::name) - groups.begin());
    auto* sensitivity = p.getAPVTS().getParameter("overdrive_switch_" + juce::String(at));
    auto* unused = p.getAPVTS().getParameter("overdrive_switch_" + juce::String(LiveWDFPluginProcessor::kMaxSwitches - 1));
    const auto level = [&] {
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        double sum = 0.;
        for (int b = 0; b < 400; ++b) {
            if (b % 10 == 0)
                LikeApp::tick(p);
            for (int i = 0; i < 128; ++i)
                block.setSample(0, i, .1f * std::sin(.00654498f * static_cast<float>((b * 128 + i) % 960))), block.setSample(1, i, block.getSample(0, i));
            p.processBlock(block, midi);
            sum += b >= 300 ? block.getRMSLevel(0, 0, 128) : 0.f;
        }
        return sum;
    };
    const double drawn = level();
    const auto generation = LikeApp::generation(unit);
    sensitivity->setValueNotifyingHost(sensitivity->convertTo0to1(6.f));
    unused->setValueNotifyingHost(unused->convertTo0to1(3.f));
    if (at >= static_cast<int>(groups.size()) || !unit.litePlaying() || std::abs(std::log(level() / drawn)) < .3 || unit.getSwitchGroupPosition(at) != 6
        || LikeApp::generation(unit) != generation || !unit.litePlaying() || unused->getValue() != 0.f || sensitivity->getCurrentValueAsText() != "-20")
        return false;
    unit.setSwitchGroupPosition(at, 1);
    LikeApp::tick(p);
    if (sensitivity->getValue() != sensitivity->convertTo0to1(1.f))
        return false;
    juce::MemoryBlock saved;
    p.getStateInformation(saved);
    // A move the timer has not played yet belongs to the state a recall replaces.
    sensitivity->setValueNotifyingHost(sensitivity->convertTo0to1(6.f));
    p.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    for (int k = 0; k < 50; ++k)
        LikeApp::tick(p), std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (p.slot(1).getSwitchGroupPosition(at) != 1 || sensitivity->getValue() != sensitivity->convertTo0to1(1.f))
        return false;
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    auto* restoredSensitivity = restored.getAPVTS().getParameter("overdrive_switch_" + juce::String(at));
    for (int k = 0; k < 500 && restoredSensitivity->getValue() != sensitivity->getValue(); ++k)
        LikeApp::tick(restored), std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (restored.slot(1).getSwitchGroupPosition(at) != 1 || restoredSensitivity->getValue() != sensitivity->getValue())
        return false;
    // A host writes right after its state load, and a wrapper passes on only what differs from the parameter.
    unit.setSwitchGroupPosition(at, 3);
    p.getStateInformation(saved);
    LiveWDFPluginProcessor written(false);
    written.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    auto* parameter = written.getAPVTS().getParameter("overdrive_switch_" + juce::String(at));
    if (parameter->getValue() != parameter->convertTo0to1(1.f))
        parameter->setValueNotifyingHost(parameter->convertTo0to1(1.f));
    LikeApp::tick(written);
    std::printf("switch written 1 after the state load, plays %d\n", written.slot(1).getSwitchGroupPosition(at));
    if (written.slot(1).getSwitchGroupPosition(at) != 1)
        return false;
    // From a throw whose Lite needs no top-end correction to one whose Lite does, with the transport stopped for longer than a still slot is ticked.
    wdf::LiveWDFDocument document;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(drive.getFullPathName().toStdString(), document, error))
        return false;
    for (const std::string drawnFile = document.profileSections.front().modelFile; auto& section : document.profileSections)
        if (section.modelFile == drawnFile)
            section.modelInline = FactorySchematics::folder().getChildFile("power-profiles").getChildFile(drawnFile).loadFileAsString()
                                      .replace("\"fit_warped\": true", "\"fit_warped\": false").toStdString();
    if (!unit.loadCircuitDocument(document))
        return false;
    level();
    const bool before = LikeApp::corrected(unit);
    unit.setSwitchGroupPosition(at, 6);
    const auto rest = [&] {
        for (int k = 0; k < 40; ++k)
            LikeApp::tick(p), std::this_thread::sleep_for(std::chrono::milliseconds(10));
    };
    rest();
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    for (int b = 0; b < 40; ++b)
        block.clear(), p.processBlock(block, midi);
    rest();
    std::printf("throw moved while stopped: corrected %d before, %d after play\n", before, LikeApp::corrected(unit));
    return !before && LikeApp::corrected(unit);
}

// Plays 128 samples of a sine and returns their mean square; `step`, where given, keeps the largest step in them.
static double playTone(LiveWDFPluginProcessor& p, long long& sample, double peak, double hz, float* last = nullptr, float* step = nullptr) {
    static juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    for (int i = 0; i < 128; ++i, ++sample)
        for (int ch = 0; ch < 2; ++ch)
            block.setSample(ch, i, static_cast<float>(peak * std::sin(2. * kPi * hz * static_cast<double>(sample) / kSampleRate)));
    p.processBlock(block, midi);
    for (int i = 0; step && i < 128; ++i)
        *step = std::max(*step, std::abs(block.getSample(0, i) - std::exchange(*last, block.getSample(0, i))));
    return block.getRMSLevel(0, 0, 128) * block.getRMSLevel(0, 0, 128);
}

// A studio device on a stereo bus plays each side by itself until the switch is set, and a session stored with it off stays mono.
bool checkStereoDefault(const juce::File& device) {
    const auto play = [&](float lite, const juce::MemoryBlock* session) {
        LiveWDFPluginProcessor p(false);
        p.timedFallback_ = false;
        p.prepareToPlay(kSampleRate, 128);
        if (session)
            p.setStateInformation(session->getData(), static_cast<int>(session->getSize()));
        for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
            setParameter(p, id, lite);
        setParameter(p, "noise_hum", 0.f);
        if (!p.loadCircuitFromFile(device))
            return std::pair{0.f, 0.f};
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        for (int b = 0; b < 750; ++b) {
            LikeApp::tick(p);
            block.clear();
            for (int i = 0; i < 128; ++i)
                block.setSample(0, i, static_cast<float>(.125 * std::sin(2. * kPi * 1000. * (128 * b + i) / kSampleRate)));
            p.processBlock(block, midi);
        }
        return std::pair{juce::Decibels::gainToDecibels(block.getRMSLevel(0, 0, 128), -200.f), juce::Decibels::gainToDecibels(block.getRMSLevel(1, 0, 128), -200.f)};
    };
    LiveWDFPluginProcessor off(false);
    off.loadCircuitFromFile(device);
    setParameter(off, "stereo", 0.f);
    juce::MemoryBlock session;
    off.getStateInformation(session);
    bool good = true;
    for (const float lite : {0.f, 2.f}) {
        const auto [left, right] = play(lite, nullptr);
        const auto [monoLeft, monoRight] = play(lite, &session);
        std::printf("%s, left input only: fresh %.1f / %.1f dBFS, stored off %.1f / %.1f dBFS\n", lite > 0.f ? "Lite" : "Full", left, right, monoLeft, monoRight);
        good = good && left > -60.f && right < left - 60.f && monoLeft > -60.f && monoRight == monoLeft;
    }
    return good;
}

// A device in a slot that runs late in every block plays near its level in time, on Full and on Lite, never its input. A
// compressor whose Lite still solves a circuit has no gain to go by yet (`passes`), so it passes its input.
bool checkLateDevice(const juce::File& device, bool passes) {
    const auto gain = [&](int lite, bool late) {
        LiveWDFPluginProcessor p(false);
        p.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        auto& unit = p.slot(0);
        unit.setBlockLite(false, lite);
        if (!unit.loadCircuitFromFile(device) || !waitForBenchmarkPlan(unit, block, midi, true))
            return 0.;
        p.timedFallback_ = late;
        unit.forcedAbort_ = [](int) { return true; };
        long long sample = 0;
        double power = 0.;
        for (int b = 0; b < 750; ++b)
            power += playTone(p, sample, 1., 1000.) * (b >= 375);
        return 10. * std::log10(power / 375. / .5);
    };
    bool good = true;
    for (const int lite : {0, 2}) {
        const double inTime = gain(lite, false), late = gain(lite, true);
        std::printf("%s, 0 dBFS tone: %+.2f dB in time, %+.2f dB late\n", lite ? "Lite" : "Full", inTime, late);
        good &= inTime < -3. && std::abs(late - (passes ? 0. : inTime)) < 2.;
    }
    return good;
}

// A line-level device in front of another reads the gain it has alone.
bool checkLineLevel(const juce::File& device, const juce::File& next) {
    const auto gain = [](const juce::File* slot, const juce::File& amp) {
        LiveWDFPluginProcessor p(false);
        p.setNonRealtime(true);
        for (const char* id : {"cab_enabled", "reverb_mix", "solve_quality"})
            setParameter(p, id, 0.f);
        p.prepareToPlay(kSampleRate, 128);
        if (!p.loadCircuitFromFile(amp) || (slot && !p.slot(0).loadCircuitFromFile(*slot)))
            return std::numeric_limits<double>::quiet_NaN();
        long long sample = 0;
        double power = 0.;
        for (int b = 0; b < 375; ++b)
            power += playTone(p, sample, .125, 1000.) * (b >= 300);
        return 10. * std::log10(power / 75. / (.125 * .125 / 2.));
    };
    const double chained = gain(&device, next), alone = gain(nullptr, device), after = gain(nullptr, next);
    std::printf("alone %+.2f dB, in front of a device at %+.2f dB %+.2f dB\n", alone, after, chained - after);
    return std::abs(chained - after - alone) < .1;
}

// A switch moved in a playing rig slot is heard on Full and on Lite alike: taken back while its copy is heard it returns, moved
// again it plays as one loaded at the new throw does, and it still follows a later Lite or Full choice.
bool checkSlotSwitchMove(const juce::File& device, const juce::String& name, int to, int lite, int slot) {
    long long sample = 0;
    const auto tick = [&](LiveWDFPluginProcessor& p) {
        LikeApp::tick(p);
        double power = 0.;
        for (int b = 0; b < 37; ++b)
            power += playTone(p, sample, .3, 100.) / 37.;
        return power;
    };
    const auto level = [&](LiveWDFPluginProcessor& p) {
        auto& unit = p.slot(slot);
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        for (int t = 0; t < 3 || ((unit.sideState_ != 0 || unit.gatedSwitchChanged_ || unit.warming())
                                  && std::chrono::steady_clock::now() < until); ++t)
            tick(p), std::this_thread::sleep_for(std::chrono::milliseconds(2));
        double power = 0.;
        for (int t = 0; t < 40; ++t)
            power = t == 30 ? tick(p) : power + tick(p);
        return 10. * std::log10(power / 10. + 1e-30);
    };
    int index = 0;
    const auto load = [&](LiveWDFPluginProcessor& p) {
        p.timedFallback_ = false;
        setParameter(p, "match_output", 0.f);
        p.prepareToPlay(kSampleRate, 128);
        auto& unit = p.slot(slot);
        if (!unit.loadCircuitFromFile(device))
            return false;
        unit.setBlockLite(false, lite);
        if (slot == chain::ampSlot) // no reload here: the contacts glide on the transfer a settled knob move swapped in
            setParameter(p, "pot_0", .3f);
        const auto groups = unit.getSwitchGroups();
        index = static_cast<int>(std::ranges::find(groups, name.toStdString(), &wdf::LiveControlGroup::name) - groups.begin());
        return index < static_cast<int>(groups.size());
    };
    LiveWDFPluginProcessor p(false), fresh(false);
    if (!load(p) || !load(fresh))
        return false;
    fresh.slot(slot).setSwitchGroupPosition(index, to);
    auto& unit = p.slot(slot);
    const int from = unit.getSwitchGroupPosition(index);
    const double before = level(p), wanted = level(fresh);
    unit.setSwitchGroupPosition(index, to);
    for (int t = 0; t < 500 && (t == 0 || unit.sideState_ == 4 || unit.sideState_ == 5); ++t) // until its copy is heard
        tick(p), std::this_thread::sleep_for(std::chrono::milliseconds(2));
    unit.setSwitchGroupPosition(index, from);
    const double back = level(p);
    unit.setSwitchGroupPosition(index, to);
    const double moved = level(p);
    unit.setSwitchGroupPosition(index, from), unit.setBlockLite(false, 2 - lite);
    for (int t = 0; t < 60; ++t)
        tick(p), std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::printf("%s %d to %d on %s: %.2f dB, taken back %.2f, moved %.2f (loaded there %.2f), then plays %s\n", name.toRawUTF8(), from, to,
                lite == 2 ? "Lite" : "Full", before, back, moved, wanted, unit.litePlaying() ? "Lite" : "Full");
    return std::abs(wanted - before) > .5 && std::abs(moved - wanted) < .2 && std::abs(back - before) < .2 && unit.litePlaying() == (lite == 0);
}

// After a throw fitted on its own moves on Full, a late block's cover plays that throw's Lite, at Full's own level.
bool checkThrowCover(const juce::File& drive) {
    LiveWDFPluginProcessor p(false);
    p.timedFallback_ = false;
    bool late = false;
    p.forcedFallback_ = [&](int) { return late; };
    setParameter(p, "match_output", 0.f);
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(drive))
        return false;
    p.setBlockLite(false, 0), p.setBlockLite(true, 0);
    long long sample = 0;
    float last = 0.f, step = 0.f;
    const auto level = [&] {
        double power = 0.;
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        for (int b = 0; b < 148; ++b) {
            if (b % 37 == 0) {
                LikeApp::tick(p);
                if ((p.sideState_ != 0 || p.warming()) && std::chrono::steady_clock::now() < until)
                    b = 0, std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            const double now = playTone(p, sample, .05, 220., &last, &step);
            power += b >= 111 ? now / 37. : 0.;
        }
        return 10. * std::log10(power + 1e-30);
    };
    const auto groups = p.getSwitchGroups();
    const int at = static_cast<int>(std::ranges::find(groups, "Line sensitivity", &wdf::LiveControlGroup::name) - groups.begin());
    const double before = level();
    p.setSwitchGroupPosition(at, 6);
    const double full = level();
    late = true;
    const double cover = level();
    step = 0.f, level();
    const float still = std::exchange(step, 0.f);
    p.setSwitchGroupPosition(at, 2), level();
    std::printf("Full %.2f dB, moved %.2f, its cover %.2f (%lld stretches), moved back under it %.2f of its largest step\n", before, full, cover, p.profileFallbacks(), step / still);
    return !p.litePlaying() && p.profileFallbacks() > 0 && std::abs(full - before) > 3. && std::abs(cover - full) < 1. && step < 1.2f * still;
}

// A callback held past its cycle says whether its device had fallen back by then.
bool checkLateCause(const juce::File& drive) {
    LiveWDFPluginProcessor p(false);
    p.timedFallback_ = false;
    bool hold = false, cut = false;
    p.forcedFallback_ = [&](int sample) {
        if (hold && sample == 64)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return cut;
    };
    p.prepareToPlay(kSampleRate, 128);
    if (!p.loadCircuitFromFile(drive))
        return false;
    p.setBlockLite(false, 0), p.setBlockLite(true, 0);
    long long sample = 0;
    for (int t = 0; t < 5000 && (t == 0 || p.sideState_ != 0 || p.warming()); ++t)
        LikeApp::tick(p), playTone(p, sample, .05, 220.), std::this_thread::sleep_for(std::chrono::milliseconds(2));
    const auto cause = [&](bool fallBack) {
        hold = cut = false;
        playTone(p, sample, .05, 220.);
        hold = true, cut = fallBack;
        p.cpu_.lateRead = p.cpu_.lateWritten.load();
        playTone(p, sample, .05, 220.);
        const unsigned at = p.cpu_.lateRead;
        return juce::String(p.cpu_.lateWritten != at ? p.cpu_.late[at % p.cpu_.late.size()].cause() : "none");
    };
    const auto full = cause(false), fallen = cause(true);
    std::printf("held on Full: %s, held after a cut: %s\n", full.toRawUTF8(), fallen.toRawUTF8());
    return full == "ran long, no fallback" && fallen == "ran long after falling back";
}

// A synth's playing voices and its chorus LFO follow their switches: the saw switched off under a held note leaves the
// coupling capacitor's tail Full has after the same move, and the chorus switch sets its rate. A Range or Octave switch, on
// its last throw, puts Full and the Lite in the same octave. The host reads which plays.
bool checkVoiceSwitches(const juce::File& synth) {
    bool shown = true;
    std::array<int, 2> turns{};
    const auto play = [&](bool move, bool full) {
        LiveWDFPluginProcessor p(false);
        p.timedFallback_ = false;
        p.prepareToPlay(kSampleRate, 128);
        if (full)
            p.setBlockLite(false, 0);
        if (!p.loadCircuitFromFile(synth))
            return std::pair(0., 0.);
        const auto set = [&] {
            const auto groups = p.getSwitchGroups();
            for (const auto& [name, to] : {std::pair("Sawtooth", 0), std::pair("Chorus", 2)})
                p.setSwitchGroupPosition(static_cast<int>(std::ranges::find(groups, name, &wdf::LiveControlGroup::name) - groups.begin()), to);
        };
        const auto switches = p.getSwitchGroups();
        if (const auto range = std::ranges::find_if(switches, [](const auto& group) { return group.name == "Range" || group.name == "Octave"; }); range != switches.end())
            p.setSwitchGroupPosition(static_cast<int>(range - switches.begin()), 2);
        turns[full] = 0;
        float last = 0.f;
        const auto pots = p.getPotGroups();
        for (const auto* name : {"Sub", "Noise"})
            setParameter(p, ("pot_" + std::to_string(std::ranges::find(pots, name, &wdf::LiveControlGroup::name) - pots.begin())).c_str(), 0.f);
        juce::AudioBuffer<float> block(2, 128);
        double power = 0., hz = 0.;
        for (int b = 0; b < 600; ++b) {
            juce::MidiBuffer midi;
            if (b == 10)
                midi.addEvent(juce::MidiMessage::noteOn(1, 60, static_cast<juce::uint8>(100)), 0);
            if (b == 200 && move)
                set();
            block.clear();
            p.processBlock(block, midi);
            power += b >= 400 ? block.getRMSLevel(0, 0, 128) * block.getRMSLevel(0, 0, 128) : 0.;
            for (int s = 0; s < 128; ++s)
                if (const float before = std::exchange(last, block.getSample(0, s)); b >= 100 && b < 200)
                    turns[full] += before < 0.f && last >= 0.f;
        }
        for (const auto& port : p.midiCv_.ports())
            hz += port.kind == wdf::MidiCv::Kind::lfo && port.knobs[0] == "Chorus" ? port.hz : 0.;
        p.timerCallback();
        shown = shown && p.playingLiteReadouts_[chain::ampSlot]->getIndex() == int(!full) && p.voices_ && p.voices_->whole() == !full; // a stale fingerprint puts the shared part on Full
        return std::pair(10. * std::log10(power / 200. + 1e-30), hz);
    };
    const auto still = play(false, false), wanted = play(true, true), moved = play(true, false);
    std::printf("held %.2f dB, chorus %.3f Hz; moved %.2f dB, %.3f Hz; Full moved %.2f dB, %.3f Hz; held turns %d, Full %d\n", still.first,
                still.second, moved.first, moved.second, wanted.first, wanted.second, turns[0], turns[1]);
    return shown && turns[0] > 0 && std::abs(turns[1] - turns[0]) * 10 < turns[0] && moved.first < still.first - 20. && wanted.second != still.second && std::abs(moved.first - wanted.first) < 1.
        && moved.second == wanted.second;
}

// A unit's Lite is tuned once: a restored session plays the kept one at once, and a unit with another value tunes its own.
bool checkUnitLiteKept(const juce::File& pedal) {
    wdf::LiveWDFDocument doc;
    std::string error;
    if (!wdf::LiveWDFDocument::loadFromFile(pedal.getFullPathName().toStdString(), doc, error))
        return false;
    const auto resistor = std::ranges::find(doc.components, "res", &wdf::SchematicComponent::type)->id + ".value";
    const juce::TemporaryFile folder;
    using Rig = LiveWDFPluginProcessor;
    const auto start = [&](Rig& rig) {
        rig.unitTunes_->folder = folder.getFile();
        rig.prepareToPlay(kSampleRate, 128);
        rig.setBlockLite(false, 2);
    };
    const auto tuned = [](const Rig& rig) {
        const std::lock_guard lock(rig.unitTunes_->mutex);
        return rig.unitTunes_->values.empty() ? std::vector<double>{} : rig.unitTunes_->values.begin()->second;
    };
    Rig first(false), restored(false), changed(false);
    for (auto* rig : {&first, &restored, &changed})
        start(*rig);
    first.setUnits({4711}, {4711});
    if (!first.loadCircuitDocument(doc) || !first.unitLites().first)
        return false;
    const auto began = juce::Time::getMillisecondCounter();
    juce::TimedCallback poll([&] {
        if (!first.unitLites().first || juce::Time::getMillisecondCounter() - began > 300000)
            juce::MessageManager::getInstance()->stopDispatchLoop();
    });
    poll.startTimer(100);
    juce::MessageManager::getInstance()->runDispatchLoop();
    poll.stopTimer();
    juce::MemoryBlock state;
    first.getStateInformation(state);
    restored.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
    LikeApp::tick(restored);
    const bool kept = !tuned(first).empty() && restored.unitLites() == std::pair(false, true) && tuned(restored) == tuned(first);
    changed.setUnits({4711, {{resistor, 1234.}}}, {4711, {{resistor, 1234.}}});
    const bool again = changed.loadCircuitDocument(doc) && changed.unitLites().first;
    folder.getFile().deleteRecursively();
    std::printf("tuned in %.0f s, restored %s, changed %s\n", (juce::Time::getMillisecondCounter() - began) / 1000., kept ? "kept" : "tunes again",
                again ? "tunes its own" : "does not tune");
    return kept && again;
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
    // On the choice Lite the host reads what is heard: Lite on Red, Full on Orange, which has none.
    LiveWDFPluginProcessor chosen(false);
    for (const auto* id : LiveWDFPluginProcessor::liteSwitches)
        setParameter(chosen, id, 2.f);
    chosen.prepareToPlay(kSampleRate, 128);
    bool shown = chosen.loadCircuitDocument(onlyRed);
    const auto groups = chosen.getSwitchGroups();
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    for (const int throwAt : {1, 0}) {
        chosen.setSwitchGroupPosition(static_cast<int>(std::ranges::find(groups, "RED", &wdf::LiveControlGroup::name) - groups.begin()), throwAt);
        const auto reads = [&] { return chosen.playingLiteReadouts_[chain::ampSlot]->getIndex() == throwAt; };
        for (int i = 0; i < 5000 && !reads(); ++i, std::this_thread::sleep_for(std::chrono::milliseconds(2)))
            LikeApp::tick(chosen), block.clear(), chosen.processBlock(block, midi);
        shown = shown && reads();
    }
    LiveWDFPluginProcessor rig(false);
    rig.prepareToPlay(kSampleRate, 128);
    const bool korn = rig.rigPresetLoad(ampFile.getParentDirectory().getSiblingFile("rigs/Korn.rig"))();
    rig.applyPendingCircuitOptions();
    const auto preset = std::to_string(korn) + (rig.profileLoaded_ ? " armed " : " none ") + rig.litePick_;
    std::printf("Red: %s\nOrange: %s\nRed without its power Lite: %s\nKorn preset: %s\nOnly Red Lites, Red: %s\nOnly Red Lites, Orange: %s\n",
                red.c_str(), orange.c_str(), none.c_str(), preset.c_str(), onlyOnRed.c_str(), onlyOnOrange.c_str());
    return shown && red == "7 armed mesa-boogie-triple-rectifier-red-1.json1mesa-boogie-triple-rectifier-red-1-preamp.json1mesa-boogie-triple-rectifier-whole.json0"
        && preset == "1 armed mesa-boogie-triple-rectifier-red-1.json1mesa-boogie-triple-rectifier-red-1-preamp.json1mesa-boogie-triple-rectifier-whole.json0"
        && onlyOnRed + "mesa-boogie-triple-rectifier-whole.json0" == red && onlyOnOrange == "0 none "
        && orange == "7 armed mesa-boogie-triple-rectifier.json1mesa-boogie-triple-rectifier-preamp.json1mesa-boogie-triple-rectifier-whole.json1"
        && none == "6 none mesa-boogie-triple-rectifier.json0mesa-boogie-triple-rectifier-red-1-preamp.json1mesa-boogie-triple-rectifier-whole.json0";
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
    if (xml->hasAttribute("livewdf_file") || xml->getStringAttribute("livewdf_json") != juce::String(wdf::LiveWDFDocument().toJson()))
        return std::fprintf(stderr, "an older build does not clear the place of a circuit saved by name\n"), false;
    // A session naming a factory circuit this version lacks says so and plays nothing.
    xml->setAttribute("livewdf_factory", "amps/Gone.livewdf");
    juce::AudioProcessor::copyXmlToBinary(*xml, state);
    restored.setStateInformation(state.getData(), static_cast<int>(state.getSize()));
    if (restored.hasCircuit() || restored.lastError().find("Gone") == std::string::npos)
        return std::fprintf(stderr, "a session of a missing circuit plays on or says nothing\n"), false;
    xml->setAttribute("livewdf_file", old);
    // An old session holds its whole sheet, which wins over the name an older build kept beside it.
    xml->setAttribute("livewdf_json", merged.loadFileAsString());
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

// A rig with a capture in the amp and drive slots saves and loads; with the file gone it still loads, names the file
// and passes the signal through.
// A rig names its captures by hash and plays them from the captures folder, never from a path; one gone from there
// leaves the slot passing through as MISSING under its name and hash. Behind a circuit a calibrated capture hears the
// volts that circuit sends: a hard clip calibrated to half the drive's peak volts halves its peak.
static bool checkNamRig(const juce::File& stub) {
    using namespace livewdf;
    const auto temp = juce::File::getSpecialLocation(juce::File::tempDirectory);
    std::vector<juce::File> made;
    const auto write = [&](const char* name, const std::string& text) {
        made.push_back(temp.getChildFile(name));
        made.push_back(LiveWDFPluginProcessor::namCaptures().getChildFile(LiveWDFPluginProcessor::namHash(text) + ".nam"));
        made[made.size() - 2].replaceWithText(text);
        return made[made.size() - 2];
    };
    const auto clip = [](const std::string& metadata) {
        return R"({"version":"0.5.4","architecture":"WaveNet","sample_rate":48000,"metadata":{)" + metadata + R"(},)"
               R"("config":{"layers":[{"input_size":1,"condition_size":1,"head_size":1,"channels":1,"kernel_size":1,)"
               R"("dilations":[1],"activation":"Hardtanh","gated":false,"head_bias":false}],"head":null,"head_scale":1},)"
               R"("weights":[1,1,0,0,0,0,1,1]})";
    };
    const auto play = [](LiveWDFPluginProcessor& processor) {
        juce::AudioBuffer<float> audio(2, 64 * 128);
        for (int i = 0; i < audio.getNumSamples(); ++i)
            audio.setSample(0, i, .1f * std::sin(.03f * static_cast<float>(i)));
        audio.copyFrom(1, 0, audio, 0, 0, audio.getNumSamples());
        juce::MidiBuffer midi;
        for (int at = 0; at < audio.getNumSamples(); at += 128) {
            juce::AudioBuffer<float> block(audio.getArrayOfWritePointers(), 2, at, 128);
            processor.processBlock(block, midi);
        }
        return audio;
    };
    const auto fresh = [](const juce::MemoryBlock& saved = {}) {
        auto rig = std::make_unique<LiveWDFPluginProcessor>(false);
        rig->setPlayConfigDetails(2, 2, kSampleRate, 128);
        rig->prepareToPlay(kSampleRate, 128);
        if (saved.getSize() > 0)
            rig->setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
        return rig;
    };
    const auto load = [&](LiveWDFPluginProcessor& circuit, const juce::File& capture) {
        if (!circuit.loadCircuitFromFile(stub) || !circuit.importNamCapture(capture))
            return std::fprintf(stderr, "%s\n", circuit.lastError().c_str()), false;
        return true;
    };
    const std::string lstm = R"({"version":"0.5.4","architecture":"LSTM","sample_rate":48000,"config":{"num_layers":1,)"
                             R"("input_size":1,"hidden_size":1},"weights":[0.9,0.5,0.9,0.5,0.9,0.5,0.9,0.5,0,0,0,0,0,0,1,0]})";
    const auto capture = write("livewdf-check.nam", lstm);
    // The amp's state and slot 1's, which the rig's holds encoded.
    const auto states = [](LiveWDFPluginProcessor& rig) {
        juce::StringArray texts;
        for (auto* processor : {&rig, &rig.slot(1)}) {
            juce::MemoryBlock state;
            processor->getStateInformation(state);
            texts.add(juce::AudioProcessor::getXmlFromBinary(state.getData(), static_cast<int>(state.getSize()))->toString());
        }
        return texts;
    };
    constexpr int slots[] = {chain::ampSlot, 1};
    juce::MemoryBlock saved;
    juce::AudioBuffer<float> played;
    bool ok = true, noPath = true;
    int fromFolder = 0, missing = 0;
    {
        auto rig = fresh();
        for (const int slot : slots) {
            ok &= load(rig->slot(slot), capture);
            // The amp slot alone, where the host plays the capture itself.
            if (played.getNumSamples() == 0)
                played = play(*rig);
        }
        rig->getStateInformation(saved);
        // At another rate both captures sit in a resampler, whose delay the amp and the rig slot report.
        const int direct = rig->getLatencySamples(), slotDirect = rig->slot(1).getLatencySamples();
        rig->prepareToPlay(44100., 128);
        ok &= rig->getLatencySamples() > direct && rig->slot(1).getLatencySamples() > slotDirect;
        juce::AudioBuffer<float> bypassed(2, 128);
        bypassed.clear();
        bypassed.setSample(0, 0, 1.f);
        juce::MidiBuffer midi;
        rig->processBlockBypassed(bypassed, midi);
        if (bypassed.getSample(0, rig->getLatencySamples()) != 1.f) {
            std::fprintf(stderr, "bypass is not the reported %d samples late\n", rig->getLatencySamples());
            ok = false;
        }
        for (const auto& text : states(*rig))
            noPath &= !text.contains("livewdf-check.nam") && !text.contains(temp.getFullPathName()) && text.contains("nam_hash");
    }
    capture.deleteFile();
    for (const int slot : slots) {
        const auto restored = fresh(saved);
        auto& circuit = restored->slot(slot);
        fromFolder += circuit.namStatus() == LiveWDFPluginProcessor::NamStatus::playing;
        if (circuit.namStatus() != LiveWDFPluginProcessor::NamStatus::playing)
            std::fprintf(stderr, "slot %d restored as %d: %s\n", slot, static_cast<int>(circuit.namStatus()), circuit.lastError().c_str());
    }
    // A copy changed in the folder plays dry as BROKEN and keeps its hash.
    made[1].appendText(" ");
    const auto broken = fresh(saved);
    const auto dry = play(*broken);
    for (const int slot : slots)
        ok &= broken->slot(slot).namStatus() == LiveWDFPluginProcessor::NamStatus::broken;
    for (const auto& text : states(*broken))
        ok &= text.contains(LiveWDFPluginProcessor::namHash(lstm));
    made[1].deleteFile();
    const auto rig = fresh(saved);
    const auto through = play(*rig);
    for (int i = 0; i < through.getNumSamples(); ++i)
        ok &= std::isfinite(through.getSample(0, i)) && std::abs(dry.getSample(0, i) - through.getSample(0, i)) < 1e-6f;
    played.addFrom(0, 0, through, 0, 0, through.getNumSamples(), -1.f);
    for (const int slot : slots)
        missing += rig->slot(slot).namStatus() == LiveWDFPluginProcessor::NamStatus::missing && rig->slot(slot).namName() == "livewdf-check";
    for (const auto& text : states(*rig))
        ok &= text.contains(LiveWDFPluginProcessor::namHash(lstm));
    ok &= noPath && fromFolder == 2 && missing == 2 && through.getRMSLevel(0, 0, through.getNumSamples()) > 1e-4f
        && played.getRMSLevel(0, 0, played.getNumSamples()) > 1e-4f;

    const auto heard = [&](const juce::File& capture) {
        auto behind = fresh();
        // As an export plays, so a late block never hands the drive to its Lite.
        behind->setNonRealtime(true);
        for (const char* id : {"match_output", "cab_enabled", "reverb_mix"})
            behind->getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
        ok &= behind->slot(1).loadCircuitFromFile(stub.getSiblingFile("Ibanez TS_808.livewdf")) && load(*behind, capture);
        const auto out = play(*behind);
        return out.getMagnitude(0, out.getNumSamples() / 2, out.getNumSamples() / 2);
    };
    // Calibrated at the same level in and out, far above the drive's volts, a clip passes what it hears as it is.
    const auto identity = clip(R"("input_level_dbu":20,"output_level_dbu":20)");
    const float peak = heard(write("livewdf-identity.nam", identity));
    const double half = peak * wdf::LiveWDFDocument::kChainVoltsPerFullScale / 2.;
    const float clipped = heard(write("livewdf-clip.nam", clip(R"("input_level_dbu":)" + std::to_string(20. * std::log10(half / (.775 * std::sqrt(2.))))
                                                       + R"(,"output_level_dbu":)" + std::to_string(20. * std::log10(half / (.775 * std::sqrt(2.)))))));
    ok &= std::abs(clipped / peak - .5f) < .1f;
    // A device in a slot takes TRIM in front and blends its dry back in after it with MIX; Output at -24 dB tells them apart.
    const auto mixed = [&](float trimDb, float mix) {
        auto rig = fresh();
        for (const char* id : {"match_output", "cab_enabled", "reverb_mix"})
            rig->getAPVTS().getParameter(id)->setValueNotifyingHost(0.f);
        ok &= load(rig->slot(1), write("livewdf-identity.nam", identity));
        rig->getAPVTS().getParameter(rig->slot(1).potParameterId(0))->setValueNotifyingHost(0.f);
        for (const auto& [id, value] : {std::pair{"input_trim", trimDb}, {"mix", mix}})
            rig->slot(1).getAPVTS().getParameter(id)->setValueNotifyingHost(rig->slot(1).getAPVTS().getParameter(id)->convertTo0to1(value));
        const auto out = play(*rig);
        return out.getRMSLevel(0, out.getNumSamples() / 2, out.getNumSamples() / 2);
    };
    const float wet = mixed(0.f, 100.f), trimmed = mixed(-6.0206f, 100.f) / wet, blended = mixed(0.f, 50.f) / wet;
    ok &= std::abs(trimmed - .5f) < .01f && std::abs(blended / (.5f + .5f / juce::Decibels::decibelsToGain(-24.f)) - 1.f) < .01f;
    for (const auto& file : made)
        file.deleteFile();
    std::printf("NAM rig %s: no path in the state %s, %d of 2 restored from the folder, %d of 2 missing once gone, capture against "
                "pass-through %.1f dB, clip at half the drive's volts leaves %.2f of its peak, TRIM -6 dB leaves %.3f, MIX 50 %% %.2f\n",
                ok ? "ok" : "FAILED", noPath ? "ok" : "FAILED", fromFolder, missing,
                juce::Decibels::gainToDecibels(played.getRMSLevel(0, 0, played.getNumSamples())), clipped / peak, trimmed, blended);
    return ok;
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
    old.getChildWithProperty("id", "compiled_preview").setProperty("value", 0.0f, nullptr);  // saved on Fast, opens on Preview
    juce::AudioProcessor::copyXmlToBinary(*old.createXml(), saved);
    livewdf::LiveWDFPluginProcessor restored(false);
    restored.getAPVTS().getParameter("circuit_bypass")->setValueNotifyingHost(1.0f);
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    const bool preview = restored.compiledPreviewRequested();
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
    const bool customRestored = preview && restored.getAPVTS().getRawParameterValue("circuit_bypass")->load() < 0.5f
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
    live.use(true);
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

// The reverb is built when its level first leaves 0, but a session that has it plays it from its first block.
static bool checkReverbFirstUse() {
    constexpr int blockSize = 128, blocks = 1400, settledAt = 1300 * blockSize;
    juce::AudioBuffer<float> noise(2, blocks * blockSize);
    juce::Random random(1);
    for (int i = 0; i < noise.getNumSamples(); ++i)
        noise.setSample(0, i, 0.2f * random.nextFloat() - 0.1f);
    noise.copyFrom(1, 0, noise, 0, 0, noise.getNumSamples());
    juce::MemoryBlock session;
    // How far a rig prepared without reverb plays from one prepared with it, after `turnUp`.
    const auto apart = [&](auto turnUp, int from) {
        livewdf::LiveWDFPluginProcessor loaded(false), rig(false);
        juce::AudioBuffer<float> audio[] = {noise, noise};
        for (auto* each : {&loaded, &rig}) {
            each->getAPVTS().getParameter("cab_enabled")->setValueNotifyingHost(1.0f);
            each->getAPVTS().getParameter("reverb_mix")->setValueNotifyingHost(each == &loaded ? 0.5f : 0.0f);
            each->prepareToPlay(kSampleRate, blockSize);
        }
        loaded.getStateInformation(session);
        turnUp(rig);
        juce::MidiBuffer midi;
        for (int at = 0; at < noise.getNumSamples(); at += blockSize)
            for (auto* each : {&loaded, &rig}) {
                juce::AudioBuffer<float> block(audio[each == &rig].getArrayOfWritePointers(), 2, at, blockSize);
                each->processBlock(block, midi);
            }
        audio[0].addFrom(0, 0, audio[1], 0, 0, noise.getNumSamples(), -1.0f);
        return audio[0].getMagnitude(0, from, noise.getNumSamples() - from);
    };
    const float automated = apart([](auto& rig) {
        rig.getAPVTS().getParameter("reverb_mix")->setValueNotifyingHost(0.5f);
        livewdf::LikeApp::tick(rig);
    }, settledAt);
    const float restored = apart([&](auto& rig) { rig.setStateInformation(session.getData(), static_cast<int>(session.getSize())); }, 0);
    std::printf("from a rig loaded with its reverb: turned up %.3g once settled, session restored %.3g from the first block\n", automated, restored);
    return automated < 1.e-5f && restored < 1.e-5f;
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

// An echo loaded into a prepared rig, or restored into one, plays its repeats.
static bool checkEchoAfterPrepare(const juce::File& echo) {
    const auto repeats = [](livewdf::LiveWDFPluginProcessor& rig) {
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        float tail = 0.f;
        for (int b = 0; b < 400; ++b) {
            block.clear();
            if (b == 0)
                block.setSample(0, 0, .5f), block.setSample(1, 0, .5f);
            rig.processBlock(block, midi);
            tail = std::max(tail, b > 4 ? block.getMagnitude(0, 128) : 0.f);
        }
        return tail > 1e-3f;
    };
    livewdf::LiveWDFPluginProcessor running(false), restored(false);
    running.prepareToPlay(kSampleRate, 128);
    restored.prepareToPlay(kSampleRate, 128);
    juce::MemoryBlock saved;
    if (!running.slot(livewdf::chain::delaySlot).loadCircuitFromFile(echo))
        return false;
    running.getStateInformation(saved);
    restored.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    return repeats(running) && repeats(restored);
}

// Writes a rig's state for devices in slots, each with its block's Full, Auto or Lite: the processor's own bytes, and the
// VST3 component state JUCE's wrapper saves (those bytes, then its private data). A fresh rig restores the file and must
// play what was asked and render as the rig built from the files; renders repeat only with LIVEWDF_NO_HELPERS=1.
static int writeState(int argc, char** argv) {
    using livewdf::LiveWDFPluginProcessor;
    const auto settle = [](LiveWDFPluginProcessor& rig) {
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        for (const auto until = std::chrono::steady_clock::now() + std::chrono::minutes(2); std::chrono::steady_clock::now() < until;
             std::this_thread::sleep_for(std::chrono::milliseconds(2))) {
            livewdf::LikeApp::tick(rig);
            if (rig.getAPVTS().getParameter("full_ready")->getValue() > .5f)
                return true;
            block.clear();
            rig.processBlock(block, midi);
        }
        return false;
    };
    const auto render = [](LiveWDFPluginProcessor& rig) {
        rig.timedFallback_ = false;
        rig.releaseResources();
        rig.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        juce::MemoryOutputStream out;
        juce::Random random(1);
        for (int b = 0; b < 375; ++b) {
            for (int i = 0; i < 128; ++i)
                block.setSample(0, i, .1f * (random.nextFloat() * 2.f - 1.f)), block.setSample(1, i, block.getSample(0, i));
            rig.processBlock(block, midi);
            for (int ch = 0; ch < 2; ++ch)
                out.write(block.getReadPointer(ch), 128 * sizeof(float));
        }
        std::uint64_t hash = 14695981039346656037ull;
        for (size_t i = 0; i < out.getDataSize(); ++i)
            hash = (hash ^ static_cast<const std::uint8_t*>(out.getData())[i]) * 1099511628211ull;
        return juce::String::toHexString(static_cast<juce::int64>(hash));
    };
    const auto cwd = juce::File::getCurrentWorkingDirectory();
    LiveWDFPluginProcessor built(false), restored(false);
    built.prepareToPlay(kSampleRate, 128);
    std::vector<std::pair<int, int>> asked;
    for (int i = 3; i + 2 < argc; i += 3) {
        const auto slot = std::ranges::find_if(livewdf::chain::circuitSlots, [&](const auto& s) { return std::string_view(s.id) == argv[i]; });
        const int index = static_cast<int>(slot - livewdf::chain::circuitSlots.begin()), choice = juce::StringArray{"Full", "Auto", "Lite"}.indexOf(argv[i + 1]);
        if (slot == livewdf::chain::circuitSlots.end() || choice < 0 || !built.slot(index).loadCircuitFromFile(cwd.getChildFile(argv[i + 2])))
            return std::fprintf(stderr, "bad slot, choice or device: %s %s %s\n", argv[i], argv[i + 1], argv[i + 2]), 1;
        built.slot(index).setBlockLite(false, choice), built.slot(index).setBlockLite(true, choice);
        asked.emplace_back(index, choice);
    }
    if (!settle(built))
        return std::fprintf(stderr, "not ready to play after 2 minutes\n"), 1;
    juce::MemoryBlock state;
    built.getStateInformation(state);
    juce::MemoryOutputStream vst3;
    vst3.write(state.getData(), state.getSize());
    vst3.writeInt64(0);
    juce::ValueTree("JUCEPrivateData").setProperty("Bypass", false, nullptr).writeToStream(vst3);
    vst3.writeInt64(static_cast<juce::int64>(vst3.getDataSize() - state.getSize() - sizeof(juce::int64)));
    vst3 << "JUCEPrivateData";
    const auto base = cwd.getChildFile(argv[2]).getFullPathName();
    const juce::File processorFile(base + ".processor-state.bin");
    if (!processorFile.replaceWithData(state.getData(), state.getSize()) || !juce::File(base + ".vst3-component-state.bin").replaceWithData(vst3.getData(), vst3.getDataSize()))
        return 1;
    juce::MemoryBlock read;
    processorFile.loadFileAsData(read);
    restored.prepareToPlay(kSampleRate, 128);
    restored.setStateInformation(read.getData(), static_cast<int>(read.getSize()));
    bool plays = settle(restored);
    for (const auto& [index, choice] : asked) {
        auto& block = restored.slot(index);
        const bool lite = livewdf::LikeApp::litePlays(block);
        plays = plays && block.hasCircuit() && (choice == 1 || lite == (choice == 2) || block.fullRefused());
        std::printf("%s: %s, %s\n", livewdf::chain::circuitSlots[static_cast<size_t>(index)].id,
                    block.getCurrentCircuitFile().getFileName().toRawUTF8(), lite ? "Lite playing" : "Full playing");
    }
    // On Full the first render differs between two loads of the same chain, so the second is compared.
    render(built), render(restored);
    const auto builtHash = render(built), restoredHash = render(restored);
    std::printf("full_ready %d, render FNV-1a 64 built %s restored %s\n", restored.getAPVTS().getParameter("full_ready")->getValue() > .5f,
                builtHash.toRawUTF8(), restoredHash.toRawUTF8());
    return ok(plays && builtHash == restoredHash);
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

// A unit moved across the amp starts empty: the 200 ms after the move peak no higher than when the unit, already in
// front of the amp, is switched on there. With no device the cab and the reverb move; a device given with its slot moves.
static bool checkMoveAcrossAmp(const juce::File& amp, int slot, const juce::File& device) {
    namespace chain = livewdf::chain;
    constexpr int moveAt = 560, window = 75;
    const auto render = [&](int unit, bool moved) {
        livewdf::LiveWDFPluginProcessor processor(false);
        selectMode(processor, BenchMode::CompiledPreview);
        auto& parameters = processor.getAPVTS();
        const auto turnOn = [&](bool on) {
            const auto* id = unit == chain::cabUnit ? "cab_enabled" : unit == chain::reverbUnit ? "reverb_mix" : nullptr;
            auto* parameter = parameters.getParameter(id ? juce::String(id) : juce::String(chain::circuitSlots[static_cast<size_t>(unit)].id) + "_bypass");
            parameter->setValueNotifyingHost((id != nullptr) == on ? 1.f : 0.f);
        };
        turnOn(moved);
        processor.setNonRealtime(true);
        processor.prepareToPlay(kSampleRate, 128);
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        std::pair<float, float> peaks{};
        if (!processor.loadCircuitFromFile(amp) || (slot >= 0 && !processor.slot(slot).loadCircuitFromFile(device)))
            return peaks;
        const auto inFront = chain::moved(processor.chainOrder(), unit, chain::ampSlot);
        if (!moved)
            processor.setChainOrder(inFront);
        for (int b = 0; b < moveAt + window; ++b) {
            if (b == moveAt)
                moved ? processor.setChainOrder(inFront) : turnOn(true);
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .2f * std::sin(juce::MathConstants<float>::twoPi * 110.f * static_cast<float>(b * 128 + i) / static_cast<float>(kSampleRate)));
            processor.processBlock(block, midi);
            auto& peak = b < moveAt ? peaks.first : peaks.second;
            peak = std::max(peak, b < moveAt - window ? 0.f : block.getMagnitude(0, 128));
        }
        return peaks;
    };
    bool passed = true;
    for (const int unit : slot >= 0 ? std::vector{slot} : std::vector{chain::cabUnit, chain::reverbUnit}) {
        const auto moved = render(unit, true), fresh = render(unit, false);
        const auto db = [](float a, float b) { return juce::Decibels::gainToDecibels(a / std::max(b, 1e-9f)); };
        std::printf("unit %d across the amp: %+.1f dB over the steady level, %+.1f dB over switching it on there\n", unit,
                    db(moved.second, moved.first), db(moved.second, fresh.second));
        passed &= moved.first > 0.f && fresh.second > 0.f && db(moved.second, fresh.second) < 1.f;
    }
    return passed;
}

// Two drives in one rig, the second in the wah's place: after a saved session comes back both are drives, and each
// changes what passes its place in the chain.
namespace livewdf {
bool checkTwoDrives(const juce::File& pedals) {
    constexpr int wah = 7;
    juce::MemoryBlock saved;
    {
        LiveWDFPluginProcessor rig;
        if (!rig.slot(1).loadCircuitFromFile(pedals.getChildFile("Klon Centaur.livewdf"))
            || !rig.slot(wah).loadCircuitFromFile(pedals.getChildFile("Ibanez TS_808.livewdf")))
            return false;
        rig.getStateInformation(saved);
    }
    LiveWDFPluginProcessor rig;
    rig.setNonRealtime(true);
    rig.prepareToPlay(48000.0, 256);
    rig.setStateInformation(saved.getData(), static_cast<int>(saved.getSize()));
    const auto order = rig.chainOrder();
    std::map<int, std::vector<float>> taps;
    std::set<int> changed;
    rig.unitTap_ = [&](int place, const juce::AudioBuffer<float>& buffer) {
        taps[place].assign(buffer.getReadPointer(0), buffer.getReadPointer(0) + buffer.getNumSamples());
        if (place > 0 && taps.contains(place - 1) && taps[place] != taps[place - 1])
            changed.insert(order[static_cast<size_t>(place)]);
    };
    juce::AudioBuffer<float> block(2, 256);
    juce::MidiBuffer midi;
    for (int at = 0; at < 64 * 256; at += 256) {
        taps.clear();
        for (int i = 0; i < 256; ++i)
            for (int ch = 0; ch < 2; ++ch)
                block.setSample(ch, i, .2f * std::sin(.03f * static_cast<float>(at + i)));
        rig.processBlock(block, midi);
    }
    // Quick adds into three places all land, and a removed bypassed device leaves its place unbypassed.
    LiveWDFPluginProcessor adds;
    for (const int slot : {0, 5, 6})
        adds.loadAsync([&adds, slot, file = pedals.getChildFile("Ibanez TS_808.livewdf")] { return adds.slot(slot).loadCircuitFromFile(file); }, {}, &adds.slot(slot));
    while (!adds.finishLoad())
        juce::Thread::sleep(10);
    adds.getAPVTS().getParameter("compressor_bypass")->setValueNotifyingHost(1.f);
    adds.clearSlot(0);
    return rig.slot(1).kind() == 1 && rig.slot(wah).kind() == 1
        && rig.slot(wah).getCurrentCircuitFile().getFileName() == "Ibanez TS_808.livewdf" && changed.contains(1) && changed.contains(wah)
        && adds.slot(5).hasCircuit() && adds.slot(6).hasCircuit() && adds.getAPVTS().getParameter("compressor_bypass")->getValue() == 0.f;
}
} // namespace livewdf

// A quick rig pressed while another rig plays keeps its preset's knobs once it is handed back, and then plays as a rig
// that loaded only the preset.
static bool checkQuickRigKnobs(const juce::File& preset) {
    using namespace livewdf;
    const auto make = [] {
        auto rig = std::make_unique<LiveWDFPluginProcessor>(false);
        rig->setNonRealtime(true);
        rig->setPlayConfigDetails(2, 2, kSampleRate, 128);
        rig->prepareToPlay(kSampleRate, 128);
        return rig;
    };
    auto playing = make(), alone = make();
    if (!playing->rigPresetLoad(preset.getSiblingFile("Frusciante Clean.rig"))() || !alone->rigPresetLoad(preset)())
        return false;
    juce::AudioBuffer<float> block(2, 128);
    juce::MidiBuffer midi;
    const auto play = [&](LiveWDFPluginProcessor& rig, int at) {
        for (int i = 0; i < 128; ++i)
            for (int ch = 0; ch < 2; ++ch)
                block.setSample(ch, i, .1f * std::sin(.03f * static_cast<float>(at + i)));
        rig.processBlock(block, midi);
        return block.getRMSLevel(0, 0, 128);
    };
    // Its stand-in builds and takes over while the rig plays, then the rig loads it and plays it again, its tail rung out.
    playing->assignQuickRig(0, preset);
    int at = 0, handedBack = -1;
    bool swapped = false;
    juce::MemoryBlock midSwap;
    for (; at < 60 * static_cast<int>(kSampleRate) && (handedBack < 0 || at < handedBack + 10 * static_cast<int>(kSampleRate)); at += 128) {
        play(*playing, at);
        if (at % 4800 < 128) {
            LikeApp::tick(*playing);
            if (&playing->shown() != playing.get())
                LikeApp::tick(playing->shown()); // in the app its own timer runs
        }
        if (!swapped && &playing->shown() != playing.get())
            playing->getStateInformation(midSwap);
        swapped |= &playing->shown() != playing.get();
        if (handedBack < 0 && swapped && &playing->shown() == playing.get())
            handedBack = at;
    }
    bool same = handedBack >= 0;
    for (auto* parameter : alone->getParameters())
        if (auto* own = dynamic_cast<juce::RangedAudioParameter*>(parameter); own && own->getParameterID().contains("pot_"))
            if (const float theirs = playing->getAPVTS().getParameter(own->getParameterID())->getValue(); std::abs(theirs - own->getValue()) > 1e-4f) {
                std::printf("%s: %.3f, the preset's %.3f\n", own->getParameterID().toRawUTF8(), theirs, own->getValue());
                same = false;
            }
    for (int i = 0; i < static_cast<int>(alone->getSwitchGroups().size()); ++i)
        if (const int theirs = playing->getSwitchGroupPosition(i), own = alone->getSwitchGroupPosition(i); theirs != own) {
            std::printf("%s: throw %d, the preset's %d\n", alone->getSwitchGroups()[static_cast<size_t>(i)].name.c_str(), theirs, own);
            same = false;
        }
    // A session saved while the old rig still fades out holds the new one, devices and knobs.
    auto reopened = make();
    reopened->setStateInformation(midSwap.getData(), static_cast<int>(midSwap.getSize()));
    for (int slot = 0; slot < static_cast<int>(chain::circuitSlots.size()); ++slot) {
        const auto &theirs = reopened->slot(slot), &own = alone->slot(slot);
        bool match = theirs.getCurrentDocument().name == own.getCurrentDocument().name;
        for (int i = 0; match && i < static_cast<int>(own.getPotGroups().size()) && i < LiveWDFPluginProcessor::kMaxPotKnobs; ++i)
            match = std::abs(reopened->slot(slot).knobParameters().getParameter(theirs.potParameterId(i))->getValue()
                             - alone->slot(slot).knobParameters().getParameter(own.potParameterId(i))->getValue()) < 1e-4f;
        if (!match)
            std::printf("saved during the swap, slot %d opens %s, the preset has %s\n", slot, theirs.getCurrentDocument().name.c_str(), own.getCurrentDocument().name.c_str());
        same &= match;
    }
    double rigLevel = 0, aloneLevel = 0;
    for (int i = 0; i < 3 * static_cast<int>(kSampleRate); i += 128, at += 128) {
        if (i % 4800 < 128) {
            LikeApp::tick(*playing);
            LikeApp::tick(*alone);
        }
        const bool measured = i >= 2 * static_cast<int>(kSampleRate);
        rigLevel += measured * std::pow(play(*playing, at), 2.f);
        aloneLevel += measured * std::pow(play(*alone, at), 2.f);
    }
    const double apart = 10 * std::log10(rigLevel / aloneLevel);
    std::printf("handed back at %.1f s, level %.2f dB from the preset alone\n", handedBack / kSampleRate, apart);
    return same && std::abs(apart) < .1;
}

namespace livewdf {
// A preset picked while another plays, its loader losing its core for 50 ms inside every lock it takes: no block may find one held.
bool checkPresetLoadHeld(const juce::File& preset) {
    LiveWDFPluginProcessor rig(false);
    rig.setPlayConfigDetails(2, 2, kSampleRate, 128);
    rig.prepareToPlay(kSampleRate, 128);
    if (!rig.rigPresetLoad(preset.getSiblingFile("Frusciante Clean.rig"))())
        return false;
    std::atomic<bool> run{true}, holding{false};
    std::atomic<int> blocks{0}, held{0};
    std::thread audio([&] {
#if JUCE_LINUX
        const sched_param priority{10}; // as the app's, or its helpers take no jobs
        pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority);
#endif
        juce::AudioBuffer<float> block(2, 128);
        juce::MidiBuffer midi;
        for (auto next = std::chrono::steady_clock::now(); run; ++blocks, std::this_thread::sleep_until(next += std::chrono::microseconds(2667))) {
            for (int i = 0; i < 128; ++i)
                for (int ch = 0; ch < 2; ++ch)
                    block.setSample(ch, i, .1f * std::sin(.03f * static_cast<float>(blocks * 128 + i)));
            const auto* beside = rig.swap_ == LiveWDFPluginProcessor::Swap::idle ? nullptr : rig.standIn_;
            const auto misses = [&] { return rig.cpu_.thread[0].misses + (beside ? beside->cpu_.thread[0].misses.load() : 0); };
            const int before = misses();
            const auto began = std::chrono::steady_clock::now();
            const bool loads = holding;
            rig.processBlock(block, midi);
            // A late callback counts there too, and a busy machine makes those.
            if (loads && std::chrono::steady_clock::now() - began < std::chrono::milliseconds(2))
                held += misses() - before;
        }
    });
    int ticked = 0;
    const auto play = [&](int count, auto until) {
        for (const int end = blocks + count; blocks < end && !until(); juce::Thread::sleep(1)) {
            if (blocks / 37 != std::exchange(ticked, blocks / 37))
                rig.timerCallback();
            if (rig.loading()) {
                const auto lock = rig.lockEngines();
                holding = true;
                juce::Thread::sleep(50);
                holding = false;
            }
        }
    };
    play(400, [] { return false; });
    bool picked = false, swapped = false;
    rig.loadRig(preset, [&](bool loaded) { picked = loaded; });
    play(60 * 375, [&] { swapped |= &rig.shown() != &rig; return swapped && rig.swap_ == LiveWDFPluginProcessor::Swap::idle; });
    // A device loaded into one slot swaps in the same way, and a knob turned while it builds stays turned.
    bool changed = false;
    auto* knob = rig.knobParameters().getParameter(rig.potParameterId(0));
    rig.changeRig([](LiveWDFPluginProcessor& copy) {
        return copy.slot(1).loadCircuitFromFile(FactorySchematics::folder().getChildFile("pedals_fx/Boss HM-2 Heavy Metal.livewdf"));
    }, [&](bool loaded) { changed = loaded; }, &rig.slot(1));
    play(375, [&] { return rig.quickRigs_[LiveWDFPluginProcessor::kPickedRig].building.valid(); });
    knob->setValueNotifyingHost(.9f);
    play(60 * 375, [&] { return changed && rig.swap_ == LiveWDFPluginProcessor::Swap::idle; });
    changed = changed && rig.slot(1).getCurrentDocument().name == "Boss HM-2 Heavy Metal" && std::abs(knob->getValue() - .9f) < 1e-3f;
    // A device removed while the next pick still fades in stays removed.
    rig.loadRig(preset, {});
    play(60 * 375, [&] { return &rig.shown() != &rig; });
    const bool there = rig.shown().slot(1).hasCircuit();
    rig.clearSlot(1);
    play(60 * 375, [&] { return rig.swap_ == LiveWDFPluginProcessor::Swap::idle; });
    const bool removed = there && !rig.slot(1).hasCircuit();
    run = false;
    audio.join();
    std::printf("preset loaded %d, played beside %d, blocks that met a held lock: %d, device removed mid swap stays removed %d, device and knob changed %d\n", picked, swapped, held.load(), removed, changed);
    return picked && swapped && held == 0 && removed && changed;
}
} // namespace livewdf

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

const BenchCommand commands[] = {
    {"--check-output-effect-controls", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkOutputEffectControls()); }},
    {"--check-reverb-first-use", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkReverbFirstUse()); }},
    {"--check-output-effects-state", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkOutputEffectsState()); }},
    {"--check-amp-cuts", false, 4, 4, [](const juce::File&, int, char** a) { return ok(livewdf::checkAmpCuts(juce::File(a[2]), juce::File(a[3]))); }},
    {"--check-two-drives", false, 3, 3, [](const juce::File&, int, char** a) { return ok(livewdf::checkTwoDrives(juce::File(a[2]))); }},
    {"--check-single-leg-pot", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkSingleLegPot()); }},
    {"--check-knob-curve-length", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkKnobCurveLength()); }},
    {"--check-lite-rectifier", false, 2, 2, [](const juce::File&, int, char**) { return ok(checkLiteRectifier()); }},
    {"--check-live-preview-pot-motion", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLivePreviewPotMotion(f)); }},
    {"--check-live-preview-capture", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLivePreviewCapture(f)); }},
    {"--check-factory-output-irs", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkFactoryOutputIrState(f)); }},
    {"--check-preset-load-held", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkPresetLoadHeld(f)); }},
    {"--check-quick-rig-knobs", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkQuickRigKnobs(f)); }},
    {"--check-nam-rig", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkNamRig(f)); }},
    {"--check-empty-start", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEmptyStart(f)); }},
    {"--write-state", false, 6, 30, [](const juce::File&, int argc, char** argv) { return (argc - 3) % 3 ? 1 : writeState(argc, argv); }},
    {"--check-echo-after-prepare", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEchoAfterPrepare(f)); }},
    {"--check-move-across-amp", true, 3, 5, [](const juce::File& f, int n, char** a) { return ok(checkMoveAcrossAmp(f, n == 5 ? std::atoi(a[3]) : -1, n == 5 ? juce::File(a[4]) : juce::File())); }},
    {"--check-lite-chain-cut", true, 6, 6, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLiteChainCut(f, juce::File(a[3]), juce::File(a[4]), juce::File(a[5]))); }},
    {"--check-lite-replan", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLiteReplan(f, juce::File(a[3]))); }},
    {"--check-auto-full", true, 5, 5, [](const juce::File& f, int, char** a) { return ok(livewdf::checkAutoFull(f, juce::File(a[3]), juce::File(a[4]))); }},
    {"--check-amp-only-session", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(checkAmpOnlySession(f, juce::File(a[3]))); }},
    {"--check-merged-session", true, 6, 7, [](const juce::File& f, int n, char** a) { return ok(checkMergedSession(f, a[3], a[4], std::atoi(a[5]), n == 7 ? a[6] : "")); }},
    {"--check-device-lite", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkDeviceLite(f)); }},
    {"--check-lite-rate", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkLiteRate(f)); }},
    {"--check-lite-no-adapt", true, 5, 5, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLiteNoAdapt(f, juce::File(a[3]), juce::File(a[4]))); }},
    {"--check-held-lite-stage", true, 5, 5, [](const juce::File& f, int, char** a) { return livewdf::checkHeldLiteStage(f, juce::File(a[3]), juce::File(a[4]), false); }},
    {"--check-held-full-stage", true, 5, 5, [](const juce::File& f, int, char** a) { return livewdf::checkHeldLiteStage(f, juce::File(a[3]), juce::File(a[4]), true); }},
    {"--check-no-helpers", true, 5, 5, [](const juce::File& f, int, char** a) { return livewdf::checkNoHelpers(f, juce::File(a[3]), juce::File(a[4])); }},
    {"--check-pool-keeps-audio-cpu", true, 3, 3, [](const juce::File& f, int, char**) { return livewdf::checkPoolKeepsAudioCpu(f); }},
    {"--check-split-amp-to-lite", true, 4, 4, [](const juce::File& f, int, char** a) { return livewdf::checkSplitAmpToLite(f, juce::File(a[3])); }},
    {"--check-auto-try-in-time", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkAutoTryInTime(f, juce::File(a[3]))); }},
    {"--check-device-fallback", true, 4, 5, [](const juce::File& f, int n, char** a) {
        const std::string_view option = n == 5 ? a[4] : "";
        return !option.empty() && option != "--accurate" && option != "--stereo" && option != "--power-lite" && option != "--preamp-lite" ? 1
            : ok(livewdf::checkDeviceFallback(f, juce::File(a[3]), option == "--accurate", option == "--stereo", option == "--power-lite",
                                              option == "--preamp-lite")); }},
    {"--check-card-oversampling", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(checkCardOversampling(f, juce::File(a[3]))); }},
    {"--check-lite-latency", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(checkLiteLatency(f, juce::File(a[3]))); }},
    {"--check-eq-lite-failed-move", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEqLiteFailedMove(f)); }},
    {"--check-eq-lite-restored", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkEqLiteRestored(f)); }},
    {"--check-linked-lite-alone", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLinkedLiteAlone(f)); }},
    {"--check-older-factory-path", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkOlderFactoryPath(f)); }},
    {"--check-eq-lite-follows", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkEqLiteFollows(f)); }},
    {"--check-eq-sweep", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkEqSweep(f)); }},
    {"--check-switch-heard", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkSwitchHeard(f)); }},
    {"--check-eq-network", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkEqNetwork(f, {})); }},
    {"--write-eq-network", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkEqNetwork(f, juce::File::getCurrentWorkingDirectory().getChildFile(a[3]))); }},
    {"--check-export-knob-stop", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkExportKnobStop(f)); }},
    {"--check-eq-lite-many-sections", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEqLiteManySections(f)); }},
    {"--check-eq-lite-clip", true, 3, 3, [](const juce::File& f, int, char**) { return ok(checkEqLiteClip(f)); }},
    {"--check-eq-curve", true, 3, 99, [](const juce::File& f, int n, char** a) { return ok(checkEqCurve(f, n - 3, a + 3)); }},
    {"--check-modulation-lite", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkModulationLite(f)); }},
    {"--check-full-ready", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkFullReady(f)); }},
    {"--check-plays-with-editor", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkPlaysWithEditor(f)); }},
    {"--check-parameter-order", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkParameterOrder(f)); }},
    {"--check-switch-parameters", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkSwitchParameters(f)); }},
    {"--check-stereo-default", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkStereoDefault(f)); }},
    {"--check-removal", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkRemoval(f)); }},
    {"--check-line-level", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkLineLevel(f, juce::File(a[3]))); }},
    {"--check-slot-switch-move", true, 6, 7, [](const juce::File& f, int argc, char** a) {
        return ok(livewdf::checkSlotSwitchMove(f, a[3], std::atoi(a[4]), std::atoi(a[5]), argc > 6 ? livewdf::chain::ampSlot : 0)); }},
    {"--check-throw-cover", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkThrowCover(f)); }},
    {"--check-late-cause", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLateCause(f)); }},
    {"--check-voice-switches", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkVoiceSwitches(f)); }},
    {"--check-offline-full", true, 3, 5, [](const juce::File& f, int n, char** a) {
        std::vector<juce::File> devices{f};
        for (int i = 3; i < n; ++i)
            devices.emplace_back(a[i]);
        return ok(livewdf::checkOfflineFull(devices));
    }},
    {"--check-slot-quality", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkSlotQuality(f)); }},
    {"--check-lite-switch-moves", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLiteSwitchMoves(f)); }},
    {"--check-lite-every-throw", true, 3, 99, [](const juce::File& f, int n, char** a) {
        return ok(livewdf::checkLiteEveryThrow(f) && std::all_of(a + 3, a + n, [](const char* more) { return livewdf::checkLiteEveryThrow(juce::File(more)); }));
    }},
    {"--check-lite-fitted-switch", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLiteFittedSwitch(f)); }},
    {"--check-unit-lite-kept", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkUnitLiteKept(f)); }},
    {"--check-bbd-handover", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkBbdHandover(f)); }},
    {"--check-power-amp", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkPowerAmp(f)); }},
    {"--check-keyed-gate", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkKeyedGate(f)); }},
    {"--check-held-power-section", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkHeldPowerSection(f)); }},
    {"--check-held-midi", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkHeldMidi(f)); }},
    {"--check-voice-steal", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkVoiceSteal(f)); }},
    {"--check-kit-lite", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkKitLite(f)); }},
    {"--check-added-knobs", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkAddedKnobs(f)); }},
    {"--check-unison", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkUnison(f)); }},
    {"--check-voice-tune", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkVoiceTune(f)); }},
    {"--check-first-note", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkFirstNote(f)); }},
    {"--check-lfo-delay", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLfoDelay(f)); }},
    {"--check-lite-rest", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkLiteRest(f)); }},
    {"--check-voice-rest", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkVoiceRest(f)); }},
    {"--check-note-rests", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkNoteRests(f)); }},
    {"--check-bend-velocity", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkBendAndVelocity(f)); }},
    {"--check-ext-input", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkExtInput(f)); }},
    {"--check-patch-cable", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkPatchCable(f)); }},
    {"--check-voice-lite-switch", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkVoiceLiteSwitch(f)); }},
    {"--check-polyphony", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkPolyphony(f)); }},
    {"--check-power-amp-in", true, 5, 5, [](const juce::File& f, int, char** a) { return ok(livewdf::checkAmpJacks(f, juce::File(a[3]), juce::File(a[4]), false)); }},
    {"--check-loop-cables", true, 5, 5, [](const juce::File& f, int, char** a) { return ok(livewdf::checkAmpJacks(f, juce::File(a[3]), juce::File(a[4]), true)); }},
    {"--check-steps", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkSteps(f)); }},
    {"--check-modulation-to-lite", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkModulationToLite(f)); }},
    {"--check-late-device", true, 3, 4, [](const juce::File& f, int n, char**) { return ok(livewdf::checkLateDevice(f, n == 4)); }},
    {"--check-gain-reduction", true, 3, 3, [](const juce::File& f, int, char**) { return ok(livewdf::checkGainReduction(f)); }},
    {"--check-dynamics-lite-programme", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkDynamicsLiteProgramme(f, juce::File(a[3]))); }},
    {"--check-compressor-curve", true, 4, 5, [](const juce::File& f, int n, char** a) { return ok(checkCompressorCurve(f, n == 5 ? a[4] : "", std::stod(a[3]))); }},
    {"--check-reduction-meter", true, 6, 7, [](const juce::File& f, int n, char** a) { return ok(livewdf::checkReductionMeter(f, std::stod(a[3]), std::stod(a[4]), a[5] == std::string_view("lite"), n == 7 ? a[6] : "")); }},
    {"--check-recalled-reference", true, 4, 4, [](const juce::File& f, int, char** a) { return ok(livewdf::checkRecalledReference(f, juce::File::getCurrentWorkingDirectory().getChildFile(a[3]))); }},
    {"--check-dynamics-lite", true, 4, 5, [](const juce::File& f, int n, char** a) { return ok(livewdf::checkDynamicsLite(f, std::stod(a[3]), n == 5 ? a[4] : "")); }},
};

}  // namespace

std::span<const BenchCommand> checkCommands() { return commands; }
