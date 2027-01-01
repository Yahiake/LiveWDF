#include "PluginProcessor.h"
#include <juce_cryptography/juce_cryptography.h>
#include "spice/MatchedPentodes.h"
#include "PluginEditor.h"
#include "FactorySchematics.h"
#include "FastLiveCache.h"
#include "Calibration.h"
#include "LitePool.h"
#include "StandaloneInput.h"

#include "format/AcSource.h"
#include "format/Calibrate.h"
#include "format/MainsSupply.h"
#include "wdf/compile/DcStarts.h"
#include "wdf/solver/PentodePairSolve.h"
#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_audio_plugin_client/Standalone/juce_StandaloneFilterWindow.h>

#include <algorithm>
#include <bit>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <iterator>
#include <numeric>
#include <sstream>
#include <thread>

namespace livewdf {

namespace {

// A cable end in a saved rig: the rig input, the host's sidechain bus, a circuit slot by its id, or its send as
// `<id>:<jack>`.
constexpr int unknownEnd = -3;
juce::String cableEnd(int unit) {
    return unit == LiveWDFPluginProcessor::rigInput ? "input" : unit == LiveWDFPluginProcessor::hostSidechain ? "sidechain"
        : chain::circuitSlots[static_cast<size_t>(unit % LiveWDFPluginProcessor::sendSource)].id;
}
int cableEnd(const juce::String& name) {
    if (name == "input" || name == "sidechain")
        return name == "input" ? LiveWDFPluginProcessor::rigInput : LiveWDFPluginProcessor::hostSidechain;
    const auto id = name.upToFirstOccurrenceOf(":", false, false);
    const auto at = std::ranges::find_if(chain::circuitSlots, [&](const auto& slot) { return id == slot.id; });
    return at == chain::circuitSlots.end() ? unknownEnd
        : static_cast<int>(at - chain::circuitSlots.begin()) + (name.containsChar(':') ? LiveWDFPluginProcessor::sendSource : 0);
}

// A device's extra input jacks: its `src` parts named for a jack, in the sheet's order.
std::vector<const wdf::SchematicComponent*> jackParts(const wdf::LiveWDFDocument& doc, size_t most) {
    std::vector<const wdf::SchematicComponent*> parts;
    for (const auto& part : doc.components)
        if (part.type == "src" && part.properties.contains("jack") && parts.size() < most)
            parts.push_back(&part);
    return parts;
}

bool isDetector(const wdf::SchematicComponent* part) {
    return part && part->properties.contains("detector") && part->properties.at("detector") == "true";
}

// Whether the switch `name` hands a detector over to its jack.
bool keysDetector(const wdf::LiveWDFDocument& doc, const std::string& name) {
    return std::ranges::any_of(doc.components, [&](const wdf::SchematicComponent& part) {
        const auto thrown = part.properties.find("switch");
        return isDetector(&part) && thrown != part.properties.end() && thrown->second == name;
    });
}

// The low-frequency group delay is the first moment of the oversampling
// round trip. Measure after decimation so the phase of the decimator is included.
float halfBandLatency(wdf::OversamplingFactor factor) {
    wdf::HalfBandOversampler oversampler(factor);
    double gain = 0.0;
    double moment = 0.0;
    for (int i = 0; i < 256; ++i) {
        const double sample = oversampler.process(i == 0 ? 1.0 : 0.0, [](double x) { return x; });
        gain += sample;
        moment += i * sample;
    }
    return static_cast<float>(moment / gain);
}

std::atomic_flag affineWorkerBusy;
// LIVEWDF_TICK_SYNC (the bench's repeatable --like-app): a timer tick waits for the jobs it starts.
const bool tickSync = std::getenv("LIVEWDF_TICK_SYNC") != nullptr;

void nameLegacyAmp(wdf::LiveWDFDocument& doc, const juce::File& file) {
    if (!doc.name.empty() && doc.name != "Untitled Circuit")
        return;
    const auto title = file.getFileNameWithoutExtension().toStdString();
    if (OutputEffects::suggestedCabinet(title).isNotEmpty())
        doc.name = title;
}

// Parsed once per process and content, as a session loads many instances of the same few devices.
std::shared_ptr<const wdf::LiveWDFDocument> factorySheet(const juce::File& file, std::string& error) {
    static std::mutex mutex;
    static std::map<juce::String, std::pair<std::string, std::shared_ptr<const wdf::LiveWDFDocument>>> sheets;
    auto text = file.loadFileAsString().toStdString();
    const std::lock_guard lock(mutex);
    auto& [parsed, sheet] = sheets[file.getFullPathName()];
    if (sheet == nullptr || parsed != text) {
        const auto drawn = std::make_shared<wdf::LiveWDFDocument>();
        if (!wdf::LiveWDFDocument::fromJson(text, *drawn, error))
            return nullptr;
        parsed = std::move(text);
        sheet = drawn;
    }
    return sheet;
}

struct AffineWorkerSlot {
    std::atomic_flag& busy;
    ~AffineWorkerSlot() { busy.clear(std::memory_order_release); }
};

void buildSettledTransfer(auto& work, size_t input, int output, bool preview, bool allowOutputOnly, double peak, bool allowPad,
                          std::span<const int> readNodes = {}) {
    const auto routes = wdf::route::forMode(preview ? wdf::route::Mode::fast : wdf::route::Mode::accurate) & ~unsigned{wdf::route::lag};
    work.left.build(input, routes);
    work.right.build(input, routes);
    if (preview)
        work.left.screenCircuitPlan(work.right, input, output);
    if (work.compilePreview)
        work.left.prepareCompiledPreviewPair(work.right, input, output, allowOutputOnly, peak, allowPad, readNodes);
    else {
        work.left.prepareRoutes(input, output, routes);
        work.right.prepareRoutes(input, output, routes);
    }
}

/// The sentence the plugin shows when it cannot build the circuit.
///
/// **The engine's message is true and useless.** "rootTransfer failed
/// (singular linear network)" says the solver gave up and not why; the
/// drawing's own answer is "a part is joined to nothing", and that is a thing
/// the user can go and fix.
///
/// The same finding the editor uses, from the same place
/// (`spice/Connectivity.h`) -- so the plugin and the editor cannot disagree
/// about what is wrong with a circuit.
std::string describeRejection(const wdf::LiveWDFDocument& doc,
                               const std::string& engineMessage) {
    const auto unconnected = doc.unconnectedPins();
    if (!unconnected.empty())
        return unconnected.front().first + " is not connected to anything"
               " -- the circuit cannot be built";

    return "circuit rejected: " + engineMessage;
}

bool isDynamicsCategory(const std::string& category) {
    const auto name = juce::String(category).toLowerCase();
    return name.contains("dynamics") || name.contains("compress") || name.contains("suppress");
}

// Guitar pedals in the same categories take the -20 dBu instrument reference, .87 V, and a circuit stating none takes 1 V.
bool isLineLevel(const wdf::LiveWDFDocument& doc) {
    static constexpr std::string_view studio[] = {"Dynamics", "EQ", "Studio EQ", "Enhancement", "Preamp"};
    const double volts = doc.inputVoltsPerFullScale();
    return std::ranges::find(studio, doc.category) != std::end(studio) && (volts < .87 || volts > 1.);
}

// -60 dBFS, far below a compressor's threshold.
constexpr double kStaticGainTestLevel = 1e-3;
// -18 dBFS opens a gate at one end of its threshold knob, -30 dBFS leaves it shut at the other.
constexpr double kOpenGateTestLevel = .125, kShutGateTestLevel = .03;

// The section whose Lite plays: a drive device with its EQ switched in plays the EQ's derived Lite.
const wdf::ProfileSection* playingSection(const wdf::LiveWDFDocument& doc, const std::vector<wdf::ProfileSection>& sections) {
    const auto eq = std::ranges::find(sections, "eq", &wdf::ProfileSection::type);
    return sections.empty() ? nullptr
        : eq != sections.end() && sections.front().type == "drive" && !doc.sectionSwitchedAsFitted(sections.front())
            && doc.sectionSwitchedAsFitted(*eq) ? &*eq : &sections.front();
}

// The Lite file a section plays, empty for none.
std::string modelJson(const wdf::ProfileSection* found) {
    if (found == nullptr || !FactorySchematics::ensureInstalled().wasOk())
        return {};
    // A player's own Lite without the mark was fitted when every Lite played behind the correction.
    if (!found->modelInline.empty())
        return found->modelInline.find("\"fit_warped\"") == std::string::npos ? "{\"fit_warped\": true, " + found->modelInline.substr(found->modelInline.find('{') + 1)
                                                                              : found->modelInline;
    // LIVEWDF_LITE_NEXT: a folder of refitted Lites (schematics/power-profiles-next) that play in place of the shipped ones it has
    const char* folder = std::getenv("LIVEWDF_LITE_NEXT");
    if (const auto next = folder && *folder ? juce::File(folder).getChildFile(found->modelFile) : juce::File(); next.existsAsFile())
        return next.loadFileAsString().toStdString();
    // The Lites power-profiles-next/playing.txt lists play from there; the GP-50, which has no smooth clip table, keeps power-profiles.
    const auto newer = FactorySchematics::folder().getChildFile("power-profiles-next");
    return (juce::StringArray::fromLines(newer.getChildFile("playing.txt").loadFileAsString()).contains(found->modelFile)
        ? newer : newer.getSiblingFile("power-profiles")).getChildFile(found->modelFile).loadFileAsString().toStdString();
}

// A slot's block choice as the host sees it: that slot's own lite_block, read and written through.
struct SlotQuality final : juce::AudioParameterChoice {
    SlotQuality(const juce::String& id, const juce::String& name)
        : AudioParameterChoice({id, 7}, name, {"Kind", "Full", "Auto", "Lite"}, 0,
                               juce::AudioParameterChoiceAttributes().withAutomatable(false)) {}
    float getValue() const override { return block ? block->getValue() : 0.f; }
    void setValue(float value) override {
        if (block)
            block->setValueNotifyingHost(value);
    }
    juce::RangedAudioParameter* block = nullptr;
};

// A parameter whose positions the playing device names.
struct NamedPositions : juce::AudioParameterInt {
    using AudioParameterInt::AudioParameterInt;
    juce::String getText(float value, int) const override {
        const juce::SpinLock::ScopedLockType hold(lock);
        const int at = juce::roundToInt(convertFrom0to1(value));
        return positions.isEmpty() ? juce::String(at) : positions[std::min(at, positions.size() - 1)];
    }
    void name(juce::StringArray throws) {
        const juce::SpinLock::ScopedLockType hold(lock);
        positions = std::move(throws);
    }
    juce::StringArray positions;
    mutable juce::SpinLock lock;
};

// A device's switch as the host sees it: the throw it asks for, which the timer moves through the live switch path.
struct SwitchThrow final : NamedPositions {
    SwitchThrow(const juce::String& id, const juce::String& name)
        : NamedPositions({id, 8}, name, 0, wdf::kMaxSwitchThrows - 1, 0, juce::AudioParameterIntAttributes().withAutomatable(false)) {}
    void valueChanged(int) override { moved = true; }
    std::atomic<bool> moved{false};
};

// An instrument's input jack: the output jack whose cable is in it, 0 for none.
struct JackSource final : NamedPositions {
    explicit JackSource(int index)
        : NamedPositions({"jack_" + juce::String(index), 10}, "Jack " + juce::String(index + 1) + " source", 0, 31, 0) {}
    juce::String getName(int length) const override {
        const juce::SpinLock::ScopedLockType hold(lock);
        return jack.isEmpty() ? NamedPositions::getName(length) : (jack + " source").substring(0, length);
    }
    void follow(const juce::String& input, juce::StringArray outputs) {
        name(std::move(outputs));
        const juce::SpinLock::ScopedLockType hold(lock);
        jack = input;
    }
    juce::String jack;
};

// Knows whether the user, the host or a restored session has set it, so a device load only sets it while none has.
struct StereoCircuits final : juce::AudioParameterBool {
    StereoCircuits() : AudioParameterBool({"stereo", 1}, "Stereo circuits", false) {}
    void valueChanged(bool) override { chosen = true; }
    std::atomic<bool> chosen{false};
};

}  // namespace

static juce::File settingFile(const char* name) {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF").getChildFile(name);
}

static void saveSetting(const char* name, bool enabled) {
    if (enabled)
        settingFile(name).deleteFile();
    else
        settingFile(name).create();
}

namespace sectionsApart {
void load() {
    static std::once_flag once;
    std::call_once(once, [] { on = !settingFile("sections-apart-off").existsAsFile(); });
}

void save(bool enabled) {
    on = enabled;
    saveSetting("sections-apart-off", enabled);
}
}  // namespace sectionsApart

namespace pairSolve {
bool on() { return wdf::solver::gPairSolve.load(std::memory_order_relaxed); }

void load() {
    static std::once_flag once;
    std::call_once(once, [] { wdf::solver::setPairSolve(!settingFile("pair-solve-off").existsAsFile()); });
}

void save(bool enabled) {
    wdf::solver::setPairSolve(enabled);
    saveSetting("pair-solve-off", enabled);
}
}  // namespace pairSolve

// ==============================================================================
// Parameter Layout
// ==============================================================================
static constexpr int potsBeforeTwentyFour = 16;

juce::AudioProcessorValueTreeState::ParameterLayout LiveWDFPluginProcessor::createParameterLayout(bool slots) {
    std::vector<std::unique_ptr<juce::RangedAudioParameter>> params;
    const auto addFloat = [&](const juce::String& id, int version, const juce::String& name, float min, float max, float step,
                              float start, const juce::AudioParameterFloatAttributes& attributes = {}) {
        params.push_back(std::make_unique<juce::AudioParameterFloat>(juce::ParameterID{id, version}, name,
                                                                     juce::NormalisableRange<float>(min, max, step), start, attributes));
    };
    const auto addBool = [&](const juce::String& id, int version, const juce::String& name, bool start, bool automatable = true) {
        params.push_back(std::make_unique<juce::AudioParameterBool>(juce::ParameterID{id, version}, name, start,
                                                                    juce::AudioParameterBoolAttributes().withAutomatable(automatable)));
    };
    const auto addChoice = [&](const juce::String& id, int version, const juce::String& name, const juce::StringArray& choices, int start) {
        params.push_back(std::make_unique<juce::AudioParameterChoice>(juce::ParameterID{id, version}, name, choices, start));
    };
    const auto dB = juce::AudioParameterFloatAttributes().withLabel("dB"), percent = juce::AudioParameterFloatAttributes().withLabel("%");
    // Read as the 0 to 10 a pot's dial shows.
    const auto dial = juce::AudioParameterFloatAttributes()
        .withStringFromValueFunction([](float value, int) { return juce::String(value * 10.0f, 1); })
        .withValueFromStringFunction([](const juce::String& text) { return text.getFloatValue() / 10.0f; });

    addFloat("input_trim", 1, "Input Trim", -24.0f, 24.0f, 0.1f, 0.0f, dB);
    addFloat("output_master", 1, "Output Master", -48.0f, 18.0f, 0.1f, 0.0f, dB);
    addFloat("mix", 1, "Mix", 0.0f, 100.0f, 0.5f, 100.0f, percent);
    addChoice("oversampling", 1, "Oversampling", {"1x (Direct)", "2x (Polyphase)", "4x (Polyphase)", "8x (Polyphase)",
                                                  "2x (Halfband IIR)", "4x (Halfband IIR)"}, 0);
    addBool("grid_current", 1, "Grid Current", true);
    // Mono is the default because one engine is half the work of two and most
    // guitar/amp chains are mono until the very end; defaultStereo() turns it on for studio devices.
    params.push_back(std::make_unique<StereoCircuits>());
    addBool("two_cores", 1, "Two cores", true);
    // The layout has to exist before the document is known, so this is the ceiling: kMaxPotKnobs groups always get a
    // parameter, and a document with more keeps their saved positions.
    for (int i = 0; i < potsBeforeTwentyFour; ++i)
        addFloat("pot_" + juce::String(i), 1, "Pot " + juce::String(i + 1), 0.0f, 1.0f, 0.0f, 0.5f, dial);
    addBool("report_latency", 1, "Report Latency", true, false);
    addChoice("solve_quality", 1, "Solve Quality", {"Accurate", "Preview"}, 1);
    addBool("accurate_export", 1, "Accurate export", false);
    addBool("export_4x", 1, "4x export", false);
    // No longer read: Preview is solve_quality alone. Registered so host projects that saved or automate it still load.
    addBool("compiled_preview", 1, "Compiled Preview", true);
    addBool("chain_input", 1, "Input from physical chain", false, false);
    addBool("match_output", 1, "Match output level", true, false);
    for (size_t i = 0; i < numPorts; ++i)
        addFloat(portParameterIds[i], 1, i == 0 ? "Source impedance" : "Output load", 0.f, 1.f,
                 static_cast<float>(wdf::PortImpedanceRange::step), 0.f);
    addBool("preview_pad", 1, "Preview pad", false);
    addBool("cab_enabled", 1, "Cabinet IR", false);
    addFloat("reverb_mix", 1, "Reverb Level", 0.0f, 100.0f, 0.5f, 0.0f, percent);
    addChoice("power_amp", 3, "Power Amp", {"Preamp", "Power amp", "Both"}, 2);
    for (const auto* id : liteSwitches)
        addChoice(id, 1, "Lite " + juce::String(id).fromFirstOccurrenceOf("_", false, false), {"Full", "Auto", "Lite"}, 1);
    // A block's own choice; Kind plays the switch of its kind above, as states saved before the per-block choice do.
    for (const auto* id : {"lite_block", "lite_block_preamp"})
        addChoice(id, 1, id, {"Kind", "Full", "Auto", "Lite"}, 0);
    addFloat("reverb_size", 3, "Reverb Size", 50.0f, 150.0f, 1.0f, 100.0f, percent);
    addFloat("cab_tightness", 3, "Cab Tightness", 0.0f, 100.0f, 1.0f, 50.0f, percent);
    addFloat("cab_transparency", 3, "Cab Transparency", 0.0f, 100.0f, 1.0f, 15.0f, percent);
    addBool("cab_adjust_on", 1, "Cab Adjustments", false);
    addFloat("reverb_predelay", 3, "Reverb Pre-delay", 0.0f, OutputEffects::maxPreDelayMs, 1.0f, 0.0f,
             juce::AudioParameterFloatAttributes().withLabel("ms"));
    addBool("circuit_bypass", 1, "Circuit Bypass", false);
    if (chain::rig) {
        addBool("experimental_presets", 4, "Experimental devices", false, false);
        addFloat("amp_input_trim", 4, "Amp Input Trim", -24.0f, 24.0f, 0.1f, 0.0f, dB);
        addFloat("amp_make_up", 6, "Amp Make Up", -24.0f, 24.0f, 0.1f, 0.0f, dB);
    }
    // A slot is a place in the chain that takes a device of any kind, so its parameters are named by number.
    const auto eachSlot = [&](const auto& add) {
        for (int place = 1; const auto& slot : chain::circuitSlots)
            if (slots && &slot != &chain::circuitSlots[chain::ampSlot])
                add(juce::String(slot.id), "Slot " + juce::String(place++) + " ");
    };
    eachSlot([&](const juce::String& id, const juce::String& name) {
        addBool(id + "_bypass", 4, name + "Bypass", false);
        addBool(id + "_makeup", 5, name + "Level match", false);
        for (int i = 0; i < potsBeforeTwentyFour; ++i)
            addFloat(id + "_pot_" + juce::String(i), 4, name + "Pot " + juce::String(i + 1), 0.0f, 1.0f, 0.0f, 0.5f, dial);
    });
    // Frozen up to here as 1.0.10 released it: hosts may index parameters by place, so new ones only go at the end.
    addBool("noise_hum", 1, "Noise and hum", true, false);
    // A card's own oversampling; Card plays the factor its document asks for. The chain's choice stays the floor.
    addChoice("card_oversampling", 1, "Card oversampling", {"Card", "1x", "2x", "4x"}, 0);
    eachSlot([&](const juce::String& id, const juce::String& name) {
        params.push_back(std::make_unique<SlotQuality>(id + "_quality", name + "Quality"));
    });
    // Read-only for the host, set by the timer: 1 once every playing block plays as chosen, its Full plan compiled.
    params.push_back(std::make_unique<juce::AudioParameterBool>(juce::ParameterID{"full_ready", 1}, "Full ready", false,
        juce::AudioParameterBoolAttributes().withAutomatable(false).withCategory(juce::AudioProcessorParameter::otherMeter)));
    if (chain::synth && juce::PluginHostType::getPluginLoadedAs() == wrapperType_Standalone)
        params.push_back(std::make_unique<juce::AudioParameterBool>(
            juce::ParameterID{"computer_keyboard", 1}, "Computer keyboard", true,
            juce::AudioParameterBoolAttributes().withAutomatable(false)));
    // Read-only for the host, set by the timer: 0 while a block would play silence or dry in place of the devices.
    params.push_back(std::make_unique<juce::AudioParameterBool>(juce::ParameterID{"can_play", 1}, "Can play", false,
        juce::AudioParameterBoolAttributes().withAutomatable(false).withCategory(juce::AudioProcessorParameter::otherMeter)));
    for (const auto [from, to, version] : {std::array{potsBeforeTwentyFour, 24, 8}, std::array{24, kMaxPotKnobs, 9}}) {
        for (int i = from; i < to; ++i)
            addFloat("pot_" + juce::String(i), version, "Pot " + juce::String(i + 1), 0.0f, 1.0f, 0.0f, 0.5f, dial);
        eachSlot([&](const juce::String& id, const juce::String& name) {
            for (int i = from; i < to; ++i)
                addFloat(id + "_pot_" + juce::String(i), version, name + "Pot " + juce::String(i + 1), 0.0f, 1.0f, 0.0f, 0.5f, dial);
        });
    }
    for (int i = 0; synthParameters && i < kMaxPatchJacks; ++i)
        params.push_back(std::make_unique<JackSource>(i));
    if (synthParameters) {
        addFloat("bend_range", 11, "Bend range", 0.0f, 24.0f, 1.0f, 2.0f, juce::AudioParameterFloatAttributes().withLabel("semitones"));
        addFloat("velocity_level", 11, "Velocity to level", 0.0f, 100.0f, 0.0f, 0.0f, percent);
        addFloat("velocity_cutoff", 11, "Velocity to cutoff", 0.0f, 100.0f, 0.0f, 0.0f, percent);
        addBool("ext_noise", 12, "Noise into EXT", false);
    }
    // Closed at 24: anything new goes after these, more switches too, as a second range.
    for (int i = 0; i < LiveWDFPluginProcessor::kMaxSwitches; ++i) {
        const auto addSwitch = [&](const juce::String& id, const juce::String& name) {
            params.push_back(std::make_unique<SwitchThrow>(id + "switch_" + juce::String(i), name + "Switch " + juce::String(i + 1)));
        };
        addSwitch({}, {});
        eachSlot([&](const juce::String& id, const juce::String& name) { addSwitch(id + "_", name); });
    }
    eachSlot([&](const juce::String& id, const juce::String& name) {
        addChoice(id + "_sidechain", 13, name + "Sidechain", {"Own input", "Sidechain"}, 0);
    });
    if (synthParameters)
        addChoice("keys", 14, "Keys", {"Real", "Modern"}, 0);

    return { params.begin(), params.end() };
}

// ==============================================================================
// Processor Construction & Audio Callbacks
// ==============================================================================
LiveWDFPluginProcessor::LiveWDFPluginProcessor(LiveWDFPluginProcessor* host, int slotIndex, bool loadDefaultAmp)
    : AudioProcessor([&] {
          const auto buses = BusesProperties().withInput("Input", juce::AudioChannelSet::stereo(), !chain::synth)
                                              .withOutput("Output", juce::AudioChannelSet::stereo(), true);
          // Off until the host routes something to it.
          return chain::rig && !host ? buses.withInput("Sidechain", juce::AudioChannelSet::stereo(), false) : buses;
      }()),
      apvts_(*this, nullptr, "Parameters", createParameterLayout(chain::rig && !host)), host_(host),
      slotPrefix_(host && slotIndex != chain::ampSlot ? juce::String(chain::circuitSlots[static_cast<size_t>(slotIndex)].id) + "_" : juce::String()),
      slotIndex_(slotIndex), kind_(slotIndex) {
    if (hosted_ && !host_)
        ++instances_->count;
    static constexpr const char* settings[] = {"stereo", "oversampling", "grid_current", "solve_quality", "accurate_export", "export_4x", "noise_hum",
                                               "report_latency", "lite_preamp", "lite_power_amp", "lite_eqs",
                                               "lite_dynamics", "lite_drives", "lite_modulation"};
    static_assert(std::size(settings) == std::tuple_size_v<decltype(chainSettings_)>);
    std::ranges::transform(settings, chainSettings_.begin(), [this](const char* id) { return apvts_.getParameter(id); });
    std::ranges::transform(liteSwitches, liteSwitchValues_.begin(), [this](const char* id) { return apvts_.getRawParameterValue(id); });
    for (int i = 0; i < kMaxPotKnobs; ++i)
        knobValues_[static_cast<size_t>(i)] = knobParameters().getRawParameterValue(potParameterId(i));
    pairSolve::load();
    sectionsApart::load();
    if (auto* standalone = juce::StandalonePluginHolder::getInstance(); standalone && !host && !chain::synth)
        livewdf::StandaloneInput::follow(*standalone);
    if (host) {
        slotBypass_ = host->apvts_.getRawParameterValue(slotPrefix_ + "bypass");
        slotMakeup_ = host->apvts_.getRawParameterValue(slotPrefix_ + "makeup");
        slotSidechain_ = host->apvts_.getRawParameterValue(slotPrefix_ + "sidechain");
        apvts_.getParameter("output_master")->setValueNotifyingHost(apvts_.getParameter("output_master")->convertTo0to1(0.f));
    } else if (chain::rig) {
        for (int i = 0; i < static_cast<int>(slots_.size()); ++i) {
            slots_[static_cast<size_t>(i)].reset(new LiveWDFPluginProcessor(this, i, false));
            auto& slot = *slots_[static_cast<size_t>(i)];
            if (auto* quality = dynamic_cast<SlotQuality*>(apvts_.getParameter(slot.slotPrefix_ + "quality")))
                quality->block = slot.apvts_.getParameter("lite_block");
        }
        auto& power = *slots_[chain::ampSlot];
        power.firstInChain_ = false;
        auto* section = power.apvts_.getParameter("power_amp");
        section->setValueNotifyingHost(section->convertTo0to1(static_cast<float>(AmpSection::powerAmp)));
    }
    // The split amp's power section moves with the amp, which owns the unprefixed parameters.
    for (int i = 0; !(host && slotIndex == chain::ampSlot) && i < kMaxSwitches; ++i)
        switchParams_[static_cast<size_t>(i)] = dynamic_cast<juce::AudioParameterInt*>(knobParameters().getParameter(slotPrefix_ + "switch_" + juce::String(i)));
    for (int i = 0; synthParameters && !host && i < kMaxPatchJacks; ++i)
        patches_[static_cast<size_t>(i)] = apvts_.getRawParameterValue("jack_" + juce::String(i));
    if (synthParameters) {
        bendRange_ = knobParameters().getRawParameterValue("bend_range");
        velocityLevel_ = knobParameters().getRawParameterValue("velocity_level");
        velocityCutoff_ = knobParameters().getRawParameterValue("velocity_cutoff");
        extNoise_ = knobParameters().getRawParameterValue("ext_noise");
        modernKeys_ = knobParameters().getRawParameterValue("keys");
    }
    for (size_t i = 0; i < numPorts; ++i)
        ports_[i].parameter = apvts_.getRawParameterValue(portParameterIds[i]);
    forcePhoneSettings();
    wdf::engine::keepDcStartsIn(juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
                                    .getChildFile("LiveWDF").getChildFile("DC starts").getFullPathName().toStdString());
    if (!host) {
        hostDisplay_ = makeHostDisplay(*this);
        // Not in the state tree: every change there runs its copy timer. Their index may shift: read-only, they hold no automation.
        const auto meter = [&](const char* id, const char* name, float max, float start, juce::AudioProcessorParameter::Category category) {
            auto* parameter = new juce::AudioParameterFloat(juce::ParameterID{id, 1}, name, juce::NormalisableRange<float>(-90.f, max), start,
                juce::AudioParameterFloatAttributes().withLabel("dB").withAutomatable(false).withCategory(category));
            addParameter(parameter);
            return parameter;
        };
        gainReductionMeter_ = meter("gain-reduction", "Gain reduction", 0.f, 0.f, juce::AudioProcessorParameter::compressorLimiterGainReductionMeter);
        envelopeMeter_ = meter("envelope", "Envelope", 12.f, -60.f, juce::AudioProcessorParameter::inputMeter);
        const auto playingLite = [&](int unit, const juce::String& prefix, const juce::String& name) {
            addParameter(playingLiteReadouts_[static_cast<size_t>(unit)] = new juce::AudioParameterChoice(juce::ParameterID{prefix + "playing-lite", 1},
                name + "Playing Lite", {"Full", "Lite", "Mixed"}, 0,
                juce::AudioParameterChoiceAttributes().withAutomatable(false).withCategory(juce::AudioProcessorParameter::otherMeter)));
        };
        playingLite(chain::ampSlot, {}, {});
        for (int unit = 0, place = 1; chain::rig && unit < chain::cabUnit; ++unit)
            if (unit != chain::ampSlot)
                playingLite(unit, slot(unit).slotPrefix_, "Slot " + juce::String(place++) + " ");
    }
    // JUCE's timer only copies values into the tree, which saving the state does itself.
    ((juce::Timer&) apvts_).stopTimer();
    addListener(&(host ? host : this)->movement_);
    if (!host)
        startTimerHz(10);
    // A block's choice ticks at once instead of at the next tick.
    const auto choice = [one = apvts_.getRawParameterValue("lite_block"), other = apvts_.getRawParameterValue("lite_block_preamp")] { return std::pair(one->load(), other->load()); };
    liteFollow_.emplace([this, choice, chosen = choice()]() mutable {
        if (const auto now = choice(); std::exchange(chosen, now) != now)
            liteChosen_ = true, triggerAsyncUpdate();
        return false;
    });

    // Initialize oversamplers (2x = factor 1, 4x = factor 2, 8x = factor 3)
    oversampler2x_ = std::make_unique<juce::dsp::Oversampling<float>>(
        2, 1, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true);
    oversampler4x_ = std::make_unique<juce::dsp::Oversampling<float>>(
        2, 2, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true);
    oversampler8x_ = std::make_unique<juce::dsp::Oversampling<float>>(
        2, 3, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true);

    FactorySchematics::listDsp = chain::rig;
    FactorySchematics::listSynths = chain::synth;
    if (const auto installed = FactorySchematics::ensureInstalled(); installed.failed())
        juce::Logger::writeToLog("Factory schematics: " + installed.getErrorMessage());
    else if (loadDefaultAmp)
        loadCircuitFromFile(chain::synth ? FactorySchematics::folder().getChildFile("synths").getChildFile("Roland Juno-106.livewdf")
                                         : FactorySchematics::folder().getChildFile("amps")
                                               .getChildFile("Marshall JCM800 2203.livewdf"));
}

// The cab when on, and beside an amp so a click on it plays at once; the reverb when on; an echo device's echo.
bool LiveWDFPluginProcessor::usesOutputEffects() const noexcept {
    const auto settings = outputEffectSettings();
    return echoDevice() || (!host_ && (settings.cabinet || settings.reverbLevel > 0.f || (hasCircuit() && ampSection_)));
}

void LiveWDFPluginProcessor::buildOutputEffects() {
    if (usesOutputEffects())
        outputEffects_.use(!host_ && outputEffectSettings().reverbLevel > 0.f);
}

LiveWDFPluginProcessor::~LiveWDFPluginProcessor() {
    if (hosted_ && !host_ && !quickRig_)
        --instances_->count;
    stopTimer();
    removed_ = true;
    liteFollow_.reset();
    cancelPendingUpdate();
    const auto cancelTunes = [this] {
        // The chain's workers finish their tunes before they stop, so a quit waits for none.
        const std::lock_guard lock(unitTunes_->mutex);
        for (const auto& [key, cancel] : unitTunes_->running)
            *cancel = true;
    };
    cancelTunes();
    if (loading_.valid())
        loading_.wait();
    if (standby_)
        standby_->cancelled = true;
    cancelTunes(); // the load may have started one
    knobFollow_.reset(); // after the last load, which can set it
    delete pendingSettledTransfer_.exchange(nullptr);
    delete retiredSettledTransfer_.exchange(nullptr);
    if (auto* standalone = juce::StandalonePluginHolder::getInstance())
        standalone->deviceManager.removeMidiInputDeviceCallback({}, &liveMidi);
}

bool LiveWDFPluginProcessor::isBusesLayoutSupported(const BusesLayout& layouts) const {
    const auto& mainIn = layouts.getMainInputChannelSet();
    const auto& mainOut = layouts.getMainOutputChannelSet();

    if (mainOut != juce::AudioChannelSet::mono() && mainOut != juce::AudioChannelSet::stereo())
        return false;

    if (mainIn != mainOut && !mainIn.isDisabled())
        return false;

    const auto sidechain = layouts.inputBuses.size() > 1 ? layouts.getChannelSet(true, 1) : juce::AudioChannelSet::disabled();
    return sidechain.isDisabled() || sidechain == juce::AudioChannelSet::mono() || sidechain == juce::AudioChannelSet::stereo();
}

// JUCE's standalone player holds the audio callback's lock through prepareToPlay, so the audio thread would wait for every
// engine to build; it plays silence until the timer prepares, then fades in.
void LiveWDFPluginProcessor::prepareToPlay(double sampleRate, int samplesPerBlock) {
    playedSincePrepare_.store(false, std::memory_order_relaxed);
    silentTicks_ = reopens_ = 0;
    if (wrapperType == wrapperType_Standalone && !host_ && !quickRig_ && !isNonRealtime()
        && juce::MessageManager::existsAndIsCurrentThread()) {
        preparing_.store(true, std::memory_order_release);
        pendingPrepare_.emplace(sampleRate, samplesPerBlock);
        return;
    }
    // Without the stored speeds a host that never opens the editor would plan at the reference machine's.
    if (hosted_ && !host_ && Calibration::threads() == 0)
        Calibration::load();
    prepare(sampleRate, samplesPerBlock);
}

void LiveWDFPluginProcessor::prepare(double sampleRate, int samplesPerBlock) {
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    auto engineLock = std::unique_lock(engineMutex_);
    sampleRate_ = sampleRate;
    samplesPerBlock_ = samplesPerBlock;
    cutMidi_.ensureSize(4096);
    chainChanged_ = true;
    if (!host_ && !noHelpers())
        keepAwake_.prepare();
    for (auto& tap : taps_)
        tap.assign(chain::rig && !host_ ? static_cast<size_t>(std::max(samplesPerBlock, 8192)) : 0, 0.f);
    leslie_.prepare(sampleRate);
    noiseGate_.prepare(sampleRate);
    if (nam_ && nam_->hostRate() != sampleRate) {
        auto status = NamStatus::missing;
        nam_ = keptNam(namName_, namHash_, sampleRate, status);
        namStatus_.store(status, std::memory_order_relaxed);
        processingLatencySamples_.store(nam_ ? nam_->latency() : 0, std::memory_order_relaxed);
    }
    syncSlotSettings();
    for (auto& slot : slots_)
        if (slot)
            slot->prepareToPlay(sampleRate, samplesPerBlock);

    // Hosts prepare several times while they probe bus layouts. Engines no block has played are still as built; the
    // latency of an oversampled one needs a build after the oversamplers' first preparation.
    const bool asBuilt = builtRate_ == sampleRate && !playedSinceBuild_ && !copy_ && (!eqLight_ || eqDerived_) && dsp_.load(std::memory_order_relaxed) == Dsp::none
        && (oversamplersPrepared_ || currentOversamplingFactor_ == 1);
    oversampler2x_->initProcessing(static_cast<size_t>(samplesPerBlock));
    oversampler4x_->initProcessing(static_cast<size_t>(samplesPerBlock));
    oversampler8x_->initProcessing(static_cast<size_t>(samplesPerBlock));
    oversamplersPrepared_ = true;

    oversampler2x_->reset();
    oversampler4x_->reset();
    oversampler8x_->reset();
    halfBandOversamplerL_.reset();
    halfBandOversamplerR_.reset();
    if (lightLeft_) {
        lightLeft_->reset();
        lightRight_->reset();
        preampLeft_->reset();
        preampRight_->reset();
    }
    const juce::dsp::ProcessSpec spec{sampleRate, static_cast<juce::uint32>(samplesPerBlock), 2};
    halfBandPadding_.prepare(spec);
    liteDelay_.prepare(spec);
    // Bypass waits as long as the whole rig, at worst the amp and every slot playing an 8 kHz capture through its resampler.
    dryDelay_.setMaximumDelayInSamples(static_cast<int>(slots_.size() + 1) * (32 + static_cast<int>(16. * sampleRate / 8000.)));
    dryDelay_.prepare(spec);
    dryDelaySamples_ = 0;
    ++snapshotLoads_;
    engineLock.unlock();

    // Scratch for the dry/wet copy. Pre-size larger than the announced host
    // block so an oversized callback never has to allocate on the audio thread.
    dryBuffer_.setSize(2, std::max(samplesPerBlock, 4096), false, false, true);
    sideIn_.setSize(2, dryBuffer_.getNumSamples(), false, false, true);
    swapBuffer_.setSize(2, dryBuffer_.getNumSamples(), false, false, true);
    if (!host_) {
        chainBlock_.storage.setSize(static_cast<int>(chainBlock_.plane.size()), dryBuffer_.getNumSamples(), false, false, true);
        std::copy_n(chainBlock_.storage.getArrayOfWritePointers(), chainBlock_.plane.size(), chainBlock_.plane.begin());
    }
    outputEffects_.reverbThread = !noHelpers();
    buildOutputEffects();
    outputEffects_.prepare({sampleRate, static_cast<juce::uint32>(std::max(1, samplesPerBlock)),
                            static_cast<juce::uint32>(std::max(1, getMainBusNumOutputChannels()))},
                           reverbSize_->load(std::memory_order_relaxed) * 0.01f);

    // Rebuild engines with current sample rate and oversampling factor. This is
    // not a new document, so keep the user's pot positions. With no circuit
    // loaded yet there is nothing to rebuild.
    //
    // It is also still the same *file*: `loadCircuitDocument` clears the reload
    // path because a document can come from anywhere, so put it back. A host
    // changing the device rate or block size must not kill the Reload button.
    const juce::File circuitFile = currentFile_;
    if (!currentDoc_.components.empty() && !asBuilt) {
        loadCircuitDocument(currentDoc_, false);
    }
    currentFile_ = circuitFile;
    // No audio runs here, so a switch that has not loaded its rig yet finishes at once.
    if (const auto swap = swap_.exchange(Swap::idle); swap == Swap::toStandIn || swap == Swap::committing)
        commitStandIn();
    commitTicks_ = 0;
    updateReportedLatency();
}

void LiveWDFPluginProcessor::releaseResources() {
    const auto lock = std::unique_lock(engineMutex_);
    for (auto& slot : slots_)
        if (slot)
            slot->releaseResources();
    outputEffects_.release();
    oversampler2x_->reset();
    oversampler4x_->reset();
    oversampler8x_->reset();
    halfBandOversamplerL_.reset();
    halfBandOversamplerR_.reset();
    if (lightLeft_) {
        lightLeft_->reset();
        lightRight_->reset();
        preampLeft_->reset();
        preampRight_->reset();
    }
    halfBandPadding_.reset();
    dryDelay_.reset();
}

double LiveWDFPluginProcessor::getTailLengthSeconds() const {
    double seconds = outputEffects_.tailSeconds(outputEffectSettings());
    for (const auto& slot : slots_)
        seconds += slot ? slot->getTailLengthSeconds() : 0.0;
    return seconds;
}

bool LiveWDFPluginProcessor::loadOutputImpulse(bool reverb, const juce::File& file) {
    finishSwap();
    const std::lock_guard lock(loadMutex_);
    if (!outputEffects_.loadImpulse(reverb, file))
        return false;
    if (!reverb)
        cabinetFollowsSuggestion_ = false;
    return true;
}

bool LiveWDFPluginProcessor::selectFactoryOutputImpulse(bool reverb, juce::StringRef id) {
    finishSwap();
    const std::lock_guard lock(loadMutex_);
    if (!outputEffects_.selectFactoryImpulse(reverb, id))
        return false;
    if (!reverb)
        cabinetFollowsSuggestion_ = false;
    return true;
}

void LiveWDFPluginProcessor::resetOutputImpulse(bool reverb) {
    finishSwap();
    const std::lock_guard lock(loadMutex_);
    outputEffects_.resetImpulse(reverb);
    if (!reverb)
        cabinetFollowsSuggestion_ = false;
}

void LiveWDFPluginProcessor::applyCabinetShape() {
    const float on = cabinetAdjustOn_->load(std::memory_order_relaxed) > 0.5f ? 0.01f : 0.0f;
    outputEffects_.applyCabinetShape(cabinetTightness_->load(std::memory_order_relaxed) * on,
                                     cabinetTransparency_->load(std::memory_order_relaxed) * on);
}

bool LiveWDFPluginProcessor::selectSuggestedCabinet() {
    finishSwap();
    const std::lock_guard lock(loadMutex_);
    const auto id = OutputEffects::suggestedCabinet(currentDoc_.name);
    if (id.isEmpty() || (id != outputEffects_.impulseId(false) && !outputEffects_.selectFactoryImpulse(false, id)))
        return false;
    cabinetFollowsSuggestion_ = true;
    return true;
}

bool LiveWDFPluginProcessor::cabinetFollowsSuggestion() const {
    const std::lock_guard lock(loadMutex_);
    return cabinetFollowsSuggestion_;
}

juce::String LiveWDFPluginProcessor::suggestedCabinetId() const {
    const std::lock_guard lock(loadMutex_);
    return OutputEffects::suggestedCabinet(currentDoc_.name);
}

juce::dsp::Oversampling<float>* LiveWDFPluginProcessor::activePolyphaseOversampler() const noexcept {
    if (!useHalfBand_) {
        switch (currentOversamplingFactor_) {
            case 2: return oversampler2x_.get();
            case 4: return oversampler4x_.get();
            case 8: return oversampler8x_.get();
            default: break;
        }
    }
    return nullptr;
}

void LiveWDFPluginProcessor::updateReportedLatency() {
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    const bool report = *parameters_.reportLatency > 0.5f;
    int latency = processingLatencySamples_.load(std::memory_order_relaxed);
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (slots_[static_cast<size_t>(i)] && slots_[static_cast<size_t>(i)]->hasCircuit() && slotPlaying(i))
            latency += slots_[static_cast<size_t>(i)]->processingLatencySamples_.load(std::memory_order_relaxed);
    setLatencySamples(report ? latency : 0);
}

void LiveWDFPluginProcessor::setNonRealtime(bool nonRealtime) noexcept {
    // The VST3 wrapper calls this every block.
    if (nonRealtime == isNonRealtime())
        return;
    AudioProcessor::setNonRealtime(nonRealtime);
    liteReplan_.store(true, std::memory_order_relaxed);
    // An export drops the Lite beside a switch still under way.
    if (int state = sideState_.load(std::memory_order_relaxed); nonRealtime && state != 0 && state != 3)
        sideState_.compare_exchange_strong(state, 9, std::memory_order_relaxed);
    for (auto& slot : slots_)
        if (slot)
            slot->setNonRealtime(nonRealtime);
    for (auto& rig : quickRigs_)
        if (rig.processor)
            rig.processor->setNonRealtime(nonRealtime);
}

// Every slot plays at the chain's solve quality, oversampling and Full or Light.
void LiveWDFPluginProcessor::syncSlotSettings() {
    for (auto& slot : slots_)
        for (size_t i = 0; slot && i < chainSettings_.size(); ++i)
            if (const float value = chainSettings_[i]->getValue(); slot->chainSettings_[i]->getValue() != value)
                slot->chainSettings_[i]->setValueNotifyingHost(value);
}

bool LiveWDFPluginProcessor::slotPlaying(int index) const noexcept {
    if (index == chain::ampSlot)
        return hasCircuit() && parameters_.circuitBypass->load(std::memory_order_relaxed) < 0.5f;
    const auto& slot = slots_[static_cast<size_t>(index)];
    return loadedSlots_.load(std::memory_order_acquire) >> index & 1u && slot->hasCircuit() && slot->slotBypass_->load(std::memory_order_relaxed) < 0.5f;
}

bool LiveWDFPluginProcessor::unitPlaying(int unit) const noexcept {
    if (unit < chain::cabUnit)
        return slotPlaying(unit);
    const auto settings = outputEffectSettings();
    return unit == chain::cabUnit ? settings.cabinet : unit == chain::reverbUnit && settings.reverbLevel > 0.0f;
}

// Without `playing`, a loaded circuit counts even while bypassed, so a bypass toggle never rebuilds the amp. A cable at
// the amp's loop or power jacks needs its cut as much as a device in its loop does.
// A cable into Power Amp In plays the power section at the Power amp position's own level, not the split amp's.
bool LiveWDFPluginProcessor::powerAmpIn() const noexcept {
    return chain::rig && !host_ && (slots_[chain::ampSlot]->feeds_.load(std::memory_order_relaxed) & powerAmpInFeed);
}

bool LiveWDFPluginProcessor::loopHas(const chain::Order& order, bool playing) const noexcept {
    if (!chain::rig || host_)
        return false;
    if (slots_[chain::ampSlot]->feeds_.load(std::memory_order_relaxed) != 0)
        return true;
    return std::any_of(std::ranges::find(order, chain::ampSlot) + 1, std::ranges::find(order, chain::loopEnd), [&](int unit) {
        return playing ? unitPlaying(unit) : unit >= chain::cabUnit || slots_[static_cast<size_t>(unit)]->hasCircuit();
    });
}

LiveWDFPluginProcessor::Split LiveWDFPluginProcessor::requestedSplit(const chain::Order& order, bool both, bool planFull) const {
    if (loopHas(order, false))
        return Split::loop;
    return both && chain::rig && !host_ && sectionsApart::on.load(std::memory_order_relaxed)
        && compiledPreviewRequested() && preampLiteChoice() != 2 && (planFull || !liteRequested(liteSwitches[1])) ? Split::apart : Split::none;
}

// The table is measured at 1x: Full costs its oversampling factor, and so does a Lite that plays inside the engine.
void LiveWDFPluginProcessor::setCost(std::string_view name, int factor, bool liteInEngine) noexcept {
    costUs_.store(chain::worstUs(slotIndex_, name) * factor, std::memory_order_relaxed);
    liteUs_.store(chain::liteUs(slotIndex_, name) * (liteInEngine ? factor : 1), std::memory_order_relaxed);
    storeLitePlaying();
    learnedUs_.store(0, std::memory_order_relaxed);
    powerUs_.store(chain::powerUs(name), std::memory_order_relaxed);
    option_ = chain::option(name);
    (host_ != nullptr ? host_ : this)->chainChanged_ = true;
}

// An amp costs its Lite only with both sections on Lite.
void LiveWDFPluginProcessor::storeLitePlaying() {
    costLite_.store(litePlaying(), std::memory_order_relaxed);
    const bool amp = liteSwitch_ == liteSwitches[1] && !voiceLoaded_;
    playingLite_.store(!amp ? int(litePlaying()) : int(powerAmpProfileActive_) | (preampLight_ || wholeLite_ ? 2 : 0), std::memory_order_relaxed);
}

bool LiveWDFPluginProcessor::litePlaying() const {
    return (preampLight_ && (powerAmpProfileActive_ || ampSection_ != AmpSection::both)) || wholeLite_ || dynamicsWhole_ || dynamicsControl_ >= 0
        || (eqLight_ && eqDerived_) || ((lfoEngine_ || voiceLoaded_) && playsLite());
}

// Bit 0: Full is heard, bit 1: a Lite, both on an amp with a section on each; 0 without a circuit. During a switch the
// path beside the main one is heard, as fadeSide mixes it.
int LiveWDFPluginProcessor::heardPaths() const {
    if (!hasCircuit() || dsp_.load(std::memory_order_relaxed) != Dsp::none)
        return 0;
    const int side = sideState_.load(std::memory_order_relaxed);
    const bool beside = side == 1 || (side >= 5 && side <= 7);
    if (beside && copy_)
        return copy_->heardPaths();
    return beside || litePlaying() || liteOnly() || (voices_ && voices_->lite()) ? 2 : playingLite() != 0 ? 3 : 1;
}

void LiveWDFPluginProcessor::showPlayingLite() {
    int all = 0;
    const auto show = [&](int unit, int paths) {
        auto& readout = *playingLiteReadouts_[static_cast<size_t>(unit)];
        if (const int value = std::max(paths - 1, 0); readout.getIndex() != value)
            readout.setValueNotifyingHost(readout.convertTo0to1(static_cast<float>(value)));
    };
    for (int unit = 0; unit < chain::cabUnit; ++unit)
        if (unit == chain::ampSlot || chain::rig) {
            const int paths = slot(unit).heardPaths();
            all |= paths;
            if (unit != chain::ampSlot)
                show(unit, paths);
        }
    show(chain::ampSlot, all);
}

// Calibration counts the threads that keep full speed side by side; the audio thread is one of them.
int LiveWDFPluginProcessor::helperThreads() noexcept {
    return noHelpers() ? 0 : Calibration::threads() > 0 ? Calibration::threads() - 1 : std::max(0, static_cast<int>(std::thread::hardware_concurrency()) - 2);
}

// A host that plays each instance on a thread of its own starts it with LIVEWDF_NO_HELPERS=1: every block then plays on
// the calling thread.
bool LiveWDFPluginProcessor::noHelpers() noexcept {
    static const bool off = juce::SystemStats::getEnvironmentVariable("LIVEWDF_NO_HELPERS", {}) == "1";
    return off;
}

// Measuring mutes the audio, and a host may build an editor only to see whether there is one.
void LiveWDFPluginProcessor::startCalibration(bool editorShown) const {
    noHelpers() || (hosted_ && !editorShown) ? void(Calibration::load()) : Calibration::start();
}

// With a loop the amp's power section is a stage of its own before the cab.
std::vector<LiveWDFPluginProcessor::Thread> LiveWDFPluginProcessor::chainThreads(int slot, const juce::String* name, bool full, std::optional<chain::Order> order,
                                                                                 unsigned lite, unsigned twice, bool tableOnly) {
    if (!order)
        order = chainOrder();
    const bool split = requestedSplit(*order, ampSection_ == AmpSection::both, full) != Split::none;
    std::vector<std::pair<int, double>> units;
    unsigned alone = 0;
    for (const int unit : *order) {
        alone |= !tableOnly && unit < chain::cabUnit && slotPlaying(unit) && this->slot(unit).alone() ? 1u << unit : 0u;
        const bool candidate = name != nullptr && unit == slot;
        const int power = !full ? 0 : candidate && slot == chain::ampSlot ? chain::powerUs(name->toStdString()) : ampSection_ == AmpSection::both ? powerUs_.load() : 0;
        if (unit == chain::loopEnd && split && power > 0)
            units.emplace_back(unit, power);
        else if (unit < chain::cabUnit && (candidate || (unit != slot && slotPlaying(unit))))
            units.emplace_back(unit, (candidate ? chain::worstUs(slot, name->toStdString()) : tableOnly ? this->slot(unit).costUs_.load() : this->slot(unit).costUs())
                + (unit == chain::ampSlot && !split ? power : 0));
    }
    std::vector<Thread> threads;
    for (const auto& group : chain::group(units, static_cast<size_t>(helperThreads()), blockMicros() * chain::helperShare / Calibration::factor(), alone)) {
        auto& thread = threads.emplace_back();
        thread.us = group.us;
        for (const int unit : group.units) {
            const bool candidate = name != nullptr && unit == slot;
            const int kind = unit == chain::loopEnd ? chain::ampSlot : candidate ? chain::kindOf(slot, name->toStdString()) : this->slot(unit).kind();
            const bool nam = unit != chain::loopEnd && (candidate ? *name == juce::String(std::string(chain::namCapture)) : this->slot(unit).playsNamCapture());
            thread.title << (thread.title.isEmpty() ? "" : "+") << (nam ? "NAM" : chain::circuitSlots[static_cast<size_t>(kind)].title);
            if (candidate)
                thread.candidate = true, thread.candidateUs = std::ranges::find(units, unit, &std::pair<int, double>::first)->second;
            // Playback groups the threads on Full costs whatever plays, so a unit on its Lite only lightens its thread.
            if (const int liteUs = unit < chain::cabUnit && lite >> unit & 1u ? this->slot(unit).liteUs_.load(std::memory_order_relaxed) : 0; liteUs > 0)
                thread.us += liteUs - std::ranges::find(units, unit, &std::pair<int, double>::first)->second;
            if (twice >> unit & 1u)
                thread.us += std::ranges::find(units, unit, &std::pair<int, double>::first)->second;
        }
    }
    // Each thread at the speed of the core it plays on: a helper's core by its rank, the audio thread's own.
    const std::span<const Thread> helpers(threads.data(), threads.empty() ? 0 : threads.size() - 1);
    for (size_t i = 0; i < threads.size(); ++i)
        threads[i].factor = i < helpers.size() ? Calibration::factor(Calibration::helperCpu(chain::rank(helpers, i)))
            : Calibration::audioCpu() >= 0 ? Calibration::factor(Calibration::audioCpu()) : Calibration::factor();
    for (size_t i = 0; i < threads.size(); ++i)
        threads[i].budgetUs = blockMicros() * (i < helpers.size() ? chain::helperShare : chain::audioShare);
    return threads;
}

juce::String LiveWDFPluginProcessor::overloaded(const std::vector<Thread>& threads) const {
    const bool anyCandidate = std::ranges::any_of(threads, &Thread::candidate);
    for (size_t i = 0; i < threads.size(); ++i)
        if ((!anyCandidate || threads[i].candidate) && threads[i].load(threads[i].us) > 1.f)
            return threads[i].title;
    return {};
}

void LiveWDFPluginProcessor::forcePhoneSettings() {
    if (!phoneSettings)
        return;
    static constexpr std::pair<const char*, float> forced[] = {{"chain_input", 0.0f}, {"stereo", 0.0f}, {"oversampling", 0.0f},
                                                               {"solve_quality", 1.0f}};
    for (const auto& [id, value] : forced)
        if (auto* parameter = apvts_.getParameter(id); parameter->getValue() != value)
            parameter->setValueNotifyingHost(value);
}

// The block choices are the Preview configuration: Lite plays the Lite in Preview, which the phone always plays, and Auto
// too unless planAutoFull gave the block Full; Accurate plays every block Full. An offline render plays Auto Full too, as
// no block of it is late, and an accurate one plays every block Full.
bool LiveWDFPluginProcessor::liteRequested(const char* liteSwitch) const {
    const bool preamp = std::string_view(liteSwitch) == liteSwitches[0];
    const bool own = preamp || std::string_view(liteSwitch) == liteSwitch_;
    const auto choice = own ? blockLite(preamp) : std::lround(apvts_.getRawParameterValue(liteSwitch)->load(std::memory_order_relaxed));
    const auto& block = host_ && slotIndex_ == chain::ampSlot ? *host_ : *this;
    const bool autoFull = own && (block.autoFull_.load(std::memory_order_relaxed) >> int(preamp) & 1);
    return choice >= 1 + int(autoFull || isNonRealtime()) && liteAllowed();
}

// A split amp's power section plays as its amp's block.
long LiveWDFPluginProcessor::blockLite(bool preamp) const {
    if (host_ && slotIndex_ == chain::ampSlot)
        return host_->blockLite(preamp);
    const auto own = std::lround((preamp ? parameters_.liteBlockPreamp : parameters_.liteBlock)->load(std::memory_order_relaxed));
    const auto kind = preamp ? 0 : std::ranges::find(liteSwitches, liteSwitch_) - std::begin(liteSwitches);
    return own > 0 ? own - 1 : std::lround(liteSwitchValues_[static_cast<size_t>(kind)]->load(std::memory_order_relaxed));
}

// What has a Lite at the switches as they sit: 1 the device or power amp, 2 an amp's preamp row, 4 that preamp. An amp,
// preamp or drive section switched off its fitted throws plays Full whatever the block's choice. True when a section now picks
// another Lite, or none, than at the last call: the loaded ones were fitted at other throws.
bool LiveWDFPluginProcessor::storeLiteFitted(const wdf::LiveWDFDocument& doc, std::vector<wdf::ProfileSection> sections) {
    std::erase_if(sections, [](const wdf::ProfileSection& found) { return found.detected; });
    const auto fitted = [&](const wdf::ProfileSection& section) {
        return (section.fingerprint.empty() || section.fingerprint == doc.sectionFingerprint(section))
            && (section.type == "eq" || section.type == "dynamics" || section.type == "modulation" || doc.sectionSwitchedAsFitted(section));
    };
    const auto preamp = std::ranges::find(sections, "preamp", &wdf::ProfileSection::type);
    const bool amp = liteSwitch_ == liteSwitches[1] && preamp != sections.end();
    const auto* playing = playingSection(doc, sections);
    const int lites = (playing != nullptr && fitted(*playing) ? 1 : 0) | (amp ? 2 | (fitted(*preamp) ? 4 : 0) : 0);
    // The live run reads this to tell a restored device kept its Lites.
    liteFitted_.store(lites);
    if (!(host_ ? host_ : this)->ownAffineWorker_) // a pool render loads its circuit without Lites
        juce::Logger::writeToLog(juce::String("Lites of ") + doc.name + ": " + (lites & 1 ? "fitted" : "none")
                                 + (lites & 2 ? lites & 4 ? ", preamp fitted" : ", preamp none" : ""));
    std::string pick;
    for (const auto& section : sections)
        pick += section.modelFile + section.modelInline + (fitted(section) ? '1' : '0');
    if (const double gain = doc.liteGain(); gain != 1.)
        pick += std::to_string(gain);
    if (pick == litePick_)
        return false;
    liteError_ = statedLiteError(modelJson(playing));
    preampLiteError_ = statedLiteError(modelJson(amp ? &*preamp : nullptr));
    litePick_ = pick;
    return true;
}

void LiveWDFPluginProcessor::setBlockLite(bool preamp, int choice) {
    auto& parameter = *apvts_.getParameter(preamp ? "lite_block_preamp" : "lite_block");
    parameter.setValueNotifyingHost(parameter.convertTo0to1(static_cast<float>(choice + 1)));
    if (auto* quality = host_ && !preamp ? host_->apvts_.getParameter(slotPrefix_ + "quality") : nullptr)
        quality->sendValueChangedMessageToListeners(quality->getValue());
}

// 2 when the player chose the preamp Lite: it then plays before an exact power amp too, where Auto keeps it Full.
int LiveWDFPluginProcessor::preampLiteChoice() const {
    const bool chosen = blockLite(true) == 2 && liteAllowed();
    return liteSwitch_ != liteSwitches[1] ? 0 : chosen ? 2 : liteRequested(liteSwitches[0]);
}

// A thread that stays over its share for half a second with more than one circuit gives its heaviest a thread of its
// own while one is free. Nothing merges back during play, so it cannot flap.
void LiveWDFPluginProcessor::splitOverloadedThread() {
    const int active = cpu_.active.load(std::memory_order_relaxed);
    unsigned helpers = 0, playing = 0, over = 0;
    for (int i = 1; i < active; ++i)
        if (const auto& thread = cpu_.thread[static_cast<size_t>(i)]; thread.budget.load(std::memory_order_relaxed) > 0.f)
            helpers |= thread.units.load(std::memory_order_relaxed);
    for (int unit = 0; unit < chain::cabUnit; ++unit)
        playing |= slotPlaying(unit) ? 1u << unit : 0u;
    cpu_.thread[0].units.store(playing & ~helpers, std::memory_order_relaxed);
    for (int i = 0; i < active && over == 0; ++i) {
        const auto& thread = cpu_.thread[static_cast<size_t>(i)];
        // The amp's right engine publishes no budget and plays one circuit.
        const unsigned units = i == 0 ? playing & ~helpers : thread.budget.load(std::memory_order_relaxed) > 0.f ? thread.units.load(std::memory_order_relaxed) : 0u;
        float load = 0.f;
        for (int unit = 0; unit < chain::cabUnit; ++unit)
            load += units >> unit & 1u ? slot(unit).liveLoad_.load(std::memory_order_relaxed) : 0.f;
        if (std::popcount(units) > 1 && load > (i == 0 ? chain::audioShare : chain::helperShare))
            over = units;
    }
    overTicks_ = over != 0 && over == overUnits_ ? overTicks_ + 1 : static_cast<int>(over != 0);
    overUnits_ = over;
    if (overTicks_ < 5 || chainThreads(-1, nullptr, true).size() > static_cast<size_t>(helperThreads()))
        return;
    overTicks_ = 0;
    int heaviest = -1;
    for (int unit = 0; unit < chain::cabUnit; ++unit)
        if (over >> unit & 1u && !slot(unit).alone()
            && (heaviest < 0 || slot(unit).recentPeak_.load(std::memory_order_relaxed) > slot(heaviest).recentPeak_.load(std::memory_order_relaxed)))
            heaviest = unit;
    if (heaviest < 0)
        return;
    auto& circuit = slot(heaviest);
    const auto measuredUs = static_cast<int>(std::lround(circuit.recentPeak_.load(std::memory_order_relaxed) * blockMicros() / Calibration::factor()));
    circuit.learnedUs_.store(std::max({1, measuredUs, circuit.costUs_.load(std::memory_order_relaxed)}), std::memory_order_relaxed);
}

// Auto blocks play Full in Preview while the chain plan, the other Auto blocks on their Lite, keeps every thread in its
// share at 1.15 times the table's cost, and stay Full while it does at 1. Only the cost table and the machine's
// calibration count, never what a block measured, so what plays changes only with the rig. Full goes worst Lite first:
// by kind from the shipped fits' (preamp, drive, power amp, modulation, dynamics, EQ), then chain order, as not every Lite
// states its error; those that do share out their places by it. One block per two seconds, as each warms up beside its Lite. Times in 10 Hz timer ticks. In a host it takes
// the stored core speeds and no other instance.
void LiveWDFPluginProcessor::planAutoFull() {
    ++autoTick_;
    std::array<int, chain::cabUnit> bits{};
    const bool preview = compiledPreviewRequested();
    const auto order = chainOrder();
    struct Block { int unit, bit, rank; long at; float error; };
    std::vector<Block> blocks;
    for (int unit = 0; unit < chain::cabUnit; ++unit) {
        auto& circuit = slot(unit);
        const auto onAuto = [&](bool preamp) {
            return preview && circuit.hasCircuit() && !circuit.liteOnlySheet_ && circuit.liteFitted() & (preamp ? 4 : 1) && circuit.blockLite(preamp) == 1 && (!preamp || circuit.liteFitted() & 2);
        };
        // An amp with both sections on Auto switches them together, between its Lites and Full, which its switch runs side by side.
        const bool together = onAuto(false) && onAuto(true);
        for (const int bit : {1, 2})
            if (const bool preamp = bit == 2; onAuto(preamp) && !(together && preamp)) {
                static constexpr std::array rank{0, 2, 5, 4, 1, 3};
                const auto kind = preamp || together ? 0 : std::ranges::find(liteSwitches, circuit.liteSwitch_) - std::begin(liteSwitches);
                const float error = circuit.liteError(preamp), other = together ? circuit.liteError(true) : error;
                blocks.push_back({unit, together ? 3 : bit, rank[static_cast<size_t>(kind)], static_cast<long>(std::ranges::find(order, unit) - order.begin()),
                                  std::min(error, other) < 0.f ? -1.f : std::max(error, other)});
                bits[static_cast<size_t>(unit)] |= circuit.autoFull_.load(std::memory_order_relaxed) & blocks.back().bit;
            }
    }
    std::ranges::sort(blocks, {}, [](const Block& b) { return std::pair(b.rank, b.at); });
    // Comparing by error only where both state one would be no order at all: an unknown between two could close a circle.
    std::vector<Block> stated;
    std::ranges::copy_if(blocks, std::back_inserter(stated), [](const Block& b) { return b.error >= 0.f; });
    std::ranges::stable_sort(stated, std::ranges::greater{}, &Block::error);
    for (auto next = stated.begin(); auto& block : blocks)
        if (block.error >= 0.f)
            block = *next++;
    const auto fits = [&](double scale, unsigned twice) {
        unsigned lite = 0;
        bool power = true;
        for (int unit = 0; unit < chain::cabUnit; ++unit) {
            const auto& circuit = slot(unit);
            const auto onLite = [&](bool preamp) {
                return circuit.liteFitted() & (preamp ? 4 : 1) && circuit.blockLite(preamp) >= 1 + (bits[static_cast<size_t>(unit)] >> int(preamp) & 1);
            };
            power = unit == chain::ampSlot ? !onLite(false) : power;
            lite |= onLite(false) && (!(circuit.liteFitted() & 2) || onLite(true)) ? 1u << unit : 0u;
        }
        // The table times one channel; stereo plays each circuit twice, wherever its right side runs.
        auto threads = chainThreads(-1, nullptr, power, order, lite, twice, true);
        for (auto& thread : threads)
            thread.us *= scale * (*parameters_.stereo > 0.5f ? 2. : 1.);
        return aloneInHost() && (!hosted_ || Calibration::threads() > 0) && overloaded(threads).isEmpty();
    };
    // A slot taking Full warms its reloaded self up under its Full copy, so the take needs room for it twice.
    const auto tryFull = [&](const Block& block, double scale, bool take = false) {
        auto& bit = bits[static_cast<size_t>(block.unit)];
        bit |= block.bit;
        bit &= fits(scale, take && block.unit != chain::ampSlot ? 1u << block.unit : 0u) ? ~0 : ~block.bit;
        return (bit & block.bit) != 0;
    };
    // What still plays Full keeps it in the same order, each only while it fits beside those before it.
    for (const auto held = std::exchange(bits, {}); const auto& block : blocks)
        if (held[static_cast<size_t>(block.unit)] & block.bit)
            tryFull(block, 1.);
    for (const auto& block : blocks)
        if (autoTick_ >= autoSettled_ && !(bits[static_cast<size_t>(block.unit)] & block.bit) && slotPlaying(block.unit)
            && slot(block.unit).sideState_.load(std::memory_order_relaxed) == 0 && tryFull(block, 1.15, true))
            autoSettled_ = autoTick_ + 20;
    for (int unit = 0; unit < chain::cabUnit; ++unit)
        if (auto& circuit = slot(unit); circuit.autoFull_.exchange(bits[static_cast<size_t>(unit)], std::memory_order_relaxed) != bits[static_cast<size_t>(unit)])
            circuit.applyPendingCircuitOptions();
}

void LiveWDFPluginProcessor::arrangeChain() noexcept {
    // A cab, reverb or echo moved to the other side of the amp starts empty: what it holds is at the other side's level.
    const auto order = chainOrder();
    const auto crossed = [&](int unit) {
        const auto before = [&](const chain::Order& o) { return std::ranges::find(o, unit) < std::ranges::find(o, chain::ampSlot); };
        return order != order_ && before(order) != before(order_);
    };
    if (crossed(chain::cabUnit))
        outputEffects_.clear(OutputEffects::cabinetPart);
    if (crossed(chain::reverbUnit))
        outputEffects_.clear(OutputEffects::reverbPart);
    if (slots_[chain::delaySlot] && crossed(chain::delaySlot))
        slot(chain::delaySlot).outputEffects_.clear(OutputEffects::echoPart);
    order_ = order;
    std::array<int, chain::unitCount> at{};
    for (int i = 0; i < chain::unitCount; ++i)
        at[static_cast<size_t>(order_[static_cast<size_t>(i)])] = i;
    ampAt_ = at[chain::ampSlot];
    loopEndAt_ = at[chain::loopEnd];
    outputEffects_.takePending();
    // Only the first playing circuit takes the input from outside and only the last one sends to outside; between
    // them every circuit hands its output volts straight to the next. The loop plays inside the amp, so neither end.
    // Line-level devices from the input on meet at their own references, so each reads as it does alone; from the first
    // pedal or guitar amp on, volts pass.
    int first = -1, last = -1;
    bool lineRun = true;
    LiveWDFPluginProcessor* line = nullptr;
    trimBeforeAmp_ = false;
    for (int i = 0; i < chain::unitCount; ++i) {
        const int unit = order_[static_cast<size_t>(i)];
        if (!(blockSlots_.load(std::memory_order_relaxed) >> unit & 1u) || !unitPlaying(unit))
            continue;
        trimBeforeAmp_ |= i < ampAt_;
        // A DSP device plays the volts it is handed, so it neither takes the input nor sends to outside.
        if (unit >= chain::cabUnit)
            continue;
        auto& circuit = slot(unit);
        if (circuit.dsp_.load(std::memory_order_relaxed) != Dsp::none) {
            lineRun = lineRun && unit != chain::ampSlot;
            continue;
        }
        lineRun = lineRun && circuit.lineLevel_.load(std::memory_order_relaxed);
        circuit.lineIn_ = lineRun && line;
        circuit.lineOut_ = circuit.lineIn_ && i > ampAt_ && unitPlaying(chain::ampSlot);
        if (circuit.lineIn_)
            line->lineOut_ = true;
        line = &circuit;
        if (lineRun || !(i > ampAt_ && i < loopEndAt_)) {
            first = first < 0 ? i : first;
            last = i;
        }
    }
    gainAt_ = last > loopEndAt_ ? last : -1;
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (blockSlots_.load(std::memory_order_relaxed) >> i & 1u) {
            auto& unit = slot(i);
            unit.firstInChain_ = at[static_cast<size_t>(i)] == first;
            unit.lastInChain_ = at[static_cast<size_t>(i)] == last;
            // After the amp's level-matched output a circuit plays at pedal level, -18 dBFS = -10 dBV, and hands back the
            // same scale, so a unity pedal changes nothing.
            unit.afterAmp_ = i != chain::ampSlot && !unit.lineIn_ && unitPlaying(chain::ampSlot) && at[static_cast<size_t>(i)] > ampAt_;
            unit.afterAmpVolts_ = pedalVoltsPerFullScale;
        }
    // A capture hears the volts the circuit in front of it sends, or the input's when none plays in front.
    double volts = 0.;
    for (const int unit : order_)
        if (unit < chain::cabUnit && unitPlaying(unit)) {
            auto& circuit = slot(unit);
            if (const auto dsp = circuit.dsp_.load(std::memory_order_relaxed); dsp == Dsp::none)
                volts = circuit.emittedVolts_.load(std::memory_order_relaxed);
            else if (dsp == Dsp::nam)
                circuit.namVolts_ = circuit.afterAmp_ ? circuit.afterAmpVolts_
                    : volts > 0. ? volts : circuit.inputVoltsPerFullScale_.load(std::memory_order_relaxed);
        }
}

// Order places [from, to) without the amp; the master gain follows the last playing circuit after the amp.
// A slot reads its cables and writes its own tap at its place in the block: the pipeline hands every chunk forward,
// so a source before it has written that chunk, whichever thread played it.
void LiveWDFPluginProcessor::playUnits(juce::AudioBuffer<float>& buffer, int from, int to) noexcept {
    const int samples = buffer.getNumSamples();
    const unsigned slots = blockSlots_.load(std::memory_order_relaxed);
    const bool cabled = slots == everySlot;
    for (int i = from; i < to; ++i) {
        const int unit = order_[static_cast<size_t>(i)];
        auto* circuit = unit < chain::cabUnit && unit != chain::ampSlot && slots >> unit & 1u ? slots_[static_cast<size_t>(unit)].get() : nullptr;
        const bool fits = circuit && circuit->blockAt_ + samples <= static_cast<int>(taps_.front().size());
        if (circuit) {
            for (size_t j = 0; j < kJacks; ++j) {
                const auto tap = circuit->feeds_.load(std::memory_order_relaxed) >> (8 * j) & 255u;
                circuit->feed_[j] = cabled && fits && tap > 0
                    ? Lanes{taps_[tap - 1].data() + circuit->blockAt_, taps_[tap == 2 ? sidechainRight : tap - 1].data() + circuit->blockAt_} : Lanes{};
            }
            // A send passes its input through until the circuit writes it, as a bypassed or idle device does.
            circuit->send_ = fits ? taps_[2 + chain::circuitSlots.size() + static_cast<size_t>(unit)].data() + circuit->blockAt_ : nullptr;
            if (cabled && fits)
                std::copy_n(buffer.getReadPointer(0), samples, circuit->send_);
        }
        if (unit == chain::cabUnit || unit == chain::reverbUnit)
            outputEffects_.process(juce::dsp::AudioBlock<float>(buffer), outputEffectSettings(), waitsForTails(),
                                   1 << (unit - chain::cabUnit));
        // A bypassed echo plays silent, so it comes back without its old repeats.
        else if (circuit && (slotPlaying(unit) || circuit->echoDevice())) {
            const auto begin = std::chrono::steady_clock::now();
            circuit->playWithCopy(buffer, slotMidi_);
            circuit->busyNs_ += (std::chrono::steady_clock::now() - begin).count();
        }
        if (i == gainAt_)
            buffer.applyGain(postGain_);
        if (circuit) {
            if (cabled && fits)
                std::copy_n(buffer.getReadPointer(0), samples, taps_[2 + static_cast<size_t>(unit)].data() + circuit->blockAt_);
            circuit->blockAt_ += samples;
        }
        if (unitTap_)
            unitTap_(i, buffer);
    }
}

juce::File LiveWDFPluginProcessor::namCaptures() {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF").getChildFile("NAM captures");
}

static std::string_view bytesOf(const juce::MemoryBlock& bytes) { return {static_cast<const char*>(bytes.getData()), bytes.getSize()}; }

juce::String LiveWDFPluginProcessor::namHash(std::string_view bytes) { return juce::SHA256(bytes.data(), bytes.size()).toHexString(); }

std::shared_ptr<NamPlayer> LiveWDFPluginProcessor::openNam(const juce::MemoryBlock& bytes, const juce::String& name, double sampleRate,
                                                          std::string& error) {
#if LIVEWDF_NAM
    try {
        return std::make_shared<NamPlayer>(bytesOf(bytes), sampleRate);
    } catch (const std::exception& e) {
        error = (name + " does not open as a capture: ").toStdString() + e.what();
    }
#else
    juce::ignoreUnused(bytes, name, sampleRate);
    error = "NAM captures do not play on this platform yet";
#endif
    return nullptr;
}

void LiveWDFPluginProcessor::installNam(std::shared_ptr<NamPlayer> player, const juce::String& name, const juce::String& hash, NamStatus status) {
    {
        const auto engineLock = std::unique_lock(engineMutex_);
        namOutgoing_ = std::exchange(nam_, player);
        namFaded_.store(!namOutgoing_ || !nam_, std::memory_order_release);
        namName_ = name;
        namHash_ = hash;
        namStatus_.store(status, std::memory_order_relaxed);
        processingLatencySamples_.store(player ? player->latency() : 0, std::memory_order_relaxed);
        if (player) {
            const int us = static_cast<int>(std::ceil(player->blockMicros() / Calibration::factor()));
            costUs_.store(us, std::memory_order_relaxed);
            liteUs_.store(us, std::memory_order_relaxed);
            learnedUs_.store(0, std::memory_order_relaxed);
            (host_ != nullptr ? host_ : this)->chainChanged_ = true;
        }
    }
    // The old capture fades out in the next block; one that never comes (no audio running) is dropped after a while.
    for (int wait = 0; !namFaded_.load(std::memory_order_acquire) && wait < 50; ++wait)
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    std::shared_ptr<NamPlayer> dropped;
    const auto engineLock = std::unique_lock(engineMutex_);
    dropped = std::move(namOutgoing_);
    namFaded_.store(true, std::memory_order_release);
}

bool LiveWDFPluginProcessor::importNamCapture(const juce::File& capture) {
    const auto name = capture.getFileNameWithoutExtension();
    juce::MemoryBlock bytes;
    std::string error;
    // Built and timed before the lock, so a file taking its time holds up nothing else.
    auto player = capture.getSize() <= NamPlayer::maxBytes && capture.loadFileAsData(bytes) ? openNam(bytes, name, sampleRate_, error) : nullptr;
    const std::lock_guard loadLock(loadMutex_);
    lastError_ = bytes.isEmpty() ? (name + " does not open as a capture").toStdString() : error;
    if (player && player->hostRate() != sampleRate_)
        player = openNam(bytes, name, sampleRate_, lastError_);
    const auto hash = namHash(bytesOf(bytes));
    const auto copy = namCaptures().getChildFile(hash + ".nam");
    if (player && !(namCaptures().createDirectory() && copy.replaceWithData(bytes.getData(), bytes.getSize())))
        lastError_ = ("Could not keep a copy of " + name).toStdString();
    if (!lastError_.empty() || (dsp_.load(std::memory_order_relaxed) != Dsp::nam && !loadCircuitFromFile(FactorySchematics::folder()
            .getChildFile("pedals_fx").getChildFile(juce::String(std::string(chain::namCapture)) + ".livewdf"))))
        return false;
    namRebuilt_ = false;
    installNam(std::move(player), name, hash, NamStatus::playing);
    return true;
}

std::shared_ptr<NamPlayer> LiveWDFPluginProcessor::keptNam(const juce::String& name, const juce::String& hash, double sampleRate,
                                                          NamStatus& status) {
    // The hash comes from a rig, so it must be one before it names a file.
    const auto file = namCaptures().getChildFile(hash + ".nam");
    juce::MemoryBlock bytes;
    const bool kept = hash.length() == 64 && hash.containsOnly("0123456789abcdef") && file.getSize() <= NamPlayer::maxBytes
        && file.loadFileAsData(bytes);
    auto player = kept && namHash(bytesOf(bytes)) == hash ? openNam(bytes, name, sampleRate, lastError_) : nullptr;
    status = player ? NamStatus::playing : kept ? NamStatus::broken : NamStatus::missing;
    if (status == NamStatus::broken && lastError_.empty())
        lastError_ = (name + " changed in the captures folder").toStdString();
    return player;
}

bool LiveWDFPluginProcessor::loadNamCapture(const juce::String& name, const juce::String& hash) {
    const std::lock_guard loadLock(loadMutex_);
    lastError_.clear();
    namRebuilt_ = false;
    auto status = NamStatus::missing;
    auto player = keptNam(name, hash, sampleRate_, status);
    installNam(std::move(player), name, hash, status);
    return status == NamStatus::playing;
}

void LiveWDFPluginProcessor::dropCurves() {
    eqCircuit_.store(false, std::memory_order_relaxed);
    compressorCircuit_.store(false, std::memory_order_relaxed);
    eqCurve_.drop();
    compressorCurve_.drop();
    staticGain_.drop();
    staticGainScale_ = std::numeric_limits<double>::quiet_NaN();
    compressorLite_.reset();
}

void LiveWDFPluginProcessor::setHasCircuit(bool on) noexcept {
    hasCircuit_.store(on, std::memory_order_release);
    if (!host_ || host_->slots_[static_cast<size_t>(slotIndex_)].get() != this) // a hand-over copy is not the slot's device
        return;
    if (const unsigned bit = 1u << slotIndex_; on)
        host_->loadedSlots_.fetch_or(bit, std::memory_order_release);
    else
        host_->loadedSlots_.fetch_and(~bit, std::memory_order_release);
}

void LiveWDFPluginProcessor::clearCircuit() {
    const std::lock_guard loadLock(loadMutex_);
    buildStandby_ = {};
    if (const auto standby = std::exchange(standby_, {}))
        standby->cancelled = true;
    const auto engineLock = std::unique_lock(engineMutex_);
    const std::lock_guard controlLock(controlMutex_);
    setHasCircuit(false);
    dsp_.store(Dsp::none, std::memory_order_relaxed);
    nam_.reset();
    dropCurves();
    currentDoc_ = {};
    currentFile_ = juce::File();
    potGroupsInCircuit_.clear();
    switchGroupsInCircuit_.clear();
    (host_ != nullptr ? host_ : this)->chainChanged_ = true;
}

void LiveWDFPluginProcessor::clearSlot(int slot) {
    finishSwap();
    if (slot >= chain::cabUnit)
        return setRemoved(slot, true);
    // Without its amp the loop's devices play where they are, before the amp's place.
    if (slot == chain::ampSlot)
        setChainOrder(chain::moved(chainOrder(), chain::ampSlot, chain::loopEnd));
    auto& place = this->slot(slot);
    place.clearCircuit();
    // A load still building for this slot would bring it back.
    if (const auto same = std::ranges::find(changes_, static_cast<const void*>(&place), &RigChange::target); same != changes_.end()) {
        const auto done = std::move(same->done);
        changes_.erase(same);
        if (changes_.empty())
            assignQuickRig(kPickedRig, {});
        if (done)
            done(true);
    }
    const juce::String id(chain::circuitSlots[static_cast<size_t>(slot)].id);
    const auto own = slot == chain::ampSlot ? nullptr : &place.apvts_;
    for (const auto& [parameters, name] : {std::pair{&apvts_, slot == chain::ampSlot ? juce::String("circuit_bypass") : id + "_bypass"},
                                           {&apvts_, id + "_makeup"}, {&apvts_, id + "_sidechain"}, {own, juce::String("input_trim")}, {own, juce::String("mix")}})
        if (auto* parameter = parameters ? parameters->getParameter(name) : nullptr)
            parameter->setValueNotifyingHost(parameter->getDefaultValue());
    auto kept = cables();
    std::erase_if(kept, [slot](const Cable& cable) { return cable.from == slot || cable.to == slot; });
    setCables(std::move(kept));
}

bool LiveWDFPluginProcessor::shouldForceAccurate() const {
    return isNonRealtime() && *(host_ && slotIndex_ == chain::ampSlot ? host_ : this)->parameters_.accurateExport > 0.5f;
}

bool LiveWDFPluginProcessor::compiledPreviewRequested() const {
    return !shouldForceAccurate() && *parameters_.solveQuality > 0.5f;
}

bool LiveWDFPluginProcessor::powerAmpProfileControlsAtDefaults() const {
    return std::ranges::all_of(powerAmpProfileControlDefaults_, [&](const auto& control) {
        return std::abs(control.first->load(std::memory_order_relaxed) - control.second) <= wdf::kLivePotStep * .5f;
    });
}

// The drawn mains supply with its ripple only in Accurate with Noise and hum on. Accurate without hum uses the
// sagging DC equivalent; Preview holds every supply node at its idle voltage, because the filter chain otherwise couples
// the stages and costs more than fixed rails.
LiveWDFPluginProcessor::MainsSupply LiveWDFPluginProcessor::mainsSupplyRequested() const {
    if (*parameters_.noiseHum > 0.5f
        && (shouldForceAccurate() || *parameters_.solveQuality <= 0.5f))
        return MainsSupply::drawn;
    return compiledPreviewRequested() ? MainsSupply::stiff : MainsSupply::sagging;
}

int LiveWDFPluginProcessor::effectiveOversamplingChoice(const wdf::LiveWDFDocument& doc) const {
    constexpr int polyphase4x = 2;
    if (doc.instrument && !doc.instrument->fullReady)
        return 0; // only its Lite plays, which is fitted at the host's rate
    // A device all on its Lites plays them at the host's rate.
    if (isNonRealtime() && *parameters_.export4x > 0.5f && !(liteByChoice() && liteFitted() == (doc.preampTap() ? 7 : 1)))
        return polyphase4x;
    const int chain = static_cast<int>(*parameters_.oversampling);
    const auto own = std::lround(parameters_.cardOversampling->load(std::memory_order_relaxed));
    int card = own > 0 ? 1 << (own - 1) : 1;
    // The document's factor is Accurate's and for a 44.1 or 48 kHz host; a faster one needs less of it, and a phone plays 1x as the chain does.
    const bool accurate = shouldForceAccurate() || *parameters_.solveQuality <= 0.5f;
    while (own == 0 && accurate && !phoneSettings && doc.oversampling > 1 && card < 8 && sampleRate_ * card < 44100. * doc.oversampling)
        card *= 2;
    return kOversamplingFactors[static_cast<size_t>(chain)] >= card ? chain : std::countr_zero(static_cast<unsigned>(card));
}

void LiveWDFPluginProcessor::logLateCallbacks() {
    juce::String lines;
    const auto ms = [](double ns) { return juce::String(ns * 1e-6, 2) + " ms"; };
    unsigned at = cpu_.lateRead.load(std::memory_order_relaxed);
    for (const unsigned end = cpu_.lateWritten.load(std::memory_order_acquire); at != end; ++at) {
        const auto& late = cpu_.late[at % cpu_.late.size()];
        cpu_.lastCause = late.cause();
        lines << juce::Time::getCurrentTime().toISO8601(true) << " " << late.cause() << ": " << ms(late.gapNs) << " since the last start, ran "
              << ms(late.ranNs) << " of " << ms(late.cycleNs) << ", " << late.capped << " capped samples\n";
    }
    cpu_.lateRead.store(at, std::memory_order_release);
    if (lines.isEmpty() || !CpuMeter::keepLog)
        return;
    const auto file = juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF").getChildFile("late-callbacks.log");
    file.create();
    if (file.getSize() > 900'000)
        file.replaceWithText(file.loadFileAsString().getLastCharacters(450'000).fromFirstOccurrenceOf("\n", false, false));
    file.appendText(lines);
}

// Changes to grid current or sample rate rebuild the engines.
void LiveWDFPluginProcessor::timerCallback() {
    liteChosen_ = false;
    for (const auto& [ready, value] : {std::pair{parameters_.fullReady, &LiveWDFPluginProcessor::fullReady},
                                      std::pair{parameters_.canPlay, &LiveWDFPluginProcessor::canPlay}})
        if (!host_ && !quickRig_ && (ready->getValue() > .5f) != (this->*value)())
            ready->setValueNotifyingHost(1.f - ready->getValue());
    if (gainReductionMeter_ && !quickRig_) {
        float reduction, envelope;
        meters(reduction, envelope);
        for (const auto& [meter, db] : {std::pair{gainReductionMeter_, reduction}, std::pair{envelopeMeter_, envelope}})
            if (const float value = meter->convertTo0to1(db); std::abs(value - meter->getValue()) > 1e-3f)
                meter->setValueNotifyingHost(value);
    }
    // A load on the worker holds the load locks; the timers wait for it, as they did while it ran on this thread.
    if (host_ ? host_->loading() : !finishLoad())
        return;
    if (snapshotsShort_.exchange(false))
        makeSnapshots();
    // A pool render holds the lock through whole loads at idle priority, which the message thread must not wait for.
    std::unique_lock poolLock(loadMutex_, std::defer_lock);
    if (ownAffineWorker_ && !poolLock.try_lock())
        return;
    if (!host_ && !ownAffineWorker_)
        logLateCallbacks();
    // JUCE keeps the block size a device reports at start and mutes every block while it is 0. PipeWire's JACK reports
    // 0 for a moment after activation, so a start in that moment plays nothing until the device reopens. Its client
    // can crash when closed that early, so the reopen keeps it, and asking for another block size is what makes JUCE
    // reopen instead of ignoring an unchanged setup. It waits a second between reopens and gives up after three that
    // prepared us and still played nothing, until the next prepare.
    if (auto* standalone = juce::StandalonePluginHolder::getInstance();
        standalone && standalone->processor.get() == this) {
        auto& devices = standalone->deviceManager;
        auto* device = devices.getCurrentAudioDevice();
        const int deviceBlock = device ? device->getCurrentBufferSizeSamples() : 0;
        // JUCE's JACK device does not report a changed buffer size: a larger block then plays in pieces of the old one.
        const bool resized = deviceBlock > 0 && (resizedTicks_ = deviceBlock <= getBlockSize() ? 0 : resizedTicks_ + 1) == 10;
        const bool silent = !playedSincePrepare_.load(std::memory_order_relaxed) && reopens_ < 3 && ++silentTicks_ >= 10;
        if ((resized || silent)
            && (device ? deviceBlock > 0 && !(device->getActiveOutputChannels() | device->getActiveInputChannels()).isZero()
                       : reopenDevice_)) {
            const int attempts = playedSincePrepare_.load(std::memory_order_relaxed) ? 0 : reopens_;
            reopens_ = -1;
            if (device) {
                auto setup = devices.getAudioDeviceSetup();
                setup.bufferSize = setup.bufferSize == deviceBlock ? 0 : deviceBlock;
                devices.setAudioDeviceSetup(setup, false);
            } else
                devices.restartLastAudioDevice();
            reopenDevice_ = devices.getCurrentAudioDevice() == nullptr;
            if (reopenDevice_ || reopens_ < 0)
                playedSincePrepare_.store(false, std::memory_order_relaxed);
            // prepareToPlay zeroes reopens_. A reopen that prepares us or fails counts and must not re-arm the attempts;
            // one the device answers with a zero block size again is the same failed start and does not count.
            reopens_ = reopens_ == 0 || reopenDevice_ ? attempts + 1 : attempts;
            silentTicks_ = 0;
        }
    }
    if (const auto pending = std::exchange(pendingPrepare_, std::nullopt)) {
        prepare(pending->first, pending->second);
        preparing_.store(false, std::memory_order_release);
    }
    RealtimeHint::refresh();
    syncSlotSettings();
    outputEffects_.reclaim();
    if (std::unique_lock lock(loadMutex_, std::try_to_lock); lock.owns_lock())
        buildOutputEffects();
    const bool helpers = !noHelpers();
    if (helpers && *parameters_.stereo > 0.5f)
        rightWorker_.start();
    for (int i = 0; helpers && i < static_cast<int>(chainWorkers_.size()); ++i)
        if (slotPlaying(i < static_cast<int>(slots_.size()) ? i : chain::ampSlot))
            chainWorkers_[static_cast<size_t>(i)].start();
    if (!isNonRealtime()) {
        outputEffects_.applyReverbSize(reverbSize_->load(std::memory_order_relaxed) * 0.01f, false);
        applyCabinetShape();
    }
    std::unique_lock loadLock(loadMutex_);
    followSwitchParameters();
    const auto fullFits = [this, &rig = host_ ? *host_ : *this] {
        const auto name = currentFile_.getFileNameWithoutExtension();
        return rig.overloaded(rig.chainThreads(slotIndex_, &name, true)).isEmpty();
    };
    if (auto build = liteByChoice() && !isNonRealtime() ? std::exchange(buildStandby_, {}) : nullptr; build && fullFits()) {
        standby_ = std::make_shared<Standby>();
        for (int i = 0; i < potControlCount_; ++i)
            standby_->knobs.push_back(potControls_[static_cast<size_t>(i)].targetPosition());
        if (!standbyThread_)
            standbyThread_.emplace();
        (*standbyThread_)->add([standby = standby_, build = std::move(build)] {
            const juce::ScopedValueSetter stop(wdf::buildStop, static_cast<const std::atomic<bool>*>(&standby->cancelled));
            try {
                wdf::leaveStoppedBuild();
                build(*standby);
            } catch (...) {
                standby->left.reset();
            }
            standby->done.store(true, std::memory_order_release);
        });
    }
    // Loads into an empty slot run on the rig, and what a cleared device left behind waits for the next one.
    if (host_ && currentDoc_.components.empty() && dsp_.load(std::memory_order_relaxed) == Dsp::none && !copy_)
        return;
    swapThrowLite();
    if (unitTunes_->finished.exchange(false)) {
        const std::lock_guard tunesLock(unitTunes_->mutex); // first: a load may hold it while it reads a file
        const auto lock = std::unique_lock(engineMutex_);
        const std::lock_guard tailLock(tailMutex_);
        SuperSimplePowerAmp* const playing[] = {lightLeft_->layers(), lightRight_->layers(), preampLeft_.get(), preampRight_.get()};
        for (size_t i = 0; i < tuneKeys_.size(); ++i)
            if (const auto tuned = unitTunes_->values.find(tuneKeys_[i]); tuned != unitTunes_->values.end() && playing[i] != nullptr)
                LiteAdapt::apply(*playing[i], tuned->second);
    }
    // A capture that went past what a float holds plays silence until it is built again, once; poisoned again it stays
    // out as BROKEN. Never while something loads, which the rebuild would push out of the queue.
    if (auto& queue = host_ ? *host_ : *this; nam_ && nam_->poisoned() && !queue.loading())
        queue.loadAsync([this, again = namRebuilt_] {
            const std::lock_guard lock(loadMutex_);
            again ? installNam(nullptr, namName_, namHash_, NamStatus::broken) : void(loadNamCapture(namName_, namHash_));
            return namRebuilt_ = true;
        });
    if (copy_)
        copy_->timerCallback();
    // Modulation switches and an EQ's derivation change what plays without a reload.
    storeLitePlaying();
    if (!host_ && !quickRig_)
        showPlayingLite();
    if (std::exchange(calibrating_, Calibration::running()) && !calibrating_)
        chainChanged_ = true;
    ++stillTicks_;
    if (movement_.seen.exchange(false, std::memory_order_acquire)) {
        stillTicks_ = 0;
        movement_.knobs->wake();
    }
    if (chain::rig && !host_ && chainChanged_.exchange(false)) {
        liteReplan_.store(true, std::memory_order_relaxed);
        stillTicks_ = 0;
    }
    if (chain::rig && !host_ && !isNonRealtime())
        splitOverloadedThread();
    if (const auto swap = swap_.load(std::memory_order_relaxed); chain::rig && !host_ && !isNonRealtime() && swap != Swap::toStandIn && swap != Swap::committing)
        planAutoFull();
    if (chain::rig && !host_)
        routeCables();
    if (liveControlUpdateFailed_.exchange(false, std::memory_order_relaxed))
        lastError_ = "Could not apply a live control setting";
    // During a switch the knobs hold the stand-in's rig, which the commit compiles anyway; what it leaves reloads before the hand back is heard.
    if (auto& top = host_ ? *host_ : *this; &top.shown() == &top)
        applyPendingCircuitOptions(true);
    measureStaticGain();
    measureEqCurve();
    measureCompressorCurve();
    // While it is heard, a slot waiting for its copy keeps its old throw.
    if (!isNonRealtime() && (!switchHandOver_ || sideState_.load(std::memory_order_relaxed) == 7))
        deriveEqLight(waitsForTails());
    // A DSP device or a failed load has no engine to inspect, and its audio needs the same lock.
    if (!isNonRealtime() && !currentDoc_.components.empty() && (leftEngine_ || settledTransferJob_.valid())) {
        const auto audioRevision = audioTransferRevision_.exchange(noAudioSinceTick, std::memory_order_relaxed);
        // Two ticks can run between two blocks after a stall of either thread, so a circuit counts as idle only after a while.
        const bool heard = audioRevision != noAudioSinceTick, playing = heard || std::chrono::steady_clock::now().time_since_epoch()
            - std::chrono::steady_clock::duration(playedAt_.load(std::memory_order_relaxed)) < std::chrono::milliseconds(250);
        prepareSettledLiveTransfer(playing);
        if ((heard || !playing) && !settledTransferJob_.valid() && !settledTransferPublished_ &&
            captureState_.load(std::memory_order_acquire) == CaptureState::idle &&
            audioRevision != adjustedAudioTransfer)
            prepareFastLiveAffine(audioRevision);
    }
    updateReportedLatency();
    if (chain::rig && !host_ && !quickRig_)
        serviceQuickRigs();
    // JUCE saves standalone state only on quit, so a crash lost it; the settings file writes changed values a few seconds later.
    if (!host_ && !quickRig_ && wrapperType == wrapperType_Standalone && ++autosaveTicks_ % 20 == 0)
        if (auto* standalone = juce::StandalonePluginHolder::getInstance())
            standalone->savePluginState();
    loadLock.unlock();
    for (auto& slot : slots_)
        if (slot && (stillTicks_ < kStillTicks || slot->tickPending()))
            slot->timerCallback();
}

// What a slot waits for besides a control or a change to the chain. Empty or on its Lite alone, it waits for nothing.
bool LiveWDFPluginProcessor::tickPending() const {
    const std::unique_lock lock(loadMutex_, std::try_to_lock);
    if (!lock || copy_ || (nam_ && nam_->poisoned()))
        return true;
    if (currentDoc_.components.empty() || dsp_.load(std::memory_order_relaxed) != Dsp::none)
        return false;
    return leftEngine_ || lfoEngine_ || voices_ || isNonRealtime() || liteSwitched() || (eqLight_ && !eqDerived_)
        || sideState_.load(std::memory_order_relaxed) != 0 || throwState_.load(std::memory_order_relaxed) != 0 || !throwLitePending_.empty()
        || settledTransferJob_.valid() || eqJob_.valid() || eqCurve_.waits() || compressorCurve_.waits()
        || unitTunes_->finished || (buildStandby_ && liteByChoice()) || gatedSwitchChanged_ || switchHandOver_ || unitsChanged_ || liveControlUpdateFailed_
        || attemptedPowerAmpIn_ != powerAmpIn()
        || (dynamicsCircuit_.load(std::memory_order_relaxed) && staticGainScale_ != playedInputScale_.load(std::memory_order_relaxed));
}

void LiveWDFPluginProcessor::applyPendingCircuitOptions(bool beside) {
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    // A DSP device never records the options below, so it would reload every tick under the lock its audio needs.
    if (currentDoc_.components.empty() || dsp_.load(std::memory_order_relaxed) != Dsp::none)
        return;

    std::array<float, numPorts> requestedPorts{};
    bool portTopologyChanged = false;
    for (size_t i = 0; i < numPorts; ++i) {
        const auto& port = ports_[i];
        requestedPorts[i] = port.range ? port.parameter->load(std::memory_order_relaxed) : 0.f;
        portTopologyChanged |= port.enabled != (port.range && port.range->needsFixture(requestedPorts[i], port.enabled));
    }
    if (!portTopologyChanged) rejectedPortRequest_.reset();
    const auto requestedSection = static_cast<AmpSection>(std::lround(
        parameters_.powerAmp->load(std::memory_order_relaxed)));
    const bool powerAmpChanged = ampSection_ && requestedSection != *ampSection_;
    const bool switching = host_ && slotIndex_ == chain::ampSlot && host_->loopSplit_ && host_->sideState_.load(std::memory_order_relaxed);
    const bool profileChanged = liteSwitched() && (!switching || isNonRealtime());
    const bool profileControlsChanged = powerAmpProfileAvailable_
        && attemptedProfileActive_ != powerAmpProfileControlsAtDefaults();
    const bool mainsHumChanged = mainsSupply_ && mainsSupplyRequested() != *mainsSupply_;
    const bool foldChanged = foldedTriodes_ && compiledPreviewRequested() != *foldedTriodes_;
    // A switch move a rig slot must reload for crosses over to a copy at the new throw, as a Lite choice does.
    const bool gatedSwitchChanged = gatedSwitchChanged_.exchange(false) || switchHandOver_;
    switchHandOver_ = gatedSwitchChanged && host_ && !handoverCopy_ && chain::rig && slotIndex_ != chain::ampSlot && !isNonRealtime();
    const bool handOver = profileChanged || switchHandOver_;
    // A switch while playing runs the Lites beside the main path first (playSide), or in a rig's slot a copy of the slot
    // (playWithCopy), and the reload waits for them.
    // A choice by hand, or another mode, wins at once: only Auto waits out the window. What is to play next waits until it
    // plays as asked, as an EQ Lite does until it is derived.
    const bool onAuto = switchWaits();
    if (const int state = sideState_.load(std::memory_order_relaxed);
        ((state == 1 || state == 7) && (warming() || (loopSplit_ && slots_[chain::ampSlot]->warming()))) || (state == 4 && copy_ && copy_->warming()))
        sideLeft_.store(state == 1 || (state == 4 && sideFull_) ? std::max(sideLeft_.load(std::memory_order_relaxed), static_cast<int>(kOverloadWindow * sampleRate_)) : kSideHeld,
                        std::memory_order_relaxed);
    else if ((state == 1 || state == 4) && !onAuto && !switchHandOver_)
        sideLeft_.store(0, std::memory_order_relaxed);
    else if (sideLeft_.load(std::memory_order_relaxed) > kSideHeld / 2)
        sideLeft_.store(static_cast<int>(kOverloadWindow * sampleRate_), std::memory_order_relaxed);
    // A copy still being built when the export began is dropped here.
    if (int state = sideState_.load(std::memory_order_relaxed); isNonRealtime() && state != 0 && state != 3)
        sideState_.compare_exchange_strong(state, 9, std::memory_order_relaxed);
    const bool approve = sideLeft_.load(std::memory_order_relaxed) == 0;
    // The audio thread leaves the side alone in states 0, 3 and 9, so only those swap it.
    if (sideState_.load(std::memory_order_acquire) == 3) {
        const auto retired = std::pair(std::move(side_), std::move(copy_));
        sideState_.store(0, std::memory_order_relaxed);
    }
    if (int state = sideState_.load(std::memory_order_acquire); state == 4 && !handOver) {
        sideState_.compare_exchange_strong(state, 9, std::memory_order_relaxed);
    } else if (((state == 5 || state == 6) && !handOver) || (state == 1 && !profileChanged && approve)) {
        sideState_.store(2, std::memory_order_relaxed);
    } else if (state == 4 && sideFull_ && approve) {
        sideState_.compare_exchange_strong(state, 5, std::memory_order_relaxed);
    } else if (state == 0 && handOver && !isNonRealtime() && (host_ ? chain::rig && slotIndex_ != chain::ampSlot : !liteOnly() && !tremolo_)) {
        // Nothing covers Full's late blocks, so an overloaded one does not play on for the whole window.
        const double window = onAuto ? kOverloadWindow : 0.;
        auto side = host_ ? nullptr : buildSide();
        auto copy = host_ ? buildCopy() : nullptr;
        if (side || copy) {
            side_.swap(side);
            copy_.swap(copy);
            sideFull_ = copy_ && profileChanged && litePlaying();
            sideMix_ = 0.f;
            sideLeft_.store(copy_ && copy_->warming() && !sideFull_ ? kSideHeld : static_cast<int>((switchHandOver_ ? kSwitchWarm : sideFull_ && onAuto ? kSwitchWindow : window) * sampleRate_),
                            std::memory_order_relaxed);
            sideState_.store(4, std::memory_order_release);
        }
    }
    const int side = sideState_.load(std::memory_order_relaxed);
    const bool sideWaits = handOver && !isNonRealtime() && side != 0 && side != 1 && side != 6;
    const bool reloadUnderCopy = side == 6 && copy_;
    if (!sideWaits && ((portTopologyChanged && rejectedPortRequest_ != requestedPorts) ||
        effectiveOversamplingChoice(currentDoc_) != attemptedOversamplingChoice_ ||
        (*parameters_.gridCurrent > 0.5f) != attemptedGridCurrent_ ||
        attemptedStereoLink_ != (*parameters_.stereo > 0.5f && linkable_) ||
        (attemptedStereoLink_ && attemptedLinkLanes_ != linkLanesRequested()) ||
        powerAmpChanged || profileChanged || profileControlsChanged || mainsHumChanged || foldChanged
        || attemptedSplit_ != requestedSplit(chainOrder(), ampSection_ == AmpSection::both) || attemptedPowerAmpIn_ != powerAmpIn() || gatedSwitchChanged
        || unitsChanged_.exchange(false)
        || (*parameters_.stereo > 0.5f ? unitsFolded_ : unitsSplit_))) {
        auto& rig = host_ ? *host_ : *this;
        if (beside && !handOver && !reloadUnderCopy && !std::exchange(reloadInPlace_, false) && rig.buildsBeside()) {
            // The rig built from this one's state loads as asked, so there is nothing more to change on it.
            if (std::ranges::find(rig.changes_, static_cast<const void*>(&rig.changes_), &RigChange::target) == rig.changes_.end())
                rig.changeRig([](auto&) { return true; }, [this, gatedSwitchChanged](bool loaded) {
                    if (!loaded)
                        reloadInPlace_ = unitsChanged_ = true, gatedSwitchChanged_ = gatedSwitchChanged;
                }, &rig.changes_);
            return;
        }
        // What takes over is built and runs unheard for up to seconds, which only the loader has time for.
        if (beside && profileChanged && (litePlaying() || dynamicsCircuit_.load(std::memory_order_relaxed)) && !copy_ && !waitsForTails()) {
            gatedSwitchChanged_ = gatedSwitchChanged;
            return rig.loadAsync([this] { applyPendingCircuitOptions(); return true; });
        }
        const juce::File circuitFile = currentFile_;
        switchHandOver_ = false;
        if (!loadCircuitDocument(currentDoc_, false, gatedSwitchChanged)) {
            if (gatedSwitchChanged) {
                const auto lock = std::unique_lock(engineMutex_);
                applyLiveControlsToEngines(false, true);
            }
            if (portTopologyChanged)
                rejectedPortRequest_ = requestedPorts;
            if (auto* powerAmp = apvts_.getParameter("power_amp"); powerAmpChanged && requestedSection == static_cast<AmpSection>(std::lround(
                    parameters_.powerAmp->load(std::memory_order_relaxed))))
                powerAmp->setValueNotifyingHost(powerAmp->convertTo0to1(static_cast<float>(*ampSection_)));
        }
        currentFile_ = circuitFile;
        if (reloadUnderCopy)
            sideLeft_.store(warming() ? kSideHeld : static_cast<int>(kCopyWarm * sampleRate_), std::memory_order_relaxed), sideState_.store(7, std::memory_order_relaxed);
    }
    // From Auto the same Lites play on, so only the engines go.
    if (leftEngine_ && liteWhole_ && liteByChoice() && (!eqLight_ || eqDerived_)) {
        std::unique_ptr<wdf::Engine> left, right;
        const auto lock = std::unique_lock(engineMutex_);
        left.swap(leftEngine_), right.swap(rightEngine_);
    }
    // A headless export can start before the UI timer has prepared a live plan.
    // Only offline processing may perform setup here.
    if (isNonRealtime() && compiledPreviewRequested()) {
        const auto lock = std::unique_lock(engineMutex_);
        if (leftEngine_ && rightEngine_ && inSourceIndex_ >= 0 && outNodeIndex_ >= 0 &&
            !potsMoving_ && !leftEngine_->hasAdjustedLiveTransfer() && (!previewPrepared_ ||
                previewLinearRevision_ != leftEngine_->linearRebuilds() ||
                previewControlRevision_ != leftEngine_->liveControlRevision())) {
            const double peak = previewPeakVolts_.load(std::memory_order_relaxed);
            const bool same = !previewPrepared_ && !settledRightCircuit_ && leftEngine_->linearRebuilds() == rightEngine_->linearRebuilds()
                && leftEngine_->liveControlRevision() == rightEngine_->liveControlRevision();
            for (auto* engine : {leftEngine_.get(), rightEngine_.get()})
                engine->prepareRoutes(static_cast<size_t>(inSourceIndex_), outNodeIndex_, wdf::route::forMode(wdf::route::Mode::previewLive),
                                      outputOnlyPreviewAllowed_, peak, currentDoc_.allowPreviewInputPad, readNodes_, false, nullptr,
                                      same && engine == rightEngine_.get() ? leftEngine_.get() : nullptr);
            previewPrepared_ = true;
            previewLinearRevision_ = leftEngine_->linearRebuilds();
            previewControlRevision_ = leftEngine_->liveControlRevision();
        }
    }
    // An offline render has no timer, so the settled transfer with the exact routes is built here.
    if (isNonRealtime() && !compiledPreviewRequested()) {
        const auto lock = std::unique_lock(engineMutex_);
        if (leftEngine_ && rightEngine_ && inSourceIndex_ >= 0 && outNodeIndex_ >= 0 && !potsMoving_ &&
            exactRoutesPrepared_ != std::pair(engineGeneration_, leftEngine_->linearRebuilds())) {
            const auto input = static_cast<size_t>(inSourceIndex_);
            SettledTransfer ready(engineGeneration_, settledControlCircuit_, settledRightCircuit_);
            if (leftEngine_->captureLiveTransferSetup(ready.left, true) && rightEngine_->captureLiveTransferSetup(ready.right, true)) {
                buildSettledTransfer(ready, input, outNodeIndex_, false, false, 0., false);
                leftEngine_->installLiveTransferSetup(ready.left);
                rightEngine_->installLiveTransferSetup(ready.right);
            }
            exactRoutesPrepared_ = {engineGeneration_, leftEngine_->linearRebuilds()};
        }
    }
}

std::atomic_flag& LiveWDFPluginProcessor::affineWorker() noexcept {
    return ownAffineWorker_ ? ownAffineWorkerBusy_ : affineWorkerBusy;
}

void LiveWDFPluginProcessor::prepareSettledLiveTransfer(bool audioActive) {
    if (settledTransferPublished_) {
        const std::unique_ptr<SettledTransfer> retired(
            retiredSettledTransfer_.exchange(nullptr, std::memory_order_acquire));
        if (!retired)
            return;
        settledTransferPublished_ = false;
        if (retired->installedRevision != 0 && retired->affine &&
            retired->generation == engineGeneration_)
            requestedAffineKey_ = {retired->generation, retired->installedRevision, retired->stereo};
    }
    if (settledTransferJob_.valid()) {
        if (settledTransferJob_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return;
        auto result = std::make_unique<SettledTransfer>(settledTransferJob_.get());
        if (result->generation == engineGeneration_) {
            pendingSettledTransfer_.store(result.release(), std::memory_order_release);
            settledTransferPublished_ = true;
        }
        return;
    }
    // The timer can inspect an idle engine immediately. While playing a heavy
    // circuit, service the same request at a block boundary under the audio
    // thread's existing lock. The control thread owns all snapshot storage.
    if (captureState_.load(std::memory_order_acquire) == CaptureState::idle) {
        if (affineWorker().test(std::memory_order_relaxed))
            return;
        capture_.wantPreview = compiledPreviewRequested();
        capture_.revision.reset();
        captureState_.store(CaptureState::requested, std::memory_order_release);
    }
    if (captureState_.load(std::memory_order_acquire) == CaptureState::needsStorage) {
        capture_.work.emplace(engineGeneration_, settledControlCircuit_, settledRightCircuit_);
        captureState_.store(CaptureState::requested, std::memory_order_release);
    }
    if (!audioActive && captureState_.load(std::memory_order_acquire) == CaptureState::requested) {
        std::unique_lock lock(engineMutex_, std::try_to_lock);
        if (lock.owns_lock())
            captureSettledTransferIfRequested();
    }
    if (captureState_.load(std::memory_order_acquire) != CaptureState::done)
        return;
    if (!capture_.revision) {
        capture_.work.reset();
        captureState_.store(CaptureState::idle, std::memory_order_release);
        return;
    }
    if (affineWorker().test_and_set(std::memory_order_acquire))
        return;
    const auto revision = *capture_.revision;
    const auto preview = capture_.wantPreview;
    const auto input = static_cast<size_t>(inSourceIndex_);
    const auto output = outNodeIndex_;
    const bool allowOutputOnly = outputOnlyPreviewAllowed_, allowPad = currentDoc_.allowPreviewInputPad;
    const auto peak = previewPeakVolts_.load(std::memory_order_relaxed);
    auto job = std::move(*capture_.work);
    capture_.work.reset();
    captureState_.store(CaptureState::idle, std::memory_order_release);
    settledTransferJob_ = std::async(std::launch::async,
        stoppable([work = std::move(job), input, output, preview, allowOutputOnly, peak, allowPad, readNodes = readNodes_, fixed = fixedPlanScreen_, &busy = affineWorker()]() mutable {
            const AffineWorkerSlot slot{busy};
            if (fixed)
                wdf::fixedPlanScreen = 1;
            buildSettledTransfer(work, input, output, preview, allowOutputOnly, peak, allowPad, readNodes);
            return std::move(work);
        }));
    if (tickSync || waitsForTails())
        settledTransferJob_.wait();
    preparedTransferRevision_ = revision;
    initialTransferPending_ = false;
}

void LiveWDFPluginProcessor::captureSettledTransferIfRequested() noexcept {
    if (captureState_.load(std::memory_order_acquire) != CaptureState::requested)
        return;

    if (leftEngine_ && rightEngine_ && inSourceIndex_ >= 0) {
        const bool planOnly = !leftEngine_->hasAdjustedLiveTransfer();
        const bool needsPreview = capture_.wantPreview && (!previewPrepared_ ||
            previewLinearRevision_ != leftEngine_->linearRebuilds() ||
            previewControlRevision_ != leftEngine_->liveControlRevision());
        const bool needsPlan = !(leftEngine_->circuitPlanPrepared() && rightEngine_->circuitPlanPrepared());
        if (potsMoving_ || leftEngine_->hasAdjustedLiveTransfer() != rightEngine_->hasAdjustedLiveTransfer() ||
            (planOnly && !needsPreview && !needsPlan)) {
            observedTransferRevision_.reset();
        } else {
            const TransferRevision revision{leftEngine_->linearRebuilds(), leftEngine_->liveControlRevision(),
                leftEngine_->mixedAffineRevision(), rightEngine_->mixedAffineRevision(), needsPreview};
            if ((initialTransferPending_ || observedTransferRevision_ == revision) &&
                preparedTransferRevision_ != revision) {
                if (!capture_.work) {
                    captureState_.store(CaptureState::needsStorage, std::memory_order_release);
                    return;
                }
                auto& job = *capture_.work;
                if (leftEngine_->captureLiveTransferSetup(job.left, planOnly) &&
                    rightEngine_->captureLiveTransferSetup(job.right, planOnly)) {
                    job.affine = capture_.wantPreview && !planOnly;
                    job.compilePreview = needsPreview;
                    capture_.revision = revision;
                } else {
                    previewPrepared_ = true; // No worker can prepare it, so Preview stops waiting.
                }
            }
            observedTransferRevision_ = revision;
        }
    }
    captureState_.store(CaptureState::done, std::memory_order_release);
}

void LiveWDFPluginProcessor::applySettledLiveTransfer(bool stereo) noexcept {
    // Hold the result through a knob move: a knob outside the solved circuit changes no revision, so a
    // result dropped here would never be rebuilt.
    if (potsMoving_ || !pendingSettledTransfer_.load(std::memory_order_relaxed))
        return;
    auto* ready = pendingSettledTransfer_.exchange(nullptr, std::memory_order_acquire);
    if (!ready)
        return;
    if (rightEngine_ && ready->generation == engineGeneration_ &&
        leftEngine_->canInstallLiveTransferSetup(ready->left) &&
        rightEngine_->canInstallLiveTransferSetup(ready->right)) {
        const bool refineLamp = ready->left.needsLampRefinement();
        leftEngine_->installLiveTransferSetup(ready->left);
        rightEngine_->installLiveTransferSetup(ready->right);
        if (ready->compilePreview) {
            previewPrepared_ = true;
            previewLinearRevision_ = leftEngine_->linearRebuilds();
            previewControlRevision_ = refineLamp ? -1 : leftEngine_->liveControlRevision();
        }
        ready->installedRevision = leftEngine_->linearRebuilds();
        ready->stereo = stereo;
    } else if (ready->compilePreview && ready->generation == engineGeneration_) {
        previewPrepared_ = true; // Nothing rebuilds it before a revision moves, so Preview stops waiting.
    }
    // Publish the old transfer for destruction by the timer. The timer
    // cannot submit another job before taking this result back.
    retiredSettledTransfer_.store(ready, std::memory_order_release);
}

void LiveWDFPluginProcessor::prepareFastLiveAffine(long long audioRevision) {
    if (affineJob_.valid()) {
        if (affineJob_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return;
        readyAffine_ = affineJob_.get();
    }

    const bool stereo = *parameters_.stereo > 0.5f;
    if (!affineTrade_ && !readyAffine_ && audioRevision >= 0 &&
        requestedAffineKey_ == AffineKey{engineGeneration_, audioRevision, stereo})
        return;
    if (!affineTrade_ && !readyAffine_ && (affineWorker().test(std::memory_order_relaxed) ||
            (*parameters_.solveQuality <= 0.5f && requestedAffineKey_ &&
             requestedAffineKey_->generation == engineGeneration_)))
        return;

    const bool audioActive = audioRevision >= 0;
    std::unique_lock lock(engineMutex_, std::defer_lock);
    if (!leftEngine_ || !rightEngine_ || inSourceIndex_ < 0 || (!audioActive && !lock.try_lock()))
        return;
    if (!affineTrade_) {
        if (!audioActive && !readyAffine_ && (potsMoving_ || leftEngine_->hasAdjustedLiveTransfer()))
            return;
        const AffineKey key{engineGeneration_, audioActive ? audioRevision : leftEngine_->linearRebuilds(), stereo};
        if ((affineInstalls_ = readyAffine_.has_value())) {
            affineTrade_.swap(readyAffine_);
        } else {
            // Prepare a newly loaded circuit even before Preview is selected.
            // Only recalibrate after live control changes while Preview is in use.
            if (*parameters_.solveQuality <= 0.5f &&
                requestedAffineKey_ && requestedAffineKey_->generation == key.generation)
                return;
            // Wait for the same transfer on two timer ticks.
            if (observedAffineKey_ != key) {
                observedAffineKey_ = key;
                return;
            }
            if (requestedAffineKey_ == key)
                return;
            if (lock)
                lock.unlock(); // audio can come back while the snapshot is allocated
            affineTrade_ = AffineResult{key, {*leftEngine_, settledControlCircuit_}, std::nullopt};
            if (stereo)
                affineTrade_->right.emplace(*rightEngine_, settledRightCircuit_ ? *settledRightCircuit_ : settledControlCircuit_);
        }
        affineAsked_.store(true, std::memory_order_release);
    }
    if (!audioActive && (lock || lock.try_lock()))
        serveAffine(), lock.unlock();
    if (affineAsked_.load(std::memory_order_acquire))
        return;
    if (affineInstalls_ || !affineCaptured_) {
        requestedAffineKey_ = affineTrade_->key;
        return affineTrade_.reset();
    }
    // Sessions can load several instances together. Give audio priority by
    // allowing one calibration at a time across plugin instances.
    if (affineWorker().test_and_set(std::memory_order_acquire))
        return;
    requestedAffineKey_ = affineTrade_->key;
    // The worker owns only snapshots. The timer checks the engine revision
    // again before it publishes the resulting plans.
    affineJob_ = std::async(std::launch::async,
        stoppable([work = std::move(*affineTrade_),
         document = cacheDocument_, file = currentFile_, grid = attemptedGridCurrent_, &busy = affineWorker()]() mutable {
            const AffineWorkerSlot slot{busy};
            const auto cacheFile = file.isAChildOf(FactorySchematics::folder()) ? juce::File{} : file;
            buildCachedAffineSetup(work.left, work.right ? &*work.right : nullptr,
                                   document.get(), cacheFile, grid);
            return std::move(work);
        }));
    if (tickSync || waitsForTails())
        affineJob_.wait();
    affineTrade_.reset();
}

// Under the engine lock: the audio thread's own while it plays, as a timer preempted inside it would cost a block.
void LiveWDFPluginProcessor::serveAffine() noexcept {
    if (!affineAsked_.load(std::memory_order_acquire))
        return;
    auto& [key, left, right] = *affineTrade_;
    const auto input = static_cast<size_t>(inSourceIndex_);
    if (!leftEngine_ || !rightEngine_ || inSourceIndex_ < 0 || potsMoving_ || leftEngine_->hasAdjustedLiveTransfer()
        || (right && rightEngine_->hasAdjustedLiveTransfer()) || key.generation != engineGeneration_ || key.revision != leftEngine_->linearRebuilds()) {
        key.generation = 0; // no circuit's, so the timer asks again
        affineCaptured_ = false;
    } else if (affineInstalls_) {
        leftEngine_->installMixedAffineSetup(left);
        if (right)
            rightEngine_->installMixedAffineSetup(*right);
    } else {
        affineCaptured_ = leftEngine_->captureMixedAffineSetup(left, input) && (!right || rightEngine_->captureMixedAffineSetup(*right, input));
    }
    affineAsked_.store(false, std::memory_order_release);
}

wdf::Circuit LiveWDFPluginProcessor::unitCircuit(const wdf::LiveWDFDocument& doc, const wdf::Unit& unit, double fs,
                                                const std::array<double, numPorts>& portPositions,
                                                std::array<std::string, numPorts>* fixtureNames) const {
    const auto unitDoc = wdf::withUnit(doc, unit);
    auto built = wdf::circuitWithPortImpedances(unitDoc, &portPositions, fixtureNames);
    if (const auto supply = mainsSupplyRequested(); supply != MainsSupply::drawn) {
        wdf::replaceMainsSupplies(built, unitDoc, fs, supply == MainsSupply::stiff);
        built.useLinearOutputs();
    }
    return built;
}

static std::vector<double> restSources(const wdf::Circuit& circuit) {
    std::vector<double> sources;
    for (const auto& source : circuit.src)
        sources.push_back(source.dc);
    for (const auto& source : circuit.isrc)
        sources.push_back(source.dc);
    return sources;
}

// The other lane's rails start at this lane's own rest, or a slow release plays the difference for seconds.
static void restLinkRails(wdf::LiveWDFDocument& lane, const std::vector<std::string>& drives, auto&& circuitOf, double fs, bool gridCurrent) {
    try {
        const auto drawn = circuitOf();
        wdf::Engine engine(drawn, fs, gridCurrent);
        const auto& nodes = engine.step(restSources(drawn));
        for (size_t k = 0; k < drives.size(); ++k)
            std::ranges::find(lane.components, "LINK_" + std::to_string(k), &wdf::SchematicComponent::id)->values["dc"]
                = nodes[static_cast<size_t>(engine.nodeIndex(drives[k]))];
    } catch (const std::exception&) { // building the lane says why
    }
}

// Lanes that trade voltages a sample late play only where the two do a quarter less counted work than the joint circuit, which is exact.
bool LiveWDFPluginProcessor::lanesSaveWork(wdf::LiveWDFDocument lane, const wdf::LiveWDFDocument& drawn, const wdf::LiveWDFDocument& joint,
                                           const std::vector<std::string>& drives) const {
    static std::mutex mutex;
    static std::map<std::string, bool> known;
    const auto key = wdf::playbackCacheKey(lane, {});
    if (const std::lock_guard lock(mutex); known.contains(key))
        return known.at(key);
    // At the drawn knobs and one rate, so a unit sounds the same wherever and however it loads.
    constexpr double fs = 48000.;
    restLinkRails(lane, drives, [&] { return wdf::circuitWithPortImpedances(drawn); }, fs, true);
    const auto work = [&](const wdf::LiveWDFDocument& doc) {
        const auto circuit = wdf::circuitWithPortImpedances(doc);
        auto sources = restSources(circuit);
        std::vector<size_t> inputs;
        for (const bool right : {false, true})
            if (const auto at = static_cast<size_t>(std::ranges::find(circuit.src, doc.inputId(right), &wdf::Src::name) - circuit.src.begin());
                at < circuit.src.size() && (inputs.empty() || at != inputs.front()))
                inputs.push_back(at);
        wdf::Engine engine(circuit, fs, true);
        std::vector<size_t> rails; // both lanes hear the same here, so a lane's own drive is the other's
        std::vector<int> nodes;
        for (size_t k = 0; k < drives.size(); ++k)
            if (const auto at = std::ranges::find(circuit.src, "LINK_" + std::to_string(k), &wdf::Src::name); at != circuit.src.end())
                rails.push_back(at - circuit.src.begin()), nodes.push_back(engine.nodeIndex(drives[k]));
        if (rails.empty())
            nodes.push_back(engine.nodeIndex(doc.outputNet(true)));
        SettledTransfer ready(0, circuit, std::nullopt);
        ready.compilePreview = true;
        if (engine.captureLiveTransferSetup(ready.left, true) && engine.captureLiveTransferSetup(ready.right, true)) {
            buildSettledTransfer(ready, inputs.front(), engine.nodeIndex(doc.outputNet()), true, false, doc.previewPeakVolts(), false, nodes);
            engine.installLiveTransferSetup(ready.left);
        }
        engine.useRoutes(wdf::route::Mode::previewLive);
        engine.capSolve(true);
        const auto before = engine.work();
        for (int i = 0; i < 4800; ++i) {
            wdf::leaveStoppedBuild();
            for (const auto at : inputs)
                sources[at] = .5 * std::sin(2. * juce::MathConstants<double>::pi * 1000. * i / fs);
            const auto& volts = engine.step(sources, wdf::Engine::kDefaultMaxIterations, doc.previewTolerance(wdf::Engine::kPreviewTolerance));
            for (size_t k = 0; k < rails.size(); ++k)
                sources[rails[k]] = volts[static_cast<size_t>(nodes[k])];
        }
        return engine.work() - before;
    };
    try {
        const auto apart = 2 * work(lane), together = work(joint);
        if (std::getenv("LIVEWDF_ROUTE_WHY"))
            std::fprintf(stderr, "linked lanes: work %.3f of the joint circuit\n", static_cast<double>(apart) / static_cast<double>(together));
        const std::lock_guard lock(mutex);
        return known[key] = 4 * apart < 3 * together;
    } catch (const std::exception& e) {
        if (std::getenv("LIVEWDF_ROUTE_WHY"))
            std::fprintf(stderr, "linked lanes: declined: %s\n", e.what());
        return false;
    }
}

bool LiveWDFPluginProcessor::unitSolves(const wdf::Unit& unit) const {
    const auto doc = getDocumentSnapshot();
    const double fs = sampleRate_ * kOversamplingFactors[static_cast<size_t>(std::clamp(attemptedOversamplingChoice_, 0, 5))];
    std::array<double, numPorts> portPositions{};
    for (size_t i = 0; i < numPorts; ++i)
        portPositions[i] = ports_[i].parameter != nullptr ? ports_[i].parameter->load(std::memory_order_relaxed) : 0.;
    try {
        // Seeded from the drawn device, as a load seeds it.
        const wdf::Engine seed(unitCircuit(doc, {}, fs, portPositions, nullptr), fs, attemptedGridCurrent_);
        const wdf::Engine engine(unitCircuit(doc, unit, fs, portPositions, nullptr), fs, attemptedGridCurrent_);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

void LiveWDFPluginProcessor::buildEngineFromDoc(const wdf::LiveWDFDocument& doc, double fs,
                                               const std::array<double, numPorts>& portPositions,
                                               std::array<std::string, numPorts>& fixtureNames,
                                               std::unique_ptr<wdf::Engine>& left,
                                               std::unique_ptr<wdf::Engine>& right,
                                               int& inSrcIdx, int& outIdx, double& outputBias,
                                               std::vector<double>& baseSources,
                                               std::vector<AcSource>& acSourcesOut,
                                               wdf::Circuit& settledControlCircuit,
                                               std::optional<bool>& previewPentodePairs,
                                               std::optional<wdf::Circuit>* settledRightCircuit, bool engines) {
    // **A document can be rejected before there is an engine.** `toCircuit`
    // throws for a rail wired to ground, for example, and that is a drawing
    // error the user can fix -- not a reason to take the plugin down. The
    // engine construction below already reports its own failures; this catch
    // covers the conversion that happens first.
    wdf::Circuit c;
    std::optional<wdf::Circuit> cRight;
    try {
        // The units' values reach every engine built here; the Lites and the kept document stay the drawn device.
        const auto circuitFor = [&](const wdf::Unit& unit) {
            auto built = unitCircuit(doc, unit, fs, portPositions, &fixtureNames);
            modeTerms_ = modeTerms_ || built.hasClassABOutputs();
            return built;
        };
        c = circuitFor(playingUnits_[0]);
        if (unitsDiffer(playingUnits_))
            cRight = circuitFor(playingUnits_[1]);
        // A unit's DC solve starts from the drawn device's answer; from zero some units find none (BF-2 unit 2 in Preview).
        if (!playingUnits_[0].ideal() || !playingUnits_[1].ideal())
            wdf::Engine(circuitFor({}), fs, attemptedGridCurrent_);
        // The Input terminal converts to a source named after itself; an instrument has none.
        inSrcIdx = doc.instrument ? -1 : static_cast<int>(std::ranges::find(c.src, doc.inputId(), &wdf::Src::name) - c.src.begin());
        if (inSrcIdx == static_cast<int>(c.src.size()))
            throw std::runtime_error("the sheet has no Input terminal");
    } catch (const std::exception& e) {
        left.reset();
        right.reset();
        inSrcIdx = -1;
        outIdx = -1;
        baseSources.clear();
        acSourcesOut.clear();
        lastError_ = describeRejection(doc, e.what());
        return;
    } catch (...) {
        left.reset();
        right.reset();
        inSrcIdx = -1;
        outIdx = -1;
        baseSources.clear();
        acSourcesOut.clear();
        lastError_ = "circuit rejected (unknown error)";
        return;
    }

    baseSources.resize(c.src.size());
    for (size_t i = 0; i < c.src.size(); ++i) {
        baseSources[i] = c.src[i].dc;
    }
    for (const auto& source : c.isrc)
        baseSources.push_back(source.dc);

    // The AC sources: those with an amplitude *and* a frequency. The plugin
    // generates their sine itself, because a host's audio is not a sine wave
    // and the engine drives sources with values the caller supplies.
    //
    // The settings come from the *document*, in the order `toCircuit` creates
    // the sources: the frequency is the signal's, not the network's, and the
    // compiled circuit stays a topology description (see `format/AcSource.h`).
    acSourcesOut.clear();
    {
        const auto settings = doc.sourceAcSettings(c);
        for (size_t i = 0; i < settings.size(); ++i) {
            if (settings[i].ac == 0.0 || settings[i].freq == 0.0)
                continue;
            acSourcesOut.push_back({static_cast<int>(i), settings[i].ac, settings[i].freq});
        }
    }

    const bool hasAcSupply = doc.hasAcPowerSupply();
    const auto build = [&](wdf::Circuit& circuit, const wdf::Circuit& rightCircuit) {
        if (engines) {
            left = std::make_unique<wdf::Engine>(circuit, fs, attemptedGridCurrent_);
            right = std::make_unique<wdf::Engine>(rightCircuit, fs, attemptedGridCurrent_);
            outIdx = left->nodeIndex(doc.outputNet());
        } else if (const auto compiled = wdf::compile(wdf::foldDiodeStacks(circuit), {}); compiled.index.contains(doc.outputNet())) {
            outIdx = compiled.index.at(doc.outputNet()); // the node an engine would number, for the derived filters
        }
        // Precharge a modeled mains supply off the audio thread, ending at the first playback phase.
        outputBias = 0.;
        auto startupSources = baseSources;
        const int warmup = hasAcSupply ? static_cast<int>(fs / 4.) : 64;
        for (int p = -warmup; left && p < 0; ++p) {
            wdf::leaveStoppedBuild();
            if (hasAcSupply) {
                for (const auto& source : acSourcesOut) {
                    const auto index = static_cast<size_t>(source.index);
                    startupSources[index] = wdf::sourceValueAt(baseSources[index], source.ac, source.freq, fs, p);
                }
            }
            const auto& nodes = left->step(startupSources);
            right->step(startupSources);
            if (outIdx >= 0)
                outputBias = nodes[static_cast<size_t>(outIdx)];
        }
        settledControlCircuit = std::move(circuit);
        if (settledRightCircuit)
            *settledRightCircuit = cRight ? std::optional(rightCircuit) : std::nullopt;
    };
    // Parallel triode sections are one tube in Preview only, so a sheet that has them reloads when the mode changes.
    const char* fold = std::getenv("LIVEWDF_TUBE_GROUPS");
    for (auto* circuit : {&c, cRight ? &*cRight : nullptr})
        if (auto folded = circuit ? *circuit : wdf::Circuit{}; (!fold || *fold != '0') && wdf::foldParallelTriodes(folded) != 0) {
            foldedTriodes_ = compiledPreviewRequested();
            if (*foldedTriodes_)
                *circuit = std::move(folded);
        }
    if (c.pent.size() >= 2) {
        std::vector<std::size_t> varyingSources;
        if (inSrcIdx >= 0)
            varyingSources.push_back(static_cast<std::size_t>(inSrcIdx));
        for (const auto& source : acSourcesOut)
            varyingSources.push_back(static_cast<std::size_t>(source.index));
        for (const wdf::MidiCv cv(doc, c.src, fs); const auto& port : cv.ports())
            varyingSources.push_back(port.source);
        try {
            auto reduced = c;
            auto reducedRight = cRight.value_or(c);
            if (wdf::collapseMatchedPentodes(reduced, varyingSources) != 0
                && (!cRight || wdf::collapseMatchedPentodes(reducedRight, varyingSources) != 0)) {
                build(reduced, cRight ? reducedRight : reduced);
                if (outIdx >= 0) {
                    previewPentodePairs = true;
                    return;
                }
                previewPentodePairs.reset();
            }
        } catch (...) {
            previewPentodePairs.reset();
        }
    }

    try {
        build(c, cRight ? *cRight : c);
    } catch (const std::exception& e) {
        left.reset();
        right.reset();
        outIdx = -1;

        // **Say what is wrong, in the user's words.** The engine's message is
        // true and useless ("singular linear network"); the drawing's own
        // answer is "a part is joined to nothing", and that is a thing the
        // user can go and fix.
        lastError_ = describeRejection(doc, e.what());
    } catch (...) {
        left.reset();
        right.reset();
        outIdx = -1;
        lastError_ = "circuit rejected (unknown error)";
    }
}

static std::vector<double> readTune(const juce::File& file) {
    std::istringstream in(file.loadFileAsString().toStdString());
    return {std::istream_iterator<double>(in), {}};
}

// The 64 last played stay, so rolling units does not grow the folder.
static void keepTune(const juce::File& file, const std::vector<double>& values) {
    static std::mutex mutex; // a file deleted while another tune sorts them changes its date
    const std::lock_guard lock(mutex);
    std::ostringstream out;
    out.precision(17);
    for (const double value : values)
        out << value << ' ';
    file.create();
    file.replaceWithText(out.str());
    auto kept = file.getParentDirectory().findChildFiles(juce::File::findFiles, false, "*.tune");
    std::ranges::sort(kept, std::greater<>(), &juce::File::getLastModificationTime);
    for (int i = 64; i < kept.size(); ++i)
        kept[i].deleteFile();
}

// A unit other than Ideal plays its Lite tuned to its own Full: at once when that unit was tuned before, else after the chain's
// worker has stepped it towards renders of the unit at the knobs, while the Lite plays. A lane per differing unit in stereo.
std::array<std::string, 4> LiveWDFPluginProcessor::tuneUnitLites(const wdf::LiveWDFDocument& doc, const std::vector<wdf::LiveControlGroup>& groups,
        const std::array<SuperSimplePowerAmp*, 4>& models, const std::array<const wdf::ProfileSection*, 2>& found,
        const std::array<std::string, 2>& shippedJson, std::array<bool, 2> plays,
        const std::array<const std::vector<std::pair<int, const std::atomic<float>*>>*, 2>& knobs) {
    constexpr int steps = 100;
    const bool stereo = *apvts_.getRawParameterValue("stereo") > 0.5f;
    std::array<std::string, 4> keys;
    auto& shared = *unitTunes_;
    const std::lock_guard lock(shared.mutex);
    auto knobbed = doc;
    for (size_t group = 0; group < std::min<size_t>(kMaxPotKnobs, groups.size()); ++group)
        for (const auto& member : groups[group].members)
            if (const auto part = std::ranges::find(knobbed.components, member.id, &wdf::SchematicComponent::id); part != knobbed.components.end())
                part->values["pos"] = knobParameters().getRawParameterValue(potParameterId(static_cast<int>(group)))->load();
    for (size_t i = 0; i < keys.size(); ++i) {
        const auto* section = found[i / 2];
        const auto& unit = playingUnits_[stereo ? i % 2 : 0];
        if (models[i] == nullptr || section == nullptr || unit.ideal())
            continue;
        const auto& key = keys[i] = doc.name + "/" + section->type + "/" + unit.toJson();
        const auto running = shared.running.find(key);
        const auto known = shared.values.find(key);
        juce::File file;
        std::vector<double> kept;
        if (known == shared.values.end()) {
            auto sheet = wdf::withUnit(doc, unit);
            for (auto& part : sheet.components) {
                if (!wdf::isTrimmer(part))
                    part.values.erase("pos"); // a tuned unit is not tuned again for a knob, but a trimmer is part of the unit
                part.properties.erase("drawnSelect"); // as eqSheet
            }
            file = shared.folder.getChildFile(juce::String::toHexString(static_cast<juce::int64>(wdf::unit_draw::fnv1a(std::to_string(UnitTunes::version)
                + section->type + std::to_string(sampleRate_) + shippedJson[i / 2] + sheet.toJson()))) + ".tune");
            kept = readTune(file);
        }
        if (known != shared.values.end()) {
            LiteAdapt::apply(*models[i], known->second);
        } else if (LiteAdapt::apply(*models[i], kept)) {
            shared.values[key] = std::move(kept);
            file.setLastModificationTime(juce::Time::getCurrentTime());
        } else if (plays[i / 2] && (running == shared.running.end() || *running->second)) {
            std::vector<std::pair<int, float>> positions;
            for (const auto& [index, position] : *knobs[i / 2])
                positions.emplace_back(index, position->load(std::memory_order_relaxed));
            auto cancel = shared.running[key] = std::make_shared<std::atomic<bool>>(false);
            (host_ ? host_ : this)->tuneWorker_.run([shared = unitTunes_, key, file, cancel, positions, type = section->type,
                                                    shipped = std::make_shared<SuperSimplePowerAmp>(*models[i]), unitDoc = wdf::withUnit(knobbed, unit)] {
                auto tuner = std::make_unique<LiteAdapt>();
                tuner->load(*shipped);
                for (const auto& [index, position] : positions)
                    tuner->setKnob(index, position);
                litefit::Pool pool;
                const bool tuned = !tuner->values().empty() && litefit::renderAtKnobs(unitDoc, type, {}, {}, false, *cancel, pool) && !*cancel;
                std::vector<double> values;
                if (tuned) {
                    tuner->tune(pool.input.data(), pool.target.data(), pool.length, pool.pieces(), steps);
                    values = tuner->values();
                    keepTune(file, values);
                }
                const std::lock_guard lock(shared->mutex);
                if (tuned)
                    shared->values[key] = std::move(values);
                if (const auto it = shared->running.find(key); it != shared->running.end() && it->second == cancel)
                    shared->running.erase(it);
                shared->finished = true;
            });
        }
    }
    // The latest roll wins: a unit no Lite plays any more stops tuning.
    for (const auto& [key, cancel] : shared.running)
        if (std::ranges::find(keys, key) == keys.end())
            *cancel = true;
    return keys;
}

std::pair<bool, bool> LiveWDFPluginProcessor::unitLites() const {
    const std::lock_guard lock(unitTunes_->mutex);
    bool tuning = false, tuned = false, shipped = false;
    for (const auto& key : tuneKeys_) {
        tuning |= unitTunes_->running.contains(key);
        (unitTunes_->values.contains(key) ? tuned : shipped) |= !key.empty();
    }
    return {tuning, tuned && !shipped};
}

LiveWDFPluginProcessor::LiteChoice LiveWDFPluginProcessor::chooseLites(const wdf::LiveWDFDocument& doc, const std::vector<wdf::ProfileSection>& sections,
    std::vector<wdf::ProfileSection>::const_iterator tremoloSection, const std::vector<wdf::LiveControlGroup>& groups, AmpSection section,
    bool hasPowerAmp, bool initializePotParameters) {
    // A model prepared for other parts or values is stale, and the device plays Full.
    auto light = std::make_unique<SectionModel>();
    auto& newLight = *light;
    const wdf::ProfileSection* lightSection = playingSection(doc, sections);
    // A pedal's eq or drive section is the whole device, so its fitted profile plays where a preamp Lite does.
    const bool device = !hasPowerAmp && lightSection != nullptr && (lightSection->type == "eq" || lightSection->type == "drive");
    const auto preampSection = device ? sections.begin()
        : std::ranges::find(sections, "preamp", &wdf::ProfileSection::type);
    auto lightJson = modelJson(lightSection);
    const auto preampJson = modelJson(preampSection == sections.end() ? nullptr : &*preampSection);
    throwLites_.clear();
    for (const auto& variant : doc.profileSections)
        if (device && preampSection != sections.end() && variant.type == preampSection->type
            && std::ranges::any_of(doc.profileSections, [](const auto& section) { return !section.when.empty(); }))
            throwLites_[variant.modelFile] = modelJson(&variant);
    voiceLites_.clear();
    for (const auto& variant : doc.profileSections)
        if (variant.type == "voice" && (variant.fingerprint.empty() || variant.fingerprint == doc.sectionFingerprint(variant)))
            voiceLites_[variant.id] = modelJson(&variant);
    liteSwitch_ = liteSwitches[lightSection == nullptr ? 1 : lightSection->type == "eq" ? 2
                               : lightSection->type == "dynamics" ? 3 : lightSection->type == "drive" ? 4
                               : lightSection->type == "modulation" ? 5 : 1];
    attemptedSplit_ = requestedSplit(chainOrder(), hasPowerAmp && section == AmpSection::both);
    attemptedPowerAmpProfile_ = liteRequested(liteSwitch_);
    attemptedPreampLite_ = preampLiteChoice();
    // An amp with nothing in its loop plays its whole-amp Lite, where it has one, in place of its preamp and power Lites.
    const auto whole = std::ranges::find(sections, "amp", &wdf::ProfileSection::type);
    const bool wholeLite = whole != sections.end() && section == AmpSection::both && attemptedSplit_ == Split::none && attemptedPowerAmpProfile_
        && attemptedPreampLite_ && tremoloSection == sections.end() && doc.sectionSwitchedAsFitted(*whole) && !modelJson(&*whole).empty();
    if (wholeLite)
        lightSection = &*whole, lightJson = modelJson(lightSection);
    const bool fitted = lightSection != nullptr
        && (lightSection->fingerprint.empty() || lightSection->fingerprint == doc.sectionFingerprint(*lightSection));
    storeLiteFitted(doc, sections);
    const bool lightLoaded = fitted && !device && attemptedPowerAmpProfile_ && lightSection->type != "eq" && lightSection->type != "modulation"
        && lightSection->type != "voice"
        && (lightSection->type != "power-amp" || (section != AmpSection::preamp && doc.sectionSwitchedAsFitted(*lightSection)))
        && newLight.load(lightSection->type, lightJson, sampleRate_);
    const bool profileLoaded = lightLoaded && newLight.layers() != nullptr;
    if (profileLoaded)
        newLight.layers()->followFullScale(doc.outputFullScaleVolts());
    std::vector<std::pair<const std::atomic<float>*, float>> profileControlDefaults;
    std::vector<std::pair<int, const std::atomic<float>*>> lightKnobs;
    const auto knobOf = [&](const std::string& part) -> const std::atomic<float>* {
        for (int group = 0; group < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++group)
            if (std::ranges::find(groups[static_cast<size_t>(group)].members, part, &wdf::LiveControlMember::id) != groups[static_cast<size_t>(group)].members.end())
                return knobParameters().getRawParameterValue(potParameterId(group));
        return nullptr;
    };
    auto newTremolo = std::make_unique<TremoloLite>();
    if (tremoloSection == sections.end() || !newTremolo->load(doc, *tremoloSection, sampleRate_, knobOf))
        newTremolo.reset();
    for (int group = 0; group < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++group) {
        for (const auto& member : groups[static_cast<size_t>(group)].members) {
            const auto part = std::ranges::find(doc.components, member.id, &wdf::SchematicComponent::id);
            if (part == doc.components.end() || (!wholeLite && !part->properties.contains("powerAmp"))
                || (lightSection != nullptr && TremoloLite::covers(lightSection->tremolo, *part) && (tremoloSection == sections.end() || newTremolo)))
                continue;
            const auto position = part->values.find("pos");
            if (const int knob = newLight.knobIndex(groups[static_cast<size_t>(group)].name); knob >= 0)
                lightKnobs.emplace_back(knob, apvts_.getRawParameterValue("pot_" + juce::String(group)));
            else if (position != part->values.end() && !wholeLite)
                profileControlDefaults.emplace_back(apvts_.getRawParameterValue("pot_" + juce::String(group)), static_cast<float>(position->second));
            break;
        }
    }
    const bool profileActive = profileLoaded && (initializePotParameters
        || std::ranges::all_of(profileControlDefaults, [&](const auto& control) {
            return std::abs(control.first->load(std::memory_order_relaxed) - control.second) <= wdf::kLivePotStep * .5f;
        }));
    auto preamp = std::make_unique<SuperSimplePowerAmp>();
    auto& newPreamp = *preamp;
    std::vector<std::pair<int, const std::atomic<float>*>> preampKnobs;
    // A preamp Lite the player chose plays before the exact power amp, split at the cut as a loop splits it.
    const bool beforeExactPower = attemptedPreampLite_ == 2 && hasPowerAmp && section == AmpSection::both && !profileActive && slots_[chain::ampSlot];
    const bool preampChosen = device ? attemptedPowerAmpProfile_
        : attemptedPreampLite_ && (section == AmpSection::preamp || (section == AmpSection::both && profileActive && !wholeLite) || beforeExactPower);
    const bool preampLight = preampChosen && preampSection != sections.end()
        && (preampSection->fingerprint.empty() || preampSection->fingerprint == doc.sectionFingerprint(*preampSection))
        && doc.sectionSwitchedAsFitted(*preampSection) && (tremoloSection != preampSection || newTremolo)
        && newPreamp.load(preampJson, sampleRate_);
    newPreamp.followFullScale(doc.outputFullScaleVolts());
    newPreamp.gainScale_ *= static_cast<float>(doc.liteGain());
    for (int group = 0; preampLight && group < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++group)
        if (const int knob = newPreamp.knobIndex(groups[static_cast<size_t>(group)].name); knob >= 0)
            preampKnobs.emplace_back(knob, knobParameters().getRawParameterValue(potParameterId(group)));
    return {std::move(light), std::move(preamp), std::move(newTremolo), lightSection, preampSection, lightJson, preampJson, device, fitted, lightLoaded,
            profileLoaded, profileActive, std::move(profileControlDefaults), std::move(lightKnobs), std::move(preampKnobs),
            beforeExactPower, preampLight};
}

std::unique_ptr<LiveWDFPluginProcessor::Side> LiveWDFPluginProcessor::buildSide() {
    const auto& doc = currentDoc_;
    const bool hasPowerAmp = doc.preampTap() != nullptr;
    const auto section = hasPowerAmp ? static_cast<AmpSection>(std::lround(apvts_.getRawParameterValue("power_amp")->load(std::memory_order_relaxed)))
                                     : AmpSection::both;
    auto sections = doc.sections();
    std::erase_if(sections, [](const wdf::ProfileSection& found) { return found.detected; });
    wdf::LiveWDFDocument cut;
    std::string error;
    if (section == AmpSection::powerAmp || attemptedStereoLink_ || attemptedSplit_ == Split::loop || (loopSplit_ && !apart_) || (hasPowerAmp && !doc.makePreampDocument(cut, error))
        || std::ranges::any_of(sections, [&](const auto& found) {
               const auto sw = std::ranges::find(doc.components, found.tremolo.sw, &wdf::SchematicComponent::id);
               return sw != doc.components.end() && doc.partEnabled(*sw);
           }))
        return nullptr;
    const auto kept = std::tuple(attemptedPowerAmpProfile_, attemptedPreampLite_, attemptedSplit_);
    auto lites = chooseLites(doc, sections, sections.end(), wdf::potControlGroups(doc), section, hasPowerAmp, false);
    std::tie(attemptedPowerAmpProfile_, attemptedPreampLite_, attemptedSplit_) = kept;
    if (!(lites.preampLight && (lites.profileActive || !hasPowerAmp || section != AmpSection::both))
        && !(lites.profileActive && lites.lightSection->type == "amp"))
        return nullptr;
    const auto& played = hasPowerAmp ? cut : doc;
    return std::make_unique<Side>(Side{std::make_unique<SectionModel>(*lites.light), std::move(lites.light),
        std::make_unique<SuperSimplePowerAmp>(*lites.preamp), std::move(lites.preamp), std::move(lites.lightKnobs), std::move(lites.preampKnobs),
        lites.preampLight, lites.profileActive, !lites.preampLight, played.outputFullScaleVolts(), played.previewTrim()});
}

// The slot loaded as the pending switch asks, with the knobs and settings it plays now and Preview ready to play at once.
std::unique_ptr<LiveWDFPluginProcessor> LiveWDFPluginProcessor::buildCopy() {
    std::unique_ptr<LiveWDFPluginProcessor> copy(new LiveWDFPluginProcessor(host_, slotIndex_, false));
    copy->apvts_.replaceState(apvts_.copyState());
    copy->autoFull_.store(autoFull_.load(std::memory_order_relaxed), std::memory_order_relaxed);
    copy->handoverCopy_ = true;
    copy->feeds_.store(feeds_.load(std::memory_order_relaxed), std::memory_order_relaxed);
    copy->firstInChain_ = firstInChain_, copy->lastInChain_ = lastInChain_, copy->lineIn_ = lineIn_, copy->lineOut_ = lineOut_, copy->afterAmp_ = afterAmp_, copy->afterAmpVolts_ = afterAmpVolts_;
    copy->prepareToPlay(sampleRate_, samplesPerBlock_);
    copy->standby_ = std::exchange(standby_, {});
    return copy->loadCircuitDocument(currentDoc_, false, true) ? std::move(copy) : nullptr;
}

// Until it is chosen, a stereo bus plays stereo circuits when every loaded device is line level.
void LiveWDFPluginProcessor::defaultStereo(const wdf::LiveWDFDocument& doc) {
    auto& rig = host_ ? *host_ : *this;
    auto& stereo = *dynamic_cast<StereoCircuits*>(rig.apvts_.getParameter("stereo"));
    if (phoneSettings || stereo.chosen)
        return;
    bool line = rig.getMainBusNumOutputChannels() > 1 && isLineLevel(doc);
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (i == chain::ampSlot || rig.slots_[static_cast<size_t>(i)])
            if (auto& unit = rig.slot(i); &unit != this && unit.hasCircuit())
                line = line && unit.lineLevel_.load(std::memory_order_relaxed);
    if (stereo.get() != line) {
        stereo.setValueNotifyingHost(line ? 1.f : 0.f);
        stereo.chosen = false;
    }
    rig.syncSlotSettings();
}

bool LiveWDFPluginProcessor::loadCircuitDocument(const wdf::LiveWDFDocument& doc) {
    const std::lock_guard lock(loadMutex_);
    defaultStereo(doc);
    if (!loadCircuitDocument(doc, true))
        return false;
    // A host move not yet played was meant for the device this one replaces.
    for (auto* parameter : switchParams_)
        if (parameter)
            static_cast<SwitchThrow*>(parameter)->moved = false;
    if (cabinetFollowsSuggestion_)
        selectSuggestedCabinet();
    updateReportedLatency();
    return true;
}

static double drawnKnob(const wdf::LiveWDFDocument& doc, const wdf::LiveControlGroup& group);

bool LiveWDFPluginProcessor::loadCircuitDocument(const wdf::LiveWDFDocument& doc,
                                                 bool initializePotParameters, bool readyBeforeSwap) {
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    wdf::leaveStoppedBuild();
    {
        const std::lock_guard lock(unitsMutex_);
        playingUnits_ = units_;
        unitsChanged_ = false;
    }
    // Mono hears the left lane only, so both engines play its unit.
    unitsFolded_ = *apvts_.getRawParameterValue("stereo") <= 0.5f && unitsDiffer(playingUnits_);
    if (unitsFolded_)
        playingUnits_[1] = playingUnits_[0];
    unitsSplit_ = unitsDiffer(playingUnits_);
    unitsOffered_.store(!doc.tolerances.empty() || std::ranges::any_of(doc.components, [](const auto& part) {
        return part.properties.contains("tol");
    }));
    lastError_.clear();
    liveControlUpdateFailed_.store(false, std::memory_order_relaxed);
    buildStandby_ = {};
    const auto standby = std::exchange(standby_, {});
    if (standby)
        standby->cancelled = true;

    if (const auto dsp = doc.name == chain::leslie ? Dsp::leslie : doc.name == chain::noiseGate ? Dsp::gate
                         : doc.name == chain::namCapture ? Dsp::nam : doc.name == chain::digitalEcho ? Dsp::digitalEcho : doc.name == chain::tapeEcho ? Dsp::tapeEcho
                         : Dsp::none; dsp != Dsp::none) {
        auto groups = wdf::potControlGroups(doc);
        if (dsp >= Dsp::digitalEcho)
            outputEffects_.use();
        {
            const auto engineLock = std::unique_lock(engineMutex_);
            const std::lock_guard controlLock(controlMutex_);
            leslie_.prepare(sampleRate_);
            noiseGate_.prepare(sampleRate_);
            leftEngine_.reset();
            rightEngine_.reset();
            dropCurves();
            dynamicsCircuit_.store(false, std::memory_order_relaxed);
            liteFitted_.store(0);
            liteWhole_ = false;
            liteOnlySheet_.store(false, std::memory_order_relaxed);
            lfoEngine_.reset();
            lfoRight_.reset();
            if (dsp != Dsp::nam || dsp_.load(std::memory_order_relaxed) != Dsp::nam) {
                nam_.reset();
                namName_ = namHash_ = {};
                namStatus_.store(NamStatus::missing, std::memory_order_relaxed);
            }
            potGroupsInCircuit_.swap(groups);
            switchGroupsInCircuit_.clear();
            switchGroupStates_.clear();
            potTargets_.clear();
            switchTargets_.clear();
            potControlCount_ = 0;
            for (size_t i = 0; i < dspKnobs_.size(); ++i)
                dspKnobs_[i] = i < potGroupsInCircuit_.size() ? knobParameters().getRawParameterValue(potParameterId(static_cast<int>(i))) : nullptr;
            currentFile_ = juce::File();
            currentDoc_ = doc;
            inputVoltsPerFullScale_ = doc.inputVoltsPerFullScale();
            setCost(doc.name);
            processingLatencySamples_.store(nam_ ? nam_->latency() : 0, std::memory_order_relaxed);
            dsp_.store(dsp, std::memory_order_relaxed);
            ++snapshotLoads_;
            setHasCircuit(true);
        }
        if (initializePotParameters)
            syncPotParametersFromDocument(doc);
        return true;
    }

    const bool hasPowerAmp = doc.preampTap() != nullptr;
    const auto requestedSection = static_cast<AmpSection>(std::lround(
        apvts_.getRawParameterValue("power_amp")->load(std::memory_order_relaxed)));
    const auto section = hasPowerAmp ? requestedSection : AmpSection::both;
    // Record what this load tries before it can fail, so the timer tries a failing change once and not every tick.
    attemptedPowerAmpIn_ = powerAmpIn();
    attemptedGridCurrent_ = *apvts_.getRawParameterValue("grid_current") > 0.5f;
    attemptedStereoLink_ = *apvts_.getRawParameterValue("stereo") > 0.5f && doc.linkable();
    attemptedLinkLanes_ = linkLanesRequested();
    // A linked unit's knobs and switches move both lanes.
    const auto linkedDoc = attemptedStereoLink_ ? doc.linkedStereo() : wdf::LiveWDFDocument{};
    const auto& controlDoc = attemptedStereoLink_ ? linkedDoc : doc;
    attemptedProfileActive_ = powerAmpProfileControlsAtDefaults();
    if (mainsSupply_)
        mainsSupply_ = mainsSupplyRequested();
    foldedTriodes_.reset();
    // Detected sections have no prepared model yet.
    auto sections = doc.sections();
    std::erase_if(sections, [](const wdf::ProfileSection& found) { return found.detected; });
    const auto tremoloSection = std::ranges::find_if(std::as_const(sections), [&](const auto& found) {
        const auto sw = std::ranges::find(doc.components, found.tremolo.sw, &wdf::SchematicComponent::id);
        return sw != doc.components.end() && doc.partEnabled(*sw);
    });
    auto groups = wdf::potControlGroups(controlDoc);
    auto [light, preamp, newTremolo, lightSection, preampSection, lightJson, preampJson, device, fitted, lightLoaded, profileLoaded,
          profileActive, profileControlDefaults, lightKnobs, preampKnobs, beforeExactPower, preampLight]
        = chooseLites(doc, sections, tremoloSection, groups, section, hasPowerAmp, initializePotParameters);
    attemptedOversamplingChoice_ = effectiveOversamplingChoice(doc);
    auto& newLight = *light;
    // A block in the effects loop splits a coupled amp at the cut; the profile is fed from the cut anyway.
    bool loopSplit = false;
    if ((attemptedSplit_ != Split::none || preampLight) && hasPowerAmp && section == AmpSection::both && !profileActive) {
        auto& power = *slots_[chain::ampSlot];
        power.setUnits(playingUnits_[0], playingUnits_[1]);
        loopSplit = power.loadCircuitDocument(doc, initializePotParameters);
    }
    if (beforeExactPower && preampLight && !loopSplit)
        return false;
    wdf::LiveWDFDocument sectionDoc;
    if (section == AmpSection::preamp && !doc.makePreampDocument(sectionDoc, lastError_))
        return false;
    if (section == AmpSection::powerAmp && !doc.makePowerAmpDocument(sectionDoc, lastError_, !(host_ && slotIndex_ == chain::ampSlot && !(feeds_ & powerAmpInFeed))))
        return false;
    const bool cutReady = section == AmpSection::both && (profileActive || loopSplit);
    if (cutReady && !doc.makePreampDocument(sectionDoc, lastError_))
        return false;
    const bool eqLight = !hasPowerAmp && attemptedPowerAmpProfile_ && lightSection != nullptr && lightSection->type == "eq" && !preampLight;
    auto eqSeries = eqLight ? EqLight::seriesOpAmps(doc) : std::vector<std::string>{};
    // A dynamics device on Light drops its heavy sidechain circuit, and DynamicsLight drives the rail it leaves.
    constexpr auto dynamicsRail = "LIGHT_CONTROL";
    // A dynamics or modulation Lite stands in for some parts only: switches among them must sit at the fitted throws.
    auto switchGroups = wdf::switchControlGroups(controlDoc);
    std::vector<std::string> coveredSwitches;
    const auto switchLaw = [&](const DynamicsLight& laws, const wdf::LiveControlGroup& group) {
        const auto part = group.members.empty() ? doc.components.end() : std::ranges::find(doc.components, group.members.front().id, &wdf::SchematicComponent::id);
        return part == doc.components.end() ? -1 : laws.switchKnobIndex(group.name, wdf::switchResThrowCount(*part));
    };
    // A switch a dynamics law follows plays at every throw; only a Lite in parts reloads at the new one.
    const auto switchedAsFitted = [&](std::vector<std::string> parts, const DynamicsLight* laws = nullptr) {
        auto covered = *lightSection;
        covered.parts = parts;
        for (const auto& group : switchGroups) {
            const bool followed = laws != nullptr && switchLaw(*laws, group) >= 0;
            if (followed ? !laws->whole() : std::ranges::any_of(group.members, [&](const auto& member) {
                    const auto part = std::ranges::find(doc.components, member.id, &wdf::SchematicComponent::id);
                    return part != doc.components.end() && doc.inSection(*part, covered);
                }))
                coveredSwitches.push_back(group.name);
            if (followed)
                std::erase_if(parts, [&](const auto& id) { return std::ranges::find(group.members, id, &wdf::LiveControlMember::id) != group.members.end(); });
            // Which parts such a switch gates is the Lite's own business too, and so is a detector jack's: its detector takes the key itself.
            const auto part = std::ranges::find(doc.components, group.members.front().id, &wdf::SchematicComponent::id);
            const bool keys = laws != nullptr && part != doc.components.end() && (laws->whole() || wdf::switchResPosition(*part) == 0)
                && keysDetector(doc, group.name);
            if (keys || (followed && laws->whole()))
                covered.when[group.name] = -1;
        }
        covered.parts = std::move(parts);
        return doc.sectionSwitchedAsFitted(covered);
    };
    auto* newDynamics = lightLoaded && newLight.sidechain() != nullptr
        && switchedAsFitted(newLight.sidechain()->whole() ? lightSection->parts : newLight.sidechain()->removed, newLight.sidechain()) ? newLight.sidechain() : nullptr;
    const bool dynamicsWhole = newDynamics != nullptr && newDynamics->whole();
    const bool dynamicsLight = newDynamics != nullptr && !newDynamics->whole()
        && doc.makeDynamicsLightDocument(newDynamics->removed, newDynamics->controlPart, newDynamics->controlPin,
                                         newDynamics->quiescentVolts(), dynamicsRail, sectionDoc, lastError_);
    // An instrument with voice sets plays its shared parts in the engine and each set in the voice pool.
    wdf::LiveWDFDocument sharedDoc;
    std::vector<wdf::LiveWDFDocument> voiceDocs;
    if (doc.instrument && !doc.instrument->voices.empty() && !doc.makeVoiceDocuments(sharedDoc, voiceDocs, lastError_))
        return false;
    const auto& drawnPlayback = !voiceDocs.empty() ? sharedDoc
        : section == AmpSection::both && !profileActive && !loopSplit && !dynamicsLight ? doc : sectionDoc;
    std::vector<std::string> linkDrives;
    auto lane = attemptedStereoLink_ && attemptedLinkLanes_ && !dynamicsLight && !dynamicsWhole ? drawnPlayback.linkedLane(linkDrives) : std::nullopt;
    if (lane && !linkDrives.empty() && !lanesSaveWork(*lane, drawnPlayback, drawnPlayback.linkedStereo(), linkDrives))
        lane.reset(), linkDrives.clear();
    const bool joint = attemptedStereoLink_ && !lane;
    auto linkedPlayback = lane ? *std::move(lane) : joint ? drawnPlayback.linkedStereo() : wdf::LiveWDFDocument{};
    const auto& playbackDoc = attemptedStereoLink_ ? linkedPlayback : drawnPlayback;

    const int factor = kOversamplingFactors[static_cast<size_t>(std::clamp(attemptedOversamplingChoice_, 0, 5))];
    const bool halfBand = attemptedOversamplingChoice_ >= 4;
    const double effectiveFs = sampleRate_ * static_cast<double>(factor);

    std::unique_ptr<wdf::Engine> newLeft, newRight;
    int inSrcIdx = -1;
    int outIdx = -1;
    double outputBias = 0.;
    std::vector<double> baseSources;
    std::vector<AcSource> acSources;

    std::array<double, numPorts> portPositions{};
    std::array<std::string, numPorts> fixtureNames;
    std::array<std::optional<wdf::PortImpedanceRange>, numPorts> portRanges;
    for (size_t i = 0; i < numPorts; ++i) {
        portRanges[i] = wdf::portImpedanceRange(playbackDoc, i == 0);
        portPositions[i] = initializePotParameters
            ? (portRanges[i] ? portRanges[i]->defaultPosition : 0.)
            : ports_[i].parameter->load(std::memory_order_relaxed);
    }

    wdf::Circuit newSettledControlCircuit;
    std::optional<wdf::Circuit> newSettledRightCircuit;
    std::optional<bool> newPreviewPentodePairs;
    modeTerms_ = false;
    const bool newLiteOnly = (preampLight && (profileActive || !hasPowerAmp || section != AmpSection::both))
        || (profileActive && (section == AmpSection::powerAmp || lightSection->type == "amp"));
    // A send jack takes its signal from an engine's node.
    const bool sendJack = std::ranges::any_of(playbackDoc.components, [](const auto& part) { return part.type == "scope" && part.properties.contains("jack"); });
    const bool liteWhole = (newLiteOnly || dynamicsWhole) && !newTremolo && (!attemptedStereoLink_ || (dynamicsWhole && !sendJack));
    // An EQ's Lite needs its circuit only to be derived, so it holds no engine either.
    const bool eqWhole = eqLight && factor == 1 && !attemptedStereoLink_;
    bool liteAlone = (liteWhole || eqWhole) && liteByChoice();
    // A set with its own Lite feeds the shared parts, on their own Lite where the sheet has one; one Lite for every set is the whole device's.
    const bool setLites = doc.instrument && lightSection != nullptr && std::ranges::find(doc.instrument->voices, lightSection->id,
        &wdf::LiveWDFDocument::Instrument::Voices::out) != doc.instrument->voices.end();
    std::vector<VoicePool::Set> sets;
    if (!voiceDocs.empty()) {
        // When the VoiceLite is fitted and the user selected lite/auto, each voice is a cheap analytic copy.
        // Full mode still builds full WDF engine copies, as the user chose.
        // A set's own Lite is the voice section with its net's name; a section named otherwise serves every set.
        // A set without a playing Full loads its Lite whatever is chosen, so an export plays that too.
        const bool noFull = !doc.instrument->fullReady, voiceFitted = fitted && lightSection->type == "voice" && factor == 1;
        for (size_t k = 0; k < voiceDocs.size(); ++k) {
            std::unique_ptr<wdf::Engine> voiceEngine, unused;
            std::array<std::string, numPorts> voiceFixtures;
            int voiceIn = -1, voiceOut = -1;
            double voiceBias = 0.;
            std::vector<double> voiceSources;
            std::vector<AcSource> voiceAc;
            wdf::Circuit voiceControl;
            std::optional<bool> voicePairs;
            const auto& set = doc.instrument->voices[k];
            auto voiceJson = !voiceFitted ? std::string{} : setLites ? voiceLites_[set.out] : lightJson;
            livewdf::voicelite::Voice voice;
            if (!voice.load(voiceJson, effectiveFs))
                voiceJson.clear();
            const bool voiceLite = !voiceJson.empty() && (attemptedPowerAmpProfile_ || noFull);
            if (!voiceLite) {
                if (noFull) {
                    lastError_ = kFullRefused;
                    return false;
                }
                buildEngineFromDoc(voiceDocs[k], effectiveFs, portPositions, voiceFixtures, voiceEngine, unused, voiceIn, voiceOut, voiceBias,
                                   voiceSources, voiceAc, voiceControl, voicePairs);
                if (!voiceEngine || voiceOut < 0)
                    return false;
            }
            const double rest = voiceLite ? voice.output() : voiceBias;
            // The shared parts settle on the voices' rest, so a coupling capacitor behind them starts charged.
            std::ranges::find(sharedDoc.components, "VOICES_" + std::to_string(k), &wdf::SchematicComponent::id)->values["dc"] = rest * set.count;
            sets.push_back({std::move(voiceDocs[k]), std::move(voiceEngine), voiceLite ? std::move(voiceJson) : std::string{}, voice.cutoffLabel(),
                            voiceLite ? 0 : voiceOut, set, static_cast<float>(rest)});
        }
        // Lites bring their own noise, so with nothing else playing a drum machine's shared generator goes unheard.
        if (std::ranges::none_of(sets, [](const auto& set) { return set.engine != nullptr; })) {
            std::set<std::string> read;
            for (const auto& set : sets)
                if (set.liteJson.find("midi.shared") != std::string::npos)
                    read.insert(set.spec.in.begin(), set.spec.in.end());
            sharedDoc.keepHeardParts(std::move(read));
        }
    }
    if (!linkDrives.empty() && !liteAlone)
        restLinkRails(linkedPlayback, linkDrives, [&] { return unitCircuit(drawnPlayback, {}, effectiveFs, portPositions, nullptr); }, effectiveFs, attemptedGridCurrent_);
    const auto buildEngines = [&](bool engines) {
        buildEngineFromDoc(playbackDoc, effectiveFs, portPositions, fixtureNames, newLeft, newRight, inSrcIdx, outIdx, outputBias, baseSources,
                           acSources, newSettledControlCircuit, newPreviewPentodePairs, &newSettledRightCircuit, engines);
    };
    const bool offersStandby = !phoneSettings && !isNonRealtime() && compiledPreviewRequested() && !doc.instrument && playingUnits_[0].ideal() && playingUnits_[1].ideal();
    bool stoodBy = offersStandby && !liteAlone && !initializePotParameters && standby && standby->done.load(std::memory_order_acquire) && standby->left;
    buildEngines(!liteAlone && !stoodBy);
    const auto standbyKey = [&](const wdf::LiveWDFDocument& sheet, const auto& fixtures) {
        return std::hash<std::string>{}(wdf::playbackCacheKey(sheet, fixtures) + std::to_string(effectiveFs) + (attemptedGridCurrent_ ? "g" : ""));
    };
    if (stoodBy && standby->key == standbyKey(playbackDoc, fixtureNames))
        newLeft = std::move(standby->left), newRight = std::move(standby->right), outputBias = standby->bias;
    else if (std::exchange(stoodBy, false))
        buildEngines(true);

    const bool warpCorrected = factor == 1 && doc.oversampling > 1 && acSources.empty() && inSrcIdx >= 0 && outIdx >= 0;
    // The controls by their place in the circuit; without engines, as an engine numbers its folded one.
    const auto folded = newLeft ? wdf::Circuit{} : wdf::foldDiodeStacks(newSettledControlCircuit);
    const auto named = [](const auto& parts, const std::string& name) {
        const auto at = std::ranges::find_if(parts, [&](const auto& part) { return part.name == name; });
        return at == parts.end() ? -1 : static_cast<int>(at - parts.begin());
    };
    std::array<std::atomic<float>, kMaxPotKnobs + numPorts> knobs{};
    decltype(potControls_) newControls;
    std::vector<PotTarget> newPotTargets;
    std::vector<SwitchTarget> newSwitchTargets;
    std::vector<int> newSwitchStates(switchGroups.size());
    size_t controls = std::min<size_t>(kMaxPotKnobs, groups.size());
    for (size_t i = 0; i < controls; ++i) {
        knobs[i] = initializePotParameters ? static_cast<float>(drawnKnob(doc, groups[i])) : knobValues_[i]->load();
        newControls[i].knob = &knobs[i];
        for (const auto& member : groups[i].members) {
            const bool varRes = member.type == "varres";
            const int index = !newLeft ? varRes ? named(folded.varRes, member.id) : named(folded.pots, member.id)
                : varRes ? newLeft->varResIndexByName(member.id) : newLeft->potIndexByName(member.id);
            if (index >= 0)
                newPotTargets.push_back({static_cast<int>(i), index, varRes});
            if (const auto part = std::ranges::find(doc.components, member.id, &wdf::SchematicComponent::id);
                part != doc.components.end() && newControls[i].stops.empty())
                newControls[i].stops = wdf::potStops(*part);
        }
    }
    for (size_t i = 0; i < numPorts; ++i)
        if (!fixtureNames[i].empty()) {
            const int index = newLeft ? newLeft->varResIndexByName(fixtureNames[i]) : named(folded.varRes, fixtureNames[i]);
            if (index < 0)
                return false; // the sheet was rejected
            knobs[controls] = static_cast<float>(portPositions[i]);
            newControls[controls].knob = &knobs[controls];
            newControls[controls].impedance = &*portRanges[i];
            newPotTargets.push_back({static_cast<int>(controls++), index, true});
        }
    for (size_t i = 0; i < switchGroups.size(); ++i)
        for (const auto& member : switchGroups[i].members) {
            const auto comp = std::ranges::find(controlDoc.components, member.id, &wdf::SchematicComponent::id);
            if (comp == controlDoc.components.end())
                continue;
            // If a hand-edited file has members of one group disagreeing, the first member is the group's state.
            if (&member == &switchGroups[i].members.front())
                newSwitchStates[i] = wdf::switchResPosition(*comp);
            std::vector<int> resistors;
            for (int position = 0; position < wdf::switchResThrowCount(*comp); ++position) {
                const auto name = member.id + "_" + static_cast<char>('A' + wdf::switchResContact(*comp, position));
                resistors.push_back(newLeft ? newLeft->resIndexByName(name) : named(folded.res, name));
            }
            newSwitchTargets.push_back({i, std::move(resistors)});
        }
    KeptEq eqReady;
    bool eqPlays = false;
    // The shipped network is the drawn sheet's; another unit's values, a source or load, or an edited sheet make their own from the circuit.
    EqNetworks eqNetworks;
    std::string refused;
    if (auto shipped = eqLight && inSrcIdx >= 0 && outIdx >= 0 ? EqNetwork::load(lightJson) : std::nullopt) {
        if (shipped->fingerprint != doc.sectionFingerprint(*lightSection) || !shipped->sameTapers(newSettledControlCircuit) || !playingUnits_[0].ideal() || !playingUnits_[1].ideal()
            || !fixtureNames[0].empty() || !fixtureNames[1].empty())
            shipped = EqNetwork::of(newSettledControlCircuit, baseSources, static_cast<size_t>(inSrcIdx), outIdx, refused);
        if (shipped)
            eqNetworks[0] = std::make_shared<const EqNetwork>(*std::move(shipped));
        if (auto right = newSettledRightCircuit ? EqNetwork::of(*newSettledRightCircuit, baseSources, static_cast<size_t>(inSrcIdx), outIdx, refused) : std::nullopt)
            eqNetworks[1] = std::make_shared<const EqNetwork>(*std::move(right));
    }
    const auto newEqSheet = eqLight || warpCorrected ? eqSheet(doc, fixtureNames, eqLight, warpCorrected) : 0;
    // An EQ's Lite is there before its first block. Before the host prepares, nothing plays and the rate is not known yet.
    if (eqLight && acSources.empty() && inSrcIdx >= 0 && outIdx >= 0) {
        EqLight::Moves pots, varRes, resistors;
        eqReady.first = {newEqSheet, effectiveFs, controlMoves(newControls, newPotTargets, newSwitchTargets, newSwitchStates, pots, varRes, resistors)};
        eqReady.second = keptEq(eqReady.first);
        if (!eqReady.second && oversamplersPrepared_)
            eqReady = deriveEq(std::move(eqReady.first), newSettledControlCircuit, newSettledRightCircuit, pots, varRes, resistors, baseSources,
                               static_cast<size_t>(inSrcIdx), outIdx, eqSeries, eqNetworks, true, warpCorrected);
        eqPlays = !eqReady.second || (eqReady.second->model && (!eqReady.second->right || eqReady.second->right->model));
    }
    if (liteAlone && eqWhole && !eqPlays) {
        liteAlone = false;
        buildEngines(true);
    }
    if (!liteAlone && (!newLeft || !newRight)) {
        return false;
    }
    std::unique_ptr<VoicePool> newVoices;
    if (!sets.empty()) {
        newVoices = std::make_unique<VoicePool>(std::move(sets), playbackDoc.toCircuit().src, *newLeft, effectiveFs,
                                                 setLites && factor == 1 ? voiceLites_["shared"] : std::string{});
        newVoices->startHelpers(newVoices->lite() ? 0 : helperThreads());
    }
    int dynamicsControl = -1, dynamicsSense = -1, dynamicsSenseRight = -1;
    if (dynamicsLight) {
        const auto sources = playbackDoc.toCircuit().src;
        const auto rail = std::ranges::find(sources, dynamicsRail, &wdf::Src::name);
        const auto sense = std::ranges::find(playbackDoc.components, newDynamics->sensePart, &wdf::SchematicComponent::id);
        if (rail == sources.end() || sense == playbackDoc.components.end())
            return false;
        const auto& pins = livewdf::editor::partPins(*sense);
        const auto net = newDynamics->sensePin < static_cast<int>(pins.size())
            ? sense->pins.find(pins[static_cast<size_t>(newDynamics->sensePin)]) : sense->pins.end();
        if (net == sense->pins.end())
            return false;
        dynamicsControl = static_cast<int>(rail - sources.begin());
        dynamicsSense = newLeft->nodeIndex(net->second);
        if (const auto right = std::ranges::find(playbackDoc.components, sense->id + "_R", &wdf::SchematicComponent::id);
            attemptedStereoLink_ && right != playbackDoc.components.end())
            dynamicsSenseRight = newLeft->nodeIndex(right->pins.at(net->first));
    }
    std::vector<LiteSwitchKnob> liteSwitchKnobs;
    if (dynamicsLight || dynamicsWhole) {
        for (int group = 0; group < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++group)
            if (const int knob = newDynamics->knobIndex(groups[static_cast<size_t>(group)].name); knob >= 0)
                lightKnobs.emplace_back(knob, knobParameters().getRawParameterValue(potParameterId(group)));
        for (const auto& group : switchGroups)
            if (const int knob = switchLaw(*newDynamics, group); knob >= 0)
                if (const auto part = std::ranges::find(doc.components, group.members.front().id, &wdf::SchematicComponent::id); part != doc.components.end())
                    newDynamics->setKnob(knob, static_cast<float>(wdf::switchResPosition(*part)) / static_cast<float>(std::max(1, wdf::switchResThrowCount(*part) - 1)));
        for (int group = 0; newDynamics->whole() && group < static_cast<int>(switchGroups.size()); ++group)
            if (const int knob = switchLaw(*newDynamics, switchGroups[static_cast<size_t>(group)]); knob >= 0)
                liteSwitchKnobs.push_back({knob, group, newDynamics->controls[static_cast<size_t>(knob)].throws});
        newDynamics->prepare(newDynamics->whole() ? sampleRate_ : effectiveFs);
    }
    livewdf::voicelite::Voice newVoice;
    const bool voice = fitted && lightSection->type == "voice" && factor == 1 && (!newVoices || newVoices->lite())
        && (setLites ? newVoices && newVoices->whole() : newVoice.load(lightJson, sampleRate_));
    std::vector<double> voiceVolts(voice ? wdf::MidiCv::kMaxBlock : 0);
    ModulationLite newModulation;
    BbdLite newBbd;
    const bool bbd = fitted && lightSection->type == "modulation" && factor == 1 && newBbd.load(lightJson, playbackDoc.toCircuit(), sampleRate_);
    const auto& lfoParts = bbd ? newBbd.lfoParts : newModulation.lfoParts;
    const auto& lfoOutput = bbd ? newBbd.lfoOutput : newModulation.lfoOutput;
    std::unique_ptr<wdf::Engine> newLfo, newLfoRight;
    std::vector<double> lfoSources;
    std::vector<AcSource> lfoAc;
    int lfoOut = -1;
    std::vector<std::pair<size_t, size_t>> lfoCaps, lfoOpAmps;
    // The fit holds without oversampling and a Color switch, if it has one, with the fitted throws; anything else plays Full.
    if (fitted && lightSection->type == "modulation" && factor == 1 && (bbd || newModulation.load(lightJson, sampleRate_))
        && std::ranges::all_of(lfoParts, [&](const auto& id) {
               return std::ranges::find(playbackDoc.components, id, &wdf::SchematicComponent::id) != playbackDoc.components.end();
           })
        && (newModulation.colorSwitch.empty() || std::ranges::any_of(playbackDoc.components, [&](const auto& part) {
               return part.id == newModulation.colorSwitch && wdf::switchResThrowCount(part) == ModulationLite::colors;
           }))
        && switchedAsFitted([&] {
               const auto color = std::ranges::find_if(switchGroups, [&](const auto& group) {
                   return std::ranges::find(group.members, newModulation.colorSwitch, &wdf::LiveControlMember::id) != group.members.end();
               });
               std::vector<std::string> modulated;
               for (const auto& part : doc.components)
                   if (std::ranges::find(lfoParts, part.id) == lfoParts.end()
                       && (color == switchGroups.end() || std::ranges::find(color->members, part.id, &wdf::LiveControlMember::id) == color->members.end()))
                       modulated.push_back(part.id);
               return modulated;
           }())) {
        auto cut = playbackDoc;
        std::erase_if(cut.components, [&](const auto& part) {  // a sheet loads only with its terminals
            return part.type != "in" && part.type != "out" && std::ranges::find(lfoParts, part.id) == lfoParts.end();
        });
        wdf::LiveWDFDocument lfoDoc;
        if (std::string error; wdf::LiveWDFDocument::fromJson(cut.toJson(), lfoDoc, error)) {
            std::array<std::string, numPorts> lfoFixtures;
            wdf::Circuit lfo;
            std::optional<bool> lfoPairs;
            int lfoIn = -1, lfoNoOut = -1;
            double lfoBias = 0.;
            const auto kept = lastError_;
            buildEngineFromDoc(lfoDoc, effectiveFs, portPositions, lfoFixtures, newLfo, newLfoRight, lfoIn, lfoNoOut, lfoBias, lfoSources, lfoAc,
                               lfo, lfoPairs);
            lastError_ = kept;
            const auto colon = lfoOutput.find(':');
            if (const auto output = std::ranges::find(lfoDoc.components, lfoOutput.substr(0, colon), &wdf::SchematicComponent::id);
                newLfo && output != lfoDoc.components.end())
                if (const auto pin = output->pins.find(lfoOutput.substr(colon + 1)); pin != output->pins.end())
                    lfoOut = newLfo->nodeIndex(pin->second);
            const auto full = playbackDoc.toCircuit();
            const auto pairs = [](const auto& from, const auto& to, auto& out) {
                for (size_t i = 0; i < from.size(); ++i)
                    if (const auto at = std::ranges::find(to, from[i].name, [](const auto& item) { return item.name; }); at != to.end())
                        out.emplace_back(i, static_cast<size_t>(at - to.begin()));
            };
            pairs(lfo.cap, full.cap, lfoCaps);
            pairs(lfo.opamp, full.opamp, lfoOpAmps);
            if (!bbd)
                newModulation.prepare(effectiveFs);
            for (int group = 0; group < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++group)
                for (const auto& member : groups[static_cast<size_t>(group)].members) {
                    newBbd.bindKnob(member.id, knobParameters().getRawParameterValue(potParameterId(group)));
                    newModulation.bindKnob(member.id, knobParameters().getRawParameterValue(potParameterId(group)));
                }
        }
        if (lfoOut < 0)
            newLfo.reset(), newLfoRight.reset();
    }
    int linkIn = -1, linkOut = -1;
    if (joint) {
        const auto sources = playbackDoc.toCircuit().src;
        linkIn = static_cast<int>(std::ranges::find(sources, playbackDoc.inputId(true), &wdf::Src::name) - sources.begin());
        linkOut = newLeft ? newLeft->nodeIndex(playbackDoc.outputNet(true)) : outIdx; // a Lite alone reads only that it is linked
    }
    std::array<int, kJacks> jackSources{inSrcIdx, -1, -1}, jackSourcesRight{-1, -1, -1};
    double dynamicsKey = 0.;
    if (const auto parts = jackParts(drawnPlayback, kJacks - 1); !parts.empty()) {
        const auto sources = playbackDoc.toCircuit().src;
        const auto source = [&](const std::string& id) {
            const auto at = std::ranges::find(sources, id, &wdf::Src::name);
            return at == sources.end() ? -1 : static_cast<int>(at - sources.begin());
        };
        for (size_t j = 0; j < parts.size(); ++j) {
            jackSources[j + 1] = source(parts[j]->id);
            jackSourcesRight[j + 1] = joint ? source(parts[j]->id + "_R") : -1;
            if (dynamicsWhole && isDetector(parts[j]))
                dynamicsKey = newDynamics->restSense();
        }
    }
    wdf::MidiCv midiCv(playbackDoc, playbackDoc.instrument ? playbackDoc.toCircuit().src : std::vector<wdf::Src>{}, sampleRate_);
    std::vector<RailFollow> railFollow;
    if (cutReady && profileActive) {
        const auto sources = sectionDoc.toCircuit().src;
        const double fullScale = doc.outputFullScaleVolts();
        for (const auto& part : sectionDoc.components)
            if (const auto k = part.values.find("voltsPerPower"); k != part.values.end())
                if (const auto rail = std::ranges::find(sources, part.id, &wdf::Src::name); rail != sources.end())
                    railFollow.push_back({static_cast<size_t>(rail - sources.begin()), rail->dc, k->second * fullScale * fullScale,
                                          part.values.at("sagAttack"), part.values.at("sagRelease"), part.values.at("sagSmoothing"), rail->dc, rail->dc});
    }
    // An Output that touches nothing has no voltage: say so instead of playing the dry input.
    if (outIdx < 0 && (section != AmpSection::both || playbackDoc.terminal("out"))) {
        lastError_ = section == AmpSection::preamp ? "The preamp output is not connected"
                   : section == AmpSection::powerAmp ? "The power amp output is not connected"
                                                     : "The Output is not connected to the circuit";
        return false;
    }
    // A document loaded from anywhere but a file has no file to reload. The
    // callers that *do* have a file set `currentFile_` again afterwards, so
    // this clearing is what makes the Reload button go dead for a circuit
    // restored from host state.
    currentFile_ = juce::File();

    ampSection_ = hasPowerAmp ? std::optional(section) : std::nullopt;
    if (hasPowerAmp && !host_)
        outputEffects_.use();
    previewPentodePairs_ = newPreviewPentodePairs;
    mainsSupply_ = playbackDoc.hasAcPowerSupply() || modeTerms_ ? std::optional(mainsSupplyRequested()) : std::nullopt;
    rejectedPortRequest_.reset();
    std::string settings;
    if (previewPentodePairs_.value_or(false))
        settings += "\npreview-pentode-pairs";
    if (foldedTriodes_.value_or(false))
        settings += "\npreview-triode-sections";
    if (mainsSupply_.value_or(MainsSupply::drawn) != MainsSupply::drawn)
        settings += mainsSupply_ == MainsSupply::stiff ? "\nmains-stiff" : "\nmains-dc-equivalent";
    cacheDocument_ = std::async(std::launch::deferred, [sheet = playbackDoc, fixtureNames, settings] {
        return wdf::playbackCacheKey(sheet, fixtureNames) + settings;
    }).share();
    settledControlCircuit_ = std::move(newSettledControlCircuit);
    settledRightCircuit_ = std::move(newSettledRightCircuit);
    // **A meter is a thing on the sheet**: `allProbes()` asks the drawing for
    // its scope parts, keyed by the net each one watches, which is how the
    // schematic canvas wants its voltages.
    std::vector<std::pair<std::string, int>> probeNodes;
    for (const auto& probe : playbackDoc.allProbes()) {
        const int idx = newLeft ? newLeft->nodeIndex(probe.second) : -1;
        if (idx >= 0)
            probeNodes.emplace_back(probe.second, idx);
    }

    const bool ownLane = !joint && !doc.instrument;
    std::vector<int> readNodes, linkNodes;
    std::vector<size_t> linkSources;
    std::vector<double> linkVolts;
    const auto laneSources = linkDrives.empty() ? std::vector<wdf::Src>{} : playbackDoc.toCircuit().src;
    for (size_t k = 0; newLeft && k < linkDrives.size(); ++k) {
        linkNodes.push_back(newLeft->nodeIndex(linkDrives[k]));
        linkSources.push_back(static_cast<size_t>(std::ranges::find(laneSources, "LINK_" + std::to_string(k), &wdf::Src::name) - laneSources.begin()));
        linkVolts.push_back(baseSources[linkSources.back()]);
    }
    readNodes = linkNodes;
    if (joint && newLeft)
        readNodes.push_back(linkOut);
    for (const auto& [net, node] : probeNodes)
        if (!doc.instrument && node != outIdx)
            readNodes.push_back(node);
    if (ownLane && !acSources.empty())
        readNodes.push_back(outIdx);  // the bipolar route plays the input alone, the junction state step any source
    const bool outputOnly = ownLane && readNodes.empty();
    for (const int node : {linkOut, dynamicsSense, dynamicsSenseRight})
        if (node >= 0)
            readNodes.push_back(node);
    // The new engines take the knobs and switch contacts before the swap, whose lock silences a block: setting the same
    // values again under it rebuilds nothing.
    for (size_t i = 0; i < controls; ++i)
        newControls[i].position.setCurrentAndTargetValue(stoodBy ? standby->knobs[i] : newControls[i].targetPosition());
    std::vector<std::pair<int, double>> pots, rheostats;
    const auto takeKnobs = [&] {
        pots.clear(), rheostats.clear();
        for (const auto& target : newPotTargets)
            (target.varRes ? rheostats : pots).emplace_back(target.index, newControls[static_cast<size_t>(target.group)].position.getCurrentValue());
    };
    takeKnobs();
    std::vector<std::string> contactNames;
    for (const auto& group : switchGroups)
        for (const auto& member : group.members)
            if (const auto part = std::ranges::find(controlDoc.components, member.id, &wdf::SchematicComponent::id); part != controlDoc.components.end())
                for (int position = 0; position < wdf::switchResThrowCount(*part); ++position)
                    contactNames.push_back(member.id + "_" + static_cast<char>('A' + wdf::switchResContact(*part, position)));
    const auto setControls = [contactNames](wdf::Engine& engine, const auto& potsTo, const auto& rheostatsTo) {
        engine.setParametersByIndex(potsTo, rheostatsTo, {});
        engine.prepareLiveControls();
        std::vector<int> contacts;
        for (const auto& name : contactNames)
            contacts.push_back(engine.resIndexByName(name));
        engine.addLiveResistors(contacts);
    };
    for (auto* engine : {newLeft.get(), newRight.get()})
        if (engine && !initializePotParameters)
            setControls(*engine, pots, rheostats);
    // The voices take them too, for routes compiled where the knobs stand.
    if (newVoices && !newVoices->lite()) {
        const auto position = [&](int group) { return newControls[static_cast<size_t>(group)].targetPosition(); };
        const auto throwOf = [&](int group) { return newSwitchStates[static_cast<size_t>(group)]; };
        for (int i = 0; i < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++i) {
            const auto& group = groups[static_cast<size_t>(i)];
            newVoices->setKnob(group.name, position(i));
            for (const auto& member : group.members)
                newVoices->mapControl(i, group.name, member.id, member.type == "varres");
        }
        for (int i = 0; i < static_cast<int>(switchGroups.size()); ++i) {
            const auto& group = switchGroups[static_cast<size_t>(i)];
            newVoices->setKnob(group.name, throwOf(i));
            for (const auto& member : group.members)
                if (const auto part = std::ranges::find(controlDoc.components, member.id, &wdf::SchematicComponent::id); part != controlDoc.components.end()) {
                    std::vector<std::string> contacts;
                    for (int at = 0; at < wdf::switchResThrowCount(*part); ++at)
                        contacts.push_back(member.id + "_" + static_cast<char>('A' + wdf::switchResContact(*part, at)));
                    newVoices->mapSwitch(i, contacts);
                }
        }
        newVoices->setControls(position, throwOf, true);
        newVoices->prepareRoutes();
    }
    // A switch that gates parts swaps in a circuit that plays at once: its knobs set and the settled transfer's plan and
    // Preview installed here, as the timer would install them ticks after the swap. The old circuit plays until the swap.
    // So does a rig built beside, whose Full would be silent until then with the old rig already faded.
    // A Lite that cannot play on beside Full while its plan is built plays until the swap, which then brings the plan.
    const bool byHand = !switchWaits() && !(hasPowerAmp && section == AmpSection::both), replacesLite = litePlaying() && !initializePotParameters && !copy_;
    const bool canPlayBeside = !side_ && !host_ && !isNonRealtime() && !initializePotParameters && (!loopSplit || attemptedSplit_ == Split::apart) && !loopSplit_
        && liteOnly() && !newLiteOnly && !tremolo_ && !newTremolo;
    readyBeforeSwap |= (host_ ? host_ : this)->quickRig_ || (replacesLite && (byHand || !canPlayBeside));
    const auto planner = [compile = compiledPreviewRequested(), pad = doc.allowPreviewInputPad](const wdf::LiveWDFDocument& sheet, const wdf::Circuit& control, const std::optional<wdf::Circuit>& rightControl, int input, int output) {
        return [=, peak = sheet.previewPeakVolts()](wdf::Engine& left, wdf::Engine& right, bool onlyOutput, const std::vector<int>& reads, bool& lamp) {
            SettledTransfer ready(0, control, rightControl);
            ready.compilePreview = compile;
            if (!left.captureLiveTransferSetup(ready.left, true) || !right.captureLiveTransferSetup(ready.right, true))
                return false;
            buildSettledTransfer(ready, static_cast<size_t>(input), output, true, onlyOutput, peak, pad, reads);
            lamp = ready.left.needsLampRefinement();
            return left.installLiveTransferSetup(ready.left) && right.installLiveTransferSetup(ready.right) && compile;
        };
    };
    bool previewReady = stoodBy, refineLamp = stoodBy && standby->refineLamp;
    if (readyBeforeSwap && newLeft && !stoodBy && !isNonRealtime() && inSrcIdx >= 0 && *apvts_.getRawParameterValue("solve_quality") > 0.5f)
        previewReady = planner(playbackDoc, settledControlCircuit_, settledRightCircuit_, inSrcIdx, outIdx)(*newLeft, *newRight, outputOnly, readNodes, refineLamp);
    const bool beside = canPlayBeside && !(byHand && previewReady), takesOver = replacesLite && !beside;
    // A whole amp's Full plays as two engines, which one standby is not.
    if (offersStandby && (liteWhole || eqWhole || dynamicsLight) && !(hasPowerAmp && section == AmpSection::both) && acSources.empty() && inSrcIdx >= 0 && !handoverCopy_) {
        // A Lite in parts solves a smaller sheet than Full does.
        const auto& full = dynamicsLight ? controlDoc : playbackDoc;
        auto control = settledControlCircuit_;
        auto rightControl = settledRightCircuit_;
        auto rest = baseSources;
        auto fixtures = fixtureNames;
        int in = inSrcIdx, out = outIdx;
        if (dynamicsLight) {
            std::unique_ptr<wdf::Engine> none, noneRight;
            double bias = 0.;
            std::vector<AcSource> ac;
            std::optional<bool> pairs;
            buildEngineFromDoc(full, effectiveFs, portPositions, fixtures, none, noneRight, in, out, bias, rest, ac, control, pairs, &rightControl, false);
        }
        std::vector<std::string> probes;
        for (const auto& probe : full.allProbes())
            probes.push_back(probe.second);
        std::vector<std::tuple<size_t, std::string, bool>> turned;
        size_t knob = std::min<size_t>(kMaxPotKnobs, groups.size());
        for (size_t i = 0; i < knob; ++i)
            for (const auto& member : groups[i].members)
                turned.emplace_back(i, member.id, member.type == "varres");
        for (const auto& fixture : fixtures)
            if (!fixture.empty())
                turned.emplace_back(knob++, fixture, true);
        buildStandby_ = [plan = planner(full, control, rightControl, in, out), setControls, probes, ownLane, turned, control, rightControl, rest, out,
                         key = standbyKey(full, fixtures), rate = effectiveFs, grid = attemptedGridCurrent_](Standby& to) {
            to.key = key;
            to.left = std::make_unique<wdf::Engine>(control, rate, grid), to.right = std::make_unique<wdf::Engine>(rightControl.value_or(control), rate, grid);
            for (int i = 0; i < 64; ++i)
                to.bias = to.left->step(rest)[static_cast<size_t>(out)], to.right->step(rest);
            std::vector<std::pair<int, double>> potsTo, rheostatsTo;
            for (const auto& [at, id, varRes] : turned)
                if (const int index = varRes ? to.left->varResIndexByName(id) : to.left->potIndexByName(id); index >= 0)
                    (varRes ? rheostatsTo : potsTo).emplace_back(index, to.knobs.at(at));
            setControls(*to.left, potsTo, rheostatsTo), setControls(*to.right, potsTo, rheostatsTo);
            std::vector<int> reads;
            for (const auto& net : probes)
                if (const int node = to.left->nodeIndex(net); ownLane && node >= 0 && node != out)
                    reads.push_back(node);
            if (!plan(*to.left, *to.right, ownLane && reads.empty(), reads, to.refineLamp))
                to.left.reset();
        };
    }

    // Wait for the workers and copy here, and destroy what the swap retires after the locks, so audio skips no block.
    eqJob_ = {};
    auto lightRight = std::make_unique<SectionModel>(newLight);
    auto preampRight = std::make_unique<SuperSimplePowerAmp>(*preamp);
    auto tuneKeys = tuneUnitLites(doc, groups, {newLight.layers(), lightRight->layers(), preamp.get(), preampRight.get()},
                                  {profileLoaded ? lightSection : nullptr, preampLight ? &*preampSection : nullptr}, {lightJson, preampJson}, {profileActive, preampLight},
                                  {&lightKnobs, &preampKnobs});
    auto playedDoc = doc;
    playedDoc.extra.erase("presets"); // the card reads them from the file; here every copy of the sheet would carry them
    auto modulationRight = newModulation;
    auto bbdRight = newBbd;
    // A switch to Lite plays on the Lites that ran beside; one to Full keeps the Lites heard beside it while Full warms up.
    const int sideState = sideState_.load(std::memory_order_relaxed);
    const bool carry = side_ && !initializePotParameters && (sideState == 1 || sideState == 6) && newLiteOnly && side_->preampOn == preampLight && side_->lightOn == profileActive;
    std::unique_ptr<Side> retired;
    auto side = beside ? std::make_unique<Side>() : nullptr;
    // Another device, rate or block size drops a switch's copy at once, and another device its side in the swap below.
    if (int state = sideState; copy_ && (initializePotParameters || copy_->sampleRate_ != sampleRate_ || copy_->samplesPerBlock_ != samplesPerBlock_)) {
        switchHandOver_ = false;
        if (state != 0 && state != 3)
            sideState_.compare_exchange_strong(state, 9, std::memory_order_relaxed);
    }
    if (side)
        side->preampOn = preampLight_, side->lightOn = powerAmpProfileActive_, side->whole = !preampLight_,
        side->volts = engineOutputFullScaleVolts_, side->trim = outputPreviewTrim_.load(std::memory_order_relaxed);
    const auto* tap = doc.preampTap();
    const bool lineLevel = isLineLevel(playbackDoc), dynamics = isDynamicsCategory(playbackDoc.category),
        eqSheet = juce::String(playbackDoc.category).containsIgnoreCase("eq");
    std::string gateThreshold;
    bool gate = false;
    if (const auto roles = playbackDoc.extra.find("roles"); roles != playbackDoc.extra.end()) {
        for (const auto& role : roles->second["dynamics"].arrVal)
            if (role["kind"].asString("") == "gate")
                gate = true, gateThreshold = role["threshold"].asString("");
    } else if (const auto title = juce::String(playbackDoc.name).toLowerCase(); title.contains("gate") || title.contains("suppress")) {
        gate = true;
        for (const auto& group : groups)
            if (juce::String(group.name).containsIgnoreCase("threshold"))
                gateThreshold = group.members.front().id;
    }
    // From rest a gate opens and a compressor sets its gain only once heard, so Full first plays what its Lite does, unheard, at the knobs' moves.
    std::array sources{baseSources, baseSources}, shadowLink{linkVolts, linkVolts};
    const double tolerance = playbackDoc.previewTolerance(wdf::Engine::kPreviewTolerance);
    const double level = engineOutputFullScaleVolts_ * outputPreviewTrim_.load(std::memory_order_relaxed) / (playbackDoc.outputFullScaleVolts() * playbackDoc.previewTrim());
    const std::function<void(const juce::AudioBuffer<float>&, double, double, double, bool)> fullShadow = [&](const juce::AudioBuffer<float>& in, double volts, double perVolt, double, bool stereo) {
        for (size_t i = 0; i < std::min<size_t>(kMaxPotKnobs, groups.size()); ++i)
            if (const double now = newControls[i].position.getCurrentValue(), to = newControls[i].targetPosition(knobValues_[i]->load()); now != to)
                newControls[i].position.setCurrentAndTargetValue(std::abs(to - now) < 1e-3 ? to : .5 * (now + to)), refineLamp = true; // plans again
        takeKnobs();
        newLeft->setLiveControls(pots, rheostats), newRight->setLiveControls(pots, rheostats);
        const auto play = [&](size_t lane) {
            auto& engine = lane ? *newRight : *newLeft;
            engine.useRoutes(wdf::route::Mode::previewLive);
            engine.capSolve(true), engine.capBlockWork(in.getNumSamples() * factor);
            for (int i = 0; i < in.getNumSamples() * factor; ++i) {
                for (const auto [source, ch] : {std::pair(linkIn, 1), std::pair(inSrcIdx, static_cast<int>(lane))})
                    if (source >= 0)
                        sources[lane][static_cast<size_t>(source)] = in.getSample(std::min(ch, in.getNumChannels() - 1), i / factor) * volts;
                const auto& nodes = engine.step(sources[lane], wdf::Engine::kDefaultMaxIterations, tolerance);
                if (i % factor == 0)
                    sideIn_.setSample(static_cast<int>(lane), i / factor, static_cast<float>(nodes[static_cast<size_t>(lane && linkOut >= 0 ? linkOut : outIdx)] * perVolt));
                for (size_t k = 0; k < linkNodes.size(); ++k)
                    shadowLink[lane][k] = nodes[static_cast<size_t>(linkNodes[k])];
            }
        };
        stereo ? rightWorker_.runBeside([&] { play(0); }, [&] { play(1); }) : play(0);
        // Beside the Lite a linked pair trades its drives once a block.
        for (size_t lane = 0; lane < 2; ++lane)
            for (size_t k = 0; k < linkNodes.size(); ++k)
                sources[lane][linkSources[k]] = shadowLink[1 - lane][k];
        if (!stereo)
            sideIn_.copyFrom(1, 0, sideIn_, 0, 0, in.getNumSamples());
    };
    const std::function<void(const juce::AudioBuffer<float>&, double, double, double, bool)> liteShadow = [&](const juce::AudioBuffer<float>& in, double, double, double gain, bool stereo) {
        const int frames = in.getNumSamples();
        for (int ch = 0; ch < 2; ++ch)
            sideIn_.copyFrom(ch, 0, in, std::min(ch, in.getNumChannels() - 1), 0, frames), sideIn_.applyGain(ch, 0, frames, static_cast<float>(gain));
        auto &left = *light->sidechain(), &right = *lightRight->sidechain();
        for (const auto& [knob, position] : lightKnobs)
            left.setKnob(knob, position->load()), right.setKnob(knob, position->load());
        if (stereo && !attemptedStereoLink_)
            left.processApart(sideIn_.getWritePointer(0), frames, right, sideIn_.getWritePointer(1));
        else
            left.processWhole(sideIn_.getWritePointer(0), frames, stereo ? &right : nullptr, stereo ? sideIn_.getWritePointer(1) : nullptr);
        if (!stereo)
            sideIn_.copyFrom(1, 0, sideIn_, 0, 0, frames);
    };
    const bool toLite = dynamicsWhole && !litePlaying() && leftEngine_ && !initializePotParameters && !copy_;
    if (((takesOver && previewReady) || toLite) && !side_ && !waitsForTails()) {
        takeOver_.filter = {}, takeOver_.power = {}, takeOver_.played = takeOver_.alike = 0, takeOver_.mix = 0.f, takeOver_.fades = factor == 1, takeOver_.done = false;
        takeOverLevel_ = level;
        shadow_.store(toLite ? &liteShadow : &fullShadow, std::memory_order_release);
    }
    for (int ms = 0; shadow_.load() && ms < 1000 && !takeOver_.done && !isNonRealtime() && (host_ ? host_ : this)->heard(); ++ms)
        juce::Thread::sleep(1);
    {
        const auto lock = std::unique_lock(engineMutex_);
        const bool shadowed = shadow_.exchange(nullptr) && takeOver_.played > 0;
        if (carry) {
            light.swap(side_->light), lightRight.swap(side_->lightRight), preamp.swap(side_->preamp), preampRight.swap(side_->preampRight);
            retired.swap(side_);
            sideState_.store(0, std::memory_order_relaxed);
        } else if ((initializePotParameters || (loopSplit && attemptedSplit_ == Split::loop)) && side_) {
            retired.swap(side_);
            sideState_.store(0, std::memory_order_relaxed);
        }
        captureState_.store(CaptureState::idle, std::memory_order_release);
        capture_.work.reset();
        observedTransferRevision_.reset();
        preparedTransferRevision_.reset();
        initialTransferPending_ = true;
        if (side)
            partLanes();
        leftEngine_.swap(newLeft);
        rightEngine_.swap(newRight);
        const std::lock_guard tailLock(tailMutex_);
        lightLeft_.swap(light);
        lightRight_.swap(lightRight);
        powerAmpProfileActive_ = attemptedProfileActive_ = profileActive;
        loopSplit_ = loopSplit;
        const bool wasApart = std::exchange(apart_, loopSplit && attemptedSplit_ == Split::apart);
        easeMix_.fill((wasApart || apart_) && !sideState && !side && heardGeneration_ != ~0ull && !initializePotParameters ? 1.f : 0.f);
        loopAtPreamp_ = section != AmpSection::powerAmp && (loopSplit || profileActive || !hasPowerAmp || section == AmpSection::preamp);
        powerAmpProfileAvailable_ = profileLoaded;
        powerAmpProfileControlDefaults_ = std::move(profileControlDefaults);
        liteSectionSwitches_ = attemptedPowerAmpProfile_ ? std::move(coveredSwitches) : std::vector<std::string>{};
        if (lightSection != nullptr && (lightSection->type == "power-amp" || lightSection->type == "amp") && attemptedPowerAmpProfile_)
            liteSectionSwitches_ = lightSection->switches;
        if (preampSection != sections.end() && (device ? attemptedPowerAmpProfile_ : attemptedPreampLite_))
            liteSectionSwitches_.insert(liteSectionSwitches_.end(), preampSection->switches.begin(), preampSection->switches.end());
        lightKnobs_.swap(lightKnobs);
        preampLeft_.swap(preamp);
        throwState_.store(0, std::memory_order_relaxed), throwFade_ = 0, throwLitePending_.clear();
        preampRight_.swap(preampRight);
        tuneKeys_.swap(tuneKeys);
        preampLight_ = preampLight;
        wholeLite_ = profileActive && lightSection != nullptr && lightSection->type == "amp";
        preampKnobs_.swap(preampKnobs);
        if (side) {
            side->light = std::move(light), side->lightRight = std::move(lightRight), side->lightKnobs = std::move(lightKnobs);
            side->preamp = std::move(preamp), side->preampRight = std::move(preampRight), side->preampKnobs = std::move(preampKnobs);
            side_ = std::move(side);
            sideMix_ = 1.f;
            sideLeft_.store(switchWaits() ? static_cast<int>(kSwitchWindow * sampleRate_) : 0, std::memory_order_relaxed);
            sideState_.store(1, std::memory_order_relaxed);
        }
        dynamicsControl_ = dynamicsControl;
        warpFollows_ = !unitsSplit_;
        rightFollowsLeft_ = !unitsSplit_ && !carry && !attemptedStereoLink_ && (dynamicsControl >= 0 || eqLight || newLiteOnly || dynamicsWhole);
        eqDerived_ = false;
        eqLeft_.clear();
        eqRight_.clear();
        warpLeft_.clear();
        warpRight_.clear();
        eqLight_ = eqLight && acSources.empty();
        warpCorrected_ = warpCorrected;
        warpRamp_ = -1;
        eqRate_ = effectiveFs;
        eqSeries_ = std::move(eqSeries);
        eqDerivedKey_.reset();
        eqMotions_.reset();
        eqSheet_ = newEqSheet;
        eqNetworks_ = std::move(eqNetworks);
        dynamicsSense_ = dynamicsSense;
        dynamicsSenseRight_ = dynamicsSenseRight;
        dynamicsWhole_ = dynamicsWhole;
        dynamicsKey_ = dynamicsKey;
        liteSwitchKnobs_.swap(liteSwitchKnobs);
        liteWhole_ = liteWhole || (eqWhole && eqLight_);
        liteOnlySheet_.store(doc.instrument && !doc.instrument->fullReady, std::memory_order_relaxed);
        if (fullRefused())
            lastError_ = kFullRefused;
        std::swap(modulation_, newModulation);
        std::swap(bbd_, newBbd);
        std::swap(modulationRight_, modulationRight);
        std::swap(bbdRight_, bbdRight);
        std::swap(voiceLite_, newVoice);
        voiceQuiet_ = sharedQuiet_ = 0, voiceSkipped_ = 0;
        voiceLoaded_ = voice;
        voiceVolts_.swap(voiceVolts);
        tremolo_.swap(newTremolo);
        lfoEngine_.swap(newLfo);
        lfoRight_.swap(newLfoRight);
        lfoSourcesRight_ = lfoSources;
        lfoSources_ = std::move(lfoSources);
        lfoBaseSources_ = lfoSources_;
        lfoAc_ = std::move(lfoAc);
        lfoOut_ = lfoOut;
        lfoCaps_ = std::move(lfoCaps);
        lfoOpAmps_ = std::move(lfoOpAmps);
        const double mix = (lfoEngine_ || voice) && attemptedPowerAmpProfile_ ? 1. : 0.;
        // A circuit just loaded starts settled from its DC point, so Full needs no warm-up and fades in at once.
        for (auto& lane : modulationLanes_)
            lane = {mix, lane.held, std::numeric_limits<int>::max(), false};
        railFollow_ = std::move(railFollow);
        railSum_ = 0.;
        railCount_ = 0;
        if (cutReady) {
            // The power stage loads the full circuit's tap unlike the preamp-only circuit the profile learned from.
            const auto loaded = tap->values.find("fullCircuitTapGain");
            cutTapGain_ = loaded != tap->values.end() ? loaded->second : 1.;
        }
        previewPrepared_ = previewReady;
        previewLinearRevision_ = leftEngine_ ? leftEngine_->linearRebuilds() : 0;
        previewControlRevision_ = refineLamp || !leftEngine_ ? -1 : leftEngine_->liveControlRevision();
        previewLoadOverruns_ = 0;
        outputOnlyPreviewAllowed_ = outputOnly;
        readNodes_.swap(readNodes);
        ++engineGeneration_;
        builtRate_ = sampleRate_;
        playedSinceBuild_ = shadowed;
        if (beside || (shadowed && takeOver_.mix >= 1.f))
            heardGeneration_ = engineGeneration_; // what plays now was already heard, so nothing to ease
        std::swap(currentDoc_, playedDoc);
        dsp_.store(Dsp::none, std::memory_order_relaxed);
        nam_.reset();
        setHasCircuit(true);
        inSourceIndex_ = inSrcIdx;
        jackSources_ = jackSources;
        jackSourcesRight_ = jackSourcesRight;
        std::swap(midiCv_, midiCv);
        std::swap(voices_, newVoices);
        smokeNote_ = std::getenv("LIVEWDF_SMOKE_NOTE") != nullptr;
        outNodeIndex_ = outIdx;
        linkNodes_.swap(linkNodes);
        linkSources_.swap(linkSources);
        linkVolts_ = linkNext_ = shadowLink;
        linkIn_ = linkIn;
        linkOut_ = linkOut;
        linkable_ = doc.linkable();
        sendNode_ = -1;
        for (const auto& part : playbackDoc.components)
            if (part.type == "scope" && part.properties.contains("jack") && leftEngine_)
                sendNode_ = leftEngine_->nodeIndex(playbackDoc.probeNetFor(part.id));
        sendDc_ = std::numeric_limits<double>::quiet_NaN();
        engineOutputFullScaleVolts_ = playbackDoc.outputFullScaleVolts();
        const auto* out = playbackDoc.terminal("out");
        makeupOffered_ = out && out->values.contains("offerLevelMatch") && out->values.at("offerLevelMatch") > 0.5;
        outputFullScaleVolts_.store(section == AmpSection::both && (profileActive || loopSplit) ? doc.outputFullScaleVolts()
                                                  : engineOutputFullScaleVolts_, std::memory_order_relaxed);
        outputPreviewTrim_.store(playbackDoc.previewTrim(), std::memory_order_relaxed);
        previewTolerance_.store(playbackDoc.previewTolerance(wdf::Engine::kPreviewTolerance), std::memory_order_relaxed);
        outputAtSpeakerLevel_.store(hasPowerAmp && section != AmpSection::preamp, std::memory_order_relaxed);
        previewPadScale_ = playbackDoc.validPreviewPadDb(playbackDoc.previewPadDb)
            ? juce::Decibels::decibelsToGain(-playbackDoc.previewPadDb) : 1.;
        previewPadOutputBias_ = liteAlone && eqReady.second ? eqReady.second->model->outputDc : outputBias;
        auto* pad = apvts_.getParameter("preview_pad");
        if ((initializePotParameters || previewPadScale_ == 1.) && pad->getValue() > 0.5f)
            pad->setValueNotifyingHost(0.f);
        previewPadGain_.reset(sampleRate_, .015);
        previewPadGain_.setCurrentAndTargetValue(compiledPreviewRequested() && pad->getValue() > 0.5f
                                                 ? previewPadScale_ : 1.);
        inputVoltsPerFullScale_ = playbackDoc.inputVoltsPerFullScale();
        lineLevel_.store(lineLevel, std::memory_order_relaxed);
        dynamicsCircuit_.store(dynamics, std::memory_order_relaxed);
        dropCurves();
        eqCircuit_.store(eqSheet, std::memory_order_relaxed);
        if (fitted && lightSection->type == "dynamics" && lightJson.find("\"whole\"") != std::string::npos
            && lightJson.find("\"filter\"") == std::string::npos) {
            compressorJson_ = lightJson;
            compressorCircuit_.store(true, std::memory_order_relaxed);
        }
        gateThreshold_.swap(gateThreshold);
        gate_ = gate;
        if (initializePotParameters || playedDoc.name != currentDoc_.name) { // the same device rebuilt keeps its needle
            staticGainDb_.store(std::numeric_limits<double>::quiet_NaN(), std::memory_order_relaxed);
            staticShutDb_.store(StaticGain{}.shutDb, std::memory_order_relaxed);
            grInputPower_ = grOutputPower_ = grVuDb_ = 0.;
            gainReductionDb_.store(0.f, std::memory_order_relaxed);
            instantGainReductionDb_.store(0.f, std::memory_order_relaxed);
        }
        previewPeakVolts_.store(playbackDoc.previewPeakVolts(), std::memory_order_relaxed);
        baseSourceValues_ = std::move(baseSources);
        svLeft_.assign(baseSourceValues_.size(), 0.0);
        svRight_.assign(baseSourceValues_.size(), 0.0);
        acSources_ = std::move(acSources);
        acSampleRate_ = effectiveFs;
        acSampleCounter_ = 0;
        {
            std::lock_guard<std::mutex> probeLock(probeMutex_);
            probeVoltages_.assign(probeNodes.size(), 0.0);
            probeNodes_ = std::move(probeNodes);
        }
        currentOversamplingFactor_ = factor;
        useHalfBand_ = halfBand;
        int latency = 0;
        if (halfBand) {
            const auto f = factor == 4 ? wdf::OversamplingFactor::X4 : wdf::OversamplingFactor::X2;
            halfBandOversamplerL_.setFactor(f);
            halfBandOversamplerR_.setFactor(f);
            halfBandOversamplerL_.reset();
            halfBandOversamplerR_.reset();
            if (oversamplersPrepared_) {
                static const float latency2x = halfBandLatency(wdf::OversamplingFactor::X2);
                static const float latency4x = halfBandLatency(wdf::OversamplingFactor::X4);
                const float nominal = factor == 4 ? latency4x : latency2x;
                latency = static_cast<int>(std::ceil(nominal));
                // Keep the first-order all-pass away from a near-zero delay.
                if (latency - nominal < 0.618f)
                    ++latency;
                halfBandPadding_.reset();
                halfBandPadding_.setDelay(latency - nominal);
            }
        } else if (auto* oversampler = activePolyphaseOversampler(); oversamplersPrepared_ && oversampler) {
            oversampler->reset();
            latency = juce::roundToInt(oversampler->getLatencyInSamples());
        }
        processingLatencySamples_.store(latency, std::memory_order_relaxed);
        // A Lite alone plays the host-rate input, so it waits as long as an oversampled exact output does.
        const auto* polyphase = activePolyphaseOversampler();
        liteDelay_.reset();
        liteDelay_.setDelay(polyphase ? polyphase->getLatencyInSamples() : static_cast<float>(latency));

        // **One control per label.** The editor writes a grouped value to the
        // whole group; the plugin builds a group from the same document and
        // drives every member with the one knob or switch. An unlabelled part
        // is its own group, named by its id.
        // The UI reads these while the audio thread is running. Publish the new
        // control state under `controlMutex_`, which the audio thread never
        // takes; the engine lock above already serialises the audio thread
        // against this write.
        {
            std::lock_guard<std::mutex> controlLock(controlMutex_);

            potGroupsInCircuit_.swap(groups);
            switchGroupsInCircuit_.swap(switchGroups);

            switchGroupStates_.swap(newSwitchStates);
        }

        potTargets_.swap(newPotTargets);
        if (voices_)
            voices_->unmap();
        lfoPots_.clear();
        lfoSwitches_.clear();
        potControlCount_ = std::min(kMaxPotKnobs, static_cast<int>(potGroupsInCircuit_.size()));
        for (int i = 0; i < potControlCount_; ++i) {
            potControls_[static_cast<size_t>(i)].impedance = nullptr;
            potControls_[static_cast<size_t>(i)].knob = knobValues_[static_cast<size_t>(i)];
            potControls_[static_cast<size_t>(i)].stops = std::move(newControls[static_cast<size_t>(i)].stops);
            for (const auto& member : potGroupsInCircuit_[static_cast<size_t>(i)].members) {
                const bool varRes = member.type == "varres";
                if (voices_) {
                    voices_->mapLiteControl(i, potGroupsInCircuit_[static_cast<size_t>(i)].name);
                    if (!voices_->lite())
                        voices_->mapControl(i, potGroupsInCircuit_[static_cast<size_t>(i)].name, member.id, varRes);
                }
                if (const int lfo = lfoEngine_ && !varRes ? lfoEngine_->potIndexByName(member.id) : -1; lfo >= 0)
                    lfoPots_.emplace_back(i, lfo);
            }
        }
        for (size_t i = 0; i < numPorts; ++i) {
            auto& port = ports_[i];
            port.range = std::move(portRanges[i]);
            port.enabled = !fixtureNames[i].empty();
            const float position = static_cast<float>(portPositions[i]);
            if (initializePotParameters && port.parameter->load() != position)
                apvts_.getParameter(portParameterIds[i])->setValueNotifyingHost(position);
            if (!port.enabled) continue;
            auto& control = potControls_[static_cast<size_t>(potControlCount_)];
            control.knob = port.parameter;
            control.impedance = &*port.range;
            control.position.setCurrentAndTargetValue(port.range->ohmsAt(portPositions[i]) / port.range->maxOhms);
            ++potControlCount_;
        }
        switchTargets_.swap(newSwitchTargets);
        lfoColorGroup_ = -1;
        for (size_t i = 0; i < switchGroupsInCircuit_.size(); ++i) {
            for (const auto& member : switchGroupsInCircuit_[i].members) {
                const auto comp = std::ranges::find(controlDoc.components, member.id,
                                                    &wdf::SchematicComponent::id);
                if (comp == controlDoc.components.end())
                    continue;
                if (member.id == modulation_.colorSwitch)
                    lfoColorGroup_ = static_cast<int>(i);
                std::vector<int> lfo;
                for (int position = 0; position < wdf::switchResThrowCount(*comp); ++position) {
                    const auto name = member.id + "_" + static_cast<char>('A' + wdf::switchResContact(*comp, position));
                    lfo.push_back(lfoEngine_ ? lfoEngine_->resIndexByName(name) : -1);
                }
                if (voices_) {
                    std::vector<std::string> names;
                    for (int position = 0; position < wdf::switchResThrowCount(*comp); ++position)
                        names.push_back(member.id + "_" + static_cast<char>('A' + wdf::switchResContact(*comp, position)));
                    voices_->mapSwitch(static_cast<int>(i), names);
                    voices_->mapLiteSwitch(static_cast<int>(i), switchGroupsInCircuit_[i].name, wdf::switchResThrowCount(*comp));
                }
                if (std::ranges::any_of(lfo, [](int index) { return index >= 0; }))
                    lfoSwitches_.push_back({i, std::move(lfo)});
            }
        }
        openCutoff_ = {};
        for (const auto& target : potTargets_)
            if (voiceLoaded_ && !voices_ && !target.varRes && potGroupsInCircuit_[static_cast<size_t>(target.group)].name == voiceLite_.cutoffLabel())
                openCutoff_[0].pot = openCutoff_[1].pot = target.index;
        potMoves_.reserve(potTargets_.size());
        for (auto& knobs : eqKnobs_) knobs.reserve(potTargets_.size());
        lfoPotMoves_.reserve(lfoPots_.size());
        lfoRightPotMoves_.reserve(lfoPots_.size());
        varResMoves_.reserve(potTargets_.size());
        resistorMoves_.reserve(std::accumulate(
            switchTargets_.begin(), switchTargets_.end(), size_t{},
            [](size_t count, const SwitchTarget& target) { return count + target.resistors.size(); }));

        // A new document brings its own pot positions. This is a document load,
        // not a sample-rate rebuild, so the saved `pos` becomes the knob value;
        // an oversampling change calls the private overload with `false` and
        // leaves the user's knob where it is.
        // The split power section loads before the amp publishes their shared knobs.
        const bool drawnPower = initializePotParameters && host_ && slotIndex_ == chain::ampSlot;
        if (initializePotParameters && !drawnPower)
            syncPotParametersFromDocument(doc);

        // Start at the saved knob positions. Measure ramp progress in host
        // samples so oversampling does not change the feel of the controls.
        samplesUntilPotUpdate_ = 0;
        potsMoving_ = false;
        for (int i = 0; i < potControlCount_; ++i) {
            auto& control = potControls_[static_cast<size_t>(i)];
            // A knob moved since the build glides on from there, as the plan built for it still plays.
            const double value = initializePotParameters && !drawnPower ? control.targetPosition() : newControls[static_cast<size_t>(i)].position.getCurrentValue();
            control.position.setCurrentAndTargetValue(std::isfinite(value) ? value : 0.5);
        }
        applyLiveControlsToEngines(true, true);
        if (voices_)
            voices_->settle();
        else if (leftEngine_ && !midiCv_.ports().empty())
            stillness_.prepare(*leftEngine_);
        for (auto* engine : {leftEngine_.get(), rightEngine_.get(), lfoEngine_.get(), lfoRight_.get()})
            if (engine)
                engine->prepareLiveControls();
        std::vector<int> contacts;
        contactGlides_.clear();
        for (const auto& target : switchTargets_) {
            const auto selected = static_cast<size_t>(switchGroupStates_[target.group]);
            for (const int resistor : target.resistors) {
                if (resistor < 0)
                    continue;
                const double ohms = resistor == (selected < target.resistors.size() ? target.resistors[selected] : -1)
                    ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms;
                contacts.push_back(resistor);
                contactGlides_.push_back({resistor, std::log(ohms), std::log(ohms), ohms});
            }
        }
        for (auto* engine : {leftEngine_.get(), rightEngine_.get()})
            if (engine)
                engine->addLiveResistors(contacts);
        rightResistorMoves_.reserve(contacts.size());
        glideLeft_ = 0;
        if (eqReady.second) {
            eqDerivedKey_ = std::get<2>(eqReady.first);
            takeEq(std::move(eqReady));
        }
    }
    setCost(doc.name, factor, eqLight_ || dynamicsControl_ >= 0);
    if ((eqLight_ || warpCorrected_ || showsEqCurve() || showsCompressorCurve()) && !knobFollow_)
        knobFollow_.emplace([this] {
            const bool eq = followEqKnobs();
            return followCurves() || eq;
        });
    if (chain::rig && !host_ && !loopSplit && slots_[chain::ampSlot]->hasCircuit())
        slots_[chain::ampSlot]->clearCircuit();

    // A fresh document already has settled controls. Start its background
    // screen before a heavy circuit can saturate the playback callbacks.
    if (!isNonRealtime() && *apvts_.getRawParameterValue("solve_quality") > 0.5f) {
        if (auto* manager = juce::MessageManager::getInstanceWithoutCreating();
            manager != nullptr && manager->isThisTheMessageThread())
            prepareSettledLiveTransfer();
    }
    return true;
}

/// Where the document has a knob, as its 0..1 position.
static double drawnKnob(const wdf::LiveWDFDocument& doc, const wdf::LiveControlGroup& group) {
    double pos = 0.5;
    for (const auto& member : group.members) {
        const auto comp = std::find_if(doc.components.begin(), doc.components.end(),
                                       [&](const wdf::SchematicComponent& c) {
                                           return c.id == member.id;
                                       });
        if (comp == doc.components.end())
            continue;

        const auto it = comp->values.find("pos");
        if (it != comp->values.end()) {
            pos = std::clamp(it->second, 0.0, 1.0);
            // A stepped pot's knob sits on the detent nearest the drawn wiper.
            if (const auto stops = wdf::potStops(*comp); stops.size() > 1) {
                const auto nearest = std::ranges::min_element(stops, {}, [&](double stop) { return std::abs(stop - pos); });
                pos = static_cast<double>(nearest - stops.begin()) / static_cast<double>(stops.size() - 1);
            }
            break;
        }
    }
    return pos;
}

void LiveWDFPluginProcessor::syncPotParametersFromDocument(const wdf::LiveWDFDocument& doc, const std::map<std::string, float>& kept) {
    const int potLimit = std::min(kMaxPotKnobs, static_cast<int>(potGroupsInCircuit_.size()));
    for (int i = 0; i < potLimit; ++i) {
        if (const auto knob = kept.find(potGroupsInCircuit_[static_cast<size_t>(i)].name); knob != kept.end()) {
            knobParameters().getParameter(potParameterId(i))->setValueNotifyingHost(knob->second);
            continue;
        }
        const double pos = drawnKnob(doc, potGroupsInCircuit_[static_cast<size_t>(i)]);
        if (auto* param = knobParameters().getParameter(potParameterId(i)))
            param->setValueNotifyingHost(param->convertTo0to1(static_cast<float>(pos)));
    }
    for (int i = 0; kept.empty() && patches_[0] && i < kMaxPatchJacks; ++i)
        apvts_.getParameter("jack_" + juce::String(i))->setValueNotifyingHost(0.f);
}

bool LiveWDFPluginProcessor::loadCircuitFromFile(const juce::File& file) {
    const std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    if (!file.existsAsFile()) return false;

    wdf::LiveWDFDocument doc;
    std::string err;
    if (doc.loadFromFile(file.getFullPathName().toStdString(), err)) {
        nameLegacyAmp(doc, file);
        if (loadCircuitDocument(doc)) {
            // Remember the file, so the plugin can be told to re-read it after
            // the editor has saved a new version. This is the whole point of
            // the reload button: the plugin is holding a copy from the moment
            // it was loaded, and the editor is where the circuit is drawn.
            currentFile_ = file;
            setCost(file.getFileNameWithoutExtension().toStdString());
            setKind(file.getFileNameWithoutExtension().toStdString());
            return true;
        }
        // `loadCircuitDocument` set its own reason; leave it standing.
    } else {
        // **The reader's own reason**, not the engine's. A file the format
        // refuses -- a legacy sheet that still carries net names beside pins
        // -- never reaches the engine at all, so without this the status line
        // would go blank and the plugin would be a mystery again.
        lastError_ = err.empty() ? std::string("the file could not be read") : err;
    }
    return false;
}

bool LiveWDFPluginProcessor::reloadCircuit() {
    finishSwap();
    const std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    if (!canReload())
        return false;
    if (dsp_.load(std::memory_order_relaxed) == Dsp::nam)
        return loadNamCapture(juce::String(namName_), juce::String(namHash_));

    // Keep the path: `loadCircuitDocument` clears it, because a document might
    // have come from anywhere, and this one came from *here*.
    const auto file = currentFile_;

    // Re-read the file from disk and rebuild the engine from what is in it now.
    //
    // A failed reload leaves the current circuit playing: taking the sound away
    // because the file was half-saved would be a worse failure than playing the
    // old version for a moment.
    wdf::LiveWDFDocument doc;
    std::string err;
    if (!doc.loadFromFile(file.getFullPathName().toStdString(), err)) {
        // **Say why the reload went dead.** The common reason now is a sheet
        // the format refuses outright, and the reason is in the reader's words
        // -- which is the one thing the user needs in order to fix the file.
        lastError_ = err.empty() ? std::string("the file could not be read") : err;
        return false;
    }

    nameLegacyAmp(doc, file);
    // The player's knobs and switch throws stay; a control the file added starts where it is drawn.
    std::map<std::string, float> knobs;
    for (int i = 0; i < std::min(kMaxPotKnobs, static_cast<int>(potGroupsInCircuit_.size())); ++i)
        knobs[potGroupsInCircuit_[static_cast<size_t>(i)].name] = knobParameters().getParameter(potParameterId(i))->getValue();
    for (auto& part : doc.components)
        if (const auto kept = std::ranges::find(currentDoc_.components, part.id, &wdf::SchematicComponent::id);
            part.type == "switch_res" && kept != currentDoc_.components.end() && kept->properties.contains("select")) {
            part.properties.try_emplace("drawnSelect", std::to_string(wdf::switchResPosition(part)));
            part.properties["select"] = kept->properties.at("select");
        }
    if (!loadCircuitDocument(doc, false))
        return false;
    syncPotParametersFromDocument(doc, knobs);
    updateReportedLatency();

    // `loadCircuitDocument` clears the file (a document might have come from
    // anywhere), so put it back: this *is* the file.
    currentFile_ = file;

    // The pot knobs are rebuilt by the editor, which owns them; the processor
    // only has to say the circuit changed.
    return true;
}

void LiveWDFPluginProcessor::setUnits(const wdf::Unit& left, const wdf::Unit& right) {
    finishSwap();
    const std::lock_guard lock(unitsMutex_);
    units_ = {left, right};
    unitsChanged_ = true;
}

std::array<wdf::Unit, 2> LiveWDFPluginProcessor::units() const {
    const std::lock_guard lock(unitsMutex_);
    return units_;
}

std::vector<wdf::LiveControlGroup> LiveWDFPluginProcessor::getPotGroups() const {
    std::lock_guard<std::mutex> lock(controlMutex_);
    return potGroupsInCircuit_;
}

std::vector<LiveWDFPluginProcessor::Jack> LiveWDFPluginProcessor::inputJacks() const {
    std::lock_guard<std::recursive_mutex> lock(loadMutex_);
    if (!hasCircuit())
        return {};
    const auto name = [](const wdf::SchematicComponent* part, const char* unnamed) {
        if (part)
            if (const auto jack = part->properties.find("jack"); jack != part->properties.end() && !jack->second.empty())
                return juce::String(jack->second);
        return juce::String(unnamed);
    };
    const auto* in = currentDoc_.terminal("in");
    std::vector<Jack> jacks{{name(in, "Input"), {}, isDetector(in)}};
    for (const auto* part : jackParts(currentDoc_, kJacks - 1)) {
        const auto switchName = part->properties.find("switch");
        jacks.push_back({name(part, isDetector(part) ? "Sidechain" : "Return"),
                         switchName != part->properties.end() ? juce::String(switchName->second) : juce::String(), isDetector(part)});
    }
    if (chain::rig && !host_ && currentDoc_.preampTap())
        jacks.insert(jacks.end(), {{"Loop Return", {}, false}, {"Power Amp In", {}, false}});
    return jacks;
}

juce::String LiveWDFPluginProcessor::sendJack() const {
    std::lock_guard<std::recursive_mutex> lock(loadMutex_);
    for (const auto& part : currentDoc_.components)
        if (part.type == "scope" && part.properties.contains("jack") && hasCircuit())
            return part.properties.at("jack");
    return chain::rig && !host_ && currentDoc_.preampTap() && hasCircuit() ? "Loop Send" : "";
}

juce::String LiveWDFPluginProcessor::detectorJack() const {
    const auto jacks = inputJacks();
    const auto jack = std::ranges::find_if(jacks, &Jack::detector);
    return jack == jacks.end() ? juce::String() : jack->name;
}

std::vector<LiveWDFPluginProcessor::Cable> LiveWDFPluginProcessor::playedCables() const {
    auto cables = this->cables();
    for (int to = 0; to < static_cast<int>(slots_.size()); ++to) {
        const auto* slot = slots_[static_cast<size_t>(to)].get();
        if (!slot || !slot->slotSidechain_ || slot->slotSidechain_->load(std::memory_order_relaxed) < .5f)
            continue;
        if (const auto jack = slot->detectorJack(); jack.isNotEmpty()) {
            std::erase_if(cables, [&](const Cable& c) { return c.to == to && c.jack == jack; });
            cables.push_back({hostSidechain, to, jack});
        }
    }
    return cables;
}

bool LiveWDFPluginProcessor::cablePlays(const Cable& cable, const chain::Order& order) const {
    if (cable.from == hostSidechain)
        return sidechainBusEnabled();
    const auto place = [&](int unit) { return std::ranges::find(order, unit) - order.begin(); };
    const int from = cable.from % sendSource;
    // The amp's Loop Send plays at its cut and its power section at the cab.
    return cable.from == rigInput || (from >= 0 && from < chain::cabUnit && (from != chain::ampSlot || cable.from >= sendSource)
        && place(from) < place(cable.to == chain::ampSlot ? chain::loopEnd : cable.to));
}

// Message thread: each slot's jacks get their cables' taps, the chain its first free audio input, and plugging a cable in
// or out throws its jack's switch; between those the switch is the player's, unless the sidechain parameter holds it.
void LiveWDFPluginProcessor::routeCables() {
    const auto order = chainOrder();
    const auto cables = playedCables();
    cabled_.store(!cables.empty(), std::memory_order_relaxed);
    const auto plugged = [&](int to, const juce::String& jack) {
        const auto cable = std::ranges::find_if(cables, [&](const Cable& c) { return c.to == to && c.jack == jack && cablePlays(c, order); });
        return cable == cables.end() ? 0u : static_cast<std::uint32_t>(cable->from == rigInput ? 1 : cable->from == hostSidechain ? 2
            : cable->from >= sendSource ? 3 + chain::cabUnit + cable->from - sendSource : 3 + cable->from);
    };
    for (int to = 0; to < static_cast<int>(slots_.size()); ++to) {
        if (to == chain::ampSlot) {
            const auto power = plugged(to, "Power Amp In");
            const bool send = std::ranges::any_of(cables, [&](const Cable& c) { return c.from == sendSource + to && cablePlays(c, order); });
            slots_[chain::ampSlot]->feeds_.store((power > 0 ? power | powerAmpInFeed : plugged(to, "Loop Return")) | (send ? 1u << 8 : 0u),
                                                 std::memory_order_relaxed);
            continue;
        }
        auto& target = *slots_[static_cast<size_t>(to)];
        const auto jacks = target.inputJacks();
        std::uint32_t word = 0;
        size_t chainJack = jacks.size();
        for (size_t j = 0; j < jacks.size(); ++j) {
            if (const auto tap = plugged(to, jacks[j].name); tap > 0)
                word |= tap << (8 * j);
            else if (chainJack == jacks.size() && (j == 0 || !jacks[j].detector))
                chainJack = j;
        }
        target.feeds_.store(word | static_cast<std::uint32_t>(chainJack % std::max<size_t>(jacks.size(), 1)) << 24, std::memory_order_relaxed);
        const auto groups = target.getSwitchGroups();
        const auto before = std::exchange(target.plugged_, {target.currentDoc_.name, 0});
        const bool holds = target.slotSidechain_ && target.slotSidechain_->load(std::memory_order_relaxed) > .5f && std::ranges::any_of(jacks, &Jack::detector);
        for (size_t j = 1; j < jacks.size(); ++j) {
            const unsigned position = (word >> (8 * j) & 255u) > 0 || chainJack == j;
            target.plugged_.second |= position << j;
            if (position == (before.first == target.currentDoc_.name ? before.second >> j & 1u : 0u) && !holds)
                continue;
            if (const auto group = std::ranges::find(groups, jacks[j].switchName.toStdString(), &wdf::LiveControlGroup::name);
                group != groups.end() && target.getSwitchGroupPosition(static_cast<int>(group - groups.begin())) != static_cast<int>(position))
                target.setSwitchGroupPosition(static_cast<int>(group - groups.begin()), static_cast<int>(position));
        }
    }
}

// The amp's loop runs from its cut to the cab. A device with a send plays its return from the chain once its input is
// cabled, so its loop runs from that cable's source to the device.
std::optional<LiveWDFPluginProcessor::Loop> LiveWDFPluginProcessor::loopOf(int owner, const chain::Order& order,
                                                                           const std::vector<Cable>& cables) const {
    const auto place = [&](int unit) { return static_cast<int>(std::ranges::find(order, unit) - order.begin()); };
    const auto& device = owner == chain::ampSlot ? *this : *slots_[static_cast<size_t>(owner)];
    if (device.sendJack().isEmpty())
        return std::nullopt;
    if (owner == chain::ampSlot)
        return Loop{place(owner), place(chain::loopEnd), "Loop Return"};
    const auto jacks = device.inputJacks();
    const auto back = std::ranges::find_if(jacks.begin() + 1, jacks.end(), [](const Jack& jack) { return !jack.detector; });
    const auto input = std::ranges::find_if(cables, [&](const Cable& c) { return c.to == owner && c.jack == jacks.front().name; });
    if (back == jacks.end() || input == cables.end() || input->from == hostSidechain || !cablePlays(*input, order))
        return std::nullopt;
    return Loop{input->from == rigInput ? -1 : place(input->from % sendSource), place(owner), back->name};
}

std::vector<LiveWDFPluginProcessor::Cable> LiveWDFPluginProcessor::loopCables() const {
    const auto order = chainOrder();
    const auto cables = playedCables();
    const auto loaded = [&](int unit) { return unit < chain::cabUnit && (unit == chain::ampSlot ? hasCircuit() : slots_[static_cast<size_t>(unit)]->hasCircuit()); };
    std::vector<Cable> drawn;
    for (int owner = 0; owner < chain::cabUnit; ++owner)
        if (const auto loop = loopOf(owner, order, cables)) {
            const auto first = std::find_if(order.begin() + loop->from + 1, order.begin() + loop->to, loaded);
            if (first == order.begin() + loop->to)
                continue;
            const auto& device = *first == chain::ampSlot ? *this : *slots_[static_cast<size_t>(*first)];
            drawn.push_back({sendSource + owner, *first, device.inputJacks().front().name});
            // A device in the amp's loop takes the amp's Loop Send.
            auto last = order.begin() + loop->to - 1;
            while (*last < chain::cabUnit && !loaded(*last))
                --last;
            if (loaded(*last))
                drawn.push_back({*last == chain::ampSlot ? sendSource + *last : *last, owner, loop->returnJack});
        }
    return drawn;
}

void LiveWDFPluginProcessor::plug(int to, const juce::String& jack, std::optional<int> from) {
    finishSwap();
    auto order = chainOrder();
    auto cables = this->cables();
    const auto drawn = loopCables();
    std::erase_if(cables, [&](const Cable& c) { return c.to == to && c.jack == jack; });
    if (auto* sidechain = apvts_.getParameter(slot(to).slotPrefix_ + "sidechain"); sidechain && jack == slot(to).detectorJack()) {
        sidechain->setValueNotifyingHost(from == hostSidechain ? 1.f : 0.f);
        if (from == hostSidechain)
            return setCables(std::move(cables));
    }
    const auto place = [&](int unit) { return static_cast<int>(std::ranges::find(order, unit) - order.begin()); };
    const auto loaded = [&](int unit) { return unit >= 0 && unit < chain::cabUnit && slot(unit).hasCircuit(); };
    const auto input = [&](int unit) { return slot(unit).inputJacks().front().name; };
    const auto move = [&](int unit, int next, bool after) {
        std::vector<int> moved(order.begin(), order.end());
        std::erase(moved, unit);
        moved.insert(std::ranges::find(moved, next) + static_cast<int>(after), unit);
        chain::Order changed{};
        std::ranges::copy(moved, changed.begin());
        if (chain::valid(changed))
            order = changed;
    };
    // A device with a send plays its return once its input takes what played before it, which opens its loop there.
    const auto intoLoop = [&](int unit, int owner) {
        auto loop = loopOf(owner, order, cables);
        if (!loop && owner != chain::ampSlot && loaded(owner) && unit != owner) {
            const auto skipped = [&](int at) {
                const int other = order[static_cast<size_t>(at)];
                return other == unit || (other < chain::cabUnit && !loaded(other));
            };
            int before = place(owner) - 1;
            while (before >= 0 && skipped(before))
                --before;
            if (const int feed = before < 0 ? rigInput : order[static_cast<size_t>(before)]; feed < chain::cabUnit) {
                cables.push_back({feed == chain::ampSlot ? sendSource + feed : feed, owner, input(owner)});
                if (loop = loopOf(owner, order, cables); !loop)
                    cables.pop_back();
            }
        }
        if (!loop || unit == owner)
            return false;
        std::erase_if(cables, [&](const Cable& c) { return c.to == owner && c.jack == loop->returnJack; });
        if (place(unit) <= loop->from || place(unit) >= loop->to)
            move(unit, order[static_cast<size_t>(loop->to)], false);
        return true;
    };
    if (!from) {
        if (const auto cable = std::ranges::find_if(drawn, [&](const Cable& c) { return c.to == to && c.jack == jack; }); cable != drawn.end()) {
            const bool send = cable->jack == input(cable->to);
            const int owner = send ? cable->from - sendSource : cable->to, unit = send ? cable->to : cable->from % sendSource;
            move(unit, owner, owner != chain::ampSlot);
        }
    } else {
        const auto loop = loaded(*from) ? loopOf(to, order, cables) : std::nullopt;
        if (!(*from >= sendSource ? loaded(to) && jack == input(to) && intoLoop(to, *from - sendSource)
                                  : loop && jack == loop->returnJack && intoLoop(*from, to)))
            cables.push_back({*from, to, jack});
    }
    setChainOrder(order);
    setCables(std::move(cables));
}

std::vector<wdf::LiveControlGroup> LiveWDFPluginProcessor::getSwitchGroups() const {
    std::lock_guard<std::mutex> lock(controlMutex_);
    return switchGroupsInCircuit_;
}

bool LiveWDFPluginProcessor::getSwitchGroupB(int index) const {
    return getSwitchGroupPosition(index) == 1;
}

int LiveWDFPluginProcessor::getSwitchGroupPosition(int index) const {
    std::lock_guard<std::mutex> lock(controlMutex_);
    return index >= 0 && index < static_cast<int>(switchGroupStates_.size())
               ? switchGroupStates_[static_cast<size_t>(index)]
               : 0;
}

int LiveWDFPluginProcessor::getSwitchGroupThrowCount(int index) const {
    std::lock_guard<std::mutex> lock(controlMutex_);
    if (index < 0 || index >= static_cast<int>(switchGroupsInCircuit_.size())
        || switchGroupsInCircuit_[static_cast<size_t>(index)].members.empty())
        return wdf::kMinSwitchThrows;
    int count = wdf::kMaxSwitchThrows;
    for (const auto& member : switchGroupsInCircuit_[static_cast<size_t>(index)].members) {
        const auto comp = std::ranges::find(currentDoc_.components, member.id,
                                            &wdf::SchematicComponent::id);
        if (comp != currentDoc_.components.end())
            count = std::min(count, wdf::switchResThrowCount(*comp));
    }
    return count;
}

std::map<std::string, double> LiveWDFPluginProcessor::getLivePotPositions() const {
    std::lock_guard<std::mutex> lock(controlMutex_);

    std::map<std::string, double> positions;
    const int potLimit = std::min(kMaxPotKnobs, static_cast<int>(potGroupsInCircuit_.size()));

    for (int i = 0; i < potLimit; ++i) {
        double value = 0.5;
        if (const auto* raw = host_ ? host_->apvts_.getRawParameterValue(potParameterId(i))
                                    : apvts_.getRawParameterValue(potParameterId(i)))
            value = static_cast<double>(raw->load());

        for (const auto& member : potGroupsInCircuit_[static_cast<size_t>(i)].members)
            positions[member.id] = value;
    }

    return positions;
}

std::map<std::string, bool> LiveWDFPluginProcessor::getLiveSwitchStates() const {
    std::lock_guard<std::mutex> lock(controlMutex_);

    std::map<std::string, bool> states;
    for (size_t i = 0; i < switchGroupsInCircuit_.size() && i < switchGroupStates_.size(); ++i) {
        for (const auto& member : switchGroupsInCircuit_[i].members)
            states[member.id] = switchGroupStates_[i] == 1;
    }

    return states;
}

std::map<std::string, int> LiveWDFPluginProcessor::getLiveSwitchPositions() const {
    std::lock_guard<std::mutex> lock(controlMutex_);
    std::map<std::string, int> states;
    for (size_t i = 0; i < switchGroupsInCircuit_.size() && i < switchGroupStates_.size(); ++i)
        for (const auto& member : switchGroupsInCircuit_[i].members)
            states[member.id] = switchGroupStates_[i];
    return states;
}

void LiveWDFPluginProcessor::setSwitchGroupB(int index, bool throwB) {
    setSwitchGroupPosition(index, throwB ? 1 : 0);
}

void LiveWDFPluginProcessor::setSwitchGroupPosition(int index, int position) {
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);

    if (index < 0 || index >= static_cast<int>(switchGroupsInCircuit_.size())
        || index >= static_cast<int>(switchGroupStates_.size()))
        return;

    // The editor reads the throws through `controlMutex_`; the audio thread
    // reads them under the engine lock. Lock order is engine -> control
    // everywhere, so the two cannot deadlock.
    position = std::clamp(position, 0, getSwitchGroupThrowCount(index) - 1);
    const int previous = switchGroupStates_[static_cast<size_t>(index)];
    const bool changed = previous != position;
    {
        const auto lock = std::unique_lock(engineMutex_);
        std::lock_guard<std::mutex> controlLock(controlMutex_);
        switchGroupStates_[static_cast<size_t>(index)] = position;
    }
    (host_ ? host_ : this)->movement_.seen = true;
    movement_.knobs->wake();

    // Keep the document in step, so the plugin's saved state carries the throw
    // the user is looking at. The group is the label, so every member moves.
    const std::string select = std::to_string(position);
    for (const auto& member : switchGroupsInCircuit_[static_cast<size_t>(index)].members) {
        for (auto& comp : currentDoc_.components) {
            if (comp.id == member.id) {
                comp.properties.try_emplace("drawnSelect", std::to_string(wdf::switchResPosition(comp)));
                comp.properties["select"] = select;
            }
        }
    }
    const bool fittedThrow = changed && std::ranges::find(liteSectionSwitches_, switchGroupsInCircuit_[static_cast<size_t>(index)].name)
        != liteSectionSwitches_.end();
    bool reload = false;
    for (const auto& member : switchGroupsInCircuit_[static_cast<size_t>(index)].members)
        reload = reload || (changed && std::ranges::any_of(currentDoc_.components, [&](const auto& comp) {
                const auto gate = comp.properties.find("enabledBy");
                return gate != comp.properties.end() && (gate->second == member.id || gate->second == "!" + member.id)
                    && (comp.properties.contains("enabledAt") || (previous == 1) != (position == 1));
            }));
    if (changed && eqLight_) {
        auto series = EqLight::seriesOpAmps(currentDoc_);
        const auto lock = std::unique_lock(engineMutex_); // an export derives from it on its own thread
        eqSeries_ = std::move(series);
    }
    const auto sections = changed ? currentDoc_.sections() : std::vector<wdf::ProfileSection>{};
    const bool picked = changed && storeLiteFitted(currentDoc_, sections);
    const auto next = sections.empty() ? throwLites_.end() : throwLites_.find(sections.front().modelFile);
    const bool playing = playedSincePrepare_.load(std::memory_order_relaxed);
    // One asked for but not playing needs the reload that starts it.
    if (picked && !reload && preampLight_ && liteRequested(liteSwitch_) && !tremolo_ && tuneKeys_[2].empty() && next != throwLites_.end()
        && currentDoc_.sectionSwitchedAsFitted(sections.front())
        && (sections.front().fingerprint.empty() || sections.front().fingerprint == currentDoc_.sectionFingerprint(sections.front())))
        throwLitePending_ = next->second;
    else
        reload = reload || (fittedThrow && (playing || litePlaying() || (!sections.empty() && sections.front().type == "modulation")))
            || (picked && (attemptedPowerAmpProfile_ || attemptedPreampLite_));

    // The engines are locked for the writes alone: a hold past a block silences it.
    auto lock = std::unique_lock(engineMutex_);
    if (reload) {
        gatedSwitchChanged_.store(true, std::memory_order_relaxed);
    } else if (lfoEngine_ || !midiCv_.ports().empty() || contactGlides_.empty() || !playedSincePrepare_.load(std::memory_order_relaxed)) {
        applyLiveControlsToEngines(false, true);
    } else
        glideContacts();
    lock.unlock();
    // The copy moves along, held unheard while it reloads; once heard it stays as it is and the slot under it reloads.
    const bool unheard = sideState_.load(std::memory_order_relaxed) == 4;
    if (copy_ && reload && unheard)
        sideLeft_.store(kSideHeld, std::memory_order_relaxed);
    if (copy_ && (unheard || !reload))
        copy_->setSwitchGroupPosition(index, position);
}

// The contacts glide from where they are to the new throws; the audio thread plays the glide with the pots.
void LiveWDFPluginProcessor::glideContacts() {
    resistorMoves_.clear();
    appendSwitchMoves(resistorMoves_, switchTargets_, switchGroupStates_);
    const double at = glideAt();
    for (auto& contact : contactGlides_) {
        const auto move = std::ranges::find(resistorMoves_, contact.resistor, &std::pair<int, double>::first);
        if (move == resistorMoves_.end())
            continue;
        contact.from = std::log(contactOhms(contact, at));
        contact.to = std::log(contact.ohms = move->second);
    }
    glideLength_ = glideLeft_ = std::max(1, static_cast<int>(kSwitchGlide * sampleRate_));
    potsMoving_ = true;
}

// Move every contact together between 1 ohm and 100 megohms, where it meets the circuit around it.
double LiveWDFPluginProcessor::contactOhms(const ContactGlide& contact, double at) noexcept {
    const auto heard = [](double log) { return std::clamp(log, 0., std::log(1e8)); };
    return at >= 1. || contact.from == contact.to ? contact.ohms : std::exp(heard(contact.from) + (heard(contact.to) - heard(contact.from)) * at);
}

void LiveWDFPluginProcessor::appendContactMoves(std::vector<std::pair<int, double>>& moves, double at) const {
    for (const auto& contact : contactGlides_)
        moves.emplace_back(contact.resistor, contactOhms(contact, at));
}

double LiveWDFPluginProcessor::PotControl::targetPosition(double value) const {
    if (!stops.empty())
        return stops[static_cast<size_t>(std::lround(std::clamp(value, 0.0, 1.0) * static_cast<double>(stops.size() - 1)))];
    if (impedance == nullptr) return value;
    // Removing a fixture changes topology. Keep the previous physical value
    // until the control thread installs the as-wired circuit.
    if (value <= 0.) return position.getTargetValue();
    return impedance->ohmsAt(value) / impedance->maxOhms;
}

void LiveWDFPluginProcessor::readLivePotTargets(int rampSamples) {
    for (int i = 0; i < potControlCount_; ++i) {
        auto& control = potControls_[static_cast<size_t>(i)];
        const double value = control.targetPosition();
        if (std::isfinite(value) && !juce::approximatelyEqual(value, control.position.getTargetValue())) {
            // JUCE resets to the old target. Keep the physical wiper continuous
            // when automation changes direction before its ramp is complete.
            const double current = control.position.getCurrentValue();
            control.position.reset(rampSamples);
            control.position.setCurrentAndTargetValue(current);
            control.position.setTargetValue(value);
        }
        potsMoving_ |= control.position.isSmoothing();
    }
}

bool LiveWDFPluginProcessor::advanceLivePots() {
    if (!potsMoving_)
        return false;

    // Use a host-sample interval so oversampling and block boundaries have
    // no effect on the control curve. Batch ganged and simultaneous changes.
    constexpr int interval = 8;
    potsMoving_ = false;
    for (int i = 0; i < potControlCount_; ++i) {
        auto& position = potControls_[static_cast<size_t>(i)].position;
        position.getNextValue();
        potsMoving_ |= position.isSmoothing();
    }
    if (glideLeft_ > 0)
        --glideLeft_;
    potsMoving_ |= glideLeft_ > 0;
    if (potsMoving_ && samplesUntilPotUpdate_ > 0) {
        --samplesUntilPotUpdate_;
        return false;
    }

    samplesUntilPotUpdate_ = interval - 1;
    if (!potsMoving_)
        samplesUntilPotUpdate_ = 0;
    return true;
}

void LiveWDFPluginProcessor::applyLiveControlsToEngines(bool pots, bool switches) {
    voiceQuiet_ = sharedQuiet_ = 0;
    stillness_.wake();
    if (!leftEngine_) return;
    if (voices_) {
        voices_->setControls([&](int group) { return potControls_[static_cast<size_t>(group)].position.getCurrentValue(); },
                             [&](int group) { return switchGroupStates_[static_cast<size_t>(group)]; }, switches);
    }
    // A sheet's computed parts (an envelope chip, an LFO) follow their knobs and switches by label.
    for (int g = 0; g < potControlCount_; ++g) {
        const auto& name = potGroupsInCircuit_[static_cast<size_t>(g)].name;
        const double position = potControls_[static_cast<size_t>(g)].position.getCurrentValue();
        midiCv_.setKnob(name, position);
        if (voices_)
            voices_->setKnob(name, position);
    }
    for (size_t g = 0; switches && g < switchGroupsInCircuit_.size(); ++g) {
        midiCv_.setKnob(switchGroupsInCircuit_[g].name, switchGroupStates_[g]);
        if (voices_)
            voices_->setKnob(switchGroupsInCircuit_[g].name, switchGroupStates_[g]);
    }

    // Every pot and switch member goes to the engine in one batch, so a moved
    // ganged group re-derives the linear transfer once, not once per member.
    potMoves_.clear();
    varResMoves_.clear();
    resistorMoves_.clear();
    if (pots) {
        for (const auto& t : potTargets_) {
            const auto& control = potControls_[static_cast<size_t>(t.group)];
            (t.varRes ? varResMoves_ : potMoves_).emplace_back(t.index, control.position.getCurrentValue());
        }
    }
    if (switches) {
        appendSwitchMoves(resistorMoves_, switchTargets_, switchGroupStates_);
        for (auto& contact : contactGlides_)
            if (const auto move = std::ranges::find(resistorMoves_, contact.resistor, &std::pair<int, double>::first); move != resistorMoves_.end())
                contact.from = contact.to = std::log(contact.ohms = move->second);
    } else if (pots)
        appendContactMoves(resistorMoves_, glideAt());

    const auto apply = [&](wdf::Engine& engine, const auto& potMoves, const auto& varResMoves, const auto& resistorMoves) {
        if (switches) {
            engine.releaseBipolarPreview();
            engine.setParametersByIndex(potMoves, varResMoves, resistorMoves);
        } else if (!engine.setLiveControls(potMoves, varResMoves, resistorMoves)) {
            liveControlUpdateFailed_.store(true, std::memory_order_relaxed);
        }
    };
    apply(*leftEngine_, potMoves_, varResMoves_, resistorMoves_);
    // An idle right engine skips a moving knob's updates and catches up once with the values it then needs.
    if (rightEngine_ && rightIdle_ && potsMoving_ && !switches) {
        rightStale_ = true;
    } else if (rightEngine_) {
        apply(*rightEngine_, potMoves_, varResMoves_, resistorMoves_);
        rightStale_ &= !pots;
    }
    if (!lfoEngine_)
        return;
    lfoPotMoves_.clear();
    lfoResistorMoves_.clear();
    for (const auto& [group, index] : lfoPots_)
        if (pots)
            lfoPotMoves_.emplace_back(index, potControls_[static_cast<size_t>(group)].position.getCurrentValue());
    if (switches)
        appendSwitchMoves(lfoResistorMoves_, lfoSwitches_, switchGroupStates_);
    for (auto* lfo : {lfoEngine_.get(), lfoRight_.get()})
        if (lfo)
            apply(*lfo, lfoPotMoves_, std::vector<std::pair<int, double>>{}, lfoResistorMoves_);
}

void LiveWDFPluginProcessor::appendSwitchMoves(std::vector<std::pair<int, double>>& moves,
                                               const std::vector<SwitchTarget>& targets, const std::vector<int>& states) {
    for (const auto& t : targets) {
        const auto selected = static_cast<size_t>(states[t.group]);
        const int closed = selected < t.resistors.size() ? t.resistors[selected] : -1;
        for (const int resistor : t.resistors)
            if (resistor >= 0)
                moves.emplace_back(resistor, resistor == closed ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms);
    }
}

// The key and the moves come from one read of each knob, so what is derived from the moves is what the key names.
std::vector<double> LiveWDFPluginProcessor::controlMoves(std::span<const PotControl> controls, const std::vector<PotTarget>& targets,
    const std::vector<SwitchTarget>& switches, const std::vector<int>& states, EqLight::Moves& pots, EqLight::Moves& varRes, EqLight::Moves& resistors) {
    std::vector<double> key;
    for (const auto& t : targets) {
        const auto& control = controls[static_cast<size_t>(t.group)];
        const double position = control.knob->load(std::memory_order_relaxed);
        key.push_back(position);
        if (control.impedance != nullptr && position <= 0.)
            continue;
        (t.varRes ? varRes : pots).emplace_back(t.index, control.targetPosition(position));
    }
    appendSwitchMoves(resistors, switches, states);
    for (const auto& move : resistors)
        key.push_back(move.second);
    return key;
}

// What a derived EQ depends on beside the rate and its live controls, as loaded.
std::uint64_t LiveWDFPluginProcessor::eqSheet(wdf::LiveWDFDocument doc, const std::array<std::string, numPorts>& fixtures, bool eq, bool warp) const {
    for (auto& part : doc.components) {
        part.properties.erase("drawnSelect"); // a restored sheet has it on every switch, the same sheet inserted does not
        // The live controls hold a throw, but one that gates parts makes another circuit.
        if (part.type == "switch_res" && std::ranges::none_of(doc.components, [&](const auto& other) {
                const auto gate = other.properties.find("enabledBy");
                return gate != other.properties.end() && (gate->second == part.id || gate->second == "!" + part.id);
            }))
            part.properties.erase("select");
    }
    return wdf::unit_draw::fnv1a(std::to_string(EqLight::version) + doc.toJson() + playingUnits_[0].toJson() + playingUnits_[1].toJson() + fixtures[0] + "|"
                                 + fixtures[1] + std::to_string(static_cast<int>(mainsSupplyRequested())) + (attemptedStereoLink_ ? "linked" : "")
                                 + (attemptedPowerAmpProfile_ ? "lite" : "") + (eq ? "eq" : "") + (warp ? "warp" : ""));
}

// The strips of a desk play the same few EQs, so the process keeps each Lite. Over 64 the oldest that no instance holds
// goes, which bounds what turning knobs leaves behind.
std::shared_ptr<const LiveWDFPluginProcessor::EqDerivation> LiveWDFPluginProcessor::keptEq(const EqKey& key, std::shared_ptr<const EqDerivation> fresh) {
    static std::mutex mutex;
    static std::vector<KeptEq> kept; // oldest first
    const std::lock_guard lock(mutex);
    if (const auto found = std::ranges::find(kept, key, &KeptEq::first); found != kept.end())
        return found->second;
    if (fresh) {
        if (kept.size() >= 64)
            if (const auto unused = std::ranges::find_if(kept, [](const auto& each) { return each.second.use_count() == 1; }); unused != kept.end())
                kept.erase(unused);
        kept.emplace_back(key, fresh);
    }
    return fresh;
}

LiveWDFPluginProcessor::KeptEq LiveWDFPluginProcessor::deriveEq(EqKey key, const wdf::Circuit& circuit, const std::optional<wdf::Circuit>& right,
    const EqLight::Moves& pots, const EqLight::Moves& varRes, const EqLight::Moves& resistors, const std::vector<double>& sources, size_t input,
    int output, const std::vector<std::string>& series, const EqNetworks& networks, bool eq, bool warp) {
    if (auto kept = keptEq(key))
        return {std::move(key), std::move(kept)};
    const auto derive = [&, rate = std::get<1>(key)](const wdf::Circuit& unit, const EqNetwork* network) {
        EqDerivation result;
        if (warp)
            result.warp = EqLight::warpCorrection(unit, rate, pots, varRes, resistors, sources, input, output, result.warpError, nullptr, network);
        if (eq)
            result.model = EqLight::derive(unit, rate, pots, varRes, resistors, sources, input, output, series, result.error, network, result.warp.get());
        return result;
    };
    auto result = std::make_shared<EqDerivation>(derive(circuit, networks[0].get()));
    if (right)
        result->right = std::make_unique<EqDerivation>(derive(*right, networks[1].get()));
    auto kept = keptEq(key, std::move(result));
    return {std::move(key), std::move(kept)};
}

// The key and each model's numbers as raw bytes, so a restored Lite is the derived one to the bit.
juce::String LiveWDFPluginProcessor::savedEq() {
    auto lock = isNonRealtime() ? std::unique_lock(engineMutex_) : std::unique_lock<std::mutex>(); // only an export takes one off this thread
    const auto taken = eqTaken_;
    lock = {};
    if (!hasCircuit() || !eqLight_ || eqNetworks_[0] || !taken.second || !taken.second->model || (taken.second->right && !taken.second->right->model))
        return {};
    juce::MemoryOutputStream out;
    const auto write = [&](const std::vector<double>& numbers) {
        out.writeInt(static_cast<int>(numbers.size()));
        out.write(numbers.data(), numbers.size() * sizeof(double));
    };
    const auto& [sheet, rate, knobs] = taken.first;
    out.writeInt64(static_cast<juce::int64>(sheet));
    out.writeDouble(rate);
    write(knobs);
    for (const auto* lane : {taken.second.get(), static_cast<const EqDerivation*>(taken.second->right.get())})
        for (const auto* model : {lane ? lane->model.get() : nullptr, lane ? lane->warp.get() : nullptr})
            write(model ? model->numbers : std::vector<double>{});
    return out.getMemoryBlock().toBase64Encoding();
}

void LiveWDFPluginProcessor::restoreEq(const juce::String& saved) {
    juce::MemoryBlock bytes;
    if (saved.isEmpty() || !bytes.fromBase64Encoding(saved))
        return;
    juce::MemoryInputStream in(bytes, false);
    const auto read = [&] {
        const auto count = static_cast<juce::int64>(in.readInt());
        std::vector<double> numbers(count > 0 && count * 8 <= in.getNumBytesRemaining() ? static_cast<size_t>(count) : 0);
        in.read(numbers.data(), numbers.size() * sizeof(double));
        return numbers;
    };
    const auto sheet = static_cast<std::uint64_t>(in.readInt64());
    const double rate = in.readDouble();
    const EqKey key{sheet, rate, read()};
    const auto lane = [&] {
        auto result = std::make_unique<EqDerivation>();
        result->model = EqLight::Model::from(read());
        result->warp = EqLight::Model::from(read());
        return result;
    };
    std::shared_ptr<EqDerivation> restored = lane();
    if (auto right = lane(); right->model)
        restored->right = std::move(right);
    if (!restored->model)
        return;
    const auto lock = std::unique_lock(engineMutex_);
    eqTaken_ = {key, keptEq(key, std::move(restored))}; // held until the host's rate is known
}

void LiveWDFPluginProcessor::takeEq(KeptEq taken) {
    const auto& result = *taken.second;
    const auto& right = result.right ? *result.right : result;
    // Without an engine the last Lite plays on until the reload has built Full.
    if (eqLight_ && !leftEngine_ && !(result.model && right.model))
        return gatedSwitchChanged_.store(true, std::memory_order_relaxed);
    eqTaken_ = std::move(taken); // keeps `result`
    const auto at = [&](const EqDerivation& lane) {
        const auto& key = std::get<2>(eqTaken_.first);
        EqLight::Model::At at;
        for (const auto& t : potTargets_)
            at.knobs.push_back(potControls_[static_cast<size_t>(t.group)].targetPosition(key.at(at.knobs.size())));
        at.throws.assign(key.begin() + static_cast<std::ptrdiff_t>(at.knobs.size()), key.end());
        if (lane.warp)
            at.taps.assign(lane.warp->numbers.begin() + 5, lane.warp->numbers.end());
        return at;
    };
    if (warpCorrected_ && !(result.warp && right.warp))
        lastError_ = "The card plays uncorrected: " + (result.warp ? right : result).warpError;
    if (warpCorrected_ && result.warp && right.warp && !(eqLight_ && result.model && right.model)) {
        warpLeft_.offer(*result.warp, at(result));
        warpRight_.offer(*right.warp, at(right));
    } else { // failed, or already in the Lite's own FIR
        warpLeft_.drop();
        warpRight_.drop();
    }
    if (!eqLight_)
        return;
    eqDerived_ = result.model && right.model;
    if (!eqDerived_) {
        lastError_ = "The EQ plays Full: " + (result.model ? right : result).error;
        juce::Logger::writeToLog("An export derives " + juce::String(currentDoc_.name) + " at every knob move: " + (result.model ? right : result).error);
        eqLeft_.drop();
        eqRight_.drop();
        return;
    }
    eqLeft_.offer(*result.model, at(result));
    eqRight_.offer(*right.model, at(right));
    eqGyratorRatio_.store(result.model->gyratorRatio, std::memory_order_relaxed);
}

void LiveWDFPluginProcessor::turnEq(bool right, const double* logged) noexcept {
    auto& knobs = eqKnobs_[right];
    knobs.clear();
    for (const auto& t : potTargets_) {
        const auto& control = potControls_[static_cast<size_t>(t.group)];
        knobs.push_back(logged ? logged[t.group] : eqLight_ && control.position.isSmoothing() ? control.position.getCurrentValue() : control.targetPosition());
    }
    (eqLight_ ? right ? eqRight_ : eqLeft_ : right ? warpRight_ : warpLeft_).turn(knobs);
}

// A knob on the move wants a motion for the switches as derived last. One knob turns on the last one made; it is made
// again for the next, so few resistors are ever off the values it has.
bool LiveWDFPluginProcessor::wantsEqMotion(const std::vector<double>& key, const EqLight::Moves& resistors) const {
    const auto split = static_cast<std::ptrdiff_t>(potTargets_.size());
    if (!eqDerivedKey_ || std::equal(key.begin(), key.begin() + split, eqDerivedKey_->begin())
        || !std::equal(key.begin() + split, key.end(), eqDerivedKey_->begin() + split))
        return false;
    if (!eqMotions_ || eqMotions_->resistors != resistors)
        return true;
    int away = 0;
    for (size_t k = 0; k < potTargets_.size(); ++k)
        away += potControls_[static_cast<size_t>(potTargets_[k].group)].targetPosition(key[k]) != eqMotions_->knobs[k].position;
    return eqMotionDue_ && away > 1;
}

std::function<LiveWDFPluginProcessor::KeptEq()> LiveWDFPluginProcessor::eqMotionJob(const std::vector<double>& key, const EqLight::Moves& pots,
                                                                                const EqLight::Moves& varRes, const EqLight::Moves& resistors) {
    eqMotions_ = std::make_shared<EqMotions>();
    eqMotions_->resistors = resistors;
    eqMotionDue_ = false;
    for (const auto& t : potTargets_)
        eqMotions_->knobs.push_back({t.varRes, t.index, potControls_[static_cast<size_t>(t.group)].targetPosition(key[eqMotions_->knobs.size()])});
    return [made = eqMotions_, rate = eqRate_, circuit = settledControlCircuit_, right = settledRightCircuit_, pots, varRes, sources = baseSourceValues_,
            input = static_cast<size_t>(inSourceIndex_), output = outNodeIndex_, eq = eqLight_, warp = warpCorrected_] {
        const auto of = [&](const wdf::Circuit& unit) {
            return EqMotion::of(unit, rate, made->knobs, pots, varRes, made->resistors, sources, input, output, eq, warp, made->error);
        };
        made->left = of(circuit);
        made->right = right ? of(*right) : made->left;
        return KeptEq{};
    };
}

void LiveWDFPluginProcessor::takeEqMotion() {
    if (!eqMotions_->left || !eqMotions_->right) {
        eqMotions_->left = eqMotions_->right = nullptr;
        juce::Logger::writeToLog("An export derives " + juce::String(currentDoc_.name) + " at every knob move: " + eqMotions_->error);
    }
    (eqLight_ ? eqLeft_ : warpLeft_).offer(eqMotions_->left);
    (eqLight_ ? eqRight_ : warpRight_).offer(eqMotions_->right);
}

// Whether an export derives now: where the knobs rest, at a thrown switch, or when nothing plays the knobs as they turn.
bool LiveWDFPluginProcessor::eqRests(int frames) {
    if (eqJob_.valid()) // from before the export
        return true;
    EqLight::Moves pots, varRes, resistors;
    auto key = controlMoves(pots, varRes, resistors);
    eqStill_ = std::exchange(eqHeardKey_, key) == key ? eqStill_ + frames : 0;
    if (wantsEqMotion(key, resistors)) {
        eqMotionJob(key, pots, varRes, resistors)();
        takeEqMotion();
    }
    return eqStill_ >= .05 * sampleRate_ || !eqMotions_ || !eqMotions_->left || eqMotions_->resistors != resistors || (eqLight_ && !eqDerived_);
}

// An EQ on Light derives its layers again whenever a control moves; an export waits for them where the knobs rest.
void LiveWDFPluginProcessor::deriveEqLight(bool wait) {
    if (eqJob_.valid() && (wait || eqJob_.wait_for(std::chrono::seconds(0)) == std::future_status::ready))
        if (auto done = eqJob_.get(); done.second)
            takeEq(std::move(done));
        else
            takeEqMotion();
    if ((!eqLight_ && !warps()) || eqJob_.valid() || !oversamplersPrepared_)
        return;
    std::vector<std::pair<int, double>> pots, varRes, resistors;
    auto moves = controlMoves(pots, varRes, resistors);
    if (moves == eqDerivedKey_)
        return;
    if (!wait && wantsEqMotion(moves, resistors)) {
        eqJob_ = std::async(std::launch::async, stoppable(eqMotionJob(moves, pots, varRes, resistors)));
        return;
    }
    eqDerivedKey_ = std::move(moves);
    eqMotionDue_ = true;
    auto job = [key = EqKey{eqSheet_, eqRate_, *eqDerivedKey_}, networks = eqNetworks_, circuit = settledControlCircuit_, right = settledRightCircuit_, pots = std::move(pots),
                varRes = std::move(varRes), resistors = std::move(resistors), sources = baseSourceValues_, input = static_cast<size_t>(inSourceIndex_),
                output = outNodeIndex_, series = eqSeries_, eq = eqLight_, warp = warpCorrected_] {
        return deriveEq(key, circuit, right, pots, varRes, resistors, sources, input, output, series, networks, eq, warp);
    };
    if (wait)
        takeEq(job());
    else
        eqJob_ = std::async(std::launch::async, stoppable(std::move(job)));
}

bool LiveWDFPluginProcessor::followEqKnobs() {
    const auto moves = (host_ ? host_ : this)->movement_.moves.load(std::memory_order_acquire);
    if (moves == eqMoves_ || waitsForTails())
        return false;
    const std::unique_lock load(loadMutex_, std::try_to_lock);
    if (!load.owns_lock() || (switchHandOver_ && sideState_.load(std::memory_order_relaxed) != 7))
        return true;
    if (waitsForTails())
        return false;
    deriveEqLight(false);
    if (!eqJob_.valid())
        eqMoves_ = moves;
    return true;
}

bool LiveWDFPluginProcessor::followCurves() {
    const std::unique_lock load(loadMutex_, std::try_to_lock);
    if (!load.owns_lock())
        return true;
    measureEqCurve();
    measureCompressorCurve();
    return eqCurve_.runs() || compressorCurve_.runs();
}

void LiveWDFPluginProcessor::swapThrowLite() {
    if (throwLitePending_.empty() || throwState_.load(std::memory_order_acquire) != 0)
        return;
    throwLeft_ = std::make_unique<SuperSimplePowerAmp>(), throwRight_ = std::make_unique<SuperSimplePowerAmp>();
    if (!throwLeft_->load(std::exchange(throwLitePending_, {}), sampleRate_))
        return gatedSwitchChanged_.store(true, std::memory_order_relaxed);
    throwLeft_->followFullScale(currentDoc_.outputFullScaleVolts());
    throwLeft_->gainScale_ *= static_cast<float>(currentDoc_.liteGain());
    *throwRight_ = *throwLeft_;
    throwKnobs_.clear();
    const auto groups = wdf::potControlGroups(currentDoc_);
    for (int group = 0; group < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++group)
        if (const int knob = throwLeft_->knobIndex(groups[static_cast<size_t>(group)].name); knob >= 0)
            throwKnobs_.emplace_back(knob, knobParameters().getRawParameterValue(potParameterId(group)));
    throwState_.store(1, std::memory_order_release);
}

// The host's switch parameters and the device's throws agree each tick: a host move goes through the live switch path
// here on the message thread, a move by the editor or a load shows in the parameter, and a switch the device lacks stays 0.
void LiveWDFPluginProcessor::followSwitchParameters() {
    if (loading() || handoverCopy_) // a copy shares the slot's parameters and hears of a move from the slot
        return;
    // Until the commit this chain has the old device while the parameters are the new rig's already.
    if (auto& top = host_ ? *host_ : *this; !top.committing_ && &top.shown() != &top)
        return;
    const auto groups = getSwitchGroups();
    const auto count = static_cast<int>(groups.size());
    std::vector<std::string> names{currentDoc_.name};
    for (const auto& group : groups)
        names.push_back(group.name);
    const bool newDevice = std::exchange(switchesNamed_, names) != names;
    if (newDevice && patches_[0]) {
        juce::StringArray inputs, outputs{"Off"};
        for (const auto& part : currentDoc_.components)
            if (currentDoc_.instrument && part.properties.contains("jack") && part.properties.contains("label"))
                (part.type == "src" ? inputs : outputs).add(part.properties.at("label"));
        for (int i = 0; i < kMaxPatchJacks; ++i)
            static_cast<JackSource*>(apvts_.getParameter("jack_" + juce::String(i)))->follow(inputs[i], outputs);
        updateHostDisplay(ChangeDetails().withParameterInfoChanged(true));
    }
    // One parameter serves every synth, so the state lists the ones set to Modern.
    if (auto* keys = host_ ? nullptr : apvts_.getParameter("keys")) {
        auto modern = juce::StringArray::fromLines(apvts_.state.getProperty("modern_keys").toString());
        const juce::String device(currentDoc_.name);
        const bool listed = modern.contains(device), chosen = keys->getValue() > .5f;
        if (newDevice && listed != chosen) {
            keys->setValueNotifyingHost(listed ? 1.f : 0.f);
        } else if (listed != chosen) {
            chosen ? modern.add(device) : modern.removeString(device);
            apvts_.state.setProperty("modern_keys", modern.joinIntoString("\n"), nullptr);
        }
    }
    for (int i = 0; i < kMaxSwitches && switchParams_[static_cast<size_t>(i)]; ++i) {
        auto& parameter = static_cast<SwitchThrow&>(*switchParams_[static_cast<size_t>(i)]);
        // A position's text is its name on the device's switch (`steps`), else its throw number.
        if (juce::StringArray throws; newDevice) {
            if (i < count)
                if (const auto part = std::ranges::find(currentDoc_.components, groups[static_cast<size_t>(i)].members.front().id, &wdf::SchematicComponent::id);
                    part != currentDoc_.components.end() && part->properties.contains("steps"))
                    throws.addTokens(part->properties.at("steps"), "|", "");
            for (int at = throws.size(); i < count && at < getSwitchGroupThrowCount(i); ++at)
                throws.add(juce::String(at));
            parameter.name(throws);
        }
        if (parameter.moved.exchange(false) && i < count && parameter.get() != getSwitchGroupPosition(i))
            setSwitchGroupPosition(i, parameter.get());
        if (const int at = i < count ? getSwitchGroupPosition(i) : 0; parameter.get() != at && !parameter.moved) {
            parameter.setValueNotifyingHost(parameter.convertTo0to1(static_cast<float>(at)));
            parameter.moved = parameter.get() != at; // the echo is no host move, which would undo the editor's next one
        }
    }
}

bool LiveWDFPluginProcessor::measureStaticGain() {
    staticGainScale_ = std::numeric_limits<double>::quiet_NaN();
    const bool due = staticGain_.due();
    if (StaticGain gain; staticGain_.read(gain) != 0) {
        staticShutDb_.store(gain.shutDb, std::memory_order_relaxed);
        staticGainDb_.store(gain.db, std::memory_order_relaxed);
    }
    if (!due || !dynamicsCircuit_.load(std::memory_order_relaxed) || (!leftEngine_ && !liteWhole_) || inSourceIndex_ < 0 || outNodeIndex_ < 0)
        return false;

    // The scale the circuit last played at, so a slot in the middle of the chain measures at the volts it gets.
    const double inputScale = playedInputScale_.load(std::memory_order_relaxed);
    std::vector<double> key{static_cast<double>(engineGeneration_), inputScale};
    std::vector<std::pair<int, double>> pots, varRes, resistors;
    std::ranges::copy(controlMoves(pots, varRes, resistors), std::back_inserter(key));
    if (!staticGain_.moved(std::move(key))) {
        staticGainScale_ = inputScale;
        return true;
    }

    // A gate opens and shuts at the ends of its Lite's control rail, or of a drawn sidechain's threshold knob.
    const int rail = gate_ ? dynamicsControl_ : -1;
    const double railOpen = rail >= 0 ? lightLeft_->sidechain()->openVolts() : 0.;
    std::vector<int> thresholds;
    for (const auto& target : potTargets_)
        if (const auto group = static_cast<size_t>(target.group); rail < 0 && group < potGroupsInCircuit_.size() &&
            std::ranges::count(potGroupsInCircuit_[group].members, gateThreshold_, &wdf::LiveControlMember::id) > 0)
            thresholds.push_back(target.index);
    staticGain_.start(
        [circuit = settledControlCircuit_, fs = sampleRate_, grid = attemptedGridCurrent_, sources = baseSourceValues_, ac = acSources_,
         input = static_cast<size_t>(inSourceIndex_), output = static_cast<size_t>(outNodeIndex_), pots = std::move(pots), varRes = std::move(varRes),
         resistors = std::move(resistors), thresholds = std::move(thresholds), gate = gate_, rail, railOpen,
         inputScale](const std::atomic<bool>& cancelled) mutable -> std::optional<StaticGain> {
            const juce::ScopedValueSetter stop(wdf::buildStop, &cancelled);
            try {
                wdf::Engine engine(circuit, fs, grid);
                // Whole cycles of a tone near 1 kHz, so the output's DC level cancels from the sums.
                const int settle = static_cast<int>(fs * (gate ? .4 : .05)), window = static_cast<int>(fs * .1);
                const double w = 200. * juce::MathConstants<double>::pi / window;
                const auto gainDb = [&](double level, int end) {
                    auto values = sources;
                    if (rail >= 0 && end == 1)
                        values[static_cast<size_t>(rail)] = railOpen;
                    for (const int threshold : thresholds)
                        pots.emplace_back(threshold, end);
                    if (!engine.setParametersByIndex(pots, varRes, resistors))
                        throw std::runtime_error("controls rejected");
                    engine.reset();
                    double re = 0., im = 0.;
                    for (int n = -settle; n < window; ++n) {
                        if (cancelled)
                            throw std::runtime_error("cancelled");
                        for (const auto& source : ac) {
                            const auto index = static_cast<size_t>(source.index);
                            values[index] = wdf::sourceValueAt(sources[index], source.ac, source.freq, fs, n + settle);
                        }
                        values[input] = level * inputScale * std::sin(w * n);
                        const double volts = engine.step(values)[output];
                        if (n >= 0) {
                            re += volts * std::cos(w * n);
                            im += volts * std::sin(w * n);
                        }
                    }
                    return 20. * std::log10(2. * std::hypot(re, im) / window / (level * inputScale));
                };
                const double open = gainDb(gate ? kOpenGateTestLevel : kStaticGainTestLevel, 1);
                if (rail < 0 && thresholds.empty())
                    return StaticGain{open};
                const double other = gainDb(kOpenGateTestLevel, 0), best = std::max(open, other);
                return StaticGain{best, std::min(0., gainDb(kShutGateTestLevel, other < open ? 0 : 1) - best)};
            } catch (...) { // also BuildStopped, which is no std::exception
                return std::nullopt;
            }
        });
    return false;
}

void LiveWDFPluginProcessor::measureEqCurve() {
    if (!eqCurve_.due() || !showsEqCurve() || inSourceIndex_ < 0 || outNodeIndex_ < 0 || !acSources_.empty())
        return;
    const bool warped = warpCorrected_ && (eqDerived_ || *parameters_.cardOversampling < .5f);
    std::vector<double> key{static_cast<double>(engineGeneration_), warped ? 1. : 0.};
    std::vector<std::pair<int, double>> pots, varRes, resistors;
    std::ranges::copy(controlMoves(pots, varRes, resistors), std::back_inserter(key));
    if (!eqCurve_.moved(std::move(key)))
        return;
    eqCurve_.start(
        [circuit = settledControlCircuit_, rate = eqRate_, sources = baseSourceValues_, input = static_cast<size_t>(inSourceIndex_),
         output = outNodeIndex_, network = eqNetworks_[0], pots = std::move(pots), varRes = std::move(varRes), resistors = std::move(resistors), warped](const std::atomic<bool>& cancelled) {
            std::string error;
            const auto warp = warped ? EqLight::warpCorrection(circuit, rate, pots, varRes, resistors, sources, input, output, error, &cancelled, network.get()) : nullptr;
            return EqLight::curve(circuit, rate, pots, varRes, resistors, sources, input, output, warp.get(), cancelled, network.get());
        });
}

void LiveWDFPluginProcessor::measureCompressorCurve() {
    if (!compressorCurve_.due() || !showsCompressorCurve())
        return;
    const double inputScale = playedInputScale_.load(std::memory_order_relaxed), outputScale = playedOutputScale_.load(std::memory_order_relaxed);
    std::vector<double> key{static_cast<double>(engineGeneration_), inputScale, outputScale};
    const size_t pots = std::min(potGroupsInCircuit_.size(), static_cast<size_t>(potControlCount_));
    for (size_t g = 0; g < pots; ++g)
        key.push_back(potControls_[g].knob->load(std::memory_order_relaxed));
    std::ranges::copy(switchGroupStates_, std::back_inserter(key));
    if (!compressorCurve_.moved(std::move(key)))
        return;
    if (!compressorLite_)
        compressorLite_.emplace().load(compressorJson_);
    auto lite = *compressorLite_;
    for (size_t g = 0; g < pots; ++g)
        if (const int knob = lite.knobIndex(potGroupsInCircuit_[g].name); knob >= 0)
            lite.setKnob(knob, potControls_[g].knob->load(std::memory_order_relaxed));
    // A switch the Lite does not follow holds it to the throw it was fitted at.
    const auto sections = currentDoc_.sections();
    const auto* section = playingSection(currentDoc_, sections);
    if (!lite.whole() || section == nullptr)
        return;
    auto covered = *section;
    for (int i = 0; i < static_cast<int>(switchGroupsInCircuit_.size()); ++i) {
        const auto& group = switchGroupsInCircuit_[static_cast<size_t>(i)];
        const int throws = getSwitchGroupThrowCount(i);
        const int knob = lite.switchKnobIndex(group.name, throws);
        if (knob >= 0 || keysDetector(currentDoc_, group.name))
            covered.when[group.name] = -1;
        if (knob >= 0) {
            lite.setKnob(knob, static_cast<float>(getSwitchGroupPosition(i)) / static_cast<float>(throws - 1));
            std::erase_if(covered.parts, [&](const auto& id) { return std::ranges::find(group.members, id, &wdf::LiveControlMember::id) != group.members.end(); });
        }
    }
    compressorCurve_.start([lite = std::move(lite), fitted = currentDoc_.sectionSwitchedAsFitted(covered), rate = sampleRate_,
                            input = inputScale / inputVoltsPerFullScale_, output = engineOutputFullScaleVolts_ * outputScale](const std::atomic<bool>& cancelled) mutable {
        lite.prepare(rate);
        return fitted ? lite.curve(input, output, cancelled) : std::nullopt;
    });
}

void LiveWDFPluginProcessor::meters(float& gainReductionDb, float& envelopeDb) noexcept {
    gainReductionDb = 0.f, envelopeDb = -120.f;
    for (const int unit : chainOrder())
        if (unit == chain::ampSlot || (chain::rig && unit < chain::cabUnit))
            if (const auto& device = slot(unit); device.hasCircuit() && device.showsGainReduction()) {
                gainReductionDb = device.getGainReductionDb(), envelopeDb = device.inputLevelDb_.load(std::memory_order_relaxed);
                return;
            }
}

void LiveWDFPluginProcessor::updateGainReduction(double inputPower, double outputPower, double voltsRatio,
                                                 int samples) noexcept {
    constexpr double followSeconds = .01, vuSeconds = .065; // a VU needle is within 1 % after 300 ms
    constexpr double floorPower = 1e-9, mostDb = -90.; // the published range
    const double seconds = samples / sampleRate_;
    const double follow = 1. - std::exp(-seconds / followSeconds);
    grInputPower_ += follow * (inputPower - grInputPower_);
    inputLevelDb_.store(static_cast<float>(10. * std::log10(2. * grInputPower_ + 1e-12)), std::memory_order_relaxed);
    grOutputPower_ += follow * (outputPower - grOutputPower_);
    const double staticDb = staticGainDb_.load(std::memory_order_relaxed);
    double now = 0.;
    if (std::isfinite(staticDb) && grInputPower_ > floorPower && grOutputPower_ > 0.)
        now = std::clamp(10. * std::log10(grOutputPower_ / grInputPower_ * voltsRatio * voltsRatio) - staticDb, mostDb, 0.);
    else if (std::isfinite(staticDb) && gate_)
        now = std::max(staticShutDb_.load(std::memory_order_relaxed), mostDb); // with nothing to pass it is shut
    grVuDb_ += (1. - std::exp(-seconds / vuSeconds)) * (now - grVuDb_);
    instantGainReductionDb_.store(static_cast<float>(now), std::memory_order_relaxed);
    gainReductionDb_.store(static_cast<float>(grVuDb_), std::memory_order_relaxed);
}

// ==============================================================================
// State Persistence
// ==============================================================================
/// The factory file a circuit's file is, or is a copy of; none for the user's own.
static juce::File factorySheet(const juce::File& file) {
    if (!file.existsAsFile() || file.isAChildOf(FactorySchematics::folder()))
        return file.existsAsFile() ? file : juce::File();
    for (const auto& entry : juce::RangedDirectoryIterator(FactorySchematics::folder(), true, file.getFileName()))
        if (entry.getFile().hasIdenticalContentTo(file))
            return entry.getFile();
    return {};
}

void LiveWDFPluginProcessor::getStateInformation(juce::MemoryBlock& destData) {
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    const auto saveQuickRigs = [this](juce::XmlElement& xml) {
        juce::StringArray files;
        for (int i = 0; i < kQuickRigs; ++i)
            files.add(quickRigFile(i).getFullPathName());
        xml.setAttribute("quick_rigs", files.joinIntoString("\n"));
        xml.setAttribute("quick_rig", activeQuickRig());
    };
    // Until its commit this chain has the old devices and already the new rig's knobs.
    if (auto& rig = shown(); &rig != this) {
        rig.getStateInformation(destData);
        const auto xml = getXmlFromBinary(destData.getData(), static_cast<int>(destData.getSize()));
        saveQuickRigs(*xml);
        return copyXmlToBinary(*xml, destData);
    }
    auto state = apvts_.copyState();
    state.removeChild(state.getChildWithProperty("id", "can_play"), nullptr);
    // A slot's quality is its lite_block, saved in the slot's own state; a switch's throw is in its device's document.
    for (auto* parameter : getParameters())
        if (auto* own = dynamic_cast<juce::RangedAudioParameter*>(parameter); dynamic_cast<SlotQuality*>(own) || dynamic_cast<SwitchThrow*>(own))
            state.removeChild(state.getChildWithProperty("id", own->paramID), nullptr);
    state.setProperty("power_amp_selector", true, nullptr);
    state.setProperty("chain_order", static_cast<juce::int64>(chainOrder_.load(std::memory_order_relaxed)), nullptr);
    outputEffects_.save(state);
    if (cabinetFollowsSuggestion_)
        state.setProperty("cabinet_follow_suggested", true, nullptr);
    std::unique_ptr<juce::XmlElement> xml(state.createXml());

    // A factory circuit plays as its file ships when the state is read, so only what was chosen on it is saved. A build
    // that knows only whole sheets gets an empty one and no file, which clear the place; without them it keeps its circuit.
    const auto sheet = factorySheet(currentFile_);
    const bool factory = sheet != juce::File();
    xml->setAttribute("livewdf_json", juce::String((factory ? wdf::LiveWDFDocument() : currentDoc_).toJson()));
    for (const auto* name : {"livewdf_chosen", "livewdf_factory", "livewdf_file", "livewdf_eq_lite"})
        xml->removeAttribute(name); // a restored session's stay in the state
    if (const auto lite = savedEq(); lite.isNotEmpty())
        xml->setAttribute("livewdf_eq_lite", lite);
    // Factory files by their path in the factory folder, so a rig saved on one device names them on another.
    if (factory) {
        xml->setAttribute("livewdf_chosen", juce::String(currentDoc_.chosenOnFactory().toJson()));
        xml->setAttribute("livewdf_factory", sheet.getRelativePathFrom(FactorySchematics::folder()).replaceCharacter('\\', '/'));
    } else if (currentFile_.existsAsFile())
        xml->setAttribute("livewdf_file", currentFile_.getFullPathName());
    if (dsp_.load(std::memory_order_relaxed) == Dsp::nam) {
        xml->setAttribute("nam_name", namName_);
        xml->setAttribute("nam_hash", namHash_);
    }
    xml->setAttribute("trim_fixed", true);
    if (const auto unit = units(); !unit[0].ideal() || unitsDiffer(unit)) {
        xml->setAttribute("unit", juce::String(unit[0].toJson()));
        if (unitsDiffer(unit))
            xml->setAttribute("unit_right", juce::String(unit[1].toJson()));
    }
    if (chain::rig && !host_)
        saveQuickRigs(*xml);
    for (const auto& cable : cables()) {
        auto* saved = xml->createNewChildElement("CABLE");
        saved->setAttribute("from", cableEnd(cable.from) + (cable.from >= sendSource ? ":" + slot(cable.from - sendSource).sendJack() : ""));
        saved->setAttribute("to", cableEnd(cable.to));
        saved->setAttribute("jack", cable.jack);
    }
    for (const auto& slot : slots_)
        if (slot && slot->hasCircuit() && slot->slotIndex_ != chain::ampSlot) {
            juce::MemoryBlock slotState;
            slot->getStateInformation(slotState);
            xml->setAttribute(slot->slotPrefix_ + "state", slotState.toBase64Encoding());
        }

    copyXmlToBinary(*xml, destData);
}

namespace {
/// Factory circuits since merged into one file behind a switch: a session or preset naming the old file plays the
/// merged one there. A renamed card keeps the position its session or preset had (`keepPosition`).
struct MergedCircuit {
    const char *file, *merged, *control;
    int position;
};
constexpr int keepPosition = -1;
constexpr MergedCircuit mergedCircuits[] = {
    {"amps/Orange Rockerverb 50w - Clean Channel.livewdf", "amps/Orange Rockerverb 50w.livewdf", "Channel", 0},
    {"amps/Orange Rockerverb 50w - Dirty Channel.livewdf", "amps/Orange Rockerverb 50w.livewdf", "Channel", 1},
    {"pedals_fx/Jordan Boss Tone - Version 1.livewdf", "pedals_fx/Jordan Boss Tone.livewdf", "Version", 0},
    {"pedals_fx/Jordan Boss Tone - Version 2.livewdf", "pedals_fx/Jordan Boss Tone.livewdf", "Version", 1},
    {"pedals_fx/Jordan Boss Tone - Version 3.livewdf", "pedals_fx/Jordan Boss Tone.livewdf", "Version", 2},
    {"amps/Diezel VH4 - Channel 3.livewdf", "amps/Diezel VH4.livewdf", "", keepPosition},
    {"amps/EVH 5150 III 100S Stealth - Channel 3.livewdf", "amps/EVH 5150 III 100S Stealth.livewdf", "", keepPosition},
    {"amps/ENGL E530 - Lead Hi Gain.livewdf", "amps/ENGL E530.livewdf", "", keepPosition},
    {"amps/Peavey 5150 - Lead.livewdf", "amps/Peavey 5150.livewdf", "", keepPosition},
    {"amps/Soldano SLO-100 - Overdrive.livewdf", "amps/Soldano SLO-100.livewdf", "", keepPosition},
    {"amps/Mesa Boogie Mark IIC+ - Lead.livewdf", "amps/Mesa Boogie Mark IIC+.livewdf", "", keepPosition},
    {"amps/Marshall 2555 Silver Jubilee - Lead.livewdf", "amps/Marshall 2555 Silver Jubilee.livewdf", "", keepPosition},
    {"amps/Laney GH100L - Drive.livewdf", "amps/Laney GH100L.livewdf", "", keepPosition},
    {"amps/Vox AC30 - Top Boost.livewdf", "amps/Vox AC30.livewdf", "", keepPosition},
    {"amps/Fender Tweed Deluxe 5E3 - Instrument.livewdf", "amps/Fender Tweed Deluxe 5E3.livewdf", "", keepPosition},
    {"amps/Fender Tweed Champ 5F1 - Input 1.livewdf", "amps/Fender Tweed Champ 5F1.livewdf", "", keepPosition},
    {"amps/Marshall JCM800 2203 - High Input.livewdf", "amps/Marshall JCM800 2203.livewdf", "", keepPosition},
    {"amps/Marshall 1959 Super Lead - Jumped.livewdf", "amps/Marshall 1959 Super Lead.livewdf", "", keepPosition},
    {"amps/Marshall Major 1967 - Jumped.livewdf", "amps/Marshall Major 1967.livewdf", "", keepPosition},
    {"pedals_fx/Noise Gate (DSP).livewdf", "pedals_fx/NS-2 (DSP).livewdf", "", keepPosition},
};

juce::String circuitName(const char* file) {
    return juce::String(file).fromLastOccurrenceOf("/", false, false).upToLastOccurrenceOf(".", false, false);
}
} // namespace

juce::String LiveWDFPluginProcessor::mergedCircuitName(const juce::String& name) {
    const auto merged = std::ranges::find_if(mergedCircuits, [&](const auto& circuit) { return circuitName(circuit.file) == name; });
    return merged != std::end(mergedCircuits) ? circuitName(merged->merged) : name;
}

// JUCE reads an attribute in time quadratic in its escaped characters, and every quote of the sheet is one. Element
// text reads in linear time, so the sheet is parsed as that.
std::unique_ptr<juce::XmlElement> LiveWDFPluginProcessor::readState(const void* data, int sizeInBytes) {
    std::string state(static_cast<const char*>(data), static_cast<size_t>(std::max(sizeInBytes, 0)));
    const std::string name = " livewdf_json=\"";
    const auto at = state.find(name), text = at + name.size();
    const auto end = at == std::string::npos ? at : state.find('"', text);
    const auto sheet = end == std::string::npos ? nullptr
        : juce::parseXML("<sheet>" + juce::String::fromUTF8(state.data() + text, static_cast<int>(end - text)) + "</sheet>");
    if (!sheet)
        return getXmlFromBinary(data, sizeInBytes);
    state.erase(at, end + 1 - at);
    auto xml = getXmlFromBinary(state.data(), static_cast<int>(state.size()));
    if (xml)
        xml->setAttribute("livewdf_json", sheet->getAllSubText());
    return xml;
}

void LiveWDFPluginProcessor::setStateInformation(const void* data, int sizeInBytes) {
    const auto xmlState = readState(data, sizeInBytes);
    if (xmlState != nullptr && xmlState->hasTagName(apvts_.state.getType())) {
        finishSwap();
        std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
        if (!host_ && !committing_)
            rigEdited_ = Edited::replaced;
        // Reloading an earlier session into an existing instance must restore the settings it predates.
        auto state = juce::ValueTree::fromXml(*xmlState);
        const auto restoreMissing = [&](const char* id, float value) {
            if (!state.getChildWithProperty("id", id).isValid())
                state.appendChild(juce::ValueTree{"PARAM", {{"id", id}, {"value", value}}}, nullptr);
        };
        restoreMissing("preview_pad", 0.0f);
        restoreMissing("stereo", 0.0f);
        state.removeChild(state.getChildWithProperty("id", "full_ready"), nullptr);
        // States from before the per-kind switches carry one power_amp_profile switch for every kind.
        const auto profile = state.getChildWithProperty("id", "power_amp_profile");
        for (const auto* id : liteSwitches)
            restoreMissing(id, profile.isValid() && static_cast<float>(profile.getProperty("value")) > 0.5f ? 2.0f : 1.0f);
        state.removeChild(profile, nullptr);
        restoreMissing("chain_input", 0.0f);
        restoreMissing("match_output", 1.0f);
        restoreMissing("output_master", 0.0f);
        restoreMissing("amp_make_up", 0.0f);
        for (const auto& slot : chain::circuitSlots)
            for (const char* name : {"_makeup", "_sidechain"})
                restoreMissing((juce::String(slot.id) + name).toRawUTF8(), 0.0f);
        auto powerAmpState = state.getChildWithProperty("id", "power_amp");
        if (!powerAmpState.isValid())
            state.appendChild(juce::ValueTree{"PARAM", {{"id", "power_amp"}, {"value", 2.0f}}}, nullptr);
        else if (!static_cast<bool>(state.getProperty("power_amp_selector", false)))
            powerAmpState.setProperty("value", static_cast<float>(powerAmpState.getProperty("value")) > 0.5f ? 2.0f : 0.0f, nullptr);
        state.setProperty("power_amp_selector", true, nullptr);
        restoreMissing("cab_enabled", 0.0f);
        restoreMissing("cab_tightness", 50.0f);
        restoreMissing("cab_transparency", 15.0f);
        restoreMissing("cab_adjust_on", 0.0f);
        restoreMissing("reverb_mix", 0.0f);
        restoreMissing("reverb_size", 100.0f);
        restoreMissing("reverb_predelay", 0.0f);
        restoreMissing("circuit_bypass", 0.0f);
        restoreMissing("card_oversampling", 0.0f);
        for (const auto id : portParameterIds) restoreMissing(id, 0.f);
        if (synthParameters) {
            restoreMissing("bend_range", 2.f);
            restoreMissing("velocity_level", 0.f);
            restoreMissing("velocity_cutoff", 0.f);
            restoreMissing("ext_noise", 0.f);
            restoreMissing("keys", 0.f);
        }
        for (int i = 0; patches_[0] && i < kMaxPatchJacks; ++i)
            restoreMissing(("jack_" + juce::String(i)).toRawUTF8(), 0.f);
        // A retired factory cabinet id follows the circuit's suggestion instead.
        const auto storedCabinet = state.getProperty("cabinet_ir_factory").toString();
        const auto cabinets = OutputEffects::factoryImpulses(false);
        const bool retiredCabinet = storedCabinet.isNotEmpty() && std::none_of(cabinets.begin(), cabinets.end(),
            [&](const auto& cabinet) { return storedCabinet == cabinet.id; });
        cabinetFollowsSuggestion_ = retiredCabinet || static_cast<bool>(state.getProperty("cabinet_follow_suggested", false));
        state.removeProperty("cabinet_follow_suggested", nullptr);
        // The echo's own controls were replaced by its Delay slot device; kept, they would migrate again on every load.
        const auto legacy = [&](const char* id) { return xmlState->getChildByAttribute("id", id); };
        savedParameters_.clear();
        plugged_ = {};
        for (const auto* saved : xmlState->getChildWithTagNameIterator("PARAM"))
            savedParameters_.add(saved->getStringAttribute("id"));
        for (const auto* id : {"echo_mix", "echo_type", "echo_delay", "echo_feedback", "chorus", "chorus_rate", "chorus_depth"})
            state.removeChild(state.getChildWithProperty("id", id), nullptr);
        outputEffects_.restore(state);
        std::vector<Cable> cables;
        for (auto cable = state.getChildWithName("CABLE"); cable.isValid(); cable = state.getChildWithName("CABLE")) {
            if (const int from = cableEnd(cable["from"].toString()), to = cableEnd(cable["to"].toString()); from != unknownEnd && to >= 0)
                cables.push_back({from, to, cable["jack"].toString()});
            state.removeChild(cable, nullptr);
        }
        {
            const std::lock_guard lock(cablesMutex_);
            cables_ = std::move(cables);
        }
        apvts_.replaceState(state);
        dynamic_cast<StereoCircuits*>(apvts_.getParameter("stereo"))->chosen = true;
        // A host move not yet played belongs to the state being replaced, and the restored documents carry the throws.
        for (auto* parameter : getParameters())
            if (auto* own = dynamic_cast<SwitchThrow*>(parameter))
                own->moved = false;
        forcePhoneSettings();
        const auto word = static_cast<std::uint64_t>(static_cast<juce::int64>(
            state.getProperty("chain_order", static_cast<juce::int64>(chain::pack(chain::defaultOrder)))));
        const auto saved = [&](int circuits) { return legacy("echo_mix") && state.hasProperty("chain_order") ? chain::withoutEcho(word, circuits) : word; };
        auto order = chain::unpack(saved(chain::cabUnit));
        const auto removed = chain::valid(order) ? word >> chain::removedShift << chain::removedShift : 0;
        for (int circuits = chain::cabUnit; !chain::valid(order) && circuits >= 7; --circuits)
            order = chain::upgrade(saved(circuits), circuits);
        chainOrder_.store(chain::pack(chain::valid(order) ? order : chain::defaultOrder) | removed, std::memory_order_relaxed);

        const auto unit = xmlState->getStringAttribute("unit");
        setUnits(wdf::Unit::parse(unit.toStdString()), wdf::Unit::parse(xmlState->getStringAttribute("unit_right", unit).toStdString()));
        // Restore custom LiveWDF JSON document
        if (xmlState->hasAttribute("livewdf_json")) {
            std::string jsonStr = xmlState->getStringAttribute("livewdf_json").toStdString();
            wdf::LiveWDFDocument doc;
            std::string err;
            bool read = wdf::LiveWDFDocument::fromJson(jsonStr, doc, err);
            // An older build keeps `livewdf_chosen` beside the sheet it saves, so a sheet wins.
            const bool chosenOnly = read && doc.components.empty() && xmlState->hasAttribute("livewdf_chosen");
            if (chosenOnly) {
                jsonStr = xmlState->getStringAttribute("livewdf_chosen").toStdString();
                read = wdf::LiveWDFDocument::fromJson(jsonStr, doc, err);
            }
            if (read) {
                // The APVTS state was restored above; that is the user's knob
                // state. Do not overwrite it with the document's saved `pos`.
                const char* place = chosenOnly ? "livewdf_factory" : "livewdf_file";
                const auto saved = xmlState->getStringAttribute(place);
                const auto merged = std::ranges::find_if(mergedCircuits, [&](const auto& circuit) { return saved == circuit.file; });
                const auto file = FactorySchematics::current(FactorySchematics::folder().getChildFile(merged != std::end(mergedCircuits) ? merged->merged : saved));
                const bool factory = xmlState->hasAttribute(place) && file.existsAsFile();
                const bool documentChanged = chosenOnly ? currentFile_ != file || currentDoc_.chosenOnFactory().toJson() != jsonStr
                                                        : currentDoc_.toJson() != jsonStr;
                // A capture saved with its own Input knob: TRIM plays that level now, and Output takes the Input's place.
                if (doc.name == chain::namCapture && std::ranges::count(doc.components, "pot", &wdf::SchematicComponent::type) == 2) {
                    auto* input = knobParameters().getParameter(potParameterId(0));
                    auto* trim = apvts_.getParameter("input_trim");
                    trim->setValueNotifyingHost(trim->convertTo0to1(48.f * input->getValue() - 24.f));
                    input->setValueNotifyingHost(knobParameters().getParameter(potParameterId(1))->getValue());
                }
                const auto savedParts = doc.components;
                // The plugin cannot edit a circuit, so one saved from a factory file plays that file as it ships now.
                bool missing = chosenOnly;
                if (const auto drawn = factory && file.isAChildOf(FactorySchematics::folder()) ? factorySheet(file, err) : nullptr) {
                    doc.followFactory(*drawn);
                    missing = false;
                    for (auto& part : doc.components)
                        if (const auto label = part.properties.find("label"); merged != std::end(mergedCircuits)
                            && merged->position != keepPosition && label != part.properties.end() && label->second == merged->control) {
                            part.properties.try_emplace("drawnSelect", std::to_string(wdf::switchResPosition(part)));
                            part.properties["select"] = std::to_string(merged->position);
                        }
                }
                // A session from a build with fewer knobs holds the rest on its sheet alone, and one from before a sheet's
                // added knob has whatever another device left in that parameter.
                const auto addedSince = [&](const wdf::LiveControlGroup& group) {
                    const auto part = std::ranges::find(doc.components, group.members.front().id, &wdf::SchematicComponent::id);
                    return part->properties.contains("added") && std::ranges::none_of(savedParts, [&](const auto& saved) { return saved.id == part->id && saved.properties.contains("added"); });
                };
                const auto groups = wdf::potControlGroups(doc);
                for (int i = 0; i < std::min(kMaxPotKnobs, static_cast<int>(groups.size())); ++i)
                    if ((i >= potsBeforeTwentyFour && !(host_ ? host_ : this)->savedParameters_.contains(potParameterId(i)))
                        || addedSince(groups[static_cast<size_t>(i)]))
                        knobParameters().getParameter(potParameterId(i))->setValueNotifyingHost(static_cast<float>(drawnKnob(doc, groups[static_cast<size_t>(i)])));
                if (missing)
                    doc = {};
                restoreEq(xmlState->getStringAttribute("livewdf_eq_lite"));
                const bool loaded = doc.components.empty() ? (clearCircuit(), true) : loadCircuitDocument(doc, false);
                if (missing)
                    lastError_ = "This version has no " + saved.toStdString() + ", which the session plays";
                if (loaded && documentChanged)
                    restoredDocumentRevision_.fetch_add(1, std::memory_order_release);
                // The file it came from, so the editor steps on from it and Reload re-reads it.
                if (loaded && factory)
                    currentFile_ = file;
                if (loaded)
                    setKind(factory ? file.getFileNameWithoutExtension().toStdString() : doc.name);
                if (loaded && dsp_.load(std::memory_order_relaxed) == Dsp::nam)
                    loadNamCapture(xmlState->getStringAttribute("nam_name"), xmlState->getStringAttribute("nam_hash"));
            }
        }
        // Builds up to 0.1.37 could leave a trim at -24 dB, a level correction that never belonged in the knob.
        for (const auto* id : {"input_trim", "amp_input_trim"})
            if (auto* trim = apvts_.getParameter(id); trim && !xmlState->hasAttribute("trim_fixed")
                && trim->convertFrom0to1(trim->getValue()) <= -24.f)
                trim->setValueNotifyingHost(trim->convertTo0to1(0.f));
        // A session from before the chain has no slot states and plays the amp alone.
        bool slotsChanged = false;
        for (auto& slot : slots_) {
            juce::MemoryBlock slotState;
            if (!slot || slot->slotIndex_ == chain::ampSlot)
                continue;
            slotsChanged |= slot->hasCircuit();
            if (slotState.fromBase64Encoding(xmlState->getStringAttribute(slot->slotPrefix_ + "state")) && slotState.getSize() > 0) {
                slot->setStateInformation(slotState.getData(), static_cast<int>(slotState.getSize()));
                slotsChanged = true;
            } else {
                slot->clearCircuit();
            }
        }
        // Sessions from before the Leslie was a Mod slot device kept it as a switch in the Echo block.
        if (const auto* leslie = legacy("leslie"); chain::rig && !host_ && leslie != nullptr && leslie->getDoubleAttribute("value") > 0.5
            && !slot(chain::modulationSlot).hasCircuit() && slot(chain::modulationSlot).loadCircuitFromFile(
                FactorySchematics::folder().getChildFile("pedals_fx").getChildFile(juce::String(std::string(chain::leslie)) + ".livewdf"))) {
            auto& mod = slot(chain::modulationSlot);
            for (const auto& [i, id, scale] : {std::tuple{0, "leslie_fast", 1.0}, std::tuple{1, "leslie_drive", 0.01}, std::tuple{2, "leslie_mix", 0.01}})
                if (const auto* knob = legacy(id))
                    mod.knobParameters().getParameter(mod.potParameterId(i))->setValueNotifyingHost(static_cast<float>(knob->getDoubleAttribute("value") * scale));
            slotsChanged = true;
        }
        // And from before the echo was a Delay slot device, a block of its own; its level becomes the slot's Mix.
        const auto* echoType = legacy("echo_type");
        const auto echo = echoType != nullptr && echoType->getDoubleAttribute("value") > 0.5 ? chain::tapeEcho : chain::digitalEcho;
        if (const auto* level = legacy("echo_mix"); chain::rig && !host_ && level != nullptr && level->getDoubleAttribute("value") > 0.0
            && !slot(chain::delaySlot).hasCircuit() && slot(chain::delaySlot).loadCircuitFromFile(
                FactorySchematics::folder().getChildFile("pedals_fx").getChildFile(juce::String(std::string(echo)) + ".livewdf"))) {
            auto& delay = slot(chain::delaySlot);
            const std::tuple<const char*, double, double> knobs[] = {{"echo_delay", 0.0, OutputEffects::maxEchoDelayMs},
                {"echo_feedback", 0.0, 95.0}, {"chorus", 0.0, 1.0}, {"chorus_rate", 0.1, 4.9}, {"chorus_depth", 0.0, 100.0}};
            for (int i = 0; i < 5; ++i)
                if (const auto& [id, offset, scale] = knobs[i]; legacy(id) != nullptr)
                    delay.knobParameters().getParameter(delay.potParameterId(i))->setValueNotifyingHost(
                        static_cast<float>((legacy(id)->getDoubleAttribute("value") - offset) / scale));
            if (echo == chain::digitalEcho)
                delay.knobParameters().getParameter(delay.potParameterId(5))->setValueNotifyingHost(1.0f);
            auto& mix = *delay.apvts_.getParameter("mix");
            mix.setValueNotifyingHost(mix.convertTo0to1(static_cast<float>(level->getDoubleAttribute("value"))));
            apvts_.getParameter("delay_bypass")->setValueNotifyingHost(0.0f);
            slotsChanged = true;
        }
        syncSlotSettings();
        if (slotsChanged)
            restoredDocumentRevision_.fetch_add(1, std::memory_order_release);
        if (retiredCabinet)
            selectSuggestedCabinet();
        if (xmlState->hasAttribute("quick_rigs")) {
            const auto files = juce::StringArray::fromLines(xmlState->getStringAttribute("quick_rigs"));
            for (int i = 0; i < kQuickRigs; ++i)
                quickRigs_[static_cast<size_t>(i)].file = files[i].isEmpty() ? juce::File() : FactorySchematics::current(juce::File(files[i]));
            activeRig_ = requestedRig_ = xmlState->getIntAttribute("quick_rig", -1);
        }
        followSwitchParameters(); // a host passes on only a write that differs from what the parameter shows
        updateReportedLatency();
    }
}

namespace {
bool setsChain(const juce::String& id) {
    return std::any_of(chain::circuitSlots.begin(), chain::circuitSlots.end(), [&](const auto& slot) { return id.startsWith(juce::String(slot.id) + "_"); })
        || id.startsWith("pot_") || id.startsWith("switch_") || id.startsWith("jack_") || id.startsWith("velocity_") || id == "ext_noise" || id.startsWith("power_amp") || id.startsWith("cab_") || id.startsWith("echo_") || id.startsWith("reverb_")
        || id.startsWith("chorus") || id.startsWith("leslie") || id == "chain_input" || id.startsWith("lite_block") || id == "card_oversampling";
}
} // namespace

bool LiveWDFPluginProcessor::loadRigPreset(const juce::XmlElement& saved) {
    if (!saved.hasTagName(apvts_.state.getType()))
        return false;
    juce::XmlElement copy(saved);
    for (const auto& unit : chain::circuitSlots)
        for (const auto& [file, merged, control, position] : mergedCircuits)
            if (const auto id = juce::String(unit.id) + "_file"; copy.getStringAttribute(id) == file) {
                copy.setAttribute(id, merged);
                if (position == keepPosition)
                    continue;
                auto* knob = copy.createNewChildElement("SWITCH");
                knob->setAttribute("slot", unit.id);
                knob->setAttribute("name", control);
                knob->setAttribute("value", position);
            }
    const juce::XmlElement& preset = copy;
    std::lock_guard<std::recursive_mutex> loadLock(loadMutex_);
    const auto player = apvts_.copyState().createXml();
    juce::XmlElement state(preset);
    state.deleteAllChildElements();
    state.removeAttribute("quick_rigs");
    state.removeAttribute("quick_rig");
    state.setAttribute("modern_keys", player->getStringAttribute("modern_keys"));
    // Kept in the state, the files would load again at their drawn knobs when this state is loaded, as a quick rig's is.
    for (const auto& unit : chain::circuitSlots)
        state.removeAttribute(juce::String(unit.id) + "_file");
    for (const juce::XmlElement* source : {&preset, static_cast<const juce::XmlElement*>(player.get())})
        for (const auto* param : source->getChildWithTagNameIterator("PARAM"))
            if (setsChain(param->getStringAttribute("id")) == (source == &preset))
                state.addChildElement(new juce::XmlElement(*param));
    for (const auto* cable : preset.getChildWithTagNameIterator("CABLE"))
        state.addChildElement(new juce::XmlElement(*cable));
    state.setAttribute("trim_fixed", true);
    juce::MemoryBlock block;
    copyXmlToBinary(state, block);
    // The switch is the player's, not the preset's.
    auto& stereoChosen = dynamic_cast<StereoCircuits*>(apvts_.getParameter("stereo"))->chosen;
    const bool chosen = stereoChosen;
    setStateInformation(block.getData(), static_cast<int>(block.getSize()));
    stereoChosen = chosen;

    for (int i = 0; i < static_cast<int>(chain::circuitSlots.size()); ++i) {
        const auto id = juce::String(chain::circuitSlots[static_cast<size_t>(i)].id);
        const auto file = preset.getStringAttribute(id + "_file"), unit = preset.getStringAttribute(id + "_unit");
        if (file.isNotEmpty())
            slot(i).setUnits(wdf::Unit::parse(unit.toStdString()), wdf::Unit::parse(preset.getStringAttribute(id + "_unit_right", unit).toStdString()));
        if (file.isNotEmpty() && !slot(i).loadCircuitFromFile(FactorySchematics::folder().getChildFile(file)))
            return false;
    }
    for (const auto* knob : preset.getChildIterator()) {
        const bool isSwitch = knob->hasTagName("SWITCH");
        if (!isSwitch && !knob->hasTagName("KNOB"))
            continue;
        const auto at = std::find_if(chain::circuitSlots.begin(), chain::circuitSlots.end(),
                                     [&](const auto& slot) { return knob->getStringAttribute("slot") == slot.id; });
        if (at == chain::circuitSlots.end())
            return false;
        auto& circuit = slot(static_cast<int>(at - chain::circuitSlots.begin()));
        const auto name = knob->getStringAttribute("name");
        const double value = knob->getDoubleAttribute("value");
        if (circuit.setControl(isSwitch, name, value))
            continue;
        if (isSwitch || name != "Mix")
            return false;
        circuit.apvts_.getParameter("mix")->setValueNotifyingHost(static_cast<float>(value / 10.0));
    }
    restoredDocumentRevision_.fetch_add(1, std::memory_order_release);
    return true;
}

bool LiveWDFPluginProcessor::setControl(bool isSwitch, const juce::String& name, double value) {
    const auto groups = isSwitch ? getSwitchGroups() : getPotGroups();
    const auto group = std::find_if(groups.begin(), groups.end(), [&](const auto& g) { return name.equalsIgnoreCase(juce::String(g.name)); });
    const int index = static_cast<int>(group - groups.begin());
    if (group == groups.end() || (!isSwitch && index >= kMaxPotKnobs))
        return false;
    if (isSwitch)
        setSwitchGroupPosition(index, static_cast<int>(std::clamp(value, 0.0, static_cast<double>(getSwitchGroupThrowCount(index)))));
    else
        knobParameters().getParameter(potParameterId(index))->setValueNotifyingHost(static_cast<float>(std::clamp(value / 10.0, 0.0, 1.0)));
    return true;
}

void LiveWDFPluginProcessor::loadDevicePreset(const wdf::json::Value& preset) {
    for (const bool isSwitch : {false, true})
        for (const auto& [name, value] : preset[isSwitch ? "switches" : "knobs"].objVal)
            if (value.isNumber())
                setControl(isSwitch, name, value.numVal);
}

wdf::json::Value LiveWDFPluginProcessor::devicePreset() {
    wdf::json::Value preset(wdf::json::Type::Object);
    const auto knobs = getPotGroups(), switches = getSwitchGroups();
    for (int i = 0; i < std::min(kMaxPotKnobs, static_cast<int>(knobs.size())); ++i)
        preset["knobs"][knobs[static_cast<size_t>(i)].name] = 10.0 * knobParameters().getParameter(potParameterId(i))->getValue();
    for (int i = 0; i < static_cast<int>(switches.size()); ++i)
        preset["switches"][switches[static_cast<size_t>(i)].name] = getSwitchGroupPosition(i);
    return preset;
}

void LiveWDFPluginProcessor::assignQuickRig(int index, const juce::File& file) {
    if (index != kPickedRig)
        dropChanges();
    quickRigs_[static_cast<size_t>(index)].file = file;
    // A new preset on the playing block has to be switched to again.
    if (activeRig_ == index)
        activeRig_ = index == kPickedRig ? restingRig_ : -1;
    requestedRig_ = file == juce::File() ? activeRig_ : index;
}

bool LiveWDFPluginProcessor::heard() const {
    return std::chrono::steady_clock::now().time_since_epoch()
        - std::chrono::steady_clock::duration(blockStartNs_.load(std::memory_order_relaxed)) <= std::chrono::milliseconds(500);
}

void LiveWDFPluginProcessor::loadRig(const juce::File& file, std::function<void(bool)> done) {
    if (!chain::rig || isNonRealtime() || !oversamplersPrepared_ || !heard())
        return loadAsync(rigPresetLoad(file), std::move(done));
    dropChanges();
    pickedDone_ = std::move(done);
    quickRigs_[kPickedRig].built = juce::File(); // the same preset again starts from its own knobs
    assignQuickRig(kPickedRig, file);
}

bool LiveWDFPluginProcessor::buildsBeside() const {
    const auto swap = swap_.load(std::memory_order_acquire);
    // Another rig still building would hold this one up for seconds, and one just picked would be lost.
    return chain::rig && !quickRig_ && !isNonRealtime() && oversamplersPrepared_ && heard() && (swap == Swap::idle || swap == Swap::toHost)
        && (!changes_.empty() || (!loading() && requestedRig_ == activeRig_ && std::ranges::none_of(quickRigs_, [](const auto& rig) { return rig.building.valid(); })));
}

void LiveWDFPluginProcessor::changeRig(std::function<bool(LiveWDFPluginProcessor&)> load, std::function<void(bool)> done, const void* target, bool playing) {
    if (!buildsBeside() || (!playing && changes_.empty()))
        return loadAsync([this, load = std::move(load)] { return load(*this); }, std::move(done), target);
    std::function<void(bool)> replaced;
    if (const auto same = std::ranges::find(changes_, target, &RigChange::target); same != changes_.end())
        replaced = std::move(same->done), changes_.erase(same);
    changes_.push_back({std::move(load), std::move(done), target});
    rigEdited_ = Edited::changed;
    hurry_.store(true, std::memory_order_relaxed);
    if (replaced)
        replaced(false);
    // A click builds at once; options come in the timer, several at a time.
    if (const std::unique_lock lock(loadMutex_, std::try_to_lock); lock && target != &changes_)
        serviceQuickRigs();
}

void LiveWDFPluginProcessor::dropChanges() {
    if (!changes_.empty())
        assignQuickRig(kPickedRig, {});
    for (const auto& change : std::exchange(changes_, {}))
        if (change.done && change.target != &changes_) // an option still differs, so it is asked for again
            change.done(false);
}

std::vector<juce::AudioProcessorParameter*> LiveWDFPluginProcessor::rigParameters() const {
    std::vector<juce::AudioProcessorParameter*> all(getParameters().begin(), getParameters().end());
    for (const auto& slot : slots_)
        all.insert(all.end(), slot->getParameters().begin(), slot->getParameters().end());
    return all;
}

// What was moved here while the change built goes to the stand-in, and what the change moved comes to this chain.
void LiveWDFPluginProcessor::exchangeSettings() {
    const auto own = rigParameters(), theirs = standIn_->rigParameters();
    for (size_t i = 0; i < own.size(); ++i) {
        const auto id = static_cast<juce::RangedAudioParameter*>(own[i])->getParameterID();
        const bool moved = std::abs(theirs[i]->getValue() - before_[i]) > 1e-5f
            && (i >= static_cast<size_t>(getParameters().size()) || setsChain(id) || id == "stereo");
        if (moved)
            arriving_.emplace_back(own[i], theirs[i]);
        else if (const float value = own[i]->getValue(); theirs[i]->getValue() != value)
            theirs[i]->setValueNotifyingHost(value);
    }
}

void LiveWDFPluginProcessor::takeArriving() {
    auto& stereoChosen = dynamic_cast<StereoCircuits*>(apvts_.getParameter("stereo"))->chosen;
    const bool chosen = stereoChosen;
    for (const auto& [own, theirs] : std::exchange(arriving_, {}))
        own->setValueNotifyingHost(theirs->getValue());
    stereoChosen = chosen;
}

void LiveWDFPluginProcessor::copyParameters(LiveWDFPluginProcessor& from, LiveWDFPluginProcessor& to, bool chain, bool player) {
    const auto &own = from.getParameters(), &theirs = to.getParameters();
    // Two rigs have the same layout, so a parameter keeps its index and what it sets; a slot is copied whole.
    static const auto ofChain = [&] {
        std::vector<bool> kinds;
        for (const auto* parameter : own)
            kinds.push_back(setsChain(static_cast<const juce::RangedAudioParameter*>(parameter)->getParameterID()));
        return kinds;
    }();
    for (int i = 0; i < own.size(); ++i)
        if (const float value = own[i]->getValue(); (ofChain[static_cast<size_t>(i)] ? chain : player) && theirs[i]->getValue() != value)
            theirs[i]->setValueNotifyingHost(value);
}

void LiveWDFPluginProcessor::copyRigSettings(LiveWDFPluginProcessor& from, LiveWDFPluginProcessor& to) {
    copyParameters(from, to, true, false);
    for (size_t i = 0; i < slots_.size(); ++i)
        copyParameters(*from.slots_[i], *to.slots_[i], true, true);
}

void LiveWDFPluginProcessor::loadAsync(std::function<bool()> load, std::function<void(bool)> done, const void* target) {
    if (loading_.valid()) {
        // A replaced request is told it failed once the running one is done, so nothing is loading when it hears.
        if (const auto same = std::ranges::find(nextLoads_, target, &PendingLoad::target); same != nextLoads_.end()) {
            if (same->done)
                loadDone_ = [first = std::move(loadDone_), replaced = std::move(same->done)](bool loaded) {
                    if (first)
                        first(loaded);
                    replaced(false);
                };
            nextLoads_.erase(same);
        }
        nextLoads_.push_back({std::move(load), std::move(done), target});
        return;
    }
    loadDone_ = std::move(done);
    loading_ = std::async(std::launch::async, stoppable([this, load = std::move(load)] {
        finishSwap();
        return load();
    }));
}

bool LiveWDFPluginProcessor::finishLoad() {
    if (!loading_.valid())
        return true;
    if (loading_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return false;
    const bool loaded = loading_.get();
    if (const auto done = std::exchange(loadDone_, {}))
        done(loaded);
    if (!nextLoads_.empty()) {
        auto next = std::move(nextLoads_.front());
        nextLoads_.erase(nextLoads_.begin());
        loadAsync(std::move(next.load), std::move(next.done), next.target);
    }
    return !loading_.valid();
}

void LiveWDFPluginProcessor::runTimers(bool run) {
    run ? startTimerHz(10) : stopTimer();
}

bool LiveWDFPluginProcessor::settling() const {
    return settledTransferJob_.valid() || std::any_of(slots_.begin(), slots_.end(), [](const auto& slot) { return slot && slot->settling(); });
}

bool LiveWDFPluginProcessor::liteSwitched() const {
    return (attemptedPowerAmpProfile_ != liteRequested(liteSwitch_) && !lfoEngine_
            && (!voiceLoaded_ || (currentDoc_.instrument && !currentDoc_.instrument->voices.empty())))
        || attemptedPreampLite_ != preampLiteChoice()
        // Live, a modulation Lite fades out over a warm-up; an export loads Full settled instead.
        || (isNonRealtime() && !liteRequested(liteSwitch_) && (modulationLanes_[0].mix > 0. || modulationLanes_[1].mix > 0.));
}

bool LiveWDFPluginProcessor::fullReady() const {
    if (loading())
        return false;
    std::unique_lock lock(loadMutex_, std::try_to_lock);
    if (!lock.owns_lock()) // the knob thread has it for a moment
        return parameters_.fullReady->getValue() > .5f;
    if (pendingPrepare_ || swap_.load(std::memory_order_relaxed) != Swap::idle)
        return false;
    const auto ready = [](const LiveWDFPluginProcessor& unit) {
        if (unit.dsp_.load(std::memory_order_relaxed) != Dsp::none)
            return true;
        if (unit.liteSwitched() || unit.sideState_.load(std::memory_order_relaxed) != 0 || unit.eqJob_.valid())
            return false;
        // A synth has no input to compile a plan for: its engines are all it waits for.
        return unit.litePlaying() || (unit.leftEngine_ && (unit.inSourceIndex_ < 0
            || (!unit.settledTransferJob_.valid() && !unit.pendingSettledTransfer_.load(std::memory_order_relaxed)
                && (unit.compiledPreviewRequested() ? unit.previewPrepared_ : unit.leftEngine_->circuitPlanPrepared()))));
    };
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (slotPlaying(i) && !ready(i == chain::ampSlot ? *this : *slots_[static_cast<size_t>(i)]))
            return false;
    return !loopSplit_ || ready(*slots_[chain::ampSlot]);
}

bool LiveWDFPluginProcessor::canPlay() const {
    if (Calibration::running() || preparing_.load(std::memory_order_acquire) || loading())
        return false;
    std::unique_lock lock(loadMutex_, std::try_to_lock);
    if (!lock.owns_lock())
        return parameters_.canPlay->getValue() > .5f;
    if (!oversamplersPrepared_)
        return false;
    // As prepareBlock's previewLoading, whose block is silent.
    const auto waits = [](const LiveWDFPluginProcessor& unit) {
        return unit.leftEngine_ && unit.compiledPreviewRequested() && !unit.isNonRealtime() && unit.outputOnlyPreviewAllowed_
            && !unit.previewPrepared_ && unit.previewLoadOverruns_ >= 4 && unit.sideState_.load(std::memory_order_relaxed) == 0 && !unit.liteOnly();
    };
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (slotPlaying(i) && waits(i == chain::ampSlot ? *this : *slots_[static_cast<size_t>(i)]))
            return false;
    return !loopSplit_ || !waits(*slots_[chain::ampSlot]);
}

// The stand-in's state, so whatever was changed on it since the click is kept; its files keep Reload working.
bool LiveWDFPluginProcessor::commitStandIn() {
    const std::lock_guard loadLock(loadMutex_);
    if (committed_ || committing_)
        return false;
    const juce::ScopedValueSetter<bool> committing(committing_, true);
    takeArriving();
    copyRigSettings(*this, *standIn_);
    juce::MemoryBlock state;
    standIn_->getStateInformation(state);
    const auto xml = getXmlFromBinary(state.getData(), static_cast<int>(state.getSize()));
    const bool loaded = xml != nullptr && loadRigPreset(*xml);
    for (int i = 0; i < static_cast<int>(chain::circuitSlots.size()); ++i)
        slot(i).currentFile_ = standIn_->slot(i).currentFile_;
    committed_ = true;
    return loaded;
}

void LiveWDFPluginProcessor::finishSwap() {
    if (host_)
        return host_->finishSwap();
    if (auto none = Edited::no; !committing_)
        rigEdited_.compare_exchange_strong(none, Edited::changed);
    while (swap_.load(std::memory_order_acquire) == Swap::toStandIn) {
        hurry_.store(true, std::memory_order_relaxed);
        swapWithoutAudio();
        juce::Thread::sleep(1);
    }
    if (swap_.load(std::memory_order_acquire) != Swap::committing)
        return;
    const std::lock_guard loadLock(loadMutex_);
    commitStandIn();
    edited_ = edited_ || !committing_;
}

// Without audio nothing fades, so the swap moves on here.
void LiveWDFPluginProcessor::swapWithoutAudio() {
    if (heard() || inSwap_.exchange(true))
        return;
    if (const auto swap = swap_.load(std::memory_order_acquire); swap == Swap::toStandIn) {
        from_ = standIn_;
        swap_.store(Swap::committing, std::memory_order_release);
    } else if (swap == Swap::toHost)
        swap_.store(Swap::idle, std::memory_order_release);
    inSwap_ = false;
}

void LiveWDFPluginProcessor::serviceQuickRigs() {
    // A change still building starts over from this chain as it is now.
    if (const auto edited = rigEdited_.exchange(Edited::no); edited == Edited::replaced)
        dropChanges();
    else if (edited == Edited::changed && !changes_.empty())
        assignQuickRig(kPickedRig, juce::File::getSpecialLocation(juce::File::tempDirectory).getChildFile("change " + juce::String(++changed_)));
    startQuickRig();
    swapWithoutAudio();
    const auto swap = swap_.load(std::memory_order_acquire);
    if (swap == Swap::committing || (swap == Swap::toStandIn && (arriving_.empty() || !oldPlays_))) {
        takeArriving();
        copyParameters(*this, *standIn_, false, true);
        if (!edited_)
            copyRigSettings(*this, *standIn_);
    }
    if (swap == Swap::committing) {
        // The live plans are built while this chain is idle, so the hand back plays them from its first block.
        // Not while a load runs: replacing its future waits for it, and it may want a lock held here.
        if (!loading() && commitTicks_++ == 0)
            loading_ = std::async(std::launch::async, stoppable([this] { return commitStandIn(); }));
        else if ((commitTicks_ > 5 && !settling()) || commitTicks_ > 100) {
            commitTicks_ = 0;
            swapSamples_ = 0;
            tailGain_ = 1.f;
            hurry_.store(false, std::memory_order_relaxed);
            swap_.store(Swap::toHost, std::memory_order_release);
        }
    }
    if (swap != Swap::idle || !oversamplersPrepared_)
        return;
    if (activeRig_ == kPickedRig)
        requestedRig_ = std::exchange(activeRig_, restingRig_) == requestedRig_ ? restingRig_ : requestedRig_;
    if (requestedRig_ != kPickedRig)
        quickRigs_[kPickedRig].file = juce::File();
    bool building = false;
    for (auto& rig : quickRigs_) {
        if (rig.building.valid() && rig.building.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            rig.processor = rig.building.get();
            if (&rig != &quickRigs_[kPickedRig] || rig.processor->presetLoaded_) {
                rig.processor->setNonRealtime(isNonRealtime());
                rig.processor->runTimers(true);
            } else if (rig.built == rig.file) {
                assignQuickRig(kPickedRig, {});
                for (int i = 0; i < static_cast<int>(chain::circuitSlots.size()); ++i)
                    slot(i).lastError_ = rig.processor->slot(i).lastError_;
                pickedLoaded(false);
            }
        }
        building |= rig.building.valid();
    }
    for (auto& rig : quickRigs_) {
        if (rig.building.valid())
            continue;
        if (rig.file == juce::File()) {
            rig.processor.reset();
        } else if (quickRigReady(rig)) {
            if (&rig != &quickRigs_[kPickedRig] || changes_.empty())
                copyParameters(*this, *rig.processor, false, true);
        } else if (!building) {
            // Compiling a rig takes long, so it builds on its own thread, one at a time. Nothing else touches the new
            // processor until it is done: no audio plays it and its timers, which would race the load, are stopped.
            auto built = std::make_unique<LiveWDFPluginProcessor>(false);
            built->quickRig_ = true;
            built->hosted_ = hosted_;
            built->runTimers(false);
            built->setNonRealtime(isNonRealtime());
            built->setBusesLayout(getBusesLayout()); // the sidechain bus too, or it would play keyed devices on their own input
            built->setRateAndBufferSizeDetails(sampleRate_, samplesPerBlock_);
            copyParameters(*this, *built, false, true);
            rig.built = rig.file;
            std::function<bool(LiveWDFPluginProcessor&)> load = [file = rig.file](auto& rig) { return rig.rigPresetLoad(file)(); };
            if (&rig == &quickRigs_[kPickedRig] && !changes_.empty()) {
                dynamic_cast<StereoCircuits*>(built->apvts_.getParameter("stereo"))->chosen = dynamic_cast<StereoCircuits*>(apvts_.getParameter("stereo"))->chosen.load();
                for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
                    built->slot(i).autoFull_ = slot(i).autoFull_.load();
                before_.clear();
                for (const auto* parameter : rigParameters())
                    before_.push_back(parameter->getValue());
                juce::MemoryBlock state;
                getStateInformation(state);
                std::vector<std::pair<juce::File, bool>> held;
                for (int i = 0; i < static_cast<int>(chain::circuitSlots.size()); ++i)
                    held.emplace_back(slot(i).currentFile_, slot(i).hasCircuit());
                load = [state, held, changes = changes_](auto& rig) {
                    const auto xml = getXmlFromBinary(state.getData(), static_cast<int>(state.getSize()));
                    if (xml == nullptr || !rig.loadRigPreset(*xml))
                        return false;
                    for (size_t i = 0; i < held.size(); ++i)
                        rig.slot(static_cast<int>(i)).currentFile_ = held[i].first;
                    if (!std::ranges::all_of(changes, [&](const auto& change) { return change.load(rig); }))
                        return false;
                    // A device an option stops from loading leaves its slot empty; tried in place, it plays on as it was.
                    for (size_t i = 0; i < held.size(); ++i)
                        if (held[i].second && !rig.slot(static_cast<int>(i)).hasCircuit())
                            return false;
                    return true;
                };
            }
            rig.building = std::async(std::launch::async, stoppable([built = std::move(built), load = std::move(load), rate = sampleRate_, block = samplesPerBlock_]() mutable {
                built->prepareToPlay(rate, block);
                built->presetLoaded_ = load(*built);
                return std::move(built);
            }));
            building = true;
            swapMidi_.ensureSize(4096);
            swapWorker_.start();
        }
    }
    startQuickRig(); // a build collected above
}

bool LiveWDFPluginProcessor::quickRigReady(const QuickRig& rig) const {
    const auto& processor = rig.processor;
    return processor && !rig.building.valid() && rig.built == rig.file && processor->sampleRate_ == sampleRate_
        && processor->samplesPerBlock_ == samplesPerBlock_ && processor->getTotalNumOutputChannels() == getTotalNumOutputChannels();
}

void LiveWDFPluginProcessor::selectQuickRig(int index) {
    dropChanges();
    requestedRig_ = index;
    // Straight from the click, so the stand-in is heard from the next block instead of the next timer tick.
    if (!host_ && !quickRig_)
        startQuickRig();
}

// A switch during a switch: the tail still ringing fades out, then the rig playing alone hands over to the latest one.
// The commit's load holds this chain, so the hand-over waits for it.
void LiveWDFPluginProcessor::startQuickRig() {
    // A state saved meanwhile must not meet the new knobs on the old devices, and a load under way comes first.
    const std::unique_lock lock(loadMutex_, std::try_to_lock);
    const auto swap = swap_.load(std::memory_order_acquire);
    if (!lock || requestedRig_ < 0 || requestedRig_ == activeRig_ || !oversamplersPrepared_ || !quickRigReady(quickRigs_[static_cast<size_t>(requestedRig_)]))
        return;
    if (swap == Swap::toStandIn || swap == Swap::toHost)
        return hurry_.store(true, std::memory_order_relaxed);
    if (swap == Swap::committing && loading())
        return;
    const bool change = requestedRig_ == kPickedRig && !changes_.empty();
    if (swap == Swap::idle && !heard()) {
        if (change) {
            assignQuickRig(kPickedRig, {});
            for (auto& next : std::exchange(changes_, {}))
                loadAsync([this, load = std::move(next.load)] { return load(*this); }, std::move(next.done), next.target);
        } else if (!loading())
            loadAsync(rigPresetLoad(quickRigFile(requestedRig_)), [this, rig = requestedRig_](bool loaded) {
                if (loaded)
                    activeRig_ = rig;
                else if (requestedRig_ == rig)
                    requestedRig_ = activeRig_;
                if (rig == kPickedRig)
                    pickedLoaded(loaded);
            });
        return;
    }
    restingRig_ = change ? activeQuickRig() : -1;
    activeRig_ = requestedRig_;
    if (swap == Swap::idle)
        from_ = this;
    standIn_ = quickRigs_[static_cast<size_t>(activeRig_)].processor.get();
    arriving_.clear(); // a change this switch cut short, whose rig may be gone
    for (int i = 0; i < static_cast<int>(chain::circuitSlots.size()); ++i)
        standIn_->slot(i).followSwitchParameters(); // its own timer may not have run yet
    changing_ = change && std::ranges::all_of(changes_, [this](const auto& next) { return next.target == &changes_; });
    if (change)
        exchangeSettings();
    else
        copyRigSettings(*standIn_, *this);
    swapSamples_ = 0;
    commitTicks_ = 0;
    tailGain_ = 1.f;
    hurry_.store(false, std::memory_order_relaxed);
    committed_ = edited_ = false;
    oldPlays_ = true;
    swap_.store(Swap::toStandIn, std::memory_order_release);
    if (activeRig_ == kPickedRig)
        pickedLoaded(true);
}

juce::AudioProcessorEditor* LiveWDFPluginProcessor::createEditor() {
    return new LiveWDFPluginEditor(*this);
}

} // namespace livewdf

// ==============================================================================
// JUCE Plugin Entry Point
// ==============================================================================
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() {
    // An instrument without a voice plays nothing, so only the Synth starts on its default.
    return new livewdf::LiveWDFPluginProcessor(livewdf::chain::synth);
}
