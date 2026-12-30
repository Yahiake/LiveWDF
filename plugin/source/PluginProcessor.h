#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_audio_devices/juce_audio_devices.h>
#include <juce_dsp/juce_dsp.h>
#include "wdf/Engine.h"
#include "dsp/HalfBandOversampler.h"
#include "Leslie.h"
#include "NoiseGate.h"
#include "OutputEffects.h"
#include "BlockWorker.h"
#include "RealtimeHint.h"
#include "KeepAwake.h"
#include "CpuMeter.h"
#include "EqLight.h"
#include "FollowedCurve.h"
#include "KnobWatch.h"
#include "LiteAdapt.h"
#include "BbdLite.h"
#include "ModulationLite.h"
#include "SectionModel.h"
#include "TremoloLite.h"
#include "VoiceLite.h"
#include "VoicePool.h"
#include "format/LiveWDFFile.h"
#include "format/MidiCv.h"
#include "format/ControlGroups.h"
#include "format/PortImpedance.h"
#include "format/Unit.h"
#include "gui/DualOscilloscope.h"
#include "ChainSlots.h"
#include "NamPlayer.h"

#include <array>
#include <atomic>
#include <future>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <memory>
#include <map>
#include <string>

namespace livewdf {
namespace litefit { struct PoolWorker; }

/// The standalone's MIDI inputs and computer keyboard, played at the start of the next block: no wait for a block's
/// worth of spreading as JUCE's MidiMessageCollector does. One single-producer queue per source.
struct LiveMidi final : juce::MidiInputCallback {
    struct Fifo {
        struct Event { juce::uint8 bytes[3], size; };
        juce::AbstractFifo fifo{512};
        std::array<Event, 512> events{};
        void push(const juce::MidiMessage& message) noexcept {
            if (message.getRawDataSize() <= 3)
                fifo.write(1).forEach([&](int i) {
                    auto& event = events[static_cast<size_t>(i)];
                    event.size = static_cast<juce::uint8>(message.getRawDataSize());
                    std::copy_n(message.getRawData(), event.size, event.bytes);
                });
        }
        void playAtStart(juce::MidiBuffer& buffer) noexcept {
            fifo.read(fifo.getNumReady()).forEach([&](int i) {
                const auto& event = events[static_cast<size_t>(i)];
                buffer.addEvent(event.bytes, event.size, 0);
            });
        }
    };
    Fifo inputs, keys;
    void handleIncomingMidiMessage(juce::MidiInput*, const juce::MidiMessage& message) override { inputs.push(message); }
};

/// Experimental: a Lite runs beside Full and plays the rest of a late block. An app setting, never saved in a rig.
namespace liteFallback {
inline std::atomic<bool> on{true};
void load();
void save(bool enabled);
}

namespace sectionsApart {
inline std::atomic<bool> on{true};
void load();
void save(bool enabled);
}

/// Experimental: Preview solves a push-pull output pair exactly (wdf::solver::gPairSolve). An app setting, on by default.
namespace pairSolve {
bool on();
void load();
void save(bool enabled);
}

// A lookup by name walks a string-keyed tree of some 450 parameters, so what a block or a timer tick reads is looked up once.
struct CachedParameters {
    const juce::AudioProcessorValueTreeState& apvts;
    const std::atomic<float>* inputTrim = apvts.getRawParameterValue("input_trim");
    const std::atomic<float>* outputMaster = apvts.getRawParameterValue("output_master");
    const std::atomic<float>* stereo = apvts.getRawParameterValue("stereo");
    const std::atomic<float>* solveQuality = apvts.getRawParameterValue("solve_quality");
    const std::atomic<float>* accurateExport = apvts.getRawParameterValue("accurate_export");
    const std::atomic<float>* export4x = apvts.getRawParameterValue("export_4x");
    const std::atomic<float>* noiseHum = apvts.getRawParameterValue("noise_hum");
    const std::atomic<float>* oversampling = apvts.getRawParameterValue("oversampling");
    const std::atomic<float>* cardOversampling = apvts.getRawParameterValue("card_oversampling");
    const std::atomic<float>* gridCurrent = apvts.getRawParameterValue("grid_current");
    const std::atomic<float>* powerAmp = apvts.getRawParameterValue("power_amp");
    const std::atomic<float>* reportLatency = apvts.getRawParameterValue("report_latency");
    const std::atomic<float>* previewPad = apvts.getRawParameterValue("preview_pad");
    const std::atomic<float>* chainInput = apvts.getRawParameterValue("chain_input");
    const std::atomic<float>* matchOutput = apvts.getRawParameterValue("match_output");
    const std::atomic<float>* circuitBypass = apvts.getRawParameterValue("circuit_bypass");
    const std::atomic<float>* ampInputTrim = apvts.getRawParameterValue("amp_input_trim");
    const std::atomic<float>* liteBlock = apvts.getRawParameterValue("lite_block");
    const std::atomic<float>* liteBlockPreamp = apvts.getRawParameterValue("lite_block_preamp");
    juce::RangedAudioParameter* fullReady = apvts.getParameter("full_ready");
    juce::RangedAudioParameter* canPlay = apvts.getParameter("can_play");
};

class LiveWDFPluginProcessor;
std::unique_ptr<juce::VST3ClientExtensions> makeHostDisplay(LiveWDFPluginProcessor& processor);

class LiveWDFPluginProcessor : public juce::AudioProcessor, private juce::Timer {
public:
    enum class AmpSection { preamp, powerAmp, both };

    long long profileFallbacks() const noexcept { return profileFallbacks_; }
    /// Aborted samples of the amp's engines, the exact amp's rejects and recoveries, blocks with a helper cut and
    /// blocks the preamp Lite fed the power Lite, read between callbacks.
    std::array<long long, 5> engineWork() const noexcept {
        long long aborts = 0;
        for (const auto* engine : {leftEngine_.get(), rightEngine_.get(), standbyBusy_ ? nullptr : standbyEngine_.get()})
            aborts += engine ? engine->abortCount() : 0;
        return {aborts, leftEngine_ ? leftEngine_->stateRejectCount() : 0, leftEngine_ ? leftEngine_->recoveryCount() : 0,
                helperCuts_, liteChainBlocks_};
    }
    /// Samples this circuit played past its block's work cap, read between callbacks.
    long long cappedSamples() const noexcept {
        long long capped = 0;
        for (const auto* engine : {leftEngine_.get(), rightEngine_.get(), standbyBusy_ ? nullptr : standbyEngine_.get(), lfoEngine_.get()})
            capped += engine ? engine->cappedCount() : 0;
        return capped;
    }
    std::chrono::steady_clock::time_point lastCutoff() const noexcept { return lastCutoff_; }
    /// Where the amp's last block spent its time past the cutoff, ns. Read between callbacks.
    struct PastCutoff {
        long long solve = 0, standby = 0, handoff = 0, lite = 0, wake = 0;
        int handoffs = 0;
        std::chrono::steady_clock::time_point ampDone{};
    };
    const PastCutoff& pastCutoff() const noexcept { return pastCutoff_; }
    // The samples the stand-in has played so far, and of them while the exact amp was missing.
    // Waits past the cutoff by site, ns so far: the standby join, the take-over of a claimed chain stage and a chain
    // helper's spin between chunks.
    std::array<std::atomic<long long>, 3> waitNs_{};
    long long standbyBusyBlocks() const noexcept { return standbyBusyBlocks_; }
    std::array<long long, 2> standInLog() const noexcept { return {standInSamples_, coverSamples_}; }
    /// Blocks in which the audio thread took over a stage of a job not yet claimed, and of a claimed one (past the cutoff).
    std::array<long long, 2> chainTakeovers() const noexcept { return chainTakeovers_; }
    /// Pipelined blocks per thread count; the plan no longer changes during play.
    std::pair<std::array<long long, 8>, long long> chainPlans() const noexcept { return {planThreadBlocks_, 0}; }
    /// The output effects' time in the last block, when the circuits before them were done, and what the cutoff keeps for them.
    std::array<double, 3> outputTimes() const noexcept {
        return {outputBlockNs_ * 1e-3, chainDoneNs_ * 1e-3, (outputSampleCost_.load(std::memory_order_relaxed) * hostBlock_ + kOutputReserve) * 1e6};
    }
    std::array<long long, 2> helperJobTimes() const noexcept {
        const auto right = rightWorker_.jobTimes(), standby = standbyWorker_.jobTimes();
        return {right[0] + standby[0], right[1] + standby[1]};
    }
    CpuMeter& cpuMeter() noexcept { return cpu_; }
    /// This circuit's live share of a block, the worst since the last read, and its budget from the table.
    struct Load { float level, peak, budget; };
    Load takeLoad() noexcept {
        return {liveLoad_.load(std::memory_order_relaxed), livePeak_.exchange(0.f, std::memory_order_relaxed),
                liveBudget_.load(std::memory_order_relaxed)};
    }
    /// The APVTS layout is fixed when the processor is constructed, so this is
    /// the ceiling on how many document pot groups can get a knob. A document
    /// with more groups than this still loads and plays -- the extra groups
    /// keep their saved positions, they just have no parameter to drive them.
    static constexpr int kMaxPotKnobs = wdf::kLivePotSlots;
    /// How many of a device's switches have a host parameter; closed, as createParameterLayout says.
    static constexpr int kMaxSwitches = 24;
    /// The most input jacks of an instrument (Korg MS-20 has 15) that a host can patch.
    static constexpr int kMaxPatchJacks = 16;
    inline static bool synthParameters = chain::synth; // the jacks, bend and velocity; the bench, built as the Rig, sets it before a synth

    explicit LiveWDFPluginProcessor(bool loadDefaultAmp = true) : LiveWDFPluginProcessor(nullptr, chain::ampSlot, loadDefaultAmp) {}
    ~LiveWDFPluginProcessor() override;

    /// The circuit in chain slot `index`; the processor itself plays the amp.
    LiveWDFPluginProcessor& slot(int index) noexcept { return index == chain::ampSlot ? *this : *slots_[static_cast<size_t>(index)]; }
    bool hasCircuit() const noexcept { return hasCircuit_.load(std::memory_order_acquire); }
    /// The circuit slot whose kind the loaded device is (chain::kindOf); an empty slot's own.
    int kind() const noexcept { return hasCircuit() ? kind_.load(std::memory_order_relaxed) : slotIndex_; }
    int costUs() const noexcept { return std::max(costUs_.load(std::memory_order_relaxed), learnedUs_.load(std::memory_order_relaxed)); }
    bool alone() const noexcept { return learnedUs_.load(std::memory_order_relaxed) > 0; }
    /// The pipeline's threads in the chain's order, the audio thread last, each with the table's cost and its core's speed.
    /// A planned thread: its table cost and a candidate's own part of it, its core's speed factor and its share of a block.
    struct Thread {
        juce::String title; double us = 0, candidateUs = 0; bool candidate = false; double factor = 1, budgetUs = 0;
        /// Table microseconds on this thread's core, in its share of a block: every CPU bar and the fit test.
        float load(double tableUs) const { return static_cast<float>(tableUs * factor / budgetUs); }
    };
    std::vector<Thread> chainThreads(int slot, const juce::String* name, bool full, std::optional<chain::Order> order = {}, unsigned lite = 0,
                                     unsigned twice = 0);
    /// The first thread over its share of a block, or nothing when the chain fits; with a candidate only its thread.
    juce::String overloaded(const std::vector<Thread>& threads) const;
    /// One Lite switch per kind of device, each Full, Auto or Lite.
    static constexpr const char* liteSwitches[] = {"lite_preamp", "lite_power_amp", "lite_eqs", "lite_dynamics", "lite_drives",
                                                    "lite_modulation"};
    bool liteRequested(const char* liteSwitch) const;
    bool playsLite() const { return liteRequested(liteSwitch_); }
    /// This block's Full (0), Auto (1) or Lite (2), with `preamp` an amp's preamp; message thread writes.
    long blockLite(bool preamp) const;
    void setBlockLite(bool preamp, int choice);
    bool storeLiteFitted(const wdf::LiveWDFDocument& doc, std::vector<wdf::ProfileSection> sections);
    /// Bit 0: the block has a Lite fitted; bit 1: an amp whose preamp has its own switch.
    int liteFitted() const noexcept { return liteFitted_.load(std::memory_order_relaxed); }
    /// Bit 0: the device, or an amp's power amp, plays its Lite now; bit 1: an amp's preamp does.
    int playingLite() const noexcept { return playingLite_.load(std::memory_order_relaxed); }
    bool litePlaying() const;
    /// Message thread: whether a playing Lite still tunes to its unit, and whether every one that steps is tuned.
    std::pair<bool, bool> unitLites() const;
    int preampLiteChoice() const;
    /// How long the cost table's 128-sample block lasts at this rate; a circuit's cost grows with the block as its time does.
    double blockMicros() const noexcept { return 128 * 1.0e6 / sampleRate_; }
    void clearCircuit();
    /// Empties a place of the chain: its device, cables and settings, so the next device there starts afresh.
    void clearSlot(int slot);
    /// The parameter that drives knob `index`: a slot's knobs are host parameters of the chain.
    juce::String potParameterId(int index) const { return slotPrefix_ + "pot_" + juce::String(index); }
    juce::AudioProcessorValueTreeState& knobParameters() noexcept { return host_ ? host_->apvts_ : apvts_; }
    chain::Order chainOrder() const noexcept { return chain::unpack(chainOrder_.load(std::memory_order_relaxed)); }
    void setChainOrder(const chain::Order& order) {
        finishSwap();
        if (chain::valid(order)) {
            chainOrder_.store(chain::pack(order) | chainOrder_.load(std::memory_order_relaxed) >> chain::removedShift << chain::removedShift,
                              std::memory_order_relaxed);
            chainChanged_ = true;
        }
    }
    bool removed(int unit) const noexcept { return chainOrder_.load(std::memory_order_relaxed) >> (chain::removedShift + unit) & 1u; }
    void setRemoved(int unit, bool removed) {
        finishSwap();
        const auto bit = std::uint64_t{1} << (chain::removedShift + unit);
        chainOrder_.store(removed ? chainOrder_.load(std::memory_order_relaxed) | bit : chainOrder_.load(std::memory_order_relaxed) & ~bit,
                          std::memory_order_relaxed);
        chainChanged_ = true;
    }
    void setNonRealtime(bool nonRealtime) noexcept override;

    /// A device's input jacks as printed on it, its main input first; a detector jack feeds its detector, and only that
    /// unless it is the main input.
    struct Jack { juce::String name, switchName; bool detector = false; };
    std::vector<Jack> inputJacks() const;
    /// A device's output jack besides its main output, as printed on it; empty when it has none.
    juce::String sendJack() const;
    /// A cable into a slot's input jack, from the rig input, the host's sidechain bus, a circuit slot's output or a slot's
    /// send jack, numbered from `sendSource` on.
    static constexpr int rigInput = -1, hostSidechain = -2, sendSource = chain::sendSource;
    struct Cable {
        int from, to;
        juce::String jack;
        bool operator==(const Cable&) const = default;
    };
    std::vector<Cable> cables() const {
        const std::lock_guard lock(cablesMutex_);
        return cables_;
    }
    void setCables(std::vector<Cable> cables) {
        {
            const std::lock_guard lock(cablesMutex_);
            cables_ = std::move(cables);
        }
        routeCables();
    }
    /// Whether a cable plays in this order: its source has to play before its target does.
    bool cablePlays(const Cable& cable, const chain::Order& order) const;
    /// One cable per jack, plugged or pulled. A send into a device's input, or a device into its loop's return, moves the
    /// device into that loop instead; pulling one of the loop's cables moves it out.
    void plug(int to, const juce::String& jack, std::optional<int> from);
    /// The cables a loop is drawn with, which the order holds: its send into its first device, its last into the return.
    std::vector<Cable> loopCables() const;
    bool sidechainBusEnabled() const { return getBusCount(true) > 1 && getBus(true, 1)->isEnabled(); }

    // -------------------------------------------------------------------------
    // AudioProcessor Overrides
    // -------------------------------------------------------------------------
    void prepareToPlay(double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;
    bool isBusesLayoutSupported(const BusesLayout& layouts) const override;
    void processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages) override;
    void processBlockBypassed(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages) override;
    void audioWorkgroupContextChanged(const juce::AudioWorkgroup& workgroup) override { BlockWorker::callerWorkgroup() = workgroup; }

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return "LiveWDF"; }
    juce::VST3ClientExtensions* getVST3ClientExtensions() override { return hostDisplay_.get(); }
    bool acceptsMidi() const override { return chain::synth; }
    bool producesMidi() const override { return false; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override;

    // The plugin no longer carries factory circuits: a saved host session is the
    // one program, and everything else is a `.livewdf` file the user loads.
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const juce::String getProgramName(int) override { return "Custom Circuit"; }
    void changeProgramName(int, const juce::String&) override {}

    void getStateInformation(juce::MemoryBlock& destData) override;
    void setStateInformation(const void* data, int sizeInBytes) override;
    static std::unique_ptr<juce::XmlElement> readState(const void* data, int sizeInBytes);
    /// The phone plays one way whatever a rig saved: instrument input, mono, 1x, Preview.
#if JUCE_ANDROID
    static constexpr bool phoneSettings = true;
#else
    static constexpr bool phoneSettings = false;
#endif
    void forcePhoneSettings();
    /// A rig preset is a saved state that sets the chain and leaves the player's own settings as they are. A factory
    /// one names its circuits by file under the factory folder (`amp_file`, ...) and its knobs by label, 0 to 10.
    bool loadRigPreset(const juce::XmlElement& preset);
    /// The card name a factory circuit saved as `name` (its file name without extension) is now under.
    static juce::String mergedCircuitName(const juce::String& name);
    /// Rig presets one click away. Each is built whole beside the chain ahead of time, so a switch never builds
    /// on the audio thread. Message thread only.
    static constexpr int kQuickRigs = 4;
    juce::File quickRigFile(int index) const { return quickRigs_[static_cast<size_t>(index)].file; }
    int activeQuickRig() const noexcept { return activeRig_ == kPickedRig ? restingRig_ : activeRig_; }
    /// The rig the editor shows: a quick switch's stand-in until this chain has loaded it. Message thread only.
    LiveWDFPluginProcessor& shown() noexcept { return committed_ ? *this : *standIn_; }
    /// Every edit of the rig starts here: a rig still on its way in is loaded into this chain first, so it cannot undo
    /// the edit. Waits for the fade and that load.
    void finishSwap();
    void selectQuickRig(int index);
    void assignQuickRig(int index, const juce::File& file);
    /// Loads a preset picked from the list. While audio plays it switches as a quick rig does, since a load into the
    /// chain holds its locks for as long as the scheduler keeps this thread off its core.
    void loadRig(const juce::File& file, std::function<void(bool)> done);
    /// Changes the playing rig: a copy of it is built beside it with the change loaded and switched to as a picked preset
    /// is. A newer change replaces one still building for the same `target`. In place while nothing plays what changes.
    void changeRig(std::function<bool(LiveWDFPluginProcessor&)> load, std::function<void(bool)> done, const void* target, bool playing = true);
    std::function<bool()> rigPresetLoad(const juce::File& file) {
        return [this, file] {
            const auto preset = juce::parseXML(file);
            // Kept in the state, so a session reopens with the preset's name.
            if (preset != nullptr)
                preset->setAttribute("preset", file.getFileNameWithoutExtension());
            return preset != nullptr && loadRigPreset(*preset);
        };
    }
    /// Runs a load on a worker so only its install touches the message thread; `done` gets the result there. A newer
    /// request replaces one still waiting for the same `target`, others wait their turn. Message thread only, and the
    /// timers skip their work while a load runs.
    void loadAsync(std::function<bool()> load, std::function<void(bool)> done = {}, const void* target = nullptr);
    bool loading() const noexcept { return loading_.valid(); }
    void startCalibration(bool editorShown) const;

    bool loadOutputImpulse(bool reverb, const juce::File& file);
    bool selectFactoryOutputImpulse(bool reverb, juce::StringRef id);
    void resetOutputImpulse(bool reverb);
    bool selectSuggestedCabinet();
    bool cabinetFollowsSuggestion() const;
    juce::String outputImpulseName(bool reverb) const { return outputEffects_.impulseName(reverb); }
    juce::String outputImpulseId(bool reverb) const { return outputEffects_.impulseId(reverb); }
    std::span<const FactoryImpulse> factoryOutputImpulses(bool reverb) const noexcept {
        return OutputEffects::factoryImpulses(reverb);
    }
    juce::String suggestedCabinetId() const;
    juce::String factoryOutputImpulseCredits() const { return OutputEffects::factoryCredits(); }

    // -------------------------------------------------------------------------
    // LiveWDF Circuit Management
    // -------------------------------------------------------------------------
    bool loadCircuitDocument(const wdf::LiveWDFDocument& doc);
    bool loadCircuitFromFile(const juce::File& file);
    std::uint64_t getRestoredDocumentRevision() const noexcept { return restoredDocumentRevision_.load(); }

    /// Why the last load failed, in the user's words. Empty when it did not.
    ///
    /// **The engine's own message is not what is shown.** "Singular linear
    /// network" says the solver gave up and not why; this says which part is
    /// joined to nothing, which is a thing the user can go and fix.
    const std::string& lastError() const noexcept { return lastError_; }
    double eqGyratorRatio() const noexcept { return eqGyratorRatio_.load(std::memory_order_relaxed); }

    /// Re-read the file the circuit came from and rebuild the engine from it.
    ///
    /// **This is the "designing while listening" button.** The editor is where
    /// circuits are drawn and tested; the plugin is where one is played. When
    /// both are open on the same file, the plugin is holding a *copy* of the
    /// circuit from the moment it was loaded -- so an edit in the editor is
    /// invisible to the plugin until it is told to look again. This is that
    /// "look again".
    ///
    /// Returns false when there is no file to reload, or when the file has
    /// become unloadable -- a half-saved file, say. The current circuit is left
    /// playing either way: a failed reload must not take the sound away.
    bool reloadCircuit();

    /// A capture plays from its own copy in this folder, one file per content named by its hash, so a rig names it by
    /// hash alone and never by a path.
    static juce::File namCaptures();
    static juce::String namHash(std::string_view bytes);
    /// Plays the capture the player chose in this slot, copied into namCaptures(); the old one keeps playing when the
    /// file does not open.
    bool importNamCapture(const juce::File& capture);
    /// Plays the capture `hash` from namCaptures() under `name`. One not there or not opening leaves the slot passing the
    /// signal through under its name, so the rig still loads.
    bool loadNamCapture(const juce::String& name, const juce::String& hash);
    enum class NamStatus { none, playing, missing, broken };
    NamStatus namStatus() const noexcept { return playsNamCapture() ? namStatus_.load(std::memory_order_relaxed) : NamStatus::none; }
    juce::String namName() const {
        std::lock_guard<std::recursive_mutex> lock(loadMutex_);
        return namName_;
    }
    bool playsNamCapture() const noexcept { return dsp_.load(std::memory_order_relaxed) == Dsp::nam; }

    /// The file the circuit was loaded from, or an empty file when it came from
    /// host state rather than a file.
    juce::File getCurrentCircuitFile() const {
        std::lock_guard<std::recursive_mutex> lock(loadMutex_);
        return currentFile_;
    }

    /// True when there is a file to reload -- what the Reload button's enabled
    /// state follows.
    bool canReload() const { return getCurrentCircuitFile().existsAsFile(); }

    wdf::LiveWDFDocument getDocumentSnapshot() const {
        std::lock_guard<std::recursive_mutex> lock(loadMutex_);
        return currentDoc_;
    }
    const wdf::LiveWDFDocument& getCurrentDocument() const { return currentDoc_; }

    /// The pots and rheostats grouped by their visible name. One entry is one
    /// knob; every member in `members` moves together. The order matches the
    /// `pot_0`, `pot_1`, ... parameters and survives a reload.
    std::vector<wdf::LiveControlGroup> getPotGroups() const;

    /// The selector switches grouped by their visible name. One entry is one switch, and
    /// every member is thrown together.
    std::vector<wdf::LiveControlGroup> getSwitchGroups() const;

    /// The throw of switch group `index`: true for B, false for A.
    bool getSwitchGroupB(int index) const;
    int getSwitchGroupPosition(int index) const;
    int getSwitchGroupThrowCount(int index) const;

    /// Move every switch in group `index`; the document follows for state saves.
    void setSwitchGroupB(int index, bool throwB);
    void setSwitchGroupPosition(int index, int position);

    /// Live positions for the schematic overlay, keyed by component id.
    ///
    /// The document is the circuit as loaded; the knobs are APVTS values. The
    /// canvas needs the second to draw what is actually playing, and the two are
    /// deliberately not written into each other here -- `pos` in the document is
    /// what the file said, while the param is where the user put the knob.
    std::map<std::string, double> getLivePotPositions() const;
    std::map<std::string, bool> getLiveSwitchStates() const;
    std::map<std::string, int> getLiveSwitchPositions() const;

    std::map<std::string, double> getLiveProbeVoltages() const;
    float getLiveSignalActivity() const noexcept { return signalActivity_.load(std::memory_order_relaxed); }

    /// Compression in dB (0 or below) of a dynamics circuit: VU-averaged, and as the level followers read it now.
    bool showsGainReduction() const noexcept { return dynamicsCircuit_.load(std::memory_order_relaxed); }
    float getGainReductionDb() const noexcept { return gainReductionDb_.load(std::memory_order_relaxed); }
    bool showsEqCurve() const noexcept { return eqCircuit_.load(std::memory_order_relaxed); }
    std::uint32_t eqCurve(EqCurve& curve) noexcept { return showsEqCurve() ? eqCurve_.read(curve) : 0; }
    bool showsCompressorCurve() const noexcept { return compressorCircuit_.load(std::memory_order_relaxed); }
    std::uint32_t compressorCurve(CompressorCurve& curve) noexcept { return showsCompressorCurve() ? compressorCurve_.read(curve) : 0; }
    /// The first playing compressor's gain reduction and the level it hears, from any thread.
    void meters(float& gainReductionDb, float& envelopeDb) noexcept;
    float getInstantGainReductionDb() const noexcept { return instantGainReductionDb_.load(std::memory_order_relaxed); }

    bool compiledPreviewRequested() const;
    bool liteAllowed() const { return compiledPreviewRequested(); }
    /// The device has only a Lite so far and Full is asked of it live, where its Lite plays on.
    bool fullRefused() const { return !isNonRealtime() && liteOnlySheet_.load(std::memory_order_relaxed) && !liteRequested(liteSwitch_); }
    static constexpr const char* kFullRefused = "Full does not play yet for this device, choose Lite in Preview";
    enum class MainsSupply { drawn, sagging, stiff };
    MainsSupply mainsSupplyRequested() const;

    /// The rate the host handed to `prepareToPlay`. This is the rate the
    /// engine is compiled at (times the oversampling factor), which is the one
    /// the editor's scope must use for its timebase.
    double getHostSampleRate() const noexcept { return sampleRate_; }
    double getCircuitOutputFullScaleVolts() const noexcept { return outputFullScaleVolts_.load(std::memory_order_relaxed); }
    bool outputAtSpeakerLevel() const noexcept { return outputAtSpeakerLevel_.load(std::memory_order_relaxed); }
    bool makeupOffered() const noexcept { return makeupOffered_.load(std::memory_order_relaxed); }
    /// The last circuit already ends level matched, so its Level match has nothing to add.
    bool endsLevelMatched() const noexcept { return lastInChain_ && !afterAmp_; }

    const ScopeAudioBuffer& getInputScopeBuffer() const noexcept { return inputScopeBuffer_; }
    const ScopeAudioBuffer& getOutputScopeBuffer() const noexcept { return outputScopeBuffer_; }
    const ScopeAudioBuffer& getTunerInput() const noexcept { return tunerInput_; }
    /// While open the DI input feeds the tuner and the output fades to silence, as a pedal tuner does.
    void setTunerOpen(bool open) noexcept { tunerOpen_.store(open, std::memory_order_relaxed); }

    juce::AudioProcessorValueTreeState& getAPVTS() { return apvts_; }
    LiveMidi liveMidi;
    std::function<void(int place, const juce::AudioBuffer<float>&)> unitTap_; // the chain levels bench reads each place's output
    bool timedFallback_ = true; // an offline or unpaced render turns it off so no wall-clock limit decides what it hears
    bool waitsForTails() const noexcept { return isNonRealtime() || !(host_ ? host_ : this)->timedFallback_; }
    std::function<bool(int sample)> forcedFallback_; // a test misses at the host block's samples it returns true for, never on the clock
    std::function<bool(int sample)> forcedAbort_; // a test aborts the exact amp's solve at the host block's samples it returns true for
    LiteAdapt::Layers adaptLayers_ = LiteAdapt::Layers::all; // a test sets it before loading
    /// The units this device plays left and right, Ideal by default; a change rebuilds its engines at the next options pass.
    void setUnits(const wdf::Unit& left, const wdf::Unit& right);
    std::array<wdf::Unit, 2> units() const;
    /// Whether the shown device builds with this unit the way it would play: at the playing rate, with its ports and supply.
    bool unitSolves(const wdf::Unit& unit) const;
    /// Whether the device grades any part, so a unit can differ from Ideal.
    bool unitsOffered() const noexcept { return unitsOffered_.load(std::memory_order_relaxed); }
    bool fixedPlanScreen_ = false; // a pool render takes the same plans every time, see wdf::fixedPlanScreen
    bool ownAffineWorker_ = false; // a pool render runs a processor per core, each preparing its plans without queueing for the shared worker

    static juce::AudioProcessorValueTreeState::ParameterLayout createParameterLayout(bool slots);

private:
    friend bool waitForBenchmarkPlan(LiveWDFPluginProcessor&, juce::AudioBuffer<float>&,
                                     juce::MidiBuffer&, bool preview, bool report);
    friend struct LikeApp;
    friend bool checkVoiceRest(const juce::File& instrument);
    friend bool checkPatchCable(const juce::File& synth);
    friend bool checkLiteRest(const juce::File& device);
    friend bool checkNoteRests(const juce::File& instrument);
    friend bool checkStereoDefault(const juce::File& device);
    friend struct litefit::PoolWorker;
    friend struct SlotCosts;
    friend bool checkLivePreviewCapture(const juce::File& file);
    friend bool checkPowerAmp(const juce::File& file);
    friend bool checkUnitLiteKept(const juce::File& pedal);
    friend bool checkTwoDrives(const juce::File& pedals);
    friend bool checkLiteSwitchMoves(const juce::File& pedalFile);
    friend bool checkLiteFittedSwitch(const juce::File& ampFile);
    friend bool checkLiteEveryThrow(const juce::File& device);
    friend bool checkEqLiteRestored(const juce::File& device);
    friend bool checkLinkedLiteAlone(const juce::File& device);
    friend bool checkEqLiteFollows(const juce::File& eq);
    friend bool checkEqSweep(const juce::File& eq);
    friend bool checkSwitchHeard(const juce::File& eq);
    friend bool checkEqNetwork(const juce::File& eq, const juce::File& writeTo);
    friend bool checkExportKnobStop(const juce::File& device);
    friend bool checkLiteReplan(const juce::File& amp, const juce::File& drive);
    friend bool checkAutoFull(const juce::File& amp, const juce::File& drive, const juce::File& modulation);
    friend bool checkLiteChainCut(const juce::File& amp, const juce::File& gate, const juce::File& comp, const juce::File& modulation);
    friend bool checkModulationToLite(const juce::File& modulation);
    friend bool checkDeviceFallback(const juce::File& pedalFile, const juce::File& wav, bool accurate, bool stereo, bool powerLite, bool preampLite);
    friend int checkHeldLiteStage(const juce::File& amp, const juce::File& drive, const juce::File& wav, bool full);
    friend int checkNoHelpers(const juce::File& amp, const juce::File& drive, const juce::File& wav);
    friend bool checkAutoTryInTime(const juce::File& amp, const juce::File& wav);
    friend int checkSplitAmpToLite(const juce::File& amp, const juce::File& drive);
    friend bool checkLiteNoAdapt(const juce::File& amp, const juce::File& wav, const juce::File& pedal);
    friend bool checkModulationLite(const juce::File& pedalFile);
    friend bool checkFullReady(const juce::File& device);
    friend bool checkSlotQuality(const juce::File& eq);
    friend bool checkSlotSwitchMove(const juce::File& device, const juce::String& name, int to, int lite, int slot);
    friend bool checkThrowCover(const juce::File& drive);
    friend bool checkLateCause(const juce::File& drive);
    friend bool checkVoiceSwitches(const juce::File& synth);
    friend bool checkBbdHandover(const juce::File& pedalFile);
    friend bool checkLivePreviewPotMotion(const juce::File& file);
    friend bool checkGainReduction(const juce::File& file);
    friend bool checkSteps(const juce::File& file);
    friend bool checkReductionMeter(const juce::File& file, double from, double to, bool lite, const juce::String& settings);
    friend bool checkRecalledReference(const juce::File& first, const juce::File& second);
    friend bool checkHeldMidi(const juce::File& voice);
    friend bool checkHeldPowerSection(const juce::File&);
    friend bool openDynamics(LiveWDFPluginProcessor&, const juce::File&, const juce::String&, bool lite);
    friend bool checkAmpJacks(const juce::File& amp, const juce::File& wav, const juce::File& device, bool loop);
    friend bool checkKitLite(const juce::File& kit);
    friend bool checkPolyphony(const juce::File& voice);
    friend bool checkPresetLoadHeld(const juce::File& preset);
    friend bool checkUnison(const juce::File& instrument);
    friend bool checkLfoDelay(const juce::File& synth);
    friend bool checkFirstNote(const juce::File& instrument);
    juce::AudioProcessorValueTreeState apvts_;
    OutputEffects outputEffects_;
    bool cabinetFollowsSuggestion_ = false;
    const std::atomic<float>* cabinetEnabled_ = apvts_.getRawParameterValue("cab_enabled");
    const std::atomic<float>* cabinetAdjustOn_ = apvts_.getRawParameterValue("cab_adjust_on");
    const std::atomic<float>* cabinetTightness_ = apvts_.getRawParameterValue("cab_tightness");
    const std::atomic<float>* cabinetTransparency_ = apvts_.getRawParameterValue("cab_transparency");
    const std::atomic<float>* reverbLevel_ = apvts_.getRawParameterValue("reverb_mix");
    const std::atomic<float>* reverbSize_ = apvts_.getRawParameterValue("reverb_size");
    const std::atomic<float>* reverbPreDelay_ = apvts_.getRawParameterValue("reverb_predelay");
    // -10 dBV RMS at -18 dBFS.
    static constexpr double pedalVoltsPerFullScale = 0.3162 * 1.4142 * 7.943;
    const std::atomic<float>* mix_ = apvts_.getRawParameterValue("mix");
    const std::atomic<float>* ampMakeUp_ = apvts_.getRawParameterValue("amp_make_up");
    const CachedParameters parameters_{apvts_};
    std::array<const std::atomic<float>*, std::size(liteSwitches)> liteSwitchValues_{};
    std::array<const std::atomic<float>*, kMaxPotKnobs> knobValues_{};
    std::array<juce::RangedAudioParameter*, 14> chainSettings_{}; // every slot follows the chain's
    float ampMakeUpGain_ = 1.f;
    void applyAmpMakeUp(juce::AudioBuffer<float>& buffer) noexcept;
    OutputEffects::Settings outputEffectSettings() const noexcept;
    void processOutputEffects(juce::AudioBuffer<float>&) noexcept;
    void finishOutput(juce::AudioBuffer<float>&, int from) noexcept;
    double cutoffShare(int blockSamples) const noexcept;
    double unitCutoffShare(int blockSamples, bool liteStandIn) noexcept;

    LiveWDFPluginProcessor(LiveWDFPluginProcessor* host, int slotIndex, bool loadDefaultAmp);
    std::unique_ptr<juce::VST3ClientExtensions> hostDisplay_;
    LiveWDFPluginProcessor* host_ = nullptr;
    AdaptWorker adaptWorker_; // the chain's; outlives every slot's adapted Lite
    KeepAwake keepAwake_;
    juce::String slotPrefix_;
    const std::atomic<float>* slotBypass_ = nullptr;
    std::array<juce::AudioParameterInt*, kMaxSwitches> switchParams_{};
    std::array<const std::atomic<float>*, kMaxPatchJacks> patches_{};
    inline static const std::atomic<float> twoSemitones_{2.f}, none_{0.f};
    const std::atomic<float> *bendRange_ = &twoSemitones_, *velocityLevel_ = &none_, *velocityCutoff_ = &none_, *extNoise_ = &none_;
    std::vector<std::string> switchesNamed_;
    const std::atomic<float>* slotMakeup_ = nullptr;
    // The amp's entry is its power section, played on its own while the effects loop holds a block.
    // The rig hears its own and its slots' controls move, so its timer ticks a slot only then or while the slot waits for something.
    struct Movement : juce::AudioProcessorListener {
        std::atomic<bool> seen{true};
        std::atomic<std::uint32_t> moves{1};
        juce::SharedResourcePointer<KnobThread> knobs;
        void audioProcessorParameterChanged(juce::AudioProcessor* processor, int index, float) override {
            if (processor->getParameters()[index]->getCategory() >> 16 == 0) { // the rest are meters
                seen.store(true, std::memory_order_relaxed);
                moves.fetch_add(1, std::memory_order_release);
                knobs->wake();
            }
        }
        void audioProcessorChanged(juce::AudioProcessor*, const ChangeDetails&) override {}
    } movement_;
    std::array<std::unique_ptr<LiveWDFPluginProcessor>, chain::circuitSlots.size()> slots_;
    std::vector<Cable> cables_;
    mutable std::mutex cablesMutex_; // the host may save or restore its state off the message thread
    void routeCables();
    // A loop's ends as order places, its send's and its return's, and the jack its return comes in on.
    struct Loop { int from, to; juce::String returnJack; };
    std::optional<Loop> loopOf(int owner, const chain::Order& order, const std::vector<Cable>& cables) const;
    void loopJacks(juce::AudioBuffer<float>& buffer, bool send) noexcept;
    // A tap per cable source, the rig input, the sidechain bus, each circuit slot's output, then each slot's send.
    std::array<std::vector<float>, 2 + 2 * chain::circuitSlots.size()> taps_;
    const float* sidechain_ = nullptr;
    static constexpr size_t kJacks = 3;
    // Set by the host: the tap each input jack reads plus one, a byte each, and in the top byte the jack the chain feeds.
    // The amp's power section: the tap its input reads plus one, and in the next byte whether its Loop Send is cabled and
    // whether the tap is a cable into Power Amp In.
    std::atomic<std::uint32_t> feeds_{0};
    std::pair<std::string, unsigned> plugged_; // the device routeCables last threw jack switches for, a bit per plugged jack
    static constexpr std::uint32_t powerAmpInFeed = 1u << 9;
    std::array<int, kJacks> jackSources_{-1, -1, -1};
    wdf::MidiCv midiCv_;
    std::unique_ptr<VoicePool> voices_; // an instrument's voice sets; the engine plays their shared parts
    // MIDI of blocks that could not play it, the engine busy or the block too long, played at the next block's start.
    struct HeldMidi { std::array<std::uint8_t, 3> bytes; int size; };
    std::array<HeldMidi, 512> heldMidi_{};
    size_t heldMidiCount_ = 0;
    // LIVEWDF_SMOKE_NOTE: the smoke test has no MIDI device on Linux, so each loaded instrument holds middle C.
    bool smokeNote_ = false;
    // This chunk's cable audio per input jack, from where this slot is in the block.
    std::array<const float*, kJacks> feed_{};
    int blockAt_ = 0;
    // The send jack's node, the tap it writes this chunk to, and its running DC, which the cable leaves behind.
    int sendNode_ = -1;
    float* send_ = nullptr;
    double sendDc_ = 0.;
    std::atomic<bool> hasCircuit_{false};
    void setHasCircuit(bool on) noexcept;
    // The slots with a circuit, and whether a cable is plugged. A block passes the empty slots by, as each costs a dozen
    // cache misses, unless a cable may read one's tap: then blockSlots_ is all of them.
    std::atomic<unsigned> loadedSlots_{0};
    std::atomic<bool> cabled_{false};
    static constexpr unsigned everySlot = ~0u;
    std::atomic<unsigned> blockSlots_{everySlot}; // a helper still out reads it too
    unsigned publishedSlots_ = everySlot;
    // A slot plays DSP instead of an engine while its sheet is a stub: the Leslie, the gate, or an echo from its own output effects.
    enum class Dsp { none, leslie, gate, nam, digitalEcho, tapeEcho };
    std::atomic<Dsp> dsp_{Dsp::none};
    bool echoDevice() const noexcept { return dsp_.load(std::memory_order_relaxed) >= Dsp::digitalEcho; }
    Leslie leslie_;
    NoiseGate noiseGate_;
    std::array<const std::atomic<float>*, 8> dspKnobs_{};
    int slotIndex_ = chain::ampSlot;
    // Set where a device comes from a file or a session, not on the reloads that only rebuild it, since a document's own
    // name is often not the factory file's that the tables know.
    std::atomic<int> kind_;
    void setKind(std::string_view name) noexcept { kind_.store(chain::kindOf(slotIndex_, name), std::memory_order_relaxed); }
    std::atomic<int> costUs_{0}, powerUs_{0}, liteUs_{0};
    // Only the chain plan's starting figure sees the Lite cost; Auto keeps the table's Full cost.
    std::atomic<bool> costLite_{false};
    std::atomic<int> liteFitted_{0}, playingLite_{0};
    void storeLitePlaying();
    int heardPaths() const;
    void showPlayingLite();
    // Set once this circuit's measured cost overran a shared thread: it then plays alone, at the higher of the two costs.
    std::atomic<int> learnedUs_{0};
    void setCost(std::string_view name, int factor = 1, bool liteInEngine = false) noexcept;
    // The budget is checked only when the chain changes.
    std::atomic<bool> chainChanged_{true};
    static constexpr int kStillTicks = 20;
    int stillTicks_ = 0;
    bool tickPending() const;
    bool calibrating_ = false;
    static int helperThreads() noexcept;
    static bool noHelpers() noexcept;
    bool firstInChain_ = true, lastInChain_ = true;
    bool lineIn_ = false, lineOut_ = false; // the neighbour on that side meets this device at line level
    std::atomic<bool> lineLevel_{false};
    juce::MidiBuffer slotMidi_;
    bool slotPlaying(int index) const noexcept;
    bool unitPlaying(int unit) const noexcept;
    bool loopHas(const chain::Order& order, bool playing) const noexcept;
    enum class Split { none, loop, apart };
    Split requestedSplit(const chain::Order& order, bool both, bool planFull = false) const;
    bool powerAmpIn() const noexcept;
    void arrangeChain() noexcept;
    void playUnits(juce::AudioBuffer<float>& buffer, int from, int to) noexcept;
    void playDsp(juce::AudioBuffer<float>& buffer) noexcept;
    // The NAM slot's capture. The one it replaced plays one more block for the crossfade, then its loader drops it.
    std::shared_ptr<NamPlayer> nam_, namOutgoing_;
    std::atomic<bool> namFaded_{true};
    std::array<float, 128> namOld_{};
    juce::String namName_, namHash_;
    std::atomic<NamStatus> namStatus_{NamStatus::missing};
    // The playing capture was built again after it went past what a float holds.
    bool namRebuilt_ = false;
    // The peak volts of a full-scale sample where the capture plays, and of what a circuit last sent on.
    double namVolts_ = wdf::LiveWDFDocument::kChainVoltsPerFullScale;
    std::atomic<double> emittedVolts_{wdf::LiveWDFDocument::kChainVoltsPerFullScale};
    static std::shared_ptr<NamPlayer> openNam(const juce::MemoryBlock& bytes, const juce::String& name, double sampleRate, std::string& error);
    std::shared_ptr<NamPlayer> keptNam(const juce::String& name, const juce::String& hash, double sampleRate, NamStatus& status);
    void installNam(std::shared_ptr<NamPlayer> player, const juce::String& name, const juce::String& hash, NamStatus status);
    void playNam(juce::AudioBuffer<float>& buffer) noexcept;
    std::atomic<std::uint64_t> chainOrder_{chain::pack(chain::defaultOrder)};
    // This block's order and the places in it, set by the audio thread before the chain plays.
    chain::Order order_ = chain::defaultOrder;
    int ampAt_ = chain::ampSlot, loopEndAt_ = chain::cabUnit, gainAt_ = -1;
    bool trimBeforeAmp_ = false;
    float postGain_ = 1.0f;
    Split attemptedSplit_ = Split::none;
    bool apart_ = false, attemptedPowerAmpIn_ = false, loopSplit_ = false, loopAtPreamp_ = false;
    bool loopStaged_ = false; // the pipeline plays the loop after the amp's output as stages of its own
    bool afterAmp_ = false;
    double afterAmpVolts_ = 0.;
    std::atomic<float> liveLoad_{0}, livePeak_{0}, liveBudget_{0}, recentPeak_{0};
    unsigned overUnits_ = 0;
    int overTicks_ = 0;
    void splitOverloadedThread();
    // Bit 0: Auto plays this block, or an amp's power amp, Full in Preview; bit 1: an amp's preamp. The timer's plan, in
    // its 10 Hz ticks: when the block may take Full again, its last cut, when it took Full, what it saw cut so far, and the
    // most it measured on Full over the table's figure.
    std::atomic<int> autoFull_{0};
    struct AutoPlan { long ready = 0, cutAt = -100, since = 0; double wait = 2, ratio = 1, knobs = 0, lite = 0; long long cut = 0; std::size_t sentBackIn = 0; bool trying = false; } autoPlan_;
    long autoTick_ = 0, autoSettled_ = 0;
    int lateSeen_ = 0;
    void planAutoFull();
    long long busyNs_ = 0, tailBusyNs_ = 0;
    std::array<long long, 8> planThreadBlocks_{};
    bool pipelinedBlock_ = false;
    chain::LitePlan litePlan_;
    std::atomic<bool> liteReplan_{false};
    void publishLoads(long long callbackNs) noexcept;
    void publishRightLoads() noexcept;
    // On two cores a loop's circuits get their own stages between the amp's head (to the cut) and its tail (power on).
    std::atomic<std::int64_t> blockStartNs_{0};
    bool profileLoaded_ = false;
    std::mutex tailMutex_;
    void playPowerProfile(juce::AudioBuffer<float>& buffer, bool wantStereo) noexcept;
    void finishSplitAmp(juce::AudioBuffer<float>& buffer) noexcept;
    void syncSlotSettings();
    void defaultStereo(const wdf::LiveWDFDocument& doc);

    std::atomic<bool> removed_{false};
    /// `job` for a worker the destructor waits on: its builds stop once this instance is being removed.
    auto stoppable(auto job) {
        return [removed = &removed_, low = ownAffineWorker_, job = std::move(job)]() mutable {
            if (low)
                litefit::lowerThreadPriority();
            const juce::ScopeGuard restore{[low] { if (low) litefit::restoreThreadPriority(); }};
            const juce::ScopedValueSetter stop(wdf::buildStop, static_cast<const std::atomic<bool>*>(removed));
            return job();
        };
    }
    struct QuickRig { juce::File file, built; std::unique_ptr<LiveWDFPluginProcessor> processor; std::future<std::unique_ptr<LiveWDFPluginProcessor>> building; };
    static constexpr int kPickedRig = kQuickRigs; // the list's, gone again once this chain plays it
    std::array<QuickRig, kQuickRigs + 1> quickRigs_;
    std::function<void(bool)> pickedDone_;
    void pickedLoaded(bool loaded) {
        if (const auto done = std::exchange(pickedDone_, {}))
            done(loaded);
        for (const auto& change : std::exchange(changes_, {}))
            if (change.done)
                change.done(loaded);
    }
    struct RigChange { std::function<bool(LiveWDFPluginProcessor&)> load; std::function<void(bool)> done; const void* target; };
    std::vector<RigChange> changes_; // what the picked rig changes on this one, none when it is a preset
    std::vector<float> before_;      // this chain's settings when that build began
    enum class Edited { no, changed, replaced };
    std::atomic<Edited> rigEdited_{Edited::no}; // since the last tick
    int changed_ = 0, restingRig_ = -1;         // the quick rig a change was made on
    bool changing_ = false, reloadInPlace_ = false;
    bool buildsBeside() const;
    void dropChanges();
    void exchangeSettings();
    void takeArriving();
    std::vector<std::pair<juce::AudioProcessorParameter*, juce::AudioProcessorParameter*>> arriving_; // the change's own settings, which the old device must not play
    std::atomic<bool> oldPlays_{false};
    std::vector<juce::AudioProcessorParameter*> rigParameters() const;
    bool heard() const;
    int activeRig_ = -1, requestedRig_ = -1, commitTicks_ = 0;
    bool quickRig_ = false;
    // A switch plays the chosen rig beside this chain, loads it here while that one plays alone, then hands back.
    enum class Swap { idle, toStandIn, committing, toHost };
    std::atomic<Swap> swap_{Swap::idle};
    // The rig fading out towards the stand-in, and alone while committing; only the audio thread moves it on.
    LiveWDFPluginProcessor *standIn_ = nullptr, *from_ = nullptr;
    int swapSamples_ = 0;
    float tailGain_ = 1.f;
    std::atomic<bool> hurry_{false};
    std::atomic<bool> inSwap_{false}; // the swap is being played, or moved on without audio
    std::atomic<bool> committed_{true}; // this chain has loaded the rig switched to
    bool edited_ = false;               // and it was changed since, so the stand-in's knobs no longer follow
    bool committing_ = false, presetLoaded_ = false;
    bool commitStandIn();
    void swapWithoutAudio();
    juce::AudioBuffer<float> swapBuffer_;
    juce::MidiBuffer swapMidi_;
    BlockWorker swapWorker_;
    void playSwap(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) noexcept;
    void ringOut(juce::AudioBuffer<float>& buffer) noexcept;
    void serviceQuickRigs();
    bool quickRigReady(const QuickRig& rig) const;
    void startQuickRig();
    static void copyParameters(LiveWDFPluginProcessor& from, LiveWDFPluginProcessor& to, bool chain, bool player);
    void copyRigSettings(LiveWDFPluginProcessor& from, LiveWDFPluginProcessor& to);
    std::future<bool> loading_;
    std::function<void(bool)> loadDone_;
    struct PendingLoad { std::function<bool()> load; std::function<void(bool)> done; const void* target; };
    std::vector<PendingLoad> nextLoads_;
    bool finishLoad();
    void runTimers(bool run);
    bool settling() const;
    // A Lite switch the loaded engines do not play yet.
    bool liteSwitched() const;
    bool fullReady() const;
    bool canPlay() const;

    // Oversampling (1x bypass, 2x, 4x, 8x polyphase IIR, 2x/4x Halfband Butterworth IIR)
    std::unique_ptr<juce::dsp::Oversampling<float>> oversampler2x_;
    std::unique_ptr<juce::dsp::Oversampling<float>> oversampler4x_;
    std::unique_ptr<juce::dsp::Oversampling<float>> oversampler8x_;
    int attemptedOversamplingChoice_ = 0;
    static constexpr std::array<int, 6> kOversamplingFactors{1, 2, 4, 8, 2, 4};
    bool attemptedLiteFallback_ = false, attemptedGridCurrent_ = true;
    bool attemptedPowerAmpProfile_ = true;
    int attemptedPreampLite_ = 1;
    const char* liteSwitch_ = liteSwitches[1];
    std::optional<AmpSection> ampSection_;
    std::optional<bool> previewPentodePairs_;
    std::optional<MainsSupply> mainsSupply_;
    int currentOversamplingFactor_ = 1;
    bool useHalfBand_ = false;
    bool oversamplersPrepared_ = false;
    wdf::HalfBandOversampler halfBandOversamplerL_{wdf::OversamplingFactor::X1};
    wdf::HalfBandOversampler halfBandOversamplerR_{wdf::OversamplingFactor::X1};
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::Thiran> halfBandPadding_{2};
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::Thiran> standInDelay_{64};
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::Thiran> cutDelay_{64};
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> dryDelay_{32};
    std::atomic<int> processingLatencySamples_{0};
    int dryDelaySamples_ = 0;

    juce::dsp::Oversampling<float>* activePolyphaseOversampler() const noexcept;
    void applyPendingCircuitOptions(bool beside = false); // beside a playing rig only from the timer, which finishes the swap
    void updateReportedLatency();
    void processDryDelay(juce::dsp::AudioBlock<float> block, bool replace, int latency) noexcept;

    // Engine instances (stereo pair)
    // Serialises loads from the timer, a bounce, prepareToPlay and the host state; recursive so a caller can hold it across its load.
    mutable std::recursive_mutex loadMutex_;
    mutable std::mutex engineMutex_;
    int autosaveTicks_ = 0;
    std::unique_ptr<wdf::Engine> leftEngine_;
    std::unique_ptr<wdf::Engine> rightEngine_;
    std::atomic<bool> liteOnlySheet_{false}; // its instrument's fullReady is false
    // The Lites play the whole device. Chosen by hand they hold no Full engine; what needs one reloads the device.
    bool liteWhole_ = false;
    bool liteByChoice() const { return liteAllowed() && blockLite(false) == 2 && (!(liteFitted() & 2) || blockLite(true) == 2); }
    // Each Lite and its fallback's adapting copy come with a device's load, so a place never loaded has none; the preamp's
    // copy only with a preamp stand-in to adapt.
    std::unique_ptr<SectionModel> lightLeft_, lightRight_;
    int dynamicsControl_ = -1, dynamicsSense_ = -1, dynamicsSenseRight_ = -1;
    bool dynamicsWhole_ = false;
    // A Full compressor or gate in a slot keeps its whole Lite running beside it, for the rest of a block Full is late in.
    bool dynamicsCover_ = false;
    // The switches a whole Lite follows, playing or beside Full.
    struct CoverSwitch { int knob, group, throws; };
    std::vector<CoverSwitch> coverSwitches_;
    bool powerAmpProfileActive_ = false, attemptedProfileActive_ = false;
    bool powerAmpProfileAvailable_ = false;
    std::vector<std::pair<const std::atomic<float>*, float>> powerAmpProfileControlDefaults_;
    std::vector<std::pair<int, const std::atomic<float>*>> lightKnobs_;
    // A whole amp on Lite: the preamp's fitted layers stand in for the engine up to the cut.
    std::unique_ptr<SuperSimplePowerAmp> preampLeft_, preampRight_;
    bool preampLight_ = false, preampStandIn_ = false, wholeLite_ = false;
    std::vector<std::string> liteSectionSwitches_;  // a move reloads, so the section plays exact off its fitted throw
    std::string litePick_;
    std::vector<std::pair<int, const std::atomic<float>*>> preampKnobs_;
    // A device fitted per throw keeps every throw's Lite text, so a move swaps in its Lite without a reload or a file read:
    // the timer builds it into the spare pair (state 0), the audio thread takes it (1) and fades out of what it swapped out (2).
    std::map<std::string, std::string> throwLites_;
    std::map<std::string, std::string> voiceLites_; // the voice sections' Lites by id
    std::string throwLitePending_;
    std::unique_ptr<SuperSimplePowerAmp> throwLeft_, throwRight_;
    std::vector<std::pair<int, const std::atomic<float>*>> throwKnobs_;
    std::atomic<int> throwState_{0};
    // The new Lite may need the top-end correction the old one did not, which the slot's tick derives.
    void throwTaken() noexcept {
        throwState_.store(0, std::memory_order_release);
        (host_ ? host_ : this)->movement_.seen.store(true, std::memory_order_release);
    }
    int throwFade_ = 0;
    std::array<std::array<float, 64>, 2> throwOld_{};
    static constexpr double kThrowFade = .005;
    // With the exact power amp on, the profile plays the full circuit's cut voltage beside it
    // and takes over spans the exact solve rejects or is about to miss the deadline in.
    static constexpr int kFallbackCheck = 16;
    static constexpr double kOutputReserve = 150e-6; // the output effects' slow blocks over their running mean
    static constexpr double kFallbackBudget = .75, kFallbackFadeIn = .005, kFallbackHold = .05, kFallbackFadeOut = .01;
    static constexpr double kCutGainDecay = 1. - 1. / 128; // long enough that a low note's phase shift averages out
    juce::AudioBuffer<float> profileFallback_;
    int powerAmpTapIndex_ = -1;
    // The preamp alone with its stand-in load, as the profile learned it: it feeds the profile while the
    // exact power section is skipped, since the full circuit's cut then sees a frozen load.
    std::unique_ptr<wdf::Engine> standbyEngine_;
    std::vector<double> svStandby_;
    int standbyIn_ = -1, standbyOut_ = -1;
    double standbyTapGain_ = 1., standbyDc_ = 0.;
    juce::AudioBuffer<float> standbyTap_;
    int standbyLiteHold_ = 0;
    float standbyLitePhase_ = 0.f;
    std::vector<std::pair<int, int>> standbyPots_, standbyVarRes_;
    std::vector<size_t> standbyContacts_;
    std::vector<std::pair<int, double>> standbyPotValues_, standbyVarResValues_, standbyResistorValues_;
    // The preamp cut's supply rails sag with the power section's output, as the whole amp's shared supply does.
    struct RailFollow {
        size_t source;
        double rest, voltsPerPower, attack, release, smoothing, volts, from, follower = 0., power = 0.;
    };
    std::vector<RailFollow> railFollow_;
    double railSum_ = 0.;
    int railCount_ = 0;
    void followRail(const float* out, int numSamples) noexcept;
    std::array<double, 2> powerAmpCutVolts_{1., 1.};
    double fallbackTapDc_ = 0.;
    std::unique_ptr<LiteAdapt> liteAdapt_, preampAdapt_, throwAdapt_;
    float fallbackPhase_ = 0.f;
    // A Lite/Full switch while playing keeps a Lite-only path beside the main one for a window, then fades over (playSide):
    // the old Lite heard while Full warms up and proves it fits, or the new Lite warming up unheard before it takes over.
    struct Side {
        std::unique_ptr<SectionModel> light, lightRight;
        std::unique_ptr<SuperSimplePowerAmp> preamp, preampRight;
        std::vector<std::pair<int, const std::atomic<float>*>> lightKnobs, preampKnobs;
        bool preampOn = false, lightOn = false, whole = false;
        double volts = 1., trim = 1.;
    };
    std::unique_ptr<Side> side_;
    // A slot in a rig plays a copy of itself loaded the other way instead (playWithCopy).
    std::unique_ptr<LiveWDFPluginProcessor> copy_;
    // 1 old Lite heard while Full is tried, 2 fading back to the main path, 3 done, 4 the other one running unheard,
    // 5 fading to it, 6 heard, 7 the reloaded slot warming up under its copy, 9 a dropped copy the audio thread lets go of.
    std::atomic<int> sideState_{0}, sideLeft_{0};
    bool switchHandOver_ = false; // a switch move waits for its copy
    bool handoverCopy_ = false;   // this is such a copy
    bool sideFull_ = false;
    float sideMix_ = 0.f;
    bool sideDelayed_ = false;
    int sideTailAt_ = 0;
    std::array<std::array<float, kFallbackCheck>, 2> sideTail_{};
    juce::AudioBuffer<float> sideIn_;
    static constexpr double kSwitchWindow = 2., kOverloadWindow = .25, kSwitchWarm = .05, kCopyWarm = .5;
    static constexpr int kSideHeld = 1 << 30; // the audio thread waits for a tick to find it warm, however late
    bool liteOnly() const noexcept {
        return (preampLight_ && (powerAmpProfileActive_ || ampSection_ != AmpSection::both))
            || (powerAmpProfileActive_ && (ampSection_ == AmpSection::powerAmp || wholeLite_));
    }
    // Whether a switch waits out its window: Auto's do. LIVEWDF_SWITCH_WINDOW: every switch does, so a render can script one.
    bool switchWaits() const {
        static const bool always = std::getenv("LIVEWDF_SWITCH_WINDOW") != nullptr;
        return always || (!isNonRealtime() && liteAllowed() && (blockLite(false) == 1 || (!host_ && (liteFitted() & 2) && blockLite(true) == 1)));
    }
    std::unique_ptr<Side> buildSide();
    bool sideActive() noexcept;
    bool takeSideInput(const juce::AudioBuffer<float>& buffer) noexcept;
    // Not yet playing as it was loaded to: its EQ Lite still being derived, or Preview still loading.
    bool warming() const {
        return eqLight_ && !eqDerived_ ? !eqDerivedKey_ || eqJob_.valid()
                                       : !litePlaying() && compiledPreviewRequested() && outputOnlyPreviewAllowed_ && !previewPrepared_;
    }
    std::unique_ptr<LiveWDFPluginProcessor> buildCopy();
    void easeReload(juce::AudioBuffer<float>& buffer, bool toLite = false) noexcept;
    void fadeSide(juce::AudioBuffer<float>& buffer, const juce::AudioBuffer<float>& other) noexcept;
    void playWithCopy(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) noexcept;
    void playSide(juce::AudioBuffer<float>& buffer, bool wantStereo, double inGain, double outputScale, bool matchOutput) noexcept;
    std::array<float, 2> standInOffset_{}, lastOut_{}, lastLite_{};
    int fallbackHold_ = 0;
    // Set while the chain's audio thread plays this unit's stand-in and blend: the unit then only solves, writes its
    // misses here and publishes its Lite's input and output scales and its output gain.
    float* standInFlags_ = nullptr;
    std::array<std::atomic<float>, 3> standInScales_{};
    std::atomic<bool> standInRestore_{false};
    std::atomic<bool> fallbackDelayed_{false};
    float calibrationFade_ = 1.f;
    void prepare(double sampleRate, int samplesPerBlock);
    bool usesOutputEffects() const noexcept;
    void buildOutputEffects();
    std::optional<std::pair<double, int>> pendingPrepare_;
    std::atomic<bool> playedSincePrepare_{false};
    double builtRate_ = 0.;        // the host rate the engines were built at
    bool playedSinceBuild_ = false; // under engineMutex_
    bool reopenDevice_ = false;
    int silentTicks_ = 0, reopens_ = 0;
    std::atomic<bool> preparing_{false};
    std::atomic<bool> tunerOpen_{false};
    float tunerGain_ = 1.f;
    ScopeAudioBuffer tunerInput_;
    long long profileFallbacks_ = 0;
    long long helperCuts_ = 0, liteChainBlocks_ = 0;
    std::array<long long, 2> chainTakeovers_{};
    std::atomic<double> outputSampleCost_{0.}; // helpers read it for their cutoff
    long long outputBlockNs_ = 0, chainDoneNs_ = 0;
    std::chrono::steady_clock::time_point lastCutoff_{};
    PastCutoff pastCutoff_;
    double liteReserve_ = 0.; // seconds of Lite work past the cutoff in a block, decaying peak
    long long standInSamples_ = 0, coverSamples_ = 0;
    bool fallbackMissed_ = false;
    double fallbackSampleCost_ = 0., rightSampleCost_ = 0.;
    double engineOutputFullScaleVolts_ = 1.0;
    std::atomic<bool> makeupOffered_{false};
    unsigned long long engineGeneration_ = 0;

    struct AffineKey {
        unsigned long long generation = 0;
        long long revision = 0;
        bool stereo = false;
        bool operator==(const AffineKey&) const = default;
    };
    struct AffineResult {
        AffineKey key;
        wdf::Engine::MixedAffineSetup left;
        std::optional<wdf::Engine::MixedAffineSetup> right;
    };
    std::optional<AffineKey> observedAffineKey_, requestedAffineKey_;
    std::optional<AffineResult> readyAffine_;
    // Plans for the engines to install, or storage they fill for a job. Between asked and served it is the engines' side's.
    std::optional<AffineResult> affineTrade_;
    bool affineInstalls_ = false, affineCaptured_ = false;
    std::atomic<bool> affineAsked_{false};
    void serveAffine() noexcept;
    std::atomic_flag ownAffineWorkerBusy_;
    std::atomic_flag& affineWorker() noexcept;
    std::future<AffineResult> affineJob_;
    using TransferRevision = std::array<long long, 5>; // transfer, controls, channel affine plans, preview request
    struct SettledTransfer {
        // A right unit with its own values is no peer: a peer shares the left unit's model cards and part values.
        SettledTransfer(unsigned long long currentGeneration, const wdf::Circuit& circuit, const std::optional<wdf::Circuit>& rightCircuit)
            : generation(currentGeneration), left(circuit), right(rightCircuit ? wdf::Engine::LiveTransferSetup(*rightCircuit) : left.makePeer()) {}
        unsigned long long generation = 0;
        wdf::Engine::LiveTransferSetup left, right;
        bool affine = false;
        long long installedRevision = 0;
        bool stereo = false;
        bool compilePreview = false;
    };
    std::pair<unsigned long long, long long> exactRoutesPrepared_{~0ull, -1};
    std::future<SettledTransfer> settledTransferJob_;
    std::atomic<SettledTransfer*> pendingSettledTransfer_{nullptr}, retiredSettledTransfer_{nullptr};
    bool settledTransferPublished_ = false;
    bool initialTransferPending_ = false;
    bool previewPrepared_ = false; // eligibility was evaluated for these control/transfer revisions
    std::atomic<int> previewLoadOverruns_{0};
    long long previewLinearRevision_ = -1, previewControlRevision_ = -1;
    bool outputOnlyPreviewAllowed_ = false;
    // The timer can service an idle engine directly. During playback the
    // callback publishes the revision and handles pending captures itself.
    static constexpr long long noAudioSinceTick = -2, adjustedAudioTransfer = -1;
    std::atomic<long long> audioTransferRevision_{noAudioSinceTick};
    std::atomic<std::chrono::steady_clock::rep> playedAt_{0};
    enum class CaptureState { idle, requested, needsStorage, done };
    std::atomic<CaptureState> captureState_{CaptureState::idle};
    struct TransferCapture {
        std::optional<SettledTransfer> work;
        std::optional<TransferRevision> revision;
        bool wantPreview = false;
    } capture_;
    std::optional<TransferRevision> observedTransferRevision_, preparedTransferRevision_;
    wdf::Circuit settledControlCircuit_;
    std::optional<wdf::Circuit> settledRightCircuit_;

    /// Guards the control-side copies: the pot/switch groups, the switch
    /// throws and the live positions the editor draws.
    ///
    /// **Deliberately not `engineMutex_`.** The audio thread holds
    /// `engineMutex_` for a whole block, and the editor polls this state at
    /// 30 Hz. When the polls took the engine lock, the audio thread's
    /// `try_lock` failed and the block was replaced by dry input -- the engine
    /// was fine, the plugin had stopped running it for that block. The audio
    /// thread never takes this mutex; writers take it while they already hold
    /// `engineMutex_`, so audio reads are serialised by the engine lock and UI
    /// copies by this one.
    mutable std::mutex controlMutex_;
    wdf::LiveWDFDocument currentDoc_;
    juce::StringArray savedParameters_; // ids in the session being restored
    std::shared_future<std::string> cacheDocument_; // written out when a Full plan first asks

    /// The file the circuit was loaded from, so it can be re-read. Empty when
    /// the circuit came from host state rather than a file.
    juce::File currentFile_;

    /// Why the last load failed, in the user's words.
    std::string lastError_;

    int inSourceIndex_ = -1;
    int outNodeIndex_ = -1;
    /// A linked stereo unit's right input and output in its one engine, or -1.
    int linkIn_ = -1, linkOut_ = -1;
    bool attemptedStereoLink_ = false, linkable_ = false; // the latter kept, as an export asks every block

    /// The voltage the circuit makes at its output when the input is at full
    /// scale, read off the Output terminal.
    ///
    /// The output is divided by it, so a preamp that makes 100 volts hands back
    /// a signal that peaks at 1.0 for a full-scale input. This is LiveSPICE's
    /// `Speaker.V0dBFS` -- "Voltage of the full signal level at this
    /// component" -- and it is the user's number, not ours: they write it on
    /// the Output terminal, and the circuit is not changed, only scaled.
    ///
    /// 1 when the document has not said, which scales nothing.
    std::atomic<double> outputFullScaleVolts_{1.0}, outputPreviewTrim_{1.0};
    std::atomic<double> previewTolerance_{wdf::Engine::kPreviewTolerance};
    std::atomic<bool> outputAtSpeakerLevel_{false};
    std::atomic<double> inputVoltsPerFullScale_{1.0};
    std::atomic<double> previewPeakVolts_{2.0};
    double previewPadScale_ = 1.;
    double previewPadOutputBias_ = 0.;
    juce::SmoothedValue<double> previewPadGain_{1.};

    std::vector<double> baseSourceValues_;

    /// Per-block scratch, allocated when the circuit or block size changes.
    /// Keeping these here is what makes `processBlock` allocation-free in the
    /// normal case: the old code copied the source vector twice and copied the
    /// dry buffer on every block.
    std::vector<double> svLeft_;
    std::vector<double> svRight_;
    juce::AudioBuffer<float> dryBuffer_;
    juce::AudioBuffer<float> cutInput_;
    double cutGain_ = 0.;
    std::array<double, 3> cutSums_{};
    std::array<float, 2> cutEnd_{}, cutOffset_{}, easeOffset_{}, easeMix_{}, lastHeard_{};
    unsigned long long heardGeneration_ = ~0ull;
    std::array<float, 2> headLast_{}, headOffset_{}, headMix_{}; // the same at a split amp's cut
    bool held_ = false, headHeld_ = false;
    void holdLast(juce::AudioBuffer<float>& buffer, std::array<float, 2>& last, bool& held) noexcept;
    void ease(juce::AudioBuffer<float>& buffer, std::array<float, 2>& last, std::array<float, 2>& offsets, std::array<float, 2>& mixes, bool& held) noexcept;
    int cutFade_ = 0, cutEased_ = 0;
    unsigned long long cutFor_ = ~0ull;
    long long cutSamples_ = 0;

    /// Live controls, grouped by label. Built when a document is loaded and
    /// read while the engine lock is held.
    std::vector<wdf::LiveControlGroup> potGroupsInCircuit_;
    std::vector<wdf::LiveControlGroup> switchGroupsInCircuit_;
    std::vector<int> switchGroupStates_;   // parallel to switchGroupsInCircuit_

    /// Engine indices of every grouped member, resolved at load, and the
    /// per-block batch built from them (reserved at load, so no allocation).
    struct PotControl {
        const std::atomic<float>* knob = nullptr;
        juce::SmoothedValue<double> position;
        const wdf::PortImpedanceRange* impedance = nullptr;
        std::vector<double> stops;
        double targetPosition(double value) const;
        double targetPosition() const { return targetPosition(knob->load(std::memory_order_relaxed)); }
    };
    struct PotTarget { int group; int index; bool varRes; };
    struct SwitchTarget { size_t group; std::vector<int> resistors; };
    static constexpr size_t numPorts = 2;
    static constexpr std::array<const char*, numPorts> portParameterIds{"source_impedance", "load_impedance"};
    struct PortControl {
        std::optional<wdf::PortImpedanceRange> range;
        const std::atomic<float>* parameter = nullptr;
        bool enabled = false;
    };
    std::array<PortControl, numPorts> ports_;
    std::optional<std::array<float, numPorts>> rejectedPortRequest_;
    std::atomic<std::uint64_t> restoredDocumentRevision_{0};
    std::array<PotControl, kMaxPotKnobs + numPorts> potControls_;
    int potControlCount_ = 0;
    int samplesUntilPotUpdate_ = 0;
    bool potsMoving_ = false;
    bool rightIdle_ = false, rightStale_ = false, rightFollowsLeft_ = false, warpFollows_ = false;
    mutable std::mutex unitsMutex_;
    std::array<wdf::Unit, 2> units_, playingUnits_; // asked for, and loaded under the load lock
    std::atomic<bool> unitsChanged_{false};
    std::atomic<bool> unitsOffered_{false};
    bool unitsFolded_ = false, unitsSplit_ = false; // the last load: mono played the left unit on both engines; the engines play different units
    static bool unitsDiffer(const std::array<wdf::Unit, 2>& units) { return units[0].toJson() != units[1].toJson(); }
    std::atomic<bool> liveControlUpdateFailed_{false};
    std::atomic<bool> gatedSwitchChanged_{false};
    // A circuit whose cards differ per mode rebuilds on a mode switch.
    bool modeTerms_ = false;
    std::vector<PotTarget> potTargets_;
    std::vector<SwitchTarget> switchTargets_;
    std::vector<std::pair<int, double>> potMoves_, varResMoves_, resistorMoves_;
    // A moved switch's contacts glide in log-ohms on the pots' live path: no rebuild.
    struct ContactGlide { int resistor; double from, to, ohms; };
    std::vector<ContactGlide> contactGlides_;
    int glideLeft_ = 0, glideLength_ = 1;
    static constexpr double kSwitchGlide = .020;
    double glideAt() const noexcept { return 1. - static_cast<double>(glideLeft_) / glideLength_; }
    static double contactOhms(const ContactGlide& contact, double at) noexcept;
    void appendContactMoves(std::vector<std::pair<int, double>>& moves, double at) const;
    void glideContacts();
    // A modulation device's LFO part, solved beside the pedal while the Lite is heard. Entering Lite takes its states
    // from the full engine, leaving Lite hands them back, so the sweep is the same one in Lite and Full.
    ModulationLite modulation_, modulationRight_;
    BbdLite bbd_, bbdRight_;
    std::unique_ptr<TremoloLite> tremolo_;
    // Stereo Full gives the right lane's stand-in its own LFO, built with the right unit's values.
    std::unique_ptr<wdf::Engine> lfoEngine_, lfoRight_;
    std::vector<double> lfoSources_, lfoSourcesRight_;
    int lfoOut_ = -1, lfoFullOut_ = -1, lfoColorGroup_ = -1;
    std::vector<std::pair<int, int>> lfoPots_;
    std::vector<SwitchTarget> lfoSwitches_;
    std::vector<std::pair<int, double>> lfoPotMoves_, lfoResistorMoves_, lfoRightPotMoves_;
    std::vector<std::pair<size_t, size_t>> lfoCaps_, lfoOpAmps_;
    // A synth's voice Lite takes the modulation Lite's place: it plays the same MIDI CV as Full every block.
    livewdf::voicelite::Voice voiceLite_;
    bool voiceLoaded_ = false;
    std::vector<double> voiceVolts_;
    // Samples since the output last moved with no key held, of the voice Lite without a pool and of a pool's shared part.
    // They rest after kSettleSeconds, when their slowest coupling capacitors have settled too.
    static constexpr double kSettleSeconds = 10.;
    static constexpr float kRestPeak = 1e-7f; // -140 dBFS
    int voiceQuiet_ = 0, sharedQuiet_ = 0;
    std::uint32_t restMoves_ = 0;
    long long voiceSkipped_ = 0;
    double voiceRest_ = 0., sharedRest_ = 0.;
    std::array<VelocityCutoff, 2> openCutoff_; // each lane's engine, for a synth without a pool
    double velocityGain_ = 1.;
    // Each channel's way between its modulation Lite and Full, so stereo plays the two on their own cores.
    struct alignas(64) ModulationLane {
        double mix = 0., resume = 0., held = 0.;
        int warm = 0, hold = 0;
        bool paused = false, cold = false;
    };
    std::array<ModulationLane, 2> modulationLanes_{};
    bool shadowStarted_ = false, shadowStartedRight_ = false;

    /// Stereo runs the right engine on `rightWorker_`; both engines replay the
    /// same control steps, logged before the block, at the same sample index.
    struct ControlStep { double scale, makeup; bool retry; int potRow; };
    static constexpr int kControlChunk = 1024;
    std::array<ControlStep, kControlChunk> controlLog_;
    std::array<std::array<double, kMaxPotKnobs + numPorts + 1>, kControlChunk / 8 + 2> potLog_;
    std::vector<std::pair<int, double>> rightPotMoves_, rightVarResMoves_, rightResistorMoves_;
    BlockWorker rightWorker_;
    long long rightSeenNs_ = 0; // the right worker's job time at the last block
    struct OutputSample {
        double volts;
        const std::vector<double>* nodes;
    };
    struct StepSettings { int in, out; double tolerance; };
    OutputSample exactStep(wdf::Engine& engine, std::vector<double>& sources, double input, const StepSettings& settings) noexcept;
    void replayStep(wdf::Engine& engine, std::vector<std::pair<int, double>>& pots, std::vector<std::pair<int, double>>& varRes,
                    std::vector<std::pair<int, double>>& resistors, const ControlStep& step, const decltype(potLog_)& log) noexcept;
    // Which engines and Lites play a block, decided once at its start.
    struct BlockRoute {
        bool profileOnly, lightOnly, modulationLite, modulationPlays, linked, lanesShared, processStereo;
    };
    // Ends the right lane's following of the left: it goes on from where the left one is.
    void partLanes() noexcept;
    BlockRoute chooseRoute(const juce::AudioBuffer<float>& buffer, bool wantStereo) const noexcept;
    // What prepareBlock settles for the solve. Both functions bind the members by position, so the order is the binding's.
    struct BlockSetup {
        bool compiledPreview, matchOutput, wantStereo, playsCv, voicePlays, dryAvailable, unitBound, meterGainReduction;
        float outputGain, wetMix, outputScale, dryMix;
        double presetInput, inputScale, inputPower, solveTolerance;
        int inIdx;
        size_t cabledCount = 0;
        std::array<std::pair<size_t, const float*>, kJacks> cabled{};
        std::span<const wdf::MidiCv::Port> cvPorts;
        std::unique_lock<std::mutex> lock;
        juce::dsp::Oversampling<float>* activeOversampler;
        juce::dsp::AudioBlock<float> block;
        std::chrono::steady_clock::time_point solveStart;
        BlockRoute route;
    };
    bool prepareBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages, int numChannels, int numSamples, BlockSetup& setup);
    struct ChunkRun;
    double meanSquare(const juce::AudioBuffer<float>& buffer, std::array<double, 2>& state) const noexcept;
    void blendFallback(juce::AudioBuffer<float>& buffer, float* fallbackTap, float* rightTap, float* fallbackFlag, const float* standbyTap,
                       int standbyDone, bool standIn, bool timed, bool knobsMoved) noexcept;
    void takeThrowCover() noexcept;
    template <typename Play> void playThrowFade(juce::AudioBuffer<float>& part, Play&& play) noexcept;
    void playStandIn(juce::AudioBuffer<float>& heard, float* lite, float* flag, bool timed) noexcept;
    void playCutRest(juce::AudioBuffer<float>& buffer, int at) noexcept;
    void blendStandbyLite(float* standbyTap, const float* lite, int standbyDone, int numSamples) noexcept;
    void publishProbes(const OutputSample& last, int outIdx) noexcept;
    // Audio thread: the timer holds the engine for microseconds, a load for much longer, so wait out only the first
    // instead of playing the block dry.
    std::unique_lock<std::mutex> tryLockEngine() const noexcept {
        std::unique_lock lock(engineMutex_, std::defer_lock);
        for (const auto until = std::chrono::steady_clock::now() + std::chrono::microseconds(20);
             !lock.try_lock() && std::chrono::steady_clock::now() < until;) {}
        return lock;
    }
    // Every other holder of engineMutex_ waits for a helper the audio thread left finishing past the cutoff.
    std::unique_lock<std::mutex> lockEngines() noexcept {
        // Waited for unlocked, or the audio thread could not lock the engine for the whole hold.
        for (;;) {
            while (std::ranges::any_of(chainWorkers_, &BlockWorker::busy))
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            std::unique_lock lock(engineMutex_);
            if (std::ranges::none_of(chainWorkers_, &BlockWorker::busy)) {
                waitStandby();
                return lock;
            }
        }
    }
    // The standby preamp's block, owned here so a step still running past the cutoff finishes on its own: it reads
    // standbyTap_ channel 2, writes channel 3 and counts the samples it has published.
    struct StandbyJob {
        LiveWDFPluginProcessor* p = nullptr;
        double scale = 0., inScale = 0., tolerance = 0.;
        int samples = 0;
        bool moved = false;
        std::vector<std::pair<double, double>> rails; // each followed rail's start and end over the block
        std::atomic<int> done{0};
        void operator()() noexcept { p->runStandby(); }
    } standbyJob_{this};
    void runStandby() noexcept;
    // A standby the audio thread did not wait for, and blocks it was still running at their start.
    bool standbyBusy_ = false;
    long long standbyBusyBlocks_ = 0;
    void waitStandby() noexcept {
        if (std::exchange(standbyBusy_, false))
            standbyWorker_.join();
    }
    // Solves the standby preamp from the block's input beside the main solve.
    BlockWorker standbyWorker_;
    static constexpr int PIPELINE_CHUNK = 16;
    std::array<BlockWorker, chain::circuitSlots.size() + 1> chainWorkers_; // the last one plays a split amp's tail
    bool pipelineChunk_ = false;
    CpuMeter cpu_;
    // A block skipped for a lock the control side holds is a dropout, so the meter counts it with the late ones.
    void lockMissed() noexcept {
        auto& meter = (host_ ? host_ : this)->cpu_;
        meter.miss(0);
        meter.locked.fetch_add(1, std::memory_order_relaxed);
    }
    int hostBlock_ = 0;
    void (*chainStall_)(int stage, int from, bool claimed) = nullptr; // the takeover checks delay workers with it
    bool playChainPipelined(juce::AudioBuffer<float>& buffer, float inputGain) noexcept;
    struct ChainBlock;
    struct ChainJob {
        LiveWDFPluginProcessor* p = nullptr;
        BlockWorker* worker = nullptr;
        int lo = 0, hi = 0, us = 0;
        long long busyNs = 0;
        ChainBlock* block = nullptr;
        void operator()() noexcept { p->playChainJob(*this); }
    };
    // A pipelined block's stages and buffers, kept off the callback's stack and the host's buffer so that a helper
    // never reaches either: stage k reads planes 2k and 2k+1 and writes 2k+2 and 2k+3; the first two hold the input.
    struct ChainBlock {
        std::array<int, chain::circuitSlots.size() + 1> at{}, after{};
        std::array<ChainJob, chain::circuitSlots.size() + 1> jobs{};
        int samples = 0, channels = 0, heardBy = -1;
        bool split = false;
        float* const* side = nullptr;
        float inputGain = 1.f;
        std::chrono::steady_clock::time_point cutoff;
        juce::AudioBuffer<float> storage;
        std::array<float*, 2 * (chain::circuitSlots.size() + 2)> plane{};
        // The audio thread's stand-in: its Lite, the unit's misses, the misses it blends with and the two heard lanes.
        std::array<float*, 5> standIn{};
        // next[k] only decides which thread plays stage k's next chunk, so it is relaxed. Samples and circuit state
        // reach the next thread through ready[k]'s release/acquire, and the starting values through post()'s release.
        std::array<std::atomic<int>, chain::circuitSlots.size() + 1> next{}, ready{};
    };
    // A helper still inside its stand-in stage when its block ended owns that block's context, the units the stage
    // plays (chainOut_) and their stand-in flags until its worker stops running; until then the audio thread plays the
    // other context with that stage on its stand-in and leaves those units alone: no reset, no meters, no arrangement.
    std::array<ChainBlock, 2> chainBlocks_;
    ChainBlock* chainBlock_ = chainBlocks_.data();
    std::atomic<unsigned> chainOut_ = 0;
    int outUnit_ = -1;
    // Until the held helper is back, a cable from a unit it plays reads as unplugged: it still writes that unit's taps.
    bool tapHeld(unsigned tap) const noexcept {
        const auto unit = tap - 3;
        return unit < 2 * chain::circuitSlots.size() && chainOut_.load(std::memory_order_relaxed) >> unit % chain::circuitSlots.size() & 1u;
    }
    void chainBack() noexcept;
    void playChainStage(ChainBlock& block, int k, int from, int to, long long* busyNs = nullptr) noexcept;
    void playChainJob(ChainJob& job) noexcept;

    /// A source that is running an AC signal: which source, how big, how fast.
    ///
    /// The signal source is a DC voltage, or an AC one -- an amplitude and a
    /// frequency. The plugin has to generate that sine itself, because the
    /// engine drives sources with values the caller supplies and a host's audio
    /// is not a sine wave.
    struct AcSource {
        int index = -1;
        double ac = 0.0;
        double freq = 0.0;
    };
    std::vector<AcSource> acSources_;
    std::vector<AcSource> acCurrentSources_;
    std::vector<AcSource> lfoAc_;
    std::vector<double> lfoBaseSources_;

    /// The sample counter the AC sources' phase is counted from, and the rate
    /// they are counted at -- the *oversampled* rate, because that is the rate
    /// the engine is stepped at.
    long long acSampleCounter_ = 0;
    double acSampleRate_ = 48000.0;

    /// Probe nets and their engine node, resolved at load; the audio thread
    /// only writes `probeVoltages_`, and skips the write when the UI holds the lock.
    mutable std::mutex probeMutex_;
    std::vector<std::pair<std::string, int>> probeNodes_;
    std::vector<double> probeVoltages_;
    std::atomic<float> signalActivity_ { 0.0f };

    /// Gain reduction: level followers on the circuit's input and output, against
    /// the circuit's gain at a quiet tone that a worker measures for the current knobs.
    std::atomic<bool> dynamicsCircuit_{false};
    std::atomic<double> playedInputScale_{1.0}, playedOutputScale_{1.0};
    bool gate_ = false;
    std::string gateThreshold_; // a gate's threshold part
    std::atomic<float> gainReductionDb_{0.f}, instantGainReductionDb_{0.f}, inputLevelDb_{-120.f};
    juce::RangedAudioParameter *gainReductionMeter_ = nullptr, *envelopeMeter_ = nullptr;
    std::array<juce::AudioParameterChoice*, chain::circuitSlots.size()> playingLiteReadouts_{}; // the amp's place holds the whole instance's
    std::atomic<double> staticGainDb_{std::numeric_limits<double>::quiet_NaN()}, staticShutDb_{-60.};
    std::array<double, 2> grInputFilter_{}, grOutputFilter_{};
    double grInputPower_ = 0., grOutputPower_ = 0., grVuDb_ = 0.;
    /// The meter's reference, and how far below it a shut gate sits.
    struct StaticGain { double db = 0., shutDb = -60.; };
    FollowedCurve<StaticGain> staticGain_;
    double staticGainScale_ = std::numeric_limits<double>::quiet_NaN(); // the input scale the reference was measured at, none until it is current
    /// The meter keeps the last reference while the next is measured. True once it is the current knobs' own.
    bool measureStaticGain();
    void measureEqCurve();
    void measureCompressorCurve();
    void dropCurves();
    void followSwitchParameters();
    void swapThrowLite();
    static std::vector<double> controlMoves(std::span<const PotControl> controls, const std::vector<PotTarget>& targets, const std::vector<SwitchTarget>& switches,
                                            const std::vector<int>& states, EqLight::Moves& pots, EqLight::Moves& varRes, EqLight::Moves& resistors);
    std::vector<double> controlMoves(EqLight::Moves& pots, EqLight::Moves& varRes, EqLight::Moves& resistors) const {
        return controlMoves(potControls_, potTargets_, switchTargets_, switchGroupStates_, pots, varRes, resistors);
    }
    void deriveEqLight(bool wait);
    bool followEqKnobs();
    std::uint32_t eqMoves_ = 0; // the rig's move count its models are up to
    /// A Lite fitted to the corrected card has the top end already, so alone it plays without the correction.
    bool warps() const noexcept { return warpCorrected_ && (eqLight_ || (dynamicsWhole_ ? lightLeft_->sidechain()->fitWarped : !preampLight_ || preampLeft_->fitWarped)); }
    std::atomic<bool> eqCircuit_{false}, compressorCircuit_{false};
    FollowedCurve<EqCurve> eqCurve_;
    FollowedCurve<CompressorCurve> compressorCurve_;
    // Loaded from its text when a host first asks for the curve.
    std::string compressorJson_;
    std::optional<DynamicsLight> compressorLite_;
    // A right unit with its own values gets its own layers in `right`.
    struct EqDerivation { std::unique_ptr<EqLight::Model> model, warp; std::string error, warpError; std::unique_ptr<EqDerivation> right; };
    // The sheet and units it was derived from, the rate and the knobs: every instance and session with the same key plays the same Lite.
    using EqKey = std::tuple<std::uint64_t, double, std::vector<double>>;
    using KeptEq = std::pair<EqKey, std::shared_ptr<const EqDerivation>>;
    std::uint64_t eqSheet(wdf::LiveWDFDocument doc, const std::array<std::string, numPorts>& fixtures, bool eq, bool warp) const;
    std::uint64_t eqSheet_ = 0;
    static std::shared_ptr<const EqDerivation> keptEq(const EqKey& key, std::shared_ptr<const EqDerivation> fresh = nullptr);
    // The left and right unit's.
    using EqNetworks = std::array<std::shared_ptr<const EqNetwork>, 2>;
    static KeptEq deriveEq(EqKey key, const wdf::Circuit& circuit, const std::optional<wdf::Circuit>& right, const EqLight::Moves& pots,
                           const EqLight::Moves& varRes, const EqLight::Moves& resistors, const std::vector<double>& sources, size_t input, int output,
                           const std::vector<std::string>& series, const EqNetworks& networks, bool eq, bool warp);
    void takeEq(KeptEq taken);
    juce::String savedEq();
    void restoreEq(const juce::String& saved);
    KeptEq eqTaken_;
    EqNetworks eqNetworks_;
    std::future<KeptEq> eqJob_;
    EqLight eqLeft_, eqRight_, warpLeft_, warpRight_;
    // A card whose document oversamples plays 1x with the trapezoidal warp undone after it.
    bool eqLight_ = false, eqDerived_ = false, warpCorrected_ = false;
    int warpRamp_ = -1; // samples into its fade; -1 after a load, which starts it full with a curve and at 0 without
    double eqRate_ = 0.;
    std::vector<std::string> eqSeries_;
    std::optional<std::vector<double>> eqDerivedKey_; // none until derived: a device without knobs has an empty key
    std::atomic<double> eqGyratorRatio_{0.};
    void applyCabinetShape();
    void updateGainReduction(double inputPower, double outputPower, double voltsRatio, int samples) noexcept;

    // Circular buffers for dual-trace oscilloscope
    ScopeAudioBuffer inputScopeBuffer_;
    ScopeAudioBuffer outputScopeBuffer_;

    double sampleRate_ = 48000.0;
    int samplesPerBlock_ = 512;

    bool loadCircuitDocument(const wdf::LiveWDFDocument& doc, bool initializePotParameters, bool readyBeforeSwap = false);
    // The Lites a load plays and keeps loaded, with their knobs, for the section the player chose.
    struct LiteChoice {
        std::unique_ptr<SectionModel> light;
        std::unique_ptr<SuperSimplePowerAmp> preamp;
        std::unique_ptr<TremoloLite> tremolo;
        const wdf::ProfileSection* lightSection;
        std::vector<wdf::ProfileSection>::const_iterator preampSection;
        std::string lightJson, preampJson;
        bool device, fitted, lightLoaded, profileLoaded, profileAvailable, profileActive;
        std::vector<std::pair<const std::atomic<float>*, float>> profileControlDefaults;
        std::vector<std::pair<int, const std::atomic<float>*>> lightKnobs, preampKnobs;
        bool beforeExactPower, standIn, preampLoaded, preampLight;
    };
    // A unit's Lite values (LiteAdapt::tune) by device, section and unit; jobs on the chain's worker outlive a load, so they share it.
    struct UnitTunes {
        mutable std::mutex mutex;
        std::map<std::string, std::vector<double>> values;
        std::map<std::string, std::shared_ptr<std::atomic<bool>>> running;  // with each one's cancel
        std::atomic<bool> finished{false};
        // Kept across starts, a file each named by what the tuning depends on; a change to the tuning,
        // its pieces, the built-in part cards or the solver raises the version.
        static constexpr int version = 1;
        juce::File folder = juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF").getChildFile("Unit Lites");
    };
    const std::shared_ptr<UnitTunes> unitTunes_ = std::make_shared<UnitTunes>();
    std::array<std::string, 4> tuneKeys_;  // the power Lite's lanes, then the preamp Lite's: the tuned values each plays, empty for the shipped
    std::array<std::string, 4> tuneUnitLites(const wdf::LiveWDFDocument& doc, const std::vector<wdf::LiveControlGroup>& groups,
                                             const std::array<SuperSimplePowerAmp*, 4>& models, const std::array<const wdf::ProfileSection*, 2>& found,
                                             const std::array<std::string, 2>& shippedJson, std::array<bool, 2> plays,
                                             const std::array<const std::vector<std::pair<int, const std::atomic<float>*>>*, 2>& knobs);
    LiteChoice chooseLites(const wdf::LiveWDFDocument& doc, const std::vector<wdf::ProfileSection>& sections,
                           std::vector<wdf::ProfileSection>::const_iterator tremoloSection,
                           const std::vector<wdf::LiveControlGroup>& groups, AmpSection section, bool hasPowerAmp,
                           bool initializePotParameters);
    bool shouldForceAccurate() const;
    bool powerAmpProfileControlsAtDefaults() const;
    int effectiveOversamplingChoice(const wdf::LiveWDFDocument& doc) const;
    void syncPotParametersFromDocument(const wdf::LiveWDFDocument& doc, const std::map<std::string, float>& kept = {});
    void timerCallback() override;
    void logLateCallbacks();
    void prepareFastLiveAffine(long long audioRevision);
    void prepareSettledLiveTransfer(bool audioActive = false);
    void captureSettledTransferIfRequested() noexcept;
    void applySettledLiveTransfer(bool stereo) noexcept;
    void readLivePotTargets(int rampSamples);
    bool advanceLivePots();
    void applyLiveControlsToEngines(bool pots, bool switches);
    static void appendSwitchMoves(std::vector<std::pair<int, double>>& moves, const std::vector<SwitchTarget>& targets, const std::vector<int>& states);
    wdf::Circuit unitCircuit(const wdf::LiveWDFDocument& doc, const wdf::Unit& unit, double fs, const std::array<double, numPorts>& portPositions,
                             std::array<std::string, numPorts>* fixtureNames) const;
    void buildEngineFromDoc(const wdf::LiveWDFDocument& doc, double fs,
                            const std::array<double, numPorts>& portPositions,
                            std::array<std::string, numPorts>& fixtureNames,
                            std::unique_ptr<wdf::Engine>& left,
                            std::unique_ptr<wdf::Engine>& right,
                            int& inSrcIdx, int& outIdx, double& outputBias,
                            std::vector<double>& baseSources,
                            std::vector<AcSource>& acSourcesOut,
                            wdf::Circuit& settledControlCircuit,
                            std::optional<bool>& previewPentodePairs,
                            std::optional<wdf::Circuit>* settledRightCircuit = nullptr, bool engines = true);

    std::optional<KnobWatch> eqFollow_; // last, as its thread reads the rest

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(LiveWDFPluginProcessor)
};

} // namespace livewdf
