#include "PluginProcessor.h"
#include "Calibration.h"

#include "format/AcSource.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <string_view>
#include <thread>

namespace livewdf {

namespace {

enum class AmpPart { whole, head, tail };
thread_local AmpPart ampPart = AmpPart::whole;
thread_local int tailChunkEnd = 0;
thread_local long long swapStartNs = 0;

// The share of the host block the exact amp may solve before its Lite takes the rest; LIVEWDF_BLOCK_DEADLINE overrides it.
double deadlineShare(double standard) {
    static const double share = [standard] {
        const char* share = std::getenv("LIVEWDF_BLOCK_DEADLINE");
        return share == nullptr ? standard : std::string_view(share) == "off" ? 0. : std::atof(share);
    }();
    return share;
}

// LIVEWDF_DIAG_CUTOFF: the bench's split of a cut block also times the amp's thread off its core.
bool cutoffDiag() {
    static const bool on = std::getenv("LIVEWDF_DIAG_CUTOFF") != nullptr;
    return on;
}

long long threadCpuNs() noexcept {
#if !JUCE_WINDOWS
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return t.tv_sec * 1'000'000'000LL + t.tv_nsec;
#else
    return 0;
#endif
}

// The audio thread does not wait past the cutoff for a job a helper is still running; LIVEWDF_NOWAIT=0 makes it wait.
bool neverWait() {
    static const char* const flag = std::getenv("LIVEWDF_NOWAIT");
    static const bool on = flag == nullptr || std::string_view(flag) != "0";
    return on;
}

// Joins `worker`; never waiting, only until `cutoff`: false when its job is still running then and finishes on its own.
bool joinBy(BlockWorker& worker, std::chrono::steady_clock::time_point cutoff) noexcept {
    while (neverWait() && cutoff != std::chrono::steady_clock::time_point::max() && worker.busy())
        if (std::chrono::steady_clock::now() >= cutoff)
            return false;
        else
            cpuRelax();
    worker.join();
    return true;
}

// LIVEWDF_STANDBY=lite: an amp with a preamp Lite feeds its power Lite from the preamp Lite alone, no exact standby preamp.
bool standbyLiteOnly() {
    static const bool lite = [] {
        const char* standby = std::getenv("LIVEWDF_STANDBY");
        return standby != nullptr && std::string_view(standby) == "lite";
    }();
    return lite;
}

// LIVEWDF_CHAIN_TAKEOVER=chunk: the audio thread takes over any stage a chunk late, as before the take-over rule.
bool waitClaimedStages() {
    static const bool wait = [] {
        const char* rule = std::getenv("LIVEWDF_CHAIN_TAKEOVER");
        return rule == nullptr || std::string_view(rule) != "chunk";
    }();
    return wait;
}

// LIVEWDF_CHAIN_PLAN=measured: the chain's threads come from measured costs instead of the table's.
bool measuredPlan() {
    static const bool measured = [] {
        const char* plan = std::getenv("LIVEWDF_CHAIN_PLAN");
        return plan != nullptr && std::string_view(plan) == "measured";
    }();
    return measured;
}

// LIVEWDF_CHAIN_LOOP=welded: a pipelined amp plays the loop after its output itself, as before that loop was a stage.
bool weldedLoop() {
    static const bool welded = [] {
        const char* loop = std::getenv("LIVEWDF_CHAIN_LOOP");
        return loop != nullptr && std::string_view(loop) == "welded";
    }();
    return welded;
}

// LIVEWDF_CHAIN_OUTPUT=chunked: a pipelined chain plays the output effects per chunk, as before they ran once per block.
bool chunkedOutput() {
    static const bool chunked = [] {
        const char* output = std::getenv("LIVEWDF_CHAIN_OUTPUT");
        return output != nullptr && std::string_view(output) == "chunked";
    }();
    return chunked;
}

// LIVEWDF_CHAIN_OUTPUT=once plays them only at the block's end; by default the audio thread also plays them on what is
// finished while it waits for a helper, in pieces of at least LIVEWDF_CHAIN_OUTPUT_PIECE samples (32).
int waitingOutputPiece() {
    static const int piece = [] {
        const char* output = std::getenv("LIVEWDF_CHAIN_OUTPUT");
        const char* size = std::getenv("LIVEWDF_CHAIN_OUTPUT_PIECE");
        return output == nullptr || std::string_view(output) == "waiting" ? std::max(1, size ? std::atoi(size) : 32) : 0;
    }();
    return piece;
}

void conditionInput(juce::dsp::AudioBlock<float> block, float gain, bool foldToMono) noexcept {
    block.multiplyBy(gain);
    if (foldToMono && block.getNumChannels() > 1) {
        float* left = block.getChannelPointer(0);
        float* right = block.getChannelPointer(1);
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            const float mono = 0.5f * (left[i] + right[i]);
            left[i] = mono;
            right[i] = mono;
        }
    }
}

}  // namespace

void LiveWDFPluginProcessor::processDryDelay(juce::dsp::AudioBlock<float> block,
                                             bool replace, int latency) noexcept {
    if (latency != dryDelaySamples_) {
        dryDelaySamples_ = latency;
        dryDelay_.reset();
        dryDelay_.setDelay(static_cast<float>(latency));
    }
    if (latency == 0)
        return;

    for (size_t ch = 0; ch < block.getNumChannels(); ++ch) {
        float* data = block.getChannelPointer(ch);
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            dryDelay_.pushSample(static_cast<int>(ch), data[i]);
            const float delayed = dryDelay_.popSample(static_cast<int>(ch));
            if (replace)
                data[i] = delayed;
        }
    }
}

void LiveWDFPluginProcessor::processBlockBypassed(juce::AudioBuffer<float>& buffer,
                                                   juce::MidiBuffer& midiMessages) {
    juce::ScopedNoDenormals noDenormals;
    if (buffer.getNumChannels() > getMainBusNumOutputChannels()) {
        auto main = getBusBuffer(buffer, false, 0);
        return processBlockBypassed(main, midiMessages);
    }
    juce::ignoreUnused(midiMessages);
    const int inputChannels = std::min(getMainBusNumInputChannels(), buffer.getNumChannels());
    for (int ch = inputChannels; ch < buffer.getNumChannels(); ++ch)
        buffer.clear(ch, 0, buffer.getNumSamples());
    if (inputChannels > 0)
        processDryDelay(juce::dsp::AudioBlock<float>(buffer).getSubsetChannelBlock(0, inputChannels),
                        true, processingLatencySamples_.load(std::memory_order_relaxed));
    if (buffer.getNumChannels() > 0)
        outputEffects_.process(juce::dsp::AudioBlock<float>(buffer), {}, waitsForTails());
}

OutputEffects::Settings LiveWDFPluginProcessor::outputEffectSettings() const noexcept {
    const auto load = [](const std::atomic<float>* parameter) { return parameter->load(std::memory_order_relaxed); };
    // An echo device's level is its slot's Mix; its knobs span the echo's old controls in their steps, so sessions
    // from before the echo moved into the Delay slot play the same: ms, half percents and hundredths of a hertz.
    const bool echo = echoDevice() && slotBypass_ != nullptr && load(slotBypass_) < 0.5f;
    const bool tape = dsp_.load(std::memory_order_relaxed) == Dsp::tapeEcho;
    // Sessions saved before a knob existed have no pot for it and play its default.
    const auto steps = [&](size_t i, float count, float fallback = 0.0f) {
        return !echo ? 0.0f : dspKnobs_[i] != nullptr ? std::round(load(dspKnobs_[i]) * count) : fallback;
    };
    return {load(cabinetEnabled_) > 0.5f, echo ? load(mix_) * 0.01f : 0.0f, load(reverbLevel_) * 0.01f,
            steps(0, OutputEffects::maxEchoDelayMs), steps(1, 190.0f) * 0.5f * 0.01f, load(reverbPreDelay_),
            steps(2, 1.0f) > 0.5f, 0.1f + 0.01f * steps(3, 490.0f), steps(4, 200.0f) * 0.5f * 0.01f,
            tape, steps(5, 100.0f, tape ? 50.0f : 100.0f) * 0.01f,
            steps(6, 1.0f) > 0.5f, steps(7, 1.0f) > 0.5f};
}

void LiveWDFPluginProcessor::processOutputEffects(juce::AudioBuffer<float>& buffer) noexcept {
    if (!pipelineChunk_)
        finishOutput(buffer, cabAt_);
}

void LiveWDFPluginProcessor::playDsp(juce::AudioBuffer<float>& buffer) noexcept {
    const auto lock = tryLockEngine();
    if (!lock.owns_lock())
        return lockMissed();
    if (echoDevice())
        return outputEffects_.process(juce::dsp::AudioBlock<float>(buffer), outputEffectSettings(), waitsForTails(), OutputEffects::echoPart);
    const auto knob = [&](size_t i) { return dspKnobs_[i]->load(std::memory_order_relaxed); };
    if (dsp_.load(std::memory_order_relaxed) == Dsp::gate)
        return noiseGate_.process(juce::dsp::AudioBlock<float>(buffer), knob(0), knob(1), knob(2) > 0.5f);
    leslie_.process(juce::dsp::AudioBlock<float>(buffer), knob(0) > 0.5f, knob(1), knob(2));
}

namespace {
template <typename Model>
void playLayers(Model& left, Model& right, const std::vector<std::pair<int, const std::atomic<float>*>>& knobs,
                juce::AudioBuffer<float>& buffer, bool wantStereo) noexcept {
    const int numSamples = buffer.getNumSamples();
    for (const auto& [knob, position] : knobs) {
        left.setKnob(knob, position->load(std::memory_order_relaxed));
        right.setKnob(knob, position->load(std::memory_order_relaxed));
    }
    left.process(buffer.getWritePointer(0), numSamples);
    if (buffer.getNumChannels() > 1) {
        if (wantStereo)
            right.process(buffer.getWritePointer(1), numSamples);
        else
            buffer.copyFrom(1, 0, buffer, 0, 0, numSamples);
    }
}
} // namespace

void LiveWDFPluginProcessor::playPowerProfile(juce::AudioBuffer<float>& buffer, bool wantStereo) noexcept {
    playLayers(*lightLeft_, *lightRight_, lightKnobs_, buffer, wantStereo);
    followRail(buffer.getReadPointer(0), buffer.getNumSamples());
}

// The whole amp's sag as fitted on its output: 1 ms mean square, an attack/release follower, then a smoothing pole.
void LiveWDFPluginProcessor::followRail(const float* out, int numSamples) noexcept {
    if (railFollow_.empty())
        return;
    for (auto& rail : railFollow_)
        rail.from = rail.volts;
    const int window = std::max(1, static_cast<int>(std::lround(sampleRate_ * 1e-3)));
    const double step = window / sampleRate_;
    for (int i = 0; i < numSamples; ++i) {
        railSum_ += static_cast<double>(out[i]) * out[i];
        if (++railCount_ < window)
            continue;
        const double power = railSum_ / window;
        for (auto& rail : railFollow_) {
            rail.follower = power + std::exp(-step / (power > rail.follower ? rail.attack : rail.release)) * (rail.follower - power);
            rail.power += (1. - std::exp(-step / rail.smoothing)) * (rail.follower - rail.power);
            rail.volts = rail.rest - rail.voltsPerPower * rail.power;
        }
        railSum_ = 0.;
        railCount_ = 0;
    }
}

// The amp's Loop Send is its preamp at the cut. A cable into Power Amp In, else Loop Return, replaces what reaches the
// power section; a device before the amp hands it volts that arrive as a loop device's would.
void LiveWDFPluginProcessor::loopJacks(juce::AudioBuffer<float>& buffer, bool send) noexcept {
    auto& at = send ? blockAt_ : slots_[chain::ampSlot]->blockAt_;
    const int samples = buffer.getNumSamples();
    const auto tap = slots_[chain::ampSlot]->feeds_.load(std::memory_order_relaxed) & 255u;
    if (at + samples <= static_cast<int>(taps_.front().size())) {
        if (send) {
            std::copy_n(buffer.getReadPointer(0), samples, taps_[2 + chain::circuitSlots.size() + chain::ampSlot].data() + at);
        } else if (tap > 0) {
            const bool device = tap >= 3 && !slot(static_cast<int>(tap - 3) % chain::cabUnit).afterAmp_;
            const auto gain = static_cast<float>(device ? wdf::LiveWDFDocument::kChainVoltsPerFullScale / pedalVoltsPerFullScale : 1.);
            for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                juce::FloatVectorOperations::copyWithMultiply(buffer.getWritePointer(ch), taps_[tap - 1].data() + at, gain, samples);
        }
    }
    at += samples;
}

// The amp after its loop: the power section, then the master when nothing after the amp carries it.
void LiveWDFPluginProcessor::finishSplitAmp(juce::AudioBuffer<float>& buffer) noexcept {
    loopJacks(buffer, false);
    const std::unique_lock tailLock(tailMutex_, std::try_to_lock);
    if (!tailLock.owns_lock()) {
        lockMissed();
        return buffer.clear();
    }
    if (loopSplit_) {
        // The profile plays the loop's return beside the exact power section and takes over while it runs late.
        const int numSamples = buffer.getNumSamples();
        const bool covered = profileLoaded_ && numSamples <= profileFallback_.getNumSamples();
        float* light = covered ? profileFallback_.getWritePointer(0) : nullptr;
        if (covered) {
            std::copy_n(buffer.getReadPointer(0), numSamples, light);
            for (const auto& [knob, position] : lightKnobs_)
                liteAdapt_->setKnob(knob, position->load(std::memory_order_relaxed));
            liteAdapt_->process(light, numSamples);
            const bool live = !isNonRealtime() && timedFallback_;
            const auto elapsed = std::chrono::steady_clock::now().time_since_epoch()
                - std::chrono::steady_clock::duration(blockStartNs_.load(std::memory_order_relaxed));
            // The tail's first chunk waits for every stage before it, so pacing it against the block would read the
            // pipeline filling as a miss; what the profile can save is the exact power section's rest of the block.
            const int done = tailChunkEnd - numSamples;
            const auto rest = std::chrono::nanoseconds(done > 0 ? tailBusyNs_ * (hostBlock_ - done) / done : 0);
            if (live && hostBlock_ > 0 && std::chrono::duration<double>(elapsed + rest).count()
                    > kFallbackBudget * hostBlock_ / sampleRate_)
                splitSettle_ = hostBlock_ - tailChunkEnd + numSamples;
        }
        const bool lightOnly = covered && splitSettle_ > 0 && splitLightMix_ >= 1.f;
        if (!lightOnly)
            slots_[chain::ampSlot]->processBlock(buffer, slotMidi_);
        for (int i = 0; covered && (splitSettle_ > 0 || splitLightMix_ > 0.f) && i < numSamples; ++i) {
            // One chunk of fade: a late tail has no block left to fade over.
            splitLightMix_ = std::clamp(splitLightMix_ + (splitSettle_ > 0 ? 1.f : -1.f) / PIPELINE_CHUNK, 0.f, 1.f);
            const float angle = splitLightMix_ * juce::MathConstants<float>::halfPi;
            const float exact = lightOnly ? 0.f : buffer.getSample(0, i);
            for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                buffer.setSample(ch, i, std::cos(angle) * exact + std::sin(angle) * light[i]);
        }
        if (covered && splitSettle_ > 0)
            splitSettle_ = std::max(0, splitSettle_ - numSamples);
    }
    if (powerAmpProfileActive_)
        playPowerProfile(buffer, *apvts_.getRawParameterValue("stereo") > 0.5f && buffer.getNumChannels() > 1);
    applyAmpMakeUp(buffer);
    if (gainAt_ < 0)
        buffer.applyGain(juce::Decibels::decibelsToGain(apvts_.getRawParameterValue("output_master")->load(std::memory_order_relaxed)));
    for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
        for (auto* sample = buffer.getWritePointer(ch); sample != buffer.getWritePointer(ch) + buffer.getNumSamples(); ++sample)
            if (!std::isfinite(*sample))
                *sample = 0.0f;
}

void LiveWDFPluginProcessor::applyAmpMakeUp(juce::AudioBuffer<float>& buffer) noexcept {
    if (!chain::rig || host_)
        return;
    const float from = std::exchange(ampMakeUpGain_, juce::Decibels::decibelsToGain(ampMakeUp_->load(std::memory_order_relaxed)));
    buffer.applyGainRamp(0, buffer.getNumSamples(), from, ampMakeUpGain_);
}

// Each circuit's busy time in this block; on one core the amp is what the circuits around it leave.
void LiveWDFPluginProcessor::publishLoads(long long callbackNs) noexcept {
    const double blockNs = hostBlock_ * 1.0e9 / sampleRate_;
    const auto decay = static_cast<float>(1.0 - hostBlock_ / (2.0 * sampleRate_));
    const auto perUs = static_cast<float>(Calibration::factor() / blockMicros());
    if (measuredPlan())
        outputLoad_.add(static_cast<float>(outputBlockNs_ / blockNs), {0, static_cast<float>(kOutputReserve * 1e6 / blockMicros())});
    long long circuitsNs = 0;
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (i != chain::ampSlot && slots_[static_cast<size_t>(i)])
            circuitsNs += slots_[static_cast<size_t>(i)]->busyNs_;
    if (!pipelinedBlock_)
        busyNs_ = std::max(0LL, callbackNs - circuitsNs);
    busyNs_ += tailBusyNs_;
    if (wdf::blockBound() && !isNonRealtime())
        litePlan_.played(static_cast<float>((pipelinedBlock_ ? circuitsNs + busyNs_ + outputBlockNs_ : callbackNs) / blockNs), pipelinedBlock_,
                         static_cast<float>(hostBlock_ / sampleRate_));
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i) {
        if (i != chain::ampSlot && !slots_[static_cast<size_t>(i)])
            continue;
        auto& circuit = slot(i);
        const auto level = static_cast<float>(circuit.busyNs_ / blockNs);
        circuit.liveLoad_.store(level, std::memory_order_relaxed);
        circuit.recentPeak_.store(std::max(level, circuit.recentPeak_.load(std::memory_order_relaxed) * decay), std::memory_order_relaxed);
        if (level > circuit.livePeak_.load(std::memory_order_relaxed))
            circuit.livePeak_.store(level, std::memory_order_relaxed);
        // On one thread the amp's share also holds the output effects, which keep a figure of their own.
        if (measuredPlan() && (i == chain::ampSlot || slotPlaying(i)))
            circuit.measuredLoad_.add(i == chain::ampSlot && !pipelinedBlock_ ? level - static_cast<float>(outputBlockNs_ / blockNs) : level,
                                      circuit.tableLoad(perUs));
        const int powerUs = i == chain::ampSlot && !powerAmpProfileActive_ ? powerUs_.load(std::memory_order_relaxed) : 0;
        circuit.liveBudget_.store(static_cast<float>((circuit.costUs_.load(std::memory_order_relaxed) + powerUs) * Calibration::factor() / blockMicros()),
                                  std::memory_order_relaxed);
        circuit.busyNs_ = 0;
    }
    tailBusyNs_ = 0;
    pipelinedBlock_ = false;
}

// The amp's second engine plays on a worker of its own, so it gets a ring after the chain's; the rings it adds.
int LiveWDFPluginProcessor::publishRightWorker(int ring) noexcept {
    if (rightBusyNs_.load(std::memory_order_relaxed) == 0)
        return 0;
    cpu_.publish(ring, static_cast<double>(rightBusyNs_.exchange(0, std::memory_order_relaxed)), hostBlock_ * 1.0e9 / sampleRate_, 1u << chain::ampSlot);
    cpu_.thread[static_cast<size_t>(ring)].budget.store(0.f, std::memory_order_relaxed);
    return 1;
}

// The incoming side plays the full input and fades in after a warm-up; the outgoing side's input fades out so its
// echo and reverb keep ringing, and once its circuits are quiet only its effects run, on silence, for their tail.
void LiveWDFPluginProcessor::playSwap(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) noexcept {
    const auto swap = swap_.load(std::memory_order_acquire);
    from_->sidechain_ = sidechain_;
    if (swap == Swap::committing)
        return from_->processBlock(buffer, midi);
    standIn_->sidechain_ = sidechain_;
    swapStartNs = wdf::blockBound() ? std::chrono::steady_clock::now().time_since_epoch().count() : 0;
    const bool toStandIn = swap == Swap::toStandIn;
    auto& incoming = toStandIn ? *standIn_ : *this;
    auto& outgoing = toStandIn ? *from_ : *standIn_;
    const int channels = buffer.getNumChannels(), samples = buffer.getNumSamples();
    swapBuffer_.setSize(channels, samples, false, false, true);
    for (int ch = 0; ch < channels; ++ch)
        swapBuffer_.copyFrom(ch, 0, buffer, ch, 0, samples);
    // Two different rigs fade at equal power; the hand back is the same rig on both sides, so equal gain.
    const int warm = static_cast<int>(sampleRate_ * (toStandIn ? .015 : .25)), fade = static_cast<int>(sampleRate_ * .03);
    const auto progress = [&](int sample) { return juce::jlimit(0.f, 1.f, static_cast<float>(swapSamples_ + sample - warm) / static_cast<float>(fade)); };
    const auto gain = [&](float x) { return toStandIn ? std::sin(x * juce::MathConstants<float>::halfPi) : x; };
    if (swapSamples_ < warm + 2 * fade) {
        for (int ch = 0; ch < channels; ++ch)
            for (int i = 0; i < samples; ++i)
                buffer.getWritePointer(ch)[i] *= gain(1.f - progress(i));
        outgoing.processBlock(buffer, midi);
    } else {
        buffer.clear();
        outgoing.ringOut(buffer);
        // A newer switch is waiting, so the tail fades out instead of ringing to its end.
        if (hurry_.load(std::memory_order_relaxed)) {
            const float from = tailGain_;
            tailGain_ = std::max(0.f, from - static_cast<float>(samples) / static_cast<float>(fade));
            buffer.applyGainRamp(0, samples, from, tailGain_);
        }
    }
    incoming.processBlock(swapBuffer_, midi);
    for (int ch = 0; ch < channels; ++ch)
        for (int i = 0; i < samples; ++i)
            buffer.getWritePointer(ch)[i] += swapBuffer_.getSample(ch, i) * gain(progress(i));
    swapSamples_ += samples;
    swapStartNs = 0;
    if (tailGain_ <= 0.f || swapSamples_ >= warm + 2 * fade + static_cast<int>(sampleRate_ * std::min(8., outgoing.getTailLengthSeconds()))) {
        if (toStandIn)
            from_ = standIn_;
        swap_.store(toStandIn ? Swap::committing : Swap::idle, std::memory_order_release);
    }
}

void LiveWDFPluginProcessor::ringOut(juce::AudioBuffer<float>& buffer) noexcept {
    for (int i = 0; i < chain::unitCount; ++i) {
        if (const int unit = order_[static_cast<size_t>(i)]; unit >= chain::cabUnit)
            outputEffects_.process(juce::dsp::AudioBlock<float>(buffer), outputEffectSettings(), waitsForTails(),
                                   1 << (unit - chain::cabUnit));
        else if (slot(unit).echoDevice())
            slot(unit).playDsp(buffer);
        if (i == gainAt_)
            buffer.applyGain(postGain_);
    }
}

void LiveWDFPluginProcessor::finishOutput(juce::AudioBuffer<float>& buffer, int from) noexcept {
    const auto begin = std::chrono::steady_clock::now();
    playUnits(buffer, from, chain::unitCount);
    if (!chain::rig)
        outputScopeBuffer_.pushBlock(buffer.getReadPointer(0), static_cast<size_t>(buffer.getNumSamples()));
    const auto spent = std::chrono::steady_clock::now() - begin;
    const int samples = buffer.getNumSamples();
    const double cost = outputSampleCost_.load(std::memory_order_relaxed);
    outputSampleCost_.store(cost + (std::chrono::duration<double>(spent).count() / samples - cost) * std::min(1., samples / 4096.), std::memory_order_relaxed);
    outputBlockNs_ += spent.count();
    chainDoneNs_ = (begin.time_since_epoch() - std::chrono::steady_clock::duration(blockStartNs_.load(std::memory_order_relaxed))).count();
}

// Seconds after the block's start that its circuits may take: the fallback's share, less when the output effects
// after them would not fit behind it with a reserve for their slow blocks.
double LiveWDFPluginProcessor::cutoffShare(int blockSamples) const noexcept {
    const double block = blockSamples / sampleRate_, share = deadlineShare(kFallbackBudget) > 0. ? deadlineShare(kFallbackBudget) : kFallbackBudget;
    const auto* top = host_ ? host_ : this;
    return chunkedOutput() ? share * block
        : std::min(share * block, block - top->outputSampleCost_.load(std::memory_order_relaxed) * blockSamples - std::min(kOutputReserve, .25 * block));
}

// A unit's own cutoff under the bound: besides the output effects, what the audio thread still plays after it comes off
// the block's end too: its own Lite stand-in for the whole block and each later unit, at its stand-in's cost when it has a Lite.
double LiveWDFPluginProcessor::unitCutoffShare(int blockSamples, bool liteStandIn) noexcept {
    auto* top = host_ ? host_ : this;
    if (!wdf::blockBound() || chunkedOutput() || swapStartNs != 0)
        return cutoffShare(blockSamples);
    const double block = blockSamples / sampleRate_, us = 1e-6 * Calibration::factor();
    unsigned helpers = 0;
    for (int ring = 1; ring < top->cpu_.active.load(std::memory_order_relaxed); ++ring)
        helpers |= top->cpu_.thread[static_cast<size_t>(ring)].units.load(std::memory_order_relaxed);
    const auto cost = [&](LiveWDFPluginProcessor& unit) {
        const double measured = unit.liveLoad_.load(std::memory_order_relaxed) * block, lite = unit.liteUs_.load(std::memory_order_relaxed) * us;
        const double table = unit.costLite_.load(std::memory_order_relaxed) ? lite : unit.costUs() * us;
        return table > 0. ? std::min(measured, table) : measured;
    };
    // On a helper this unit runs a chunk ahead of the stages after it, so only their last chunk is left at its end.
    const double overlap = helpers >> slotIndex_ & 1u ? static_cast<double>(PIPELINE_CHUNK) / blockSamples : 1.;
    // In stereo each channel plays its own Lite after the cutoff.
    const double lanes = *apvts_.getRawParameterValue("stereo") > 0.5f ? 2. : 1.;
    double after = liteStandIn ? std::max(lanes * liteUs_.load(std::memory_order_relaxed) * us, liteReserve_) : 0.;
    for (bool later = false; const int unit : top->order_) {
        if (later && unit < chain::cabUnit && !(helpers >> unit & 1u) && (unit == chain::ampSlot || top->slotPlaying(unit)))
            after += cost(top->slot(unit)) * overlap;
        later |= unit == slotIndex_;
    }
    // With the loop at the preamp the power section plays after the loop's units, though it comes before them in order_.
    const auto at = [&](int unit) { return std::ranges::find(top->order_, unit) - top->order_.begin(); };
    if ((top->loopSplit_ || (top->loopAtPreamp_ && top->loopHas(top->order_, true))) && at(slotIndex_) > at(chain::ampSlot))
        after += cost(top->slot(chain::ampSlot)) * overlap;
    // A chain that cannot be budgeted leaves its pedals uncut; a unit with a Lite stand-in takes it from the block start.
    const double share = std::min(cutoffShare(blockSamples), block - top->outputSampleCost_.load(std::memory_order_relaxed) * blockSamples
                                                             - std::min(kOutputReserve, .25 * block) - after);
    return share > 0. || liteStandIn ? share : 0.;
}

// Every playing circuit runs on its own worker one chunk behind the circuit before it; this thread plays the last
// one and the output effects. The audio thread takes over a job no helper has claimed in time, and a claimed one only
// past the block's cutoff.
bool LiveWDFPluginProcessor::playChainPipelined(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi,
                                                float inputGain) noexcept {
    if (isNonRealtime())
        return false;
    // Stages are the order places of the playing circuits. A loop that sits at the cut gets stages of its own between
    // the amp's head and its tail; one after the amp's output too, and the amp's stage plays any other loop.
    const bool split = (loopSplit_ || (powerAmpProfileActive_ && ampSection_ != AmpSection::powerAmp))
        && (loopHas(order_, true) || (loopSplit_ && preampLight_)) && !dynamicsCircuit_.load()
        && *apvts_.getRawParameterValue("mix") >= 99.9f;
    loopStaged_ = !split && !weldedLoop() && !loopSplit_ && !(loopAtPreamp_ && loopHas(order_, true));
    const bool loopStages = split || loopStaged_;
    constexpr int tailPlace = chain::unitCount;
    std::array<int, chain::circuitSlots.size() + 1> stages{};
    int count = 0, playing = 0;
    for (int i = 0; i < chain::unitCount; ++i) {
        const int unit = order_[static_cast<size_t>(i)];
        if (unit < chain::cabUnit && (loopStages || !(i > ampAt_ && i < cabAt_)))
            if (const bool on = slotPlaying(unit); on || unit == chain::ampSlot) {
                stages[static_cast<size_t>(count++)] = i;
                playing += on;
            }
        if (split && i + 1 == cabAt_)
            stages[static_cast<size_t>(count++)] = tailPlace;
    }
    if (playing < 2)
        return false;
    const auto unitAt = [&](int k) {
        const int at = stages[static_cast<size_t>(k)];
        return at == tailPlace ? chain::ampSlot : order_[static_cast<size_t>(at)];
    };
    const int powerUs = powerAmpProfileActive_ ? 0 : powerUs_.load(std::memory_order_relaxed);
    const auto stageCost = [&](int k) {
        if (stages[static_cast<size_t>(k)] == tailPlace)
            return (loopSplit_ ? slots_[chain::ampSlot]->costUs_.load(std::memory_order_relaxed) : 0) + powerUs;
        int us = slot(unitAt(k)).costUs() + (!split && unitAt(k) == chain::ampSlot ? powerUs : 0);
        for (int i = ampAt_ + 1; !loopStages && unitAt(k) == chain::ampSlot && i < cabAt_; ++i)
            if (const int unit = order_[static_cast<size_t>(i)]; unit < chain::cabUnit && slotPlaying(unit))
                us += slot(unit).costUs();
        return us;
    };
    // The places after stage k up to the next stage: without a split the amp's loop is already inside it.
    const auto after = [&](int k) {
        const int at = stages[static_cast<size_t>(k)];
        return at == tailPlace || (at == ampAt_ && !loopStages) ? cabAt_ : at + 1;
    };
    // A DSP device has no Lite to switch to, so it counts as one.
    const auto liteUnit = [&](int unit) {
        return slot(unit).costLite_.load(std::memory_order_relaxed) || slot(unit).dsp_.load(std::memory_order_relaxed) != Dsp::none;
    };
    std::array<bool, chain::circuitSlots.size() + 1> starts{};
    int groups = 0, lastStart = 0;
    if (measuredPlan()) {
        // Each stage's measured high share of the block, its table figure until it has played in this mode.
        const auto perUs = static_cast<float>(Calibration::factor() / blockMicros());
        bool fresh = false;
        const auto measured = [&](int unit) {
            const auto& circuit = slot(unit);
            const auto table = circuit.tableLoad(perUs);
            fresh = fresh || table.first != circuit.measuredLoad_.key;
            return table.first == circuit.measuredLoad_.key ? circuit.measuredLoad_.high : table.second;
        };
        int ampUs = 0;
        for (int k = 0; k < count; ++k)
            ampUs += unitAt(k) == chain::ampSlot ? stageCost(k) : 0;
        std::array<float, chain::circuitSlots.size() + 1> high{};
        float total = outputLoad_.high;
        unsigned places = 0;
        for (int k = 0; k < count; ++k) {
            const int unit = unitAt(k);
            // A split amp's measured time covers its head and tail, shared out as the table shares it.
            auto& stage = high[static_cast<size_t>(k)];
            stage = unit != chain::ampSlot ? measured(unit) : measured(unit) * static_cast<float>(stageCost(k)) / static_cast<float>(std::max(1, ampUs));
            for (int i = ampAt_ + 1; !loopStages && stages[static_cast<size_t>(k)] == ampAt_ && i < cabAt_; ++i)
                if (const int loopUnit = order_[static_cast<size_t>(i)]; loopUnit < chain::cabUnit && slotPlaying(loopUnit))
                    stage += measured(loopUnit);
            total += stage;
            places |= 1u << stages[static_cast<size_t>(k)];
        }
        // As few threads as keep each under kSingleShare of the block, packed from the back with the output effects on
        // this thread; with more circuits than free cores, the smallest share that fits them. A plan stays while none
        // of its threads is above kHelperShare; one with fewer threads replaces it unless it grew during play, so it
        // cannot flap. It changes at a block boundary, at most every kPlanBlocks blocks, and at once when the stages
        // change or one starts over from the table.
        constexpr float kSingleShare = .5f, kHelperShare = .65f;
        constexpr int kPlanBlocks = 200;
        const bool restart = places != planPlaces_ || fresh;
        if (restart || ++planBlocks_ >= kPlanBlocks) {
            const auto pack = [&](float share) {
                unsigned plan = 1;
                float load = outputLoad_.high;
                for (int k = count - 1; k >= 0; --k) {
                    if (k + 1 < count && load + high[static_cast<size_t>(k)] > share) {
                        plan |= 1u << (k + 1);
                        load = 0.f;
                    }
                    load += high[static_cast<size_t>(k)];
                }
                return plan;
            };
            const int threads = std::min(count, helperThreads() + 1);
            unsigned plan = pack(kSingleShare);
            if (std::popcount(plan) > threads) {
                float fits = kSingleShare, over = total;
                for (int i = 0; i < 12; ++i)
                    (std::popcount(pack((fits + over) / 2.f)) > threads ? fits : over) = (fits + over) / 2.f;
                plan = pack(over);
            }
            float busiest = 0.f, load = outputLoad_.high;
            for (int k = count - 1; k >= 0; --k) {
                load += high[static_cast<size_t>(k)];
                if (planStarts_ >> k & 1u) {
                    busiest = std::max(busiest, load);
                    load = 0.f;
                }
            }
            const bool grew = !restart && busiest > kHelperShare;
            if (restart || grew || (!planGrown_ && std::popcount(plan) < std::popcount(planStarts_))) {
                planChanges_ += !restart && plan != planStarts_;
                planGrown_ = grew || (!restart && planGrown_);
                planStarts_ = plan;
            }
            planPlaces_ = places;
            planBlocks_ = 0;
        }
        for (int k = 0; k < count; ++k)
            if (planStarts_ >> k & 1u) {
                starts[static_cast<size_t>(k)] = true;
                lastStart = k;
                ++groups;
            }
    } else {
        // A helper's wake-up and hand-overs cost more than an all-Lite chain that fits its share of the block.
        double liteUs = 0.;
        bool allLite = true;
        unsigned units = 0;
        for (int unit = 0; unit < chain::cabUnit; ++unit)
            if (slotPlaying(unit)) {
                allLite = allLite && liteUnit(unit);
                liteUs += slot(unit).liteUs_.load(std::memory_order_relaxed);
                units |= 1u << unit;
            }
        if (liteReplan_.exchange(false, std::memory_order_relaxed))
            litePlan_ = {};
        if (wdf::blockBound() ? !litePlan_.helpers(allLite ? units : 0u) && allLite
                              : allLite && liteUs * Calibration::factor() < chain::liteShare * blockMicros())
            return false;
        // Neighbours share a thread until they outweigh its chunk hand-offs, a heavy stage gets its own; a cheap tail joins the stage before.
        constexpr int stageUs = 300;
        int cost = 0;
        bool kept = false, afterAlone = false;
        for (int k = 0; k < count; ++k) {
            const bool own = stages[static_cast<size_t>(k)] != tailPlace && slot(unitAt(k)).alone();
            if (k == 0 || cost >= stageUs || stageCost(k) >= stageUs || own || afterAlone) {
                starts[static_cast<size_t>(k)] = true;
                lastStart = k;
                ++groups;
                cost = 0;
                kept = own || afterAlone;
            }
            afterAlone = own;
            cost += stageCost(k);
        }
        if (groups > 1 && cost < stageUs && !kept) {
            starts[static_cast<size_t>(lastStart)] = false;
            --groups;
            while (!starts[static_cast<size_t>(lastStart)]) --lastStart;
        }
    }
    if (groups < 2)
        return false;
    const int numSamples = buffer.getNumSamples(), numChannels = buffer.getNumChannels();
    const auto channels = buffer.getArrayOfWritePointers();
    const auto run = [&](int k, int from, int to, long long* busyNs = nullptr) {
        const auto begin = std::chrono::steady_clock::now();
        juce::AudioBuffer<float> chunk(channels, numChannels, from, to - from);
        if (k == 0 && trimBeforeAmp_)
            chunk.applyGain(inputGain);
        const int at = stages[static_cast<size_t>(k)];
        playUnits(chunk, k == 0 ? 0 : after(k - 1), at == tailPlace ? cabAt_ : at);
        if (at == ampAt_ || at == tailPlace) {
            ampPart = !split ? AmpPart::whole : at == ampAt_ ? AmpPart::head : AmpPart::tail;
            tailChunkEnd = to;
            const auto ampBegin = std::chrono::steady_clock::now();
            processBlock(chunk, midi);
            (at == tailPlace ? tailBusyNs_ : busyNs_) += (std::chrono::steady_clock::now() - ampBegin).count();
            ampPart = AmpPart::whole;
        } else {
            playUnits(chunk, at, at + 1);
        }
        if (k == count - 1 && chunkedOutput())
            finishOutput(chunk, after(k));
        if (busyNs)
            *busyNs += (std::chrono::steady_clock::now() - begin).count();
    };
    // chainNext_[k] only decides which thread plays stage k's next chunk, so it is relaxed. Samples and circuit state
    // reach the next thread through chainReady_[k]'s release/acquire, and these starting values through post()'s release.
    for (int k = 0; k < count; ++k) {
        chainNext_[static_cast<size_t>(k)].store(0, std::memory_order_relaxed);
        chainReady_[static_cast<size_t>(k)].store(0, std::memory_order_relaxed);
    }
    const auto cutoff = std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(blockStartNs_.load(std::memory_order_relaxed)))
        + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(cutoffShare(numSamples)));
    const auto work = [&](int lo, int hi, long long& busyNs) {
        for (int from = 0, to; from < numSamples && lo <= hi; from = to) {
            to = std::min(numSamples, from + PIPELINE_CHUNK);
            const auto spun = std::chrono::steady_clock::now();
            while (lo > 0 && chainReady_[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < to) {
                if (chainNext_[static_cast<size_t>(lo)].load(std::memory_order_relaxed) != from)
                    return;
                cpuRelax();
            }
            waitNs_[6].fetch_add(std::max(0LL, static_cast<long long>((std::chrono::steady_clock::now() - std::max(spun, cutoff)).count())), std::memory_order_relaxed);
            if (chainStall_)
                chainStall_(lo, from, false);
            for (int k = lo; k <= hi; ++k) {
                int claim = from;
                if (!chainNext_[static_cast<size_t>(k)].compare_exchange_strong(claim, to, std::memory_order_relaxed)) {
                    hi = k - 1;
                    break;
                }
                if (chainStall_)
                    chainStall_(k, from, true);
                run(k, from, to, &busyNs);
                chainReady_[static_cast<size_t>(k)].store(to, std::memory_order_release);
            }
        }
    };
    struct Job {
        const decltype(work)* stages = nullptr;
        BlockWorker* worker = nullptr;
        int lo = 0, hi = 0, us = 0;
        long long busyNs = 0;
        void operator()() { (*stages)(lo, hi, busyNs); }
    };
    // A stage whose worker cannot run (not started, not realtime) goes to the worker of the stage before it.
    // Spinning workers must not outnumber the free cores, or they starve the stage they wait on.
    const int freeCores = helperThreads();
    // Never waiting, a rig with a Full stage plays its Lite stages before and after the helpers' on this thread, and one
    // between two helper stages rides with the Full stage before it, so a helper holding a Lite also holds a Full stage.
    // All-Lite rigs that need helpers still give them Lite stages.
    const auto audioOwned = [&](int k) {
        const int unit = unitAt(k);
        return slotPlaying(unit) && liteUnit(unit) && (unit != chain::ampSlot || loopStages || !loopHas(order_, true));
    };
    bool full = false;
    for (int k = 0; k < count; ++k)
        full = full || (slotPlaying(unitAt(k)) && !audioOwned(k));
    const bool owned = neverWait() && full;
    int lead = 0, end = lastStart;
    if (owned) {
        while (audioOwned(lead))
            ++lead;
        while (end > lead && audioOwned(end - 1))
            --end;
    }
    std::array<Job, chain::circuitSlots.size() + 1> jobs{};
    int workers = 0;
    for (int k = lead; k < end; ++k) {
        auto& worker = stages[static_cast<size_t>(k)] == tailPlace ? chainWorkers_.back() : chainWorkers_[static_cast<size_t>(unitAt(k))];
        if (starts[static_cast<size_t>(k)] && !(owned && audioOwned(k)) && slotPlaying(unitAt(k)) && workers < freeCores
            && worker.canPost()) {
            jobs[static_cast<size_t>(workers)] = {&work, &worker, workers == 0 ? lead : k, k};
            ++workers;
        } else if (workers > 0) {
            jobs[static_cast<size_t>(workers - 1)].hi = k;
        }
    }
    if (workers == 0)
        return false;
    for (int w = 0; w < workers; ++w)
        for (int k = jobs[static_cast<size_t>(w)].lo; k <= jobs[static_cast<size_t>(w)].hi; ++k)
            jobs[static_cast<size_t>(w)].us += stageCost(k);
    pipelineChunk_ = true;
    for (int k = 0; k < lead; ++k) {
        run(k, 0, numSamples);
        chainNext_[static_cast<size_t>(k)].store(numSamples, std::memory_order_relaxed);
        chainReady_[static_cast<size_t>(k)].store(numSamples, std::memory_order_relaxed);
    }
    for (int w = 0; w < workers; ++w) {
        jobs[static_cast<size_t>(w)].worker->place(chain::rank(std::span<const Job>(jobs.data(), static_cast<size_t>(workers)), static_cast<size_t>(w)));
        jobs[static_cast<size_t>(w)].worker->post(jobs[static_cast<size_t>(w)]);
    }
    const auto lateLimit = std::chrono::nanoseconds(static_cast<long long>(PIPELINE_CHUNK * 1.0e9 / sampleRate_));
    bool tookUnclaimed = false, tookLate = false;
    const int outputPiece = waitingOutputPiece();
    int outputDone = 0;
    const auto output = [&](int to) {
        juce::AudioBuffer<float> piece(channels, numChannels, outputDone, to - outputDone);
        finishOutput(piece, after(count - 1));
        outputDone = to;
    };
    int lo = jobs[static_cast<size_t>(workers - 1)].hi + 1;
    for (int from = 0, to; from < numSamples; from = to) {
        to = std::min(numSamples, from + PIPELINE_CHUNK);
        auto deadline = std::chrono::steady_clock::now() + lateLimit * (from == 0 ? lo - lead : 1);
        while (lo > 0 && chainReady_[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < to) {
            int late = workers - 1;
            while (late > 0 && jobs[static_cast<size_t>(late)].lo > lo - 1)
                --late;
            // A stage whose job and every job before it a helper has claimed is playing: it is waited for up to the cutoff.
            bool claimed = true;
            for (int w = 0; claimed && w <= late; ++w)
                claimed = jobs[static_cast<size_t>(w)].worker->claimed();
            if (std::chrono::steady_clock::now() < (claimed && waitClaimedStages() ? cutoff : deadline)) {
                // The finished samples' output effects instead of spinning, so they overlap a slow helper.
                if (outputPiece > 0 && from - outputDone >= outputPiece)
                    output(from);
                else
                    cpuRelax();
                continue;
            }
            auto& job = jobs[static_cast<size_t>(late)];
            if (waitClaimedStages() && !claimed && !job.worker->claimed()) {
                if (!job.worker->takeBack())
                    continue;
                cpu_.miss(1 + late);
                tookUnclaimed = true;
                lo = job.lo;
                deadline = std::chrono::steady_clock::now() + lateLimit;
                continue;
            }
            cpu_.miss(1 + late);
            (claimed ? tookLate : tookUnclaimed) = true;
            const int taken = chainNext_[static_cast<size_t>(lo - 1)].exchange(numSamples, std::memory_order_relaxed);
            // Acquire: the stage's thread finishes the chunk it holds and then never touches it again.
            const auto takeOver = std::chrono::steady_clock::now();
            while (chainReady_[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < taken)
                cpuRelax();
            waitNs_[5].fetch_add(std::max(0LL, static_cast<long long>((std::chrono::steady_clock::now() - std::max(takeOver, cutoff)).count())), std::memory_order_relaxed);
            --lo;
            deadline = std::chrono::steady_clock::now() + lateLimit;
        }
        for (int k = lo; k < count; ++k)
            if (const int done = chainReady_[static_cast<size_t>(k)].load(std::memory_order_relaxed); done < to) {
                run(k, done, to);
                chainReady_[static_cast<size_t>(k)].store(to, std::memory_order_relaxed);
            }
    }
    if (!chunkedOutput())
        output(numSamples);
    for (int w = 0; w < workers; ++w) {
        jobs[static_cast<size_t>(w)].worker->takeBack();
        jobs[static_cast<size_t>(w)].worker->join();
        unsigned units = 0;
        for (int k = jobs[static_cast<size_t>(w)].lo; k <= jobs[static_cast<size_t>(w)].hi; ++k)
            units |= 1u << (stages[static_cast<size_t>(k)] == tailPlace ? chain::cabUnit : unitAt(k));
        cpu_.publish(1 + w, static_cast<double>(jobs[static_cast<size_t>(w)].busyNs), numSamples * 1.0e9 / sampleRate_, units);
        const auto budget = static_cast<float>(jobs[static_cast<size_t>(w)].us * 1.0e3 * sampleRate_ / 1.0e9 / numSamples);
        cpu_.thread[static_cast<size_t>(1 + w)].budget.store(budget, std::memory_order_relaxed);
    }
    ++planThreadBlocks_[static_cast<size_t>(std::min(workers + 1, 7))];
    chainTakeovers_[0] += tookUnclaimed;
    chainTakeovers_[1] += tookLate;
    cpu_.active.store(1 + workers + publishRightWorker(1 + workers), std::memory_order_relaxed);
    pipelineChunk_ = false;
    pipelinedBlock_ = true;
    return true;
}

void LiveWDFPluginProcessor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages) {
    // Denormals for the whole callback. The WDF state is a network of
    // capacitors and tube junctions; as a note decays the state can reach
    // subnormal magnitudes, and x86 then slows down by orders of magnitude
    // inside the audio block. The offline engine never notices -- it has no
    // deadline -- which is exactly why this belongs to the plugin and not to
    // the engine. Cathodyne's processBlock opens with the same guard.
    juce::ScopedNoDenormals noDenormals;
    playedSincePrepare_.store(true, std::memory_order_relaxed);
    const RealtimeHint::Block realtimeHint{buffer.getNumSamples() * 1e9 / sampleRate_};
    // The sidechain bus only feeds cables; the chain plays the main bus.
    if (!host_ && !pipelineChunk_ && buffer.getNumChannels() > getMainBusNumOutputChannels()) {
        auto main = getBusBuffer(buffer, false, 0);
        sidechain_ = sidechainBusEnabled() ? getBusBuffer(buffer, true, 1).getReadPointer(0) : nullptr;
        processBlock(main, midiMessages);
        sidechain_ = nullptr;
        return;
    }
    // Calibration times the cores on a quiet machine, and the standalone prepares off the audio thread; then the sound fades back in.
    const bool top = !host_ && !pipelineChunk_;
    if (top)
        KeepAwake::block();
    // Outside the swap's nested calls, so the tuner hears the DI once and every path out is muted.
    const bool tuning = top && !inSwap_ && buffer.getNumChannels() > 0 && tunerOpen_.load(std::memory_order_relaxed);
    if (tuning)
        tunerInput_.pushBlock(buffer.getReadPointer(0), static_cast<size_t>(buffer.getNumSamples()));
    struct TunerMute {
        juce::AudioBuffer<float>& buffer;
        float* gain;
        bool open;
        float step;
        ~TunerMute() {
            if (!gain || (!open && *gain >= 1.f))
                return;
            const float from = *gain, samples = step * static_cast<float>(buffer.getNumSamples());
            *gain = open ? std::max(0.f, from - samples) : std::min(1.f, from + samples);
            buffer.applyGainRamp(0, buffer.getNumSamples(), from, *gain);
        }
    } tunerMute{buffer, top && !inSwap_ ? &tunerGain_ : nullptr, tuning, static_cast<float>(1. / (.01 * sampleRate_))};
    if (top && (Calibration::running() || preparing_.load(std::memory_order_acquire))) {
        buffer.clear();
        calibrationFade_ = 0.f;
        return;
    }
    if (top && !inSwap_ && swap_.load(std::memory_order_acquire) != Swap::idle) {
        inSwap_ = true;
        playSwap(buffer, midiMessages);
        inSwap_ = false;
        return;
    }
    struct FadeIn {
        juce::AudioBuffer<float>& buffer;
        float* gain;
        float step;
        ~FadeIn() {
            if (!gain || *gain >= 1.f)
                return;
            const float from = *gain;
            *gain = std::min(1.f, from + step * static_cast<float>(buffer.getNumSamples()));
            buffer.applyGainRamp(0, buffer.getNumSamples(), from, *gain);
        }
    } fadeIn{buffer, top ? &calibrationFade_ : nullptr, static_cast<float>(1. / (.02 * sampleRate_))};
    if (ampPart == AmpPart::tail && !host_)
        return finishSplitAmp(buffer);

    const int numChannels = buffer.getNumChannels();
    const int numSamples = buffer.getNumSamples();

    if (numChannels == 0 || numSamples == 0) return;
    if (host_ && dsp_.load(std::memory_order_relaxed) != Dsp::none)
        return playDsp(buffer);
    const CpuMeter::Scope cpuScope(cpu_, !host_ && !pipelineChunk_, numSamples * 1.0e9 / sampleRate_);
    struct PublishLoads {
        LiveWDFPluginProcessor* processor;
        std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
        ~PublishLoads() { if (processor) processor->publishLoads((std::chrono::steady_clock::now() - begin).count()); }
    } publishLoads{chain::rig && !host_ && !pipelineChunk_ && ampPart == AmpPart::whole ? this : nullptr};
    // Two cores replays the chain in short chunks; ramps still follow the host's block.
    if (!host_ && !pipelineChunk_) {
        if (!Calibration::notedHere() && Calibration::threads() > 0 && !isNonRealtime())
           #if JUCE_ANDROID
            Calibration::noteAudioCpu(true); // the app drives the processor itself, so no wrapper marks it standalone
           #else
            Calibration::noteAudioCpu(wrapperType == wrapperType_Standalone);
           #endif
        hostBlock_ = numSamples;
        blockStartNs_.store(swapStartNs != 0 ? swapStartNs : std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
        outputBlockNs_ = 0;
        blockAt_ = 0;
        for (auto& unit : slots_)
            if (unit) {
                unit->hostBlock_ = numSamples;
                unit->blockAt_ = 0;
            }
        if (const auto taken = static_cast<size_t>(numSamples); chain::rig && taken <= taps_.front().size()) {
            std::copy_n(buffer.getReadPointer(0), taken, taps_[0].begin());
            if (sidechain_)
                std::copy_n(sidechain_, taken, taps_[1].begin());
        }
    }
    const int hostSamples = hostBlock_ > 0 ? hostBlock_ : numSamples;

    for (int ch = getMainBusNumInputChannels(); ch < numChannels; ++ch)
        buffer.clear(ch, 0, numSamples);

    // A bounce can apply pending processing options itself. Host latency
    // notifications are sent by the control thread.
    if (isNonRealtime()) {
        outputEffects_.reclaim();
        outputEffects_.applyReverbSize(reverbSize_->load(std::memory_order_relaxed) * 0.01f, true);
        applyCabinetShape();
        applyPendingCircuitOptions();
    }

    const bool fastLive = !shouldForceAccurate() && *apvts_.getRawParameterValue("solve_quality") > 0.5f;

    // Read audio gain parameters
    const float inputTrimDb = *apvts_.getRawParameterValue("input_trim");
    const float outputMasterDb = *apvts_.getRawParameterValue("output_master");
    const float mixPercent = *apvts_.getRawParameterValue("mix");
    const bool stereoRequested = *apvts_.getRawParameterValue("stereo") > 0.5f;

    float inputGain = juce::Decibels::decibelsToGain(inputTrimDb);
    float outputGain = juce::Decibels::decibelsToGain(outputMasterDb);
    const float wetMix = mixPercent * 0.01f;
    if (!host_) {
        if (!pipelineChunk_) {
            arrangeChain();
            postGain_ = gainAt_ >= 0 ? outputGain : 1.0f;
            if (playChainPipelined(buffer, midiMessages, inputGain))
                return;
            cpu_.active.store(1 + publishRightWorker(1), std::memory_order_relaxed);
            if (trimBeforeAmp_)
                buffer.applyGain(inputGain);
            playUnits(buffer, 0, ampAt_);
        }
        if (trimBeforeAmp_)
            inputGain = 1.0f;
        if (gainAt_ >= 0)
            outputGain = 1.0f;
        if (chain::rig)
            inputGain *= juce::Decibels::decibelsToGain(apvts_.getRawParameterValue("amp_input_trim")->load(std::memory_order_relaxed));
    }
    const auto& chainRoute = host_ ? host_->apvts_ : apvts_;
    // A power amp alone is level matched to whatever feeds it, as it was when it was the only circuit.
    const bool chainInput = (!firstInChain_ && ampSection_ != AmpSection::powerAmp)
        || *chainRoute.getRawParameterValue("chain_input") > 0.5f;
    // A powered amp ends at speaker level, which is no input for a next LiveWDF; the rig's amp always ends level matched,
    // so what plays after it takes that level at pedal level and hands it back unchanged.
    const bool matchOutput = !afterAmp_ && (outputAtSpeakerLevel() || (chain::rig && !host_)
        || (lastInChain_ && *chainRoute.getRawParameterValue("match_output") > 0.5f));

    const bool wantStereo = stereoRequested && numChannels > 1;

    std::unique_lock<std::mutex> lock = tryLockEngine();
    // A rig chunk would replay the host block's MIDI; slicing it per chunk comes with the Rig Synth.
    const bool takesMidi = !pipelineChunk_ && (!lock.owns_lock() || !midiCv_.ports().empty());
    const bool playsCv = takesMidi && lock.owns_lock() && numSamples <= wdf::MidiCv::kMaxBlock;
    if (playsCv) {
        for (const auto& held : std::span(heldMidi_).first(heldMidiCount_))
            midiCv_.play(0, held.bytes.data(), held.size);
        if (std::exchange(smokeNote_, false)) {
            const std::uint8_t noteOn[] = {0x90, 60, 100};
            midiCv_.play(0, noteOn, 3);
        }
        for (const auto event : midiMessages)
            midiCv_.play(event.samplePosition, event.data, event.numBytes);
        midiCv_.finish(numSamples);
    } else if (takesMidi) {
        for (const auto event : midiMessages)
            if (event.numBytes <= 3 && heldMidiCount_ < heldMidi_.size()) {
                auto& held = heldMidi_[heldMidiCount_++];
                std::copy_n(event.data, event.numBytes, held.bytes.begin());
                held.size = event.numBytes;
            }
    }
    if (playsCv || !takesMidi)
        heldMidiCount_ = 0;
    const auto cvPorts = playsCv ? std::span(midiCv_.ports()) : std::span<const wdf::MidiCv::Port>{};
    const double presetInput = inputVoltsPerFullScale_.load(std::memory_order_relaxed);
    constexpr double chainVolts = wdf::LiveWDFDocument::kChainVoltsPerFullScale;
    const double inputScale = afterAmp_ ? afterAmpVolts_ : chainInput ? chainVolts : presetInput;
    playedInputScale_.store(inputScale, std::memory_order_relaxed);
    // Carry a dry signal through the same change of units as a wire around the circuit.
    // At the matched output a bypassed preset keeps its original audition level.
    const float dryScale = static_cast<float>(inputScale / (matchOutput ? presetInput : afterAmp_ ? afterAmpVolts_ : chainVolts));
    const int latency = processingLatencySamples_.load(std::memory_order_relaxed);
    auto* activeOversampler = lock.owns_lock() ? activePolyphaseOversampler() : nullptr;
    juce::dsp::AudioBlock<float> block(buffer);
    const bool compiledPreview = fastLive && *apvts_.getRawParameterValue("compiled_preview") > 0.5f;
    // A heavy circuit's full solver can run several times slower than real time,
    // so once it misses the deadline Preview treats the wait for its first plan like a rebuild.
    const bool previewLoading = lock.owns_lock() && leftEngine_ && compiledPreview && !isNonRealtime() &&
        outputOnlyPreviewAllowed_ && !previewPrepared_ && previewLoadOverruns_ >= 4;
    const bool circuitBypassed = *apvts_.getRawParameterValue("circuit_bypass") > 0.5f;
    const bool canProcess = !circuitBypassed && lock.owns_lock() && leftEngine_ && outNodeIndex_ >= 0
        && !(activeOversampler && numSamples > samplesPerBlock_) && !previewLoading;

    // Keep untrimmed separate channels in the history, including at Mix 100%.
    // Host bypass can then return the delayed original input immediately.
    const bool dryAvailable = canProcess && wetMix < 0.999f && dryBuffer_.getNumSamples() >= numSamples;
    // Under the bound a pedal past its cutoff plays its input for the rest of the block, so keep it as late as its output.
    // During a rig swap both rigs time against the swap's start, so their pedals play unbounded as before; a unit played
    // outside its host's block (a bench's plan wait) would time against the last block's start.
    const bool unitBound = wdf::blockBound() && host_ && slotIndex_ != chain::ampSlot && blockAt_ < hostBlock_ && !isNonRealtime()
        && host_->timedFallback_ && swapStartNs == 0
        && cutInput_.getNumSamples() >= numSamples;
    for (int ch = 0; unitBound && ch < std::min(buffer.getNumChannels(), cutInput_.getNumChannels()); ++ch)
        for (int i = 0; i < numSamples; ++i) {
            cutDelay_.pushSample(ch, buffer.getSample(ch, i));
            cutInput_.setSample(ch, i, cutDelay_.popSample(ch));
        }
    if (latency == 0)
        conditionInput(block, inputGain, !wantStereo);
    if (dryAvailable) {
        auto dry = juce::dsp::AudioBlock<float>(dryBuffer_)
            .getSubsetChannelBlock(0, block.getNumChannels()).getSubBlock(0, block.getNumSamples());
        dry.copyFrom(block);
        processDryDelay(dry, true, latency);
        if (latency != 0)
            conditionInput(dry, inputGain, !wantStereo);
    } else {
        processDryDelay(block, !canProcess, latency);
    }
    if (latency != 0)
        conditionInput(block, inputGain, !wantStereo);
    // Levels in and out of the circuit, without the DC its output may sit at.
    const double meterHighPass = 1. - 20. * juce::MathConstants<double>::pi / sampleRate_;
    const auto meanSquare = [&](std::array<double, 2>& state) {
        const float* data = buffer.getReadPointer(0);
        double sum = 0.;
        for (int i = 0; i < numSamples; ++i) {
            state[1] = data[i] - state[0] + meterHighPass * state[1];
            state[0] = data[i];
            sum += state[1] * state[1];
        }
        return sum / numSamples;
    };
    const bool meterGainReduction = canProcess && dynamicsCircuit_.load(std::memory_order_relaxed);
    const double inputPower = meterGainReduction ? meanSquare(grInputFilter_) : 0.;

    if (!chain::rig)
        inputScopeBuffer_.pushBlock(buffer.getReadPointer(0), static_cast<size_t>(numSamples));
    if (previewLoading) {
        readLivePotTargets(hostSamples);
        for (int s = 0; s < numSamples; ++s)
            advanceLivePots();
        applySettledLiveTransfer(wantStereo && rightEngine_);
        captureSettledTransferIfRequested();
    }
    if (!canProcess) {
        if (!lock.owns_lock() && !circuitBypassed)
            lockMissed();
        // A voltage-chain return may have a large dry conversion (e.g. a mic preamp).
        // During a rebuild only pass the dry contribution the player actually requested.
        const bool passThrough = circuitBypassed || (!chainInput && matchOutput) || (lock.owns_lock() && !leftEngine_);
        const float fallbackGain = passThrough ? outputGain : (1.0f - wetMix) * dryScale;
        buffer.applyGain(fallbackGain);
        playUnits(buffer, ampAt_ + 1, cabAt_);
        processOutputEffects(buffer);
        return;
    }

    const auto solveStart = std::chrono::steady_clock::now();
    const double solveTolerance = compiledPreview ? previewTolerance_.load(std::memory_order_relaxed)
        : fastLive ? wdf::Engine::kFastLiveTolerance : wdf::Engine::kDefaultTolerance;
    constexpr int maxIterations = wdf::Engine::kDefaultMaxIterations;

    const double modeTrim = compiledPreview ? outputPreviewTrim_.load(std::memory_order_relaxed)
        : fastLive ? outputFastTrim_.load(std::memory_order_relaxed) : 1.0;
    // Level match plays a circuit at its level-matched loudness and still hands the next one volts.
    const bool levelMakeup = !matchOutput && slotMakeup_ && *slotMakeup_ > 0.5f && makeupOffered();
    const float outputScale = static_cast<float>((levelMakeup ? presetInput / (engineOutputFullScaleVolts_ * modeTrim) : 1.)
        / (afterAmp_ ? afterAmpVolts_ : matchOutput ? engineOutputFullScaleVolts_ * modeTrim : chainVolts));
    const float dryMix = (1.0f - wetMix) * dryScale;

    // Stereo needs a live right engine. Mono deliberately leaves it untouched,
    // which is where the CPU saving comes from: one engine instead of two.
    // A power amp alone on its Light profile solves nothing: its input is already the signal at the cut.
    const bool profileOnly = (powerAmpProfileActive_ && ampSection_ == AmpSection::powerAmp) || dynamicsWhole_;
    const bool lightOnly = profileOnly || preampLight_;
    const bool modulationLite = lfoEngine_ && liteRequested(liteSwitch_);
    // While the Lite plays or fades, the one-core path plays both channels: one LFO drives each channel's own Lite and Full.
    const bool modulationPlays = lfoEngine_ && (modulationLite || modulationMix_ > 0.);
    // A stage 1 still finishing from an earlier block keeps the right engine, so this block plays on one core.
    const bool rightBusy = rightBusy_ && !rightWorker_.finished();
    if (!rightBusy)
        waitRight();
    // A linked stereo unit is one engine with both lanes in it: the one-engine path plays the right channel beside the left.
    const bool linked = linkOut_ >= 0 && numChannels > 1;
    // A dynamics Lite with the same input in both lanes plays one engine while the right one still follows the left,
    // and the right one takes the left's state once the lanes part.
    const bool lanesShared = wantStereo && dynamicsControl_ >= 0 && numChannels > 1 && rightFollowsLeft_
        && std::equal(buffer.getReadPointer(0), buffer.getReadPointer(0) + numSamples, buffer.getReadPointer(1));
    const bool processStereo = wantStereo && rightEngine_ != nullptr && !rightBusy && !lightOnly && !modulationPlays && !linked && !lanesShared;
    if (processStereo && std::exchange(rightFollowsLeft_, false)) {
        rightEngine_->copyStateFrom(*leftEngine_);
        svRight_ = svLeft_;
        *lightRight_->sidechain() = *lightLeft_->sidechain();
        halfBandOversamplerR_ = halfBandOversamplerL_;
    }
    // Two cores needs the worker: one engine step per hand-over, at most two in a host sample.
    const int pipeSteps = activeOversampler ? currentOversamplingFactor_ : 1;
    // Only a circuit with power tubes has a cut; anything else keeps its one-core Preview routes.
    const bool twoCores = !processStereo && !linked && !lanesShared && !rightOwnUnit_ && numChannels > 1 && compiledPreview && rightEngine_ && !rightBusy && !useHalfBand_ && pipeSteps <= 2 &&
        leftEngine_->pentodeCount() > 0 && kAmpTwoCores && !lightOnly;
    const bool secondEngine = processStereo || twoCores;
    rightIdle_ = !(processStereo || (lfoEngine_ && wantStereo));
    if (rightStale_ && rightEngine_ && !rightBusy && (!rightIdle_ || !potsMoving_)) {
        rightStale_ = false;
        rightEngine_->setLiveControls(potMoves_, varResMoves_);
    }

    // In Fast Live, finish a gesture in the callback that first receives it.
    // Measure the ramp in host frames for every oversampling setting.
    const int normalRamp = std::max(1, static_cast<int>(sampleRate_ * .015));
    const int rampSamples = fastLive && !isNonRealtime() ? std::min(hostSamples, normalRamp) : normalRamp;
    readLivePotTargets(rampSamples);
    applySettledLiveTransfer(secondEngine);
    audioTransferRevision_.store(potsMoving_ || leftEngine_->hasAdjustedLiveTransfer()
        ? adjustedAudioTransfer : leftEngine_->linearRebuilds(), std::memory_order_relaxed);
    captureSettledTransferIfRequested();
    leftEngine_->useCompiledOptical(compiledPreview);
    if (secondEngine) rightEngine_->useCompiledOptical(compiledPreview);
    if ((eqLight_ || warpCorrected_) && isNonRealtime())
        deriveEqLight(true);
    // The jack the chain feeds, and the cable audio the host set for the other jacks.
    const auto feeds = feeds_.load(std::memory_order_relaxed);
    const size_t chainJack = std::min<size_t>(feeds >> 24, kJacks - 1);
    const int inIdx = jackSources_[chainJack] >= 0 ? jackSources_[chainJack] : inSourceIndex_;
    std::array<std::pair<size_t, const float*>, kJacks> cabled{};
    size_t cabledCount = 0;
    for (size_t j = 0; j < kJacks; ++j)
        if (feed_[j] && j != chainJack && jackSources_[j] >= 0)
            cabled[cabledCount++] = {static_cast<size_t>(jackSources_[j]), feed_[j]};
    // Bipolar Preview is a function of the main input alone.
    const bool tryBipolar = (compiledPreview ? previewPrepared_ : wdf::exact::routes(fastLive) & wdf::exact::bipolar) && outputOnlyPreviewAllowed_ && !twoCores && dynamicsControl_ < 0
        && cabledCount == 0 && !linked && inIdx == inSourceIndex_;
    for (const auto& [knob, position] : lightKnobs_)
        if (dynamicsControl_ >= 0 || dynamicsWhole_) {
            lightLeft_->setKnob(knob, position->load(std::memory_order_relaxed));
            if (!rightBusy)
                lightRight_->setKnob(knob, position->load(std::memory_order_relaxed));
        }
    if (!tryBipolar) {
        leftEngine_->releaseBipolarPreview();
        if (rightEngine_ && !rightBusy) rightEngine_->releaseBipolarPreview();
    }
    leftEngine_->useLoadedJunctionPreview(compiledPreview);
    leftEngine_->useTriodePreview(compiledPreview && !isNonRealtime());
    if (secondEngine) {
        rightEngine_->useLoadedJunctionPreview(compiledPreview);
        rightEngine_->useTriodePreview(compiledPreview && !isNonRealtime());
    }
    leftEngine_->useMixedAffineReduction(fastLive);
    leftEngine_->useCircuitPlan(fastLive);
    leftEngine_->useExactRoutes(fastLive);
    leftEngine_->usePlainBjts(fastLive);
    leftEngine_->useSlowLag(fastLive);
    if (secondEngine) {
        rightEngine_->useMixedAffineReduction(fastLive);
        rightEngine_->useCircuitPlan(fastLive);
        rightEngine_->useExactRoutes(fastLive);
        rightEngine_->usePlainBjts(fastLive);
        rightEngine_->useSlowLag(fastLive);
    }

    std::copy(baseSourceValues_.begin(), baseSourceValues_.end(), svLeft_.begin());
    if (secondEngine)
        std::copy(baseSourceValues_.begin(), baseSourceValues_.end(), svRight_.begin());
    const double targetPad = compiledPreview && *apvts_.getRawParameterValue("preview_pad") > 0.5f
        ? previewPadScale_ : 1.;
    const auto retryPaddedPreview = [&] {
        leftEngine_->retryBipolarPreviewAfterAttenuation();
        if (rightEngine_ && !rightBusy) rightEngine_->retryBipolarPreviewAfterAttenuation();
    };
    if (isNonRealtime() || !compiledPreview) {
        if (targetPad < previewPadGain_.getCurrentValue())
            retryPaddedPreview();
        previewPadGain_.setCurrentAndTargetValue(targetPad);
    } else {
        previewPadGain_.setTargetValue(targetPad);
    }
    double paddedInputScale = inputScale * previewPadGain_.getCurrentValue();
    double makeup = 1. / previewPadGain_.getCurrentValue();
    bool padSettled = false;
    const auto advanceControls = [&](bool applyToEngines) {
        const bool potsDue = advanceLivePots();
        if (potsDue && applyToEngines)
            applyLiveControlsToEngines(true, false);
        padSettled = false;
        if (previewPadGain_.isSmoothing()) {
            const double gain = previewPadGain_.getNextValue();
            paddedInputScale = inputScale * gain;
            makeup = 1. / gain;
            padSettled = !previewPadGain_.isSmoothing() && targetPad < 1.;
            if (padSettled && applyToEngines)
                retryPaddedPreview();
        }
        return potsDue;
    };
    // Only amplify the signal above the circuit's quiescent output voltage.
    const auto compensate = [&](double volts, double gainMakeup) {
        return gainMakeup == 1. ? volts : previewPadOutputBias_ + (volts - previewPadOutputBias_) * gainMakeup;
    };
    const int outIdx = outNodeIndex_;
    const StepSettings stepSettings{inIdx, outIdx, tryBipolar, solveTolerance};
    const auto exact = [&](wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
        return exactStep(engine, sources, sample * scale, stepSettings);
    };
    const int color = lfoColorGroup_ < 0 ? 0 : switchGroupStates_[static_cast<size_t>(lfoColorGroup_)];
    // Lite and Full cross-fade over the fit's lead-in: the out biquad's highpass is slow, so a shorter fade steps.
    const double modulationStep = 1. / 8192.;
    const auto followFull = [&](const wdf::Engine& full) {
        for (const auto& [lfo, at] : lfoCaps_)
            lfoEngine_->setCapacitorState(lfo, full.getCapacitorState(at));
        for (const auto& [lfo, at] : lfoOpAmps_)
            lfoEngine_->opAmpPole(lfo) = full.opAmpPole(at);
    };
    const auto handBack = [&](wdf::Engine& full) {
        (&full == rightEngine_.get() ? bbdRight_ : bbd_).exchange(full, false);
        for (const auto& [lfo, at] : lfoCaps_)
            full.setCapacitorState(at, lfoEngine_->getCapacitorState(lfo));
        for (const auto& [lfo, at] : lfoOpAmps_)
            full.opAmpPole(at) = lfoEngine_->opAmpPole(lfo);
    };
    // An LFO the document draws with AC sources counts the full engine's samples, so the cut keeps its phase.
    const auto stepLfo = [&] {
        for (const auto& ac : lfoAc_)
            lfoSources_[static_cast<size_t>(ac.index)] = wdf::sourceValueAt(lfoBaseSources_[static_cast<size_t>(ac.index)], ac.ac, ac.freq,
                                                                            acSampleRate_, acSampleCounter_ - 1);
        return lfoEngine_->step(lfoSources_, maxIterations, solveTolerance)[static_cast<size_t>(lfoOut_)];
    };
    const auto playModulationLite = [&](double x, double control, bool right = false) {
        auto& bbd = right ? bbdRight_ : bbd_;
        return bbd.loaded() ? bbd.process(x, control) : (right ? modulationRight_ : modulation_).process(x, control, color) * engineOutputFullScaleVolts_;
    };
    // Set by the one-core path when stereo plays the modulation Lite: the right channel's samples, played in place.
    float* rightLite = nullptr;
    int rightAt = 0;
    const auto solve = [&](wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) -> OutputSample {
        if (!modulationPlays || &engine != leftEngine_.get())
            return exact(engine, sources, sample, scale);
        wdf::Engine* right = rightLite ? rightEngine_.get() : nullptr;
        if (modulationLite && modulationMix_ == 0.) {
            modulation_.reset();
            modulationRight_.reset();
            bbd_.exchange(engine, true);
            if (right != nullptr)
                bbdRight_.exchange(*right, true);
            followFull(engine);
        }
        // Leaving Lite, the paused full engine first runs unheard for two seconds: its stale states take that long to
        // settle at Rate max with Color on.
        const bool warming = !modulationLite && modulationMix_ >= 1. && fullWarm_ < static_cast<int>(2. * sampleRate_);
        fullWarm_ = modulationLite ? 0 : fullWarm_ + warming;
        if (!warming)
            modulationMix_ = std::clamp(modulationMix_ + (modulationLite ? modulationStep : -modulationStep), 0., 1.);
        const bool runFull = modulationMix_ < 1. || warming;
        if (runFull && std::exchange(fullPaused_, false))
            for (auto* full : {&engine, right})
                if (full != nullptr)
                    handBack(*full);
        const double control = stepLfo();
        const double lite = modulationMix_ <= 0. ? 0. : playModulationLite(sample * scale / presetInput, control);
        if (right != nullptr) {
            float& out = rightLite[rightAt++];
            const double in = out;
            double volts = modulationMix_ <= 0. ? 0. : playModulationLite(in * scale / presetInput, control, true);
            if (runFull) {
                std::ranges::copy(sources, svRight_.begin());
                const double full = exact(*right, svRight_, in, scale).volts;
                volts = full + modulationMix_ * (volts - full);
            }
            out = static_cast<float>(compensate(volts, makeup)) * outputScale;
        }
        if (!runFull) {
            fullPaused_ = true;
            return {lite, nullptr};
        }
        auto result = exact(engine, sources, sample, scale);
        result.volts += modulationMix_ * (lite - result.volts);
        return result;
    };
    OutputSample lastLeft{};
    float maxAbsOut = 0.0f;
    bool pipelined = false;

    // Any live solve hands a late span to the profile, so no mode plays a late block; exports stay exact.
    // A drive pedal or a preamp alone on Full falls back to its own Lite, played on the block's input.
    // A modulation device on Full runs its Lite alongside, so a miss hands over mid-sweep.
    const bool modulationStandIn = lfoEngine_ && !modulationLite && modulationMix_ == 0.;
    const bool standIn = preampStandIn_ || modulationStandIn;
    // A device in a rig times against the host's block, so one played outside any host block never falls back.
    const bool timed = (host_ ? host_ : this)->timedFallback_;
    // In stereo the right channel's own Lite plays its own input: the preamp Lite, then the power Lite after an amp's.
    const bool stereoCovered = !modulationStandIn && preampLeft_->loaded() && (preampStandIn_ || (standbyEngine_ && !useHalfBand_ && !activeOversampler));
    const bool fallback = !isNonRealtime() && (timed || forcedFallback_) && !powerAmpProfileActive_
        && (!host_ || hostBlock_ > 0)
        && (powerAmpTapIndex_ >= 0 || standIn) && (!processStereo || stereoCovered) && numSamples + kFallbackCheck <= profileFallback_.getNumSamples();
    shadowStarted_ = shadowStarted_ && fallback && modulationStandIn;
    // The amp plays the last few solved samples a block late, so a fade into the profile can start before a miss.
    float* fallbackTap = fallback ? profileFallback_.getWritePointer(0) + kFallbackCheck : nullptr;
    float* rightTap = fallback && processStereo ? profileFallback_.getWritePointer(3) + kFallbackCheck : nullptr;
    for (int i = 0; fallback && preampStandIn_ && i < numSamples; ++i) {
        standInDelay_.pushSample(0, buffer.getSample(0, i));
        fallbackTap[i] = standInDelay_.popSample(0);
        if (rightTap) {
            standInDelay_.pushSample(1, buffer.getSample(1, i));
            rightTap[i] = standInDelay_.popSample(1);
        }
    }
    float* fallbackFlag = fallback ? profileFallback_.getWritePointer(1) + kFallbackCheck : nullptr;
    const double tapScale = 1. / (matchOutput ? powerAmpCutVolts_[compiledPreview ? 2 : fastLive ? 1 : 0] : chainVolts);
    const double tapDcAlpha = 10. * juce::MathConstants<double>::pi / sampleRate_;
    // A pipelined chain hands the amp its host block in chunks, so the budget and a miss span the whole block.
    // A device in a rig plays chunks of the host's block too, so it shares the host's budget and cutoff.
    const bool chunked = pipelineChunk_ || host_;
    const int blockSamples = chunked ? hostBlock_ : numSamples, blockDone = pipelineChunk_ ? tailChunkEnd - numSamples : host_ ? blockAt_ : 0;
    const auto blockStart = chunked || wdf::blockBound() ? std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(
        (host_ ? host_ : this)->blockStartNs_.load(std::memory_order_relaxed))) : solveStart;
    const auto fallbackBudget = std::chrono::duration<double>(fallback && wdf::blockBound() ? unitCutoffShare(blockSamples, true) : kFallbackBudget * blockSamples / sampleRate_);
    double tapVolts = 0., tapSum = 0., shadowVolts = 0.;
    int tapSteps = 0;
    bool rejected = false;
    bool& missed = fallbackMissed_;
    missed = (missed && blockDone > 0) || (fallback && forcedFallback_ && forcedFallback_(blockDone));
    const auto watchTap = [&](const wdf::Engine& engine, const OutputSample& result) {
        if (result.nodes) {
            if (!pipelined && !standIn)
                tapVolts = (*result.nodes)[static_cast<size_t>(powerAmpTapIndex_)];
            rejected |= engine.lastStateRejected();
            missed |= engine.lastAborted();
        }
        tapSum += tapVolts;
        ++tapSteps;
    };
    float* standbyTap = fallbackTap && standbyEngine_ && !useHalfBand_ && !activeOversampler ? standbyTap_.getWritePointer(0) : nullptr;
    // With the standby preamp feeding the profile, a miss can stop both stages and solve the rest of the block later,
    // so the exact amp's state never skips a sample. Cabled and AC sources are not kept for that, so those amps hold instead.
    const bool deferMisses = standbyTap && cabledCount == 0 && acSources_.empty() && !playsCv && static_cast<size_t>(blockSamples) <= deferred_.capacity();
    // The real power stage loads the cut to its own DC, so only the swing goes to the profile.
    auto lastTap = solveStart;
    const auto recordTap = [&](int s, double gainMakeup) {
        const double volts = tapSum / std::max(tapSteps, 1);
        if (std::isnan(fallbackTapDc_))
            fallbackTapDc_ = volts;
        fallbackTapDc_ += tapDcAlpha * (volts - fallbackTapDc_);
        if (!standIn)
            fallbackTap[s] = static_cast<float>((volts - fallbackTapDc_) * gainMakeup * tapScale);
        else if (modulationStandIn)
            fallbackTap[s] = static_cast<float>(compensate(shadowVolts, gainMakeup)) * outputScale;
        fallbackFlag[s] = rejected || missed ? 1.f : 0.f;
        if (tremolo_ && lastLeft.nodes)
            tremolo_->follow(s, *lastLeft.nodes);
        tapSum = 0.;
        tapSteps = 0;
        rejected = false;
        if (forcedAbort_ && (pipelined || standIn || standbyTap) && forcedAbort_(blockDone + s + 1))
            leftEngine_->setDeadline(std::chrono::steady_clock::time_point::min());
        if (forcedFallback_) {
            missed |= forcedFallback_(blockDone + s + 1);
            return;
        }
        if (isNonRealtime())
            return;
        // On two cores the rest of a block whose exact solve would no longer fit the budget goes to the profile
        // while the power section holds its last good step. A deferred rest is solved next block, so a miss waits
        // until the next few samples would not fit. A stand-in waits too: held from its first check on, its circuit
        // would only ever time the costlier first samples of a block and never come back.
        const auto now = std::chrono::steady_clock::now();
        if (!missed)
            fallbackSampleCost_ += (std::chrono::duration<double>(now - lastTap).count() - fallbackSampleCost_) / 4096.;
        lastTap = now;
        const auto finish = now - blockStart + std::chrono::duration<double>(fallbackSampleCost_ * (deferMisses || standIn || !pipelined ? kFallbackCheck : blockSamples - blockDone - s - 1));
        if ((pipelined || standIn || standbyTap) && (s + 1) % kFallbackCheck == 0)
            missed |= finish > fallbackBudget;
    };
    // The exact amp stops solving at the fallback budget, so a slow sample hands the rest of the block to the Lite.
    const double share = (fallback && timed) || unitBound ? unitCutoffShare(blockSamples, fallback) : 0.;
    // A stereo unit runs both engines outside the cut's path, so it plays uncut as before the bound.
    const bool unitCut = unitBound && !fallback && !processStereo && share > 0.;
    const auto cutoff = ((fallback && timed) || unitCut) && deadlineShare(kFallbackBudget) > 0. ? blockStart
        + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(share))
        : std::chrono::steady_clock::time_point::max();
    int unitSteps = 0, cutStep = -1;
    const int stepsPerSample = useHalfBand_ ? 2 : activeOversampler ? currentOversamplingFactor_ : 1;
    const auto pastCutoff = [&](int sample) {
        return unitCut && cutStep < 0 && (std::chrono::steady_clock::now() > cutoff || (forcedAbort_ && forcedAbort_(blockDone + sample)));
    };
    lastCutoff_ = cutoff;
    if (!rightBusy)
        earlyCut_.store(false, std::memory_order_relaxed);
    // Time past the cutoff by where it went: the bench splits a cut block by it, and the Lite's share of it is reserved
    // before the cutoff.
    using clk = std::chrono::steady_clock;
    const auto past = [cutoff](clk::time_point from, clk::time_point to) {
        return std::max(0LL, static_cast<long long>((to - std::max(from, cutoff)).count()));
    };
    if (blockDone == 0 && ampPart != AmpPart::tail) {
        liteReserve_ = std::max((pastCutoff_.lite + pastCutoff_.standby) * 1e-9, liteReserve_ * (1. - blockSamples / (2. * sampleRate_)));
        pastCutoff_ = {};
    }
    struct PastCutoffEnd {
        LiveWDFPluginProcessor& p;
        clk::time_point cutoff, start = clk::now(), lite = clk::time_point::max();
        long long cpu = cutoffDiag() ? threadCpuNs() : 0, wake = p.rightWorker_.wakeNs() + p.standbyWorker_.wakeNs();
        ~PastCutoffEnd() {
            const auto end = clk::now();
            const auto pastNs = [&](clk::time_point from) { return std::max(0LL, static_cast<long long>((end - std::max(from, cutoff)).count())); };
            p.pastCutoff_.lite += pastNs(lite);
            p.pastCutoff_.wake += p.rightWorker_.wakeNs() + p.standbyWorker_.wakeNs() - wake;
            if (cutoffDiag())
                p.pastCutoff_.offCpu += std::clamp((end - start).count() - (threadCpuNs() - cpu), 0LL, pastNs(start));
            p.pastCutoff_.ampDone = end;
        }
    } pastCutoffEnd{*this, cutoff};
    const auto handOff = [&](size_t site, auto&& wait) {
        const auto from = clk::now();
        wait();
        const auto ns = past(from, clk::now());
        pastCutoff_.handoff += ns;
        waitNs_[site].fetch_add(ns, std::memory_order_relaxed);
    };

    juce::dsp::AudioBlock<float> processed = block;
    if (!useHalfBand_ && activeOversampler)
        processed = activeOversampler->processSamplesUp(block);
    float* leftData = processed.getChannelPointer(0);
    float* rightData = (numChannels > 1) ? processed.getChannelPointer(1) : nullptr;
    bool moved = false;
    const bool targetMoved = potsMoving_;
    const auto follow = [&](const auto& targets, auto& values) {
        for (size_t k = 0; k < targets.size(); ++k) {
            const double position = potControls_[static_cast<size_t>(targets[k].first)].position.getCurrentValue();
            moved |= values[k].second != position;
            values[k].second = position;
        }
    };
    // A standby still finishing an earlier step keeps its engine, knobs and buffers; this block the preamp Lite stands in.
    const bool standbyBusy = standbyBusy_ && !standbyWorker_.finished();
    if (!standbyBusy)
        waitStandby();
    standbyBusyBlocks_ += standbyBusy && standbyTap;
    if (standbyTap) {
        std::copy_n(leftData, numSamples, standbyTap);
        if (preampLeft_->loaded())
            std::copy_n(leftData, numSamples, standbyTap_.getWritePointer(1));
        if (rightTap && !standIn)
            std::copy_n(rightData, numSamples, rightTap);
        if (!standbyBusy)
            std::copy_n(leftData, numSamples, standbyTap_.getWritePointer(2));
        // The standby follows the knobs once a block; it only plays while the exact amp is late.
        if (!standbyBusy) {
            follow(standbyPots_, standbyPotValues_);
            follow(standbyVarRes_, standbyVarResValues_);
        }
    }
    // A rail stepping once a block would click through the plate loads, so it ramps to the newest estimate over the block.
    const auto railsAt = [this](std::vector<double>& sources, double at) {
        for (const auto& rail : railFollow_)
            sources[rail.source] = rail.from + (rail.volts - rail.from) * at;
    };
    const double standbyScale = makeup * (1. / (matchOutput ? powerAmpCutVolts_[compiledPreview ? 2 : fastLive ? 1 : 0] : chainVolts))
        * standbyTapGain_;
    const double standbyInScale = paddedInputScale;
    int standbyDone = numSamples;
    const bool liteOnly = standbyLiteOnly() && preampLeft_->loaded();
    float* standbyLanes[] = {standbyTap_.getWritePointer(1), rightTap};
    juce::AudioBuffer<float> standbyLite(standbyLanes, rightTap && !standIn ? 2 : 1, numSamples);
    // The preamp Lite plays every block ahead of the standby, so it is in step when the standby runs out of time.
    if (standbyTap && preampLeft_->loaded()) {
        standbyLite.applyGain(static_cast<float>(inputScale / presetInput));
        playLayers(*preampLeft_, *preampRight_, preampKnobs_, standbyLite, standbyLite.getNumChannels() > 1);
        standbyLite.applyGain(static_cast<float>(standbyScale * powerAmpCutVolts_[0] / standbyTapGain_));
    }
    const bool standbyRuns = standbyTap && !liteOnly && !standbyBusy;
    if (standbyRuns) {
        standbyJob_.scale = standbyScale;
        standbyJob_.inScale = standbyInScale;
        standbyJob_.tolerance = solveTolerance;
        standbyJob_.samples = numSamples;
        standbyJob_.moved = moved;
        for (size_t r = 0; r < railFollow_.size(); ++r)
            standbyJob_.rails[r] = {railFollow_[r].from, railFollow_[r].volts};
        standbyJob_.done.store(0, std::memory_order_relaxed);
    }
    if (standbyTap && !standbyBusy)
        standbyEngine_->setDeadline(forcedAbort_ && forcedAbort_(blockDone) ? std::chrono::steady_clock::time_point::min() : cutoff);
    const bool standbyPosted = standbyRuns && standbyWorker_.post(standbyJob_);
    pastCutoff_.handoffs += standbyPosted;
    const int oversampling = !useHalfBand_ && activeOversampler ? currentOversamplingFactor_ : 1;

    // The send jack's voltage in the input's units, as the next device takes a signal.
    const auto sendOut = [&](const OutputSample& result, size_t host, double scale) {
        if (!send_ || sendNode_ < 0 || !result.nodes)
            return;
        const double volts = (*result.nodes)[static_cast<size_t>(sendNode_)];
        sendDc_ = std::isnan(sendDc_) ? volts : sendDc_ + (volts - sendDc_) * tapDcAlpha;
        send_[host] = static_cast<float>((volts - sendDc_) / scale);
    };
    // A linked unit's right output comes from the left lane's solve, and holds where that solve does.
    double linkedRight = 0.;
    const auto rightOut = [&](const OutputSample& result, double gainMakeup) {
        linkedRight = result.nodes ? (*result.nodes)[static_cast<size_t>(linkOut_)] : linkedRight;
        return compensate(linkedRight, gainMakeup);
    };
    // One channel over host samples [from, to). `controls` runs before each host sample.
    const auto runChannel = [&](wdf::Engine& engine, std::vector<double>& sources, wdf::HalfBandOversampler& halfBand,
                                float* data, int from, int to, long long& acSample, OutputSample* last, auto&& controls,
                                auto&& solveStep) {
        float peak = 0.0f;
        double scale = paddedInputScale, gainMakeup = makeup;
        const auto setAcSources = [&] {
            for (const auto& ac : acSources_) {
                if (ac.index < 0 || ac.index >= static_cast<int>(sources.size()))
                    continue;
                sources[static_cast<size_t>(ac.index)] = wdf::sourceValueAt(
                    baseSourceValues_[static_cast<size_t>(ac.index)], ac.ac, ac.freq, acSampleRate_, acSample);
            }
            ++acSample;
        };
        if (useHalfBand_) {
            for (int s = from; s < to; ++s) {
                controls(s, scale, gainMakeup);
                size_t step = 0;
                double right = 0.;
                const double out = halfBand.process(static_cast<double>(data[s]), [&](double osIn) -> double {
                    std::copy(baseSourceValues_.begin(), baseSourceValues_.end(), sources.begin());
                    if (!acSources_.empty())
                        setAcSources();
                    for (size_t j = 0; j < cabledCount; ++j)
                        sources[cabled[j].first] = cabled[j].second[s] * scale;
                    for (const auto& port : cvPorts)
                        sources[port.source] = port.buffer[static_cast<size_t>(s)];
                    if (powerAmpProfileActive_)
                        railsAt(sources, (s + 1.) / numSamples);
                    if (linked && last)
                        sources[static_cast<size_t>(linkIn_)] = halfBandOversamplerR_.up(rightData[s], step++) * scale;
                    const auto result = solveStep(engine, sources, osIn, scale);
                    if (linked && last)
                        right = halfBandOversamplerR_.down(rightOut(result, gainMakeup) * outputScale);
                    if (last) *last = result;
                    if (last) sendOut(result, static_cast<size_t>(s), scale);
                    if (last && fallbackTap) watchTap(engine, result);
                    return compensate(result.volts, gainMakeup) * outputScale;
                });
                if (last && fallbackTap) recordTap(s, gainMakeup);
                data[s] = static_cast<float>(out);
                if (linked && last)
                    rightData[s] = static_cast<float>(right);
                peak = std::max(peak, std::abs(data[s]));
            }
            return peak;
        }
        for (size_t s = static_cast<size_t>(from * oversampling); s < static_cast<size_t>(to * oversampling); ++s) {
            if (s % static_cast<size_t>(oversampling) == 0)
                controls(static_cast<int>(s) / oversampling, scale, gainMakeup);
            if (!acSources_.empty())
                setAcSources();
            for (size_t j = 0; j < cabledCount; ++j)
                sources[cabled[j].first] = cabled[j].second[s / static_cast<size_t>(oversampling)] * scale;
            for (const auto& port : cvPorts)
                sources[port.source] = port.buffer[s / static_cast<size_t>(oversampling)];
            if (powerAmpProfileActive_)
                railsAt(sources, (s + 1.) / (numSamples * oversampling));
            if (linked && last)
                sources[static_cast<size_t>(linkIn_)] = rightData[s] * scale;
            const auto result = solveStep(engine, sources, data[s], scale);
            if (last) *last = result;
            if (last) sendOut(result, s / static_cast<size_t>(oversampling), scale);
            if (last && fallbackTap) {
                watchTap(engine, result);
                if ((s + 1) % static_cast<size_t>(oversampling) == 0)
                    recordTap(static_cast<int>(s) / oversampling, gainMakeup);
            }
            data[s] = static_cast<float>(compensate(result.volts, gainMakeup)) * outputScale;
            if (linked && last)
                rightData[s] = static_cast<float>(rightOut(result, gainMakeup)) * outputScale;
            peak = std::max(peak, std::abs(data[s]));
        }
        return peak;
    };

    // A moving control runs on one core: stage 1's copied blocks hold the settled transfer.
    // The split comes back once the settled rebuild is installed and stage 1 is re-copied from stage 2.
    const bool split = twoCores && !potsMoving_ && !leftEngine_->hasAdjustedLiveTransfer();
    if (split && !(leftEngine_->pipelinePrepared() && rightEngine_->pipelinePrepared()) &&
        pipeTried_ != leftEngine_->linearRebuilds()) {
        pipeTried_ = leftEngine_->linearRebuilds();
        if (!(leftEngine_->preparePipelineStage(2) && rightEngine_->preparePipelineStage(1) &&
              leftEngine_->pipelineOutputSize() <= kPipePorts && rightEngine_->pipelineOutputSize() <= kPipePorts))
            leftEngine_->stopPipeline();
    }
    // A deferred rest that would not fit the budget on one core, at twice the two-core pace, is skipped by both stages
    // past what stage 1 already solved. A forced miss never is, so the clock never decides a test render.
    if (blockDone == 0 && !forcedFallback_ && !rightBusy && 2. * fallbackSampleCost_ * static_cast<double>(deferred_.size()) > kFallbackBudget * blockSamples / sampleRate_)
        deferred_.resize(static_cast<size_t>(pipeEarlyDone_.load(std::memory_order_relaxed) - pipeStep_));
    if (split && leftEngine_->pipelinePrepared() && rightEngine_->pipelinePrepared()) {
        // First block, or the first after a late one: stage 1 restarts from stage 2's state.
        if (leftEngine_->pipelinePaused() || rightEngine_->pipelinePaused()) {
            rightEngine_->copyStateFrom(*leftEngine_);
            std::copy(svLeft_.begin(), svLeft_.end(), svRight_.begin());
            leftEngine_->resumePipeline();
            rightEngine_->resumePipeline();
            pipeStart_ = pipeStep_;
            pipeEarlyDone_.store(pipeStep_, std::memory_order_relaxed);
            pipeLateDone_.store(pipeStep_, std::memory_order_relaxed);
            pipeAbort_.store(false, std::memory_order_relaxed);
        }
        pipelined = true;
    } else {
        leftEngine_->pausePipeline();
        if (rightEngine_ && !rightBusy) rightEngine_->pausePipeline();
        deferred_.clear();
        if (!twoCores) pipeTried_ = -1;
    }
    const auto solveFrom = clk::now();
    const long long handoffBefore = pastCutoff_.handoff;
    if (pipelined || standIn || standbyTap || wdf::blockBound())
        leftEngine_->setDeadline(cutoff);
    if (lfoEngine_)
        lfoEngine_->setDeadline(cutoff);
    if (pipelined || rightTap)
        rightEngine_->setDeadline(cutoff);
    if (!processStereo && !pipelined && !lightOnly) {
        // The Lite stands in for the rest of a late block, so the exact circuit holds its state until the next one.
        const auto solveInTime = [&](wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
            const bool shadow = fallback && modulationStandIn;
            if (shadow) {
                // One LFO and one delay line: the shadow takes Full's line when it starts, reads Full's LFO while Full is in
                // time, steps its own LFO from Full's state through a miss and hands both back, so neither the sweep nor the
                // echoes jump.
                if (!std::exchange(shadowStarted_, true))
                    bbd_.exchange(engine, true);
                const bool paused = std::exchange(fullPaused_, missed);
                if (paused && !missed)
                    handBack(engine);
                if (missed) {
                    if (!paused)
                        followFull(engine);
                    shadowVolts = playModulationLite(sample * scale / presetInput, stepLfo());
                }
            }
            if (const int step = unitSteps++; unitCut && forcedAbort_ && forcedAbort_(blockDone + step / stepsPerSample))
                for (auto* aborted : {&engine, lfoEngine_.get()})
                    if (aborted)
                        aborted->setDeadline(std::chrono::steady_clock::time_point::min());
            if ((missed && (standIn || standbyTap)) || cutStep >= 0)
                return OutputSample{lastLeft.volts, nullptr};
            const auto result = solve(engine, sources, sample, scale);
            if (shadow) {
                // An aborted step keeps Full's previous state, so the shadow takes over from it on this very sample.
                const bool read = result.nodes && !engine.lastAborted();
                if (!read)
                    followFull(engine);
                fullPaused_ = engine.lastAborted();
                shadowVolts = playModulationLite(sample * scale / presetInput,
                                                 read ? (*result.nodes)[static_cast<size_t>(lfoFullOut_)] : stepLfo());
            }
            if (unitCut && ((result.nodes && engine.lastAborted()) || (lfoEngine_ && lfoEngine_->lastAborted())))
                cutStep = unitSteps - 1;
            return result;
        };
        rightLite = modulationPlays && wantStereo && rightEngine_ ? rightData : nullptr;
        maxAbsOut = runChannel(*leftEngine_, svLeft_, halfBandOversamplerL_, leftData, 0, numSamples, acSampleCounter_,
                               &lastLeft, [&](int, double& scale, double& gainMakeup) {
            advanceControls(true);
            scale = paddedInputScale;
            gainMakeup = makeup;
        }, solveInTime);
        if (rightData && !rightLite && !linked)
            std::copy(leftData, leftData + processed.getNumSamples(), rightData);
    }
    // The right channel is timed as the left is: a rejected state flags its sample, and an abort, a forced abort or a
    // finish predicted past the budget holds it for the rest of the block. Its own Lite covers both.
    float* rightFlag = rightTap ? profileFallback_.getWritePointer(5) + kFallbackCheck : nullptr;
    if (rightFlag)
        std::fill_n(rightFlag, numSamples, 0.f);
    int rightSteps = 0, rightMissAt = numSamples;
    bool rightRejected = false;
    double rightHeld = 0.;
    auto rightLastTap = solveStart;
    const auto rightInTime = [&](wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) -> OutputSample {
        const int s = rightSteps++ / stepsPerSample;
        if (rightMissAt < numSamples)
            return {rightHeld, nullptr};
        const auto result = solve(engine, sources, sample, scale);
        rightHeld = result.volts;
        if (!rightFlag)
            return result;
        rightRejected |= result.nodes && engine.lastStateRejected();
        if (result.nodes && engine.lastAborted())
            rightMissAt = s;
        if (rightSteps % stepsPerSample != 0)
            return result;
        rightFlag[s] = rightRejected ? 1.f : 0.f;
        rightRejected = false;
        if (forcedAbort_ && forcedAbort_(blockDone + s + 1))
            rightMissAt = std::min(rightMissAt, s + 1);
        if (forcedFallback_)
            return result;
        const auto now = clk::now();
        if (rightMissAt == numSamples)
            rightSampleCost_ += (std::chrono::duration<double>(now - rightLastTap).count() - rightSampleCost_) / 4096.;
        rightLastTap = now;
        if ((s + 1) % kFallbackCheck == 0 && now - blockStart + std::chrono::duration<double>(rightSampleCost_ * kFallbackCheck) > fallbackBudget)
            rightMissAt = std::min(rightMissAt, s + 1);
        return result;
    };
    for (int from = 0; secondEngine && pipelined != processStereo && from < numSamples; from += kControlChunk) {
        const int to = std::min(numSamples, from + kControlChunk);
        int potRows = 0;
        for (int s = from; s < to; ++s) {
            const int row = advanceControls(false) ? potRows++ : -1;
            for (int g = 0; row >= 0 && g < potControlCount_; ++g)
                potLog_[static_cast<size_t>(row)][static_cast<size_t>(g)] =
                    potControls_[static_cast<size_t>(g)].position.getCurrentValue();
            controlLog_[static_cast<size_t>(s - from)] = {paddedInputScale, makeup, padSettled, row};
        }
        const auto replay = [&](wdf::Engine& engine, std::vector<std::pair<int, double>>& pots,
                                std::vector<std::pair<int, double>>& varRes, int s, double& scale, double& gainMakeup) {
            const auto& step = controlLog_[static_cast<size_t>(s - from)];
            replayStep(engine, pots, varRes, step, potLog_);
            scale = step.scale;
            gainMakeup = step.makeup;
        };
        long long rightAcSample = acSampleCounter_;
        float leftPeak = 0.0f, rightPeak = 0.0f;
        auto& early = earlyJob_;
        long long lateStep = pipeStep_;
        if (pipelined && !rightBusy_) {
            early.settings = {inIdx, outIdx, false, solveTolerance};
            early.step = pipeStep_;
        }
        // The audio thread waits a few sample periods at most, then solves the rest of the block alone.
        const auto spinLimit = std::chrono::nanoseconds(static_cast<long long>(4.0e9 / sampleRate_));
        const auto arrived = [&](const std::atomic<long long>& done, long long step) {
            const auto deadline = std::chrono::steady_clock::now() + spinLimit;
            while (done.load(std::memory_order_acquire) < step)
                if (earlyCut_.load(std::memory_order_relaxed) || std::chrono::steady_clock::now() > deadline)
                    return false;
                else
                    cpuRelax();
            return true;
        };
        bool late = false;
        // Past the cutoff a claimed stage 1 is not waited for: it stops at its next step and finishes on its own, and the
        // Lite plays the rest of the block.
        const auto joinEarly = [&](size_t site, bool stop) {
            if (rightBusy_)
                return;
            pipeAbort_.store(stop, std::memory_order_relaxed);
            handOff(site, [&] { rightBusy_ = !joinBy(rightWorker_, cutoff); });
            pipeAbort_.store(rightBusy_, std::memory_order_relaxed);
        };
        // Both stages stop where the miss is and solve the rest of this block at the start of the next one.
        const auto deferRest = [&](double sample, double scale) {
            if (!late) {
                joinEarly(0, true);
                late = true;
            }
            deferred_.emplace_back(sample, scale);
            return OutputSample{lastLeft.volts, nullptr};
        };
        const auto lateStage = [&](wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
            if (missed && deferMisses)
                return deferRest(sample, scale);
            const long long n = lateStep++;
            bool inTime = true;
            if (!late)
                handOff(7, [&] { inTime = arrived(pipeEarlyDone_, n + 1); });
            if (!inTime) {
                late = true;
                ++pipeTimeouts_;
                joinEarly(1, true);
            }
            // Without the worker this thread solves stage 1 too, so the result never depends on its timing.
            if (late && pipeEarlyDone_.load(std::memory_order_acquire) <= n) {
                if (!rightBusy_) {
                    early.step = n;
                    std::copy(sources.begin(), sources.end(), svRight_.begin());
                    earlyStep(sample, scale);
                }
                if (pipeEarlyDone_.load(std::memory_order_acquire) <= n) {
                    missed = true;
                    if (deferMisses) {
                        --lateStep;
                        return deferRest(sample, scale);
                    }
                }
            }
            const auto& stageOne = pipeEarly_[static_cast<size_t>(n) & 3];
            tapVolts = stageOne[kPipePorts];
            if (missed && fallbackTap) {
                // Stage 1 keeps reading the held power section's currents.
                pipeLate_[static_cast<size_t>(n) & 3] = pipeLate_[static_cast<size_t>(n - 1) & 3];
                pipeLateDone_.store(n + 1, std::memory_order_release);
                return OutputSample{lastLeft.volts, nullptr};
            }
            std::copy_n(stageOne.begin(), engine.pipelineInputSize(), engine.pipelineInput());
            const auto result = solve(engine, sources, sample, scale);
            if (result.nodes && engine.lastAborted() && deferMisses) {
                // The rolled-back sample goes first in the deferred rest, so the amp's state still never skips one.
                missed = true;
                --lateStep;
                return deferRest(sample, scale);
            }
            engine.pipelineOutput(pipeLate_[static_cast<size_t>(n) & 3].data());
            pipeLateDone_.store(n + 1, std::memory_order_release);
            return result;
        };
        const auto runLeft = [&](int a, int b) {
            const auto step = [&](wdf::Engine& e, std::vector<double>& src, double x, double sc) {
                return pipelined ? lateStage(e, src, x, sc)
                    : missed && (standIn || standbyTap) ? OutputSample{lastLeft.volts, nullptr} : solve(e, src, x, sc);
            };
            leftPeak = std::max(leftPeak, runChannel(*leftEngine_, svLeft_, halfBandOversamplerL_, leftData, a, b, acSampleCounter_, &lastLeft,
                                  [&](int s, double& scale, double& gainMakeup) { replay(*leftEngine_, potMoves_, varResMoves_, s, scale, gainMakeup); }, step));
        };
        auto runRightBlock = [&] {
            rightPeak = std::max(rightPeak, runChannel(*rightEngine_, svRight_, halfBandOversamplerR_, rightData, from, to, rightAcSample, nullptr,
                                   [&](int s, double& scale, double& gainMakeup) { replay(*rightEngine_, rightPotMoves_, rightVarResMoves_, s, scale, gainMakeup); }, rightInTime));
        };
        // Spin only against a realtime worker that takes the block at once; otherwise solve the block on one core.
        const auto pipePosted = [&] {
            if (rightBusy_ || !rightWorker_.post(early))
                return false;
            ++pastCutoff_.handoffs;
            const auto deadline = std::chrono::steady_clock::now() + spinLimit;
            handOff(7, [&] {
                while (rightWorker_.realtime() && !rightWorker_.claimed() && std::chrono::steady_clock::now() < deadline)
                    cpuRelax();
            });
            if (!rightWorker_.takeBack())
                return true;
            ++pipeUnclaimed_;
            handOff(2, [&] { rightWorker_.join(); });
            return false;
        };
        if (pipelined && from == 0 && blockDone == 0 && !deferred_.empty()) {
            const bool missedHere = std::exchange(missed, false);
            // The replay reads a frozen copy: a cut during it defers its unsolved rest, in order, into the emptied list.
            replay_.swap(deferred_);
            const auto solved = static_cast<size_t>(pipeEarlyDone_.load(std::memory_order_relaxed) - lateStep);
            early.step = lateStep + static_cast<long long>(solved);
            early.replay.assign(replay_.begin() + static_cast<long>(std::min(solved, replay_.size())), replay_.end());
            early.first = early.last = 0;
            const auto replayFrom = clk::now();
            late = !pipePosted();
            for (const auto& [sample, scale] : replay_)
                lateStage(*leftEngine_, svLeft_, sample, scale);
            joinEarly(7, false);
            pastCutoff_.replayed += static_cast<int>(replay_.size());
            replay_.clear();
            pastCutoff_.replay += (clk::now() - replayFrom).count();
            ++pastCutoff_.backlog;
            missed |= missedHere;
            lastTap = std::chrono::steady_clock::now();
        }
        if (!pipelined) {
            rightWorker_.runBeside([&] { runLeft(from, to); }, runRightBlock);
        } else {
            if (!rightBusy_) {
                early.replay.clear();
                early.first = from * oversampling;
                early.last = to * oversampling;
                early.total = numSamples * oversampling;
                early.steps = oversampling;
                early.acSample = rightAcSample;
                std::copy(rightData + early.first, rightData + early.last, early.in.getWritePointer(0));
                early.cables = cabledCount;
                for (size_t j = 0; j < cabledCount; ++j) {
                    early.cableSources[j] = cabled[j].first;
                    std::copy(cabled[j].second + from, cabled[j].second + to, early.in.getWritePointer(static_cast<int>(1 + j)));
                }
                early.rails = powerAmpProfileActive_ ? railFollow_.size() : 0;
                for (size_t r = 0; r < early.rails; ++r)
                    early.railEnds[r] = {railFollow_[r].from, railFollow_[r].volts};
                std::copy_n(controlLog_.begin(), to - from, early.controls.begin());
                std::copy_n(potLog_.begin(), potRows, early.potLog.begin());
            }
            late = (missed && deferMisses) || !pipePosted();
            runLeft(from, to);
            joinEarly(3, false);
        }
        pipeStep_ = lateStep;
        maxAbsOut = std::max({maxAbsOut, leftPeak, pipelined ? 0.0f : rightPeak});
    }
    if (pipelined && rightData)
        std::copy(leftData, leftData + processed.getNumSamples(), rightData);
    for (int s = 0; rightFlag && s < numSamples; ++s)
        fallbackFlag[s] = std::max({fallbackFlag[s], rightFlag[s], s >= rightMissAt ? 1.f : 0.f});
    pastCutoff_.solve += past(solveFrom, clk::now()) - (pastCutoff_.handoff - handoffBefore);
    const bool standbyInline = standbyRuns && (!standbyPosted || standbyWorker_.takeBack());
    if (standbyInline) {
        const auto standbyFrom = clk::now();
        runStandby();
        pastCutoff_.standby += past(standbyFrom, clk::now());
    }
    // Past the cutoff a claimed standby finishes on its own: this block takes the samples it has published.
    if (standbyPosted)
        handOff(4, [&] { standbyBusy_ = !joinBy(standbyWorker_, cutoff); });
    if (standbyTap) {
        standbyDone = standbyRuns ? standbyJob_.done.load(std::memory_order_acquire) : 0;
        std::copy_n(standbyTap_.getReadPointer(3), standbyDone, standbyTap);
    }
    pastCutoffEnd.lite = clk::now();
    for (auto* engine : {leftEngine_.get(), rightBusy_ ? nullptr : rightEngine_.get(), standbyTap && !standbyBusy_ ? standbyEngine_.get() : nullptr, lfoEngine_.get()})
        if (engine) {
            engine->setDeadline(std::chrono::steady_clock::time_point::max());
            engine->setUnboundedRetry(isNonRealtime());
        }
    helperCuts_ += (pipelined && earlyCut_.load(std::memory_order_relaxed)) || (standbyDone < numSamples && !liteOnly);
    if (standbyTap && preampLeft_->loaded()) {
        // A standby that runs out of time hands the power Lite's input to the preamp Lite, switch positions or not, as a
        // late exact amp hands its output over: faded, held while the standby catches up unheard, faded back.
        const int fadeIn = std::min(standbyDone, static_cast<int>(kFallbackFadeIn * sampleRate_));
        for (int i = 0; i < numSamples; ++i) {
            standbyLiteHold_ = i >= standbyDone ? static_cast<int>(kFallbackHold * sampleRate_) : std::max(standbyLiteHold_ - 1, 0);
            standbyLitePhase_ = standbyLiteHold_ > 0 ? 1.f : std::max(standbyLitePhase_ - static_cast<float>(1. / (kFallbackFadeOut * sampleRate_)), 0.f);
            const float in = standbyDone < numSamples ? std::clamp((i - standbyDone + fadeIn + 1.f) / (fadeIn + 1.f), 0.f, 1.f) : 0.f;
            standbyTap[i] += std::max(in, standbyLitePhase_) * (standbyLite.getSample(0, i) - standbyTap[i]);
        }
        liteChainBlocks_ += standbyDone < numSamples;
    }
    if (standbyTap && tremolo_ && !tremolo_->power)
        tremolo_->process(&standbyTap, 1, numSamples);

    // Read live node probe voltages for UI from the last processed sample.
    // **Do not step again here.** An extra step advances the engine's state and
    // makes the probe readout a different circuit from the one just heard.
    {
        std::unique_lock<std::mutex> pLock(probeMutex_, std::try_to_lock);
        if (pLock.owns_lock()) {
            for (size_t i = 0; i < probeNodes_.size(); ++i) {
                const auto node = static_cast<size_t>(probeNodes_[i].second);
                if (lastLeft.nodes != nullptr && node < lastLeft.nodes->size())
                    probeVoltages_[i] = (*lastLeft.nodes)[node];
                else if (probeNodes_[i].second == outIdx)
                    probeVoltages_[i] = lastLeft.volts;
            }
        }
    }

    signalActivity_.store(std::min(1.0f, maxAbsOut * 0.5f), std::memory_order_relaxed);
    if (compiledPreview && !previewPrepared_ && std::chrono::steady_clock::now() - solveStart >
            std::chrono::duration<double>(numSamples / sampleRate_))
        ++previewLoadOverruns_;

    // Downsample if oversampling was active
    if (activeOversampler) {
        activeOversampler->processSamplesDown(block);
    } else if (useHalfBand_) {
        juce::dsp::ProcessContextReplacing<float> context(block);
        // A Lite alone never went through the half-band filters, so it waits their whole latency.
        (lightOnly ? standInDelay_ : halfBandPadding_).process(context);
    }
    // Fitted on the device's calibrated input to the cut in volts, so the engine output's scale carries it on.
    const auto playPreampLite = [&](juce::AudioBuffer<float>& lite, bool stereo) {
        lite.applyGain(static_cast<float>(inputScale / presetInput));
        playLayers(*preampLeft_, *preampRight_, preampKnobs_, lite, stereo);
        if (tremolo_ && !tremolo_->power)
            tremolo_->process(lite.getArrayOfWritePointers(), lite.getNumChannels(), lite.getNumSamples());
        lite.applyGain(static_cast<float>(engineOutputFullScaleVolts_) * outputScale);
    };
    // A pedal's fitted layers play chunk by chunk under the bound, so a slow block stops them at the cutoff.
    const auto playInTime = [&](auto&& play) {
        for (int from = 0, size = unitCut ? kFallbackCheck : numSamples; from < numSamples && !(pastCutoff(from) && (cutStep = from) >= 0); from += size) {
            juce::AudioBuffer<float> part(buffer.getArrayOfWritePointers(), buffer.getNumChannels(), from, std::min(size, numSamples - from));
            play(part);
        }
    };
    if (preampLight_) {
        playInTime([&](auto& part) { playPreampLite(part, wantStereo); });
    } else if (fallback && preampStandIn_) {
        float* lanes[] = {fallbackTap, rightTap};
        juce::AudioBuffer<float> lite(lanes, rightTap ? 2 : 1, numSamples);
        playPreampLite(lite, rightTap != nullptr);
    }
    // The loop runs at line level, as an amp's effects send does; a split amp's power section takes the
    // preamp's level-matched return at its own input calibration. A coupled amp that has not split yet plays it after its output instead.
    const bool loopAtPreamp = loopSplit_ || (loopAtPreamp_ && loopHas(order_, true));
    if (chain::rig && !host_ && (loopAtPreamp || ampPart == AmpPart::head))
        loopJacks(buffer, true);
    if (ampPart == AmpPart::head && !host_)
        return;
    if (loopAtPreamp) {
        playUnits(buffer, ampAt_ + 1, cabAt_);
        loopJacks(buffer, false);
        if (loopSplit_)
            slots_[chain::ampSlot]->processBlock(buffer, slotMidi_);
    }
    // A power amp Lite plays the whole amp's output, which is the level the Power amp position is calibrated to.
    if (profileOnly)
        buffer.applyGain(static_cast<float>(inputScale / presetInput));
    if (powerAmpProfileActive_)
        playInTime([&](auto& part) {
            if (tremolo_ && tremolo_->power)
                tremolo_->process(part.getArrayOfWritePointers(), part.getNumChannels(), part.getNumSamples());
            playPowerProfile(part, wantStereo);
        });
    if (dynamicsWhole_)
        playInTime([&](auto& part) {
            lightLeft_->sidechain()->processWhole(part.getWritePointer(0), part.getNumSamples());
            if (wantStereo)
                lightRight_->sidechain()->processWhole(part.getWritePointer(1), part.getNumSamples());
            else if (part.getNumChannels() > 1)
                part.copyFrom(1, 0, part, 0, 0, part.getNumSamples());
        });
    if (fallback) {
        float* out = buffer.getWritePointer(0);
        if (!standIn) {
            // Only the standby tap lines up with the exact output; the recorded one has not been through the down-sampler.
            const bool alone = standbyTap && fallbackPhase_ <= 0.f && fallbackHold_ == 0
                && std::all_of(fallbackFlag, fallbackFlag + numSamples, [](float flag) { return flag <= 0.f; });
            liteAdapt_->adapt(alone, !timed);
            if (moved || targetMoved)
                liteAdapt_->restore();
            for (const auto& [knob, position] : lightKnobs_)
                liteAdapt_->setKnob(knob, position->load(std::memory_order_relaxed));
            // The standby preamp feeds the profile throughout, so a miss that stops the exact preamp never switches its input.
            if (standbyTap)
                std::copy_n(standbyTap, preampLeft_->loaded() ? numSamples : standbyDone, fallbackTap);
            if (tremolo_ && tremolo_->power)
                tremolo_->process(&fallbackTap, 1, numSamples);
            liteAdapt_->process(fallbackTap, numSamples);
            liteAdapt_->learn(out, numSamples, alone);
            if (rightTap) {
                for (const auto& [knob, position] : lightKnobs_)
                    lightRight_->setKnob(knob, position->load(std::memory_order_relaxed));
                lightRight_->process(rightTap, numSamples);
            }
        }
        // A stand-in hands over its whole block at once, so it fades in place over its own solved samples, with no delay.
        const int delay = standIn ? 0 : kFallbackCheck;
        const int lanes = rightTap ? 2 : 1;
        float* const outs[] = {out, buffer.getWritePointer(lanes - 1)};
        float* const exacts[] = {standIn ? out : profileFallback_.getWritePointer(2), standIn ? outs[1] : profileFallback_.getWritePointer(4)};
        const float* const lites[] = {fallbackTap - delay, (rightTap ? rightTap : fallbackTap) - delay};
        if (!standIn && !fallbackDelayed_.exchange(true, std::memory_order_relaxed)) {
            for (const int ch : {0, 2, 3, 4})
                std::fill_n(profileFallback_.getWritePointer(ch), kFallbackCheck, outs[ch / 3][0]);
            std::fill_n(fallbackFlag - kFallbackCheck, kFallbackCheck, 0.f);
        }
        for (int c = 0; !standIn && c < lanes; ++c)
            std::copy_n(outs[c], numSamples, exacts[c] + kFallbackCheck);
        const float* flag = fallbackFlag - delay;
        // A miss fades the profile in over the solved samples before it, up to its longest fade in. It keeps
        // playing for a fixed hold, so the power section's state catches up on the real signal unheard, then fades back.
        const int unplayed = numSamples + delay;
        const int firstFlag = static_cast<int>(std::find_if(flag, flag + unplayed, [](float f) { return f > 0.f; }) - flag);
        const int fadeIn = static_cast<int>(kFallbackFadeIn * sampleRate_);
        const auto fadeOut = static_cast<float>(1. / (kFallbackFadeOut * sampleRate_));
        // Late before a whole fade in is solved, a stand-in takes over at once: the Lite starts offset to the last solved
        // sample and the offset dies away over a fade in.
        const bool jump = standIn && firstFlag < fadeIn && firstFlag < unplayed && fallbackPhase_ <= 0.f;
        std::array<float, 2> handedOver{};
        for (int c = 0; jump && c < lanes; ++c)
            handedOver[c] = firstFlag > 0 ? outs[c][firstFlag - 1] - lites[c][firstFlag - 1] : lastOut_[c] - lastLite_[c];
        const auto offsetDecay = static_cast<float>(std::exp(-4. / fadeIn));
        for (int i = 0; i < numSamples; ++i) {
            if (jump && i == firstFlag)
                standInOffset_ = handedOver;
            fallbackHold_ = flag[i] > 0.f ? static_cast<int>(kFallbackHold * sampleRate_) : std::max(fallbackHold_ - 1, 0);
            // The fade in ends on the first flagged sample, from wherever an earlier fade left it.
            const bool before = !jump && firstFlag < unplayed && i < firstFlag && i >= firstFlag - fadeIn;
            profileFallbacks_ += fallbackPhase_ <= 0.f && (before || fallbackHold_ > 0);
            fallbackPhase_ = before ? fallbackPhase_ + (1.f - fallbackPhase_) / static_cast<float>(firstFlag - i)
                : fallbackHold_ > 0 ? 1.f : std::max(fallbackPhase_ - fadeOut, 0.f);
            // Lite and the exact amp are close to in phase, so the fade keeps their gains summing to one.
            const float mix = .5f - .5f * std::cos(juce::MathConstants<float>::pi * fallbackPhase_);
            for (int c = 0; c < lanes; ++c) {
                outs[c][i] = exacts[c][i] + mix * (lites[c][i] - exacts[c][i]) + standInOffset_[c];
                standInOffset_[c] *= offsetDecay;
            }
            standInSamples_ += mix > 0.f;
            coverSamples_ += mix > 0.f && flag[i] > 0.f;
        }
        for (int c = 0; c < lanes; ++c) {
            lastOut_[c] = outs[c][numSamples - 1];
            lastLite_[c] = lites[c][numSamples - 1];
        }
        if (fallbackPhase_ > 0.f)
            (host_ ? host_->cpu_ : cpu_).cut();
        followRail(out, numSamples);
        // Mono keeps the right lines with the left's, so stereo switching on finds them in step.
        for (int ch = 4; !standIn && ch >= 0; --ch)
            std::copy_n(profileFallback_.getReadPointer(rightTap || ch < 3 ? ch : 2 * ch - 6) + numSamples, kFallbackCheck,
                        profileFallback_.getWritePointer(ch));
        if (numChannels > 1 && !rightTap)
            buffer.copyFrom(1, 0, buffer, 0, 0, numSamples);
    } else {
        liteAdapt_->interrupt();
        fallbackDelayed_.store(false, std::memory_order_relaxed);
        standInOffset_ = {};
    }
    if (meterGainReduction)
        updateGainReduction(inputPower, meanSquare(grOutputFilter_),
                            (matchOutput ? getCircuitOutputFullScaleVolts() : afterAmp_ ? afterAmpVolts_ : chainVolts) / inputScale, numSamples);

    applyAmpMakeUp(buffer);
    // Apply output master gain & dry/wet mix
    for (int ch = 0; ch < numChannels; ++ch) {
        float* channelData = buffer.getWritePointer(ch);
        const float* dryData = dryAvailable ? dryBuffer_.getReadPointer(ch) : nullptr;

        for (int i = 0; i < numSamples; ++i) {
            float outSample = channelData[i] * outputGain;
            if (dryData) {
                outSample = dryData[i] * dryMix + outSample * wetMix;
            }
            // Last line of defence: a host mutes the whole track on a single
            // NaN/inf sample, and a plugin should never hand one to it. The
            // engine rejects non-physical states too; this also covers a bad
            // input buffer or a dry-path sample from the host.
            if (!std::isfinite(outSample)) {
                outSample = 0.0f;
            }
            channelData[i] = outSample;
        }
    }

    if (unitCut) {
        // The rest of a cut block plays the unit's input, times the gain it last applied for a compressor or gate, eased in
        // from its last played sample over one chunk. Its circuit skipped those samples, so it fades back in over the
        // fallback's fade-out while its state catches up on the real signal.
        const int at = cutStep < 0 ? numSamples : lightOnly ? cutStep : cutStep / stepsPerSample, fade = static_cast<int>(kFallbackFadeOut * sampleRate_);
        const std::string_view kind = chain::circuitSlots[static_cast<size_t>(slotIndex_)].id;
        const bool dynamics = kind == "compressor" || kind == "gate";
        // Before any gain is measured a gate stays closed and a compressor passes its input.
        if (std::exchange(cutFor_, engineGeneration_) != engineGeneration_)
            cutGain_ = kind == "gate" ? 0. : 1., cutFade_ = 0, cutEnd_ = {}, cutSums_ = {};
        if (dynamics && cutFade_ == 0) {
            const float* in = cutInput_.getReadPointer(0);
            const float* out = buffer.getReadPointer(0);
            auto& [inIn, inOut, outOut] = cutSums_;
            for (int i = 0; i < at; ++i) {
                const double x = in[i], y = out[i];
                inIn = kCutGainDecay * inIn + x * x, inOut = kCutGainDecay * inOut + x * y, outOut = kCutGainDecay * outOut + y * y;
            }
            if (const double gain = std::copysign(std::sqrt(outOut / inIn), inOut); inIn > 1e-8 && std::isfinite(gain))
                cutGain_ = gain;
        }
        const float gain = dynamics ? static_cast<float>(cutGain_) : 1.f;
        // A pipelined chain plays the block in chunks: one that starts inside the cut carries on the ease, not a new one.
        const bool carried = at == 0 && cutFade_ == fade;
        const int eased = carried ? cutEased_ : 0;
        for (int ch = 0, fading = cutFade_; ch < std::min(numChannels, cutInput_.getNumChannels()); ++ch) {
            float* out = buffer.getWritePointer(ch);
            const float* in = cutInput_.getReadPointer(ch);
            cutFade_ = fading;
            for (int i = 0; i < at && cutFade_ > 0; ++i, --cutFade_)
                out[i] += static_cast<float>(cutFade_) / fade * (gain * in[i] - out[i]);
            auto& offset = cutOffset_[static_cast<size_t>(ch)];
            if (!carried)
                offset = at > 0 ? out[at - 1] - gain * in[at - 1] : cutEnd_[static_cast<size_t>(ch)] - gain * in[0];
            for (int i = at; i < numSamples; ++i)
                out[i] = gain * in[i] + offset * std::max(0.f, 1.f - static_cast<float>(eased + i - at + 1) / kFallbackCheck);
            cutEnd_[static_cast<size_t>(ch)] = out[numSamples - 1];
        }
        cutEased_ = std::min(eased + numSamples - at, kFallbackCheck);
        cutFade_ = at < numSamples ? fade : cutFade_;
        cutSamples_ += numSamples - at;
        if (at < numSamples)
            (host_ ? host_->cpu_ : cpu_).cut();
    }
    // The card's own 1x plays it uncorrected; it moves without a reload.
    const bool warpCorrected = warpCorrected_ && apvts_.getRawParameterValue("card_oversampling")->load(std::memory_order_relaxed) < .5f;
    for (int ch = 0; warpCorrected && ch < std::min(numChannels, 2); ++ch)
        (ch == 0 ? warpLeft_ : warpRight_).process(buffer.getWritePointer(ch), numSamples);
    if (!loopAtPreamp && !(pipelineChunk_ && loopStaged_))
        playUnits(buffer, ampAt_ + 1, cabAt_);
    processOutputEffects(buffer);
}

std::map<std::string, double> LiveWDFPluginProcessor::getLiveProbeVoltages() const {
    std::lock_guard<std::mutex> lock(probeMutex_);
    std::map<std::string, double> voltages;
    for (size_t i = 0; i < probeNodes_.size(); ++i)
        voltages[probeNodes_[i].first] = probeVoltages_[i];
    return voltages;
}

void LiveWDFPluginProcessor::runStandby() noexcept {
    const auto& job = standbyJob_;
    if (job.moved)
        standbyEngine_->setLiveControls(standbyPotValues_, standbyVarResValues_);
    const float* in = standbyTap_.getReadPointer(2);
    float* out = standbyTap_.getWritePointer(3);
    const double dcAlpha = 10. * juce::MathConstants<double>::pi / sampleRate_;
    for (int i = 0; i < job.samples; ++i) {
        if (standbyIn_ >= 0)
            svStandby_[static_cast<size_t>(standbyIn_)] = in[i] * job.inScale;
        const double at = (i + 1.) / job.samples;
        for (size_t r = 0; r < job.rails.size(); ++r)
            svStandby_[railFollow_[r].source] = job.rails[r].first + (job.rails[r].second - job.rails[r].first) * at;
        const double volts = standbyEngine_->step(svStandby_, wdf::Engine::kDefaultMaxIterations, job.tolerance)[static_cast<size_t>(standbyOut_)];
        if (standbyEngine_->lastAborted())
            return;
        if (std::isnan(standbyDc_))
            standbyDc_ = volts;
        standbyDc_ += dcAlpha * (volts - standbyDc_);
        out[i] = static_cast<float>((volts - standbyDc_) * job.scale);
        standbyJob_.done.store(i + 1, std::memory_order_release);
    }
}

LiveWDFPluginProcessor::OutputSample LiveWDFPluginProcessor::exactStep(wdf::Engine& engine, std::vector<double>& sources, double input,
                                                                      const StepSettings& settings) noexcept {
    if (settings.in >= 0)
        sources[static_cast<size_t>(settings.in)] = input;
    double lite = 0., fullShare = 1.;
    if (auto& eq = &engine == leftEngine_.get() ? eqLeft_ : eqRight_; eqLight_)
        if (const auto volts = eq.process(input)) {
            if (eq.fullShare() <= 0.)
                return {*volts, nullptr};
            lite = *volts, fullShare = eq.fullShare();
        }
    const auto handOver = [&](double full) { return lite + fullShare * (full - lite); };
    auto* light = (&engine == leftEngine_.get() ? lightLeft_ : lightRight_)->sidechain();
    auto* linkedRight = dynamicsSenseRight_ >= 0 ? lightRight_->sidechain() : nullptr;
    // A linked unit's detectors diode-OR into one timing network: the larger rectified lane drives it.
    if (dynamicsControl_ >= 0)
        sources[static_cast<size_t>(dynamicsControl_)] = linkedRight
            ? light->follow(std::max(light->rectify(light->sense), linkedRight->rectify(linkedRight->sense)))
            : light->process(light->sense);
    double volts;
    if (settings.bipolar && engine.stepBipolarPreview(input, volts))
        return {handOver(volts), nullptr};
    const auto& nodes = engine.step(sources, wdf::Engine::kDefaultMaxIterations, settings.tolerance);
    if (dynamicsControl_ >= 0)
        light->sense = nodes[static_cast<size_t>(dynamicsSense_)];
    if (linkedRight)
        linkedRight->sense = nodes[static_cast<size_t>(dynamicsSenseRight_)];
    return {handOver(nodes[static_cast<size_t>(settings.out)]), &nodes};
}

void LiveWDFPluginProcessor::replayStep(wdf::Engine& engine, std::vector<std::pair<int, double>>& pots,
                                        std::vector<std::pair<int, double>>& varRes, const ControlStep& step,
                                        const decltype(potLog_)& log) noexcept {
    if (step.potRow >= 0) {
        pots.clear();
        varRes.clear();
        for (const auto& t : potTargets_)
            (t.varRes ? varRes : pots).emplace_back(t.index, log[static_cast<size_t>(step.potRow)][static_cast<size_t>(t.group)]);
        if (!engine.setLiveControls(pots, varRes))
            liveControlUpdateFailed_.store(true, std::memory_order_relaxed);
        if (lfoEngine_ && &engine == leftEngine_.get()) {
            lfoPotMoves_.clear();
            for (const auto& [group, index] : lfoPots_)
                lfoPotMoves_.emplace_back(index, log[static_cast<size_t>(step.potRow)][static_cast<size_t>(group)]);
            lfoEngine_->setLiveControls(lfoPotMoves_, {});
        }
    }
    if (step.retry)
        engine.retryBipolarPreviewAfterAttenuation();
}

// Stage 1 reads stage 2's currents two steps back, so the two run one step apart.
void LiveWDFPluginProcessor::earlyStep(double sample, double scale) noexcept {
    const long long n = earlyJob_.step++;
    if (pipeAbort_.load(std::memory_order_relaxed) || earlyCut_.load(std::memory_order_relaxed))
        return;
    if (n - 2 >= pipeStart_) {
        while (pipeLateDone_.load(std::memory_order_acquire) < n - 1)
            if (pipeAbort_.load(std::memory_order_relaxed))
                return;
            else
                cpuRelax();
        const auto& late = pipeLate_[static_cast<size_t>(n - 2) & 3];
        std::copy_n(late.begin(), rightEngine_->pipelineInputSize(), rightEngine_->pipelineInput());
    }
    const auto result = exactStep(*rightEngine_, svRight_, sample * scale, earlyJob_.settings);
    // A cut sample is not published, so pipeEarlyDone_ only counts samples stage 1 really solved.
    if (result.nodes && rightEngine_->lastAborted()) {
        earlyCut_.store(true, std::memory_order_relaxed);
        return;
    }
    rightEngine_->pipelineOutput(pipeEarly_[static_cast<size_t>(n) & 3].data());
    if (powerAmpTapIndex_ >= 0 && result.nodes)
        pipeEarly_[static_cast<size_t>(n) & 3][kPipePorts] = (*result.nodes)[static_cast<size_t>(powerAmpTapIndex_)];
    pipeEarlyDone_.store(n + 1, std::memory_order_release);
}

void LiveWDFPluginProcessor::runEarly() noexcept {
    auto& job = earlyJob_;
    if (earlyStall_)
        earlyStall_();
    for (const auto& [sample, scale] : job.replay)
        earlyStep(sample, scale);
    const auto begin = std::chrono::steady_clock::now();
    double scale = 0.;
    for (int s = job.first; s < job.last; ++s) {
        const int at = s - job.first;
        if (at % job.steps == 0) {
            const auto& step = job.controls[static_cast<size_t>(at / job.steps)];
            replayStep(*rightEngine_, rightPotMoves_, rightVarResMoves_, step, job.potLog);
            scale = step.scale;
        }
        for (const auto& ac : acSources_)
            if (ac.index >= 0 && ac.index < static_cast<int>(svRight_.size()))
                svRight_[static_cast<size_t>(ac.index)] = wdf::sourceValueAt(baseSourceValues_[static_cast<size_t>(ac.index)], ac.ac,
                                                                             ac.freq, acSampleRate_, job.acSample);
        job.acSample += !acSources_.empty();
        for (size_t j = 0; j < job.cables; ++j)
            svRight_[job.cableSources[j]] = job.in.getSample(static_cast<int>(1 + j), at / job.steps) * scale;
        for (size_t r = 0; r < job.rails; ++r)
            svRight_[railFollow_[r].source] = job.railEnds[r].first + (job.railEnds[r].second - job.railEnds[r].first) * (s + 1.) / job.total;
        earlyStep(job.in.getSample(0, at), scale);
    }
    if (job.last > job.first && rightWorker_.realtime())
        rightBusyNs_.fetch_add((std::chrono::steady_clock::now() - begin).count(), std::memory_order_relaxed);
}

} // namespace livewdf
