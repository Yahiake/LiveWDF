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

// Joins `worker`; never waiting, only until `cutoff`: false when its job is still running then and finishes on its own.
bool joinBy(BlockWorker& worker, std::chrono::steady_clock::time_point cutoff) noexcept {
    while (cutoff != std::chrono::steady_clock::time_point::max() && worker.busy())
        if (std::chrono::steady_clock::now() >= cutoff)
            return false;
        else
            cpuRelax();
    worker.join();
    return true;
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
        processDryDelay(juce::dsp::AudioBlock<float>(buffer).getSubsetChannelBlock(0, inputChannels), true, getLatencySamples());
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
    return {load(cabinetEnabled_) > 0.5f && !removed(chain::cabUnit), echo ? load(mix_) * 0.01f : 0.0f, removed(chain::reverbUnit) ? 0.0f : load(reverbLevel_) * 0.01f,
            steps(0, OutputEffects::maxEchoDelayMs), steps(1, 190.0f) * 0.5f * 0.01f, load(reverbPreDelay_),
            steps(2, 1.0f) > 0.5f, 0.1f + 0.01f * steps(3, 490.0f), steps(4, 200.0f) * 0.5f * 0.01f,
            tape, steps(5, 100.0f, tape ? 50.0f : 100.0f) * 0.01f,
            steps(6, 1.0f) > 0.5f, steps(7, 1.0f) > 0.5f};
}

void LiveWDFPluginProcessor::processOutputEffects(juce::AudioBuffer<float>& buffer) noexcept {
    if (!pipelineChunk_)
        finishOutput(buffer, loopEndAt_);
}

void LiveWDFPluginProcessor::playDsp(juce::AudioBuffer<float>& buffer) noexcept {
    const auto lock = tryLockEngine();
    if (!lock.owns_lock()) {
        lockMissed();
        return holdLast(buffer, lastHeard_, held_);
    }
    const auto knob = [&](size_t i) { return dspKnobs_[i]->load(std::memory_order_relaxed); };
    if (echoDevice())
        outputEffects_.process(juce::dsp::AudioBlock<float>(buffer), outputEffectSettings(), waitsForTails(), OutputEffects::echoPart);
    else if (dsp_.load(std::memory_order_relaxed) == Dsp::gate)
        noiseGate_.process(juce::dsp::AudioBlock<float>(buffer), knob(0), knob(1), knob(2) > 0.5f);
    else if (dsp_.load(std::memory_order_relaxed) == Dsp::nam)
        playNam(buffer);
    else
        leslie_.process(juce::dsp::AudioBlock<float>(buffer), knob(0) > 0.5f, knob(1), knob(2));
    ease(buffer, lastHeard_, easeOffset_, easeMix_, held_);
}

// A capture plays the left lane into both, as a mono Lite does; a missing one leaves the block as it is. Output spans
// -24 to +24 dB. A new capture takes over from the old one across its first block.
void LiveWDFPluginProcessor::playNam(juce::AudioBuffer<float>& buffer) noexcept {
#if LIVEWDF_NAM
    if (!nam_)
        return;
    const float output = juce::Decibels::decibelsToGain(48.f * dspKnobs_[0]->load(std::memory_order_relaxed) - 24.f);
    float* lane = buffer.getWritePointer(0);
    const int n = buffer.getNumSamples();
    if (namFaded_.load(std::memory_order_acquire)) {
        nam_->process(lane, lane, n, output, namVolts_);
    } else {
        for (int at = 0, count; at < n; at += count) {
            count = std::min(static_cast<int>(namOld_.size()), n - at);
            namOutgoing_->process(lane + at, namOld_.data(), count, output, namVolts_);
            nam_->process(lane + at, lane + at, count, output, namVolts_);
            for (int i = 0; i < count; ++i)
                lane[at + i] = namOld_[static_cast<size_t>(i)] + (lane[at + i] - namOld_[static_cast<size_t>(i)]) * static_cast<float>(at + i) / static_cast<float>(n);
        }
        namFaded_.store(true, std::memory_order_release);
    }
    for (int ch = 1; ch < buffer.getNumChannels(); ++ch)
        buffer.copyFrom(ch, 0, buffer, 0, 0, n);
#else
    juce::ignoreUnused(buffer);
#endif
}

namespace {
template <typename Left, typename Right>
void playLayers(Left& left, Right& right, const std::vector<std::pair<int, const std::atomic<float>*>>& knobs,
                juce::AudioBuffer<float>& buffer, bool wantStereo) noexcept {
    const int numSamples = buffer.getNumSamples();
    for (const auto& [knob, position] : knobs) {
        left.setKnob(knob, position->load(std::memory_order_relaxed));
        right.setKnob(knob, position->load(std::memory_order_relaxed));
    }
    if constexpr (requires { left.processBoth(nullptr, right, nullptr, 0); })
        if (buffer.getNumChannels() > 1 && wantStereo)
            return left.processBoth(buffer.getWritePointer(0), right, buffer.getWritePointer(1), numSamples);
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
    const auto tap = blockSlots_.load(std::memory_order_relaxed) == everySlot ? slots_[chain::ampSlot]->feeds_.load(std::memory_order_relaxed) & 255u : 0u;
    if (at + samples <= static_cast<int>(taps_.front().size())) {
        if (send) {
            std::copy_n(buffer.getReadPointer(0), samples, taps_[2 + chain::circuitSlots.size() + chain::ampSlot].data() + at);
        } else if (tap > 0 && !tapHeld(tap)) {
            const bool device = tap >= 3 && !slot(static_cast<int>(tap - 3) % chain::cabUnit).afterAmp_;
            const auto gain = static_cast<float>(device ? wdf::LiveWDFDocument::kChainVoltsPerFullScale / pedalVoltsPerFullScale : 1.);
            for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                juce::FloatVectorOperations::copyWithMultiply(buffer.getWritePointer(ch), taps_[tap - 1].data() + at, gain, samples);
        } else if (apart_) {
            // The preamp's stand-in load differs from the load at the full circuit's tap.
            buffer.applyGain(static_cast<float>(standbyTapGain_));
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
        return holdLast(buffer, lastHeard_, held_);
    }
    if (loopSplit_)
        slots_[chain::ampSlot]->processBlock(buffer, slotMidi_);
    if (powerAmpProfileActive_)
        playPowerProfile(buffer, *parameters_.stereo > 0.5f && buffer.getNumChannels() > 1);
    if (chainBlock_->side && sideActive())
        playSide(buffer, *parameters_.stereo > 0.5f && buffer.getNumChannels() > 1,
                 playedInputScale_.load(std::memory_order_relaxed) / inputVoltsPerFullScale_.load(std::memory_order_relaxed), 1., true);
    applyAmpMakeUp(buffer);
    if (gainAt_ < 0)
        buffer.applyGain(juce::Decibels::decibelsToGain(parameters_.outputMaster->load(std::memory_order_relaxed)));
    for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
        for (auto* sample = buffer.getWritePointer(ch); sample != buffer.getWritePointer(ch) + buffer.getNumSamples(); ++sample)
            if (!std::isfinite(*sample))
                *sample = 0.0f;
    easeReload(buffer);
}

void LiveWDFPluginProcessor::easeReload(juce::AudioBuffer<float>& buffer, bool toLite) noexcept {
    const int numSamples = buffer.getNumSamples(), numChannels = buffer.getNumChannels();
    // A reload while playing, or a modulation device's switch to its Lite, starts from the last sample heard, the step dying away within the fallback's fade in.
    if (const auto heard = std::exchange(heardGeneration_, engineGeneration_); (heard != engineGeneration_ || toLite) && heard != ~0ull && numSamples > 0)
        for (int ch = 0; ch < std::min(numChannels, 2); ++ch)
            easeOffset_[static_cast<size_t>(ch)] = lastHeard_[static_cast<size_t>(ch)] - (1.f - easeMix_[static_cast<size_t>(ch)]) * buffer.getSample(ch, 0);
    ease(buffer, lastHeard_, easeOffset_, easeMix_, held_);
}

void LiveWDFPluginProcessor::ease(juce::AudioBuffer<float>& buffer, std::array<float, 2>& last, std::array<float, 2>& offsets, std::array<float, 2>& mixes, bool& held) noexcept {
    const int numSamples = buffer.getNumSamples();
    if (std::exchange(held, false))
        mixes.fill(1.f), offsets = last;
    const auto easeDecay = static_cast<float>(std::exp(-4. / (kFallbackFadeIn * sampleRate_)));
    for (int ch = 0; ch < std::min(buffer.getNumChannels(), 2) && numSamples > 0; ++ch) {
        float* out = buffer.getWritePointer(ch);
        auto& offset = offsets[static_cast<size_t>(ch)];
        auto& mix = mixes[static_cast<size_t>(ch)];
        for (int i = 0; i < numSamples && (offset != 0.f || mix != 0.f); ++i) {
            out[i] = (1.f - mix) * out[i] + offset;
            offset = std::abs(offset) > 1e-9f ? offset * easeDecay : 0.f;
            mix = mix > 1e-9f ? mix * easeDecay : 0.f;
        }
        last[static_cast<size_t>(ch)] = out[numSamples - 1];
    }
}

// The control side has the circuit: its last sample dies away, and the block that has it back fades in over that.
void LiveWDFPluginProcessor::holdLast(juce::AudioBuffer<float>& buffer, std::array<float, 2>& last, bool& held) noexcept {
    const auto decay = static_cast<float>(std::exp(-4. / (kFallbackFadeIn * sampleRate_)));
    for (int ch = 0; ch < std::min(buffer.getNumChannels(), 2); ++ch)
        for (int i = 0; i < buffer.getNumSamples(); ++i)
            buffer.setSample(ch, i, last[static_cast<size_t>(ch)] *= decay);
    held = true;
}

void LiveWDFPluginProcessor::applyAmpMakeUp(juce::AudioBuffer<float>& buffer) noexcept {
    if (!chain::rig || host_)
        return;
    const float from = std::exchange(ampMakeUpGain_, juce::Decibels::decibelsToGain(ampMakeUp_->load(std::memory_order_relaxed)));
    buffer.applyGainRamp(0, buffer.getNumSamples(), from, ampMakeUpGain_);
}

// Each unit's right engine runs on its own worker; its time since the last block goes to the ring that plays the unit.
// A right job the caller took back ran on that ring's thread and is not in the worker's time.
void LiveWDFPluginProcessor::publishRightLoads() noexcept {
    std::array<long long, std::tuple_size_v<decltype(CpuMeter::thread)>> ns{};
    const int active = cpu_.active.load(std::memory_order_relaxed);
    const auto add = [&](LiveWDFPluginProcessor& p, int unit) {
        const long long now = p.rightWorker_.jobTimes()[0];
        int ring = active - 1;
        while (ring > 0 && !(cpu_.thread[static_cast<size_t>(ring)].units.load(std::memory_order_relaxed) >> unit & 1u))
            --ring;
        ns[static_cast<size_t>(ring)] += now - std::exchange(p.rightSeenNs_, now);
    };
    add(*this, chain::ampSlot);
    for (int unit = 0; unit < static_cast<int>(slots_.size()); ++unit)
        if (slots_[static_cast<size_t>(unit)] && blockSlots_.load(std::memory_order_relaxed) >> unit & 1u)
            add(*slots_[static_cast<size_t>(unit)], unit);
    const double blockNs = hostBlock_ * 1.0e9 / sampleRate_;
    for (int i = 0; i < active; ++i)
        cpu_.thread[static_cast<size_t>(i)].right.store(static_cast<float>(ns[static_cast<size_t>(i)] / blockNs), std::memory_order_relaxed);
}

// Each circuit's busy time in this block; on one core the amp is what the circuits around it leave.
void LiveWDFPluginProcessor::publishLoads(long long callbackNs) noexcept {
    const double blockNs = hostBlock_ * 1.0e9 / sampleRate_;
    const auto decay = static_cast<float>(1.0 - hostBlock_ / (2.0 * sampleRate_));
    const double factor = Calibration::factor();
    long long circuitsNs = 0;
    // A slot emptied since the last block publishes its zero, once no helper has it.
    const unsigned filled = blockSlots_.load(std::memory_order_relaxed), slots = filled | std::exchange(publishedSlots_, filled | chainOut_);
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (i != chain::ampSlot && slots >> i & 1u && !(chainOut_ >> i & 1u))
            circuitsNs += slots_[static_cast<size_t>(i)]->busyNs_;
    if (!pipelinedBlock_)
        busyNs_ = std::max(0LL, callbackNs - circuitsNs);
    busyNs_ += tailBusyNs_;
    if (wdf::blockBound() && !isNonRealtime())
        litePlan_.played(static_cast<float>((pipelinedBlock_ ? circuitsNs + busyNs_ + outputBlockNs_ : callbackNs) / blockNs), pipelinedBlock_,
                         static_cast<float>(hostBlock_ / sampleRate_));
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i) {
        if (!(slots >> i & 1u) || chainOut_ >> i & 1u)
            continue;
        auto& circuit = slot(i);
        const auto level = static_cast<float>(circuit.busyNs_ / blockNs);
        circuit.liveLoad_.store(level, std::memory_order_relaxed);
        circuit.recentPeak_.store(filled >> i & 1u ? std::max(level, circuit.recentPeak_.load(std::memory_order_relaxed) * decay) : 0.f, std::memory_order_relaxed);
        if (level > circuit.livePeak_.load(std::memory_order_relaxed))
            circuit.livePeak_.store(level, std::memory_order_relaxed);
        const int powerUs = i == chain::ampSlot && !powerAmpProfileActive_ ? powerUs_.load(std::memory_order_relaxed) : 0;
        circuit.liveBudget_.store(static_cast<float>((circuit.costUs_.load(std::memory_order_relaxed) + powerUs) * factor / blockMicros()),
                                  std::memory_order_relaxed);
        circuit.busyNs_ = 0;
    }
    tailBusyNs_ = 0;
    pipelinedBlock_ = false;
}

// The incoming side plays the full input and fades in after a warm-up; the outgoing side's input fades out so its
// echo and reverb keep ringing, and once its circuits are quiet only its effects run, on silence, for their tail.
void LiveWDFPluginProcessor::playSwap(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) noexcept {
    const auto swap = swap_.load(std::memory_order_acquire);
    blockStartNs_.store(std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
    from_->sidechain_ = sidechain_;
    if (swap == Swap::committing)
        return from_->processBlock(buffer, midi);
    standIn_->sidechain_ = sidechain_;
    swapStartNs = wdf::blockBound() ? std::chrono::steady_clock::now().time_since_epoch().count() : 0;
    const bool toStandIn = swap == Swap::toStandIn, preset = toStandIn && !changing_;
    auto& incoming = toStandIn ? *standIn_ : *this;
    auto& outgoing = toStandIn ? *from_ : *standIn_;
    const int channels = buffer.getNumChannels(), samples = buffer.getNumSamples();
    swapBuffer_.setSize(channels, samples, false, false, true);
    for (int ch = 0; ch < channels; ++ch)
        swapBuffer_.copyFrom(ch, 0, buffer, ch, 0, samples);
    // Two different rigs fade at equal power; an option's reload and the hand back are the same rig on both sides, so equal gain.
    const int warm = static_cast<int>(sampleRate_ * (preset ? .015 : .25)), fade = static_cast<int>(sampleRate_ * .03);
    const auto progress = [&](int sample) { return juce::jlimit(0.f, 1.f, static_cast<float>(swapSamples_ + sample - warm) / static_cast<float>(fade)); };
    const auto gain = [&](float x) { return preset ? std::sin(x * juce::MathConstants<float>::halfPi) : x; };
    const auto playOutgoing = [&] {
        if (swapSamples_ < warm + 2 * fade) {
            for (int ch = 0; ch < channels; ++ch)
                for (int i = 0; i < samples; ++i)
                    buffer.getWritePointer(ch)[i] *= gain(1.f - progress(i));
            outgoing.processBlock(buffer, midi);
            return;
        }
        oldPlays_ = false;
        buffer.clear();
        outgoing.ringOut(buffer);
        // A newer switch is waiting, so the tail fades out instead of ringing to its end.
        if (hurry_.load(std::memory_order_relaxed)) {
            const float from = tailGain_;
            tailGain_ = std::max(0.f, from - static_cast<float>(samples) / static_cast<float>(fade));
            buffer.applyGainRamp(0, samples, from, tailGain_);
        }
    };
    swapMidi_.clear();
    swapMidi_.addEvents(midi, 0, samples, 0);
    auto playIncoming = [&, start = swapStartNs] {
        swapStartNs = start;
        incoming.processBlock(swapBuffer_, swapMidi_);
        swapStartNs = 0;
    };
    // Two whole rigs on one core take longer than a block.
    swapWorker_.runBeside(playOutgoing, playIncoming);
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
        if (const int unit = order_[static_cast<size_t>(i)]; unit == chain::cabUnit || unit == chain::reverbUnit)
            outputEffects_.process(juce::dsp::AudioBlock<float>(buffer), outputEffectSettings(), waitsForTails(),
                                   1 << (unit - chain::cabUnit));
        else if (unit < chain::cabUnit && slot(unit).echoDevice())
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
    return std::min(share * block, block - top->outputSampleCost_.load(std::memory_order_relaxed) * blockSamples - std::min(kOutputReserve, .25 * block));
}

// A unit's own cutoff under the bound: besides the output effects, what the audio thread still plays after it comes off
// the block's end too: its own Lite stand-in for the whole block and each later unit, at its stand-in's cost when it has a Lite.
double LiveWDFPluginProcessor::unitCutoffShare(int blockSamples, bool liteStandIn) noexcept {
    auto* top = host_ ? host_ : this;
    if (!wdf::blockBound() || swapStartNs != 0)
        return cutoffShare(blockSamples);
    // The cost tables are microseconds per 128 samples.
    const double block = blockSamples / sampleRate_, us = 1e-6 * Calibration::factor() * blockSamples / 128.;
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
    // In stereo each channel plays its own Lite after the cutoff, on this thread unless the right one has its own core.
    const double lanes = *parameters_.stereo > 0.5f && !rightWorker_.canPost() ? 2. : 1.;
    // The peak is clock time, so without a bound one block the system interrupted holds the cutoff back for seconds.
    const double lite = lanes * liteUs_.load(std::memory_order_relaxed) * us;
    double after = liteStandIn ? std::max(lite, std::min(liteReserve_, lite > 0. ? 2. * lite : .25 * block)) : 0.;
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
bool LiveWDFPluginProcessor::playChainPipelined(juce::AudioBuffer<float>& buffer, float inputGain) noexcept {
    if (isNonRealtime())
        return false;
    // Stages are the order places of the playing circuits. A loop that sits at the cut gets stages of its own between
    // the amp's head and its tail; one after the amp's output too, and the amp's stage plays any other loop.
    const bool split = hasCircuit() && (loopSplit_ || (powerAmpProfileActive_ && ampSection_ != AmpSection::powerAmp))
        && (apart_ || loopHas(order_, true) || (loopSplit_ && preampLight_)) && !dynamicsCircuit_.load()
        && *mix_ >= 99.9f;
    loopStaged_ = !split && !loopSplit_ && !(loopAtPreamp_ && loopHas(order_, true));
    const bool loopStages = split || loopStaged_;
    constexpr int tailPlace = chain::unitCount;
    std::array<int, chain::circuitSlots.size() + 1> stages{};
    int count = 0, playing = 0;
    for (int i = 0; i < chain::unitCount; ++i) {
        const int unit = order_[static_cast<size_t>(i)];
        if (unit < chain::cabUnit && (loopStages || !(i > ampAt_ && i < loopEndAt_)))
            if (const bool on = slotPlaying(unit); on || unit == chain::ampSlot) {
                stages[static_cast<size_t>(count++)] = i;
                playing += on;
            }
        if (split && i + 1 == loopEndAt_) {
            stages[static_cast<size_t>(count++)] = tailPlace;
            playing += loopSplit_ && slotPlaying(chain::ampSlot);
        }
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
        for (int i = ampAt_ + 1; !loopStages && unitAt(k) == chain::ampSlot && i < loopEndAt_; ++i)
            if (const int unit = order_[static_cast<size_t>(i)]; unit < chain::cabUnit && slotPlaying(unit))
                us += slot(unit).costUs();
        return us;
    };
    // The places after stage k up to the next stage: without a split the amp's loop is already inside it.
    const auto after = [&](int k) {
        const int at = stages[static_cast<size_t>(k)];
        return at == tailPlace || (at == ampAt_ && !loopStages) ? loopEndAt_ : at + 1;
    };
    // A DSP device has no Lite to switch to, so it counts as one.
    const auto liteUnit = [&](int unit) {
        return slot(unit).costLite_.load(std::memory_order_relaxed) || slot(unit).dsp_.load(std::memory_order_relaxed) != Dsp::none;
    };
    std::array<bool, chain::circuitSlots.size() + 1> starts{};
    int groups = 0, lastStart = 0;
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
    std::array<double, chain::circuitSlots.size() + 1> costs{};
    std::array<bool, chain::circuitSlots.size() + 1> own{};
    for (int k = 0; k < count; ++k)
        costs[static_cast<size_t>(k)] = stageCost(k), own[static_cast<size_t>(k)] = stages[static_cast<size_t>(k)] != tailPlace && slot(unitAt(k)).alone();
    const auto stagesOf = [&](auto& perStage) { return std::span(perStage.data(), static_cast<size_t>(count)); };
    groups = chain::split(stagesOf(costs), stagesOf(own), blockMicros() * chain::helperShare / Calibration::factor(),
                          static_cast<size_t>(helperThreads()), stagesOf(starts));
    for (int k = 0; k < count; ++k)
        lastStart = starts[static_cast<size_t>(k)] ? k : lastStart;
    // The order places a stage's thread plays: from after the stage before it up to the stage's own.
    const auto unitsOf = [&](int k) {
        unsigned mask = 0;
        for (int i = k == 0 ? 0 : after(k - 1); i <= stages[static_cast<size_t>(k)]; ++i)
            mask |= order_[static_cast<size_t>(i)] < chain::cabUnit ? 1u << order_[static_cast<size_t>(i)] : 0u;
        return mask;
    };
    int outStage = -1;
    for (int k = 0; chainOut_ && k + 1 < count; ++k)
        outStage = stages[static_cast<size_t>(k)] != tailPlace && unitAt(k) == outUnit_ && unitsOf(k) == chainOut_ ? k : outStage;
    if ((groups < 2 && outStage < 0) || (chainOut_ && outStage < 0))
        return false;
    const int numSamples = buffer.getNumSamples(), numChannels = buffer.getNumChannels();
    auto& block = *chainBlock_;
    if (numChannels > 2 || numSamples > block.storage.getNumSamples())
        return false;
    block.samples = numSamples, block.channels = numChannels, block.split = split, block.inputGain = inputGain;
    for (int k = 0; k < count; ++k)
        block.at[static_cast<size_t>(k)] = stages[static_cast<size_t>(k)], block.after[static_cast<size_t>(k)] = after(k);
    const auto run = [&](int k, int from, int to) { playChainStage(block, k, from, to); };
    for (int k = 0; k < count; ++k) {
        block.next[static_cast<size_t>(k)].store(0, std::memory_order_relaxed);
        block.ready[static_cast<size_t>(k)].store(0, std::memory_order_relaxed);
    }
    const auto cutoff = block.cutoff = std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(blockStartNs_.load(std::memory_order_relaxed)))
        + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(cutoffShare(numSamples)));
    auto& jobs = block.jobs;
    // A stage whose worker cannot run (not started, not realtime) goes to the worker of the stage before it.
    // Spinning workers must not outnumber the free cores, or they starve the stage they wait on.
    const int freeCores = helperThreads();
    // Never waiting, a rig with a Full stage plays its Lite stages before and after the helpers' on this thread, and one
    // between two helper stages rides with the Full stage before it, so a helper holding a Lite also holds a Full stage.
    // All-Lite rigs that need helpers still give them Lite stages.
    const auto audioOwned = [&](int k) {
        const int unit = unitAt(k);
        return slotPlaying(unit) && liteUnit(unit) && (unit != chain::ampSlot || loopStages || !loopHas(order_, true)) && unit != outUnit_;
    };
    bool full = false;
    for (int k = 0; k < count; ++k)
        full = full || (slotPlaying(unitAt(k)) && !audioOwned(k));
    const bool owned = full;
    int lead = 0, end = lastStart;
    if (owned) {
        while (audioOwned(lead))
            ++lead;
        while (end > lead && audioOwned(end - 1))
            --end;
    }
    end = outStage < 0 ? end : std::min(end, outStage);
    int workers = 0;
    for (int k = lead; k < end; ++k) {
        auto& worker = stages[static_cast<size_t>(k)] == tailPlace ? chainWorkers_.back() : chainWorkers_[static_cast<size_t>(unitAt(k))];
        if (starts[static_cast<size_t>(k)] && !(owned && audioOwned(k)) && slotPlaying(unitAt(k)) && workers < freeCores
            && worker.canPost()) {
            jobs[static_cast<size_t>(workers)] = {this, &worker, workers == 0 ? lead : k, k, 0, 0, &block};
            ++workers;
        } else if (workers > 0) {
            jobs[static_cast<size_t>(workers - 1)].hi = k;
        }
    }
    if (workers == 0 && outStage < 0)
        return false;
    for (int w = 0; w < workers; ++w)
        for (int k = jobs[static_cast<size_t>(w)].lo; k <= jobs[static_cast<size_t>(w)].hi; ++k)
            jobs[static_cast<size_t>(w)].us += stageCost(k);
    // A Full drive or preamp alone on the only helper has its stand-in played here on its input, chunk by chunk, so at
    // the cutoff the block goes on with it instead of waiting for the helper's chunk. Only this thread hears the unit.
    int standIn = outStage;
    std::unique_lock<std::mutex> standInLock;
    if (outStage >= 0 && !(standInLock = std::unique_lock(slot(outUnit_).tailMutex_, std::try_to_lock)).owns_lock())
        lockMissed();
    if (const int k = jobs[0].lo; outStage < 0 && workers == 1 && k == jobs[0].hi && k + 1 < count && stages[static_cast<size_t>(k)] != tailPlace
        && unitAt(k) != chain::ampSlot && liteFallback::on.load(std::memory_order_relaxed)) {
        auto& unit = slot(unitAt(k));
        const int before = k == 0 ? 0 : after(k - 1), at = stages[static_cast<size_t>(k)];
        bool fits = unit.preampStandIn_ && !unit.powerAmpProfileActive_ && !unit.tremolo_ && unit.railFollow_.empty() && !unit.warpCorrected_
            && unit.mix_->load(std::memory_order_relaxed) >= 99.9f && (gainAt_ < before || gainAt_ > at)
            && (numChannels == 1 || *unit.parameters_.stereo <= .5f);
        for (int i = before; fits && i < at; ++i) {
            const int between = order_[static_cast<size_t>(i)];
            fits = between < chain::cabUnit && between != chain::ampSlot && !slot(between).echoDevice();
        }
        for (size_t u = 0; fits && u <= slots_.size(); ++u)
            for (size_t j = 0, feeds = u < slots_.size() ? (slots_[u] ? slots_[u]->feeds_.load(std::memory_order_relaxed) : 0u) : feeds_.load(std::memory_order_relaxed);
                 fits && j < kJacks; ++j) {
                const auto tap = feeds >> (8 * j) & 255u;
                fits = tap != 3 + static_cast<size_t>(unitAt(k)) && tap != 3 + chain::circuitSlots.size() + static_cast<size_t>(unitAt(k));
            }
        if (fits && (standInLock = std::unique_lock(unit.tailMutex_, std::try_to_lock)).owns_lock() && unit.preampStandIn_) {
            standIn = k;
            unit.takeThrowCover();
            unit.standInFlags_ = block.standIn[1];
            std::fill_n(block.standIn[1], numSamples, 0.f);
        }
    }
    block.side = split && numSamples <= sideIn_.getNumSamples() && sideActive() ? sideIn_.getArrayOfWritePointers() : nullptr;
    block.heardBy = standIn < 0 ? -1 : standIn + 1;
    pipelineChunk_ = true;
    for (int ch = 0; ch < numChannels; ++ch)
        juce::FloatVectorOperations::copy(block.plane[static_cast<size_t>(ch)], buffer.getReadPointer(ch), numSamples);
    for (int k = 0; k < lead; ++k) {
        run(k, 0, numSamples);
        block.next[static_cast<size_t>(k)].store(numSamples, std::memory_order_relaxed);
        block.ready[static_cast<size_t>(k)].store(numSamples, std::memory_order_relaxed);
    }
    for (int w = 0; w < workers; ++w) {
        jobs[static_cast<size_t>(w)].worker->place(chain::rank(std::span<const ChainJob>(jobs.data(), static_cast<size_t>(workers)), static_cast<size_t>(w)));
        jobs[static_cast<size_t>(w)].worker->post(jobs[static_cast<size_t>(w)]);
    }
    const auto lateLimit = std::chrono::nanoseconds(static_cast<long long>(PIPELINE_CHUNK * 1.0e9 / sampleRate_));
    bool tookUnclaimed = false, tookLate = false;
    // A helper's misses count blocks: the audio thread can take its stage back every chunk.
    unsigned missed = 0;
    const auto miss = [&](int late) {
        if (!(std::exchange(missed, missed | 1u << late) >> late & 1u))
            cpu_.miss(1 + late);
    };
    constexpr int outputPiece = 32;
    int outputDone = 0;
    const auto output = [&](int to) {
        for (int ch = 0; ch < numChannels; ++ch)
            juce::FloatVectorOperations::copy(buffer.getWritePointer(ch, outputDone), block.plane[static_cast<size_t>(2 * count + ch)] + outputDone, to - outputDone);
        juce::AudioBuffer<float> piece(buffer.getArrayOfWritePointers(), numChannels, outputDone, to - outputDone);
        finishOutput(piece, block.after[static_cast<size_t>(count - 1)]);
        outputDone = to;
    };
    // A held stand-in stage is out of the lanes the audio thread waits on: lo drops to it and the stand-in plays from heldAt.
    int lo = workers > 0 ? jobs[static_cast<size_t>(workers - 1)].hi + 1 : lead, heldAt = outStage < 0 ? numSamples : 0;
    for (int from = 0, to; from < numSamples; from = to) {
        to = std::min(numSamples, from + PIPELINE_CHUNK);
        auto deadline = std::chrono::steady_clock::now() + lateLimit * (from == 0 ? lo - lead : 1);
        while (lo > 0 && block.ready[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < to) {
            const auto spun = std::chrono::steady_clock::now();
            int late = workers - 1;
            while (late > 0 && jobs[static_cast<size_t>(late)].lo > lo - 1)
                --late;
            // A stage whose job and every job before it a helper has claimed is playing: it is waited for up to the cutoff.
            bool claimed = true;
            for (int w = 0; claimed && w <= late; ++w)
                claimed = jobs[static_cast<size_t>(w)].worker->claimed();
            if (std::chrono::steady_clock::now() < (claimed ? cutoff : deadline)) {
                // The finished samples' output effects instead of spinning, so they overlap a slow helper.
                if (from - outputDone >= outputPiece)
                    output(from);
                else {
                    cpuRelax();
                    CpuMeter::waitedNs() += (std::chrono::steady_clock::now() - spun).count();
                }
                continue;
            }
            auto& job = jobs[static_cast<size_t>(late)];
            if (!claimed && !job.worker->claimed()) {
                if (!job.worker->takeBack())
                    continue;
                miss(late);
                tookUnclaimed = true;
                lo = job.lo;
                if (standIn == job.lo)
                    slot(unitAt(standIn)).standInFlags_ = nullptr, standIn = block.heardBy = -1;
                deadline = std::chrono::steady_clock::now() + lateLimit;
                continue;
            }
            miss(late);
            (claimed ? tookLate : tookUnclaimed) = true;
            const int taken = block.next[static_cast<size_t>(lo - 1)].exchange(numSamples, std::memory_order_relaxed);
            // The stand-in plays the rest of the block from the last sample the helper published; it finishes its chunk unheard.
            if (lo - 1 == standIn) {
                heldAt = block.ready[static_cast<size_t>(standIn)].load(std::memory_order_acquire);
                --lo;
                continue;
            }
            // Acquire: the stage's thread finishes the chunk it holds and then never touches it again.
            const auto takeOver = std::chrono::steady_clock::now();
            while (block.ready[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < taken)
                cpuRelax();
            const auto took = std::chrono::steady_clock::now();
            waitNs_[1].fetch_add(std::max(0LL, static_cast<long long>((took - std::max(takeOver, cutoff)).count())), std::memory_order_relaxed);
            CpuMeter::waitedNs() += (took - takeOver).count();
            --lo;
            deadline = std::chrono::steady_clock::now() + lateLimit;
        }
        for (int k = standIn >= 0 ? std::min(lo, standIn) : lo; k < count; ++k)
            if (k == standIn) {
                const int fullTo = std::clamp(heldAt, from, to);
                const float gain = standIn == 0 && trimBeforeAmp_ ? inputGain : 1.f;
                for (int i = from; i < to; ++i) {
                    block.standIn[0][i] = block.plane[static_cast<size_t>(2 * standIn)][i] * gain;
                    block.standIn[2][i] = i < fullTo ? block.standIn[1][i] : 1.f;
                    for (int ch = 0; ch < numChannels; ++ch)
                        block.standIn[static_cast<size_t>(3 + ch)][i] = i < fullTo ? block.plane[static_cast<size_t>(2 * standIn + 2 + ch)][i] : 0.f;
                }
                juce::AudioBuffer<float> heard(block.standIn.data() + 3, numChannels, from, to - from);
                if (standInLock.owns_lock() && slot(unitAt(standIn)).preampStandIn_)
                    slot(unitAt(standIn)).playStandIn(heard, block.standIn[0] + from, block.standIn[2] + from, timedFallback_);
                // Its Lite is being swapped, or was swapped away, while its helper is held: the stage plays its input, as a
                // cut pedal does.
                else
                    for (int ch = 0; ch < numChannels; ++ch)
                        juce::FloatVectorOperations::copy(heard.getWritePointer(ch), block.standIn[0] + from, to - from);
            } else if (const int done = block.ready[static_cast<size_t>(k)].load(std::memory_order_relaxed); done < to) {
                run(k, done, to);
                block.ready[static_cast<size_t>(k)].store(to, std::memory_order_relaxed);
            }
    }
    output(numSamples);
    // Not joined: the stand-in's helper still inside its held chunk. It finishes it into this context, unheard; a unit
    // that reads a cable would read taps this thread rewrites meanwhile.
    const bool detach = standIn >= 0 && outStage < 0 && heldAt < numSamples
        && slot(unitAt(standIn)).feeds_.load(std::memory_order_relaxed) == 0 && jobs[0].worker->busy();
    if (detach) {
        chainOut_ = unitsOf(standIn), outUnit_ = unitAt(standIn);
        chainBlock_ = &chainBlocks_[chainBlock_ == chainBlocks_.data() ? 1 : 0];
    }
    for (int w = 0; w < workers; ++w) {
        if (detach && w == 0) {
            cpu_.publish(1 + w, numSamples * 1.0e9 / sampleRate_, numSamples * 1.0e9 / sampleRate_, 1u << outUnit_);
            continue;
        }
        jobs[static_cast<size_t>(w)].worker->takeBack();
        jobs[static_cast<size_t>(w)].worker->join();
        unsigned units = 0;
        for (int k = jobs[static_cast<size_t>(w)].lo; k <= jobs[static_cast<size_t>(w)].hi; ++k)
            units |= 1u << (stages[static_cast<size_t>(k)] == tailPlace ? chain::cabUnit : unitAt(k));
        cpu_.publish(1 + w, static_cast<double>(jobs[static_cast<size_t>(w)].busyNs), numSamples * 1.0e9 / sampleRate_, units);
        const auto budget = static_cast<float>(jobs[static_cast<size_t>(w)].us * 1.0e3 * sampleRate_ / 1.0e9 / numSamples);
        cpu_.thread[static_cast<size_t>(1 + w)].budget.store(budget, std::memory_order_relaxed);
    }
    if (standIn >= 0 && outStage < 0 && !detach)
        slot(unitAt(standIn)).standInFlags_ = nullptr;
    ++planThreadBlocks_[static_cast<size_t>(std::min(workers + 1, 7))];
    chainTakeovers_[0] += tookUnclaimed;
    chainTakeovers_[1] += tookLate;
    cpu_.active.store(1 + workers, std::memory_order_relaxed);
    pipelineChunk_ = false;
    pipelinedBlock_ = true;
    return true;
}

// The held helper has stopped: its units and their stand-in flags are this thread's again, its context free.
void LiveWDFPluginProcessor::chainBack() noexcept {
    for (size_t i = 0; i < slots_.size(); ++i)
        if (slots_[i] && chainOut_ >> i & 1u)
            slots_[i]->hostBlock_ = hostBlock_, slots_[i]->blockAt_ = 0;
    slot(outUnit_).standInFlags_ = nullptr;
    chainOut_ = 0, outUnit_ = -1;
}

void LiveWDFPluginProcessor::playChainStage(ChainBlock& block, int k, int from, int to, long long* busyNs) noexcept {
    const auto begin = std::chrono::steady_clock::now();
    const long long waited = CpuMeter::waitedNs();
    float* const* planes = block.plane.data() + 2 * k;
    for (int ch = 0; ch < block.channels; ++ch)
        juce::FloatVectorOperations::copy(planes[2 + ch] + from, (k == block.heardBy ? block.standIn[static_cast<size_t>(3 + ch)] : planes[ch]) + from, to - from);
    juce::AudioBuffer<float> chunk(planes + 2, block.channels, from, to - from);
    if (k == 0 && trimBeforeAmp_)
        chunk.applyGain(block.inputGain);
    constexpr int tailPlace = chain::unitCount;
    const int at = block.at[static_cast<size_t>(k)];
    playUnits(chunk, k == 0 ? 0 : block.after[static_cast<size_t>(k - 1)], at == tailPlace ? loopEndAt_ : at);
    if (at == ampAt_ || at == tailPlace) {
        ampPart = !block.split ? AmpPart::whole : at == ampAt_ ? AmpPart::head : AmpPart::tail;
        tailChunkEnd = to;
        const auto ampBegin = std::chrono::steady_clock::now();
        processBlock(chunk, slotMidi_);
        (at == tailPlace ? tailBusyNs_ : busyNs_) += (std::chrono::steady_clock::now() - ampBegin).count();
        ampPart = AmpPart::whole;
    } else {
        playUnits(chunk, at, at + 1);
    }
    if (busyNs)
        *busyNs += (std::chrono::steady_clock::now() - begin).count() - (CpuMeter::waitedNs() - waited);
}

void LiveWDFPluginProcessor::playChainJob(ChainJob& job) noexcept {
    const int numSamples = job.block->samples;
    for (int from = 0, to, lo = job.lo, hi = job.hi; from < numSamples && lo <= hi; from = to) {
        to = std::min(numSamples, from + PIPELINE_CHUNK);
        const auto spun = std::chrono::steady_clock::now();
        while (lo > 0 && job.block->ready[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < to) {
            if (job.block->next[static_cast<size_t>(lo)].load(std::memory_order_relaxed) != from)
                return;
            cpuRelax();
        }
        const auto ready = std::chrono::steady_clock::now();
        waitNs_[2].fetch_add(std::max(0LL, static_cast<long long>((ready - std::max(spun, job.block->cutoff)).count())), std::memory_order_relaxed);
        CpuMeter::waitedNs() += (ready - spun).count();
        if (chainStall_)
            chainStall_(lo, from, false);
        for (int k = lo; k <= hi; ++k) {
            int claim = from;
            if (!job.block->next[static_cast<size_t>(k)].compare_exchange_strong(claim, to, std::memory_order_relaxed)) {
                hi = k - 1;
                break;
            }
            if (chainStall_)
                chainStall_(k, from, true);
            playChainStage(*job.block, k, from, to, &job.busyNs);
            job.block->ready[static_cast<size_t>(k)].store(to, std::memory_order_release);
        }
    }
}

void LiveWDFPluginProcessor::partLanes() noexcept {
    if (!std::exchange(rightFollowsLeft_, false))
        return;
    if (rightEngine_ && leftEngine_)
        rightEngine_->copyStateFrom(*leftEngine_);
    svRight_ = svLeft_;
    *lightRight_ = *lightLeft_;
    *preampRight_ = *preampLeft_;
    if (throwState_.load(std::memory_order_acquire) == 2)
        *throwRight_ = *throwLeft_;
    eqRight_.follow(eqLeft_);
    halfBandOversamplerR_ = halfBandOversamplerL_;
}

LiveWDFPluginProcessor::BlockRoute LiveWDFPluginProcessor::chooseRoute(const juce::AudioBuffer<float>& buffer, bool wantStereo) const noexcept {
    BlockRoute r;
    const int numChannels = buffer.getNumChannels();
    // Stereo needs a live right engine. Mono deliberately leaves it untouched,
    // which is where the CPU saving comes from: one engine instead of two.
    // A power amp alone on its Light profile solves nothing: its input is already the signal at the cut.
    r.profileOnly = (powerAmpProfileActive_ && (ampSection_ == AmpSection::powerAmp || wholeLite_)) || dynamicsWhole_;
    r.lightOnly = r.profileOnly || preampLight_;
    r.modulationLite = (lfoEngine_ || voiceLoaded_) && liteRequested(liteSwitch_);
    // While the Lite plays or fades out, the one-core path plays both channels: one LFO drives each channel's own Lite and Full.
    // Leaving it, each channel warms up and fades in on its own core, its Lite on its own LFO.
    r.modulationPlays = (lfoEngine_ || voiceLoaded_) && (r.modulationLite || modulationLanes_[0].mix > 0. || modulationLanes_[1].mix > 0.);
    // A linked stereo unit is one engine with both lanes in it: the one-engine path plays the right channel beside the left.
    r.linked = linkOut_ >= 0 && numChannels > 1;
    // A Lite with the same input in both lanes plays one while the right one still follows the left, and the right one
    // takes the left's state once the lanes part. A loop before the power Lite may hand it two different lanes.
    r.lanesShared = wantStereo && numChannels > 1 && rightFollowsLeft_ && !r.linked && !r.modulationPlays
        && (host_ || !powerAmpProfileActive_ || (ampPart == AmpPart::whole && !loopSplit_ && !loopHas(order_, true)))
        && std::equal(buffer.getReadPointer(0), buffer.getReadPointer(0) + buffer.getNumSamples(), buffer.getReadPointer(1));
    r.processStereo = wantStereo && (rightEngine_ != nullptr || eqLight_) && !r.lightOnly && (!r.modulationPlays || (lfoRight_ && !r.modulationLite))
        && !r.linked && !r.lanesShared;
    return r;
}

void LiveWDFPluginProcessor::blendFallback(juce::AudioBuffer<float>& buffer, float* fallbackTap, float* rightTap, float* fallbackFlag,
                                           const float* standbyTap, int standbyDone, bool standIn, bool timed, bool knobsMoved) noexcept {
    const int numSamples = buffer.getNumSamples(), numChannels = buffer.getNumChannels();
    if (fallbackTap == nullptr) {
        liteAdapt_->interrupt();
        fallbackDelayed_.store(false, std::memory_order_relaxed);
        standInOffset_ = {};
        return;
    }
    float* out = buffer.getWritePointer(0);
    if (!standIn) {
        // Only the standby tap lines up with the exact output; the recorded one has not been through the down-sampler.
        const bool alone = standbyTap && fallbackPhase_ <= 0.f && fallbackHold_ == 0
            && std::all_of(fallbackFlag, fallbackFlag + numSamples, [](float flag) { return flag <= 0.f; });
        liteAdapt_->adapt(alone, !timed);
        if (knobsMoved)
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
        (host_ ? host_->cpu_ : cpu_).cut(slotIndex_, lastCutoff_);
    // A power Lite or a split amp's power section follows the rail on its own output.
    if (!powerAmpProfileActive_ && !loopSplit_)
        followRail(out, numSamples);
    // Mono keeps the right lines with the left's, so stereo switching on finds them in step.
    for (int ch = 4; !standIn && ch >= 0; --ch)
        std::copy_n(profileFallback_.getReadPointer(rightTap || ch < 3 ? ch : 2 * ch - 6) + numSamples, kFallbackCheck,
                    profileFallback_.getWritePointer(ch));
    if (numChannels > 1 && !rightTap)
        buffer.copyFrom(1, 0, buffer, 0, 0, numSamples);
}

// On Full a new throw's Lite takes over at once while unheard, and fades in when it covers a late circuit. The thread that plays the cover calls it.
void LiveWDFPluginProcessor::takeThrowCover() noexcept {
    if (int ready = 1; throwState_.compare_exchange_strong(ready, 2, std::memory_order_acquire)) {
        preampLeft_.swap(throwLeft_), preampRight_.swap(throwRight_), preampKnobs_.swap(throwKnobs_), preampAdapt_.swap(throwAdapt_);
        if (fallbackPhase_ > 0.f)
            throwFade_ = static_cast<int>(kThrowFade * sampleRate_);
        else
            throwTaken();
    }
}

// A new throw's Lite fades in over the outgoing one, both played from the same input by `play(buffer, outgoing)`.
template <typename Play>
void LiveWDFPluginProcessor::playThrowFade(juce::AudioBuffer<float>& part, Play&& play) noexcept {
    for (int at = 0, count; at < part.getNumSamples(); at += count) {
        count = throwFade_ > 0 ? std::min(part.getNumSamples() - at, static_cast<int>(throwOld_[0].size())) : part.getNumSamples() - at;
        juce::AudioBuffer<float> now(part.getArrayOfWritePointers(), part.getNumChannels(), at, count);
        float* lanes[] = {throwOld_[0].data(), throwOld_[1].data()};
        juce::AudioBuffer<float> old(lanes, std::min(now.getNumChannels(), 2), throwFade_ > 0 ? count : 0);
        for (int ch = 0; ch < old.getNumChannels(); ++ch)
            old.copyFrom(ch, 0, now, ch, 0, old.getNumSamples());
        play(now, false);
        if (old.getNumSamples() == 0)
            continue;
        play(old, true);
        const float fade = static_cast<float>(kThrowFade * sampleRate_);
        for (int ch = 0; ch < old.getNumChannels(); ++ch)
            for (int i = 0; i < count; ++i)
                now.getWritePointer(ch)[i] = old.getSample(ch, i)
                    + (now.getSample(ch, i) - old.getSample(ch, i)) * (1.f - static_cast<float>(std::max(throwFade_ - i, 0)) / fade);
        if ((throwFade_ -= count) <= 0)
            throwTaken();
    }
}

// The chain's audio thread plays a helper unit's stand-in on the unit's own input and blends what the helper has
// published, so a late helper is never waited for: the samples it has not published are misses.
void LiveWDFPluginProcessor::playStandIn(juce::AudioBuffer<float>& heard, float* lite, float* flag, bool timed) noexcept {
    const int numSamples = heard.getNumSamples();
    for (int i = 0; i < numSamples; ++i) {
        standInDelay_.pushSample(0, lite[i]);
        lite[i] = standInDelay_.popSample(0);
    }
    const bool alone = fallbackPhase_ <= 0.f && fallbackHold_ == 0 && std::all_of(flag, flag + numSamples, [](float f) { return f <= 0.f; });
    preampAdapt_->adapt(alone, !timed);
    if (standInRestore_.exchange(false, std::memory_order_relaxed))
        preampAdapt_->restore();
    juce::AudioBuffer<float> lane(&lite, 1, numSamples);
    lane.applyGain(standInScales_[0].load(std::memory_order_relaxed));
    playThrowFade(lane, [&](auto& now, bool old) {
        playLayers(old ? *throwAdapt_ : *preampAdapt_, old ? *throwRight_ : *preampRight_, old ? throwKnobs_ : preampKnobs_, now, false);
    });
    const float outScale = standInScales_[1].load(std::memory_order_relaxed);
    lane.applyGain(outScale);
    preampAdapt_->learn(heard.getReadPointer(0), numSamples, alone, 1.f / outScale);
    blendFallback(heard, lite, nullptr, flag, nullptr, 0, true, timed, false);
    const float gain = standInScales_[2].load(std::memory_order_relaxed);
    for (int ch = 0; ch < heard.getNumChannels(); ++ch)
        for (float& sample : std::span(heard.getWritePointer(ch), static_cast<size_t>(numSamples)))
            sample = std::isfinite(sample * gain) ? sample * gain : 0.f;
}

void LiveWDFPluginProcessor::playCutRest(juce::AudioBuffer<float>& buffer, int at) noexcept {
    const int numSamples = buffer.getNumSamples(), numChannels = buffer.getNumChannels();
    // The rest of a cut block plays the unit's input, times the gain it last applied for a compressor or gate, eased in
    // from its last played sample over the fallback's fade in. Its circuit skipped those samples, so it fades back in over the
    // fallback's fade-out while its state catches up on the real signal.
    const int fade = static_cast<int>(kFallbackFadeOut * sampleRate_);
    const std::string_view kind = chain::circuitSlots[static_cast<size_t>(kind_.load(std::memory_order_relaxed))].id;
    const bool dynamics = !dynamicsCover_ && (kind == "compressor" || kind == "gate");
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
    const int easing = static_cast<int>(kFallbackFadeIn * sampleRate_), eased = cutFade_ > 0 ? cutEased_ : easing;
    const auto left = [&](int past) { return std::max(0.f, 1.f - static_cast<float>(past + 1) / static_cast<float>(easing)); };
    for (int ch = 0, fading = cutFade_; ch < std::min(numChannels, cutInput_.getNumChannels()); ++ch) {
        float* out = buffer.getWritePointer(ch);
        const float* in = cutInput_.getReadPointer(ch);
        cutFade_ = fading;
        auto& offset = cutOffset_[static_cast<size_t>(ch)];
        for (int i = 0; i < at && cutFade_ > 0; ++i, --cutFade_)
            out[i] += static_cast<float>(cutFade_) / fade * (gain * in[i] + offset * left(eased + i) - out[i]);
        if (!carried && at < numSamples)
            offset = at > 0 ? out[at - 1] - gain * in[at - 1] : cutEnd_[static_cast<size_t>(ch)] - gain * in[0];
        for (int i = at; i < numSamples; ++i)
            out[i] = gain * in[i] + offset * left((carried ? eased : 0) + i - at);
        cutEnd_[static_cast<size_t>(ch)] = out[numSamples - 1];
    }
    cutEased_ = std::min((carried || at == numSamples ? eased : -at) + numSamples, easing);
    cutFade_ = at < numSamples ? fade : cutFade_;
    cutSamples_ += numSamples - at;
    if (at < numSamples)
        (host_ ? host_->cpu_ : cpu_).cut(slotIndex_, lastCutoff_);
}

void LiveWDFPluginProcessor::blendStandbyLite(float* standbyTap, const float* lite, int standbyDone, int numSamples) noexcept {
    if (preampLeft_->loaded()) {
        // A standby that runs out of time hands the power Lite's input to the preamp Lite, switch positions or not, as a
        // late exact amp hands its output over: faded, held while the standby catches up unheard, faded back.
        const int fadeIn = std::min(standbyDone, static_cast<int>(kFallbackFadeIn * sampleRate_));
        for (int i = 0; i < numSamples; ++i) {
            standbyLiteHold_ = i >= standbyDone ? static_cast<int>(kFallbackHold * sampleRate_) : std::max(standbyLiteHold_ - 1, 0);
            standbyLitePhase_ = standbyLiteHold_ > 0 ? 1.f : std::max(standbyLitePhase_ - static_cast<float>(1. / (kFallbackFadeOut * sampleRate_)), 0.f);
            const float in = standbyDone < numSamples ? std::clamp((i - standbyDone + fadeIn + 1.f) / (fadeIn + 1.f), 0.f, 1.f) : 0.f;
            standbyTap[i] += std::max(in, standbyLitePhase_) * (lite[i] - standbyTap[i]);
        }
        liteChainBlocks_ += standbyDone < numSamples;
    }
    if (tremolo_ && !tremolo_->power)
        tremolo_->process(&standbyTap, 1, numSamples);
}

bool LiveWDFPluginProcessor::sideActive() noexcept {
    int state = sideState_.load(std::memory_order_acquire);
    if (state == 9)
        sideState_.compare_exchange_strong(state, 3, std::memory_order_release);
    return state != 0 && state != 3 && state != 9 && side_;
}

bool LiveWDFPluginProcessor::takeSideInput(const juce::AudioBuffer<float>& buffer) noexcept {
    // The head can already be on the next chunk when the tail mixes this one.
    if (!host_ && ampPart == AmpPart::head) {
        if (auto side = chainBlock_->side)
            for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                juce::FloatVectorOperations::copy(side[ch] + tailChunkEnd - buffer.getNumSamples(), buffer.getReadPointer(ch), buffer.getNumSamples());
        return false;
    }
    if (!sideActive() || buffer.getNumSamples() > sideIn_.getNumSamples())
        return false;
    for (int ch = 0; ch < std::min(buffer.getNumChannels(), 2); ++ch)
        sideIn_.copyFrom(ch, 0, buffer, ch, 0, buffer.getNumSamples());
    return true;
}

// The Lites beside a switch play its input as the Lite-only path does, in step with the main path's fallback delay, and
// the mix moves to whichever side the switch has reached.
void LiveWDFPluginProcessor::playSide(juce::AudioBuffer<float>& buffer, bool wantStereo, double inGain, double outputScale, bool matchOutput) noexcept {
    auto& s = *side_;
    const int numSamples = buffer.getNumSamples(), lanes = std::min(buffer.getNumChannels(), 2);
    const bool tail = !host_ && ampPart == AmpPart::tail;
    juce::AudioBuffer<float> lite(tail ? chainBlock_->side : sideIn_.getArrayOfWritePointers(), lanes, tail ? tailChunkEnd - numSamples : 0, numSamples);
    if (s.preampOn) {
        lite.applyGain(static_cast<float>(inGain));
        playLayers(*s.preamp, *s.preampRight, s.preampKnobs, lite, wantStereo);
        lite.applyGain(static_cast<float>(matchOutput ? 1. / s.trim : s.volts * outputScale));
    }
    if (s.whole)
        lite.applyGain(static_cast<float>(inGain));
    if (s.lightOn)
        playLayers(*s.light, *s.lightRight, s.lightKnobs, lite, wantStereo);
    // A Lite heard while Full is tried keeps its own timing, so a dropped try plays exactly the Lite; it takes Full's
    // fallback delay once Full goes over.
    const bool delayed = sideState_.load(std::memory_order_relaxed) != 1 && (fallbackDelayed_.load(std::memory_order_relaxed)
        || (loopSplit_ && slots_[chain::ampSlot]->fallbackDelayed_.load(std::memory_order_relaxed)));
    for (int c = 0; delayed && !sideDelayed_ && c < lanes; ++c)
        sideTail_[static_cast<size_t>(c)].fill(lite.getSample(c, 0));
    sideDelayed_ = delayed;
    for (int c = 0; delayed && c < lanes; ++c)
        for (int i = 0, at = sideTailAt_; i < numSamples; ++i, at = (at + 1) % kFallbackCheck)
            lite.getWritePointer(c)[i] = std::exchange(sideTail_[static_cast<size_t>(c)][static_cast<size_t>(at)], lite.getSample(c, i));
    sideTailAt_ = (sideTailAt_ + numSamples) % kFallbackCheck;
    fadeSide(buffer, lite);
}

// Moves the mix between the main path and the one beside it to where the switch is, equal gain, and steps the switch on.
void LiveWDFPluginProcessor::fadeSide(juce::AudioBuffer<float>& buffer, const juce::AudioBuffer<float>& other) noexcept {
    const int numSamples = buffer.getNumSamples(), state = sideState_.load(std::memory_order_relaxed), left = sideLeft_.load(std::memory_order_relaxed);
    const float target = state == 1 || (state >= 5 && state <= 7) ? 1.f : 0.f, step = static_cast<float>(1. / (kFallbackFadeOut * sampleRate_));
    float mix = sideMix_;
    for (int c = 0; c < std::min(buffer.getNumChannels(), other.getNumChannels()); ++c) {
        float* out = buffer.getWritePointer(c);
        const float* in = other.getReadPointer(c);
        mix = sideMix_;
        for (int i = 0; i < numSamples; ++i) {
            mix = target > mix ? std::min(mix + step, 1.f) : std::max(mix - step, 0.f);
            out[i] += (.5f - .5f * std::cos(juce::MathConstants<float>::pi * mix)) * (in[i] - out[i]);
        }
    }
    sideMix_ = mix;
    sideLeft_.store(std::max(left - numSamples, 0), std::memory_order_relaxed);
    const bool over = left <= numSamples;
    if (int from = state; (state == 4 && over && !sideFull_) || (state == 5 && mix >= 1.f) || (state == 7 && over) || (state == 2 && mix <= 0.f))
        sideState_.compare_exchange_strong(from, state == 4 ? 5 : state == 5 ? 6 : state == 7 ? 2 : 3, std::memory_order_release);
}

// A slot switching in a rig plays a copy of itself loaded the other way beside it: unheard on the same input for the
// window, then heard while the slot reloads and warms up under it, then the slot fades back and the copy goes.
void LiveWDFPluginProcessor::playWithCopy(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi) noexcept {
    int state = sideState_.load(std::memory_order_acquire);
    const int numSamples = buffer.getNumSamples(), lanes = buffer.getNumChannels();
    if (state == 9)
        sideState_.compare_exchange_strong(state, 3, std::memory_order_release);
    if (state == 0 || state == 3 || state == 9 || !copy_ || numSamples > sideIn_.getNumSamples() || lanes > 2)
        return processBlock(buffer, midi);
    juce::AudioBuffer<float> other(sideIn_.getArrayOfWritePointers(), lanes, numSamples);
    for (int ch = 0; ch < lanes; ++ch)
        other.copyFrom(ch, 0, buffer, ch, 0, numSamples);
    auto& copy = *copy_;
    copy.hostBlock_ = hostBlock_, copy.blockAt_ = blockAt_, copy.feed_ = feed_, copy.send_ = nullptr;
    // The heard one plays first, so the unheard one is what runs out of time.
    if (sideMix_ >= .5f)
        copy.processBlock(other, midi), processBlock(buffer, midi);
    else
        processBlock(buffer, midi), copy.processBlock(other, midi);
    fadeSide(buffer, other);
}

void LiveWDFPluginProcessor::publishProbes(const OutputSample& last, int outIdx) noexcept {
    // From the last processed sample. **Do not step again here.** An extra step advances the engine's state and
    // makes the probe readout a different circuit from the one just heard.
    std::unique_lock<std::mutex> lock(probeMutex_, std::try_to_lock);
    for (size_t i = 0; lock.owns_lock() && i < probeNodes_.size(); ++i) {
        const auto node = static_cast<size_t>(probeNodes_[i].second);
        if (last.nodes != nullptr && node < last.nodes->size())
            probeVoltages_[i] = (*last.nodes)[node];
        else if (probeNodes_[i].second == outIdx)
            probeVoltages_[i] = last.volts;
    }
}

// A block's solve: the state its per-sample steps share, filled in by processBlock as it settles it. In stereo the two
// lanes run on two threads at once, each on its own fields.
struct LiveWDFPluginProcessor::ChunkRun {
    using clk = std::chrono::steady_clock;
    LiveWDFPluginProcessor& p;
    const BlockSetup& setup;
    const int numSamples;
    double targetPad = 1., paddedInputScale = 0., makeup = 1.;
    bool padSettled = false;
    const StepSettings settings{setup.inIdx, p.outNodeIndex_, setup.solveTolerance};
    const int color = p.lfoColorGroup_ < 0 ? 0 : p.switchGroupStates_[static_cast<size_t>(p.lfoColorGroup_)];
    // Set by the one-core path when stereo plays the modulation Lite: the right channel's samples, played in place.
    float* rightLite = nullptr;
    int rightAt = 0;
    size_t voiceAt = 0, sharedPlayed = 0;
    OutputSample lastLeft{};
    bool modulationStandIn = false, standIn = false, fallback = false, rejected = false, unitCut = false;
    // A cut in either lane's warm-up or fade cuts both, so neither plays Full past the cutoff while the other has its Lite.
    std::atomic<bool> fadeCut = false;
    bool& missed = p.fallbackMissed_;
    float *fallbackTap = nullptr, *fallbackFlag = nullptr, *standbyTap = nullptr, *leftData = nullptr, *rightData = nullptr;
    const double tapScale = 1. / (setup.matchOutput ? p.powerAmpCutVolts_[setup.compiledPreview ? 1 : 0]
                                                    : wdf::LiveWDFDocument::kChainVoltsPerFullScale);
    const double tapDcAlpha = 10. * juce::MathConstants<double>::pi / p.sampleRate_;
    double tapVolts = 0., tapSum = 0., shadowVolts = 0., linkedRight = 0.;
    int tapSteps = 0, blockDone = 0, unitSteps = 0, cutStep = -1, chunkFrom = 0;
    const int stepsPerSample = p.useHalfBand_ || setup.activeOversampler ? p.currentOversamplingFactor_ : 1;
    const int oversampling = !p.useHalfBand_ && setup.activeOversampler ? p.currentOversamplingFactor_ : 1;
    clk::time_point blockStart{}, lastTap = setup.solveStart, fadeCutoff = clk::time_point::max();
    std::chrono::duration<double> fallbackBudget{};
    float *rightFlag = nullptr, *rightShadowTap = nullptr;
    // What the right lane writes, on its own cache line: the left lane writes its fields on the other core at the same time.
    alignas(64) clk::time_point rightLastTap = setup.solveStart;
    double rightHeld = 0., rightShadow = 0.;
    long long rightAcSample = 0;
    int rightSteps = 0, rightMissAt = numSamples;
    bool rightRejected = false;
    std::atomic<bool> rightFadeCut = false;

    void retryPaddedPreview() {
        if (p.leftEngine_) p.leftEngine_->retryBipolarPreviewAfterAttenuation();
        if (p.rightEngine_) p.rightEngine_->retryBipolarPreviewAfterAttenuation();
    }
    bool advanceControls(bool applyToEngines) {
        const bool potsDue = p.advanceLivePots();
        if (potsDue && applyToEngines)
            p.applyLiveControlsToEngines(true, false);
        padSettled = false;
        if (p.previewPadGain_.isSmoothing()) {
            const double gain = p.previewPadGain_.getNextValue();
            paddedInputScale = setup.inputScale * gain;
            makeup = 1. / gain;
            padSettled = !p.previewPadGain_.isSmoothing() && targetPad < 1.;
            if (padSettled && applyToEngines)
                retryPaddedPreview();
        }
        return potsDue;
    }
    // Nothing in the engine steps while an EQ Lite plays alone, so its layers take the samples a chunk at a time.
    bool eqAlone() const {
        return p.eqLight_ && !p.useHalfBand_ && oversampling == 1 && !setup.route.linked && !setup.route.modulationPlays && !fallbackTap && !rightFlag && !rightShadowTap;
    }
    // With no control moving either, one scale does for the block and stereo's lanes play together; returns where it stopped.
    int playStillEq(int from, int to, float& peak) {
        const bool both = setup.route.processStereo, still = !p.potsMoving_ && !p.previewPadGain_.isSmoothing() && eqAlone();
        const double scale = paddedInputScale, gainMakeup = makeup;
        const float outputScale = setup.outputScale;
        for (int n = 0; still && from < to && (n = p.eqLeft_.ready(to - from)) > 0 && (!both || (n = p.eqRight_.ready(n)) > 0); from += n) {
            std::array<std::array<double, EqLight::chunk>, 2> volts;
            for (size_t lane = 0; lane <= static_cast<size_t>(both); ++lane)
                for (int i = 0; i < n; ++i)
                    volts[lane][static_cast<size_t>(i)] = (lane ? rightData : leftData)[from + i] * scale;
            if (both)
                p.eqLeft_.playBoth(volts[0].data(), p.eqRight_, volts[1].data(), n);
            else
                p.eqLeft_.play(volts[0].data(), n);
            for (size_t lane = 0; lane <= static_cast<size_t>(both); ++lane) {
                float* const out = (lane ? rightData : leftData) + from;
                for (int i = 0; i < n; ++i)
                    out[i] = static_cast<float>(compensate(volts[lane][static_cast<size_t>(i)], gainMakeup)) * outputScale;
                const auto range = juce::FloatVectorOperations::findMinAndMax(out, n);
                peak = std::max({peak, -range.getStart(), range.getEnd()});
            }
            lastLeft = {volts[0][static_cast<size_t>(n - 1)], nullptr};
        }
        return from;
    }
    // Only amplify the signal above the circuit's quiescent output voltage.
    double compensate(double volts, double gainMakeup) const {
        return gainMakeup == 1. ? volts : p.previewPadOutputBias_ + (volts - p.previewPadOutputBias_) * gainMakeup;
    }
    void followFull(const wdf::Engine& full, wdf::Engine& lfo) {
        for (const auto& [shadow, at] : p.lfoCaps_)
            lfo.setCapacitorState(shadow, full.getCapacitorState(at));
        for (const auto& [shadow, at] : p.lfoOpAmps_)
            lfo.opAmpPole(shadow) = full.opAmpPole(at);
    }
    void handBack(wdf::Engine& full, wdf::Engine& lfo) {
        (&full == p.rightEngine_.get() ? p.bbdRight_ : p.bbd_).exchange(full, false);
        for (const auto& [shadow, at] : p.lfoCaps_)
            full.setCapacitorState(at, lfo.getCapacitorState(shadow));
        for (const auto& [shadow, at] : p.lfoOpAmps_)
            full.opAmpPole(at) = lfo.opAmpPole(shadow);
    }
    // An LFO the document draws with AC sources counts the full engine's samples, so the cut keeps its phase.
    double stepLfo(bool right = false) {
        auto& sources = right ? p.lfoSourcesRight_ : p.lfoSources_;
        for (const auto& ac : p.lfoAc_)
            sources[static_cast<size_t>(ac.index)] = wdf::sourceValueAt(p.lfoBaseSources_[static_cast<size_t>(ac.index)], ac.ac, ac.freq,
                                                                        p.acSampleRate_, (right ? rightAcSample : p.acSampleCounter_) - 1);
        return (right ? p.lfoRight_ : p.lfoEngine_)->step(sources, wdf::Engine::kDefaultMaxIterations, setup.solveTolerance)[static_cast<size_t>(p.lfoOut_)];
    }
    // A lane's stand-in, one LFO and one delay line per lane: it takes Full's line when it starts, reads Full's LFO while
    // Full is in time, steps its own LFO from Full's state through a miss and hands both back, so neither the sweep nor
    // the echoes jump.
    void shadowBefore(wdf::Engine& full, bool right, bool miss, double x) {
        auto& lfo = right ? *p.lfoRight_ : *p.lfoEngine_;
        if (auto& bbd = right ? p.bbdRight_ : p.bbd_; !std::exchange(right ? p.shadowStartedRight_ : p.shadowStarted_, true)) {
            bbd.settle();
            bbd.exchange(full, true);
        }
        const bool paused = std::exchange(p.modulationLanes_[right].paused, miss);
        if (paused && !miss)
            handBack(full, lfo);
        if (!miss)
            return;
        if (!paused)
            followFull(full, lfo);
        (right ? rightShadow : shadowVolts) = playModulationLite(x, stepLfo(right), right);
    }
    void shadowAfter(const wdf::Engine& full, const OutputSample& result, bool right, double x) {
        // An aborted step keeps Full's previous state, so the shadow takes over from it on this very sample.
        const bool read = result.nodes && !full.lastAborted();
        if (!read)
            followFull(full, right ? *p.lfoRight_ : *p.lfoEngine_);
        p.modulationLanes_[right].paused = full.lastAborted();
        (right ? rightShadow : shadowVolts) = playModulationLite(x, read ? (*result.nodes)[static_cast<size_t>(p.lfoFullOut_)] : stepLfo(right), right);
    }
    double playModulationLite(double x, double control, bool right = false) {
        if (auto& bbd = right ? p.bbdRight_ : p.bbd_; bbd.loaded())
            return bbd.process(x, control);
        auto& lite = right ? p.modulationRight_ : p.modulation_;
        // From rest a Lite clicks on a signal already playing, so it first runs up to this sample unheard.
        constexpr int runUp = 128;
        for (int i = std::exchange(p.modulationLanes_[right].cold, false) ? 1 : runUp; i < runUp; ++i)
            lite.process(x * i / runUp, control, color);
        return lite.process(x, control, color) * p.engineOutputFullScaleVolts_;
    }
    OutputSample solve(wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
        const auto& route = setup.route;
        if (!route.modulationPlays)
            return p.exactStep(engine, sources, sample * scale, settings);
        const bool lane = &engine == p.rightEngine_.get();
        auto& mix = p.modulationLanes_[lane].mix;
        wdf::Engine* right = rightLite ? p.rightEngine_.get() : nullptr;
        // Leaving Lite, the paused full engine first runs unheard for two seconds of solved samples: its stale states take
        // that long to settle at Rate max with Color on. Past a cutoff the Lite plays the rest of the block and Full picks up
        // in the next one. A fade it cuts goes back towards the Lite from Full's last sample and holds there like a late
        // block's fallback while Full catches up unheard; the fade itself only moves on solved samples, so cuts cannot stall it,
        // and once it is through only the normal fallback covers late blocks.
        const int warmSamples = static_cast<int>(2. * p.sampleRate_);
        int& warm = p.modulationLanes_[lane].warm;
        const bool warming = !route.modulationLite && mix >= 1. && warm < warmSamples;
        auto& resume = p.modulationLanes_[lane].resume;
        auto& laneCut = lane ? rightFadeCut : fadeCut;
        if (!laneCut.load(std::memory_order_relaxed) && ((lane ? fadeCut : rightFadeCut).load(std::memory_order_relaxed)
            || (!route.modulationLite && mix > 0. && ((fadeCutoff != clk::time_point::max() && clk::now() > fadeCutoff)
                || (p.forcedAbort_ && p.forcedAbort_(blockDone + ((lane ? rightSteps : unitSteps) - 1) / stepsPerSample))))))
            laneCut.store(true, std::memory_order_relaxed);
        const bool cut = laneCut.load(std::memory_order_relaxed);
        warm = route.modulationLite ? 0 : warm + (warming && !cut);
        // Lite and Full cross-fade over the fit's lead-in: the out biquad's highpass is slow, so a shorter fade steps.
        constexpr double modulationStep = 1. / 8192.;
        int& hold = p.modulationLanes_[lane].hold;
        if (!warming) {
            hold = cut ? static_cast<int>(kFallbackHold * p.sampleRate_) : std::max(hold - 1, 0);
            if (!cut)
                resume = std::clamp(resume + (route.modulationLite || warm < warmSamples ? modulationStep : -modulationStep), 0., 1.);
            mix = hold > 0 ? std::min(mix + 1. / (kFallbackFadeIn * p.sampleRate_), 1.)
                           : std::max(mix - 1. / (kFallbackFadeOut * p.sampleRate_), resume);
        }
        const bool runFull = (mix < 1. || warming || hold > 0) && !cut;
        if (runFull && std::exchange(p.modulationLanes_[lane].paused, false))
            for (auto* full : {&engine, right})
                if (full != nullptr)
                    handBack(*full, lane ? *p.lfoRight_ : *p.lfoEngine_);
        const double control = p.lfoEngine_ ? stepLfo(lane) : 0.;
        // The shared part's Lite hears a knob's ramp as the engine would, so it plays ahead only while the knobs stand still.
        if (setup.voicePlays && p.voices_ && p.voices_->whole() && voiceAt == sharedPlayed) {
            const int n = p.potsMoving_ ? 1 : numSamples - static_cast<int>(voiceAt);
            p.voices_->playShared(p.midiCv_, p.voiceVolts_.data(), static_cast<int>(voiceAt), n);
            sharedPlayed += static_cast<size_t>(n);
        }
        const double lite = p.voiceLoaded_ ? (setup.voicePlays ? p.voiceVolts_[voiceAt++] : 0.)
            : mix <= 0. ? 0. : playModulationLite(sample * scale / setup.presetInput, control, lane);
        if (right != nullptr) {
            float& out = rightLite[rightAt++];
            const double in = out;
            double volts = mix <= 0. ? 0. : playModulationLite(in * scale / setup.presetInput, control, true);
            auto& held = p.modulationLanes_[1].held;
            if (runFull) {
                std::ranges::copy(sources, p.svRight_.begin());
                held = p.exactStep(*right, p.svRight_, in * scale, settings).volts;
            }
            volts = held + mix * (volts - held);
            out = static_cast<float>(compensate(volts, makeup)) * setup.outputScale;
        }
        auto& held = p.modulationLanes_[lane].held;
        if (!runFull) {
            p.modulationLanes_[lane].paused = true;
            return {held + mix * (lite - held), nullptr};
        }
        auto result = p.exactStep(engine, sources, sample * scale, settings);
        held = result.volts;
        result.volts += mix * (lite - result.volts);
        return result;
    }
    // With every voice idle and no control moving, the part they share holds the volts it settled at.
    OutputSample solveShared(wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
        const bool sounding = p.voices_->sounding() > 0 || p.lfoEngine_ // a chorus keeps its sweep going
            || (setup.route.modulationPlays && p.modulationLanes_[0].mix != (setup.route.modulationLite ? 1. : 0.)); // or fading between the two
        if (p.sharedQuiet_ >= kSettleSeconds * p.acSampleRate_ && !sounding) {
            sharedPlayed = std::max(sharedPlayed, ++voiceAt);
            return {p.sharedRest_, nullptr};
        }
        const auto result = solve(engine, sources, sample, scale);
        if (setup.inIdx >= 0 || sounding || std::abs(result.volts - p.sharedRest_) >= kQuietVolts)
            p.sharedQuiet_ = 0, p.sharedRest_ = result.volts;
        else
            ++p.sharedQuiet_;
        return result;
    }
    // The left lane. The Lite stands in for the rest of a late block, so the exact circuit holds its state until the next one.
    OutputSample solveLeft(wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
        const bool shadow = fallback && modulationStandIn && p.lfoEngine_;
        if (shadow)
            shadowBefore(engine, false, missed, sample * scale / setup.presetInput);
        if (const int step = unitSteps++; unitCut && p.forcedAbort_ && p.forcedAbort_(blockDone + step / stepsPerSample))
            for (auto* aborted : {&engine, p.lfoEngine_.get()})
                if (aborted)
                    aborted->setDeadline(clk::time_point::min());
        if ((missed && (standIn || standbyTap)) || (cutStep >= 0 && !setup.route.modulationPlays))
            return {lastLeft.volts, nullptr};
        const auto result = p.voices_ && !setup.route.processStereo && !setup.route.linked && !rightLite ? solveShared(engine, sources, sample, scale)
                                                                                                        : solve(engine, sources, sample, scale);
        if (shadow)
            shadowAfter(engine, result, false, sample * scale / setup.presetInput);
        // A modulation Lite only counts its cut: it plays on with its sweep held where the cutoff stopped its LFO.
        if (unitCut && cutStep < 0 && ((result.nodes && engine.lastAborted()) || (p.lfoEngine_ && p.lfoEngine_->lastAborted())))
            cutStep = unitSteps - 1;
        return result;
    }
    // The right lane is timed as the left is: a rejected state flags its sample, and an abort, a forced abort or a
    // finish predicted past the budget holds it for the rest of the block. Its own Lite covers both.
    OutputSample solveRight(wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
        const int s = rightSteps++ / stepsPerSample;
        if (rightShadowTap)
            shadowBefore(engine, true, rightMissAt < numSamples, sample * scale / setup.presetInput);
        if (rightMissAt < numSamples)
            return {rightHeld, nullptr};
        const auto result = solve(engine, sources, sample, scale);
        if (rightShadowTap)
            shadowAfter(engine, result, true, sample * scale / setup.presetInput);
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
        if (p.forcedAbort_ && p.forcedAbort_(blockDone + s + 1))
            rightMissAt = std::min(rightMissAt, s + 1);
        if (p.forcedFallback_)
            return result;
        const auto now = clk::now();
        if (rightMissAt == numSamples)
            p.rightSampleCost_ += (std::chrono::duration<double>(now - rightLastTap).count() - p.rightSampleCost_) / 4096.;
        rightLastTap = now;
        if ((s + 1) % kFallbackCheck == 0 && now - blockStart + std::chrono::duration<double>(p.rightSampleCost_ * kFallbackCheck) > fallbackBudget)
            rightMissAt = std::min(rightMissAt, s + 1);
        return result;
    }
    void watchTap(const wdf::Engine& engine, const OutputSample& result) {
        if (result.nodes) {
            if (!standIn)
                tapVolts = (*result.nodes)[static_cast<size_t>(p.powerAmpTapIndex_)];
            rejected |= engine.lastStateRejected();
            missed |= engine.lastAborted();
        }
        tapSum += tapVolts;
        ++tapSteps;
    }
    // The real power stage loads the cut to its own DC, so only the swing goes to the profile.
    void recordTap(int s, double gainMakeup) {
        const double volts = tapSum / std::max(tapSteps, 1);
        if (std::isnan(p.fallbackTapDc_))
            p.fallbackTapDc_ = volts;
        p.fallbackTapDc_ += tapDcAlpha * (volts - p.fallbackTapDc_);
        if (!standIn)
            fallbackTap[s] = static_cast<float>((volts - p.fallbackTapDc_) * gainMakeup * tapScale);
        else if (modulationStandIn)
            fallbackTap[s] = static_cast<float>(compensate(setup.voicePlays ? p.voiceVolts_[static_cast<size_t>(s)] : shadowVolts, gainMakeup))
                * setup.outputScale;
        fallbackFlag[s] = rejected || missed ? 1.f : 0.f;
        if (p.tremolo_ && lastLeft.nodes)
            p.tremolo_->follow(s, *lastLeft.nodes);
        tapSum = 0.;
        tapSteps = 0;
        rejected = false;
        if (p.forcedAbort_ && (standIn || standbyTap) && p.forcedAbort_(blockDone + s + 1))
            p.leftEngine_->setDeadline(clk::time_point::min());
        if (p.forcedFallback_) {
            missed |= p.forcedFallback_(blockDone + s + 1);
            return;
        }
        if (p.isNonRealtime())
            return;
        // A miss waits until the next few samples would not fit: a stand-in held from its first check on would only
        // ever time the costlier first samples of a block and never come back.
        const auto now = clk::now();
        if (!missed)
            p.fallbackSampleCost_ += (std::chrono::duration<double>(now - lastTap).count() - p.fallbackSampleCost_) / 4096.;
        lastTap = now;
        const auto finish = now - blockStart + std::chrono::duration<double>(p.fallbackSampleCost_ * kFallbackCheck);
        if ((standIn || standbyTap) && (s + 1) % kFallbackCheck == 0)
            missed |= finish > fallbackBudget;
    }
    // One lane over host samples [from, to): mono advances the controls before each host sample, stereo replays them.
    float runChannel(bool right, int from, int to) {
        auto* const engine = right ? p.rightEngine_.get() : p.leftEngine_.get(); // none beside an EQ Lite chosen by hand
        auto& sources = right ? p.svRight_ : p.svLeft_;
        long long& acSample = right ? rightAcSample : p.acSampleCounter_;
        float* data = right ? rightData : leftData;
        const bool linked = setup.route.linked && !right;
        float peak = 0.0f;
        double scale = paddedInputScale, gainMakeup = makeup;
        const auto controls = [&](int at) {
            if (!setup.route.processStereo) {
                advanceControls(true);
                scale = paddedInputScale;
                gainMakeup = makeup;
                return;
            }
            const auto& step = p.controlLog_[static_cast<size_t>(at - chunkFrom)];
            if (engine)
                p.replayStep(*engine, right ? p.rightPotMoves_ : p.potMoves_, right ? p.rightVarResMoves_ : p.varResMoves_,
                             right ? p.rightResistorMoves_ : p.resistorMoves_, step, p.potLog_);
            scale = step.scale;
            gainMakeup = step.makeup;
        };
        const auto solveAt = [&](int at, double railAt, double linkIn, double x) {
            if (!p.acSources_.empty()) {
                for (const auto& ac : p.acSources_)
                    if (ac.index >= 0 && ac.index < static_cast<int>(sources.size()))
                        sources[static_cast<size_t>(ac.index)] = wdf::sourceValueAt(
                            p.baseSourceValues_[static_cast<size_t>(ac.index)], ac.ac, ac.freq, p.acSampleRate_, acSample);
                ++acSample;
            }
            for (size_t j = 0; j < setup.cabledCount; ++j)
                sources[setup.cabled[j].first] = setup.cabled[j].second[at] * scale;
            for (const auto& port : setup.cvPorts)
                sources[port.source] = port.buffer[static_cast<size_t>(at)];
            if (setup.playsCv && engine) {
                const double by = *p.velocityCutoff_ / 100. * p.midiCv_.loudness()[at];
                p.openCutoff_[right](*engine, by);
                // An idle right engine follows, as a settled plan is prepared only for two alike.
                if (!setup.route.processStereo && p.rightEngine_)
                    p.openCutoff_[1](*p.rightEngine_, by);
            }
            // A rail stepping once a block would click through the plate loads, so it ramps to the newest estimate over the block.
            if (p.powerAmpProfileActive_)
                for (const auto& rail : p.railFollow_)
                    sources[rail.source] = rail.from + (rail.volts - rail.from) * railAt;
            if (linked)
                sources[static_cast<size_t>(p.linkIn_)] = linkIn;
            const auto result = right ? solveRight(*engine, sources, x, scale) : solveLeft(*engine, sources, x, scale);
            if (right)
                return result;
            lastLeft = result;
            if (p.voices_ && result.nodes)
                p.voices_->record(at, *result.nodes);
            // The send jack's voltage in the input's units, as the next device takes a signal.
            if (p.send_ && p.sendNode_ >= 0 && result.nodes) {
                const double volts = (*result.nodes)[static_cast<size_t>(p.sendNode_)];
                p.sendDc_ = std::isnan(p.sendDc_) ? volts : p.sendDc_ + (volts - p.sendDc_) * tapDcAlpha;
                p.send_[at] = static_cast<float>((volts - p.sendDc_) / scale);
            }
            if (fallbackTap)
                watchTap(*engine, result);
            return result;
        };
        // A linked unit's right output comes from the left lane's solve, and holds where that solve does.
        const auto rightOut = [&](const OutputSample& result) {
            linkedRight = result.nodes ? (*result.nodes)[static_cast<size_t>(p.linkOut_)] : linkedRight;
            return compensate(linkedRight, gainMakeup);
        };
        if (p.useHalfBand_) {
            auto& halfBand = right ? p.halfBandOversamplerR_ : p.halfBandOversamplerL_;
            for (int s = from; s < to; ++s) {
                controls(s);
                size_t step = 0;
                double rightVolts = 0.;
                const double out = halfBand.process(static_cast<double>(data[s]), [&](double osIn) -> double {
                    std::copy(p.baseSourceValues_.begin(), p.baseSourceValues_.end(), sources.begin());
                    const auto result = solveAt(s, (s + 1.) / numSamples, linked ? p.halfBandOversamplerR_.up(rightData[s], step++) * scale : 0., osIn);
                    if (linked)
                        rightVolts = p.halfBandOversamplerR_.down(rightOut(result) * setup.outputScale);
                    return compensate(result.volts, gainMakeup) * setup.outputScale;
                });
                if (!right && fallbackTap)
                    recordTap(s, gainMakeup);
                data[s] = static_cast<float>(out);
                if (linked)
                    rightData[s] = static_cast<float>(rightVolts);
                peak = std::max(peak, std::abs(data[s]));
            }
            return peak;
        }
        auto& eq = right ? p.eqRight_ : p.eqLeft_;
        for (int n = 0; eqAlone() && from < to && (n = eq.ready(to - from)) > 0; from += n) {
            std::array<double, EqLight::chunk> volts, makeups;
            for (int i = 0; i < n; ++i) {
                controls(from + i);
                volts[static_cast<size_t>(i)] = data[from + i] * scale;
                makeups[static_cast<size_t>(i)] = gainMakeup;
            }
            eq.play(volts.data(), n);
            for (int i = 0; i < n; ++i) {
                const auto at = static_cast<size_t>(i);
                data[from + i] = static_cast<float>(compensate(volts[at], makeups[at])) * setup.outputScale;
                peak = std::max(peak, std::abs(data[from + i]));
            }
            if (!right)
                lastLeft = {volts[static_cast<size_t>(n - 1)], nullptr};
        }
        for (size_t s = static_cast<size_t>(from * oversampling); engine && s < static_cast<size_t>(to * oversampling); ++s) {
            const int at = static_cast<int>(s) / oversampling;
            if (s % static_cast<size_t>(oversampling) == 0)
                controls(at);
            const auto result = solveAt(at, (s + 1.) / (numSamples * oversampling), linked ? rightData[s] * scale : 0., data[s]);
            if (!right && fallbackTap && (s + 1) % static_cast<size_t>(oversampling) == 0)
                recordTap(at, gainMakeup);
            data[s] = static_cast<float>(compensate(result.volts, gainMakeup)) * setup.outputScale;
            if (right && rightShadowTap && (s + 1) % static_cast<size_t>(oversampling) == 0)
                rightShadowTap[at] = static_cast<float>(compensate(rightShadow, gainMakeup)) * setup.outputScale;
            if (linked)
                rightData[s] = static_cast<float>(rightOut(result)) * setup.outputScale;
            peak = std::max(peak, std::abs(data[s]));
        }
        return peak;
    }
    float runStereoChunk(int from, int to) {
        float leftPeak = 0.0f, rightPeak = 0.0f;
        if ((from = playStillEq(from, to, leftPeak)) == to)
            return leftPeak;
        int potRows = 0;
        for (int s = from; s < to; ++s) {
            const int row = advanceControls(false) ? potRows++ : -1;
            for (int g = 0; row >= 0 && g < p.potControlCount_; ++g)
                p.potLog_[static_cast<size_t>(row)][static_cast<size_t>(g)] = p.potControls_[static_cast<size_t>(g)].position.getCurrentValue();
            if (row >= 0)
                p.potLog_[static_cast<size_t>(row)].back() = p.glideAt();
            p.controlLog_[static_cast<size_t>(s - from)] = {paddedInputScale, makeup, padSettled, row};
        }
        chunkFrom = from;
        rightAcSample = p.acSampleCounter_;
        p.rightWorker_.runBeside([&] { leftPeak = std::max(leftPeak, runChannel(false, from, to)); }, [&] { rightPeak = runChannel(true, from, to); });
        return std::max(leftPeak, rightPeak);
    }
};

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
    if (!host_ && !pipelineChunk_) {
        liveMidi.inputs.playAtStart(midiMessages);
        liveMidi.keys.playAtStart(midiMessages);
    }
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
        cpu_.ranLong = true;
        return;
    }
    if (top && swap_.load(std::memory_order_acquire) != Swap::idle && !inSwap_.exchange(true)) {
        // Read again: without audio the message thread moves a swap on, and may just have ended this one.
        const bool swapping = swap_.load(std::memory_order_acquire) != Swap::idle;
        if (swapping)
            playSwap(buffer, midiMessages);
        inSwap_ = false;
        cpu_.ranLong = swapping;
        if (swapping)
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
    if (host_ && dsp_.load(std::memory_order_relaxed) != Dsp::none) {
        // A device takes TRIM in front and MIX after, as a circuit does: a step per block, its dry as late as the device.
        buffer.applyGain(juce::Decibels::decibelsToGain(parameters_.inputTrim->load(std::memory_order_relaxed)));
        const float wet = mix_->load(std::memory_order_relaxed) * .01f;
        const int channels = std::min(numChannels, dryBuffer_.getNumChannels());
        const bool dry = wet < .999f && dryBuffer_.getNumSamples() >= numSamples;
        for (int ch = 0; dry && ch < channels; ++ch)
            dryBuffer_.copyFrom(ch, 0, buffer, ch, 0, numSamples);
        if (dry)
            processDryDelay(juce::dsp::AudioBlock<float>(dryBuffer_).getSubsetChannelBlock(0, static_cast<size_t>(channels))
                                .getSubBlock(0, static_cast<size_t>(numSamples)), true, processingLatencySamples_.load(std::memory_order_relaxed));
        playDsp(buffer);
        for (int ch = 0; dry && ch < channels; ++ch) {
            buffer.applyGain(ch, 0, numSamples, wet);
            buffer.addFrom(ch, 0, dryBuffer_, ch, 0, numSamples, 1.f - wet);
        }
        return;
    }
    const CpuMeter::Scope cpuScope(cpu_, !host_ && !pipelineChunk_, numSamples * 1.0e9 / sampleRate_, !isNonRealtime(),
                                   wrapperType == wrapperType_Standalone || wrapperType == wrapperType_Undefined);
    struct PublishLoads {
        LiveWDFPluginProcessor* processor;
        bool circuits;
        std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
        ~PublishLoads() {
            if (processor == nullptr)
                return;
            processor->publishRightLoads();
            if (circuits)
                processor->publishLoads((std::chrono::steady_clock::now() - begin).count());
        }
    } publishLoads{!host_ && !pipelineChunk_ ? this : nullptr, chain::rig && ampPart == AmpPart::whole};
    // Two cores replays the chain in short chunks; ramps still follow the host's block.
    if (!host_ && !pipelineChunk_) {
        // A Lite fit's pool plays its processors on threads of its own, never the audio one.
        if (!inSwap_ && !quickRig_ && !Calibration::notedHere() && Calibration::threads() > 0 && !isNonRealtime() && !ownAffineWorker_)
           #if JUCE_ANDROID
            Calibration::noteAudioCpu(true); // the app drives the processor itself, so no wrapper marks it standalone
           #else
            Calibration::noteAudioCpu(wrapperType == wrapperType_Standalone);
           #endif
        hostBlock_ = numSamples;
        blockStartNs_.store(swapStartNs != 0 ? swapStartNs : std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
        outputBlockNs_ = 0;
        blockAt_ = 0;
        if (chainOut_ && !chainWorkers_[static_cast<size_t>(outUnit_)].busy()) {
            chainWorkers_[static_cast<size_t>(outUnit_)].join();
            chainBack();
        }
        const unsigned filled = cabled_.load(std::memory_order_relaxed) ? everySlot
            : loadedSlots_.load(std::memory_order_acquire) | 1u << chain::ampSlot | everySlot << chain::cabUnit;
        blockSlots_.store(filled, std::memory_order_relaxed);
        for (size_t i = 0; i < slots_.size(); ++i)
            if (slots_[i] && filled >> i & 1u && !(chainOut_ >> i & 1u)) {
                slots_[i]->hostBlock_ = numSamples;
                slots_[i]->blockAt_ = 0;
            }
        if (const auto taken = static_cast<size_t>(numSamples); chain::rig && filled == everySlot && taken <= taps_.front().size()) {
            std::copy_n(buffer.getReadPointer(0), taken, taps_[0].begin());
            if (sidechain_)
                std::copy_n(sidechain_, taken, taps_[1].begin());
        }
    }
    BlockSetup setup;
    auto& [compiledPreview, matchOutput, wantStereo, playsCv, voicePlays, dryAvailable, unitBound, meterGainReduction,
        outputGain, wetMix, outputScale, dryMix, presetInput, inputScale, inputPower, solveTolerance, inIdx,
        cabledCount, cabled, cvPorts, lock, activeOversampler, block, solveStart, route] = setup;
    if (!prepareBlock(buffer, midiMessages, numChannels, numSamples, setup))
        return;
    constexpr double chainVolts = wdf::LiveWDFDocument::kChainVoltsPerFullScale;
    ChunkRun run{*this, setup, numSamples};
    const bool twoLanes = wantStereo && !route.lanesShared;
    const bool side = takeSideInput(buffer);
    // A Lite's quiet input rests it once its output and a compressor's detector have stood still as long as a synth's shared parts do.
    const bool canRest = (route.lightOnly || (eqLight_ && eqLeft_.loaded())) && !tremolo_ && !side && cabledCount == 0 && liteByChoice()
        && ampPart == AmpPart::whole && !loopSplit_ && !loopHas(order_, true);
    const bool silent = canRest && buffer.getMagnitude(0, numSamples) == 0.f;
    if (const auto moves = (host_ ? host_ : this)->movement_.moves.load(std::memory_order_acquire); canRest && std::exchange(restMoves_, moves) != moves)
        sharedQuiet_ = 0;
    if (silent && sharedQuiet_ >= kSettleSeconds * sampleRate_) {
        easeReload(buffer);
        if (!(pipelineChunk_ && loopStaged_))
            playUnits(buffer, ampAt_ + 1, loopEndAt_);
        return processOutputEffects(buffer);
    }
    const int sideState = sideState_.load(std::memory_order_relaxed);
    run.targetPad = compiledPreview && *parameters_.previewPad > 0.5f ? previewPadScale_ : 1.;
    if (isNonRealtime() || !compiledPreview) {
        if (run.targetPad < previewPadGain_.getCurrentValue())
            run.retryPaddedPreview();
        previewPadGain_.setCurrentAndTargetValue(run.targetPad);
    } else {
        previewPadGain_.setTargetValue(run.targetPad);
    }
    run.paddedInputScale = inputScale * previewPadGain_.getCurrentValue();
    run.makeup = 1. / previewPadGain_.getCurrentValue();
    float maxAbsOut = 0.0f;
    // Any live solve hands a late span to the profile, so no mode plays a late block; exports stay exact.
    // A drive pedal or a preamp alone on Full falls back to its own Lite, played on the block's input.
    // A modulation device on Full runs its Lite alongside, so a miss hands over mid-sweep.
    const bool modulationStandIn = run.modulationStandIn = (lfoEngine_ || voiceLoaded_) && !route.modulationPlays;
    const bool standIn = run.standIn = preampStandIn_ || modulationStandIn;
    // A device in a rig times against the host's block, so one played outside any host block never falls back.
    const bool timed = (host_ ? host_ : this)->timedFallback_;
    // In stereo the right channel's own Lite plays its own input: the preamp Lite, then the power Lite after an amp's.
    const bool stereoCovered = modulationStandIn ? lfoRight_ != nullptr
                                                 : preampLeft_->loaded() && (preampStandIn_ || (standbyEngine_ && !useHalfBand_ && !activeOversampler));
    const bool liteOn = liteFallback::on.load(std::memory_order_relaxed);
    // Full tried beside its Lite stops at the cutoff as one with a fallback does, so the try never makes a block late.
    const bool fallback = run.fallback = (liteOn || sideState == 1 || sideState == 2) && !isNonRealtime() && (timed || forcedFallback_) && (!powerAmpProfileActive_ || preampStandIn_)
        && (!host_ || hostBlock_ > 0)
        && (powerAmpTapIndex_ >= 0 || standIn) && (!route.processStereo || stereoCovered) && numSamples + kFallbackCheck <= profileFallback_.getNumSamples();
    // Going to its Lite a modulation device lets go of Full at once: the Lite plays from here with Full's sweep and echoes,
    // or its stand-in's where a miss left Full behind, and the ease below carries the last sample heard into it.
    // A synth voice's Lite keeps its fade.
    const bool toLite = route.modulationLite && !voiceLoaded_ && std::min(modulationLanes_[0].resume, modulationLanes_[1].resume) < 1.;
    if (toLite) {
        for (const bool lane : {false, true}) {
            const bool fromFull = modulationLanes_[lane].mix == 0.;
            const bool running = lane ? shadowStartedRight_ : shadowStarted_;
            auto& bbd = lane ? bbdRight_ : bbd_;
            if (fromFull && !running) {
                (lane ? modulationRight_ : modulation_).reset();
                bbd.settle();
                modulationLanes_[lane].cold = true;
            }
            if (auto* full = lane ? rightEngine_.get() : leftEngine_.get(); fromFull && full && (!lane || wantStereo) && !(running && modulationLanes_[lane].paused))
                bbd.exchange(*full, true);
        }
        if (modulationLanes_[0].mix == 0. && !(shadowStarted_ && modulationLanes_[0].paused))
            run.followFull(*leftEngine_, *lfoEngine_);
        for (auto& lane : modulationLanes_)
            lane.mix = lane.resume = 1., lane.hold = 0;
        fallbackPhase_ = 0.f, fallbackHold_ = 0;
    }
    shadowStarted_ = shadowStarted_ && fallback && modulationStandIn;
    // The amp plays the last few solved samples a block late, so a fade into the profile can start before a miss.
    float* const fallbackTap = run.fallbackTap = fallback ? profileFallback_.getWritePointer(0) + kFallbackCheck : nullptr;
    float* const rightTap = fallback && route.processStereo ? profileFallback_.getWritePointer(3) + kFallbackCheck : nullptr;
    run.rightShadowTap = modulationStandIn ? rightTap : nullptr;
    shadowStartedRight_ = shadowStartedRight_ && run.rightShadowTap;
    for (int i = 0; fallback && preampStandIn_ && !standInFlags_ && i < numSamples; ++i) {
        standInDelay_.pushSample(0, buffer.getSample(0, i));
        fallbackTap[i] = standInDelay_.popSample(0);
        if (rightTap) {
            standInDelay_.pushSample(1, buffer.getSample(1, i));
            rightTap[i] = standInDelay_.popSample(1);
        }
    }
    float* const fallbackFlag = run.fallbackFlag = fallback ? profileFallback_.getWritePointer(1) + kFallbackCheck : nullptr;
    // A pipelined chain hands the amp its host block in chunks, so the budget and a miss span the whole block.
    // A device in a rig plays chunks of the host's block too, so it shares the host's budget and cutoff.
    const bool chunked = pipelineChunk_ || host_;
    // The amp's loop return moves its power section's place on before that section plays.
    const int blockSamples = chunked ? hostBlock_ : numSamples, blockDone = run.blockDone = pipelineChunk_ ? tailChunkEnd - numSamples
        : host_ ? blockAt_ - (slotIndex_ == chain::ampSlot ? numSamples : 0) : 0;
    const auto blockStart = run.blockStart = chunked || wdf::blockBound() ? std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(
        (host_ ? host_ : this)->blockStartNs_.load(std::memory_order_relaxed))) : solveStart;
    run.fallbackBudget = std::chrono::duration<double>(fallback && wdf::blockBound() ? unitCutoffShare(blockSamples, true) : kFallbackBudget * blockSamples / sampleRate_);
    fallbackMissed_ = (fallbackMissed_ && blockDone > 0) || (fallback && forcedFallback_ && forcedFallback_(blockDone));
    float* const standbyTap = run.standbyTap = fallbackTap && standbyEngine_ && !useHalfBand_ && !activeOversampler ? standbyTap_.getWritePointer(0) : nullptr;
    // The exact amp stops solving at the fallback budget, so a slow sample hands the rest of the block to the Lite.
    const double share = (fallback && timed) || unitBound ? unitCutoffShare(blockSamples, fallback) : 0.;
    // A stereo unit runs both engines outside the cut's path, so it plays uncut as before the bound; a modulation pedal's
    // warm-up and fade hold both lanes at the cut as in mono. Without the Lite fallback a Full device solves its whole
    // block, so the work cap alone bounds it. A Lite that solves no circuit takes microseconds, so it plays every sample.
    const bool unitCut = run.unitCut = unitBound && !fallback && (!route.processStereo || route.modulationPlays) && share > 0.
        && liteOn && !route.lightOnly;
    const auto cutoff = ((fallback && timed) || unitCut) && deadlineShare(kFallbackBudget) > 0. ? blockStart
        + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(share))
        : std::chrono::steady_clock::time_point::max();
    lastCutoff_ = cutoff;
    if (cutoff != std::chrono::steady_clock::time_point::max())
        (host_ ? host_ : this)->cpu_.armed.store(true, std::memory_order_relaxed);
    // Leaving its Lite, a modulation device plays the Lite while Full warms up and fades in, so Full gets the cutoff too.
    if (liteOn && timed && !isNonRealtime() && route.modulationPlays && !route.modulationLite)
        run.fadeCutoff = blockStart + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(unitCutoffShare(blockSamples, true)));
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
        clk::time_point cutoff, lite = clk::time_point::max();
        long long wake = p.rightWorker_.wakeNs() + p.standbyWorker_.wakeNs();
        long long cappedBefore = capped();
        long long capped() const {
            long long sum = 0;
            for (const auto* engine : {p.leftEngine_.get(), p.rightEngine_.get(), p.lfoEngine_.get(), p.lfoRight_.get()})
                sum += engine ? engine->cappedCount() : 0;
            return sum;
        }
        ~PastCutoffEnd() {
            if (const auto more = capped() - cappedBefore; more != 0)
                (p.host_ ? p.host_ : &p)->cpu_.capped.fetch_add(more, std::memory_order_relaxed);
            const auto end = clk::now();
            p.pastCutoff_.lite += std::max(0LL, static_cast<long long>((end - std::max(lite, cutoff)).count()));
            p.pastCutoff_.wake += p.rightWorker_.wakeNs() + p.standbyWorker_.wakeNs() - wake;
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
    float* const leftData = run.leftData = processed.getChannelPointer(0);
    float* const rightData = run.rightData = (numChannels > 1) ? processed.getChannelPointer(1) : nullptr;
    bool moved = false;
    const bool targetMoved = potsMoving_;
    const auto follow = [&](const auto& targets, auto& values) {
        for (size_t k = 0; k < targets.size(); ++k) {
            const double position = potControls_[static_cast<size_t>(targets[k].first)].position.getCurrentValue();
            moved |= values[k].second != position;
            values[k].second = position;
        }
    };
    if (!preampLight_ && !standInFlags_)
        takeThrowCover();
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
        // The standby follows the knobs once a block; it only plays while the exact amp is late.
        if (!standbyBusy) {
            std::copy_n(leftData, numSamples, standbyTap_.getWritePointer(2));
            follow(standbyPots_, standbyPotValues_);
            follow(standbyVarRes_, standbyVarResValues_);
            for (size_t i = 0; i < standbyContacts_.size(); ++i) {
                const double ohms = contactOhms(contactGlides_[standbyContacts_[i]], glideAt());
                moved |= std::exchange(standbyResistorValues_[i].second, ohms) != ohms;
            }
        }
    }
    const double standbyScale = run.makeup * run.tapScale * standbyTapGain_;
    int standbyDone = numSamples;
    float* standbyLanes[] = {standbyTap_.getWritePointer(1), rightTap};
    juce::AudioBuffer<float> standbyLite(standbyLanes, rightTap && !standIn ? 2 : 1, numSamples);
    // The preamp Lite plays every block ahead of the standby, so it is in step when the standby runs out of time.
    if (standbyTap && preampLeft_->loaded()) {
        standbyLite.applyGain(static_cast<float>(inputScale / presetInput));
        playLayers(*preampLeft_, *preampRight_, preampKnobs_, standbyLite, standbyLite.getNumChannels() > 1);
        standbyLite.applyGain(static_cast<float>(standbyScale * powerAmpCutVolts_[0] / standbyTapGain_));
    }
    const bool standbyRuns = standbyTap && !standbyBusy;
    if (standbyRuns) {
        standbyJob_.scale = standbyScale;
        standbyJob_.inScale = run.paddedInputScale;
        standbyJob_.tolerance = solveTolerance;
        standbyJob_.samples = numSamples;
        standbyJob_.moved = moved;
        for (size_t r = 0; r < railFollow_.size(); ++r)
            standbyJob_.rails[r] = {railFollow_[r].from, railFollow_[r].volts};
        standbyJob_.done.store(0, std::memory_order_relaxed);
        standbyEngine_->setDeadline(forcedAbort_ && forcedAbort_(blockDone) ? std::chrono::steady_clock::time_point::min() : cutoff);
    }
    const bool standbyPosted = standbyRuns && standbyWorker_.post(standbyJob_);
    pastCutoff_.handoffs += standbyPosted;
    const auto solveFrom = clk::now();
    const long long handoffBefore = pastCutoff_.handoff;
    if (leftEngine_ && (standIn || standbyTap || wdf::blockBound()))
        leftEngine_->setDeadline(cutoff);
    if (lfoEngine_)
        lfoEngine_->setDeadline(cutoff);
    if (rightEngine_ && (rightTap || route.processStereo))
        rightEngine_->setDeadline(cutoff);
    if (lfoRight_)
        lfoRight_->setDeadline(cutoff);
    if (!route.processStereo && !route.lightOnly) {
        run.rightLite = route.modulationPlays && lfoEngine_ && wantStereo && rightEngine_ ? rightData : nullptr;
        const int from = run.playStillEq(0, numSamples, maxAbsOut);
        maxAbsOut = std::max(maxAbsOut, run.runChannel(false, from, numSamples));
        if (route.modulationPlays) {
            modulationLanes_[1] = {modulationLanes_[0].mix, modulationLanes_[0].resume, modulationLanes_[1].held, modulationLanes_[0].warm,
                                   modulationLanes_[0].hold, modulationLanes_[0].paused};
            if (lfoRight_)
                lfoRight_->copyStateFrom(*lfoEngine_);
        }
        if (rightData && !run.rightLite && !route.linked)
            std::copy(leftData, leftData + processed.getNumSamples(), rightData);
        if (rightFollowsLeft_ && eqLight_)
            eqRight_.idle(numSamples, eqLeft_);
    }
    float* const rightFlag = run.rightFlag = rightTap ? profileFallback_.getWritePointer(5) + kFallbackCheck : nullptr;
    if (rightFlag)
        std::fill_n(rightFlag, numSamples, 0.f);
    for (int from = 0; route.processStereo && from < numSamples; from += kControlChunk)
        maxAbsOut = std::max(maxAbsOut, run.runStereoChunk(from, std::min(numSamples, from + kControlChunk)));
    for (int s = 0; rightFlag && s < numSamples; ++s)
        fallbackFlag[s] = std::max({fallbackFlag[s], rightFlag[s], s >= run.rightMissAt ? 1.f : 0.f});
    pastCutoff_.solve += past(solveFrom, clk::now()) - (pastCutoff_.handoff - handoffBefore);
    const bool standbyInline = standbyRuns && (!standbyPosted || standbyWorker_.takeBack());
    if (standbyInline) {
        const auto standbyFrom = clk::now();
        runStandby();
        pastCutoff_.standby += past(standbyFrom, clk::now());
    }
    // Past the cutoff a claimed standby finishes on its own: this block takes the samples it has published.
    if (standbyPosted)
        handOff(0, [&] { standbyBusy_ = !joinBy(standbyWorker_, cutoff); });
    if (standbyTap) {
        standbyDone = standbyRuns ? standbyJob_.done.load(std::memory_order_acquire) : 0;
        std::copy_n(standbyTap_.getReadPointer(3), standbyDone, standbyTap);
    }
    pastCutoffEnd.lite = clk::now();
    for (auto* engine : {leftEngine_.get(), rightEngine_.get(), standbyTap && !standbyBusy_ ? standbyEngine_.get() : nullptr, lfoEngine_.get(), lfoRight_.get()})
        if (engine) {
            engine->setDeadline(std::chrono::steady_clock::time_point::max());
            engine->setUnboundedRetry(isNonRealtime());
        }
    helperCuts_ += standbyDone < numSamples;
    if (standbyTap)
        blendStandbyLite(standbyTap, standbyLite.getReadPointer(0), standbyDone, numSamples);
    publishProbes(run.lastLeft, run.settings.out);
    signalActivity_.store(std::min(1.0f, maxAbsOut * 0.5f), std::memory_order_relaxed);
    if (timed && compiledPreview && !previewPrepared_ && std::chrono::steady_clock::now() - solveStart >
            std::chrono::duration<double>(numSamples / sampleRate_))
        ++previewLoadOverruns_;
    if (activeOversampler) {
        activeOversampler->processSamplesDown(block);
    } else if (useHalfBand_) {
        juce::dsp::ProcessContextReplacing<float> context(block);
        // A Lite alone never went through the half-band filters, so it waits their whole latency.
        (route.lightOnly ? standInDelay_ : halfBandPadding_).process(context);
    }
    // Fitted on the device's calibrated input to the cut in volts, so the engine output's scale carries it on.
    const auto playPreampLite = [&](juce::AudioBuffer<float>& lite, bool stereo, auto& left, auto& right, const auto& knobs) {
        lite.applyGain(static_cast<float>(inputScale / presetInput));
        playLayers(left, right, knobs, lite, stereo);
        if (tremolo_ && !tremolo_->power)
            tremolo_->process(lite.getArrayOfWritePointers(), lite.getNumChannels(), lite.getNumSamples());
        lite.applyGain(static_cast<float>(engineOutputFullScaleVolts_) * outputScale);
    };
    if (preampLight_) {
        if (int ready = 1; throwState_.compare_exchange_strong(ready, 2, std::memory_order_acquire)) {
            preampLeft_.swap(throwLeft_), preampRight_.swap(throwRight_), preampKnobs_.swap(throwKnobs_);
            throwFade_ = static_cast<int>(kThrowFade * sampleRate_);
        }
        playThrowFade(buffer, [&](auto& now, bool old) {
            playPreampLite(now, twoLanes, old ? *throwLeft_ : *preampLeft_, old ? *throwRight_ : *preampRight_, old ? throwKnobs_ : preampKnobs_);
        });
    } else if (fallback && preampStandIn_ && !standInFlags_) {
        // Its copy learns from the exact output while that plays alone, as the power section's does; a preamp tremolo
        // after the layers would teach it the tremolo.
        const bool alone = !(tremolo_ && !tremolo_->power) && fallbackPhase_ <= 0.f && fallbackHold_ == 0
            && std::all_of(fallbackFlag, fallbackFlag + numSamples, [](float flag) { return flag <= 0.f; });
        preampAdapt_->adapt(alone, !timed);
        if (moved || targetMoved)
            preampAdapt_->restore();
        float* lanes[] = {fallbackTap, rightTap};
        juce::AudioBuffer<float> lite(lanes, rightTap ? 2 : 1, numSamples);
        playThrowFade(lite, [&](auto& now, bool old) {
            playPreampLite(now, rightTap != nullptr, old ? *throwAdapt_ : *preampAdapt_, old ? *throwRight_ : *preampRight_, old ? throwKnobs_ : preampKnobs_);
        });
        preampAdapt_->learn(buffer.getReadPointer(0), numSamples, alone, static_cast<float>(1. / (engineOutputFullScaleVolts_ * outputScale)));
    }
    // Before a power Lite or a split amp's power section the preamp's stand-in takes over at the cut, so the loop and the
    // power section play what it hands over.
    if (powerAmpProfileActive_ || loopSplit_)
        blendFallback(buffer, fallbackTap, rightTap, fallbackFlag, standbyTap, standbyDone, standIn, timed, moved || targetMoved);
    // The loop runs at line level, as an amp's effects send does; a split amp's power section takes the
    // preamp's level-matched return at its own input calibration. A coupled amp that has not split yet plays it after its output instead.
    const bool loopAtPreamp = loopSplit_ || (loopAtPreamp_ && loopHas(order_, true));
    if (ampPart == AmpPart::head && !host_)
        ease(buffer, headLast_, headOffset_, headMix_, headHeld_);
    if (chain::rig && !host_ && (loopAtPreamp || ampPart == AmpPart::head))
        loopJacks(buffer, true);
    if (ampPart == AmpPart::head && !host_)
        return;
    if (loopAtPreamp) {
        playUnits(buffer, ampAt_ + 1, loopEndAt_);
        loopJacks(buffer, false);
        if (loopSplit_)
            slots_[chain::ampSlot]->processBlock(buffer, slotMidi_);
    }
    // A power amp Lite plays the whole amp's output, which is the level the Power amp position is calibrated to.
    if (route.profileOnly)
        buffer.applyGain(static_cast<float>(inputScale / presetInput));
    if (powerAmpProfileActive_) {
        if (tremolo_ && tremolo_->power)
            tremolo_->process(buffer.getArrayOfWritePointers(), numChannels, numSamples);
        playPowerProfile(buffer, twoLanes);
    }
    if (dynamicsWhole_) {
        auto* linked = route.linked && wantStereo ? lightRight_->sidechain() : nullptr;
        lightLeft_->sidechain()->processWhole(buffer.getWritePointer(0), numSamples, linked, linked ? buffer.getWritePointer(1) : nullptr);
        if (twoLanes && !linked)
            lightRight_->sidechain()->processWhole(buffer.getWritePointer(1), numSamples);
        else if (numChannels > 1 && !linked)
            buffer.copyFrom(1, 0, buffer, 0, 0, numSamples);
    }
    standInScales_[0].store(static_cast<float>(inputScale / presetInput), std::memory_order_relaxed);
    standInScales_[1].store(static_cast<float>(engineOutputFullScaleVolts_) * outputScale, std::memory_order_relaxed);
    standInScales_[2].store(outputGain, std::memory_order_relaxed);
    if (standInFlags_) {
        float* const flags = standInFlags_ + run.blockDone;
        fallbackFlag ? std::copy_n(fallbackFlag, numSamples, flags) : std::fill_n(flags, numSamples, 0.f);
        if (moved || targetMoved)
            standInRestore_.store(true, std::memory_order_relaxed);
        outputGain = 1.f;
    } else if (!powerAmpProfileActive_ && !loopSplit_) {
        blendFallback(buffer, fallbackTap, rightTap, fallbackFlag, standbyTap, standbyDone, standIn, timed, moved || targetMoved);
    }
    if (side)
        playSide(buffer, wantStereo, inputScale / presetInput, outputScale, matchOutput);
    const int cutAt = run.cutStep < 0 ? numSamples : run.cutStep / run.stepsPerSample;
    if (unitBound && (unitCut || cutFade_ > 0) && dynamicsCover_)
        playCutRest(buffer, cutAt);
    if (meterGainReduction)
        updateGainReduction(inputPower, meanSquare(buffer, grOutputFilter_),
                            (matchOutput ? getCircuitOutputFullScaleVolts() : afterAmp_ ? afterAmpVolts_ : chainVolts) / inputScale, numSamples);
    // A synth without a voice pool: velocity levels what its engine and its Lite both played, as the pool levels each voice.
    if (const double amount = *velocityLevel_ / 100.; setup.playsCv && !voices_ && (amount > 0. || velocityGain_ != 1.)) {
        const double rate = 1. - std::exp(-4. / (.005 * sampleRate_));
        for (int s = 0; s < numSamples; ++s) {
            velocityGain_ += (1. - amount * (1. - midiCv_.loudness()[s]) - velocityGain_) * rate;
            for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                buffer.getWritePointer(ch)[s] *= static_cast<float>(velocityGain_);
        }
    }
    applyAmpMakeUp(buffer);
    // A host mutes the whole track on a single NaN/inf sample, so none leaves here, not even a bad host input on the dry path.
    for (int ch = 0; ch < numChannels; ++ch) {
        float* channelData = buffer.getWritePointer(ch);
        const float* dryData = dryAvailable ? dryBuffer_.getReadPointer(ch) : nullptr;
        for (int i = 0; i < numSamples; ++i) {
            const float outSample = dryData ? dryData[i] * dryMix + channelData[i] * outputGain * wetMix : channelData[i] * outputGain;
            channelData[i] = std::isfinite(outSample) ? outSample : 0.f;
        }
    }
    if (unitCut && route.modulationPlays && cutAt < numSamples) {
        cutSamples_ += numSamples - cutAt;
        host_->cpu_.cut(slotIndex_, lastCutoff_);
    } else if (unitBound && (unitCut || cutFade_ > 0) && !dynamicsCover_) {
        playCutRest(buffer, cutAt);
    }
    // The card's own 1x plays it uncorrected; it moves without a reload.
    // A Lite that needs it no longer, or needs it again, fades it: heard only once its taps hold what plays now.
    const int warpFade = static_cast<int>(kThrowFade * sampleRate_), warpFull = EqLight::warpTaps + warpFade, warpTo = warps() ? warpFull : 0;
    if (warpRamp_ < 0)
        warpRamp_ = warpLeft_.loaded() ? warpTo : 0;
    const bool warpCorrected = warpCorrected_ && parameters_.cardOversampling->load(std::memory_order_relaxed) < .5f
        && (warpRamp_ > 0 || (warpTo > 0 && warpLeft_.loaded()));
    for (int at = 0, count; warpCorrected && (warpRamp_ > 0 || warpTo > 0) && at < numSamples; at += count) {
        const int step = warpRamp_ < warpTo ? 1 : warpRamp_ > warpTo ? -1 : 0;
        count = step != 0 ? std::min(numSamples - at, static_cast<int>(throwOld_[0].size())) : numSamples - at;
        for (int ch = 0; step != 0 && ch < std::min(numChannels, 2); ++ch)
            std::copy_n(buffer.getReadPointer(ch, at), count, throwOld_[static_cast<size_t>(ch)].begin());
        const bool oneWarp = numChannels > 1 && warpFollows_ && std::equal(buffer.getReadPointer(0, at), buffer.getReadPointer(0, at) + count, buffer.getReadPointer(1, at));
        if (numChannels > 1 && !oneWarp && std::exchange(warpFollows_, false))
            warpRight_.follow(warpLeft_);
        warpLeft_.process(buffer.getWritePointer(0, at), count);
        if (oneWarp) {
            buffer.copyFrom(1, at, buffer, 0, at, count);
            warpRight_.idle(count, warpLeft_);
        } else if (numChannels > 1) {
            warpRight_.process(buffer.getWritePointer(1, at), count);
        }
        for (int i = 0; step != 0 && i < count; ++i) {
            warpRamp_ = std::clamp(warpRamp_ + step, 0, warpFull);
            const float dry = 1.f - static_cast<float>(std::max(warpRamp_ - EqLight::warpTaps, 0)) / static_cast<float>(warpFade);
            for (int ch = 0; ch < std::min(numChannels, 2); ++ch)
                buffer.getWritePointer(ch, at)[i] += dry * (throwOld_[static_cast<size_t>(ch)][static_cast<size_t>(i)] - buffer.getSample(ch, at + i));
        }
    }
    if (canRest) {
        const double recovery = dynamicsWhole_ ? lightLeft_->sidechain()->recovery() + lightRight_->sidechain()->recovery() : 0.;
        if (!silent || buffer.getMagnitude(0, numSamples) >= kRestPeak || std::abs(recovery - sharedRest_) >= kQuietVolts)
            sharedQuiet_ = 0, sharedRest_ = recovery;
        else
            sharedQuiet_ += numSamples;
    } else if (!voices_) {
        sharedQuiet_ = 0;
    }
    easeReload(buffer, toLite);
    if (!loopAtPreamp && !(pipelineChunk_ && loopStaged_))
        playUnits(buffer, ampAt_ + 1, loopEndAt_);
    processOutputEffects(buffer);
}

// Levels in and out of the circuit, without the DC its output may sit at.
double LiveWDFPluginProcessor::meanSquare(const juce::AudioBuffer<float>& buffer, std::array<double, 2>& state) const noexcept {
    const int numSamples = buffer.getNumSamples();
    const double meterHighPass = 1. - 20. * juce::MathConstants<double>::pi / sampleRate_;
    const float* data = buffer.getReadPointer(0);
    double sum = 0.;
    for (int i = 0; i < numSamples; ++i) {
        state[1] = data[i] - state[0] + meterHighPass * state[1];
        state[0] = data[i];
        sum += state[1] * state[1];
    }
    return sum / numSamples;
}

bool LiveWDFPluginProcessor::prepareBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages, int numChannels, int numSamples,
                                          BlockSetup& setup) {
    auto& [compiledPreview, matchOutput, wantStereo, playsCv, voicePlays, dryAvailable, unitBound, meterGainReduction,
        outputGain, wetMix, outputScale, dryMix, presetInput, inputScale, inputPower, solveTolerance, inIdx,
        cabledCount, cabled, cvPorts, lock, activeOversampler, block, solveStart, route] = setup;
    const int hostSamples = hostBlock_ > 0 ? hostBlock_ : numSamples;
    for (int ch = getMainBusNumInputChannels(); ch < numChannels; ++ch)
        buffer.clear(ch, 0, numSamples);
    // A bounce can apply pending processing options itself. Host latency
    // notifications are sent by the control thread.
    if (isNonRealtime()) {
        outputEffects_.reclaim();
        buildOutputEffects();
        outputEffects_.applyReverbSize(reverbSize_->load(std::memory_order_relaxed) * 0.01f, true);
        applyCabinetShape();
        applyPendingCircuitOptions();
    }
    compiledPreview = compiledPreviewRequested();
    const float inputTrimDb = *parameters_.inputTrim;
    const float outputMasterDb = *parameters_.outputMaster;
    const float mixPercent = *mix_;
    const bool stereoRequested = *parameters_.stereo > 0.5f;
    float inputGain = juce::Decibels::decibelsToGain(inputTrimDb);
    outputGain = juce::Decibels::decibelsToGain(outputMasterDb);
    wetMix = mixPercent * 0.01f;
    if (!host_) {
        if (!pipelineChunk_) {
            if (!chainOut_) {
                arrangeChain();
                postGain_ = gainAt_ >= 0 ? outputGain : 1.0f;
            }
            if (playChainPipelined(buffer, inputGain))
                return false;
            // Played without the pipeline, the units a helper still holds wait for it: only after a change to the chain.
            if (chainOut_) {
                chainWorkers_[static_cast<size_t>(outUnit_)].join();
                chainBack();
            }
            cpu_.active.store(1, std::memory_order_relaxed);
            if (trimBeforeAmp_)
                buffer.applyGain(inputGain);
            playUnits(buffer, 0, ampAt_);
        }
        if (trimBeforeAmp_)
            inputGain = 1.0f;
        if (gainAt_ >= 0)
            outputGain = 1.0f;
        if (chain::rig)
            inputGain *= juce::Decibels::decibelsToGain(parameters_.ampInputTrim->load(std::memory_order_relaxed));
    }
    const auto& chainRoute = (host_ ? host_ : this)->parameters_;
    // A power amp alone is level matched to whatever feeds it, as it was when it was the only circuit.
    const bool chainInput = !lineIn_ && ((!firstInChain_ && ampSection_ != AmpSection::powerAmp)
        || *chainRoute.chainInput > 0.5f);
    // A powered amp ends at speaker level, which is no input for a next LiveWDF; the rig's amp always ends level matched,
    // so what plays after it takes that level at pedal level and hands it back unchanged.
    matchOutput = lineOut_ || (!afterAmp_ && (outputAtSpeakerLevel() || (chain::rig && !host_)
        || (lastInChain_ && *chainRoute.matchOutput > 0.5f)));
    wantStereo = stereoRequested && numChannels > 1 && !standInFlags_;
    // An export derives an EQ below, which the timer and the knob thread also do, under this lock.
    std::unique_lock loadLock(loadMutex_, std::defer_lock);
    if (isNonRealtime())
        loadLock.lock();
    lock = tryLockEngine();
    if (lock.owns_lock())
        playedSinceBuild_ = true;
    // A rig chunk would replay the host block's MIDI; slicing it per chunk comes with the Rig Synth.
    const bool takesMidi = !pipelineChunk_ && (!lock.owns_lock() || !midiCv_.ports().empty() || voices_);
    playsCv = takesMidi && lock.owns_lock() && numSamples <= wdf::MidiCv::kMaxBlock;
    if (playsCv) {
        midiCv_.setBendRange(*bendRange_);
        if (voices_)
            voices_->followMidi(*bendRange_, *velocityLevel_ / 100., *velocityCutoff_ / 100.);
        const auto play = [&](int offset, const std::uint8_t* bytes, int size) {
            midiCv_.play(offset, bytes, size);
            if (voices_)
                voices_->play(offset, bytes, size);
            voiceQuiet_ = sharedQuiet_ = 0;
        };
        for (const auto& held : std::span(heldMidi_).first(heldMidiCount_))
            play(0, held.bytes.data(), held.size);
        if (std::exchange(smokeNote_, false)) {
            const std::uint8_t noteOn[] = {0x90, 60, 100};
            play(0, noteOn, 3);
        }
        for (const auto event : midiMessages)
            play(event.samplePosition, event.data, event.numBytes);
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
    cvPorts = playsCv ? std::span(midiCv_.ports()) : std::span<const wdf::MidiCv::Port>{};
    // The voice Lite plays every block from the CV Full reads, so a switch or a late block finds the same note.
    // A voice pool plays its own copies; in lite mode their sum goes into voiceVolts_ after finish().
    voicePlays = voiceLoaded_ && playsCv;
    if (voicePlays && !voices_) {
        const auto played = std::span(voiceVolts_).first(static_cast<size_t>(numSamples));
        if (voiceQuiet_ >= kSettleSeconds * sampleRate_) {
            std::ranges::fill(played, voiceLite_.output());
            voiceSkipped_ += numSamples;
        } else {
            if (voiceSkipped_ > 0)
                voiceLite_.skip(std::exchange(voiceSkipped_, 0));
            for (size_t g = 0; g < std::min(potGroupsInCircuit_.size(), static_cast<size_t>(potControlCount_)); ++g)
                voiceLite_.setKnob(potGroupsInCircuit_[g].name, potControls_[g].position.getCurrentValue());
            voiceLite_.process(cvPorts, voiceVolts_.data(), numSamples, 0, midiCv_.loudness(), *velocityCutoff_ / 100.);
            const bool still = std::ranges::all_of(played, [&](double volts) { return std::abs(volts - voiceRest_) < kQuietVolts; });
            if (midiCv_.held() < 0 && voiceLite_.settles() && still)
                voiceQuiet_ += numSamples;
            else
                voiceQuiet_ = 0, voiceRest_ = played.back();
        }
    }
    presetInput = inputVoltsPerFullScale_.load(std::memory_order_relaxed);
    constexpr double chainVolts = wdf::LiveWDFDocument::kChainVoltsPerFullScale;
    inputScale = afterAmp_ ? afterAmpVolts_ : chainInput ? chainVolts : presetInput;
    playedInputScale_.store(inputScale, std::memory_order_relaxed);
    // Carry a dry signal through the same change of units as a wire around the circuit.
    // At the matched output a bypassed preset keeps its original audition level.
    const float dryScale = static_cast<float>(inputScale / (matchOutput ? presetInput : afterAmp_ ? afterAmpVolts_ : chainVolts));
    const int latency = processingLatencySamples_.load(std::memory_order_relaxed);
    activeOversampler = lock.owns_lock() ? activePolyphaseOversampler() : nullptr;
    block = juce::dsp::AudioBlock<float>(buffer);
    // A heavy circuit's full solver can run several times slower than real time,
    // so once it misses the deadline Preview treats the wait for its first plan like a rebuild; at once while a
    // switch plays something else in its place, as nothing of it would be heard.
    const int side = (host_ && slotIndex_ == chain::ampSlot ? host_ : this)->sideState_.load(std::memory_order_relaxed);
    const bool previewLoading = lock.owns_lock() && leftEngine_ && compiledPreview && !isNonRealtime() &&
        outputOnlyPreviewAllowed_ && !previewPrepared_ && (previewLoadOverruns_ >= 4 || side == 1 || side == 7 || handoverCopy_) && !liteOnly();
    const bool circuitBypassed = *parameters_.circuitBypass > 0.5f || !hasCircuit();
    const bool canProcess = !circuitBypassed && lock.owns_lock() && (leftEngine_ || liteWhole_) && outNodeIndex_ >= 0
        && !(activeOversampler && numSamples > samplesPerBlock_) && !previewLoading;
    // Keep untrimmed separate channels in the history, including at Mix 100%.
    // Host bypass can then return the delayed original input immediately.
    dryAvailable = canProcess && wetMix < 0.999f && dryBuffer_.getNumSamples() >= numSamples;
    // Under the bound a pedal past its cutoff plays its input for the rest of the block, so keep it as late as its output.
    // During a rig swap both rigs time against the swap's start, so their pedals play unbounded as before; a unit played
    // outside its host's block (a bench's plan wait) would time against the last block's start.
    unitBound = wdf::blockBound() && host_ && slotIndex_ != chain::ampSlot && blockAt_ < hostBlock_ && !isNonRealtime()
        && host_->timedFallback_ && swapStartNs == 0
        && cutInput_.getNumSamples() >= numSamples;
    const bool cutLate = cutDelay_.getDelay() > 0.f;
    for (int ch = 0; unitBound && ch < std::min(buffer.getNumChannels(), cutInput_.getNumChannels()); ++ch) {
        if (!cutLate)
            cutInput_.copyFrom(ch, 0, buffer, ch, 0, numSamples);
        for (int i = 0; cutLate && i < numSamples; ++i) {
            cutDelay_.pushSample(ch, buffer.getSample(ch, i));
            cutInput_.setSample(ch, i, cutDelay_.popSample(ch));
        }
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
        // A capture delays the amp's sound itself.
        processDryDelay(block, !canProcess && !(!host_ && !circuitBypassed && lock.owns_lock() && dsp_.load(std::memory_order_relaxed) == Dsp::nam), latency);
    }
    if (latency != 0)
        conditionInput(block, inputGain, !wantStereo);
    meterGainReduction = canProcess && dynamicsCircuit_.load(std::memory_order_relaxed);
    inputPower = meterGainReduction ? meanSquare(buffer, grInputFilter_) : 0.;
    if (!chain::rig)
        inputScopeBuffer_.pushBlock(buffer.getReadPointer(0), static_cast<size_t>(numSamples));
    if (previewLoading) {
        readLivePotTargets(hostSamples);
        for (int s = 0; s < numSamples; ++s)
            advanceLivePots();
        applySettledLiveTransfer(wantStereo && rightEngine_);
        captureSettledTransferIfRequested();
    }
    const double modeTrim = compiledPreview ? outputPreviewTrim_.load(std::memory_order_relaxed) : 1.0;
    // Level match plays a circuit at its level-matched loudness and still hands the next one volts.
    const bool levelMakeup = !matchOutput && slotMakeup_ && *slotMakeup_ > 0.5f && makeupOffered();
    outputScale = static_cast<float>((levelMakeup ? presetInput / (engineOutputFullScaleVolts_ * modeTrim) : 1.)
        / (afterAmp_ ? afterAmpVolts_ : matchOutput ? engineOutputFullScaleVolts_ * modeTrim : chainVolts));
    playedOutputScale_.store(outputScale, std::memory_order_relaxed);
    if (canProcess || previewLoading)
        playedAt_.store(std::chrono::steady_clock::now().time_since_epoch().count(), std::memory_order_relaxed);
    if (!canProcess) {
        const bool missed = !lock.owns_lock() && !circuitBypassed;
        if (missed)
            lockMissed();
        // A voltage-chain return may have a large dry conversion (e.g. a mic preamp).
        // During a rebuild only pass the dry contribution the player actually requested.
        const bool passThrough = circuitBypassed || (!chainInput && matchOutput) || (lock.owns_lock() && !leftEngine_);
        const float fallbackGain = passThrough ? outputGain : (1.0f - wetMix) * dryScale;
        const bool capture = !host_ && !circuitBypassed && lock.owns_lock() && dsp_.load(std::memory_order_relaxed) == Dsp::nam;
        if (capture)
            playNam(buffer);
        // The Lites beside a switch play on while the circuit loaded under them cannot.
        if (lock.owns_lock() && takeSideInput(buffer)) {
            playSide(buffer, wantStereo, inputScale / presetInput, outputScale, matchOutput);
            applyAmpMakeUp(buffer);
            buffer.applyGain(outputGain);
            // What plays once the circuit can goes on from these Lites, not from the last block before the reload.
            heardGeneration_ = engineGeneration_;
            for (int ch = 0; ch < std::min(buffer.getNumChannels(), 2) && numSamples > 0; ++ch)
                lastHeard_[static_cast<size_t>(ch)] = buffer.getSample(ch, numSamples - 1);
        } else if (missed && ampPart == AmpPart::head)
            holdLast(buffer, headLast_, headHeld_);
        else if (missed)
            holdLast(buffer, lastHeard_, held_);
        else {
            buffer.applyGain(fallbackGain);
            if (capture)
                ease(buffer, lastHeard_, easeOffset_, easeMix_, held_);
        }
        if (!host_ && ampPart == AmpPart::head)
            return false;
        playUnits(buffer, ampAt_ + 1, loopEndAt_);
        processOutputEffects(buffer);
        return false;
    }
    solveStart = std::chrono::steady_clock::now();
    solveTolerance = compiledPreview ? previewTolerance_.load(std::memory_order_relaxed) : wdf::Engine::kDefaultTolerance;
    // Accurate stops far tighter than Preview, so its normal playing takes up to about four times the iterations.
    const int capSteps = isNonRealtime() ? 0 : numSamples * (useHalfBand_ || activeOversampler ? currentOversamplingFactor_ : 1) * (compiledPreview ? 1 : 4);
    // The voices play first, the shared parts after from their sums; an export waits for every voice, and so does one
    // with no Lite to take the rest of a late block, as a Full device without its fallback does: inside the work cap.
    int sharedCapSteps = capSteps;
    if (voices_ && playsCv) {
        const bool forced = voices_->covered() && forcedFallback_ && forcedFallback_(0);
        const bool cut = voices_->covered() && liteFallback::on.load(std::memory_order_relaxed) && !isNonRealtime() && timedFallback_;
        if (cut)
            (host_ ? host_ : this)->cpu_.armed.store(true, std::memory_order_relaxed);
        const int voiceCapSteps = isNonRealtime() ? -1 : !voices_->lite() ? capSteps / 2 : 0;
        if (voiceCapSteps > 0)
            sharedCapSteps -= voiceCapSteps;
        for (size_t i = 0; i < patches_.size() && patches_[i]; ++i)
            voices_->patch(i, juce::roundToInt(patches_[i]->load(std::memory_order_relaxed)));
        voices_->plug(*extNoise_ > .5f ? nullptr : buffer.getReadPointer(0));
        voices_->finish(numSamples, midiCv_, forced ? std::chrono::steady_clock::time_point::min() : !cut ? std::chrono::steady_clock::time_point::max()
            : std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(blockStartNs_.load(std::memory_order_relaxed)))
                + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(cutoffShare(numSamples))),
            isNonRealtime() || cut || forced, voiceCapSteps, wdf::Engine::kDefaultMaxIterations, solveTolerance,
            !compiledPreview ? wdf::route::Mode::accurate : isNonRealtime() ? wdf::route::Mode::preview : wdf::route::Mode::previewLive);
        // The voices' Lites are the device's Lite: all it plays in lite mode, and what a late Full block hands over to.
        if (voiceLoaded_)
            std::copy_n(voices_->liteSum(), numSamples, voiceVolts_.begin());
    }
    emittedVolts_.store(afterAmp_ ? afterAmpVolts_ : matchOutput ? engineOutputFullScaleVolts_ * modeTrim : chainVolts, std::memory_order_relaxed);
    dryMix = (1.0f - wetMix) * dryScale;
    route = chooseRoute(buffer, wantStereo);
    if (wantStereo && !route.lanesShared)
        partLanes();
    rightIdle_ = !(route.processStereo || (lfoEngine_ && wantStereo));
    if (rightStale_ && rightEngine_ && (!rightIdle_ || !potsMoving_)) {
        rightStale_ = false;
        rightEngine_->setLiveControls(potMoves_, varResMoves_, resistorMoves_);
    }
    // In Preview, finish a gesture in the callback that first receives it.
    // Measure the ramp in host frames for every oversampling setting.
    const int normalRamp = std::max(1, static_cast<int>(sampleRate_ * .015));
    const int rampSamples = compiledPreview && !isNonRealtime() ? std::min(hostSamples, normalRamp) : normalRamp;
    readLivePotTargets(rampSamples);
    applySettledLiveTransfer(route.processStereo);
    if (leftEngine_)
        audioTransferRevision_.store(potsMoving_ || leftEngine_->hasAdjustedLiveTransfer()
            ? adjustedAudioTransfer : leftEngine_->linearRebuilds(), std::memory_order_relaxed);
    captureSettledTransferIfRequested();
    serveAffine();
    // Automation in short pieces moves a knob many times within one fade, and only the value at its end is heard.
    if (const int steps = static_cast<int>(std::lround(numSamples * eqRate_ / sampleRate_)); isNonRealtime()
        && ((eqLight_ && eqLeft_.takesWithin(steps)) || (warps() && warpLeft_.takesWithin(steps))))
        deriveEqLight(true);
    // The jack the chain feeds, and the cable audio the host set for the other jacks.
    const auto feeds = feeds_.load(std::memory_order_relaxed);
    const size_t chainJack = std::min<size_t>(feeds >> 24, kJacks - 1);
    inIdx = jackSources_[chainJack] >= 0 ? jackSources_[chainJack] : inSourceIndex_;
    for (size_t j = 0; j < kJacks; ++j)
        if (feed_[j] && j != chainJack && jackSources_[j] >= 0)
            cabled[cabledCount++] = {static_cast<size_t>(jackSources_[j]), feed_[j]};
    // Bipolar Preview is a function of the main input alone.
    using Mode = wdf::route::Mode;
    const bool apart = apart_ || (host_ && slotIndex_ == chain::ampSlot && host_->apart_);
    const Mode mode = !compiledPreview ? Mode::accurate : isNonRealtime() && !apart ? Mode::preview : Mode::previewLive;
    const bool bipolarFits = previewPrepared_ && outputOnlyPreviewAllowed_ && dynamicsControl_ < 0 && cabledCount == 0
        && !route.linked && inIdx == inSourceIndex_;
    const bool outputAlone = bipolarFits && powerAmpTapIndex_ < 0 && sendNode_ < 0 && !tremolo_ && !lfoEngine_;
    for (const auto& [knob, position] : lightKnobs_)
        if (dynamicsControl_ >= 0 || dynamicsWhole_ || dynamicsCover_) {
            lightLeft_->setKnob(knob, position->load(std::memory_order_relaxed));
            lightRight_->setKnob(knob, position->load(std::memory_order_relaxed));
        }
    for (const auto& [knob, group, throws] : coverSwitches_)
        for (auto* lite : {lightLeft_.get(), lightRight_.get()})
            lite->setKnob(knob, static_cast<float>(switchGroupStates_[static_cast<size_t>(group)]) / static_cast<float>(std::max(1, throws - 1)));
    if (unitBound && dynamicsCover_) {
        auto *left = lightLeft_->sidechain(), *right = wantStereo && numChannels > 1 ? lightRight_->sidechain() : nullptr, *linked = route.linked ? right : nullptr;
        cutInput_.applyGain(0, numSamples, static_cast<float>(inputScale / presetInput));
        left->processWhole(cutInput_.getWritePointer(0), numSamples, linked, linked ? cutInput_.getWritePointer(1) : nullptr);
        if (!right)
            cutInput_.copyFrom(1, 0, cutInput_, 0, 0, numSamples);
        else if (!linked)
            right->processWhole(cutInput_.getWritePointer(1), numSamples);
    }
    // Every engine the block may step plays its mode, the idle ones too, so none starts a block on stale routes.
    for (auto* engine : {leftEngine_.get(), rightEngine_.get(), standbyBusy_ ? nullptr : standbyEngine_.get(), lfoEngine_.get(), lfoRight_.get()})
        if (engine) {
            engine->capBlockWork(sharedCapSteps);
            engine->useRoutes(mode, wdf::route::forMode(mode) & (bipolarFits ? ~0u : ~unsigned{wdf::route::bipolar}) &
                                        (outputAlone ? ~0u : ~unsigned{wdf::route::states}));
            engine->capSolve(compiledPreview);
        }
    std::copy(baseSourceValues_.begin(), baseSourceValues_.end(), svLeft_.begin());
    if (route.processStereo)
        std::copy(baseSourceValues_.begin(), baseSourceValues_.end(), svRight_.begin());
    return true;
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
        standbyEngine_->setLiveControls(standbyPotValues_, standbyVarResValues_, standbyResistorValues_);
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
    if (engine.stepOutputOnly(input, volts))
        return {handOver(volts), nullptr};
    const auto& nodes = engine.step(sources, wdf::Engine::kDefaultMaxIterations, settings.tolerance);
    if (dynamicsControl_ >= 0)
        light->sense = nodes[static_cast<size_t>(dynamicsSense_)];
    if (linkedRight)
        linkedRight->sense = nodes[static_cast<size_t>(dynamicsSenseRight_)];
    return {handOver(nodes[static_cast<size_t>(settings.out)]), &nodes};
}

void LiveWDFPluginProcessor::replayStep(wdf::Engine& engine, std::vector<std::pair<int, double>>& pots,
                                        std::vector<std::pair<int, double>>& varRes, std::vector<std::pair<int, double>>& resistors,
                                        const ControlStep& step, const decltype(potLog_)& log) noexcept {
    if (step.potRow >= 0) {
        pots.clear();
        varRes.clear();
        resistors.clear();
        for (const auto& t : potTargets_)
            (t.varRes ? varRes : pots).emplace_back(t.index, log[static_cast<size_t>(step.potRow)][static_cast<size_t>(t.group)]);
        appendContactMoves(resistors, log[static_cast<size_t>(step.potRow)].back());
        if (!engine.setLiveControls(pots, varRes, resistors))
            liveControlUpdateFailed_.store(true, std::memory_order_relaxed);
        if (lfoEngine_ && &engine == leftEngine_.get()) {
            lfoPotMoves_.clear();
            for (const auto& [group, index] : lfoPots_)
                lfoPotMoves_.emplace_back(index, log[static_cast<size_t>(step.potRow)][static_cast<size_t>(group)]);
            lfoEngine_->setLiveControls(lfoPotMoves_, {});
        } else if (lfoRight_ && &engine == rightEngine_.get()) {
            lfoRightPotMoves_.clear();
            for (const auto& [group, index] : lfoPots_)
                lfoRightPotMoves_.emplace_back(index, log[static_cast<size_t>(step.potRow)][static_cast<size_t>(group)]);
            lfoRight_->setLiveControls(lfoRightPotMoves_, {});
        }
    }
    if (step.retry)
        engine.retryBipolarPreviewAfterAttenuation();
}

} // namespace livewdf
