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
        } else if (tap > 0) {
            const bool device = tap >= 3 && !slot(static_cast<int>(tap - 3) % chain::cabUnit).afterAmp_;
            const auto gain = static_cast<float>(device ? wdf::LiveWDFDocument::kChainVoltsPerFullScale / pedalVoltsPerFullScale : 1.);
            for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                juce::FloatVectorOperations::copyWithMultiply(buffer.getWritePointer(ch), taps_[tap - 1].data() + at, gain, samples);
        } else if (apart_) {
            // The preamp's stand-in load differs from the load at the full circuit's tap.
            buffer.applyGain(static_cast<float>(cutTapGain_));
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
    if (chainBlock_.side && sideActive())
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
    // A reload while playing, All Sound Off, or a modulation device's switch to its Lite, starts from the last sample heard, the step dying away within a fade in.
    if (const auto heard = std::exchange(heardGeneration_, engineGeneration_); (std::exchange(cut_, false) || heard != engineGeneration_ || toLite) && heard != ~0ull && numSamples > 0)
        for (int ch = 0; ch < std::min(numChannels, 2); ++ch)
            easeOffset_[static_cast<size_t>(ch)] = lastHeard_[static_cast<size_t>(ch)] - (1.f - easeMix_[static_cast<size_t>(ch)]) * buffer.getSample(ch, 0);
    ease(buffer, lastHeard_, easeOffset_, easeMix_, held_);
}

void LiveWDFPluginProcessor::ease(juce::AudioBuffer<float>& buffer, std::array<float, 2>& last, std::array<float, 2>& offsets, std::array<float, 2>& mixes, bool& held) noexcept {
    const int numSamples = buffer.getNumSamples();
    if (std::exchange(held, false))
        mixes.fill(1.f), offsets = last;
    const auto easeDecay = static_cast<float>(std::exp(-4. / (kFadeIn * sampleRate_)));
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
    const auto decay = static_cast<float>(std::exp(-4. / (kFadeIn * sampleRate_)));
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
    const unsigned filled = blockSlots_.load(std::memory_order_relaxed), slots = filled | std::exchange(publishedSlots_, filled);
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i)
        if (i != chain::ampSlot && slots >> i & 1u)
            circuitsNs += slots_[static_cast<size_t>(i)]->busyNs_;
    if (!pipelinedBlock_)
        busyNs_ = std::max(0LL, callbackNs - circuitsNs);
    busyNs_ += tailBusyNs_;
    if (!isNonRealtime())
        litePlan_.played(static_cast<float>((pipelinedBlock_ ? circuitsNs + busyNs_ + outputBlockNs_ : callbackNs) / blockNs), pipelinedBlock_,
                         static_cast<float>(hostBlock_ / sampleRate_));
    for (int i = 0; i < static_cast<int>(slots_.size()); ++i) {
        if (!(slots >> i & 1u))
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
    swapStartNs = std::chrono::steady_clock::now().time_since_epoch().count();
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

// Seconds after the block's start that its circuits may take: less when the output effects after them would not fit
// behind it with a reserve for their slow blocks.
double LiveWDFPluginProcessor::cutoffShare(int blockSamples) const noexcept {
    const double block = blockSamples / sampleRate_;
    return std::min(kCircuitShare * block, block - outputSampleCost_.load(std::memory_order_relaxed) * blockSamples - std::min(kOutputReserve, .25 * block));
}

// Every playing circuit runs on its own worker one chunk behind the circuit before it; this thread plays the last
// one and the output effects. The audio thread takes over a job no helper has claimed in time and a claimed one past the
// block's cutoff; a chunk its helper is late to start it plays itself, and the helper carries on with the next.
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
    bool allLite = true;
    unsigned units = 0;
    for (int unit = 0; unit < chain::cabUnit; ++unit)
        if (slotPlaying(unit)) {
            allLite = allLite && liteUnit(unit);
            units |= 1u << unit;
        }
    if (liteReplan_.exchange(false, std::memory_order_relaxed))
        litePlan_ = {};
    if (!litePlan_.helpers(allLite ? units : 0u) && allLite)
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
    if (groups < 2)
        return false;
    const int numSamples = buffer.getNumSamples(), numChannels = buffer.getNumChannels();
    // A helper held between chunks outlives its block. It owns no audio but still reads chainBlock_, so until it is back
    // this thread plays the chain alone; the spin only covers one that is just leaving.
    for (const auto until = std::chrono::steady_clock::now() + std::chrono::microseconds(20);
         std::ranges::any_of(chainWorkers_, &BlockWorker::busy); cpuRelax())
        if (std::chrono::steady_clock::now() >= until)
            return false;
    auto& block = chainBlock_;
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
        return slotPlaying(unit) && liteUnit(unit) && (unit != chain::ampSlot || loopStages || !loopHas(order_, true));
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
    int workers = 0;
    for (int k = lead; k < end; ++k) {
        auto& worker = stages[static_cast<size_t>(k)] == tailPlace ? chainWorkers_.back() : chainWorkers_[static_cast<size_t>(unitAt(k))];
        // The thread's first stage may be a Lite this thread plays: its first Full stage then starts the helper.
        if ((starts[static_cast<size_t>(k)] || k == lead) && !(owned && audioOwned(k)) && slotPlaying(unitAt(k)) && workers < freeCores
            && worker.canPost()) {
            jobs[static_cast<size_t>(workers)] = {this, &worker, workers == 0 ? lead : k, k, 0, 0, &block};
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
    block.side = split && numSamples <= sideIn_.getNumSamples() && sideActive() ? sideIn_.getArrayOfWritePointers() : nullptr;
    pipelineChunk_ = true;
    for (int ch = 0; ch < numChannels; ++ch)
        juce::FloatVectorOperations::copy(block.plane[static_cast<size_t>(ch)], buffer.getReadPointer(ch), numSamples);
    for (int k = 0; k < lead; ++k) {
        run(k, 0, numSamples);
        block.next[static_cast<size_t>(k)].store(numSamples, std::memory_order_relaxed);
        block.ready[static_cast<size_t>(k)].store(numSamples, std::memory_order_relaxed);
    }
    // Ranks count per instance, so several would pin their heaviest helpers to the same core.
    const bool pins = aloneInHost();
    for (int w = 0; w < workers; ++w) {
        jobs[static_cast<size_t>(w)].worker->place(pins ? chain::rank(std::span<const ChainJob>(jobs.data(), static_cast<size_t>(workers)), static_cast<size_t>(w)) : -1);
        jobs[static_cast<size_t>(w)].worker->post(jobs[static_cast<size_t>(w)]);
    }
    const auto lateLimit = std::chrono::nanoseconds(static_cast<long long>(PIPELINE_CHUNK * 1.0e9 / sampleRate_));
    bool tookUnclaimed = false, tookLate = false;
    // A helper's misses count blocks: the audio thread can take its stage back every chunk.
    unsigned missed = 0, away = 0; // away: the helpers this thread played a chunk for and has not seen inside one since, so it does not wait for them again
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
    int lo = jobs[static_cast<size_t>(workers - 1)].hi + 1;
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
            // The first stage without this chunk is the one everything waits for.
            int blocked = lo - 1;
            while (blocked > 0 && block.ready[static_cast<size_t>(blocked - 1)].load(std::memory_order_acquire) < to)
                --blocked;
            int owner = late;
            while (jobs[static_cast<size_t>(owner)].lo > blocked)
                --owner;
            if (claimed && block.next[static_cast<size_t>(blocked)].load(std::memory_order_relaxed) >= to) {
                deadline = spun + lateLimit;
                away &= ~(1u << owner);
            } else if (claimed && (spun >= std::min(cutoff, deadline) || (away >> owner & 1u))) {
                if (int claim = from; block.next[static_cast<size_t>(blocked)].compare_exchange_strong(claim, to, std::memory_order_relaxed)) {
                    if (spun >= cutoff) miss(owner);
                    tookLate = true;
                    away |= 1u << owner;
                    run(blocked, from, to);
                    block.ready[static_cast<size_t>(blocked)].store(to, std::memory_order_release);
                    deadline = std::chrono::steady_clock::now() + lateLimit;
                }
                continue;
            }
            if (spun < (claimed ? cutoff : deadline)) {
                // The finished samples' output effects instead of spinning, so they overlap a slow helper.
                if (from - outputDone >= outputPiece) {
                    output(from);
                    deadline += std::chrono::steady_clock::now() - spun;
                } else {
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
                deadline = std::chrono::steady_clock::now() + lateLimit;
                continue;
            }
            miss(late);
            (claimed ? tookLate : tookUnclaimed) = true;
            const int taken = block.next[static_cast<size_t>(lo - 1)].exchange(numSamples, std::memory_order_relaxed);
            // Acquire: the stage's thread finishes the chunk it holds and then never touches it again.
            const auto takeOver = std::chrono::steady_clock::now();
            // Past a chunk's time it sleeps: that thread can be pinned to this core below this one's priority, and a spin would never let it finish.
            while (block.ready[static_cast<size_t>(lo - 1)].load(std::memory_order_acquire) < taken)
                if (std::chrono::steady_clock::now() - takeOver < lateLimit)
                    cpuRelax();
                else
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
            const auto took = std::chrono::steady_clock::now();
            waitNs_[0].fetch_add(std::max(0LL, static_cast<long long>((took - std::max(takeOver, cutoff)).count())), std::memory_order_relaxed);
            CpuMeter::waitedNs() += (took - takeOver).count();
            --lo;
            deadline = std::chrono::steady_clock::now() + lateLimit;
        }
        for (int k = lo; k < count; ++k)
            if (const int done = block.ready[static_cast<size_t>(k)].load(std::memory_order_relaxed); done < to) {
                run(k, done, to);
                block.ready[static_cast<size_t>(k)].store(to, std::memory_order_relaxed);
            }
    }
    output(numSamples);
    for (int w = 0; w < workers; ++w) {
        // No join: every chunk is played, and a held helper has none left to claim.
        jobs[static_cast<size_t>(w)].worker->takeBack();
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
    cpu_.active.store(1 + workers, std::memory_order_relaxed);
    pipelineChunk_ = false;
    pipelinedBlock_ = true;
    return true;
}

void LiveWDFPluginProcessor::playChainStage(ChainBlock& block, int k, int from, int to, long long* busyNs) noexcept {
    const auto begin = std::chrono::steady_clock::now();
    const long long waited = CpuMeter::waitedNs();
    float* const* planes = block.plane.data() + 2 * k;
    for (int ch = 0; ch < block.channels; ++ch)
        juce::FloatVectorOperations::copy(planes[2 + ch] + from, planes[ch] + from, to - from);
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
    auto& block = *job.block;
    const int numSamples = block.samples;
    for (int from = 0, to; from < numSamples; from = to) {
        to = std::min(numSamples, from + PIPELINE_CHUNK);
        // Until stage k can play this chunk, its own last one included, or the audio thread has claimed it.
        const auto waitFor = [&](int k) {
            while (((k > 0 && block.ready[static_cast<size_t>(k - 1)].load(std::memory_order_acquire) < to)
                    || block.ready[static_cast<size_t>(k)].load(std::memory_order_acquire) < from)
                   && block.next[static_cast<size_t>(k)].load(std::memory_order_relaxed) == from)
                cpuRelax();
        };
        const auto spun = std::chrono::steady_clock::now();
        waitFor(job.lo);
        const auto ready = std::chrono::steady_clock::now();
        waitNs_[1].fetch_add(std::max(0LL, static_cast<long long>((ready - std::max(spun, block.cutoff)).count())), std::memory_order_relaxed);
        CpuMeter::waitedNs() += (ready - spun).count();
        if (chainStall_)
            chainStall_(job.lo, from, false);
        for (int k = job.lo; k <= job.hi; ++k) {
            waitFor(k);
            int claim = from;
            if (!block.next[static_cast<size_t>(k)].compare_exchange_strong(claim, to, std::memory_order_relaxed))
                continue;
            if (chainStall_)
                chainStall_(k, from, true);
            playChainStage(block, k, from, to, &job.busyNs);
            block.ready[static_cast<size_t>(k)].store(to, std::memory_order_release);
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
        && std::equal(buffer.getReadPointer(0), buffer.getReadPointer(0) + buffer.getNumSamples(), buffer.getReadPointer(1))
        && std::ranges::all_of(feed_, [&](const Lanes& feed) { return feed[0] == feed[1] || std::equal(feed[0], feed[0] + buffer.getNumSamples(), feed[1]); });
    r.processStereo = wantStereo && (rightEngine_ != nullptr || eqLight_) && !r.lightOnly && (!r.modulationPlays || (lfoRight_ && !r.modulationLite))
        && !r.linked && !r.lanesShared;
    return r;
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

bool LiveWDFPluginProcessor::sideActive() noexcept {
    int state = sideState_.load(std::memory_order_acquire);
    if (state == 9)
        sideState_.compare_exchange_strong(state, 3, std::memory_order_release);
    return state != 0 && state != 3 && state != 9 && side_;
}

bool LiveWDFPluginProcessor::takeSideInput(const juce::AudioBuffer<float>& buffer) noexcept {
    // The head can already be on the next chunk when the tail mixes this one.
    if (!host_ && ampPart == AmpPart::head) {
        if (auto side = chainBlock_.side)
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

// The Lites beside a switch play its input as the Lite-only path does, and the mix moves to whichever side the switch has reached.
void LiveWDFPluginProcessor::playSide(juce::AudioBuffer<float>& buffer, bool wantStereo, double inGain, double outputScale, bool matchOutput) noexcept {
    auto& s = *side_;
    const int numSamples = buffer.getNumSamples(), lanes = std::min(buffer.getNumChannels(), 2);
    const bool tail = !host_ && ampPart == AmpPart::tail;
    juce::AudioBuffer<float> lite(tail ? chainBlock_.side : sideIn_.getArrayOfWritePointers(), lanes, tail ? tailChunkEnd - numSamples : 0, numSamples);
    if (s.preampOn) {
        lite.applyGain(static_cast<float>(inGain));
        playLayers(*s.preamp, *s.preampRight, s.preampKnobs, lite, wantStereo);
        lite.applyGain(static_cast<float>(matchOutput ? 1. / s.trim : s.volts * outputScale));
    }
    if (s.whole)
        lite.applyGain(static_cast<float>(inGain));
    if (s.lightOn)
        playLayers(*s.light, *s.lightRight, s.lightKnobs, lite, wantStereo);
    fadeSide(buffer, lite);
}

// Moves the mix between the main path and the one beside it to where the switch is, equal gain, and steps the switch on.
void LiveWDFPluginProcessor::fadeSide(juce::AudioBuffer<float>& buffer, const juce::AudioBuffer<float>& other) noexcept {
    const int numSamples = buffer.getNumSamples(), state = sideState_.load(std::memory_order_relaxed), left = sideLeft_.load(std::memory_order_relaxed);
    const float target = state == 1 || (state >= 5 && state <= 7) ? 1.f : 0.f, step = static_cast<float>(1. / (kFadeOut * sampleRate_));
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

// What takes over fades in once both have been within a decibel for 50 ms, so a gate is as open and a compressor as far down.
void LiveWDFPluginProcessor::fadeTakeOver(juce::AudioBuffer<float>& buffer) noexcept {
    auto& t = takeOver_;
    const int numSamples = buffer.getNumSamples(), lanes = std::min(buffer.getNumChannels(), 2);
    const juce::AudioBuffer<float> next(sideIn_.getArrayOfWritePointers(), lanes, numSamples);
    const double settle = kSwitchWarm * sampleRate_, fade = .01 * sampleRate_;
    for (const size_t i : {0u, 1u})
        t.power[i] += (meanSquare(i ? next : buffer, t.filter[i]) - t.power[i]) * std::min(1., numSamples / settle);
    const bool alike = std::max(t.power[0], t.power[1]) > 1e-10 && std::abs(10. * std::log10((t.power[1] + 1e-12) / (t.power[0] + 1e-12))) < 1.;
    t.alike = alike ? t.alike + numSamples : 0;
    t.played += numSamples;
    if (t.mix == 0.f && t.alike < settle && t.played < kOverloadWindow * sampleRate_)
        return;
    const float from = t.mix;
    for (int c = 0; t.fades && c < lanes; ++c) {
        t.mix = from;
        for (int i = 0; i < numSamples; ++i) {
            t.mix = std::min(t.mix + static_cast<float>(1. / fade), 1.f);
            float& out = buffer.getWritePointer(c)[i];
            out += (.5f - .5f * std::cos(juce::MathConstants<float>::pi * t.mix)) * (next.getSample(c, i) - out);
        }
    }
    t.done = t.done || !t.fades || t.mix >= 1.f;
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
    LiveWDFPluginProcessor& p;
    const BlockSetup& setup;
    const int numSamples;
    double targetPad = 1., paddedInputScale = 0., makeup = 1.;
    bool padSettled = false;
    // No control moves between here and the next that `advanceControls` takes: read before the two lanes run.
    bool still = false;
    const StepSettings settings{setup.inIdx, p.outNodeIndex_, setup.solveTolerance};
    const int color = p.lfoColorGroup_ < 0 ? 0 : p.switchGroupStates_[static_cast<size_t>(p.lfoColorGroup_)];
    // Set by the one-core path when stereo plays the modulation Lite: the right channel's samples, played in place.
    float* rightLite = nullptr;
    int rightAt = 0;
    size_t voiceAt = 0, sharedPlayed = 0;
    OutputSample lastLeft{};
    float *leftData = nullptr, *rightData = nullptr;
    const double sendDcAlpha = 10. * juce::MathConstants<double>::pi / p.sampleRate_;
    double linkedRight = 0.;
    int chunkFrom = 0;
    const int oversampling = !p.useHalfBand_ && setup.activeOversampler ? p.currentOversamplingFactor_ : 1;
    // What the right lane writes, on its own cache line: the left lane writes its fields on the other core at the same time.
    alignas(64) long long rightAcSample = 0;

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
        return p.eqLight_ && !p.useHalfBand_ && oversampling == 1 && !setup.route.linked && !setup.route.modulationPlays;
    }
    // The engine's output follows the main input alone, and nothing beside it is stepped or read by the sample.
    bool spansFit() const {
        return still && !p.eqLight_ && oversampling == 1 && setup.inIdx >= 0 && !setup.route.linked && !setup.route.modulationPlays && !setup.cabledCount
            && !setup.playsCv && !p.voices_ && p.acSources_.empty() && p.dynamicsControl_ < 0 && p.sendNode_ < 0
            && p.railFollow_.empty();
    }
    // With no control moving either, one scale does for the block and stereo's lanes play together; returns where it stopped.
    int playStillEq(int from, int to, float& peak) {
        const bool both = setup.route.processStereo;
        still = !p.potsMoving_ && !p.previewPadGain_.isSmoothing();
        const double scale = paddedInputScale, gainMakeup = makeup;
        const float outputScale = setup.outputScale;
        for (int n = 0; still && eqAlone() && from < to && (n = p.eqLeft_.ready(to - from)) > 0 && (!both || (n = p.eqRight_.ready(n)) > 0); from += n) {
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
        // that long to settle at Rate max with Color on.
        const int warmSamples = static_cast<int>(2. * p.sampleRate_);
        int& warm = p.modulationLanes_[lane].warm;
        const bool warming = !route.modulationLite && mix >= 1. && warm < warmSamples;
        warm = route.modulationLite ? 0 : warm + warming;
        // Lite and Full cross-fade over the fit's lead-in: the out biquad's highpass is slow, so a shorter fade steps.
        constexpr double modulationStep = 1. / 8192.;
        if (!warming)
            mix = std::clamp(mix + (route.modulationLite || warm < warmSamples ? modulationStep : -modulationStep), 0., 1.);
        const bool runFull = mix < 1. || warming;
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
    OutputSample solveAlone(wdf::Engine& engine, std::vector<double>& sources, double sample, double scale) {
        if (p.stillness_.still())
            return {p.stillness_.rest(), nullptr};
        const auto result = solve(engine, sources, sample, scale);
        if (p.midiCv_.held() < 0)
            p.stillness_.watch(engine, result.volts);
        return result;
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
                if (advanceControls(true) && p.eqLight_)
                    p.turnEq(false);
                scale = paddedInputScale;
                gainMakeup = makeup;
                return;
            }
            const auto& step = p.controlLog_[static_cast<size_t>(at - chunkFrom)];
            if (engine)
                p.replayStep(*engine, right ? p.rightPotMoves_ : p.potMoves_, right ? p.rightVarResMoves_ : p.varResMoves_,
                             right ? p.rightResistorMoves_ : p.resistorMoves_, step, p.potLog_);
            if (p.eqLight_ && step.potRow >= 0)
                p.turnEq(right, p.potLog_[static_cast<size_t>(step.potRow)].data());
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
                sources[setup.cabled[j].source] = setup.cabled[j].lanes[right][at] * scale;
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
            const bool mono = !right && !setup.route.processStereo && !setup.route.linked && !rightLite;
            const bool alone = mono && kVoiceRest && setup.playsCv && !p.voices_ && setup.compiledPreview && setup.cabledCount == 0 && !setup.route.modulationPlays
                && p.sendNode_ < 0; // a send jack reads a solved node
            if (!right && !alone && p.stillness_.still()) // solved for another reason, it may no longer stand where it rested
                p.stillness_.wake();
            const auto result = mono && p.voices_ ? solveShared(*engine, sources, x, scale)
                : alone ? solveAlone(*engine, sources, x, scale) : solve(*engine, sources, x, scale);
            if (right)
                return result;
            lastLeft = result;
            if (p.voices_ && result.nodes)
                p.voices_->record(at, *result.nodes);
            // The send jack's voltage in the input's units, as the next device takes a signal.
            if (p.send_ && p.sendNode_ >= 0 && result.nodes) {
                const double volts = (*result.nodes)[static_cast<size_t>(p.sendNode_)];
                p.sendDc_ = std::isnan(p.sendDc_) ? volts : p.sendDc_ + (volts - p.sendDc_) * sendDcAlpha;
                p.send_[at] = static_cast<float>((volts - p.sendDc_) / scale);
            }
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
        const bool spans = engine && spansFit();
        for (size_t s = static_cast<size_t>(from * oversampling); engine && s < static_cast<size_t>(to * oversampling); ++s) {
            const int at = static_cast<int>(s) / oversampling;
            if (constexpr int span = wdf::detail::modeSpan; spans && at + span <= to && engine->stepsModes()) {
                std::array<double, span> volts;
                for (int i = 0; i < span; ++i)
                    volts[static_cast<size_t>(i)] = data[at + i] * scale;
                if (const int n = engine->stepStates(sources.data(), sources.size(), static_cast<size_t>(setup.inIdx), volts.data())) {
                    for (int i = 0; i < n; ++i) {
                        data[at + i] = static_cast<float>(compensate(volts[static_cast<size_t>(i)], gainMakeup)) * setup.outputScale;
                        peak = std::max(peak, std::abs(data[at + i]));
                    }
                    if (!right)
                        lastLeft = {volts[static_cast<size_t>(n - 1)], nullptr};
                    s += static_cast<size_t>(n - 1);
                    continue;
                }
            }
            if (s % static_cast<size_t>(oversampling) == 0)
                controls(at);
            const auto result = solveAt(at, (s + 1.) / (numSamples * oversampling), linked ? rightData[s] * scale : 0., data[s]);
            data[s] = static_cast<float>(compensate(result.volts, gainMakeup)) * setup.outputScale;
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
        if (sidechainBusEnabled()) {
            const auto key = getBusBuffer(buffer, true, 1);
            sidechain_ = {key.getReadPointer(0), key.getReadPointer(key.getNumChannels() - 1)};
        }
        processBlock(main, midiMessages);
        sidechain_ = {};
        return;
    }
    // All Sound Off cuts the voices at a block's start, so a block that holds one later is played in parts.
    const auto nextCut = [&](int after) {
        for (const auto event : midiMessages)
            if (event.samplePosition > after && wdf::MidiCv::soundOff(event.data, event.numBytes))
                return std::min(event.samplePosition, buffer.getNumSamples());
        return buffer.getNumSamples();
    };
    if (nextCut(0) < buffer.getNumSamples()) {
        for (int from = 0, to; from < buffer.getNumSamples(); from = to) {
            to = nextCut(from);
            juce::AudioBuffer<float> part(buffer.getArrayOfWritePointers(), buffer.getNumChannels(), from, to - from);
            cutMidi_.clear();
            cutMidi_.addEvents(midiMessages, from, to - from, -from);
            processBlock(part, cutMidi_);
        }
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
        const unsigned filled = cabled_.load(std::memory_order_relaxed) ? everySlot
            : loadedSlots_.load(std::memory_order_acquire) | 1u << chain::ampSlot | everySlot << chain::cabUnit;
        blockSlots_.store(filled, std::memory_order_relaxed);
        for (size_t i = 0; i < slots_.size(); ++i)
            if (slots_[i] && filled >> i & 1u) {
                slots_[i]->hostBlock_ = numSamples;
                slots_[i]->blockAt_ = 0;
            }
        if (const auto taken = static_cast<size_t>(numSamples); chain::rig && filled == everySlot && taken <= taps_.front().size()) {
            std::copy_n(buffer.getReadPointer(0), taken, taps_[0].begin());
            if (sidechain_[0]) {
                std::copy_n(sidechain_[0], taken, taps_[1].begin());
                std::copy_n(sidechain_[1], taken, taps_[sidechainRight].begin());
            }
        }
    }
    BlockSetup setup;
    auto& [compiledPreview, matchOutput, wantStereo, playsCv, voicePlays, dryAvailable, meterGainReduction,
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
        takeOver_.done = takeOver_.plays;
        easeReload(buffer);
        if (!(pipelineChunk_ && loopStaged_))
            playUnits(buffer, ampAt_ + 1, loopEndAt_);
        return processOutputEffects(buffer);
    }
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
    // Going to its Lite a modulation device lets go of Full at once: the Lite plays from here with Full's sweep and echoes,
    // and the ease below carries the last sample heard into it. A synth voice's Lite keeps its fade.
    const bool toLite = route.modulationLite && !voiceLoaded_ && std::min(modulationLanes_[0].mix, modulationLanes_[1].mix) < 1.;
    if (toLite) {
        for (const bool lane : {false, true})
            if (modulationLanes_[lane].mix == 0.) {
                (lane ? modulationRight_ : modulation_).reset();
                auto& bbd = lane ? bbdRight_ : bbd_;
                bbd.settle();
                modulationLanes_[lane].cold = true;
                if (auto* full = lane ? rightEngine_.get() : leftEngine_.get(); full && (!lane || wantStereo))
                    bbd.exchange(*full, true);
            }
        if (modulationLanes_[0].mix == 0.)
            run.followFull(*leftEngine_, *lfoEngine_);
        for (auto& lane : modulationLanes_)
            lane.mix = 1.;
    }
    struct CountCapped {
        LiveWDFPluginProcessor& p;
        long long before = capped();
        long long capped() const {
            long long sum = 0;
            for (const auto* engine : {p.leftEngine_.get(), p.rightEngine_.get(), p.lfoEngine_.get(), p.lfoRight_.get()})
                sum += engine ? engine->cappedCount() : 0;
            return sum;
        }
        ~CountCapped() {
            if (const auto more = capped() - before; more != 0)
                (p.host_ ? p.host_ : &p)->cpu_.capped.fetch_add(more, std::memory_order_relaxed);
        }
    } countCapped{*this};
    juce::dsp::AudioBlock<float> processed = block;
    if (!useHalfBand_ && activeOversampler)
        processed = activeOversampler->processSamplesUp(block);
    float* const leftData = run.leftData = processed.getChannelPointer(0);
    float* const rightData = run.rightData = (numChannels > 1) ? processed.getChannelPointer(1) : nullptr;
    if (!route.processStereo && !route.lightOnly) {
        run.rightLite = route.modulationPlays && lfoEngine_ && wantStereo && rightEngine_ ? rightData : nullptr;
        const int from = run.playStillEq(0, numSamples, maxAbsOut);
        maxAbsOut = std::max(maxAbsOut, run.runChannel(false, from, numSamples));
        if (route.modulationPlays) {
            modulationLanes_[1] = {modulationLanes_[0].mix, modulationLanes_[1].held, modulationLanes_[0].warm, modulationLanes_[0].paused};
            if (lfoRight_)
                lfoRight_->copyStateFrom(*lfoEngine_);
        }
        if (rightData && !run.rightLite && !route.linked)
            std::copy(leftData, leftData + processed.getNumSamples(), rightData);
        if (rightFollowsLeft_ && eqLight_)
            eqRight_.idle(numSamples, eqLeft_);
    }
    for (int from = 0; route.processStereo && from < numSamples; from += kControlChunk)
        maxAbsOut = std::max(maxAbsOut, run.runStereoChunk(from, std::min(numSamples, from + kControlChunk)));
    publishProbes(run.lastLeft, run.settings.out);
    signalActivity_.store(std::min(1.0f, maxAbsOut * 0.5f), std::memory_order_relaxed);
    if ((host_ ? host_ : this)->paced_ && compiledPreview && !previewPrepared_ && std::chrono::steady_clock::now() - solveStart >
            std::chrono::duration<double>(numSamples / sampleRate_))
        ++previewLoadOverruns_;
    if (activeOversampler) {
        activeOversampler->processSamplesDown(block);
    } else if (useHalfBand_) {
        juce::dsp::ProcessContextReplacing<float> context(block);
        // A Lite alone never went through the half-band filters, so it waits their whole latency.
        (route.lightOnly ? liteDelay_ : halfBandPadding_).process(context);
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
    }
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
        auto& left = *lightLeft_->sidechain();
        const auto key = cabledCount > 0 && dynamicsKey_ > 0. ? DynamicsLight::Key{cabled[0].lanes, dynamicsKey_ * inputScale / presetInput} : DynamicsLight::Key{};
        if (route.linked && wantStereo)
            left.processWhole(buffer.getWritePointer(0), numSamples, lightRight_->sidechain(), buffer.getWritePointer(1), key);
        else if (twoLanes)
            left.processApart(buffer.getWritePointer(0), numSamples, *lightRight_->sidechain(), buffer.getWritePointer(1), key);
        else {
            left.processWhole(buffer.getWritePointer(0), numSamples, nullptr, nullptr, key);
            if (numChannels > 1)
                buffer.copyFrom(1, 0, buffer, 0, 0, numSamples);
        }
    }
    if (side)
        playSide(buffer, wantStereo, inputScale / presetInput, outputScale, matchOutput);
    if (takeOver_.plays)
        fadeTakeOver(buffer);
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

void LiveWDFPluginProcessor::silenceVoices() noexcept {
    if (voices_)
        voices_->silence();
    else if (voiceLoaded_)
        voiceLite_.reset(), voiceSkipped_ = 0;
    for (auto* engine : {leftEngine_.get(), rightEngine_.get()})
        if (engine)
            engine->silence();
    halfBandOversamplerL_.reset();
    halfBandOversamplerR_.reset();
    halfBandPadding_.reset();
    liteDelay_.reset();
    if (auto* oversampler = activePolyphaseOversampler())
        oversampler->reset();
    cut_ = true;
}

bool LiveWDFPluginProcessor::prepareBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages, int numChannels, int numSamples,
                                          BlockSetup& setup) {
    auto& [compiledPreview, matchOutput, wantStereo, playsCv, voicePlays, dryAvailable, meterGainReduction,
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
            arrangeChain();
            postGain_ = gainAt_ >= 0 ? outputGain : 1.0f;
            if (playChainPipelined(buffer, inputGain))
                return false;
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
    wantStereo = stereoRequested && numChannels > 1;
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
        const bool modernKeys = *modernKeys_ > .5f;
        midiCv_.setBendRange(*bendRange_);
        midiCv_.setModern(modernKeys);
        if (voices_)
            voices_->followMidi(*bendRange_, *velocityLevel_ / 100., *velocityCutoff_ / 100., modernKeys);
        bool silent = false; // a host sends All Sound Off on all sixteen channels
        const auto send = [&](int offset, const std::uint8_t* bytes, int size) {
            midiCv_.play(offset, bytes, size);
            if (voices_)
                voices_->setLegato(keyboard_.running()), voices_->play(offset, bytes, size);
            if (wdf::MidiCv::soundOff(bytes, size) && !std::exchange(silent, true))
                silenceVoices();
            else if (size > 2 && (bytes[0] & 0xf0) == 0x90 && bytes[2] > 0)
                silent = false;
            voiceQuiet_ = sharedQuiet_ = 0;
            stillness_.wake(static_cast<int>(offset * acSampleRate_ / sampleRate_));
        };
        const auto heard = [&] { return voices_ ? voices_->held() : midiCv_.held(); };
        const auto play = [&](int offset, const std::uint8_t* bytes, int size) { keyboard_.play(offset, bytes, size, heard(), send); };
        keyboard_.start(heard(), send);
        for (const auto& held : std::span(heldMidi_).first(heldMidiCount_))
            play(0, held.bytes.data(), held.size);
        if (std::exchange(smokeNote_, false)) {
            const std::uint8_t noteOn[] = {0x90, 60, 100};
            play(0, noteOn, 3);
        }
        for (const auto event : midiMessages)
            play(event.samplePosition, event.data, event.numBytes);
        keyboard_.finish(numSamples, send);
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
    // The voice Lite plays every block from the CV Full reads, so a switch finds the same note.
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
    const auto* shadow = canProcess && numSamples <= sideIn_.getNumSamples() ? shadow_.load(std::memory_order_acquire) : nullptr;
    takeOver_.plays = shadow != nullptr;
    if (shadow) {
        const double pad = previewPadGain_.getCurrentValue();
        (*shadow)(buffer, inputScale * pad, outputScale * (levelMakeup || (matchOutput && !afterAmp_) ? takeOverLevel_ : 1.) / pad, inputScale / presetInput, wantStereo);
    }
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
    // The voices play first, the shared parts after from their sums.
    int sharedCapSteps = capSteps;
    if (voices_ && playsCv) {
        const int voiceCapSteps = voices_->lite() ? 0 : (capSteps + 1) / 2;
        if (capSteps > 1) // 0 would lift the cap
            sharedCapSteps -= voiceCapSteps;
        for (size_t i = 0; i < patches_.size() && patches_[i]; ++i)
            voices_->patch(i, juce::roundToInt(patches_[i]->load(std::memory_order_relaxed)));
        voices_->plug(*extNoise_ > .5f ? nullptr : buffer.getReadPointer(0));
        voices_->finish(numSamples, midiCv_, voiceCapSteps, wdf::Engine::kDefaultMaxIterations, solveTolerance,
            !compiledPreview ? wdf::route::Mode::accurate : isNonRealtime() ? wdf::route::Mode::preview : wdf::route::Mode::previewLive);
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
    if (const int steps = static_cast<int>(std::lround(numSamples * eqRate_ / sampleRate_)); isNonRealtime()
        && ((eqLight_ && eqLeft_.takesWithin(steps)) || (warps() && warpLeft_.takesWithin(steps))) && eqRests(numSamples))
        deriveEqLight(true);
    if (eqLight_ || warps()) {
        turnEq(false);
        if (eqLight_ ? !rightIdle_ : !warpFollows_)
            turnEq(true);
    }
    // The jack the chain feeds, and the cable audio the host set for the other jacks.
    const auto feeds = feeds_.load(std::memory_order_relaxed);
    const size_t chainJack = std::min<size_t>(feeds >> 24, kJacks - 1);
    inIdx = jackSources_[chainJack] >= 0 ? jackSources_[chainJack] : inSourceIndex_;
    for (size_t j = 0; j < kJacks; ++j)
        if (feed_[j][0] && j != chainJack && jackSources_[j] >= 0) {
            cabled[cabledCount++] = {static_cast<size_t>(jackSources_[j]), feed_[j]};
            if (jackSourcesRight_[j] >= 0)
                cabled[cabledCount++] = {static_cast<size_t>(jackSourcesRight_[j]), {feed_[j][1], feed_[j][1]}};
        }
    // Bipolar Preview is a function of the main input alone.
    using Mode = wdf::route::Mode;
    const bool apart = apart_ || (host_ && slotIndex_ == chain::ampSlot && host_->apart_);
    const Mode mode = !compiledPreview ? Mode::accurate : isNonRealtime() && !apart ? Mode::preview : Mode::previewLive;
    const bool stepsAlone = previewPrepared_ && dynamicsControl_ < 0;
    const bool bipolarFits = stepsAlone && !route.linked && outputOnlyPreviewAllowed_ && cabledCount == 0 && inIdx == inSourceIndex_;
    // Read nodes come with a junction state step alone, which plays a cabled source like any other.
    const bool statesFit = (bipolarFits && sendNode_ < 0) || (stepsAlone && !readNodes_.empty());
    for (const auto& [knob, position] : lightKnobs_)
        if (dynamicsControl_ >= 0 || dynamicsWhole_) {
            lightLeft_->setKnob(knob, position->load(std::memory_order_relaxed));
            lightRight_->setKnob(knob, position->load(std::memory_order_relaxed));
        }
    for (const auto& [knob, group, throws] : liteSwitchKnobs_)
        for (auto* lite : {lightLeft_.get(), lightRight_.get()})
            lite->setKnob(knob, static_cast<float>(switchGroupStates_[static_cast<size_t>(group)]) / static_cast<float>(std::max(1, throws - 1)));
    // Every engine the block may step plays its mode, the idle ones too, so none starts a block on stale routes.
    for (auto* engine : {leftEngine_.get(), rightEngine_.get(), lfoEngine_.get(), lfoRight_.get()})
        if (engine) {
            engine->capBlockWork(sharedCapSteps);
            engine->useRoutes(mode, wdf::route::forMode(mode) & (bipolarFits ? ~0u : ~unsigned{wdf::route::bipolar}) &
                                        (statesFit ? ~0u : ~unsigned{wdf::route::states}));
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
