#include "PluginProcessor.h"

namespace livewdf {
using Mode = wdf::StateWalk::Mode;
using enum SnapshotResult;

void LiveWDFPluginProcessor::setSnapshotSlots(int count) {
    snapshotSlots_.store(std::clamp(count, 0, 16), std::memory_order_relaxed);
    makeSnapshots();
}

// Off the audio thread, which finds the sizes: what the output effects play now is its own to read.
void LiveWDFPluginProcessor::makeSnapshots() {
    for (auto& slot : slots_)
        if (slot) {
            slot->snapshotSlots_.store(snapshotSlots_.load(std::memory_order_relaxed), std::memory_order_relaxed);
            slot->makeSnapshots();
        }
    Snapshot blank;
    SnapshotCircuit circuit;
    {
        const std::lock_guard lock(engineMutex_);
        circuit = snapshotCircuit();
        blank.twins = snapshotTwins();
        for (auto* lite : {lightLeft_.get(), lightRight_.get()})
            if (const auto* dynamics = lite ? lite->sidechain() : nullptr)
                blank.dynamics.push_back(*dynamics);
    }
    blank.bytes.resize(snapshotBytes_.load(std::memory_order_relaxed));
    std::vector<Snapshot> fresh(static_cast<size_t>(snapshotSlots_.load(std::memory_order_relaxed)), blank);
    const std::lock_guard lock(engineMutex_);
    snapshots_.swap(fresh);
    snapshotsFor_ = circuit;
}

// A switch's glide stays where it is: its throw is the message thread's to set.
void LiveWDFPluginProcessor::walkState(wdf::StateWalk& walk) {
    for (auto* engine : {leftEngine_.get(), rightEngine_.get(), lfoEngine_.get(), lfoRight_.get()})
        if (engine)
            engine->walkState(walk);
    for (auto* lite : {lightLeft_ ? lightLeft_->layers() : nullptr, lightRight_ ? lightRight_->layers() : nullptr, preampLeft_.get(), preampRight_.get()})
        if (lite && lite->loaded())
            lite->walkState(walk);
    for (auto* eq : {&eqLeft_, &eqRight_, &warpLeft_, &warpRight_})
        eq->walkState(walk);
    if (tremolo_)
        tremolo_->walkState(walk);
    walk(rightFollowsLeft_), walk(warpFollows_), walk(modulationLanes_), walk(acSampleCounter_);
    walk(railFollow_), walk(railSum_), walk(railCount_), walk(sendDc_), walk(sharedQuiet_), walk(sharedRest_);
    walk(noiseGate_), walk(dryDelaySamples_);
    walk(lastHeard_), walk(easeOffset_), walk(easeMix_), walk(held_), walk(headLast_), walk(headOffset_), walk(headMix_), walk(headHeld_);
    outputEffects_.walkState(walk, echoDevice());
}

// Last in a slot, so a restore can leave them out.
void LiveWDFPluginProcessor::walkKnobs(wdf::StateWalk& walk) noexcept {
    for (int i = 0; i < potControlCount_; ++i) {
        auto& position = potControls_[static_cast<size_t>(i)].position;
        const double now = position.getCurrentValue();
        walk(position);
        // The next sample's knob update takes it to the engines.
        if (walk.mode == Mode::restore && (position.isSmoothing() || position.getCurrentValue() != now))
            potsMoving_ = true, samplesUntilPotUpdate_ = 0;
    }
}

SnapshotResult LiveWDFPluginProcessor::snapshotReady(int slot, Mode mode) noexcept {
    if (voices_ || !midiCv_.ports().empty() || dsp_.load(std::memory_order_relaxed) == Dsp::nam || activePolyphaseOversampler()
        || !outputEffects_.canSnapshot(outputEffectSettings()))
        return unsupported;
    const int side = sideState_.load(std::memory_order_acquire);
    if (preparing_.load(std::memory_order_acquire) || swap_.load(std::memory_order_acquire) != Swap::idle || (side != 0 && side != 3)
        || shadow_.load(std::memory_order_acquire) || throwState_.load(std::memory_order_acquire) == 2
        || std::ranges::any_of(modulationLanes_, [](const ModulationLane& lane) { return lane.mix > 0. && lane.mix < 1.; }))
        return busy;
    wdf::StateWalk walk;
    walkState(walk), walkKnobs(walk);
    if (mode == Mode::restore) {
        const auto* kept = slot >= 0 && slot < static_cast<int>(snapshots_.size()) ? &snapshots_[static_cast<size_t>(slot)] : nullptr;
        return kept && kept->circuit == snapshotCircuit() && kept->used == walk.bytes ? ok : rejected;
    }
    if ((host_ ? host_ : this)->snapshotSlots_.load(std::memory_order_relaxed) == 0)
        return rejected;
    if (snapshots_.empty() || snapshotsFor_ != snapshotCircuit() || snapshots_.front().bytes.size() < walk.bytes) {
        snapshotBytes_.store(walk.bytes, std::memory_order_relaxed);
        (host_ ? host_ : this)->snapshotsShort_.store(true, std::memory_order_release);
        return busy;
    }
    if (mode == Mode::save && (slot < 0 || slot >= static_cast<int>(snapshots_.size())))
        return rejected;
    // A turned EQ plays what the walk leaves out; a restore may land there, as the turn is what it was called for.
    return eqLeft_.still() && eqRight_.still() && warpLeft_.still() && warpRight_.still() ? ok : busy;
}

void LiveWDFPluginProcessor::moveSnapshot(int slot, Mode mode, bool knobs) noexcept {
    auto& kept = snapshots_[static_cast<size_t>(slot)];
    const bool save = mode == Mode::save;
    wdf::StateWalk walk{mode, kept.bytes.data()};
    walkState(walk);
    if (knobs)
        walkKnobs(walk);
    if (save)
        kept.circuit = snapshotCircuit(), kept.used = walk.bytes, kept.twins = snapshotTwins();
    else
        snapshotTwins() = kept.twins;
    size_t lane = 0;
    for (auto* lite : {lightLeft_.get(), lightRight_.get()})
        if (auto* dynamics = lite ? lite->sidechain() : nullptr) {
            auto& twin = kept.dynamics[lane++];
            (save ? twin : *dynamics) = save ? *dynamics : twin;
        }
}

SnapshotResult LiveWDFPluginProcessor::snapshot(int slot, Mode mode, bool knobs) noexcept {
    const juce::ScopedNoDenormals noDenormals;
    std::array<std::pair<LiveWDFPluginProcessor*, std::unique_lock<std::mutex>>, 1 + chain::circuitSlots.size()> units;
    size_t count = 0;
    auto result = ok;
    for (size_t i = 0; i <= slots_.size(); ++i) {
        auto* unit = i == 0 ? this : slots_[i - 1].get();
        if (!unit || (i > 0 && !unit->hasCircuit()))
            continue;
        auto lock = unit->tryLockEngine();
        if (!lock.owns_lock())
            return busy;
        // Every unit gets to ask for its memory at once.
        if (const auto ready = unit->snapshotReady(slot, mode); ready != ok && result != unsupported)
            result = ready;
        units[count++] = {unit, std::move(lock)};
    }
    for (size_t i = 0; result == ok && mode != Mode::count && i < count; ++i)
        units[i].first->moveSnapshot(slot, mode, knobs);
    return result;
}

} // namespace livewdf
