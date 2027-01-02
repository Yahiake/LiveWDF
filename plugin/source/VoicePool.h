#pragma once

// An instrument's voices (synth-instruments-design.md, polyphony): each voice set of the document is one compiled engine
// copied once per voice, so the copies share nothing but start alike. A voice has its own MIDI-to-CV ports, sources and
// output. The audio thread assigns notes, hands each block's CV to the voices, spreads the sounding ones over helpers and
// itself, and sums each set into the shared engine's `voices` source; a voice released and quiet is not stepped.

#include "BlockWorker.h"
#include "VoiceLite.h"

#include "format/MidiCv.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <utility>
#include <vector>

namespace juce { class File; }

namespace livewdf {

/// Velocity on a solved voice's cutoff pot: the travel its Lite's cutoff knob moves by, at the same sample.
struct VelocityCutoff {
    int pot = -1;
    double drawn = 0., opened = NAN;
    std::vector<std::pair<int, double>> move = std::vector<std::pair<int, double>>(1);
    void operator()(wdf::Engine& engine, double by) noexcept {
        if (pot < 0 || (by == 0. && std::isnan(opened)))
            return;
        const auto position = [&] { return engine.pots()[static_cast<size_t>(pot)].position; };
        if (position() != opened)
            drawn = position();
        // Just short of the end, so a knob turned fully up is told apart from one opened that far.
        if (const double to = by > 0. ? std::min(drawn + by, 1. - 1e-9) : drawn; to != position())
            move[0] = {pot, to}, engine.setLiveControls(move, {});
        opened = position();
    }
};

/// Released voices, and what they share, stop costing anything once they stay within these volts this long.
constexpr int kQuietSamples = 4096;
constexpr float kQuietVolts = 1e-5f;

/// LIVEWDF_VOICE_REST=0: a solved voice in the pool rests on its quiet output alone, one without a pool never.
inline const bool kVoiceRest = [] { const char* on = std::getenv("LIVEWDF_VOICE_REST"); return !on || *on != '0'; }();

/// When a solved voice with no key can stop being solved: its output stands still, and every state stands still or repeats.
/// After nine seconds the output alone decides, as states fed noise or beating oscillators do neither. A pool voice also
/// rests on kQuietSamples of quiet output alone, which freezes an envelope still falling behind a shut VCA.
class Stillness {
public:
    void prepare(const wdf::Engine& engine) {
        now_.resize(1 + engine.capacitorStates().size() + engine.inductorStates().size() + static_cast<size_t>(engine.opAmpCount()));
        before_ = now_;
        wake();
    }
    /// An event `after` samples from now.
    void wake(int after = 0) noexcept {
        still_ = compared_ = false;
        skip_ = std::max(skip_, after);
        length_ = left_ = kFirst;
        std::ranges::fill(now_, Span{});
    }
    void watch(wdf::Engine& engine, double volts) noexcept {
        if (now_.empty() || (skip_ > 0 && skip_-- > 0))
            return;
        auto* span = now_.data();
        const auto see = [&](double x) { span->low = std::min(span->low, x), span->high = std::max(span->high, x), ++span; };
        see(volts);
        if (length_ < kLong) {
            engine.readStates();
            for (const double x : std::as_const(engine).capacitorStates())
                see(x);
            for (const double x : std::as_const(engine).inductorStates())
                see(x);
            for (size_t i = 0; i < static_cast<size_t>(engine.opAmpCount()); ++i)
                see(engine.opAmpPole(i));
        }
        if (--left_ > 0)
            return;
        still_ = compared_ && now_[0].high - now_[0].low < kStillVolts;
        for (size_t i = 1; still_ && i < now_.size(); ++i) {
            const auto &now = now_[i], &before = before_[i];
            const double range = now.high - now.low, moved = std::max(std::abs(now.low - before.low), std::abs(now.high - before.high));
            still_ = range < std::max(kStillVolts, 1e-5 * std::max(std::abs(now.low), std::abs(now.high))) || moved < range / 32.;
        }
        rest_ = .5 * (now_[0].low + now_[0].high);
        std::swap(now_, before_);
        std::ranges::fill(now_, Span{});
        compared_ = true;
        left_ = length_ += length_ / 4;
    }
    bool still() const noexcept { return still_; }
    /// The volts its output settled at.
    double rest() const noexcept { return rest_; }

private:
    static constexpr int kFirst = 8192, kLong = 90000;
    static constexpr double kStillVolts = 2. * wdf::Engine::kPreviewTolerance; // Newton stops that far off to either side, so a settled circuit still ripples within it
    struct Span { double low = INFINITY, high = -INFINITY; };
    std::vector<Span> now_, before_; // the output, then the engine's states
    int skip_ = 0, length_ = kFirst, left_ = kFirst;
    bool compared_ = false, still_ = false;
    double rest_ = 0.;
};

class VoicePool {
public:
    using Moves = std::vector<std::pair<int, double>>;
    using LiteMoves = std::vector<std::pair<std::string, double>>;
    struct Set {
        wdf::LiveWDFDocument doc;
        std::unique_ptr<wdf::Engine> engine; // the compiled voice, each voice a copy; none where the set plays its Lite
        std::string liteJson;               // the fitted Lite JSON of a set without an engine
        std::string cutoffLabel;            // the knob velocity opens, from the set's Lite
        int out = -1;
        wdf::LiveWDFDocument::Instrument::Voices spec;
        float rest = 0.f; // volts at its output with no note, which an idle voice holds
    };

    /// `sets` from LiveWDFDocument::makeVoiceDocuments, each with its built engine; `shared` is the shared document's
    /// circuit, whose `voices` sources take the sums and whose nodes feed the voices' `shared` sources.
    /// `sharedLite`, where the sheet has one, is the shared part's own Lite.
    VoicePool(std::vector<Set> sets, const std::vector<wdf::Src>& sharedSources, const wdf::Engine& sharedEngine, double fs, const std::string& sharedLite = {});

    bool lite() const noexcept { return lite_; }
    /// The shared part plays its Lite too, from `playShared`.
    bool whole() const noexcept { return shared_ != nullptr; }

    /// Message thread, before the pool plays.
    void startHelpers(int helpers);
    /// Before the pool plays, after `setControls`: compiles each solved set's Preview route once and gives every voice a copy.
    void prepareRoutes();
    /// Off the audio thread, after a load's setControls: the engines take the controls and get ready for live moves, which allocates.
    void settle();
    /// Audio thread, before `play`: keys count as held between notes, so a next note does not restart the lfo's delay.
    void setLegato(bool on) noexcept { legato_ = on; }
    /// Audio thread, in time order, beside the shared MidiCv's own `play`.
    void play(int offset, const std::uint8_t* bytes, int size) noexcept;
    /// The note a mono or unison pool sounds, or -1.
    int held() const noexcept { return voices_[0]->cv.held(); }
    /// Audio thread, at a block's start: every voice and the shared Lite as after a load.
    void silence() noexcept;
    /// Steps the sounding voices over `samples` and writes each set's sum into `sums`' `voices` ports. Each engine gets
    /// `capSteps` work steps (0: no cap, offline).
    void finish(int samples, wdf::MidiCv& sums, int capSteps, int maxIter, double tol, wdf::route::Mode mode) noexcept;
    /// The shared part's Lite after `finish`, over `samples` from `from` on, at the controls as they stand.
    void playShared(const wdf::MidiCv& sums, double* out, int from, int samples) noexcept;
    /// The shared engine's solved nodes at sample `at`, which the voices read next block.
    void record(int at, const std::vector<double>& nodes) noexcept {
        for (size_t k = 0; k < sharedNodes_.size(); ++k)
            sharedIn_[k][static_cast<size_t>(at)] = static_cast<float>(nodes[sharedNodes_[k]]);
    }

    /// The knob and switch members the voices play, by panel group; the moves reach each voice at its next block.
    void unmap() noexcept {
        unisonGroup_ = -1;
        for (auto& set : controls_)
            set.knobs.clear(), set.switches.clear(), set.liteKnobs.clear(), set.liteSwitches.clear(), set.pots.clear(), set.varRes.clear(),
                set.resistors.clear(), set.liteMoves.clear();
        for (auto& voice : voices_)
            voice->pots.clear(), voice->varRes.clear(), voice->resistors.clear(), voice->liteMoves.clear();
    }
    void mapControl(int group, const std::string& label, const std::string& id, bool varRes);
    void mapLiteControl(int group, const std::string& label);
    void mapSwitch(int group, const std::vector<std::string>& resistors);
    /// A switch the Lites read as a knob: its throws evenly from 0 to 1. After every mapLiteControl.
    void mapLiteSwitch(int group, const std::string& label, int throws);
    void setControls(const auto& position, const auto& throwOf, bool switches) noexcept {
        for (auto& set : controls_) {
            for (size_t i = 0; i < set.liteKnobs.size(); ++i)
                set.liteMoves[i].second = position(set.liteKnobs[i].first);
            size_t pot = 0, variable = 0;
            for (const auto& [group, index, varRes] : set.knobs)
                (varRes ? set.varRes[variable++] : set.pots[pot++]).second = position(group);
            if (!switches)
                continue;
            for (size_t i = 0; i < set.liteSwitches.size(); ++i)
                set.liteMoves[set.liteKnobs.size() + i].second = double(throwOf(set.liteSwitches[i].first)) / set.liteSwitches[i].second;
            size_t resistor = 0;
            for (const auto& [group, resistors] : set.switches)
                for (size_t r = 0; r < resistors.size(); ++r)
                    if (resistors[r] >= 0)
                        set.resistors[resistor++].second = r == static_cast<size_t>(throwOf(group)) ? wdf::kSpdtClosedOhms : wdf::kSpdtOpenOhms;
            set.switched = revision_ + 1;
        }
        if (switches && unisonGroup_ >= 0)
            unisonWanted_ = throwOf(unisonGroup_) > 0;
        ++revision_;
    }

    void setKnob(const std::string& label, double position) noexcept {
        for (auto& voice : voices_)
            voice->cv.setKnob(label, position);
    }

    /// Audio thread, before `play`: the bend range in semitones, how far velocity moves the voices' level and cutoff, 0..1, and the keys' choice.
    void followMidi(double bendRange, double level, double cutoff, bool modernKeys) noexcept {
        velocityLevel_ = level, velocityCutoff_ = cutoff;
        for (auto& voice : voices_)
            if (voice->cv.setBendRange(bendRange), voice->cv.setModern(modernKeys); voice->liteVoice)
                voice->liteVoice->setKnob("Keys", modernKeys);
    }
    /// Audio thread, before `finish`: a cable on the Lites' panel. A patched voice can sound with no key, so it stays awake.
    void patch(size_t input, int source) noexcept {
        for (auto& voice : voices_)
            if (voice->liteVoice)
                voice->liteVoice->patch(input, source), voice->idle = voice->idle && source == 0;
    }

    /// Audio thread, before `finish`: what the voices' ext jacks hear, nullptr for white noise.
    void plug(const float* ext) noexcept { ext_ = ext; }

    /// The voices' Lites summed over the last block: the device's Lite in lite mode.
    const double* liteSum() const noexcept { return liteSum_.data(); }
    int sounding() const noexcept { return sounding_; }

private:
    struct Voice {
        std::unique_ptr<wdf::Engine> engine;         // full mode
        std::unique_ptr<voicelite::Voice> liteVoice; // lite mode; only the audio thread plays it
        wdf::MidiCv cv;
        int set, out;
        std::vector<double> sources;
        std::vector<std::pair<size_t, int>> feeds; // source, column of `block`: CV ports first, then shared nets
        std::vector<float> block, output;          // this block's inputs by column, and its output
        LiteMoves liteMoves;                       // knob label and position, copied per block
        std::vector<double> liteOutput;            // the Lite's block
        int note = -1;
        long long since = 0;
        bool idle = true;
        int quiet = 0;
        Stillness stillness; // full mode
        float held = 0.f; // the last sample
        Moves pots, varRes, resistors;
        long long revision = -1, wanted = 0, switched = 0, switchedWanted = 0;
        int samples = 0, maxIter = 0, capSteps = 0;
        double tol = 0.;
        wdf::route::Mode mode = wdf::route::Mode::accurate;
        Voice(const Set& s, int index, int number, const std::vector<wdf::Src>& src, double fs);
        double level = 1.;    // its velocity's
        VelocityCutoff open;
        double velocityCutoff = 0.;
        voicelite::Voice::Part part(int samples) noexcept;
        void wake(int after = 0) noexcept { idle = false, quiet = 0, stillness.wake(after); }
        void turn() noexcept;
        void run() noexcept;
    };
    struct Job {
        VoicePool* pool = nullptr;
        std::vector<Voice*> share;
        void operator()() noexcept { for (auto* voice : share) voice->run(); }
    };
    struct Controls {
        std::vector<std::tuple<int, int, bool>> knobs;
        std::vector<std::pair<int, std::string>> liteKnobs; // group, label (lite mode)
        std::vector<std::pair<int, int>> liteSwitches;      // group, last throw; their moves follow the knobs'
        std::vector<std::pair<int, std::vector<int>>> switches;
        Moves pots, varRes, resistors;
        LiteMoves liteMoves;
        long long switched = 0; // the revision whose moves carry the switches
    };

    void turnUnison() noexcept;
    void strike(int note, int velocity, int offset, const std::uint8_t* bytes, int size) noexcept;
    Voice& pick(size_t set) noexcept;
    void takeControls(Voice& voice) noexcept;

    std::vector<Set> sets_;
    std::unique_ptr<voicelite::Voice> shared_;
    std::vector<size_t> sent_; // the column of sharedIn_ each of its sends fills
    long long sharedRevision_ = -1;
    std::vector<std::unique_ptr<Voice>> voices_;
    std::vector<int> first_, next_;
    std::vector<size_t> sumSources_;
    std::vector<size_t> sharedNodes_;
    std::vector<std::vector<float>> sharedIn_;
    std::vector<Controls> controls_;
    bool lite_ = false; // no set has an engine
    int unisonGroup_ = -1;
    bool unison_ = false, unisonWanted_ = false, legato_ = false;
    std::array<std::uint8_t, 128> keys_{}; // each held key's velocity
    long long revision_ = 0, now_ = 0;
    int sounding_ = 0;
    std::vector<double> liteSum_ = std::vector<double>(wdf::MidiCv::kMaxBlock);
    double velocityLevel_ = 0., velocityCutoff_ = 0.;
    const float* ext_ = nullptr;
    float easeDecay_;
    std::vector<std::unique_ptr<BlockWorker>> workers_;
    std::vector<Job> jobs_;
    Job own_;
    // Per block, sized once by startHelpers so the audio thread allocates nothing.
    std::vector<Job*> lanes_;
    std::vector<char> posted_;
    friend bool checkPolyphony(const juce::File& voice);
    friend bool checkUnison(const juce::File& instrument);
    friend bool checkLfoDelay(const juce::File& synth);
};

}  // namespace livewdf
