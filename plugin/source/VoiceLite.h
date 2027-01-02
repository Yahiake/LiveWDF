#pragma once

// A synth voice's Lite: one fitted module per module of the instrument, wired as
// the instrument is wired. A profile of kind "voice" lists modules {id, type, params, knobs} and wires
// {from: "module.output" | "midi.<cv>", to: "module.input"}; modules run once per sample in list order, so a wire to an
// earlier module is a one-sample feedback. `jacks` lists the panel's input and output jacks in the sheet's order. Shared tables (minBLEP) sit once in the profile's `tables`. Everything is allocated in load(); step() and process() never allocate.

#include "format/Json.h"
#include "format/MidiCv.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace livewdf::voicelite {

/// The module interface: named inputs (volts per sample), knobs (0..1, still within a block), outputs (volts per sample).
class Module {
public:
    virtual ~Module() = default;
    virtual std::vector<std::string> inputs() const = 0;
    virtual std::vector<std::string> knobs() const { return {}; }
    virtual std::vector<std::string> outputs() const = 0;
    /// Input jacks, two `in` entries each after the inputs: the cable's volts and the share of the plug, 1 lifting the normal.
    virtual std::vector<std::string> jacks() const { return {}; }
    /// `block` is the module's profile entry plus the profile's shared `tables` (minBLEP) and its `temperature`, if any; false on a missing or malformed
    /// parameter.
    virtual bool load(const wdf::json::Value& block, double sampleRate) = 0;
    /// Before the first reset: which of an instrument's voices this is, for what differs between them.
    virtual void setVoice(int) noexcept {}
    /// What only the knobs set, worked out when one has moved and before the first reset.
    virtual void setKnobs(const double*) noexcept {}
    /// State at the DC operating point: `in` holds the inputs' DC levels, `out` receives this module's DC levels so
    /// the executor can reset the modules it feeds.
    virtual void reset(const double* in, const double* knob, double* out) noexcept = 0;
    virtual void step(const double* in, const double* knob, double* out) noexcept = 0;
    /// An oscillator's cycles per sample, and `samples` of them passed unplayed.
    virtual double cycles() const noexcept { return 0.; }
    virtual void skip(long long) noexcept {}
    /// False while it sounds with still inputs and no oscillator of its own: a filter that rings by itself.
    virtual bool settles() const noexcept { return true; }
};

/// Makes a module, and plays it over a run of samples with its step inlined.
struct Factory {
    using Run = void(Module&, const double* const*, double*, const double*, double*, double*, size_t, size_t, int);
    using Two = void(const std::array<Module*, 2>&, const std::array<const double* const*, 2>&, const std::array<const double*, 2>&, const std::array<double*, 2>&, int);
    using Four = void(Module* const*, const double* const* const*, double* const*, int);
    template <class Make> Factory(Make m) : make(m), run([](Module& module, const double* const* in, double* at, const double* knob, double* now, double* out, size_t inputs, size_t outputs, int samples) {
        auto& own = static_cast<typename decltype(std::declval<Make&>()())::element_type&>(module);
        if constexpr (requires { own.block(in, out, samples); })
            return own.block(in, out, samples);
        if constexpr (requires { own.audible; })
            if (!own.audible)
                return own.skip(samples), void(std::fill_n(out, outputs * kRun, 0.));
        for (int n = 0; n < samples; ++n) {
            for (size_t i = 0; i < inputs; ++i)
                at[i] = in[i][n];
            own.step(at, knob, now);
            for (size_t o = 0; o < outputs; ++o)
                out[o * kRun + static_cast<size_t>(n)] = now[o];
        }
    }) {
        if constexpr (requires { std::remove_cvref_t<decltype(*m())>::two; })
            two = std::remove_cvref_t<decltype(*m())>::two;
        if constexpr (requires { std::remove_cvref_t<decltype(*m())>::four; })
            four = std::remove_cvref_t<decltype(*m())>::four;
    }
    static constexpr size_t kRun = 32;
    std::function<std::unique_ptr<Module>()> make;
    Run* run;
    Two* two = nullptr; // a run of the module in two voices at once
    Four* four = nullptr; // in up to four, a null module where there is none
};
/// Module types by their registry name ("saw-vco", "ladder4", "adsr", "vca", ...): each type's file registers itself.
std::map<std::string, Factory>& registry();

/// f(x) for the last x asked: most knobs and many control volts stand still, and their laws cost an exponential or a search.
struct Held {
    double at = NAN, value = 0.;
    template <class F> double operator()(double x, F&& f) noexcept { return x == at ? value : (value = f(at = x)); }
};

/// Piecewise-linear table, clamped at the ends: the form of every knob map.
double table(const std::vector<double>& knots, const std::vector<double>& values, double x) noexcept;

/// The wired voice: MIDI CV in, the "out" wire's volts out.
class Voice {
public:
    static constexpr std::array<const char*, 18> midiNames{"pitch", "gate", "trigger", "velocity", "modwheel", "bend", "accent", "env", "lfo", "shared", "choke", "white", "ext", "noise", "lfo_saw", "lfo_square", "lfo_delayed", "slide"};
    bool load(const std::string& json, double sampleRate, int voice = 0);
    bool load(const wdf::json::Value& root, double sampleRate, int voice = 0);
    /// Knobs by the document's control label, 0..1, heard from the next process() on.
    void setKnob(const std::string& label, double position) noexcept;
    /// At rest, with `shared` volts on the shared net.
    void reset(double shared = 0.) noexcept;
    /// Plugs output jack `source`, counted from 1 (0: none), into input jack `input`; the volts cross over in 10 ms.
    void patch(size_t input, int source) noexcept {
        if (input < jacks_.size())
            jacks_[input].wanted = std::min(source, static_cast<int>(taps_.size()) - 1);
    }
    /// The volts at `out` last played, its rest level after a load or reset.
    double output() const noexcept { return signals_[line(output_)]; }
    /// midi[i] is the buffer of midiNames[i] in volts (nullptr: that source is not drawn); returns volts at `out`. Plays the
    /// `samples` from `from` on, in every buffer; `loudness` opens the lowpass by up to `amount` of its cutoff knob's travel.
    void process(const float* const* midi, double* out, int samples, int from = 0, const float* loudness = nullptr, double amount = 0.) noexcept;
    /// The same from a voice's MIDI CV ports, velocity as 0..1. A trigger that rises strikes; one only loud notes fire is the accent.
    /// `env`, `noise` and `lfo` are the sheet's computed envelope, noise and LFO, `shared` the net its voice set takes from the shared part,
    /// or in an instrument's shared part the summed voices, `white` its white noise, `choke` the trigger of the note the profile names in "choke".
    void process(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from = 0, const float* loudness = nullptr, double amount = 0.) noexcept;
    /// One voice's share of a block, as `process` takes it.
    struct Part {
        Voice* voice;
        std::array<const float*, midiNames.size()> midi;
        double* out;
        const float* loudness;
        double amount;
    };
    Part part(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from, const float* loudness, double amount) noexcept;
    /// Up to four voices of one profile with their filters side by side: each sounds as it does alone, but for rounding.
    static void play(std::span<const Part> parts, int samples, int from = 0) noexcept;
    /// Catches up after `samples` it was not played for, its CV and knobs as they last were. It passes over as near a whole
    /// number of the oscillator's cycles as the last kCatchUp samples hold, so the filters behind it are about as they were, and
    /// plays the rest of them unheard.
    void skip(long long samples) noexcept;
    /// A block it sleeps through: a glide goes on to the last key.
    void rest(int samples) noexcept {
        for (auto& slot : slots_)
            slot.module->skip(samples);
    }
    /// Whether it comes to rest with no key held, so that `skip` leaves it as playing on would have.
    bool settles() const noexcept {
        return std::ranges::all_of(slots_, [](const Slot& slot) { return slot.module->settles(); });
    }
    bool reads(std::string_view midi) const noexcept {
        return std::ranges::any_of(drawn_, [&](size_t i) { return midiNames[i] == midi; });
    }
    /// The panel's name for the knob velocity opens, empty where there is none.
    const std::string& cutoffLabel() const noexcept { return cutoffLabel_; }
    std::string fingerprint;
    /// A net the shared part's Lite hands the voices, from the profile's "sends" (net: "module.output"), over the last block.
    struct Send {
        std::string net;
        int from = 0;
        std::vector<float> volts;
    };
    const std::vector<Send>& sends() const noexcept { return sends_; }

private:
    static constexpr int kMaxLag = 16;
    static constexpr long long kCatchUp = 32; // the most samples `skip` plays, in the block of the note that wakes it
    size_t line(int signal) const noexcept { return static_cast<size_t>(signal) * run_; }
    void turn() noexcept;
    struct Slot {
        std::unique_ptr<Module> module;
        bool lagged = false;       // an oscillator with a declared output lag: its MIDI is not delayed
        std::vector<int> in, knob; // indexes into signals_ / knobs_
        std::vector<double> turned; // its knobs' positions
        int out = 0;               // first output's index in signals_
        Factory::Run* run = nullptr;
        Factory::Two* two = nullptr;
        Factory::Four* four = nullptr;
        std::vector<const double*> from; // where in signals_ its inputs' runs start
        std::vector<double> now;         // its outputs at the last sample of a run
        int every = 1, left = 0;         // a slow module steps once in `every` samples, straight lines between
        bool high = false; // its gate at the last sample
        std::vector<double> last, rise;
    };
    struct Jack {
        int signal, from = 0, to = 0, wanted = 0;
        double fade = 1.;
    };
    struct Tap {
        int signal = -1; // none: an output of a part the Lite lacks, at rest
        double rest = 0.;
    };
    void cross(Jack& jack) noexcept;
    bool cabled() const noexcept {
        return std::ranges::any_of(jacks_, [](const Jack& jack) { return jack.wanted != 0 || jack.to != 0 || jack.fade < 1.; });
    }
    int hear(const Part& part, int at, int samples) noexcept;
    void glide(Slot& slot, int count) noexcept;
    std::vector<Slot> slots_;
    // Samples a module plays before the next one does, and that signals_ holds of each signal. A voice with a wire back to an
    // earlier module takes one, any voice while a cable is in, and so does a drum: its many small modules mostly wait on their own
    // last sample, and taking turns the core works through those waits together.
    size_t run_ = 1;
    std::vector<Jack> jacks_;
    std::vector<Tap> taps_ = std::vector<Tap>(1); // the first is no cable
    double fadeStep_ = 1.;
    std::vector<double> signals_, knobs_, inScratch_;
    std::map<std::string, int> knobIndex_;
    std::vector<float> velocity_ = std::vector<float>(wdf::MidiCv::kMaxBlock);
    std::array<int, midiNames.size()> midiSignal_{}, midiDelayed_{};
    std::vector<size_t> drawn_; // the MIDI signals a module reads
    bool moved_ = true;
    std::vector<Send> sends_;
    std::array<std::array<double, kMaxLag>, midiNames.size()> delayLine_{};
    int lag_ = 0, at_ = 0, choke_ = -1;
    int output_ = -1, cutoff_ = -1;
    double opened_ = 0.;
    std::string cutoffLabel_;
};

} // namespace livewdf::voicelite
