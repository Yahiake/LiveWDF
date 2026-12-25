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
    /// `block` is the module's profile entry plus the profile's shared `tables` (minBLEP); false on a missing or malformed
    /// parameter.
    virtual bool load(const wdf::json::Value& block, double sampleRate) = 0;
    /// What only the knobs set, worked out when one has moved and before the first reset.
    virtual void setKnobs(const double*) noexcept {}
    /// State at the DC operating point: `in` holds the inputs' DC levels, `out` receives this module's DC levels so
    /// the executor can reset the modules it feeds.
    virtual void reset(const double* in, const double* knob, double* out) noexcept = 0;
    virtual void step(const double* in, const double* knob, double* out) noexcept = 0;
    /// Whether it sounds with no key, so its voice may not rest.
    virtual bool drones() const noexcept { return false; }
    /// Moves on by `samples` nobody heard, its inputs at their mean; false where it has nothing that runs by itself.
    virtual bool skip(long long, const double* /*in*/, double* /*out*/) noexcept { return false; }
    /// How far its oscillators will be, `samples` on, from where they stood before `skip`.
    virtual double offCycle(long long) const noexcept { return 0.; }
};

using Factory = std::function<std::unique_ptr<Module>()>;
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
    static constexpr std::array<const char*, 15> midiNames{"pitch", "gate", "trigger", "velocity", "modwheel", "bend", "accent", "env", "lfo", "shared", "choke", "white", "ext", "slide", "second"};
    bool load(const std::string& json, double sampleRate);
    bool load(const wdf::json::Value& root, double sampleRate);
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
    double output() const noexcept { return signals_[static_cast<size_t>(output_)]; }
    /// midi[i] is the buffer of midiNames[i] in volts (nullptr: that source is not drawn); returns volts at `out`. Plays the
    /// `samples` from `from` on, in every buffer; `loudness` opens the lowpass by up to `amount` of its cutoff knob's travel.
    void process(const float* const* midi, double* out, int samples, int from = 0, const float* loudness = nullptr, double amount = 0.) noexcept;
    /// The same from a voice's MIDI CV ports, velocity as 0..1. A trigger that rises strikes; one only loud notes fire is the accent.
    /// `env` and `lfo` are the sheet's computed envelope and LFO, `shared` the net its voice set takes from the shared part,
    /// or in an instrument's shared part the summed voices, `white` its white noise, `choke` the trigger of the note the profile names in "choke".
    void process(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from = 0, const float* loudness = nullptr, double amount = 0.) noexcept;
    /// Catches up with `samples` it was not played for: at once to where its oscillators stand as they stood, which suits the
    /// filters as they were left, then the few that remain unheard.
    void skip(long long samples) noexcept;
    /// Whether something in it goes on by itself, which `skip` then moves on.
    bool runs() const noexcept { return runs_; }
    /// Whether it sounds with no key at the knobs as they stand.
    bool drones() noexcept {
        turn();
        return std::ranges::any_of(slots_, [](const Slot& slot) { return slot.module->drones(); });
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
    static constexpr long long kCatchUp = 1024; // the most samples `skip` plays
    void turn() noexcept;
    bool pass(long long samples) noexcept;
    struct Slot {
        std::unique_ptr<Module> module;
        bool lagged = false;       // an oscillator with a declared output lag: its MIDI is not delayed
        std::vector<int> in, knob; // indexes into signals_ / knobs_
        std::vector<double> turned; // its knobs' positions
        int out = 0;               // first output's index in signals_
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
    std::vector<Slot> slots_;
    std::vector<Jack> jacks_;
    std::vector<Tap> taps_ = std::vector<Tap>(1); // the first is no cable
    double fadeStep_ = 1.;
    std::vector<double> signals_, knobs_, inScratch_;
    std::map<std::string, int> knobIndex_;
    std::vector<float> velocity_ = std::vector<float>(wdf::MidiCv::kMaxBlock);
    std::array<int, midiNames.size()> midiSignal_{}, midiDelayed_{};
    std::vector<size_t> drawn_; // the MIDI signals a module reads
    bool moved_ = true, runs_ = false;
    std::vector<Send> sends_;
    std::array<std::array<double, kMaxLag>, midiNames.size()> delayLine_{};
    int lag_ = 0, at_ = 0, choke_ = -1;
    int output_ = -1, cutoff_ = -1;
    double opened_ = 0.;
    std::string cutoffLabel_;
};

} // namespace livewdf::voicelite
