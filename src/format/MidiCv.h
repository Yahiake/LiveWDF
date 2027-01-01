#pragma once

// MIDI as control voltages: a synth's keyboard, wheels and bender are `src` parts with a `cv` property, and each block
// this turns the host's MIDI into one buffer of volts per such source, changing at each event's sample offset.
// A pitch source's `lastKeyAt` names the switch whose first throw plays the last key and whose others play the lowest.
// A `noise` source is a drum machine's digital noise generator, which plays on its own; an `ext` source is an audio input jack.

#include "Document.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace wdf {

class MidiCv {
public:
    // Computed like a CPU's or a chip's outputs: dco, a ramp from 0 to `volts` restarted at the note's every period at its
    // exact time between samples (a timer resetting an integrator), bent by up to `bendCents` at the knob labelled by its
    // `bend` property (a log slider, or linear with `linearBend`) and by the lfo up to `lfoCents` at its `lfo` knob, its pitch
    // times the one of `ranges` its `range` switch picks; sub, a flip-flop the same restart toggles; adsr, an
    // envelope chip's output from the gate and four knobs named by label, or a CPU's, which every `loopMs` adds the slider's
    // `attackSteps` to a 14-bit level or multiplies it by the slider's `decayFactors` / 65536; white, white noise of `volts`
    // rms from a fixed seed, standing in for a noise junction and its amplifier; lfo, a triangle of +-`volts`, or by its `wave` property a
    // saw or a square from 0 to `volts`, whose rate a knob sets between `minHz` and `maxHz` exponentially, or a switch
    // picks from `rates`, opening evenly over up to `delayMs` at its `delay` knob, or over an exponential time from
    // `delayMinMs`, shut for the first `delayShut` of it. With its `mode` switch on, it opens only while the `trigger` switch
    // is, over `manualMs` at the longest, shut for the first `manualShut`. A CPU's lfo has the steps its counters take every `loopMs` instead:
    // `rateSteps` of a quarter turn in 8192, `delaySteps` of the silence in 16384 and then `delayRamps` of 65536.
    // Filled by the voice pool, not by MIDI: voices, the summed voices of an instrument's voice set; shared, a net a voice takes from the shared part; ext, `plug`.
    // A `transpose` switch raises pitch, dco and sub by a semitone per throw. A pitch follows a `range` switch too, and with a `glide` knob and `glideOn` switch slides from the last note, an octave
    // in `glideMs` to `glideMaxMs`, or by a CPU's `glideSteps` of 1/256 semitone every `loopMs`.
    enum class Kind { pitch, gate, trigger, velocity, modwheel, bend, slide, accent, noise, dco, sub, adsr, white, lfo, voices, shared, ext };
    enum class Wave { triangle, saw, square };
    enum class Priority { last, low, high };
    static constexpr int kMaxBlock = 8192;

    /// A shift register clocked `period` samples apart, its input the XOR of two stages, its last stage the output:
    /// each sample is the share of the sample its output spent high, so the clock's edges fall inside the sample.
    struct ShiftRegister {
        std::uint64_t bits = 1;
        int stages = 36, tapA = 13, tapB = 31;
        double period = 1., edge = 1.; // samples per clock, samples to the next falling edge

        bool high() const noexcept { return bits >> (stages - 1) & 1; }
        void clock() noexcept { bits = (bits << 1 | ((bits >> (tapA - 1) ^ bits >> (tapB - 1)) & 1)) & ((std::uint64_t{1} << stages) - 1); }
        double sample() noexcept {
            double share = 0., at = 0.;
            for (; edge < 1.; edge += period) {
                share += high() * (edge - at);
                at = edge;
                clock();
            }
            edge -= 1.;
            return share + high() * (1. - at);
        }
    };

    struct Port {
        Kind kind;
        size_t source; // the circuit's source index
        double volts, low = 0., perOctave = 1., refNote = 60., hzPerVolt = 0., widthSamples = 0., threshold = 100.;
        std::vector<float> buffer = std::vector<float>(kMaxBlock);
        double value = 0.;
        int pulse = 0; // samples left of a trigger pulse or a retrigger's gate gap
        int note = -1; // a trigger or gate that answers only this note, as a drum machine's instruments do
        std::string lastKeyAt{}; // pitch: the switch that picks the key priority
        double hz = 0., phase = 0., bendCents = 0., bendRatio = 1.;
        bool high = false, gated = false, attacking = false;
        std::array<std::string, 4> knobs{};      // adsr: the labels of its attack, decay, sustain and release knobs
        std::array<double, 4> times{}, rates{};  // adsr: shortest and longest of each time in seconds, then the rates
        double sustain = 0.;
        // A CPU's, an entry per slider byte; adsr: attack, decay; lfo: rate, delay, its ramp per 16 bytes; pitch: glide.
        std::array<std::vector<double>, 3> tables{};
        double loops = 0.;                       // of a CPU: per sample
        int level = 0;
        std::vector<double> steps{}, depths{};   // lfo: Hz and share of its volts per switch throw; pitch, dco and sub: pitch ratios
        double range = 1., raised = 1.;          // pitch, dco and sub: the ratios its range and transpose switches set
        bool linearBend = false;
        double depth = 1., opening = 1., opens = 1.; // lfo: how far its delay has let it in, and more per sample
        double shut = 0.;                            // lfo: the share of its delay it is silent for
        double manualShut = 0., manualOpens = 1.;    // lfo: that share by its trigger, and how much faster it opens
        bool manual = false, pressed = false;        // lfo: its mode and trigger switches
        double potOhms = 0., pullOhms = 0., footOhms = 0.; // adsr: its time sliders, bent by a resistor from wiper to supply; the attack's foot
        double lfoCents = 0., vibratoCents = 0.;           // dco and sub: the vibrato at the full slider, and now
        Wave wave = Wave::triangle;
        int minVelocity = 0; // a trigger that fires only on notes this loud, as a drum machine's accent does
        ShiftRegister shift;
    };

    MidiCv() = default;
    /// The ports of `doc`'s CV sources, by their index in `sources`; each holds its drawn level until MIDI moves it.
    MidiCv(const LiveWDFDocument& doc, const std::vector<Src>& sources, double sampleRate) {
        if (!doc.instrument)
            return;
        fs_ = sampleRate;
        priority_ = doc.instrument->priority == "low" ? Priority::low : doc.instrument->priority == "high" ? Priority::high : Priority::last;
        retrigger_ = doc.instrument->retrigger;
        for (const auto& part : doc.components) {
            const auto cv = part.properties.find("cv");
            const auto at = std::ranges::find(sources, part.id, &Src::name);
            if (part.type != "src" || cv == part.properties.end() || at == sources.end())
                continue;
            const auto value = [&](const char* key, double fallback) {
                const auto it = part.values.find(key);
                return it == part.values.end() ? fallback : it->second;
            };
            const auto numbers = [&](const char* key, std::vector<double>& to) {
                if (const auto list = part.properties.find(key); list != part.properties.end()) {
                    std::istringstream in(list->second);
                    for (double number; in >> number;)
                        to.push_back(number);
                }
            };
            const auto computed = [&](Port& port, std::initializer_list<const char*> keys) {
                size_t k = 0;
                bool whole = true;
                for (const char* key : keys) {
                    numbers(key, port.tables[k]);
                    whole = whole && port.tables[k].size() == (k == 2 ? 8 : 128);
                    ++k;
                }
                if (whole)
                    port.loops = 1. / std::max(value("loopMs", 4.) * 1e-3 * fs_, 1.);
            };
            static constexpr const char* names[] = {"pitch", "gate", "trigger", "velocity", "modwheel", "bend", "slide", "accent", "noise", "dco", "sub", "adsr", "white", "lfo", "voices", "shared", "ext"};
            const auto kind = std::ranges::find(names, cv->second);
            if (kind == std::end(names))
                continue;
            Port port{static_cast<Kind>(kind - std::begin(names)), static_cast<size_t>(at - sources.begin()), 0.};
            if (port.kind == Kind::pitch) {
                port.perOctave = value("voltsPerOctave", 1.);
                port.hzPerVolt = value("hzPerVolt", 0.);
                port.refNote = value("refNote", 60.);
                port.low = value("refVolts", 0.);
                if (const auto last = part.properties.find("lastKeyAt"); last != part.properties.end())
                    port.lastKeyAt = last->second;
            } else if (port.kind == Kind::gate || port.kind == Kind::trigger || port.kind == Kind::slide || port.kind == Kind::accent) {
                port.volts = value("highVolts", 5.);
                port.low = value("lowVolts", 0.);
                port.widthSamples = std::max(1., value("widthMs", 1.) * 1e-3 * sampleRate);
                port.threshold = value("velocity", 100.);
                port.note = static_cast<int>(value("note", -1.));
                port.minVelocity = static_cast<int>(value("minVelocity", 0.));
            } else if (port.kind == Kind::sub) {
                port.volts = value("highVolts", 15.);
                port.low = value("lowVolts", 0.);
            } else if (port.kind == Kind::noise) {
                port.volts = value("highVolts", 15.);
                port.low = value("lowVolts", 0.);
                auto& shift = port.shift;
                shift.stages = static_cast<int>(value("stages", 36.));
                shift.tapA = static_cast<int>(value("tapA", 13.));
                shift.tapB = static_cast<int>(value("tapB", 31.));
                shift.period = shift.edge = sampleRate / value("clockHz", 455e3);
                for (int n = 0; n < 1 << 17; ++n) // it has run since power-on, past the register's all-low start
                    shift.clock();
            } else {
                port.volts = value("volts", port.kind == Kind::bend ? 1. / 6. : port.kind == Kind::dco ? -12. : 5.);
            }
            port.value = at->dc;
            if (port.kind == Kind::lfo) {
                port.knobs[0] = part.properties.contains("rate") ? part.properties.at("rate") : "";
                port.knobs[1] = part.properties.contains("delay") ? part.properties.at("delay") : "";
                port.shut = value("delayShut", 0.), port.potOhms = value("potOhms", 50e3), port.pullOhms = value("pullOhms", 0.);
                numbers("rates", port.steps), numbers("depths", port.depths);
                if (const auto wave = part.properties.find("wave"); wave != part.properties.end())
                    port.wave = wave->second == "saw" ? Wave::saw : wave->second == "square" ? Wave::square : Wave::triangle;
                port.knobs[2] = part.properties.contains("mode") ? part.properties.at("mode") : "";
                port.knobs[3] = part.properties.contains("trigger") ? part.properties.at("trigger") : "";
                port.manualShut = value("manualShut", 0.), port.manualOpens = value("delayMs", 1.) / value("manualMs", value("delayMs", 1.));
                port.times = {value("minHz", 1.), value("maxHz", 1.), value("delayMinMs", 0.) * 1e-3, value("delayMs", 0.) * 1e-3};
                port.hz = port.times[0];
                computed(port, {"rateSteps", "delaySteps", "delayRamps"});
            }
            if (port.kind == Kind::dco || port.kind == Kind::sub) {
                port.knobs[0] = part.properties.contains("bend") ? part.properties.at("bend") : "";
                port.knobs[1] = part.properties.contains("lfo") ? part.properties.at("lfo") : "";
                port.times[0] = value("bendCents", 0.);
                port.lfoCents = value("lfoCents", 0.), port.linearBend = value("linearBend", 0.) > 0.;
            }
            if (const auto ranges = part.properties.find("ranges"); ranges != part.properties.end()) {
                port.knobs[2] = part.properties.at("range");
                for (std::istringstream in(ranges->second); in >> port.range;)
                    port.steps.push_back(port.range);
            }
            if (const auto transpose = part.properties.find("transpose"); transpose != part.properties.end())
                port.knobs[3] = transpose->second;
            if (port.kind == Kind::pitch && part.properties.contains("glide")) {
                port.knobs[0] = part.properties.at("glide"), port.knobs[1] = part.properties.at("glideOn");
                port.times = {value("glideMs", 1.) * 1e-3, value("glideMaxMs", 3000.) * 1e-3, 0., 0.};
                computed(port, {"glideSteps"});
            }
            if (port.kind == Kind::adsr) {
                static constexpr const char* stages[] = {"attack", "decay", "sustain", "release"};
                for (size_t k = 0; k < 4; ++k)
                    if (const auto label = part.properties.find(stages[k]); label != part.properties.end())
                        port.knobs[k] = label->second;
                port.times = {value("attackMs", 1.) * 1e-3, value("attackMaxMs", 3000.) * 1e-3, value("decayMs", 2.) * 1e-3, value("decayMaxMs", 12000.) * 1e-3};
                port.potOhms = value("potOhms", 50e3), port.pullOhms = value("pullOhms", 0.), port.footOhms = value("footOhms", 0.);
                computed(port, {"attackSteps", "decayFactors"});
                port.value = 0.;
            }
            ports_.push_back(std::move(port));
            for (const auto& label : ports_.back().knobs)
                setKnob(label, .5);
        }
        // A block's vibrato reads the first port: the delayed lfo, or else the lfo.
        std::ranges::stable_sort(ports_, {}, [](const Port& port) { return port.kind != Kind::lfo ? 2 : port.knobs[1].empty() ? 1 : 0; });
        ownBend_ = std::ranges::any_of(ports_, [](const Port& port) { return port.kind == Kind::bend || port.kind == Kind::dco; });
    }

    /// Semitones the wheel bends the keyboard's volts by at its end, as a MIDI-to-CV interface does; a synth drawn with its own bender keeps that.
    void setBendRange(double semitones) noexcept {
        if (std::exchange(bendRange_, semitones) != semitones)
            tune();
    }
    /// The lowest held note sounds, struck only from silence, whatever the document's keyboard does.
    void setUnison(bool on) noexcept { unison_ = on; }
    /// The last key sounds and every key strikes, whatever the document's keyboard or unison does.
    void setModern(bool on) noexcept {
        const int was = held();
        modern_ = on;
        if (held() != was)
            sound(*active(), false);
    }
    /// The last struck note's velocity, 0..1 per sample, for synths that have none.
    const float* loudness() const noexcept { return loudness_.data(); }

    /// An adsr port's knob, 0..1: its times run exponentially from shortest to longest, the sustain linearly.
    void setKnob(const std::string& label, double position) noexcept {
        const int was = held();
        const auto slider = static_cast<size_t>(std::lround(std::clamp(position, 0., 1.) * 127.));
        for (const auto& port : ports_)
            if (!label.empty() && port.lastKeyAt == label)
                priority_ = position < .5 ? Priority::last : Priority::low;
        if (held() != was)
            sound(*active(), false);
        const auto at = [&](const std::vector<double>& list) { return list[std::min(static_cast<size_t>(std::max(position, 0.)), list.size() - 1)]; };
        for (auto& port : ports_) {
            if (!port.steps.empty() && port.knobs[2] == label)
                port.range = at(port.steps), tune();
            if ((port.kind == Kind::pitch || port.kind == Kind::dco || port.kind == Kind::sub) && port.knobs[3] == label)
                port.raised = std::exp2(std::floor(position) / 12.), tune();
            if (port.kind != Kind::pitch || port.times[0] <= 0.)
                continue;
            if (port.knobs[0] == label && port.loops > 0.)
                glide_ = port.tables[0][slider] > 0. ? port.tables[0][slider] / 256. * port.loops : 1e3; // no step is no glide
            else if (port.knobs[0] == label)
                glide_ = 12. / (port.times[0] * std::pow(port.times[1] / port.times[0], position) * fs_);
            if (port.knobs[1] == label && !(glides_ = position >= 1.))
                behind_ = 0.;
        }
        for (auto& port : ports_)
            if ((port.kind == Kind::dco || port.kind == Kind::sub) && port.knobs[1] == label)
                port.vibratoCents = port.lfoCents * position;
        for (auto& port : ports_)
            if ((port.kind == Kind::dco || port.kind == Kind::sub) && port.knobs[0] == label) {
                port.bendCents = port.times[0] * (port.linearBend ? position : (std::pow(10., position) - 1.) / 9.);
                port.bendRatio = std::exp2(bend_ * port.bendCents / 1200.);
            }
        for (auto& port : ports_)
            if (port.kind == Kind::lfo && port.knobs[0] == label) {
                port.hz = port.loops > 0. ? port.loops * fs_ / (4. * std::ceil(8192. / port.tables[0][slider]))
                    : port.steps.empty() ? port.times[0] * std::pow(port.times[1] / port.times[0], position) : at(port.steps);
                port.depth = port.depths.empty() ? 1. : at(port.depths);
            }
        for (auto& port : ports_)
            if (port.kind == Kind::lfo && port.knobs[2] == label)
                port.manual = position >= 1.;
            else if (port.kind == Kind::lfo && port.knobs[3] == label)
                port.pressed = position >= 1.;
        for (auto& port : ports_)
            if (port.kind == Kind::lfo && port.knobs[1] == label && port.loops > 0.) {
                const double silent = std::floor(16383. / port.tables[1][slider]) + 1.;
                const double full = silent + std::ceil(65536. / port.tables[2][slider >> 4]) - 1.;
                port.shut = silent / full, port.opens = port.loops / full;
            } else if (port.kind == Kind::lfo && port.knobs[1] == label)
                port.opens = 1. / std::max((port.times[2] > 0. ? port.times[2] * std::pow(port.times[3] / port.times[2], bent(port, position, 0.)) : position * port.times[3]) * fs_, 1.);
        for (auto& port : ports_)
            for (size_t k = 0; port.kind == Kind::adsr && k < 4; ++k)
                if (port.knobs[k] == label && port.loops > 0.) {
                    if (k == 2)
                        port.sustain = static_cast<double>(slider << 7);
                    else
                        port.rates[k] = port.tables[k == 0 ? 0 : 1][slider];
                } else if (port.knobs[k] == label) {
                    // The printed attack runs to the peak, charging towards 1.2 times it as an RC envelope chip does. The printed
                    // decay and release are one time constant, the reading a measured Juno-6's releases come nearest.
                    const double shortest = port.times[k == 0 ? 0 : 2], longest = port.times[k == 0 ? 1 : 3];
                    const double seconds = shortest * std::pow(longest / shortest, bent(port, position, k == 0 ? port.footOhms : 0.)) / (k == 0 ? std::log(6.) : 1.);
                    if (k == 2)
                        port.sustain = position;
                    else
                        port.rates[k] = 1. - std::exp(-1. / (seconds * fs_));
                }
    }

    const std::vector<Port>& ports() const noexcept { return ports_; }
    std::vector<Port>& ports() noexcept { return ports_; }

    /// All Sound Off: silence at once, where All Notes Off lets the releases ring.
    static bool soundOff(const std::uint8_t* bytes, int size) noexcept { return size > 1 && (bytes[0] & 0xf0) == 0xb0 && bytes[1] == 120; }

    /// The held note that sounds, or -1.
    int held() const noexcept { return active() ? active()->note : -1; }

    /// One raw MIDI message at `offset` samples into the block; messages come in time order.
    void play(int offset, const std::uint8_t* bytes, int size) noexcept {
        if (size < 2)
            return;
        fill(offset);
        const int status = bytes[0] & 0xf0, data1 = bytes[1], data2 = size > 2 ? bytes[2] : 0;
        if (status == 0x90 && data2 > 0)
            noteOn(data1, data2);
        else if (status == 0x80 || status == 0x90)
            noteOff(data1);
        else if (status == 0xb0 && (data1 == 120 || data1 == 123))
            allOff();
        if (soundOff(bytes, size)) {
            behind_ = 0., sounding_ = -1;
            for (auto& port : ports_) {
                port.pulse = 0;
                if (port.kind == Kind::adsr)
                    port.value = 0.;
            }
        } else if (status == 0xb0 && data1 == 1)
            set(Kind::modwheel, data2 / 127.);
        else if (status == 0xe0) {
            bend_ = ((data2 << 7 | data1) - 8192) / 8192.;
            set(Kind::bend, bend_);
            tune();
            for (auto& port : ports_)
                port.bendRatio = std::exp2(bend_ * port.bendCents / 1200.);
        }
    }

    /// The first key after none starts the lfo's delay, in every voice.
    void delayLfo(int offset) noexcept {
        fill(offset);
        for (auto& port : ports_)
            port.opening = 0.;
    }

    /// Fills the rest of the block; the buffers then hold `samples` values each.
    void finish(int samples) noexcept {
        fill(samples);
        at_ = 0;
    }

    /// A block nobody reads: what runs on by itself moves on, and the buffers stay as they are.
    void rest(int samples) noexcept {
        const int n = samples - at_;
        behind_ = behind(samples);
        at_ = 0;
        for (auto& port : ports_) {
            port.pulse = std::max(port.pulse - n, 0);
            if (port.kind == Kind::lfo)
                port.phase += n * port.hz / fs_, port.phase -= std::floor(port.phase), open(port, n);
            else if (port.kind == Kind::noise) // every voice hears the one generator
                for (int s = 0; s < n; ++s)
                    port.shift.sample();
            else if (port.kind == Kind::adsr && port.loops > 0.)
                port.attacking = false, loop(port, n);
            else if (port.kind == Kind::adsr) // no key: whatever is left of an attack goes unheard too
                port.attacking = false, port.value *= std::pow(1. - port.rates[3], n);
        }
    }

    /// The ext jacks' block, full scale at their `volts`: the device's audio input, or white noise for nullptr.
    /// Returns whether a jack hears an input.
    bool plug(const float* input, int samples) noexcept {
        bool heard = false;
        for (auto& port : ports_)
            for (int s = 0; port.kind == Kind::ext && s < samples; ++s) {
                const double x = !input ? white() : std::isfinite(input[s]) ? input[s] : 0.;
                port.buffer[static_cast<size_t>(s)] = static_cast<float>(port.volts * x);
                heard |= input && std::abs(x) > 1e-5;
            }
        return heard;
    }

private:
    struct Held { int note, velocity; };

    /// The share of its travel a time slider's wiper volts have made.
    static double bent(const Port& port, double position, double foot) noexcept {
        if (port.pullOhms <= 0.)
            return position;
        const auto share = [&](double x) {
            const double lower = port.potOhms * x + foot, upper = port.potOhms * (1. - x);
            return lower / (lower + upper * port.pullOhms / (upper + port.pullOhms));
        };
        return (share(position) - share(0.)) / (1. - share(0.));
    }

    /// A CPU's envelope, `samples` on. Its 8-bit product drops the lowest partial, which shortens the longest decays.
    static void loop(Port& port, int samples) noexcept {
        constexpr int full = 0x3fff;
        for (port.phase += samples * port.loops; port.phase >= 1.; port.phase -= 1.) {
            const int rate = static_cast<int>(port.rates[port.attacking ? 0 : port.gated ? 1 : 3]);
            if (port.attacking) {
                port.attacking = (port.level += rate) <= full;
                port.level = std::min(port.level, full);
                continue;
            }
            const int target = port.gated ? static_cast<int>(port.sustain) : 0, above = std::max(port.level - target, 0);
            port.level = target + (above >> 8) * (rate >> 8) + ((above >> 8) * (rate & 255) >> 8) + ((above & 255) * (rate >> 8) >> 8);
        }
        port.value = port.volts * port.level / full;
    }

    /// The semitones the pitch still has to slide at sample `s`.
    double behind(int s) const noexcept { return std::copysign(std::max(std::abs(behind_) - glide_ * (s - at_), 0.), behind_); }

    /// Evenly spread over +-1.
    double white() noexcept {
        noise_ ^= noise_ << 13, noise_ ^= noise_ >> 7, noise_ ^= noise_ << 17;
        return static_cast<double>(noise_ >> 11) * 0x1p-52 - 1.;
    }

    void fill(int to) noexcept {
        to = std::clamp(to, at_, kMaxBlock);
        for (auto& port : ports_) {
            if (port.kind == Kind::pitch && behind_ != 0.) {
                for (int s = at_; s < to; ++s)
                    port.buffer[static_cast<size_t>(s)] = static_cast<float>(port.hzPerVolt > 0. ? port.value * std::exp2(behind(s) / 12.) : port.value + behind(s) / 12. * port.perOctave);
                continue;
            }
            if (port.kind < Kind::noise && port.pulse == 0) {
                std::fill(port.buffer.begin() + at_, port.buffer.begin() + to, static_cast<float>(port.kind == Kind::trigger ? port.low : port.value));
                continue;
            }
            for (int s = at_; s < to && port.kind < Kind::voices; ++s) {
                const bool pulsing = port.pulse > 0 && port.pulse--;
                port.buffer[static_cast<size_t>(s)] = static_cast<float>(
                    port.kind == Kind::noise ? port.low + (port.volts - port.low) * port.shift.sample()
                    : port.kind >= Kind::dco ? advance(port, s)
                    : port.kind == Kind::trigger ? (pulsing ? port.volts : port.low)
                    : port.kind == Kind::gate && pulsing ? port.low : port.value);
            }
        }
        std::fill(loudness_.begin() + at_, loudness_.begin() + to, struck_);
        behind_ = behind(to);
        at_ = to;
    }

    static void open(Port& port, int samples) noexcept {
        port.opening = port.manual && !port.pressed ? 0. : std::min(port.opening + samples * port.opens * (port.manual ? port.manualOpens : 1.), 1.);
    }

    double advance(Port& port, int s) noexcept {
        if (port.kind == Kind::white)
            return port.volts * std::sqrt(3.) * white();
        if (port.kind == Kind::adsr) {
            if (port.loops > 0.)
                loop(port, 1);
            else if (port.attacking && (port.value += (1.2 * port.volts - port.value) * port.rates[0]) >= port.volts)
                port.value = port.volts, port.attacking = false;
            else if (!port.attacking)
                port.value += ((port.gated ? port.sustain * port.volts : 0.) - port.value) * port.rates[port.gated ? 1 : 3];
            return port.value;
        }
        if (port.kind == Kind::lfo) {
            port.phase -= std::floor(port.phase += port.hz / fs_);
            open(port, 1);
            const double shut = port.manual ? port.manualShut : port.shut;
            return port.volts * port.depth * std::max((port.opening - shut) / (1. - shut), 0.) * (port.wave == Wave::saw ? port.phase : port.wave == Wave::square ? double(port.phase < .5) : 4. * std::abs(port.phase - .5) - 1.);
        }
        const double vibrato = port.vibratoCents > 0. ? std::exp2(port.vibratoCents / 1200. * ports_[0].buffer[static_cast<size_t>(s)] / ports_[0].volts) : 1.;
        const double slide = behind_ != 0. ? std::exp2(behind(s) / 12.) : 1.;
        if ((port.phase += port.hz * port.range * port.raised * port.bendRatio * vibrato * slide / fs_) >= 1.) {
            port.phase -= std::floor(port.phase);
            port.high = !port.high;
        }
        return port.kind == Kind::dco ? port.volts * port.phase : port.high ? port.volts : port.low;
    }

    void set(Kind kind, double amount) noexcept {
        for (auto& port : ports_)
            if (port.kind == kind)
                port.value = port.volts * amount;
    }

    const Held* active() const noexcept {
        if (held_.empty())
            return nullptr;
        const auto byNote = [](const Held& a, const Held& b) { return a.note < b.note; };
        const auto priority = modern_ ? Priority::last : unison_ ? Priority::low : priority_;
        return priority == Priority::last ? &held_.back()
             : priority == Priority::low ? &*std::ranges::min_element(held_, byNote) : &*std::ranges::max_element(held_, byNote);
    }

    void tune() noexcept {
        const double note = sounding_ + (ownBend_ ? 0. : bend_ * bendRange_);
        for (auto& port : ports_)
            if (port.kind == Kind::pitch && sounding_ >= 0)
                port.value = port.hzPerVolt > 0. ? 440. * std::exp2((note - 69) / 12.) * port.range * port.raised / port.hzPerVolt
                                                 : port.low + ((note - port.refNote) / 12. + std::log2(port.range * port.raised)) * port.perOctave;
    }

    void sound(const Held& note, bool strike, bool gateOpen = false) noexcept {
        if (glides_ && sounding_ >= 0)
            behind_ += sounding_ - note.note;
        sounding_ = note.note;
        tune();
        if (strike)
            struck_ = static_cast<float>(note.velocity) / 127.f;
        for (auto& port : ports_) {
            if (port.note >= 0 && port.note != note.note && port.kind == Kind::gate)
                continue;
            if (port.kind == Kind::gate)
                port.value = port.volts;
            // A note that starts while another is held slides to its pitch; a loud enough note is accented.
            else if (port.kind == Kind::slide)
                port.value = strike ? port.low : port.volts;
            else if (port.kind == Kind::accent)
                port.value = note.velocity >= port.threshold ? port.volts : port.low;
            else if (port.kind == Kind::dco || port.kind == Kind::sub)
                port.hz = 440. * std::exp2((note.note - 69) / 12.);
            port.gated = true;
            if (!strike || (port.note >= 0 && port.note != note.note))
                continue;
            if (port.kind == Kind::velocity)
                port.value = port.volts * note.velocity / 127.;
            port.attacking = true;
            if (port.kind == Kind::adsr)
                port.phase = 1.; // the CPU takes its first step with the key
            // A retriggered gate drops for the pulse width, so an envelope fed by the gate alone starts again.
            if ((port.kind == Kind::trigger && note.velocity >= port.minVelocity) || (port.kind == Kind::gate && gateOpen))
                port.pulse = static_cast<int>(port.widthSamples);
        }
    }

    bool strikesAgain() const noexcept { return modern_ || (retrigger_ && !unison_); }

    void noteOn(int note, int velocity) noexcept {
        std::erase_if(held_, [&](const Held& h) { return h.note == note; });
        const auto* before = active();
        const int was = before ? before->note : -1;
        if (held_.size() < 128)
            held_.push_back({note, velocity});
        const bool again = strikesAgain();
        if (const auto* now = active(); now->note != was || again)
            sound(*now, was < 0 || again, was >= 0);
    }

    void noteOff(int note) noexcept {
        const auto* before = active();
        const int was = before ? before->note : -1;
        std::erase_if(held_, [&](const Held& h) { return h.note == note; });
        if (const auto* now = active(); now && now->note != was)
            // Without a gate it is a drum, which only a press strikes.
            sound(*now, strikesAgain() && std::ranges::find(ports_, Kind::gate, &Port::kind) != ports_.end(), true);
        else if (!now)
            allOff();
    }

    void allOff() noexcept {
        held_.clear();
        for (auto& port : ports_)
            port.gated = port.attacking = false;
        for (auto& port : ports_)
            if (port.kind == Kind::gate) {
                port.value = port.low;
                port.pulse = 0;
            }
    }

    std::vector<Port> ports_;
    double fs_ = 48000., bend_ = 0., bendRange_ = 2.;
    std::vector<float> loudness_ = std::vector<float>(kMaxBlock, 1.f);
    float struck_ = 1.f;
    int sounding_ = -1;
    double behind_ = 0., glide_ = 0.;
    bool glides_ = false;
    bool ownBend_ = false;
    std::uint64_t noise_ = 0x9e3779b97f4a7c15ull;
    std::vector<Held> held_ = [] { std::vector<Held> held; held.reserve(128); return held; }();
    Priority priority_ = Priority::last;
    bool retrigger_ = true, unison_ = false, modern_ = false;
    int at_ = 0;
};

}  // namespace wdf
