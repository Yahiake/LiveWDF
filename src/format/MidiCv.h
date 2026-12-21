#pragma once

// MIDI as control voltages: a synth's keyboard, wheels and bender are `src` parts with a `cv` property, and each block
// this turns the host's MIDI into one buffer of volts per such source, changing at each event's sample offset.
// A `noise` source is a drum machine's digital noise generator, which plays on its own.

#include "Document.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace wdf {

class MidiCv {
public:
    // voices: the summed voices of an instrument's voice set; shared: a net a voice takes from the shared part. Both are
    // filled by the voice pool, not by MIDI.
    enum class Kind { pitch, gate, trigger, velocity, modwheel, bend, noise, voices, shared };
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
        double volts, low = 0., perOctave = 1., refNote = 60., hzPerVolt = 0., widthSamples = 0.;
        std::vector<float> buffer = std::vector<float>(kMaxBlock);
        double value = 0.;
        int pulse = 0; // samples left of a trigger pulse or a retrigger's gate gap
        int note = -1; // a trigger or gate that answers only this note, as a drum machine's instruments do
        int minVelocity = 0; // a trigger that fires only on notes this loud, as a drum machine's accent does
        ShiftRegister shift;
    };

    MidiCv() = default;
    /// The ports of `doc`'s CV sources, by their index in `sources`; each holds its drawn level until MIDI moves it.
    MidiCv(const LiveWDFDocument& doc, const std::vector<Src>& sources, double sampleRate) {
        if (!doc.instrument)
            return;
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
            static constexpr const char* names[] = {"pitch", "gate", "trigger", "velocity", "modwheel", "bend", "noise", "voices", "shared"};
            const auto kind = std::ranges::find(names, cv->second);
            if (kind == std::end(names))
                continue;
            Port port{static_cast<Kind>(kind - std::begin(names)), static_cast<size_t>(at - sources.begin()), 0.};
            if (port.kind == Kind::pitch) {
                port.perOctave = value("voltsPerOctave", 1.);
                port.hzPerVolt = value("hzPerVolt", 0.);
                port.refNote = value("refNote", 60.);
                port.low = value("refVolts", 0.);
            } else if (port.kind == Kind::gate || port.kind == Kind::trigger) {
                port.volts = value("highVolts", 5.);
                port.low = value("lowVolts", 0.);
                port.widthSamples = std::max(1., value("widthMs", 1.) * 1e-3 * sampleRate);
                port.note = static_cast<int>(value("note", -1.));
                port.minVelocity = static_cast<int>(value("minVelocity", 0.));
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
                port.volts = value("volts", port.kind == Kind::bend ? 1. / 6. : 5.);
            }
            port.value = at->dc;
            ports_.push_back(std::move(port));
        }
    }

    const std::vector<Port>& ports() const noexcept { return ports_; }
    std::vector<Port>& ports() noexcept { return ports_; }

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
        else if (status == 0xb0 && data1 == 1)
            set(Kind::modwheel, data2 / 127.);
        else if (status == 0xe0)
            set(Kind::bend, ((data2 << 7 | data1) - 8192) / 8192.);
    }

    /// Fills the rest of the block; the buffers then hold `samples` values each.
    void finish(int samples) noexcept {
        fill(samples);
        at_ = 0;
    }

private:
    struct Held { int note, velocity; };

    void fill(int to) noexcept {
        to = std::clamp(to, at_, kMaxBlock);
        for (auto& port : ports_)
            for (int s = at_; s < to && port.kind < Kind::voices; ++s) {
                const bool pulsing = port.pulse > 0 && port.pulse--;
                port.buffer[static_cast<size_t>(s)] = static_cast<float>(
                    port.kind == Kind::noise ? port.low + (port.volts - port.low) * port.shift.sample()
                    : port.kind == Kind::trigger ? (pulsing ? port.volts : port.low)
                    : port.kind == Kind::gate && pulsing ? port.low : port.value);
            }
        at_ = to;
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
        return priority_ == Priority::last ? &held_.back()
             : priority_ == Priority::low ? &*std::ranges::min_element(held_, byNote) : &*std::ranges::max_element(held_, byNote);
    }

    void sound(const Held& note, bool strike) noexcept {
        for (auto& port : ports_) {
            if (port.note >= 0 && port.note != note.note && port.kind == Kind::gate)
                continue;
            if (port.kind == Kind::pitch)
                port.value = port.hzPerVolt > 0. ? 440. * std::exp2((note.note - 69) / 12.) / port.hzPerVolt
                                                 : port.low + (note.note - port.refNote) / 12. * port.perOctave;
            else if (port.kind == Kind::gate)
                port.value = port.volts;
            if (!strike || (port.note >= 0 && port.note != note.note))
                continue;
            if (port.kind == Kind::velocity)
                port.value = port.volts * note.velocity / 127.;
            // A retriggered gate drops for the pulse width, so an envelope fed by the gate alone starts again.
            if ((port.kind == Kind::trigger && note.velocity >= port.minVelocity) || (port.kind == Kind::gate && held_.size() > 1))
                port.pulse = static_cast<int>(port.widthSamples);
        }
    }

    void noteOn(int note, int velocity) noexcept {
        std::erase_if(held_, [&](const Held& h) { return h.note == note; });
        const auto* before = active();
        const int was = before ? before->note : -1;
        if (held_.size() < 128)
            held_.push_back({note, velocity});
        if (const auto* now = active(); now->note != was || retrigger_)
            sound(*now, was < 0 || retrigger_);
    }

    void noteOff(int note) noexcept {
        const auto* before = active();
        const int was = before ? before->note : -1;
        std::erase_if(held_, [&](const Held& h) { return h.note == note; });
        if (const auto* now = active(); now && now->note != was)
            sound(*now, false);
        else if (!now)
            allOff();
    }

    void allOff() noexcept {
        held_.clear();
        for (auto& port : ports_)
            if (port.kind == Kind::gate) {
                port.value = port.low;
                port.pulse = 0;
            }
    }

    std::vector<Port> ports_;
    std::vector<Held> held_ = [] { std::vector<Held> held; held.reserve(128); return held; }();
    Priority priority_ = Priority::last;
    bool retrigger_ = true;
    int at_ = 0;
};

}  // namespace wdf
