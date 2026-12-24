#include "VoiceLite.h"

#include "VoiceLite909.h"
#include "VoiceLiteAdsr.h"
#include "VoiceLiteBbd.h"
#include "VoiceLiteClap.h"
#include "VoiceLiteDco.h"
#include "VoiceLiteDrum.h"
#include "VoiceLiteFilters.h"
#include "VoiceLiteGainSum.h"
#include "VoiceLiteMs20.h"
#include "VoiceLiteNetwork.h"
#include "VoiceLiteOsc.h"
#include "VoiceLiteProphet.h"
#include "VoiceLiteSawVco.h"
#include "VoiceLiteSem.h"
#include "VoiceLiteTb303.h"
#include "VoiceLiteUtil.h"
#include "VoiceLiteVca.h"

#include <algorithm>
#include <ranges>

namespace livewdf::voicelite {

std::map<std::string, Factory>& registry() {
    static std::map<std::string, Factory> types{
        {"saw-vco", [] { return std::make_unique<SawVco>(); }},
        {"ladder4", [] { return std::make_unique<Ladder4>(); }},
        {"adsr", [] { return std::make_unique<Adsr>(); }},
        {"vca", [] { return std::make_unique<Vca>(); }},
        {"cem3340", [] { return std::make_unique<Cem3340>(); }},
        {"cem3310", [] { return std::make_unique<Cem3310>(); }},
        {"cem3320", [] { return std::make_unique<Cem3320>(); }},
        {"prophet-mixer", [] { return std::make_unique<ProphetMixer>(); }},
        {"prophet-mod", [] { return std::make_unique<ProphetMod>(); }},
        {"prophet-vca", [] { return std::make_unique<ProphetVca>(); }},
        {"wave-shapers", [] { return std::make_unique<WaveShapers>(); }},
        {"contour", [] { return std::make_unique<Contour>(); }},
        {"glide-hold", [] { return std::make_unique<Glide>(); }},
        {"mixer", [] { return std::make_unique<Mixer>(); }},
        {"dco", [] { return std::make_unique<Dco>(); }},
        {"sum", [] { return std::make_unique<Sum>(); }},
        {"noise", [] { return std::make_unique<Noise>(); }},
        {"lfo", [] { return std::make_unique<Lfo>(); }},
        {"ring-mod", [] { return std::make_unique<RingMod>(); }},
        {"ota4", [] { return std::make_unique<Ota4>(); }},
        {"svf2", [] { return std::make_unique<Svf2>(); }},
        {"sallen-key", [] { return std::make_unique<SallenKey>(); }},
        {"strike", [] { return std::make_unique<Strike>(); }},
        {"sweep", [] { return std::make_unique<Sweep>(); }},
        {"bridged-t", [] { return std::make_unique<BridgedT>(); }},
        {"tone-level", [] { return std::make_unique<ToneLevel>(); }},
        {"resonator", [] { return std::make_unique<Resonator>(); }},
        {"hit-env", [] { return std::make_unique<HitEnv>(); }},
        {"hold-env", [] { return std::make_unique<HoldEnv>(); }},
        {"noise-gate", [] { return std::make_unique<NoiseGate>(); }},
        {"two-pole", [] { return std::make_unique<TwoPole>(); }},
        {"sum-amp", [] { return std::make_unique<SumAmp>(); }},
        {"clap-vca", [] { return std::make_unique<ClapVca>(); }},
        {"bbd", [] { return std::make_unique<Bbd>(); }},
        {"network", [] { return std::make_unique<Network>(); }},
        {"high-pass", [] { return std::make_unique<HighPass>(); }},
        {"square-bank", [] { return std::make_unique<SquareBank>(); }},
        {"accent-env", [] { return std::make_unique<AccentEnv>(); }},
        {"triangle-vco", [] { return std::make_unique<TriangleVco>(); }},
        {"clip-vca", [] { return std::make_unique<ClipVca>(); }},
        {"gain-sum", [] { return std::make_unique<GainSum>(); }},
        {"sync-vco", [] { return std::make_unique<SyncVco>(); }},
        {"ads", [] { return std::make_unique<Ads>(); }},
        {"sem-mixer", [] { return std::make_unique<SemMixer>(); }},
        {"sem-select", [] { return std::make_unique<SemSelect>(); }},
        {"tb303-vco", [] { return std::make_unique<Tb303Vco>(); }},
        {"tb303-env", [] { return std::make_unique<Tb303Env>(); }},
        {"tb303-vcf", [] { return std::make_unique<Tb303Vcf>(); }},
        {"ms20-mod", [] { return std::make_unique<Ms20Mod>(); }},
        {"ms20-vco", [] { return std::make_unique<Ms20Vco>(); }},
        {"ms20-vcf", [] { return std::make_unique<Ms20Vcf>(); }},
    };
    return types;
}

double table(const std::vector<double>& knots, const std::vector<double>& values, double x) noexcept {
    if (x <= knots.front())
        return values.front();
    if (x >= knots.back())
        return values.back();
    const auto i = static_cast<size_t>(std::upper_bound(knots.begin(), knots.end(), x) - knots.begin());
    const double w = (x - knots[i - 1]) / (knots[i] - knots[i - 1]);
    return values[i - 1] * (1. - w) + values[i] * w;
}

bool Voice::load(const std::string& json, double sampleRate) {
    wdf::json::Value root;
    std::string error;
    return wdf::json::Value::parse(json, root, error) && load(root, sampleRate);
}

bool Voice::load(const wdf::json::Value& root, double sampleRate) {
    if (root["kind"].asString() != "voice")
        return false;
    Voice next;
    next.fingerprint = root["fingerprint"].asString();
    next.choke_ = root["choke"].asInt(-1);
    std::map<std::string, int> signal; // "module.output" or "midi.<cv>" -> index in signals_
    for (size_t i = 0; i < midiNames.size(); ++i) {
        next.midiSignal_[i] = static_cast<int>(i);
        signal[std::string("midi.") + midiNames[i]] = static_cast<int>(i);
    }
    int signals = static_cast<int>(midiNames.size());
    // An oscillator declares the samples its output lags its core ("lag"); MIDI into every other module is delayed by
    // the largest lag so control paths stay aligned with the audio.
    for (const auto& block : root["modules"].arrVal)
        next.lag_ = std::max(next.lag_, block["lag"].asInt(0));
    if (next.lag_ >= kMaxLag)
        return false;
    for (size_t i = 0; i < midiNames.size(); ++i)
        next.midiDelayed_[i] = signals++;
    for (const auto& block : root["modules"].arrVal) {
        const auto type = registry().find(block["type"].asString());
        if (type == registry().end())
            return false;
        Slot slot;
        slot.module = type->second.make(), slot.run = type->second.run, slot.four = type->second.four;
        slot.lagged = block["lag"].asInt(0) > 0;
        auto entry = block;
        entry["tables"] = root["tables"];
        // a consumer that sums its inputs through source resistances ("rs") takes them from the sources' declared rout
        if (auto& rs = entry["params"]["rs"]; rs.arrVal.size() == slot.module->inputs().size()) {
            const auto inputs = slot.module->inputs();
            for (size_t i = 0; i < inputs.size(); ++i)
                for (const auto& wire : root["wires"].arrVal) {
                    const auto from = wire["from"].asString(), dot = from.substr(0, from.find('.'));
                    if (wire["to"].asString() != block["id"].asString() + "." + inputs[i])
                        continue;
                    for (const auto& source : root["modules"].arrVal)
                        if (source["id"].asString() == dot && source["rout"][from.substr(dot.size() + 1)].type == wdf::json::Type::Number)
                            rs.arrVal[i] = source["rout"][from.substr(dot.size() + 1)];
                }
        }
        if (!slot.module->load(entry, sampleRate))
            return false;
        slot.out = signals;
        for (const auto& name : slot.module->outputs())
            signal[block["id"].asString() + "." + name] = signals++;
        for (const auto& name : slot.module->knobs()) {
            const auto label = block["knobs"][name].asString();
            const auto [at, added] = next.knobIndex_.emplace(label, static_cast<int>(next.knobs_.size()));
            if (added)
                next.knobs_.push_back(root["defaults"][label].asDouble(0.5));
            slot.knob.push_back(at->second);
            if (name == "cutoff" || name == "lpf")
                next.cutoff_ = at->second, next.cutoffLabel_ = label;
        }
        next.slots_.push_back(std::move(slot));
    }
    next.fadeStep_ = 1. / (.01 * sampleRate);
    for (const auto& jack : root["jacks"]["in"].arrVal) {
        signal["jack." + jack["to"].asString()] = signals;
        next.jacks_.push_back({signals});
        signals += 2;
    }
    for (const auto& jack : root["jacks"]["out"].arrVal) {
        const auto from = signal.find(jack["from"].asString());
        if (from == signal.end() && jack["from"].type == wdf::json::Type::String)
            return false;
        next.taps_.push_back({from == signal.end() ? -1 : from->second, jack["volts"].asDouble(0.)});
    }
    // inputs: a wire names the source of each module input; an input without a wire reads a constant zero
    const int zero = signals++;
    for (size_t m = 0; m < next.slots_.size(); ++m) {
        const auto id = root["modules"].arrVal[m]["id"].asString();
        for (const auto& name : next.slots_[m].module->inputs()) {
            int source = zero;
            for (const auto& wire : root["wires"].arrVal)
                if (wire["to"].asString() == id + "." + name) {
                    const auto found = signal.find(wire["from"].asString());
                    if (found == signal.end())
                        return false;
                    source = found->second;
                    if (source < static_cast<int>(midiNames.size()) && !next.slots_[m].lagged && next.lag_ > 0)
                        source = next.midiDelayed_[static_cast<size_t>(source)];
                }
            next.slots_[m].in.push_back(source);
        }
        for (const auto& name : next.slots_[m].module->jacks()) {
            const auto found = signal.find("jack." + id + "." + name);
            next.slots_[m].in.push_back(found == signal.end() ? zero : found->second);
            next.slots_[m].in.push_back(found == signal.end() ? zero : found->second + 1);
        }
    }
    const auto out = signal.find(root["out"].asString());
    if (out == signal.end())
        return false;
    next.output_ = out->second;
    for (const auto& [net, from] : root["sends"].objVal) {
        const auto found = signal.find(from.asString());
        if (found == signal.end())
            return false;
        next.sends_.push_back({net, found->second, std::vector<float>(wdf::MidiCv::kMaxBlock)});
    }
    next.signals_.assign(line(signals), 0.);
    size_t widest = 1;
    for (auto& slot : next.slots_)
        widest = std::max(widest, slot.in.size()), slot.turned.resize(slot.knob.size()), slot.now.resize(slot.module->outputs().size());
    next.inScratch_.assign(widest, 0.);
    for (size_t i = 0; i < midiNames.size(); ++i)
        if (std::ranges::any_of(next.slots_, [&](const Slot& slot) {
                return std::ranges::any_of(slot.in, [&](int from) { return from == next.midiSignal_[i] || from == next.midiDelayed_[i]; });
            }))
            next.drawn_.push_back(i);
    // A wire back to an earlier module, or to itself, brings the sample before.
    const size_t count = next.slots_.size();
    std::vector<std::vector<char>> feeds(count, std::vector<char>(count)); // [a][b]: b hears a, over any number of wires
    for (size_t m = 0; m < count; ++m)
        for (const int from : next.slots_[m].in) {
            size_t source = 0;
            while (source < count && (from < next.slots_[source].out || from >= next.slots_[source].out + static_cast<int>(next.slots_[source].now.size())))
                ++source;
            if (source < count)
                feeds[source][m] = true;
            next.slots_[m].from.push_back(&next.signals_[line(from) + (source < count && source >= m ? 0 : 1)]);
        }
    for (size_t k = 0; k < count; ++k)
        for (size_t a = 0; a < count; ++a)
            for (size_t b = 0; b < count; ++b)
                feeds[a][b] |= feeds[a][k] && feeds[k][b];
    for (std::vector<char> done(count); std::ranges::count(done, 0) > 0;)
        for (size_t m = 0; m < count; ++m) {
            const auto looped = [&](size_t a) { return a == m || (feeds[a][m] && feeds[m][a]); };
            if (done[m] || !std::ranges::all_of(std::views::iota(size_t{0}, count), [&](size_t a) { return done[a] || looped(a) || !feeds[a][m]; }))
                continue;
            auto& together = next.order_.emplace_back();
            for (size_t a = 0; a < count; ++a)
                if (looped(a))
                    together.push_back(a), done[a] = true;
        }
    *this = std::move(next);
    reset();
    return true;
}

void Voice::setKnob(const std::string& label, double position) noexcept {
    if (const auto found = knobIndex_.find(label); found != knobIndex_.end())
        moved_ |= std::exchange(knobs_[static_cast<size_t>(found->second)], position) != position;
}

void Voice::turn() noexcept {
    if (!std::exchange(moved_, false))
        return;
    for (auto& slot : slots_) {
        for (size_t i = 0; i < slot.knob.size(); ++i)
            slot.turned[i] = std::min(knobs_[static_cast<size_t>(slot.knob[i])] + (slot.knob[i] == cutoff_ ? opened_ : 0.), 1.);
        slot.module->setKnobs(slot.turned.data());
    }
}

void Voice::reset(double shared) noexcept {
    turn();
    // signals_ holds DC levels during the reset, in module order (the instrument's modules feed forward)
    std::fill(signals_.begin(), signals_.end(), 0.);
    signals_[line(midiSignal_[9])] = signals_[line(midiDelayed_[9])] = shared;
    for (auto& line : delayLine_)
        line.fill(0.);
    at_ = 0;
    for (auto& slot : slots_) {
        for (size_t i = 0; i < slot.in.size(); ++i)
            inScratch_[i] = signals_[line(slot.in[i])];
        std::ranges::fill(slot.now, 0.);
        slot.module->reset(inScratch_.data(), slot.turned.data(), slot.now.data());
        for (size_t o = 0; o < slot.now.size(); ++o)
            signals_[line(slot.out + static_cast<int>(o))] = slot.now[o];
    }
}

void Voice::process(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from, const float* loudness, double amount) noexcept {
    const Part one = part(ports, out, samples, from, loudness, amount);
    play({&one, 1}, samples, from);
}

Voice::Part Voice::part(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from, const float* loudness, double amount) noexcept {
    using Kind = wdf::MidiCv::Kind;
    std::array<const float*, midiNames.size()> midi{};
    for (const auto& port : ports) {
        if (port.kind == Kind::adsr)
            midi[7] = port.buffer.data();
        else if (port.kind == Kind::lfo || port.kind == Kind::shared || port.kind == Kind::voices || port.kind == Kind::white)
            midi[port.kind == Kind::lfo ? 8 : port.kind == Kind::white ? 11 : 9] = port.buffer.data();
        else if (port.kind == Kind::ext)
            midi[12] = port.buffer.data();
        const bool trigger = port.kind == Kind::trigger;
        if (port.kind >= Kind::noise || (trigger && port.volts < port.low))
            continue;
        const bool accent = port.kind == Kind::accent || (trigger && port.minVelocity > 0);
        midi[port.kind == Kind::slide ? 13 : trigger && choke_ >= 0 && port.note == choke_ ? 10 : accent ? 6 : static_cast<size_t>(port.kind)] = port.buffer.data();
        if (port.kind == Kind::velocity) {
            for (size_t n = static_cast<size_t>(from); n < static_cast<size_t>(from + samples); ++n)
                velocity_[n] = port.buffer[n] / static_cast<float>(port.volts);
            midi[static_cast<size_t>(port.kind)] = velocity_.data();
        }
    }
    return {this, midi, out, loudness, amount};
}

void Voice::cross(Jack& jack) noexcept {
    if (jack.fade >= 1. && jack.to != jack.wanted)
        jack.from = std::exchange(jack.to, jack.wanted), jack.fade = 0.;
    jack.fade = std::min(jack.fade + fadeStep_, 1.);
    const double in = jack.fade * jack.fade * (3. - 2. * jack.fade), out = 1. - in;
    const auto volts = [&](int source) {
        const auto& tap = taps_[static_cast<size_t>(source)];
        return tap.signal < 0 ? tap.rest : signals_[line(tap.signal)];
    };
    signals_[line(jack.signal) + 1] = volts(jack.from) * out + volts(jack.to) * in;
    signals_[line(jack.signal + 1) + 1] = (jack.from > 0) * out + (jack.to > 0) * in;
}

void Voice::process(const float* const* midi, double* out, int samples, int from, const float* loudness, double amount) noexcept {
    Part one{this, {}, out, loudness, amount};
    std::copy_n(midi, midiNames.size(), one.midi.begin());
    play({&one, 1}, samples, from);
}

/// Takes in up to `samples` of CV at `at`, and returns how many: a run ends where a knob or a cable moves.
int Voice::hear(const Part& part, int at, int samples) noexcept {
    const auto& [voice, midi, out, loudness, amount] = part;
    if (const double open = loudness ? amount * loudness[at] : 0.; open != opened_)
        opened_ = open, moved_ = true;
    turn();
    int count = std::min(samples, static_cast<int>(Factory::kLine) - 1);
    if (std::ranges::any_of(jacks_, [](const Jack& jack) { return jack.wanted != 0 || jack.to != 0 || jack.fade < 1.; })) {
        count = 1; // a cable brings the sample before
        for (auto& jack : jacks_)
            cross(jack);
    }
    if (loudness)
        count = static_cast<int>(std::find_if(loudness + at, loudness + at + count, [&](float v) { return v != loudness[at]; }) - (loudness + at));
    for (const size_t i : drawn_)
        for (int k = 0; k < count; ++k)
            signals_[line(midiSignal_[i]) + 1 + static_cast<size_t>(k)] = midi[i] ? midi[i][at + k] : 0.;
    return count;
}

void Voice::run(size_t m, int from, int to) noexcept {
    auto& slot = slots_[m];
    slot.run(*slot.module, slot.from.data(), inScratch_.data(), slot.turned.data(), slot.now.data(), &signals_[line(slot.out) + 1], slot.in.size(), slot.now.size(), from, to);
}

void Voice::play(std::span<const Part> parts, int samples, int from) noexcept {
    for (int n = from, count; n < from + samples; n += count) {
        count = from + samples - n;
        for (const auto& part : parts)
            count = part.voice->hear(part, n, count);
        for (const auto& [voice, midi, out, loudness, amount] : parts) {
            for (const size_t i : voice->drawn_)
                for (int k = 0; k < count; ++k) {
                    auto& late = voice->delayLine_[i];
                    voice->signals_[line(voice->midiDelayed_[i]) + 1 + static_cast<size_t>(k)] = late[static_cast<size_t>((voice->at_ + k + kMaxLag - voice->lag_) % kMaxLag)];
                    late[static_cast<size_t>((voice->at_ + k) % kMaxLag)] = voice->signals_[line(voice->midiSignal_[i]) + 1 + static_cast<size_t>(k)];
                }
            voice->at_ = (voice->at_ + count) % kMaxLag;
        }
        for (size_t g = 0; g < parts[0].voice->order_.size(); ++g) {
            const auto& together = parts[0].voice->order_[g];
            if (const auto& slot = parts[0].voice->slots_[together[0]]; slot.four && together.size() == 1 && parts.size() > 1) {
                std::array<Module*, 4> modules;
                std::array<const double* const*, 4> in;
                std::array<const double*, 4> knob;
                std::array<double*, 4> to{};
                for (size_t v = 0; v < 4; ++v) { // a lane without a voice of its own plays the first one's, unheard
                    auto& own = parts[v < parts.size() ? v : 0].voice->slots_[together[0]];
                    modules[v] = own.module.get(), in[v] = own.from.data(), knob[v] = own.turned.data();
                    if (v < parts.size())
                        to[v] = &parts[v].voice->signals_[line(own.out) + 1];
                }
                slot.four(modules.data(), in.data(), knob.data(), to.data(), 0, count);
                continue;
            }
            for (const auto& part : parts)
                for (int k = 0, step = together.size() > 1 ? 1 : count; k < count; k += step)
                    for (const size_t m : together)
                        part.voice->run(m, k, k + step);
        }
        for (const auto& [voice, midi, out, loudness, amount] : parts) {
            auto& signals = voice->signals_;
            std::copy_n(&signals[line(voice->output_) + 1], count, out + n);
            for (auto& send : voice->sends_)
                for (int k = 0; k < count; ++k)
                    send.volts[static_cast<size_t>(n + k)] = static_cast<float>(signals[line(send.from) + 1 + static_cast<size_t>(k)]);
            for (size_t at = 0; at < signals.size(); at += Factory::kLine)
                signals[at] = signals[at + static_cast<size_t>(count)];
        }
    }
}

} // namespace livewdf::voicelite
