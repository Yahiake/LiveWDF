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
#include "VoiceLiteOta4Fast.h"
#include "VoiceLiteOsc.h"
#include "VoiceLiteProphet.h"
#include "VoiceLiteSawVco.h"
#include "VoiceLiteSem.h"
#include "VoiceLiteSh101.h"
#include "VoiceLiteTb303.h"
#include "VoiceLiteUtil.h"
#include "VoiceLiteVca.h"

#include <algorithm>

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
        {"prophet-glide", [] { return std::make_unique<ProphetGlide>(); }},
        {"prophet-wheel", [] { return std::make_unique<ProphetWheel>(); }},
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
        {"ota4-fast", [] { return std::make_unique<Ota4Fast>(); }},
        {"ota4-one", [] { return std::make_unique<Ota4One>(); }},
        {"ladder4-fast", [] { return std::make_unique<Ladder4Fast>(); }},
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
        {"triangle-bank", [] { return std::make_unique<TriangleBank>(); }},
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
        {"sh101-mod", [] { return std::make_unique<Sh101Mod>(); }},
        {"sh101-vco", [] { return std::make_unique<Sh101Vco>(); }},
        {"sh101-vca", [] { return std::make_unique<Sh101Vca>(); }},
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

bool Voice::load(const std::string& json, double sampleRate, int voice) {
    wdf::json::Value root;
    std::string error;
    return wdf::json::Value::parse(json, root, error) && load(root, sampleRate, voice);
}

bool Voice::load(const wdf::json::Value& root, double sampleRate, int voice) {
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
        slot.module = type->second.make(), slot.run = type->second.run, slot.two = type->second.two, slot.four = type->second.four;
        slot.lagged = block["lag"].asInt(0) > 0;
        auto entry = block;
        entry["tables"] = root["tables"];
        entry["temperature"] = root["temperature"];
        // a consumer that sums its inputs through source resistances ("rs") takes them from the sources' declared rout
        if (auto& rs = entry["params"]["rs"]; rs.arrVal.size() <= slot.module->inputs().size()) {
            const auto inputs = slot.module->inputs();
            for (size_t i = 0; i < rs.arrVal.size(); ++i)
                for (const auto& wire : root["wires"].arrVal) {
                    const auto from = wire["from"].asString(), dot = from.substr(0, from.find('.'));
                    if (wire["to"].asString() != block["id"].asString() + "." + inputs[i])
                        continue;
                    for (const auto& source : root["modules"].arrVal)
                        if (source["id"].asString() == dot && source["rout"][from.substr(dot.size() + 1)].type == wdf::json::Type::Number)
                            rs.arrVal[i] = source["rout"][from.substr(dot.size() + 1)];
                }
        }
        slot.every = std::max(block["every"].asInt(1), 1);
        if (!slot.module->load(entry, sampleRate / slot.every))
            return false;
        slot.module->setVoice(voice);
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
    const auto& last = next.slots_.back();
    const int played = last.out + static_cast<int>(last.module->outputs().size());
    const bool forward = std::ranges::none_of(next.slots_, [&](const Slot& slot) {
        return std::ranges::any_of(slot.in, [&](int from) { return from >= slot.out && from < played; });
    });
    const auto hears = [&](size_t midi) {
        return std::ranges::any_of(next.slots_, [&](const Slot& slot) {
            return std::ranges::any_of(slot.in, [&](int from) { return from == next.midiSignal_[midi] || from == next.midiDelayed_[midi]; });
        });
    };
    if (forward && (hears(0) || hears(9)))
        next.run_ = Factory::kRun;
    else if (std::ranges::any_of(next.slots_, [](const Slot& slot) { return slot.every > 1; }))
        return false;
    next.signals_.assign(next.line(signals), 0.);
    size_t widest = 1;
    for (auto& slot : next.slots_) {
        widest = std::max(widest, slot.in.size()), slot.turned.resize(slot.knob.size()), slot.now.resize(slot.module->outputs().size()), slot.rise = slot.last = slot.now;
        for (const int from : slot.in)
            slot.from.push_back(&next.signals_[next.line(from)]);
    }
    next.inScratch_.assign(widest, 0.);
    for (size_t i = 0; i < midiNames.size(); ++i)
        if (hears(i))
            next.drawn_.push_back(i);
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
            inScratch_[i] = *slot.from[i];
        std::ranges::fill(slot.now, 0.);
        slot.module->reset(inScratch_.data(), slot.turned.data(), slot.now.data());
        for (size_t o = 0; o < slot.now.size(); ++o)
            signals_[line(slot.out + static_cast<int>(o))] = slot.now[o];
        slot.last = slot.now, slot.left = 0, slot.high = false;
    }
}

void Voice::process(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from, const float* loudness, double amount) noexcept {
    const Part one = part(ports, out, samples, from, loudness, amount);
    process(one.midi.data(), out, samples, from, loudness, amount);
}

Voice::Part Voice::part(std::span<const wdf::MidiCv::Port> ports, double* out, int samples, int from, const float* loudness, double amount) noexcept {
    using Kind = wdf::MidiCv::Kind;
    std::array<const float*, midiNames.size()> midi{};
    for (const auto& port : ports) {
        if (port.kind == Kind::adsr)
            midi[7] = port.buffer.data();
        else if (port.kind == Kind::lfo) {
            midi[port.wave == wdf::MidiCv::Wave::triangle ? 8 : port.wave == wdf::MidiCv::Wave::saw ? 14 : 15] = port.buffer.data();
            if (!midi[16]) // the delayed one comes first, and an older sheet has only the other
                midi[16] = port.buffer.data();
        } else if (port.kind == Kind::shared || port.kind == Kind::voices || port.kind == Kind::white || port.kind == Kind::noise)
            midi[port.kind == Kind::white ? 11 : port.kind == Kind::noise ? 13 : 9] = port.buffer.data();
        else if (port.kind == Kind::ext)
            midi[12] = port.buffer.data();
        const bool trigger = port.kind == Kind::trigger;
        if (port.kind >= Kind::noise || (trigger && port.volts < port.low))
            continue;
        const bool accent = port.kind == Kind::accent || (trigger && port.minVelocity > 0);
        midi[port.kind == Kind::slide ? 17 : trigger && choke_ >= 0 && port.note == choke_ ? 10 : accent ? 6 : static_cast<size_t>(port.kind)] = port.buffer.data();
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
    signals_[line(jack.signal)] = volts(jack.from) * out + volts(jack.to) * in;
    signals_[line(jack.signal + 1)] = (jack.from > 0) * out + (jack.to > 0) * in;
}

/// Takes in up to `samples` of CV at `at`, as far as the knobs stand still, and returns how many.
int Voice::hear(const Part& part, int at, int samples) noexcept {
    const float* const loudness = part.loudness;
    if (const double open = loudness ? part.amount * loudness[at] : 0.; open != opened_)
        opened_ = open, moved_ = true;
    turn();
    int count = std::min(samples, cabled() ? 1 : static_cast<int>(run_));
    if (loudness)
        count = static_cast<int>(std::find_if(loudness + at, loudness + at + count, [&](float v) { return v != loudness[at]; }) - (loudness + at));
    return count;
}

void Voice::glide(Slot& slot, int count) noexcept {
    double* const out = &signals_[line(slot.out)];
    const double* const gate = slot.from[0];
    const auto high = [&](int n) { return gate[n] > 2.5; };
    for (int n = 0, run; n < count; n += run) {
        if (std::exchange(slot.high, high(n)) != high(n) || slot.left == 0) { // at once when a gate moves, or a short gap would go unseen
            for (size_t i = 0; i < slot.in.size(); ++i)
                inScratch_[i] = slot.from[i][n];
            slot.module->step(inScratch_.data(), slot.turned.data(), slot.now.data());
            for (size_t o = 0; o < slot.now.size(); ++o)
                slot.rise[o] = (slot.now[o] - slot.last[o]) / slot.every;
            slot.left = slot.every;
        }
        for (run = 1; run < std::min(slot.left, count - n) && high(n + run) == slot.high;)
            ++run;
        slot.left -= run;
        for (size_t o = 0; o < slot.now.size(); ++o)
            for (int k = 0; k < run; ++k)
                out[o * Factory::kRun + static_cast<size_t>(n + k)] = slot.last[o] + (k + 1) * slot.rise[o];
        for (size_t o = 0; o < slot.now.size(); ++o)
            slot.last[o] += run * slot.rise[o];
    }
}

void Voice::play(std::span<const Part> parts, int samples, int from) noexcept {
    if (parts[0].voice->run_ == 1) {
        for (const auto& [voice, midi, out, loudness, amount] : parts)
            voice->process(midi.data(), out, samples, from, loudness, amount);
        return;
    }
    for (int n = from, count; n < from + samples; n += count) {
        count = from + samples - n;
        for (const auto& part : parts)
            count = part.voice->hear(part, n, count);
        for (const auto& part : parts) {
            auto& v = *part.voice;
            for (const size_t i : v.drawn_)
                if (v.lag_ == 0) {
                    double* const line = &v.signals_[v.line(v.midiSignal_[i])];
                    for (int k = 0; k < count; ++k)
                        line[k] = part.midi[i] ? part.midi[i][n + k] : 0.;
                } else for (int k = 0; k < count; ++k) {
                    const auto now = static_cast<size_t>((v.at_ + k) % kMaxLag), at = static_cast<size_t>(k);
                    const double value = part.midi[i] ? part.midi[i][n + k] : 0.;
                    v.signals_[v.line(v.midiSignal_[i]) + at] = value;
                    v.signals_[v.line(v.midiDelayed_[i]) + at] = v.delayLine_[i][(now + static_cast<size_t>(kMaxLag - v.lag_)) % kMaxLag];
                    v.delayLine_[i][now] = value;
                }
            v.at_ = (v.at_ + count) % kMaxLag;
            for (size_t j = 0; count == 1 && j < v.jacks_.size(); ++j)
                v.cross(v.jacks_[j]);
        }
        for (size_t m = 0; m < parts[0].voice->slots_.size(); ++m) {
            const auto to = [&](Voice& v) { return &v.signals_[v.line(v.slots_[m].out)]; };
            const auto& first = parts[0].voice->slots_[m];
            if (first.four && parts.size() > 1) {
                std::array<Module*, 4> modules{};
                std::array<const double* const*, 4> in{};
                std::array<double*, 4> out{};
                for (size_t p = 0; p < parts.size(); ++p) {
                    auto& slot = parts[p].voice->slots_[m];
                    modules[p] = slot.module.get(), in[p] = slot.from.data(), out[p] = to(*parts[p].voice);
                }
                first.four(modules.data(), in.data(), out.data(), count);
                continue;
            }
            size_t paired = 0;
            for (; first.two && paired + 1 < parts.size(); paired += 2) {
                auto &a = parts[paired].voice->slots_[m], &b = parts[paired + 1].voice->slots_[m];
                first.two({a.module.get(), b.module.get()}, {a.from.data(), b.from.data()}, {a.turned.data(), b.turned.data()}, {to(*parts[paired].voice), to(*parts[paired + 1].voice)}, count);
            }
            for (const auto& part : parts.subspan(paired)) {
                auto& slot = part.voice->slots_[m];
                if (slot.every > 1)
                    part.voice->glide(slot, count);
                else
                    slot.run(*slot.module, slot.from.data(), part.voice->inScratch_.data(), slot.turned.data(), slot.now.data(), to(*part.voice), slot.in.size(), slot.now.size(), count);
            }
        }
        for (const auto& part : parts) {
            auto& v = *part.voice;
            double* const played = &v.signals_[v.line(v.output_)];
            std::copy_n(played, count, part.out + n);
            for (auto& send : v.sends_)
                std::copy_n(&v.signals_[v.line(send.from)], count, send.volts.begin() + n);
            *played = played[count - 1]; // output() reads it
        }
    }
}

void Voice::process(const float* const* midi, double* out, int samples, int from, const float* loudness, double amount) noexcept {
    if (run_ > 1) {
        Part one{this, {}, out, loudness, amount};
        std::copy_n(midi, midiNames.size(), one.midi.begin());
        return play({&one, 1}, samples, from);
    }
    turn();
    const bool patched = cabled();
    for (int n = from; n < from + samples; ++n) {
        if (const double open = loudness ? amount * loudness[n] : 0.; open != opened_)
            opened_ = open, moved_ = true, turn();
        for (const size_t i : drawn_) {
            const double value = midi[i] ? midi[i][n] : 0.;
            signals_[static_cast<size_t>(midiSignal_[i])] = value;
            signals_[static_cast<size_t>(midiDelayed_[i])] = delayLine_[i][static_cast<size_t>((at_ + kMaxLag - lag_) % kMaxLag)];
            delayLine_[i][static_cast<size_t>(at_)] = value;
        }
        at_ = (at_ + 1) % kMaxLag;
        for (size_t j = 0; patched && j < jacks_.size(); ++j)
            cross(jacks_[j]);
        for (auto& slot : slots_) {
            for (size_t i = 0; i < slot.in.size(); ++i)
                inScratch_[i] = signals_[static_cast<size_t>(slot.in[i])];
            slot.module->step(inScratch_.data(), slot.turned.data(), &signals_[static_cast<size_t>(slot.out)]);
        }
        out[n] = signals_[static_cast<size_t>(output_)];
        for (auto& send : sends_)
            send.volts[static_cast<size_t>(n)] = static_cast<float>(signals_[static_cast<size_t>(send.from)]);
    }
}

void Voice::skip(long long samples) noexcept {
    std::array<std::array<float, 64>, midiNames.size()> still;
    std::array<const float*, midiNames.size()> midi{};
    for (const size_t i : drawn_)
        still[i].fill(static_cast<float>(signals_[line(midiSignal_[i])])), midi[i] = still[i].data();
    std::array<float, 64> open;
    open.fill(1.f);
    std::array<double, 64> unheard;
    long long passed = std::max(samples - kCatchUp, 0ll);
    double least = 1.;
    for (long long n = passed; n <= samples && samples > kCatchUp; ++n) {
        double off = 0.;
        for (const auto& slot : slots_) {
            const double cycles = static_cast<double>(n) * slot.module->cycles();
            off = std::max(off, std::abs(cycles - std::round(cycles)));
        }
        if (off <= least)
            least = off, passed = n;
    }
    for (auto& slot : slots_)
        slot.module->skip(passed);
    long long played = samples - passed;
    for (; played > 0; played -= 64)
        process(midi.data(), unheard.data(), static_cast<int>(std::min(played, 64ll)), 0, open.data(), opened_);
}

} // namespace livewdf::voicelite
