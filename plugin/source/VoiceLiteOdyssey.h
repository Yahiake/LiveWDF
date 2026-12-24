#pragma once

// The ARP Odyssey's own modules. Their constants are the sheet's part values.
// `odyssey-mod`: the CV memory with portamento and transpose, the LFO the keys restart, both envelopes and every knob,
// summed at the converters into the oscillators' pitches and widths, the filter's opening and the VCA's control current.
// `odyssey-vco`: both sawtooths with sync, the pulses and the ring modulator sliced from them, and the mixer.
// `odyssey-4075`: the filter module. `odyssey-vca`: the high pass and the CA3080.

#include "VoiceLiteFilters.h"
#include "VoiceLiteMs20.h"

namespace livewdf::voicelite {

namespace odyssey {
using ms20::audio, tb303::kVt, tb303::parallel;
constexpr double kPot = 100e3, kPin = 3.2e3; // a slider, and the 4075's 3.3K at either input beside its transistor

/// A summing node: every input's volts behind its resistance.
struct Node {
    double amps = 0., siemens = 0.;
    void add(double volts, double ohms) noexcept { amps += volts / ohms, siemens += 1. / ohms; }
    /// A slider's wiper, `share` of its track above ground, through `ohms`; `source` stands before the track.
    void slide(double volts, double share, double ohms, double source = 0.) noexcept {
        const double all = kPot + source;
        add(volts * share * kPot / all, ohms + share * kPot * (all - share * kPot) / all);
    }
    double volts() const noexcept { return amps / siemens; }
};
} // namespace odyssey

/// Steps every kEvery samples and slides its outputs to each new value.
class OdysseyMod final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "gate", "trigger"}; }
    std::vector<std::string> knobs() const override {
        return {"portamento", "transpose", "coarse1", "fine1", "lfo1", "env1", "width1", "pwm1", "coarse2", "fine2", "lfo2", "env2", "width2", "pwm2",
                "range1", "lfo_src1", "env_src1", "pwm_src1", "lfo_src2", "env_src2", "pwm_src2", "rate", "cutoff", "kybd", "lfo_vcf", "env_vcf",
                "kybd_src", "lfo_src_vcf", "env_src_vcf", "gain", "env_vca", "env_src_vca", "attack_ar", "release_ar", "attack", "decay", "sustain",
                "release", "adsr_trigger", "ar_trigger", "repeat"};
    }
    std::vector<std::string> outputs() const override { return {"hz1", "hz2", "width1", "width2", "open", "amps"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rate_ = sampleRate, dt_ = kEvery / sampleRate;
        if (!filters::read(p["law_v"], lawVolts_, 13) || !filters::read(p["law"], law_, 13))
            return false;
        // both converters trimmed: an octave per volt, and middle C at the key a volt up with COARSE at .4
        std::array<double, count> knob{};
        knob[coarse1] = .4, knob[fine1] = .5;
        const double low = converter(0, 0., 0., 0., knob.data()), high = converter(0, 1., 0., 0., knob.data());
        octave_ = 1. / (high - low), middle_ = high;
        return true;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        cv_ = pitch_ = in[0], c8_ = c7_ = triangle_ = sine_ = held_ = 0., square_ = gate_ = struck_ = attacking_ = false, wait_ = 0;
        attack_ = decay_ = release_ = attackAr_ = releaseAr_ = {kDiodeIs, kDiodeSlope, 0.}, base_ = {1.41e-15, odyssey::kVt, 0.};
        advance(knob);
        now_ = to_, slope_ = {};
        std::ranges::copy(now_, out);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        gate_ |= in[1] > 6., struck_ |= in[2] > 6. && !pulse_, pulse_ = in[2] > 6.;
        if (wait_ == 0) {
            pitch_ = in[0], now_ = to_;
            advance(knob);
            for (size_t i = 0; i < slope_.size(); ++i)
                slope_[i] = (to_[i] - now_[i]) / kEvery;
            wait_ = kEvery, gate_ = struck_ = false;
        }
        --wait_;
        for (size_t i = 0; i < slope_.size(); ++i)
            out[i] = now_[i] += slope_[i];
    }

private:
    static constexpr int kEvery = 16;
    static constexpr double kDiodeIs = 4.352e-9, kDiodeSlope = 1.905 * .02585;
    static constexpr double kPeak = 11., kTop = 4.05; // C8 where the attack ends, and the triangle's corners
    enum Knob { portamento, transpose, coarse1, fine1, lfo1, env1, width1, pwm1, coarse2, fine2, lfo2, env2, width2, pwm2,
                range1, lfoSrc1, envSrc1, pwmSrc1, lfoSrc2, envSrc2, pwmSrc2, rate, cutoff, kybd, lfoVcf, envVcf,
                kybdSrc, lfoSrcVcf, envSrcVcf, gain, envVca, envSrcVca, attackAr, releaseAr, attack, decay, sustain,
                release, adsrTrigger, arTrigger, repeat, count };
    static constexpr int kSecond = coarse2 - coarse1;

    /// The volts at an oscillator's exponential converter. `modulation` stands at the LFO slider, `envelope` at the other.
    double converter(int vco, double key, double modulation, double envelope, const double* knob, bool square = false) const noexcept {
        const double* own = knob + vco * kSecond;
        odyssey::Node node;
        node.add(15. * own[coarse1], 221e3 + odyssey::kPot * own[coarse1] * (1. - own[coarse1]));
        node.add(15. * (2. * own[fine1] - 1.), 3.3e6 + odyssey::kPot * own[fine1] * (1. - own[fine1]));
        node.add(-15., 150e3), node.add(-13.35, 475e3), node.add(0., 1.87e3), node.add(0., 99.8e3);
        node.add(key, 49.9e3 + 42.3e3); // the two halves of the key's resistor and the trimmer beside the first
        node.slide(modulation, odyssey::audio(own[lfo1]), 100e3, square ? 390e3 : 800.);
        node.slide(envelope, odyssey::audio(own[env1]), 100e3);
        return node.volts();
    }

    void advance(const double* knob) noexcept {
        const auto on = [&](Knob k) { return knob[k] > .5; };
        const auto ohms = [&](Knob k) { return 1e6 * odyssey::audio(knob[k]); };

        // C8 behind PORTAMENTO, then the transpose switch
        cv_ += (pitch_ - cv_) * glide_(knob[portamento], [&](double k) { return -std::expm1(-dt_ / ((1e6 * odyssey::audio(k) + 60.) * .47e-6)); });
        const double key = 3. - cv_ + 2. * (1. - 2. * knob[transpose]);

        // LFO: a new key holds the triangle at its top for 7.5 ms, the square high
        if (struck_)
            held_ = .0075;
        const bool was = square_;
        if (held_ > 0.) {
            held_ -= dt_, triangle_ = 4.93, square_ = true;
        } else {
            triangle_ += (square_ ? -1. : 1.) * ramp_(knob[rate], [&](double k) {
                const double low = 470. + odyssey::kPot * odyssey::audio(k), high = odyssey::kPot + 470. - low;
                return 13.37 * low / (low + high) / ((390e3 + odyssey::parallel(low, high)) * .1e-6) * dt_;
            });
            if (const double past = std::abs(triangle_) - kTop; past > 0. && (triangle_ > 0.) != square_)
                square_ = !square_, triangle_ = (triangle_ > 0. ? 1. : -1.) * (kTop - past);
        }
        for (int k = 0; k < 2; ++k) { // CR3 and CR4 round the triangle behind 3.9K over 1K
            const double e = std::exp(std::abs(sine_) / kDiodeSlope), g = 1. / 3.9e3 + 1e-3;
            const double f = sine_ * g + std::copysign(kDiodeIs * (e - 1.), sine_) - triangle_ / 3.9e3;
            sine_ -= std::clamp(f / (g + kDiodeIs * e / kDiodeSlope), -.1, .1);
        }
        const bool repeats = square_ && (gate_ || on(repeat));

        // ADSR: C8 between three diodes
        const bool gated = on(adsrTrigger) ? repeats : gate_;
        if (gated && (struck_ || (on(adsrTrigger) && square_ && !was)))
            attacking_ = true;
        attacking_ &= gated;
        if (attacking_) {
            c8_ += attack_.current(13.87 - c8_, 740. + ohms(attack)) * dt_ / 3.3e-6;
            if (c8_ >= kPeak)
                c8_ = kPeak, attacking_ = false;
        } else if (gated) {
            const double s = knob[sustain], floor = 15. * s * 100. / (147. + 100. * s * (1. - s)) + .6;
            c8_ = std::max(c8_ - decay_.current(c8_ - floor, 1e3 + ohms(decay)) * dt_ / 3.3e-6, 0.);
        } else {
            c8_ = std::max(c8_ - release_.current(c8_, 1e3 + ohms(release)) * dt_ / 3.3e-6, 0.);
        }
        // AR: C7 follows the gate
        if (on(arTrigger) ? repeats : gate_)
            c7_ += attackAr_.current(std::max(11.1 - c7_, 0.), 680. + ohms(attackAr)) * dt_ / 3.3e-6;
        else
            c7_ = std::max(c7_ - releaseAr_.current(c7_, 680. + ohms(releaseAr)) * dt_ / 3.3e-6, 0.);
        // both outputs stand behind 1K, before the tracks switched to them
        const double depth = odyssey::audio(knob[envVca]), amplifier = 1. / (odyssey::kPot * (1. - depth) + odyssey::parallel(odyssey::kPot * depth, 47e3));
        const double onAdsr = (1. + on(envSrc1) + on(envSrc2) + !on(envSrcVcf)) / odyssey::kPot + on(envSrcVca) * amplifier;
        const double onAr = on(envSrcVcf) / odyssey::kPot + !on(envSrcVca) * amplifier;
        const double adsr = (.994 * c8_ - .826) / (1. + 1e3 * onAdsr), ar = (.995 * c7_ - .51) / (1. + 1e3 * onAr);

        const double open = std::max(adsr - .5, 0.); // CR6 and CR7
        const double sine = sine_, square = square_ ? 12.78 : 0.;
        // a volt on the other input lifts VCO 2 alone, so its low range is VCO 1's
        const double key1 = on(range1) ? kLowRange : key;
        const std::array volts{converter(0, key1, on(lfoSrc1) ? square : sine, on(envSrc1) ? open : 0., knob, on(lfoSrc1)),
                               converter(1, key, on(lfoSrc2) ? 0. : sine, on(envSrc2) ? open : 0., knob)};
        for (size_t v = 0; v < 2; ++v) {
            const double* own = knob + v * kSecond;
            to_[v] = std::min(261.626 * std::exp2((volts[v] - middle_) * octave_), .45 * rate_);
            // the comparator has to fall back after a reset, which keeps the last twentieth
            const double track = odyssey::kPot * own[width1] * (1. - own[width1]), share = odyssey::audio(own[pwm1]);
            const double source = on(v ? pwmSrc2 : pwmSrc1) ? -.39 * adsr : sine;
            const double amps = 15. * own[width1] / (390e3 + track) - source * share / (56e3 + odyssey::kPot * share * (1. - share));
            to_[2 + v] = std::clamp(.5 + amps * 12.8e3, 0., .95);
        }

        // The filter's summing amplifier, then its converter
        const auto into = [](double volts, double share, double ohms) { return volts * share / (ohms + odyssey::kPot * share * (1. - share)); };
        const double sum = 106.45e3 * (into(on(kybdSrc) ? 0. : key, knob[kybd], 100e3) + into(on(lfoSrcVcf) ? sine : 0., knob[lfoVcf], 33.8e3)
                                       + into(on(envSrcVcf) ? ar : adsr, knob[envVcf], 100e3));
        odyssey::Node pin;
        pin.add(15., 196e3), pin.add(0., 1.87e3), pin.add(-std::clamp(sum, -13.3, 13.3), 100e3), pin.add(-14.9, 475e3);
        pin.slide(-15., knob[cutoff], 150e3);
        const double hz = std::exp2(table(lawVolts_, law_, pin.volts()));
        to_[4] = std::tan(std::numbers::pi * std::min(hz, .45 * rate_) / rate_);

        // Q1's emitter takes VCA GAIN and the envelope at a diode drop
        const double g = 1. / (68e3 + odyssey::kPot * knob[gain] * (1. - knob[gain])), e = 1. / (47e3 + odyssey::kPot * depth * (1. - depth));
        to_[5] = base_.current((15. * knob[gain] * g + (on(envSrcVca) ? adsr : ar) * depth * e) / (g + e), 1. / (g + e));
    }

    static constexpr double kLowRange = -6.5;
    std::vector<double> lawVolts_, law_;
    double rate_ = 48000., dt_ = 0., octave_ = 1., middle_ = 0.;
    double pitch_ = 3., cv_ = 0., triangle_ = 0., sine_ = 0., held_ = 0., c8_ = 0., c7_ = 0.;
    bool square_ = false, gate_ = false, struck_ = false, pulse_ = false, attacking_ = false;
    tb303::Junction attack_, decay_, release_, attackAr_, releaseAr_, base_;
    Held glide_, ramp_;
    std::array<double, 6> now_{}, to_{}, slope_{};
    int wait_ = 0;
};

class OdysseyVco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"hz1", "hz2", "width1", "width2", "white", "pink"}; }
    std::vector<std::string> knobs() const override { return {"sync", "source", "wave1", "wave2", "level", "level1", "level2", "pink"}; }
    std::vector<std::string> outputs() const override { return {"mix"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        if (!blep_.load(block["tables"]["blep"]))
            return false;
        rate_ = sampleRate, delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveform waits in the ring
        ring_.resize(static_cast<size_t>(blep_.taps));
        block_ = -std::expm1(-1. / (227e3 * .44e-6 * sampleRate)); // C1 and C13 into the filter's 3.3K
        return delay_ == blep_.delay && delay_ < blep_.taps;
    }

    void setKnobs(const double* knob) noexcept override {
        sync_ = knob[0] > .5, ringing_ = knob[1] > .5, noise_ = knob[7] > .5 ? 5 : 4;
        odyssey::Node node;
        node.add(0., odyssey::kPin);
        for (size_t k = 0; k < 3; ++k)
            node.slide(0., odyssey::audio(knob[4 + k]), 680e3);
        for (size_t k = 0; k < 3; ++k) {
            const double share = odyssey::audio(knob[4 + k]);
            const bool pulse = k > 0 && knob[1 + k] > .5;
            const double gain = share / (680e3 + odyssey::kPot * share * (1. - share)) / node.siemens;
            if (k == 0)
                level_ = gain;
            else
                saw_[k - 1] = pulse ? 0. : kSaw * gain, pulse_[k - 1] = pulse ? kPulse * gain : 0.;
        }
    }

    void reset(const double*, const double*, double* out) noexcept override {
        phase_ = {0., .37}, high_ = {}, pos_ = 0, rest_ = 0., started_ = false;
        std::ranges::fill(ring_, 0.);
        out[0] = 0.;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        const std::array inc{in[0] / rate_, in[1] / rate_}, rise{1. - in[2], 1. - in[3]};
        for (size_t k = 0; k < 2; ++k)
            if (const bool high = phase_[k] >= rise[k]; high != high_[k])
                edge(k, high, phase_[k], 1e-9);
        // Every edge of the sample in time order: a reset of VCO 1 may reset VCO 2, and the ring modulator reads both pulses
        for (double at = 0.;;) {
            double next = 1.;
            size_t which = 2;
            for (size_t k = 0; k < 2; ++k)
                if (const double t = at + ((high_[k] || rise[k] >= 1. ? 1. : rise[k]) - phase_[k]) / inc[k]; t < next)
                    next = t, which = k;
            next = std::max(next, at);
            for (size_t k = 0; k < 2; ++k)
                phase_[k] += (next - at) * inc[k];
            if (which == 2)
                break;
            at = std::max(next, 1e-9);
            if (!high_[which] && rise[which] < 1.) {
                edge(which, true, phase_[which] = rise[which], at);
                continue;
            }
            restart(which, rise[which], at);
            if (sync_ && which == 0)
                restart(1, rise[1], at);
        }
        double sum = ringing_ ? kRing * (high_[0] == high_[1]) * level_ : in[noise_] * level_;
        for (size_t k = 0; k < 2; ++k)
            sum += saw_[k] * phase_[k] + pulse_[k] * high_[k];
        if (!std::exchange(started_, true))
            rest_ = sum;
        ring_[static_cast<size_t>((pos_ + delay_) % blep_.taps)] += sum;
        const double mix = std::exchange(ring_[static_cast<size_t>(pos_)], 0.);
        pos_ = (pos_ + 1) % blep_.taps;
        rest_ += (mix - rest_) * block_;
        out[0] = mix - rest_;
    }

private:
    static constexpr double kSaw = 4.51, kPulse = 4.28, kRing = 5.09; // peak to peak at the mixer's switches

    void edge(size_t k, bool high, double fallen, double at) noexcept {
        const bool same = high_[0] == high_[1];
        double jump = pulse_[k] * (high - high_[k]) - saw_[k] * (fallen - phase_[k]);
        high_[k] = high;
        if (ringing_)
            jump += kRing * level_ * ((high_[0] == high_[1]) - same);
        if (jump != 0.)
            blep_.add(ring_.data(), pos_, at, jump, 0.);
    }
    void restart(size_t k, double rise, double at) noexcept {
        const double fallen = std::exchange(phase_[k], 0.);
        edge(k, rise <= 0., fallen, at);
    }

    Blep blep_;
    std::vector<double> ring_;
    std::array<double, 2> phase_{}, saw_{}, pulse_{};
    std::array<bool, 2> high_{};
    double rate_ = 48000., level_ = 0., rest_ = 0., block_ = 0.;
    bool sync_ = false, ringing_ = false, started_ = false;
    int delay_ = 0, pos_ = 0, noise_ = 4;
};

/// The 4075: a transistor pair that limits the input less the resonance, then four integrators, each behind a pair of its own.
class Odyssey4075 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "open"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value&, double) override { return true; }
    void setKnobs(const double* knob) noexcept override {
        const double p = knob[0];
        back_ = p * odyssey::kPin / (22e3 + odyssey::kPin + odyssey::kPot * p * (1. - p));
    }
    void reset(const double*, const double*, double* out) noexcept override { state_ = argument_ = {}, drive_ = out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        // Each pair is a gain at the last sample's argument, so the loop solves in one pass; the stages' divisions run abreast
        std::array<double, 4> g, held, gain;
        for (size_t i = 0; i < 4; ++i) {
            const double x = argument_[i] * argument_[i];
            const double top = 34459425. + x * (4729725. + x * (135135. + x * (990. + x))), bottom = 34459425. + x * (16216200. + x * (945945. + x * (13860. + x * 45.)));
            const double share = 1. / (bottom + in[1] * top);
            gain[i] = in[1] * top * share, held[i] = state_[i] * bottom * share;
        }
        const double limited = kGain * filters::gain(drive_), all = gain[0] * gain[1] * gain[2] * gain[3];
        const double rest = ((held[0] * gain[1] + held[1]) * gain[2] + held[2]) * gain[3] + held[3];
        const double y4 = (all * limited * in[0] + rest) / (1. + all * limited * back_);
        double last = limited * (in[0] - back_ * y4);
        for (size_t i = 0; i < 4; ++i) {
            const double y = gain[i] * last + held[i];
            argument_[i] = std::clamp((last - y) / kSwing, -6., 6.), state_[i] = 2. * y - state_[i], last = y;
        }
        drive_ = (in[0] - back_ * y4) / (2. * odyssey::kVt);
        out[0] = y4;
    }

private:
    static constexpr double kGain = 58.4, kSwing = 2.9; // of the input pair into R1's 12.1K, and a stage's pair behind 220 over 12.1K
    std::array<double, 4> state_{}, argument_{};
    double back_ = 0., drive_ = 0.;
};

class OdysseyVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "amps"}; }
    std::vector<std::string> knobs() const override { return {"hpf"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value&, double sampleRate) override { return rate_ = sampleRate, true; }
    void setKnobs(const double* knob) noexcept override {
        const double ohms = odyssey::parallel(1.8e3 + 1e6 * odyssey::audio(1. - knob[0]), 1.033e6), g = std::tan(.5 / (ohms * .02e-6 * rate_));
        low_ = g / (1. + g);
    }
    void reset(const double* in, const double*, double* out) noexcept override { held_ = in[0], gain_ = 1., out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double v = (in[0] - held_) * low_, low = v + held_;
        held_ = low + v;
        // the amplifier's input current, 1/kBeta of its tail, drops over the two 33K at its inputs
        const double x = (in[0] - low) * 33. / 1033. / (2. * odyssey::kVt) / (1. + in[1] * (66e3 / kBeta / (2. * odyssey::kVt)) * gain_);
        gain_ = filters::gain(x);
        out[0] = in[1] * kLoad * x * gain_;
    }

private:
    static constexpr double kLoad = 4.7e3 + .71 * 25e3; // R18 and the gain trimmer
    static constexpr double kBeta = 251.; // RCA's 26K typical input resistance at 0.5 mA
    double rate_ = 48000., low_ = 0., held_ = 0., gain_ = 1.;
};

} // namespace livewdf::voicelite
