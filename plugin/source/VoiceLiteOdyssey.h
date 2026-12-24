#pragma once

// The ARP Odyssey's own modules. Their constants are the sheet's part values.
// `odyssey-mod`: the CV memory with portamento, transpose and the pitch pads, the LFO the keys restart, both envelopes and every knob,
// summed at the converters into the oscillators' pitches and widths, the filter's opening and the VCA's control current.
// `odyssey-vco`: both sawtooths with sync, the pulses and the ring modulator sliced from them, the mixer, and the sample and hold
// with its own mixer, which also modulates VCO 2 and the filter at audio rate.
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
    std::vector<std::string> inputs() const override { return {"pitch", "gate", "trigger", "second", "bend", "wheel", "held"}; }
    std::vector<std::string> knobs() const override {
        return {"portamento", "transpose", "coarse1", "fine1", "lfo1", "env1", "width1", "pwm1", "coarse2", "fine2", "lfo2", "env2", "width2", "pwm2",
                "range1", "lfo_src1", "env_src1", "pwm_src1", "lfo_src2", "env_src2", "pwm_src2", "rate", "cutoff", "kybd", "lfo_vcf", "env_vcf",
                "kybd_src", "lfo_src_vcf", "env_src_vcf", "gain", "env_vca", "env_src_vca", "attack_ar", "release_ar", "attack", "decay", "sustain",
                "release", "adsr_trigger", "ar_trigger", "repeat", "lag", "sh_trigger"};
    }
    std::vector<std::string> outputs() const override { return {"hz1", "hz2", "width1", "width2", "open", "amps", "strike", "fm2", "fm_vcf"}; }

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

    /// Every tick's sums as weights: the volts at each converter per volt of what is patched to it.
    void setKnobs(const double* knob) noexcept override {
        if (std::equal(knob, knob + count, turned_.begin()))
            return;
        std::copy_n(knob, count, turned_.begin());
        const auto on = [&](Knob k) { return knob[k] > .5; };
        const auto ohms = [&](Knob k) { return 1e6 * odyssey::audio(knob[k]); };
        const auto into = [](double share, double ohms, double source = 0.) {
            const double all = odyssey::kPot + source;
            return share * odyssey::kPot / all / (ohms + share * odyssey::kPot * (all - share * odyssey::kPot) / all);
        };
        lagRate_ = -std::expm1(-dt_ / ((10e3 + ohms(lag)) * .047e-6));
        glideRate_ = -std::expm1(-dt_ / ((ohms(portamento) + 60.) * .47e-6)), up_ = 3. + 2. * (1. - 2. * knob[transpose]);
        const double low = 470. + odyssey::kPot * odyssey::audio(knob[rate]), high = odyssey::kPot + 470. - low;
        ramp_ = 13.37 * low / (low + high) / ((390e3 + odyssey::parallel(low, high)) * .1e-6) * dt_;
        attackOhms_ = 740. + ohms(attack), decayOhms_ = 1e3 + ohms(decay), releaseOhms_ = 1e3 + ohms(release);
        attackArOhms_ = 680. + ohms(attackAr), releaseArOhms_ = 680. + ohms(releaseAr);
        const double s = knob[sustain], depth = odyssey::audio(knob[envVca]);
        floor_ = 15. * s * 100. / (147. + 100. * s * (1. - s)) + .6;
        // both envelopes stand behind 1K, before the tracks switched to them
        const double amplifier = 1. / (odyssey::kPot * (1. - depth) + odyssey::parallel(odyssey::kPot * depth, 47e3));
        const double onAdsr = (1. + on(envSrc1) + on(envSrc2) + !on(envSrcVcf)) / odyssey::kPot + on(envSrcVca) * amplifier;
        const double onAr = on(envSrcVcf) / odyssey::kPot + !on(envSrcVca) * amplifier;
        adsrShare_ = 1. / (1. + 1e3 * onAdsr), arShare_ = 1. / (1. + 1e3 * onAr);
        for (int v = 0; v < 2; ++v) {
            const double* own = knob + v * kSecond;
            const bool square = v == 0 && on(lfoSrc1);
            const double none = converter(v, 0., 0., 0., knob, square);
            pitchOf_[static_cast<size_t>(v)] = {none, converter(v, 1., 0., 0., knob, square) - none, converter(v, 0., 1., 0., knob, square) - none,
                                                converter(v, 0., 0., 1., knob, square) - none};
            const double track = odyssey::kPot * own[width1] * (1. - own[width1]);
            widthOf_[static_cast<size_t>(v)] = {.5 + 15. * own[width1] / (390e3 + track) * 12.8e3, -12.8e3 * into(odyssey::audio(own[pwm1]), 56e3)};
        }
        const auto pin = [&](double sum) {
            odyssey::Node node;
            node.add(15., 196e3), node.add(0., 1.87e3), node.add(sum, 100e3), node.add(-14.9, 475e3);
            node.slide(-15., knob[cutoff], 150e3);
            return node.volts();
        };
        cutoffOf_ = {pin(0.), pin(0.) - pin(1.), 106.45e3 * into(knob[kybd], 100e3), 106.45e3 * (on(lfoSrcVcf) ? into(knob[lfoVcf], 33.8e3) : into(knob[lfoVcf], 33e3, 13e3)), 106.45e3 * into(knob[envVcf], 100e3)};
        const double g = 1. / (68e3 + odyssey::kPot * knob[gain] * (1. - knob[gain])), e = 1. / (47e3 + odyssey::kPot * depth * (1. - depth));
        ampsOf_ = {15. * knob[gain] * g / (g + e), depth * e / (g + e), 1. / (g + e)};
    }

    /// VCA GAIN off its stop, or an envelope the LFO strikes.
    bool drones() const noexcept override { return turned_[gain] > 0. || (turned_[repeat] > .5 && (turned_[adsrTrigger] > .5 || turned_[arTrigger] > .5)); }
    /// Its outputs are the oscillators' mean pitches over the time passed, then where the panel stands now.
    bool skip(long long samples, const double*, double* out) noexcept override {
        const long long ticks = (samples - wait_ + kEvery - 1) / kEvery;
        const double n = static_cast<double>(ticks), span = static_cast<double>(samples) / kEvery;
        // Under the LFO's FM the phase is what the pitch adds up to, so whole cycles of it count once
        double at = place() - ramp_ * wait_ / kEvery;
        cv_ = pitch_ + (cv_ - pitch_) * std::pow(1. - glideRate_, n), held_ = 0.;
        const auto cycles = [&](double length) {
            constexpr int kPoints = 128;
            std::array<double, 2> sum{};
            for (int i = 0; i < kPoints; ++i) {
                stand(at + ramp_ * length * (i + .5) / kPoints);
                round();
                for (size_t v = 0; v < 2; ++v)
                    sum[v] += hertz(v, 0.) * length / kPoints;
            }
            return sum;
        };
        const double from = place(), turn = 4. * kTop / ramp_, whole = std::floor(span / turn);
        const auto once = cycles(turn), part = cycles(span - whole * turn);
        const std::array mean{(once[0] * whole + part[0]) / std::max(span, 1e-9), (once[1] * whole + part[1]) / std::max(span, 1e-9)};
        // The envelopes' tails, which fall ever slower
        const auto fall = [&](double& volts, tb303::Junction& diode, double ohms) {
            for (double left = n, step = 1.; left > 0.; left -= step, step *= 1.1) {
                const double by = std::min(step, left) * dt_ / 3.3e-6, half = volts - .5 * by * diode.current(volts, ohms);
                volts = std::max(volts - by * diode.current(half, ohms), 0.);
            }
        };
        fall(c8_, release_, releaseOhms_), fall(c7_, releaseAr_, releaseArOhms_);
        wait_ += static_cast<int>(ticks * kEvery - samples);
        for (const double back : {1., 0.}) { // it slides from the last tick's volts to this one's
            stand(from + (n - back) * ramp_);
            if (back == 0. && turned_[shTrigger] <= .5 && n * ramp_ > 4. * kTop)
                out[6] = 1.; // the last of the samples taken meanwhile
            for (int k = 0; k < 4; ++k)
                round();
            now_ = to_;
            aim();
        }
        for (size_t i = 0; i < now_.size(); ++i)
            slope_[i] = (to_[i] - now_[i]) / kEvery, now_[i] += slope_[i] * (kEvery - wait_), out[i] = now_[i];
        out[0] = mean[0], out[1] = mean[1];
        return true;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        cv_ = pitch_ = in[0], c8_ = c7_ = triangle_ = sine_ = held_ = 0., square_ = gate_ = struck_ = attacking_ = false, wait_ = 0;
        attack_ = decay_ = release_ = attackAr_ = releaseAr_ = {kDiodeIs, kDiodeSlope, 0.}, base_ = {1.41e-15, odyssey::kVt, 0.};
        advance(knob);
        now_ = to_, slope_ = {};
        std::ranges::copy(now_, out);
        out[6] = 0., out[7] = fm_[0], out[8] = fm_[1];
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        out[6] = 0.;
        gate_ |= in[1] > 6., struck_ |= in[2] > 6. && !pulse_, pulse_ = in[2] > 6.;
        if (wait_ == 0) {
            pitch_ = in[0], second_ = in[3], wheel_ = in[5], sampled_ = in[6], now_ = to_;
            if (std::exchange(pad_, in[4]) != in[4]) // the outer pads through two diodes either way into 10K and 150K
                for (int k = 0; k < 5; ++k)
                    bend_ = std::copysign(pads_.current(std::abs(in[4]), kPads) * kPads / 15., -in[4]);
            advance(knob);
            out[6] = strikes_, out[7] = fm_[0], out[8] = fm_[1];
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
                release, adsrTrigger, arTrigger, repeat, lag, shTrigger, count };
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
        cv_ += (pitch_ - cv_) * glideRate_; // C8 behind PORTAMENTO, then the transpose switch

        // LFO: a new key holds the triangle at its top for 7.5 ms, the square high
        if (struck_)
            held_ = .0075;
        const bool was = square_;
        if (held_ > 0.) {
            held_ -= dt_, triangle_ = 4.93, square_ = true;
        } else {
            triangle_ += square_ ? -ramp_ : ramp_;
            if (const double past = std::abs(triangle_) - kTop; past > 0. && (triangle_ > 0.) != square_)
                square_ = !square_, triangle_ = (triangle_ > 0. ? 1. : -1.) * (kTop - past);
        }
        round();
        strikes_ = on(shTrigger) ? struck_ : square_ && !was;
        lag_ += (sampled_ - lag_) * lagRate_;
        const bool repeats = square_ && (gate_ || on(repeat));

        // ADSR: C8 between three diodes
        const bool gated = on(adsrTrigger) ? repeats : gate_;
        if (gated && (struck_ || (on(adsrTrigger) && square_ && !was)))
            attacking_ = true;
        attacking_ &= gated;
        if (attacking_) {
            c8_ += attack_.current(13.87 - c8_, attackOhms_) * dt_ / 3.3e-6;
            if (c8_ >= kPeak)
                c8_ = kPeak, attacking_ = false;
        } else if (gated) {
            c8_ = std::max(c8_ - decay_.current(c8_ - floor_, decayOhms_) * dt_ / 3.3e-6, 0.);
        } else {
            c8_ = std::max(c8_ - release_.current(c8_, releaseOhms_) * dt_ / 3.3e-6, 0.);
        }
        // AR: C7 follows the gate
        if (on(arTrigger) ? repeats : gate_)
            c7_ += attackAr_.current(std::max(11.1 - c7_, 0.), attackArOhms_) * dt_ / 3.3e-6;
        else
            c7_ = std::max(c7_ - releaseAr_.current(c7_, releaseArOhms_) * dt_ / 3.3e-6, 0.);
        aim();
    }

    /// Where the LFO is on its way down and up again, and that place taken.
    double place() const noexcept { return square_ ? kTop - triangle_ : 3. * kTop + triangle_; }
    void stand(double place) noexcept {
        place -= 4. * kTop * std::floor(place / (4. * kTop));
        square_ = place < 2. * kTop, triangle_ = square_ ? kTop - place : place - 3. * kTop;
    }
    /// CR3 and CR4 round the triangle behind 3.9K over 1K.
    void round() noexcept {
        for (int k = 0; k < 2; ++k) {
            const double e = std::exp(std::abs(sine_) / kDiodeSlope), g = 1. / 3.9e3 + 1e-3;
            const double f = sine_ * g + std::copysign(kDiodeIs * (e - 1.), sine_) - triangle_ / 3.9e3;
            sine_ -= std::clamp(f / (g + kDiodeIs * e / kDiodeSlope), -.1, .1);
        }
    }
    double key() const noexcept { return up_ - cv_ + bend_ - .1 * wheel_ * triangle_; } // the middle pad passes the LFO's triangle
    double hertz(size_t v, double open) const noexcept {
        const auto on = [&](Knob k) { return turned_[k] > .5; };
        const double lfo = v == 0 && on(lfoSrc1) ? (square_ ? 12.78 : 0.) : v == 1 && on(lfoSrc2) ? 0. : sine_;
        const auto& [none, perKey, perLfo, perOpen] = pitchOf_[v];
        const double volts = none + perKey * (v == 1 ? key() + second_ : on(range1) ? kLowRange : key()) + perLfo * lfo + perOpen * (on(v ? envSrc2 : envSrc1) ? open : lag_ * kBehind1K);
        return std::min(261.626 * std::exp2((volts - middle_) * octave_), .45 * rate_);
    }

    void aim() noexcept {
        const auto on = [&](Knob k) { return turned_[k] > .5; };
        const double adsr = (.994 * c8_ - .826) * adsrShare_, ar = (.995 * c7_ - .51) * arShare_;

        const double open = std::max(adsr - .5, 0.); // CR6 and CR7
        for (size_t v = 0; v < 2; ++v) {
            to_[v] = hertz(v, open);
            // the comparator has to fall back after a reset, which keeps the last twentieth
            to_[2 + v] = std::clamp(widthOf_[v][0] + widthOf_[v][1] * (on(v ? pwmSrc2 : pwmSrc1) ? -.39 * adsr : sine_), 0., .95);
        }

        // The filter's summing amplifier, then its converter
        const auto& [shut, perVolt, ofKey, ofLfo, ofEnv] = cutoffOf_;
        const double sum = ofKey * (on(kybdSrc) ? 0. : key()) + ofLfo * (on(lfoSrcVcf) ? sine_ : lag_) + ofEnv * (on(envSrcVcf) ? ar : adsr);
        const double pin = shut + perVolt * std::clamp(sum, -13.3, 13.3), octaves = table(lawVolts_, law_, pin);
        // the S/H mixer's sound itself: octaves a volt at VCO 2 and, along the converter's slope here, at the filter
        fm_ = {on(lfoSrc2) ? pitchOf_[1][2] * octave_ : 0., on(kybdSrc) ? (table(lawVolts_, law_, pin + .01) - octaves) * 100. * perVolt * ofKey : 0.};
        const double hz = std::exp2(octaves);
        to_[4] = std::tan(std::numbers::pi * std::min(hz, .45 * rate_) / rate_);
        // Q1's emitter takes VCA GAIN and the envelope at a diode drop
        to_[5] = base_.current(ampsOf_[0] + ampsOf_[1] * (on(envSrcVca) ? adsr : ar), ampsOf_[2]);
    }

    static constexpr double kLowRange = -6.5, kBehind1K = 100. / 101., kPads = 9.375e3;
    std::vector<double> lawVolts_, law_;
    double rate_ = 48000., dt_ = 0., octave_ = 1., middle_ = 0.;
    double pitch_ = 3., cv_ = 0., triangle_ = 0., sine_ = 0., held_ = 0., c8_ = 0., c7_ = 0.;
    double second_ = 0., wheel_ = 0., pad_ = 0., bend_ = 0., sampled_ = 0., lag_ = 0., lagRate_ = 0.;
    std::array<double, 2> fm_{};
    bool square_ = false, gate_ = false, struck_ = false, pulse_ = false, attacking_ = false, strikes_ = false;
    tb303::Junction attack_, decay_, release_, attackAr_, releaseAr_, base_, pads_{kDiodeIs, 2. * kDiodeSlope, 0.};
    double glideRate_ = 0., up_ = 0., ramp_ = 0., attackOhms_ = 0., decayOhms_ = 0., releaseOhms_ = 0., attackArOhms_ = 0., releaseArOhms_ = 0.;
    double floor_ = 0., adsrShare_ = 0., arShare_ = 0.;
    std::array<std::array<double, 4>, 2> pitchOf_{};
    std::array<std::array<double, 2>, 2> widthOf_{};
    std::array<double, 5> cutoffOf_{};
    std::array<double, 3> ampsOf_{};
    std::array<double, count> turned_{-1.};
    std::array<double, 6> now_{}, to_{}, slope_{};
    int wait_ = 0;
};

class OdysseyVco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"hz1", "hz2", "width1", "width2", "white", "pink", "strike", "fm2", "fm_vcf", "open"}; }
    std::vector<std::string> knobs() const override { return {"sync", "source", "wave1", "wave2", "level", "level1", "level2", "pink", "sh_wave", "sh_source", "sh1", "sh2"}; }
    std::vector<std::string> outputs() const override { return {"mix", "held", "open"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        if (!blep_.load(block["tables"]["blep"]))
            return false;
        dt_ = 1. / sampleRate, track_ = -std::expm1(-dt_ / 60e-6), fall_ = std::exp(-dt_ / 1e-3), delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveform waits in the ring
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
        // The sample and hold's mixer: both sliders into 10K, then a gain of 5.7. Its slider loads VCO 1's output or VCO 2's pulse
        const bool square1 = knob[8] > .5, square2 = knob[9] > .5;
        saw_[0] *= square1 ? 1. : kLoaded, pulse_[0] *= square1 ? kLoaded : 1., pulse_[1] *= square2 ? kLoaded : 1.;
        const auto amps = [](double share) { return 1. / (odyssey::kPot + odyssey::kPot * share * (1. - share)); };
        const double all = (amps(knob[10]) + amps(knob[11]) + 1e-4) / 5.7, one = knob[10] * amps(knob[10]) / all, two = knob[11] * amps(knob[11]) / all;
        shSaw_ = square1 ? 0. : 4.9 * kLoaded * one, shPulse_ = {square1 ? kPulse * kLoaded * one : 0., square2 ? kPulse * kLoaded * two : 0.};
        shNoise_ = square2 ? 0. : two, shRest_ = (square1 ? .35 : .55) * one + (square2 ? .35 * two : 0.);
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        phase_ = {0., .37}, high_ = {}, pos_ = 0, rest_ = 0., started_ = false;
        std::ranges::fill(ring_, 0.);
        out[0] = out[1] = held_ = strike_ = 0., out[2] = in[9];
    }

    double offCycle(long long samples) const noexcept override {
        double off = 0.;
        for (size_t k = 0; k < 2; ++k)
            if (saw_[k] != 0. || pulse_[k] != 0. || ringing_) {
                const double cycles = phase_[k] - stood_[k] + static_cast<double>(samples) * inc_[k];
                off = std::max(off, std::abs(cycles - std::round(cycles)));
            }
        return off;
    }
    bool skip(long long samples, const double* in, double*) noexcept override {
        stood_ = phase_;
        const double cycles = static_cast<double>(samples) * in[0] * dt_, first = phase_[0] + cycles;
        phase_[0] = first - std::floor(first);
        phase_[1] = sync_ && first >= 1. ? phase_[0] * in[1] / in[0] : phase_[1] + static_cast<double>(samples) * in[1] * dt_;
        phase_[1] -= std::floor(phase_[1]);
        for (size_t k = 0; k < 2; ++k)
            high_[k] = phase_[k] >= rise_[k];
        strike_ = in[6] * kStrike;
        return true;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        inc_ = {in[0] * dt_, in[1] * dt_}, out[2] = in[9];
        if (in[6] > 0.)
            strike_ = kStrike;
        if (strike_ > 0. || in[7] != 0. || in[8] != 0.) {
            const double heard = shRest_ + shSaw_ * phase_[0] + shPulse_[0] * high_[0] + shPulse_[1] * high_[1] + shNoise_ * in[5];
            if (in[7] != 0.)
                inc_[1] = std::min(inc_[1] * std::exp2(in[7] * heard), .45);
            if (in[8] != 0.)
                out[2] = std::min(in[9] * std::exp2(in[8] * heard), 6.3);
            // Q1 conducts until its gate, falling to -15 V in 1 ms, is 2.1 V below the sound
            if (strike_ > 0. && (strike_ *= fall_) - 15. > heard - 2.1)
                held_ += (heard - held_) * track_;
            else
                strike_ = 0.;
        }
        out[1] = held_;
        const auto& inc = inc_;
        const auto& rise = rise_ = {1. - in[2], 1. - in[3]};
        for (size_t k = 0; k < 2; ++k)
            if (const bool high = phase_[k] >= rise[k]; high != high_[k])
                edge(k, high, phase_[k], 1e-9);
        // Every edge of the sample in time order: a reset of VCO 1 may reset VCO 2, and the ring modulator reads both pulses
        const auto still = [&](size_t k) { return phase_[k] + inc[k] <= (high_[k] ? 1. : std::min(rise[k], 1.)); };
        const bool plain = still(0) && still(1);
        for (size_t k = 0; k < 2 && plain; ++k)
            phase_[k] += inc[k];
        for (double at = 0.; !plain;) {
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
    static constexpr double kLoaded = .969, kStrike = 27.1; // 3.3K into another slider; the square's rise through C3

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
    std::array<double, 2> phase_{}, saw_{}, pulse_{}, inc_{}, rise_{1., 1.}, stood_{};
    std::array<bool, 2> high_{};
    double shSaw_ = 0., shNoise_ = 0., shRest_ = 0., held_ = 0., strike_ = 0., track_ = 0., fall_ = 0.;
    std::array<double, 2> shPulse_{};
    double dt_ = 0., level_ = 0., rest_ = 0., block_ = 0.;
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
        std::array<double, 4> top, all, held, gain;
        for (size_t i = 0; i < 4; ++i) {
            const double x = argument_[i] * argument_[i];
            const double bottom = 34459425. + x * (16216200. + x * (945945. + x * (13860. + x * 45.)));
            top[i] = in[1] * (34459425. + x * (4729725. + x * (135135. + x * (990. + x)))), all[i] = bottom + top[i], held[i] = state_[i] * bottom;
        }
        const double first = all[0] * all[1], third = first * all[2], limited = kGain * filters::gain(drive_);
        const double through = top[0] * top[1] * top[2] * top[3] * limited;
        const double rest = ((held[0] * top[1] + held[1] * all[0]) * top[2] + held[2] * first) * top[3] + held[3] * third;
        const double y4 = (through * in[0] + rest) / (third * all[3] + through * back_);
        for (size_t i = 0; i < 4; ++i) {
            const double share = 1. / all[i];
            gain[i] = top[i] * share, held[i] *= share;
        }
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
