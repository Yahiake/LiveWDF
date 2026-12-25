#pragma once

// The Roland SH-101's own modules, each value under it a part of the drawing; volts count from the +5 V audio reference.
// `sh101-mod`: the LFO, the RC envelope with its trigger circuit, portamento, bender and noise, summed into the
// oscillator's speed and pulse width, the filter's octaves and the VCA's control current.
// `sh101-vco`: sawtooth, pulse and divider from one phase, through their sliders into the filter.
// `sh101-vca`: the BA662 behind the filter and the resonance stage, and the output.

#include "VoiceLiteDrum.h"
#include "VoiceLiteMs20.h"

#include <array>

namespace livewdf::voicelite {

namespace sh101 {
constexpr double kTop = 9.4; // the +14.4 V rail
/// Amps per volt on top of a 100K slider whose wiper drives `ohms` into a virtual ground.
inline double share(double t, double ohms) noexcept { return t / (ohms + 100e3 * t * (1. - t)); }
inline int throwOf(double position, int throws) noexcept { return static_cast<int>(std::lround(position * (throws - 1))); }
} // namespace sh101

/// Steps every kEvery samples and at every new note, and slides its outputs to each new value; with a cable in or noise as
/// the modulation, every sample.
class Sh101Mod final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "gate", "bend", "push"}; }
    std::vector<std::string> knobs() const override {
        return {"tune", "rate", "mod", "width", "cutoff", "vcf_env", "vcf_mod", "vcf_kybd", "attack", "decay", "sustain", "release", "portamento",
                "bend_vco", "bend_vcf", "lfo_mod", "noise", "waveform", "range", "width_source", "vca", "trigger", "glide", "transpose"};
    }
    std::vector<std::string> outputs() const override { return {"inc", "width", "cutoff", "gain", "noise", "cv", "gate"}; }
    std::vector<std::string> jacks() const override { return {"cv", "gate", "clock"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        rate_ = sampleRate;
        const auto& p = block["params"];
        if (!ms20::read(p, {{"C9", &c9_}, {"R15", &r15_}, {"C59", &c59_}, {"BC10", &c10_}, {"hz", &hz_}, {"noise_rms", &noiseRms_}}))
            return false;
        // R133 with R197, or behind the gate's 12K and 33K, into TR28's emitter
        envBias_.load(15.3e3, kIs, ms20::kVt), gateBias_.load(20.8e3, kIs, ms20::kVt);
        for (auto [ohms, farads, to] : {std::tuple{23.5e3, 10e-9, &hiss_[0]}, {220e3, 240e-12, &hiss_[1]}})
            *to = -std::expm1(-1. / (ohms * farads * sampleRate));
        slow_ = -std::expm1(-1. / (100e3 * 10e-6 * sampleRate));
        // both poles take power from evenly spread noise; its rms before the rectifier is noise_rms
        const double a = 1. - hiss_[0], b = 1. - hiss_[1];
        drive_ = noiseRms_ * std::sqrt(3.) / (hiss_[0] * hiss_[1]) / std::sqrt((1. + a * b) / ((1. - a * a) * (1. - b * b) * (1. - a * b)));
        return true;
    }

    void setKnobs(const double* knob) noexcept override {
        std::copy_n(knob, count, k_.begin());
        turn();
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        every_ = 0, setKnobs(knob);
        kcv_ = pitch_ = in[0], gate_ = in[1], heard_ = in[0] + sh101::throwOf(k_[transpose], 3) - 1.;
        env_ = line_ = jump_ = fade_ = phase_ = random_ = hissed_[0] = hissed_[1] = mean_ = 0.;
        open_ = latched_ = clocked_ = false, wait_ = 0;
        advance(in, 1);
        now_ = to_, slope_ = {};
        std::ranges::copy(now_, out);
        out[4] = 0., out[5] = heard_, out[6] = 0.;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        out[4] = 0.;
        if (k_[noise] > 0. || wave_ == Wave::noise)
            out[4] = hiss() * noiseGain_;
        if (--wait_ < 0 || in[0] != pitch_ || in[1] != gate_) {
            pitch_ = in[0], gate_ = in[1];
            advance(in, wave_ == Wave::noise || in[5] + in[7] + in[9] > 0. ? 1 : kEvery);
            wait_ = every_ - 1;
            for (size_t i = 0; i < to_.size(); ++i)
                slope_[i] = (to_[i] - now_[i]) / every_;
        }
        for (size_t i = 0; i < to_.size(); ++i)
            out[i] = now_[i] = wait_ == 0 ? to_[i] : now_[i] + slope_[i]; // lands on the value itself, so a held one stays put
        out[5] = heard_, out[6] = in[1] > 2.5 ? 11.9 : 0.;
    }

private:
    static constexpr int kEvery = 16;
    static constexpr double kIs = 1e-14;
    enum Knob { tune, rate, mod, width, cutoff, vcfEnv, vcfMod, vcfKybd, attack, decay, sustain, release, portamento, bendVco, bendVcf, lfoMod, noise,
                waveform, range, widthSource, vca, trigger, glide, transpose, count };
    enum class Wave { triangle, square, random, noise };

    void turn() noexcept {
        const double dt = std::max(every_, 1) / rate_;
        const auto taper = [&](Knob k) { return ms20::audio(k_[k]); };
        const auto toward = [&](double ohms, double farads) { return -std::expm1(-dt / (ohms * farads)); };
        wave_ = static_cast<Wave>(sh101::throwOf(k_[waveform], 4));
        // the comparator swings 9 V either side of the reference; R168 keeps the bottom of VR10 running
        const double t = taper(rate), low = 220. + 100e3 * t;
        lfoStep_ = 9. * low / 100.22e3 / (r15_ + ms20::parallel(100e3 * (1. - t), low)) / (20. * c9_) * dt;
        attackRate_ = toward(270. + 1e6 * taper(attack), c59_), decayRate_ = toward(150. + 1e6 * taper(decay), c59_);
        releaseRate_ = toward(267. + 1e6 * taper(release), c59_);
        glideRate_ = sh101::throwOf(k_[glide], 3) == 1 ? 1. : toward(500. + 2e6 * taper(portamento), c10_);
        jumpDecay_ = 1. - toward(68e3, 4.7e-9), fadeRate_ = toward(1e6, .47e-6);
        gateRates_ = {toward(33e3, 47e-9), toward(8.8e3, 47e-9)};
        noiseGain_ = sh101::share(k_[noise], 150e3);
        // octaves per volt: VCO MOD and the bender through 150K, 100K into 100K; IC18b's 33K, 4.7K and thermistor into the IR3109
        constexpr double octaves = 33e3 * 5.836;
        fixed_ = (2. * k_[tune] - 1.) * 64. / 1200. + sh101::throwOf(k_[range], 4) - 1. - 2.75;
        vcoMod_ = 100e3 * sh101::share(taper(mod), 150e3), vcoBend_ = 100e3 * sh101::share(k_[bendVco], 100e3);
        const double push = taper(lfoMod), pushed = push / (1. + 100e3 * push * (1. - push) * (1. / 150e3 + 1. / 220e3));
        vcoPush_ = pushed * 100. / 150., vcfPush_ = pushed * octaves / 220e3;
        open0_ = octaves * (10. / 680e3 + (15. * k_[cutoff] - 5.) / (200e3 + 100e3 * k_[cutoff] * (1. - k_[cutoff])) - 4.4 / 150e3);
        vcfKybd_ = octaves * k_[vcfKybd] * 100. / 128.4 / 150e3, vcfBend_ = octaves * sh101::share(k_[bendVcf], 100e3);
        vcfEnv_ = octaves * sh101::share(k_[vcfEnv], 100e3), vcfMod_ = octaves * sh101::share(taper(vcfMod), 100e3);
    }

    void advance(const double* in, int every) noexcept {
        if (every != std::exchange(every_, every))
            turn();
        const double heard = ms20::plugged(in + 4, in[0] + sh101::throwOf(k_[transpose], 3) - 1.);
        const bool open = ms20::plugged(in + 6, in[1]) > 2.5, was = std::exchange(open_, open), struck = open && !was;
        const int trig = sh101::throwOf(k_[trigger], 3);
        // C13 passes each jump of the CV, amplified until 22 mV of it reach TR32
        jump_ = jump_ * jumpDecay_ + heard - std::exchange(heard_, heard);
        const bool jumped = std::abs(jump_) > .022;

        phase_ += lfoStep_;
        bool period = phase_ >= 1.;
        phase_ -= std::floor(phase_);
        if (trig == 2 && (struck || jumped))
            phase_ = 0., period = true;
        bool high = phase_ < .5;
        if (in[9] > 0.)
            high = in[8] > 2.5, period = high && !clocked_;
        clocked_ = high;
        if (period)
            random_ = .492 * (10.5 * uniform() - 5.); // the converter's 0 .. 5.25 V, doubled, about the reference
        const double triangle = 5. - 20. * std::abs(phase_ - .5), wave = wave_ == Wave::triangle ? .4045 * triangle : wave_ == Wave::square ? (phase_ < .5 ? 2.02 : -2.02) : wave_ == Wave::random ? random_ : hissing_;

        // TR32 lets C59 go: no gate, a trigger, or the clock's low half
        if (!open || (trig == 0 && jumped) || (trig == 2 && !high)) {
            env_ -= env_ * releaseRate_, latched_ = false;
        } else if (!latched_) {
            env_ += (sh101::kTop - env_) * attackRate_;
            if (env_ >= kPeak)
                env_ = kPeak, latched_ = true;
        } else if (const double held = kPeak * k_[sustain]; env_ > held) {
            env_ += (held - env_) * decayRate_;
        }
        line_ += ((open ? 6.89 : 0.) - line_) * gateRates_[open];

        // AUTO: a new gate shorts VR2 through TR1
        kcv_ += (heard - kcv_) * (struck && k_[glide] < .25 ? 1. : glideRate_);
        const double x = std::abs(in[2]) / 10., lever = in[2] * (in[2] < 0. ? 1. : .94) * 4.7 / (37.7 + 50. * x * (1. - x));
        // the lever's push lets C9 up, and with it the tail of the pair that rounds the triangle
        fade_ = in[3] > 2.5 ? std::min(fade_ + (14.4 - fade_) * fadeRate_, 5.) : 0.;
        const double push = fade_ > .7 ? (fade_ - .7) / 68e3 * 22e3 * std::tanh(triangle * 2.2 / 102.2 / (2. * ms20::kVt)) : 0.;

        to_[0] = std::min(hz_ * std::exp2(kcv_ + fixed_ + vcoMod_ * wave + vcoBend_ * lever + vcoPush_ * push) / rate_, .45);
        const int source = sh101::throwOf(k_[widthSource], 3);
        const double top = source == 0 ? ((5. + triangle) / 82. + 14.4 / 150. + .05) / (1. / 82. + 1. / 150. + .01) - 5. : source == 1 ? sh101::kTop / 2.2 : env_ / 1.18;
        to_[1] = std::min((4.4 + k_[width] * top) / 8.8, 1.);
        to_[2] = open0_ + vcfKybd_ * kcv_ + vcfEnv_ * env_ + vcfMod_ * wave + vcfBend_ * lever + vcfPush_ * push;
        to_[3] = k_[vca] > .5 ? gateBias_.current(line_) : envBias_.current(env_);
    }

    /// TR23 through both low-passes and IC12a, which has no negative supply.
    double hiss() noexcept {
        hissed_[0] += (drive_ * (2. * uniform() - 1.) - hissed_[0]) * hiss_[0];
        hissed_[1] += (hissed_[0] - hissed_[1]) * hiss_[1];
        const double volts = std::clamp(hissed_[1], 0., 13.);
        mean_ += (volts - mean_) * slow_;
        return hissing_ = volts - mean_;
    }
    double uniform() noexcept {
        seed_ ^= seed_ << 13, seed_ ^= seed_ >> 7, seed_ ^= seed_ << 17;
        return static_cast<double>(seed_ >> 11) * 0x1p-53;
    }

    static constexpr double kPeak = sh101::kTop * 100. / 182.;
    double rate_ = 48000., c9_ = 0., r15_ = 0., c59_ = 0., c10_ = 0., hz_ = 0., noiseRms_ = 0.;
    std::array<double, count> k_{};
    Wave wave_ = Wave::triangle;
    drum::Junction envBias_, gateBias_;
    double lfoStep_ = 0., attackRate_ = 0., decayRate_ = 0., releaseRate_ = 0., glideRate_ = 1., jumpDecay_ = 0., fadeRate_ = 0., noiseGain_ = 0.;
    double fixed_ = 0., vcoMod_ = 0., vcoBend_ = 0., vcoPush_ = 0., open0_ = 0., vcfKybd_ = 0., vcfBend_ = 0., vcfEnv_ = 0., vcfMod_ = 0., vcfPush_ = 0.;
    std::array<double, 2> gateRates_{}, hiss_{}, hissed_{};
    double slow_ = 0., mean_ = 0., drive_ = 0., hissing_ = 0.;
    double pitch_ = 0., gate_ = 0., heard_ = 0., kcv_ = 0., jump_ = 0., phase_ = 0., random_ = 0., env_ = 0., line_ = 0., fade_ = 0.;
    bool open_ = false, latched_ = false, clocked_ = false;
    std::array<double, 4> now_{}, to_{}, slope_{};
    int wait_ = 0, every_ = 0;
    std::uint64_t seed_ = 0x9e3779b97f4a7c15;
};

class Sh101Vco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"inc", "width", "noise"}; }
    std::vector<std::string> knobs() const override { return {"pulse", "saw", "sub", "sub_wave"}; }
    std::vector<std::string> outputs() const override { return {"mix"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        blep_.design();
        delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveform waits in the ring
        slow_ = -std::expm1(-1. / (86e3 * block["params"]["C45"].asDouble() * sampleRate));
        ring_.resize(static_cast<size_t>(blep_.taps));
        return slow_ > 0.;
    }

    void setKnobs(const double* knob) noexcept override {
        // TR24 swings VR13 from the ground to R92's divider, against the comparator
        const double pulse = sh101::share(knob[0], 680e3);
        low_ = -4.95 * pulse, high_ = sh101::kTop * 100. / 168. * pulse;
        saw_ = 10. * sh101::share(std::max(knob[1], 1e-4), 470e3); // the slider's end resistance starts a resonating filter
        // the 4013's halves behind 47K each, or both through D38 and D39
        const double sub = sh101::share(knob[2], 820e3), one = sub * 100. / 147.;
        for (size_t n = 0; n < 4; ++n) {
            const bool first = n & 1, second = (n + 1) & 2;
            const int wave = sh101::throwOf(knob[3], 3);
            sub_[n] = wave < 2 ? one * ((wave == 0 ? first : second) ? sh101::kTop : -5.)
                    : (sh101::kTop - .55) * sub * (first && second ? 100. / 123.5 : first || second ? 100. / 147. : 0.);
        }
    }

    void reset(const double*, const double* knob, double* out) noexcept override {
        setKnobs(knob);
        phase_ = 0., up_ = false, turns_ = 0, pos_ = 0, mean_ = out[0] = 0.;
        std::ranges::fill(ring_, 0.);
    }

    void step(const double* in, const double*, double* out) noexcept override {
        const double inc = in[0], width = in[1];
        double at = 0.;
        if (up_ != (phase_ >= width))
            up_ = !up_, blep_.add(ring_.data(), pos_, 1e-9, up_ ? high_ - low_ : low_ - high_, 0.);
        for (;;) {
            const double edge = up_ ? 1. : std::min(width, 1.), next = at + (edge - phase_) / inc;
            if (next > 1.) {
                phase_ += (1. - at) * inc;
                break;
            }
            at = std::max(next, 1e-9), phase_ = edge;
            double jump = 0.;
            if (!up_ && width < 1.)
                up_ = true, jump = high_ - low_;
            else {
                const double was = sub_[turns_];
                turns_ = (turns_ + 1) % 4, phase_ = 0.;
                jump = sub_[turns_] - was - saw_ - (up_ ? high_ - low_ : 0.), up_ = false;
            }
            blep_.add(ring_.data(), pos_, at, jump, 0.);
        }
        ring_[static_cast<size_t>((pos_ + delay_) % blep_.taps)] += saw_ * (phase_ - .5) + (up_ ? high_ : low_) + sub_[turns_];
        const double amps = std::exchange(ring_[static_cast<size_t>(pos_)], 0.) + in[2];
        mean_ += (amps - mean_) * slow_;
        out[0] = amps - mean_;
        pos_ = (pos_ + 1) % blep_.taps;
    }

private:
    Blep blep_;
    std::vector<double> ring_;
    std::array<double, 4> sub_{};
    double low_ = 0., high_ = 0., saw_ = 0., slow_ = 0., mean_ = 0., phase_ = 0.;
    size_t turns_ = 0;
    int delay_ = 0, pos_ = 0;
    bool up_ = false;
};

class Sh101Vca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "gain"}; }
    std::vector<std::string> knobs() const override { return {"resonance", "volume"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        double c53, c2;
        if (!ms20::read(block["params"], {{"C53", &c53}, {"BC2", &c2}, {"R140", &load_}}))
            return false;
        in_ = -std::expm1(-1. / (76e3 * c53 * sampleRate)), out_ = -std::expm1(-1. / (100e3 * c2 * sampleRate));
        return true;
    }
    void setKnobs(const double* knob) noexcept override {
        // R130 from the filter and R132 from TR26's emitter, which VCF Res moves, into R139
        const double on = std::clamp((5. * knob[0] - .55) / .15, 0., 1.);
        drive_ = .987 / 150. * (1. + knob[0] * on) / (2. * ms20::kVt), volume_ = ms20::audio(knob[1]) * load_;
    }
    void reset(const double*, const double* knob, double* out) noexcept override { setKnobs(knob), before_ = after_ = out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        before_ += (in[0] - before_) * in_;
        const double v = (in[0] - before_) * drive_, y = v * filters::gain(v) * in[1] * volume_;
        after_ += (y - after_) * out_;
        out[0] = y - after_;
    }

private:
    double load_ = 0., in_ = 0., out_ = 0., drive_ = 0., volume_ = 0., before_ = 0., after_ = 0.;
};

} // namespace livewdf::voicelite
