#pragma once

// The Korg MS-20's own modules with its patch panel. Their parameters are the sheet's part values.
// `ms20-mod`: the key-down detector, both envelopes, the modulation generator and the knobs, summed into the oscillators'
// sweep, the two filters' openings and the VCA's base current; and the patch board's sample and hold, modulation VCA and wheel.
// `ms20-vco`: portamento, both falling sawtooths, the waveforms and ring modulator sliced from them, and the mixer.
// `ms20-vcf`: the two KORG35 filters, each two transistors as current-steered resistors with its feedback through diodes
// across the amplifier, then the transistor VCA and its output amplifier.

#include "VoiceLiteOta4Fast.h"
#include "VoiceLiteTb303.h"

#include "spice/Circuit.h"

#include <array>

namespace livewdf::voicelite {

namespace ms20 {
using tb303::kVt, tb303::parallel, tb303::read;
constexpr double kSwing = 13.1; // the RC4558's output on +-15 V
constexpr double kHigh = 4.78;  // that behind a diode and 4.3K over 2.7K, as at every logic output jack

inline double audio(double position) noexcept { return std::clamp(wdf::taperFraction(position, wdf::PotTaper::Log, .15), 1e-4, 1. - 1e-4); }
/// What a 100K modulation knob passes into a 100K resistor at a summing node.
inline double depth(double position) noexcept {
    const double t = audio(position);
    return t / (1. + t * (1. - t));
}
/// (e^x - 1) / x for a few millivolts.
inline double secant(double x) noexcept {
    x = std::clamp(x, -2.5, 2.5);
    const double square = x * x;
    return 1. + x / 2. + square * (1. / 6. + x * (1. / 24.) + square * (1. / 120. + x * (1. / 720.)));
}
/// The volts at a jack: its normal's until a plug lifts it, then the cable's.
inline double plugged(const double* jack, double normal) noexcept { return normal * (1. - jack[1]) + jack[0]; }
} // namespace ms20

/// The two KORG35s with their parts, a lane of a register each, the high-pass first: Q2 from pin 3 to pin 4 and Q3 from pin 4
/// to pin 5 share a base, so each conducts by its ends' voltages and all of them, and the base currents, load R3. Each curve is
/// the chord to its expected voltage, so a linear step stays bounded where the diodes hold the oscillation.
class Korg35Pair {
public:
    using F4 = fast::F4;
    static constexpr float kForward = 1.f / 206.7f, kReverse = 1.f / 4.21f, kBias = 3.11e-5f, kOpen = kReverse + 1.f / 207.7f;

    void set(double sampleRate, double c1, double c2) {
        h1_ = static_cast<float>(.5 / (c1 * sampleRate)), h2_ = static_cast<float>(.5 / (c2 * sampleRate)), settle_ = static_cast<float>(1. / (sampleRate * 4.7e3 * 10e-6));
        const double track = .4 * kBias / (sampleRate * ms20::kVt * std::sqrt(c1 * c2));
        bend_ = static_cast<float>(track * track);
        // the amplifier's gain by the volts across its 4.7K: 270K beside two 1S1555
        double v = 0.;
        for (int i = 1; i <= kSize + 1; ++i) {
            const double x = kRange * i / kSize;
            for (int k = 0; k < 60; ++k) {
                const double e = v / tb303::kDiodeVt, f = v / 270e3 + 2. * tb303::kDiodeIs * std::sinh(e) - x / 4.7e3;
                v -= std::clamp(f / (1. / 270e3 + 2. * tb303::kDiodeIs / tb303::kDiodeVt * std::cosh(e)), -.02, .02);
            }
            gain_[static_cast<size_t>(i)] = static_cast<float>(v / x);
        }
        gain_[0] = gain_[1];
    }
    void reset() noexcept { v4_ = v5_ = s1_ = s2_ = ground_ = lift_ = old4_ = old5_ = F4{}; }

    /// `drive` is pin 3, `lift` the far end of pin 5's capacitor, `closed` e^(-KX / Vt) and `peak` the feedback's share of the output.
    F4 process(F4 drive, F4 lift, F4 closed, F4 peak) noexcept {
        constexpr float load4 = 2.f + kReverse + kForward, load5 = 1.f + kForward, g = static_cast<float>(1. / ms20::kVt);
        const F4 e3 = 1.f + -g * (drive * secant(-g * drive));
        F4 v4 = 2.f * v4_ - old4_, v5 = 2.f * v5_ - old5_ + lift - std::exchange(lift_, lift);
        const F4 q4 = g * secant(-g * v4), q5 = g * secant(-g * v5);
        // The current all junctions share, times tan(x) / x of the filter's frequency, where the trapezoidal rule bends it
        const F4 den = closed + kReverse * e3 + (kReverse + kForward) * (1.f + -1.f * (v4 * q4)) + kForward * (1.f + -1.f * (v5 * q5));
        const F4 square = 15.f * (den * den), bent = fast::least(.12f * square, bend_);
        const F4 amps = kBias * ((square - bent) / (den * (square - 6.f * bent))), a = h1_ * amps, b = h2_ * amps;
        const F4 across = v5 - ground_, gain{gainAt(across[0]), gainAt(across[1]), 0.f, 0.f};
        const F4 j11 = 1.f + load4 * (a * q4), j12 = peak * (1.f + gain) + a * q5, j21 = b * q4, j22 = 1.f + load5 * (b * q5);
        const F4 f1 = s1_ - peak * gain * ground_ + a * ((load4 - 1.f) + -1.f * e3), f2 = lift + s2_ + (load5 - 1.f) * b;
        const F4 scale = -1.f / fast::least(j12 * j21 - j11 * j22, -.05f);
        v4 = (f1 * j22 + f2 * j12) * scale, v5 = (f2 * j11 + f1 * j21) * scale;
        const F4 over = v5 - ground_, y = v5 + gain * over;
        old4_ = std::exchange(v4_, v4), old5_ = std::exchange(v5_, v5);
        s1_ = 2.f * (v4 - peak * y) - s1_, s2_ = 2.f * (v5 - lift) - s2_;
        ground_ = ground_ + settle_ * over;
        return y;
    }

private:
    static constexpr float kRange = .2f;
    static constexpr int kSize = 1024;

    static F4 secant(F4 x) noexcept {
        x = -1.f * fast::least(-1.f * fast::least(x, 2.5f), 2.5f);
        const F4 square = x * x;
        return 1.f + .5f * x + square * (1.f / 6.f + 1.f / 24.f * x + square * (1.f / 120.f + 1.f / 720.f * x));
    }
    float gainAt(float volts) const noexcept {
        const float at = std::min(std::abs(volts) * (kSize / kRange), static_cast<float>(kSize));
        const int i = static_cast<int>(at);
        const float* const near = &gain_[static_cast<size_t>(i)];
        return near[0] + (near[1] - near[0]) * (at - static_cast<float>(i));
    }

    std::array<float, kSize + 2> gain_{};
    float h1_ = 0.f, h2_ = 0.f, settle_ = 0.f, bend_ = 0.f;
    F4 v4_{}, v5_{}, s1_{}, s2_{}, ground_{}, lift_{}, old4_{}, old5_{};
};

/// Steps every kEvery samples and slides its outputs to each new value; with a cable in, which may carry audio, every sample.
class Ms20Mod final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate"}; }
    std::vector<std::string> knobs() const override {
        return {"tune", "fm_mg", "fm_eg1", "hpf", "hpf_mg", "hpf_eg2", "lpf", "lpf_mg", "lpf_eg2", "mg_wave", "mg_rate",
                "delay1", "attack1", "release1", "hold2", "attack2", "decay2", "sustain2", "release2", "wheel", "momentary", "keys"};
    }
    std::vector<std::string> outputs() const override {
        return {"sweep", "hpf", "lpf", "gain", "kbd_trig", "eg1", "eg1_reverse", "eg2_reverse", "triangle", "rectangle", "sampled", "mvca", "wheel", "momentary"};
    }
    std::vector<std::string> jacks() const override {
        return {"total", "freq", "hpf", "lpf", "gain", "trig", "trig1", "sample", "clock", "mvca", "mvca_control"};
    }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        rate_ = sampleRate;
        return ms20::read(block["params"], {{"C17", &c17_}, {"C22", &c22_}, {"C38", &c38_}, {"C39", &c39_}, {"C40", &c40_}, {"C42", &c42_}, {"R194", &r194_},
                                            {"VR27", &vr27_}, {"VR30", &vr30_}, {"VR26", &vr26_}, {"R154", &r154_}, {"channel", &channel_}, {"peak", &peak_}, {"reach", &reach_},
                                            {"retrigger", &retrigger_}, {"VR7_pos", &trim_[0]}, {"VR8_pos", &trim_[1]}, {"VFN", &vfn_}, {"pair_vt", &pairVt_}});
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        t2_ = kIdle, c39_v_ = 0., ec1_ = 10., c42_v_ = 15., ec2_ = 0., triangle_ = 0., rising_ = true, down_ = struck_ = high1_ = attacking_ = gate_ = false, releasing_ = true;
        strike_ = sampled_ = light_ = 0., wait_ = 0, base_ = {3.58e-14 / 12.5, ms20::kVt, 0.};
        pace(kEvery);
        for (int i = 0; i < 50; ++i)
            advance(false, in + 1, knob);
        now_ = to_, slope_ = {};
        std::ranges::copy(now_, out);
    }

    void setKnobs(const double* knob) noexcept override { std::copy_n(knob, count, knob_.begin()); }
    void step(const double* in, const double*, double* out) noexcept override {
        std::array<const double*, 1 + 2 * jackCount> each;
        for (size_t i = 0; i < each.size(); ++i)
            each[i] = in + i;
        play(each.data(), out, 1, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept { play(in, out, Factory::kRun, samples); }

private:
    static constexpr int kEvery = 16;
    static constexpr double kIdle = 11.9; // the detector's capacitor behind 1M, loaded by the Schmitt trigger's 11M
    enum Knob { tune, fmMg, fmEg1, hpf, hpfMg, hpfEg2, lpf, lpfMg, lpfEg2, mgWave, mgRate, delay1, attack1, release1, hold2, attack2, decay2, sustain2, release2, wheel, momentary, keys, count };
    enum Jack { total, freq, hpfFreq, lpfFreq, gain, trig, trig1, sample, clock, mvca, mvcaControl, jackCount };

    /// Its outputs `stride` apart.
    void play(const double* const* in, double* out, size_t stride, int samples) noexcept {
        for (int n = 0, run; n < samples; n += run) {
            if (const bool gate = in[0][n] > 2.5; std::exchange(gate_, gate) != gate || wait_ == 0) { // at once when the gate moves, so every key waits the same
                if (wait_ == 0)
                    now_ = to_;
                std::array<double, 2 * jackCount> jack;
                bool cabled = false;
                for (size_t k = 0; k < jack.size(); ++k)
                    jack[k] = in[k + 1][n], cabled |= k % 2 == 1 && jack[k] > 0.;
                if (const int every = cabled ? 1 : kEvery; every != every_)
                    pace(every);
                advance(gate, jack.data(), knob_.data());
                for (size_t i = 0; i < slope_.size(); ++i)
                    slope_[i] = (to_[i] - now_[i]) / every_;
                wait_ = every_;
            }
            for (run = 1; run < std::min(wait_, samples - n) && (in[0][n + run] > 2.5) == gate_;)
                ++run;
            wait_ -= run;
            for (size_t i = 0; i < slope_.size(); ++i) {
                double* const line = out + i * stride + n;
                for (int k = 0; k < run; ++k)
                    line[k] = now_[i] + (k + 1) * slope_[i];
                now_[i] += run * slope_[i];
            }
        }
    }
    void pace(int every) noexcept { every_ = every, dt_ = every / rate_, turned_[0] = NAN; }

    void turn(const double* knob) noexcept {
        if (std::equal(turned_.begin(), turned_.end(), knob))
            return;
        std::copy_n(knob, count, turned_.begin());
        const auto taper = [&](Knob k) { return ms20::audio(knob[k]); };
        const auto rate = [&](double ohms, double farads) { return -std::expm1(-dt_ / (ohms * farads)); };
        ohms39_ = 2.2e3 + vr27_ * taper(delay1) + r194_;
        rate17_ = rate(.92e6, c17_), rate39_ = rate(ohms39_, c39_), empty39_ = rate(r194_, c39_);
        rate1_ = {rate(vr27_ * taper(release1) + 667. + channel_, c38_), rate(vr27_ * taper(attack1) + channel_, c38_)};
        rate42_ = rate(vr27_ * taper(hold2) + channel_, c42_);
        rateAttack_ = rate(vr27_ * taper(attack2) + 278. + channel_, c40_);
        rateDecay_ = rate(vr30_ * taper(decay2) + 1e3 + 2. * channel_, c40_);
        rateRelease_ = rate(vr30_ * taper(release2) + channel_, c40_);
        const double s = std::clamp(knob[sustain2], 1e-4, 1. - 1e-4);
        sustain_ = 15. * ms20::parallel(10e3, 2.7e3) / (4.3e3 + ms20::parallel(10e3, 2.7e3)) * s;
        const double low = 48. + 10e3 * knob[mgRate], high = 12.2e3 - 10e3 * knob[mgRate];
        const auto ramp = [&](double side) { return ms20::kSwing * low / (low + high) / (c22_ * (r154_ + ms20::parallel(low, high) + 1e3 + vr26_ * side)) * dt_; };
        const double wave = std::clamp(knob[mgWave], 1e-4, 1. - 1e-4);
        rise_ = ramp(wave), fall_ = ramp(1. - wave);
        // MASTER TUNE through 10M beside the modulation knobs' 100K
        fixed_ = 15. * (2. * knob[tune] - 1.) / 100.;
        for (size_t k = 0; k < 2; ++k) {
            const double p = knob[k ? lpf : hpf], g = 1. / (470e3 + 100e3 * p * (1. - p));
            offset_[k] = 15. * (2. * p - 1.) * g + 15. * (2. * trim_[k] - 1.) / 1.022e6;
            sum_[k] = 1. / 10e3 + 2. / 100e3 + g + 1. / 1.022e6;
        }
        for (size_t i = 0; i < depth_.size(); ++i)
            depth_[i] = ms20::depth(knob[std::array{fmMg, fmEg1, hpfMg, hpfEg2, lpfMg, lpfEg2}[i]]);
    }

    void advance(bool gate, const double* jacks, const double* knob) noexcept {
        turn(knob);
        const auto at = [&](Jack jack, double normal) { return ms20::plugged(jacks + 2 * jack, normal); };
        t2_ += ((gate ? -kIdle : kIdle) - t2_) * rate17_;
        const bool modern = knob[keys] > .5;
        down_ = modern ? gate : t2_ < (down_ ? 1.2 : -1.2);
        // The volts that let Q20's and Q22's base go: .55 across 33K, through 100K and a diode, less the jack's diode
        constexpr double pulled = 2.15;
        const double key = down_ ? 0. : ms20::kHigh, both = at(trig, key);
        const bool struck = both < pulled, struck1 = at(trig1, both) < pulled;
        if (struck != std::exchange(struck_, struck) && struck)
            strike_ = modern ? 0. : retrigger_, attacking_ = true;

        // EG1: C39 behind DELAY fires a Schmitt trigger, which empties C38 through ATTACK and refills it through RELEASE
        c39_v_ = struck1 ? c39_v_ + (15. - c39_v_) * rate39_ : c39_v_ - c39_v_ * empty39_;
        const double node = struck1 ? c39_v_ + (15. - c39_v_) * r194_ / ohms39_ : c39_v_;
        high1_ = node > (high1_ ? 6.75 : 8.25);
        ec1_ += ((high1_ ? 0. : 10.) - ec1_) * rate1_[high1_];

        // EG2: C42 behind HOLD delays the release, and every new key forces a short one so the attack starts again
        c42_v_ = struck ? 0. : c42_v_ + (15. - c42_v_) * rate42_;
        strike_ -= dt_;
        const bool releasing = strike_ > 0. || c42_v_ > 8.25;
        if (std::exchange(releasing_, releasing) != releasing)
            attacking_ = !releasing;
        if (releasing_)
            ec2_ -= ec2_ * rateRelease_;
        else if (!attacking_)
            ec2_ += (sustain_ - ec2_) * rateDecay_;
        else if ((ec2_ += (reach_ - ec2_) * rateAttack_) >= peak_)
            ec2_ = peak_, attacking_ = false;

        constexpr double top = ms20::kSwing * 20. / 100.;
        triangle_ += rising_ ? rise_ : -fall_;
        if (std::abs(triangle_) > top) {
            const double past = (std::abs(triangle_) - top) / (rising_ ? rise_ : fall_);
            triangle_ = rising_ ? top - past * fall_ : past * rise_ - top;
            triangle_ = std::clamp(triangle_, -top, top), rising_ = !rising_;
        }
        const double mg = at(total, .99 * triangle_), eg1 = at(freq, -.5 * ec1_), eg2 = ec2_ - sustain_;

        // positive volts lower the pair's reference side by 1.1 x 100 / 5210 of them
        to_[0] = std::exp((fixed_ + depth_[0] * mg + depth_[1] * eg1) * 1.1 * 100. / 5210. / pairVt_);
        for (size_t k = 0; k < 2; ++k) {
            const double eg = at(k ? lpfFreq : hpfFreq, eg2);
            const double volts = std::clamp((offset_[k] + (depth_[2 + 2 * k] * mg + depth_[3 + 2 * k] * eg) / 100e3) / sum_[k] * (1. + 100. / 4.7), -ms20::kSwing, ms20::kSwing);
            // the KORG35's R1 and R2 into its diode-connected transistor, which carries R3's current
            constexpr double g = 1. / 47e3 + 1. / 896.8;
            to_[1 + k] = Korg35Pair::kOpen * std::exp(-(volts / 47e3 + vfn_ * 220. / 15220. / 896.8 + 3.1e-5) / g / ms20::kVt);
        }
        // D22 lifts the node between EG2's 100K and the base's 1M, whose 0.6 V loads it
        const double lift = jacks[2 * gain + 1] > 0. ? lift_.current(jacks[2 * gain] - (ec2_ / 1.1 * 1e6 + .6 * 90.9e3) / 1.0909e6, 83.3e3) * 90.9e3 : 0.;
        const double open = ec2_ / 1.1 + lift;
        // Just below the answer: from rest its two steps of at most 2 would take five calls to get there, heard as a wait
        base_.x = std::max(base_.x, std::min(open / ms20::kVt, std::log1p(open / (1.0909e6 * base_.is))) - 2.);
        to_[3] = base_.current(open, 1.0909e6);

        // The sample and hold follows while its clock is high: 0.1 uF behind 470 ohms and the 2SK30A
        if (at(clock, 4.69) > 1.36)
            sampled_ += (std::clamp(jacks[2 * sample], -ms20::kSwing, ms20::kSwing) - sampled_) * -std::expm1(-dt_ / (737. * .1e-6));
        // The modulation VCA's lamp current in mA, from TR1's base behind 10K (and EG1's divider), and the photocell it lights
        const double eg1Out = 5. - .5 * ec1_, base = .857 * eg1Out * (1. - jacks[2 * mvcaControl + 1]) + .909 * jacks[2 * mvcaControl];
        const double lit = std::pow(std::clamp((1.03 * (base - .67) + .4545) / 1.06 / 4., 0., 1.), .9);
        light_ += (lit - light_) * -std::expm1(-dt_ / (lit > light_ ? .005 : .03));

        to_[4] = key, to_[5] = eg1Out, to_[6] = .5 * ec1_, to_[7] = -eg2, to_[8] = triangle_, to_[9] = rising_ ? 0. : ms20::kHigh;
        to_[10] = sampled_, to_[11] = std::clamp(jacks[2 * mvca] * light_, -ms20::kSwing, ms20::kSwing);
        to_[12] = 15. * (2. * knob[wheel] - 1.), to_[13] = knob[momentary] > .5 ? 0. : ms20::kHigh;
    }

    double c17_ = 0., c22_ = 0., c38_ = 0., c39_ = 0., c40_ = 0., c42_ = 0., r194_ = 0., vr27_ = 0., vr30_ = 0., vr26_ = 0., r154_ = 0., channel_ = 0., peak_ = 0., reach_ = 0.;
    double retrigger_ = 0., vfn_ = 0., pairVt_ = 1., rate_ = 48000., dt_ = 0.;
    std::array<double, 2> trim_{}, rate1_{}, offset_{}, sum_{1., 1.};
    std::array<double, 6> depth_{};
    std::array<double, count> turned_{}, knob_{};
    double ohms39_ = 1., rate17_ = 0., rate39_ = 0., empty39_ = 0., rate42_ = 0., rateAttack_ = 0., rateDecay_ = 0., rateRelease_ = 0., sustain_ = 0., rise_ = 0., fall_ = 0., fixed_ = 0.;
    double t2_ = 0., c39_v_ = 0., ec1_ = 0., c42_v_ = 0., ec2_ = 0., triangle_ = 0., strike_ = 0., sampled_ = 0., light_ = 0.;
    bool down_ = false, struck_ = false, high1_ = false, releasing_ = true, attacking_ = false, rising_ = true, gate_ = false;
    tb303::Junction base_, lift_;
    std::array<double, 14> now_{}, to_{}, slope_{};
    int wait_ = 0, every_ = kEvery;
};

class Ms20Vco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "sweep"}; }
    std::vector<std::string> knobs() const override { return {"portamento", "wave1", "pw", "scale1", "wave2", "pitch2", "scale2", "level1", "level2"}; }
    std::vector<std::string> outputs() const override { return {"mix", "kbd_cv", "white", "pink"}; }
    std::vector<std::string> jacks() const override { return {"cv", "cv2"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        if (!ms20::read(block["params"], {{"hz_per_volt", &hertz_}, {"C6", &c6_}, {"VR10", &vr10_}, {"R30", &r30_}, {"saw_vpp", &saw_},
                                          {"diode_drop", &drop_}, {"noise_rms", &noise_}, {"pair_vt", &pairVt_}})
            || !blep_.load(block["tables"]["blep"]))
            return false;
        pinkRate_ = -std::expm1(-1. / (220e3 * 22e-9 * sampleRate));
        rate_ = sampleRate, delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveform waits in the ring
        ring_.resize(static_cast<size_t>(blep_.taps));
        return delay_ == blep_.delay && delay_ < blep_.taps;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        cv_ = in[0], phase_ = {0., .37}, high_ = {}, pos_ = 0, pink_ = 0.;
        std::fill_n(out, 4, 0.);
        std::ranges::fill(ring_, 0.), std::ranges::fill(turned_, NAN);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        turn(knob);
        cv_ += (in[0] - cv_) * glide_;
        // the keyboard source stands before the ladder's 2.94K over 4.27K, the jacks after it
        constexpr double ladder = 4.27 / 7.21;
        const double cv = cv_ * (1. - in[3]) + in[2] / ladder;
        const std::array volts{cv, cv * (1. - in[5]) + in[4] / ladder};
        std::array<double, 2> inc;
        for (size_t k = 0; k < 2; ++k) {
            const double hz = std::max(volts[k] * in[1] * ratio_[k], 0.);
            inc[k] = std::min(hz / rate_, .45);
        }
        // Every reset and comparator edge of the sample in time order, as the ring modulator reads both comparators
        struct Edge { double at; size_t vco; bool reset; };
        std::array<Edge, 8> edges;
        size_t n = 0;
        const auto add = [&](const Edge& edge) {
            size_t i = n++;
            for (; i > 0 && edges[i - 1].at > edge.at; --i)
                edges[i] = edges[i - 1];
            edges[i] = edge;
        };
        for (size_t k = 0; k < 2; ++k) {
            double at = 0.;
            bool high = high_[k];
            if ((phase_[k] > rise_[k]) != high)
                high = !high, add({1e-9, k, false});
            for (;;) {
                const double to = high || rise_[k] >= 1. ? 1. : rise_[k], next = at + (to - phase_[k]) / inc[k];
                if (!(next <= 1.) || n == edges.size()) {
                    phase_[k] = std::min(phase_[k] + (1. - at) * inc[k], 1.);
                    break;
                }
                const bool reset = to == 1.;
                at = std::max(next, 1e-9), add({at, k, reset}), phase_[k] = reset ? 0. : to;
                high = !reset || rise_[k] <= 0.;
            }
        }
        for (size_t e = 0; e < n; ++e) {
            const auto [at, k, reset] = edges[e];
            const bool was = high_[k], ringWas = high_[0] != high_[1];
            high_[k] = reset ? rise_[k] <= 0. : !was;
            double jump = 0., bend = 0.;
            if (wave_[k] == Wave::saw && reset)
                jump = saw_ * gain_[k];
            else if (wave_[k] == Wave::triangle && reset)
                bend = 2. * saw_ * inc[k] * gain_[k];
            else if (wave_[k] == Wave::pulse)
                jump = 2. * ms20::kSwing * (high_[k] - was) * gain_[k];
            if (wave_[1] == Wave::ring)
                jump += kRing * ((high_[0] != high_[1]) - ringWas) * gain_[1];
            if (jump != 0. || bend != 0.)
                blep_.add(ring_.data(), pos_, at, jump, bend);
        }
        double sum = 0.;
        for (size_t k = 0; k < 2; ++k) {
            const double saw = saw_ * (.5 - phase_[k]);
            switch (wave_[k]) {
                case Wave::saw: sum += saw * gain_[k]; break;
                case Wave::triangle: sum += (saw_ * .25 - folded(std::abs(saw))) * gain_[k]; break;
                case Wave::pulse: sum += ms20::kSwing * (high_[k] ? 1. : -1.) * gain_[k]; break;
                case Wave::ring: sum += kRing * (high_[0] != high_[1] ? .5 : -.5) * gain_[k]; break;
                case Wave::noise: break;
            }
        }
        ring_[static_cast<size_t>((pos_ + delay_) % blep_.taps)] += sum;
        out[0] = -std::exchange(ring_[static_cast<size_t>(pos_)], 0.);
        seed_ ^= seed_ << 13, seed_ ^= seed_ >> 7, seed_ ^= seed_ << 17;
        const double white = static_cast<double>(seed_ >> 11) * 0x1p-52 - 1.;
        if (wave_[0] == Wave::noise)
            out[0] -= noise_ * gain_[0] * std::sqrt(3.) * white;
        out[1] = cv_ * ladder, out[2] = noise_ * std::sqrt(3.) * white;
        // 220K and .022 uF over 6.8K, where the white output has 50K over 10K
        out[3] = pink_ += (out[2] * (220. / 6.8 / 5.) - pink_) * pinkRate_;
        pos_ = (pos_ + 1) % blep_.taps;
    }

private:
    enum class Wave { triangle, saw, pulse, noise, ring };
    static constexpr double kRing = 1.303; // the 4011's 15 V behind 47K, 100K and 4.7K

    void turn(const double* knob) noexcept {
        if (std::equal(turned_.begin(), turned_.end(), knob))
            return;
        std::copy_n(knob, turned_.size(), turned_.begin());
        const auto throwOf = [&](size_t i) { return static_cast<int>(std::lround(knob[i] * 3.)); };
        glide_ = -std::expm1(-1. / ((r30_ + vr10_ * ms20::audio(knob[0])) * c6_ * rate_));
        const int first = throwOf(1), second = throwOf(4);
        wave_[0] = std::array{Wave::triangle, Wave::saw, Wave::pulse, Wave::noise}[static_cast<size_t>(first)];
        wave_[1] = std::array{Wave::saw, Wave::pulse, Wave::pulse, Wave::ring}[static_cast<size_t>(second)];
        ratio_[0] = hertz_ * std::exp2(throwOf(3) - 2.);
        ratio_[1] = hertz_ * std::exp2(throwOf(6) - 1.) * std::exp(15. * (2. * knob[5] - 1.) / (75.1e3 + 100e3 * knob[5] * (1. - knob[5])) * 100. / pairVt_);
        // each comparator is high while its sawtooth is below the threshold
        const double threshold = 3.75 * (1e3 + 1e6 * knob[2]) / 1.076e6;
        rise_ = {.5 - threshold / saw_, second == 2 ? .5 - 15. * 22. / 122. / saw_ : .5};
        // a source behind `ohms`, the 100K level track and the mixer's 100K
        const auto level = [](double position, double ohms) {
            const double t = ms20::audio(position), low = ms20::parallel(100e3 * t, 100e3);
            return low / (ohms + 100e3 * (1. - t) + low);
        };
        static constexpr double kPulse = 6.8 / 106.8;
        const std::array<double, 4> ohms{100e3 / 11., 100e3, 6.37e3, 1e3}, scale{10. / 11., 1., kPulse, 1.};
        gain_[0] = level(knob[7], ohms[static_cast<size_t>(first)]) * scale[static_cast<size_t>(first)];
        gain_[1] = level(knob[8], second == 0 ? 450. : second == 3 ? 4.12e3 : 6.37e3) * (second == 1 || second == 2 ? kPulse : 1.);
    }
    /// The triangle's rectifier: `volts` less the drop of a 1S1555 that carries the rest through 100K.
    double folded(double volts) const noexcept {
        const double over = volts - drop_;
        return .5 * (over + std::sqrt(over * over + .02));
    }

    Blep blep_;
    std::vector<double> ring_;
    std::array<double, 9> turned_{};
    std::array<double, 2> phase_{}, ratio_{}, gain_{}, rise_{};
    std::array<bool, 2> high_{};
    std::array<Wave, 2> wave_{};
    double hertz_ = 0., c6_ = 0., vr10_ = 0., r30_ = 0., saw_ = 1., drop_ = 0., noise_ = 0., pairVt_ = 1., rate_ = 48000., glide_ = 1., cv_ = 0., pink_ = 0., pinkRate_ = 0.;
    std::uint64_t seed_ = 0x9e3779b97f4a7c15;
    int delay_ = 0, pos_ = 0;
};

class Ms20Vcf final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "hpf", "lpf", "gain"}; }
    std::vector<std::string> knobs() const override { return {"hpf_peak", "lpf_peak", "volume"}; }
    std::vector<std::string> outputs() const override { return {"out", "signal", "phones"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        double c1, c2, c34;
        if (!ms20::read(block["params"], {{"C26", &c1}, {"C15", &c2}, {"C35", &c35_}, {"C34", &c34}, {"R118", &r118_}, {"beta_f", &forward_}, {"beta_r", &reverse_}}))
            return false;
        filters_.set(sampleRate, c1, c2);
        dt_ = 1. / sampleRate;
        const double g = std::tan(.5 * dt_ / (r118_ * c34));
        smooth_ = g / (1. + g);
        forward_ = 1. / forward_, reverse_ = 1. / reverse_;
        return true;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        filters_.reset();
        high_ = low_ = 0.f, emitter_ = amps_ = held_ = coupled_ = 0.;
        std::fill_n(out, 3, 0.);
        std::ranges::fill(turned_, NAN);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (!std::equal(turned_.begin(), turned_.end(), knob)) {
            std::copy_n(knob, turned_.size(), turned_.begin());
            for (size_t k = 0; k < 2; ++k) {
                const double p = std::clamp(knob[k], 1e-4, 1. - 1e-4), low = ms20::parallel(10e3 * p, 5.82e3);
                peak_[k] = static_cast<float>(low / (low + ms20::parallel(10e3 * (1. - p), 2.2e3)) * 220. / 5820.);
            }
            // 1K and VOLUME, whose wiper carries the phones amplifiers' two 4.7K
            const double low = ms20::parallel(10e3 * std::clamp(knob[2], 1e-4, 1.), 2.35e3), all = 1e3 + 10e3 * (1. - knob[2]) + low;
            level_ = low / all, couple_ = -std::expm1(-dt_ / (all * 1e-6));
        }
        // Each stage takes the one before it a sample late, so a processor works on all three at once
        out[0] = amplify(low_, in[3]);
        using F4 = fast::F4;
        const F4 y = filters_.process(F4{0.f, high_ * (47.f / 2247.f), 0.f, 0.f}, F4{static_cast<float>(in[0]) * (47.f / 20047.f), 0.f, 0.f, 0.f},
                                      F4{static_cast<float>(in[1]), static_cast<float>(in[2]), 1.f, 1.f}, F4{peak_[0], peak_[1], 0.f, 0.f});
        high_ = y[0], low_ = y[1];
        coupled_ += (out[0] - coupled_) * couple_;
        out[1] = (out[0] - coupled_) * level_, out[2] = std::clamp(-27. / 4.7 * out[1], -ms20::kSwing, ms20::kSwing);
    }

private:
    double amplify(double tone, double base) noexcept {
        // Q19 saturated: a resistor set by its base current, between 212 ohms and C35 into the output amplifier's virtual ground
        const double source = tone * 220. / 6420., ohms = 212.4;
        const double volts = source - emitter_, x = (volts - amps_ * ohms) / ms20::kVt, chord = ms20::secant(x), r = 1. + x * chord;
        const double pull = base * chord / ms20::kVt, spread = r * forward_ + reverse_, all = spread + pull * ohms, scale = 1. / (spread * all);
        const double share = base * r * forward_ * all * scale;
        amps_ = pull * volts * spread * scale;
        const double through = amps_ + share - emitter_ / 100e3;
        emitter_ += through * dt_ / c35_;
        const double wanted = std::clamp(-r118_ * through, -ms20::kSwing, ms20::kSwing), v = (wanted - held_) * smooth_, y = v + held_;
        held_ = y + v;
        return y;
    }

    Korg35Pair filters_;
    std::array<double, 3> turned_{};
    std::array<float, 2> peak_{};
    float high_ = 0.f, low_ = 0.f;
    double c35_ = 1., r118_ = 0., forward_ = 1., reverse_ = 1., dt_ = 0., smooth_ = 1.;
    double emitter_ = 0., amps_ = 0., held_ = 0., coupled_ = 0., couple_ = 0., level_ = 0.;
};

} // namespace livewdf::voicelite
