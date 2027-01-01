#pragma once

// The Prophet-5's own modules, each from the drawing's part values: `cem3340`, an oscillator with its frequency and width
// summers; `cem3310`, the envelope chip behind its control dividers; `prophet-glide`, the unison
// keyboard's lag; `prophet-wheel`, the wheel-mod's LFO and noise mix; `prophet-mixer`, the two mixer OTAs; `prophet-mod`,
// the poly-mod bus and the filter's frequency summer; `cem3320`, the filter with its resonance pair on ota4's loop;
// `prophet-vca`, the final VCA into the voice summer. A switch with no label is on.

#include "VoiceLiteOta4Fast.h"
#include "VoiceLiteOsc.h"
#include "devices/Diode.h"
#include "devices/WrightOmega.h"

#include <initializer_list>
#include <utility>

namespace livewdf::voicelite {

namespace prophet {
constexpr double vt = .02585, transport = 125. / 126., rail = 13.5;

inline double on(double knob) noexcept { return knob >= .5 ? 1. : 0.; }

/// The volts a panel pot, fed through `series`, puts across `load`.
struct Pot {
    double supply = 0., ohms = 0., load = 0., series = 0.;
    double volts(double position) const noexcept {
        const double lower = ohms * position, total = ohms + series;
        return supply * lower / total * load / (load + lower * (total - lower) / total);
    }
};

/// What a pair passes of its bias at `volts` across it: tanh(volts / 2 VT), a rational that vectorises.
inline double pair(double volts) noexcept {
    const double x = std::clamp(volts / (2. * vt), -3., 3.), q = x * x;
    return x * (27. + q) / (27. + 9. * q);
}

/// A control voltage through `r` into a grounded-base PNP: an OTA's bias current.
struct Bias {
    Held log, amps;
    double operator()(double volts, double r, double is) noexcept {
        const double offset = log(is * r / vt, [](double x) { return std::log(x); });
        return amps(volts, [&](double v) { return vt / r * wdf::wrightOmega(v / vt + offset); });
    }
};

inline bool read(const wdf::json::Value& p, std::initializer_list<std::pair<const char*, double*>> to) {
    return std::ranges::all_of(to, [&](const auto& entry) { return filters::read(p[entry.first], *entry.second); });
}
} // namespace prophet

class Cem3340 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "bend", "mod", "wheel", "wheel_width", "sync"}; }
    std::vector<std::string> knobs() const override { return {"freq", "width", "keyboard", "low", "mod_freq", "mod_width", "fine", "wheel_freq", "wheel_pw", "synced", "saw", "tri", "pulse", "mix", "mod", "sync"}; }
    /// `sync`: where in the sample the saw fell, 0 where it did not.
    std::vector<std::string> outputs() const override { return {"saw", "tri", "pulse", "sync"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        if (!prophet::read(p, {{"hz0", &hz0_}, {"octaves_per_volt", &octaves_}, {"supply", &freq_.supply}, {"pot", &freq_.ohms}, {"r_freq", &freq_.series},
                               {"r_sum", &rSum_}, {"tune", &tune_}, {"low_volts", &low_}, {"r_mod_freq", &rModFreq_}, {"width_supply", &width_.supply},
                               {"r_width", &width_.load}, {"r_width_sum", &rWidthSum_}, {"r_mod_width", &rModWidth_}, {"r_wheel_freq", &rWheelFreq_}, {"r_wheel_width", &rWheelWidth_}, {"peak", &peak_}, {"pulse_high", &high_}})
            || !blep_.load(block["tables"]["blep"]))
            return false;
        width_.ohms = freq_.ohms, freq_.load = rSum_, fine_ = p["fine_volts"].asDouble(0.);
        hz0_ /= sampleRate;
        delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveforms wait in the ring
        for (auto& ring : rings_)
            ring.resize(static_cast<size_t>(blep_.taps));
        return delay_ == blep_.delay && delay_ < blep_.taps;
    }

    /// The oscillators run free of each other and of the keys, and the computer tunes them to 1/128 semitone. The voice is
    /// squared because equal steps would share out the cycle evenly and cancel unison's fundamental.
    void setVoice(int voice) noexcept override {
        const double turn = voice * voice * std::numbers::phi, share = turn - std::floor(turn);
        start_ = share, tune_ += (share > .5 ? share - 1. : share) / (128. * 12.);
    }

    void setKnobs(const double* knob) noexcept override {
        // The sources in series with the wiper push their current through the pot too.
        const double lower = freq_.ohms * knob[0], total = freq_.ohms + freq_.series, source = lower * (total - lower) / total;
        freqVolts_ = freq_.volts(knob[0]) + fine_ * knob[6], sumLoad_ = rSum_ + source, lowVolts_ = prophet::on(knob[3]) * low_;
        keyboard_ = prophet::on(knob[2]), synced_ = prophet::on(knob[9]), modFreq_ = prophet::on(knob[4]), modWidth_ = prophet::on(knob[5]);
        wheelFreq_ = prophet::on(knob[7]) * rSum_ / rWheelFreq_, wheelWidth_ = prophet::on(knob[8]) / rWheelWidth_;
        widthVolts_ = width_.volts(knob[1]) / width_.load, still_ = width(0., 0.);
        for (size_t i = 0; i < 3; ++i)
            if (heard_[i] = knob[10 + i] >= .5 && knob[13] + knob[14] > 0.; !heard_[i])
                std::ranges::fill(rings_[i], 0.);
        syncs_ = knob[15] >= .5;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        phase_ = start_, up_ = true, pos_ = 0;
        out[0] = peak_, out[1] = peak_ / 2., out[2] = high_ * still_, out[3] = 0.;
        for (size_t i = 0; i < rings_.size(); ++i)
            std::ranges::fill(rings_[i], 0.), std::fill_n(rings_[i].begin(), delay_, out[i]);
    }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1, in + 2, in + 3, in + 4, in + 5};
        double all[4 * Factory::kRun];
        block(each, all, 1);
        for (size_t o = 0; o < 4; ++o)
            out[o] = all[o * Factory::kRun];
    }

    /// A wave nobody hears is not made, and an oscillator nobody hears at all only keeps its phase.
    void block(const double* const* in, double* out, int samples) noexcept {
        std::fill_n(out, 4 * Factory::kRun, 0.);
        const bool silent = !(heard_[0] || heard_[1] || heard_[2] || syncs_), moves = modWidth_ + wheelWidth_ > 0.;
        const double fixed = freqVolts_ + (tune_ + lowVolts_) * rSum_ / sumLoad_, bend = rSum_ / sumLoad_, modulated = modFreq_ * rSum_ / rModFreq_;
        double phase = phase_, inc = inc_, volts = volts_;
        int pos = pos_;
        for (int n = 0; n < samples; ++n) {
            if (const double sum = fixed + in[1][n] * bend + keyboard_ * in[0][n] + modulated * in[2][n] + wheelFreq_ * in[3][n]; sum != volts)
                volts = sum, inc = std::min(hz0_ * std::exp2(octaves_ * sum), .45);
            if (silent) {
                phase += inc - (phase + inc >= 1. ? 1. : 0.);
                continue;
            }
            const double w = moves ? width(in[2][n], in[4][n]) : still_;
            const auto jump = [&](size_t wave, double when, double height, double slope) {
                if (heard_[wave])
                    blep_.add(rings_[wave].data(), pos, std::max(when, 1e-9), height, slope);
            };
            double at = 0., pulled = synced_ * in[5][n];
            // most samples pass no edge
            for (bool edges = pulled > 0. || (phase < w) != up_ || phase + inc >= (phase < .5 ? .5 : 1.) || (up_ && phase + inc >= w);;) {
                if (!edges) {
                    phase += inc;
                    break;
                }
                if (const bool up = phase < w; up != up_)
                    up_ = up, jump(2, at, up ? high_ : -high_, 0.);
                const double edge = std::min(up_ && w < 1. ? w : 1., phase < .5 ? .5 : 1.), next = at + (edge - phase) / inc;
                if (const double stop = pulled > 0. ? pulled : 1.; next > stop) {
                    phase += (stop - at) * inc;
                    if (pulled == 0.)
                        break;
                    jump(0, stop, -2. * peak_ * phase, 0.), jump(1, stop, -2. * peak_ * std::min(phase, 1. - phase), phase > .5 ? 4. * peak_ * inc : 0.);
                    at = stop, phase = pulled = 0.;
                    continue;
                }
                at = next, phase = edge;
                if (edge == 1.)
                    phase = 0., out[3 * Factory::kRun + static_cast<size_t>(n)] = at, jump(0, at, -2. * peak_, 0.), jump(1, at, 0., 4. * peak_ * inc);
                else if (edge == .5)
                    jump(1, at, 0., -4. * peak_ * inc);
            }
            const auto now = static_cast<size_t>(pos), later = static_cast<size_t>(pos + delay_ < blep_.taps ? pos + delay_ : pos + delay_ - blep_.taps);
            const std::array<double, 3> naive{2. * peak_ * phase, 2. * peak_ * std::min(phase, 1. - phase), up_ ? high_ : 0.};
            for (size_t i = 0; i < 3; ++i)
                if (heard_[i])
                    rings_[i][later] += naive[i], out[i * Factory::kRun + static_cast<size_t>(n)] = std::exchange(rings_[i][now], 0.);
            pos = pos + 1 < blep_.taps ? pos + 1 : 0;
        }
        phase_ = phase, pos_ = pos, inc_ = inc, volts_ = volts;
    }

private:
    /// The share of a period the pulse is high: half the saw against the width summer's volts.
    double width(double mod, double wheel) const noexcept {
        return std::clamp(rWidthSum_ * (widthVolts_ - modWidth_ * mod / rModWidth_ + wheelWidth_ * wheel) / peak_, 0., 1.);
    }

    Blep blep_;
    prophet::Pot freq_, width_;
    std::array<std::vector<double>, 3> rings_;
    double hz0_ = 0., octaves_ = 1., rSum_ = 0., tune_ = 0., low_ = 0., fine_ = 0., rModFreq_ = 0., rWidthSum_ = 0., rModWidth_ = 0., rWheelFreq_ = 0., rWheelWidth_ = 0., peak_ = 0., high_ = 0., phase_ = 0., start_ = 0.;
    double freqVolts_ = 0., sumLoad_ = 1., lowVolts_ = 0., keyboard_ = 0., synced_ = 0., modFreq_ = 0., modWidth_ = 0., wheelFreq_ = 0., wheelWidth_ = 0., widthVolts_ = 0., still_ = 0.;
    double volts_ = NAN, inc_ = 0.; // the summer's last, and the cycles a sample it makes
    std::array<bool, 3> heard_{true, true, true};
    int delay_ = 0, pos_ = 0;
    bool up_ = true, syncs_ = true;
};

class Cem3310 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate"}; }
    std::vector<std::string> knobs() const override { return {"attack", "decay", "release", "sustain"}; }
    std::vector<std::string> outputs() const override { return {"env"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs_ = sampleRate;
        vt_ = prophet::vt * wdf::warmth(block["temperature"].asDouble(wdf::kNominalCelsius));
        return prophet::read(p, {{"threshold", &threshold_}, {"tau0", &tau0_}, {"target", &target_}, {"peak", &peak_}, {"supply", &supply_}, {"pot", &pot_},
                                 {"r_in", &rIn_}, {"r_shift", &rShift_}, {"shift_volts", &shift_}, {"r_ground", &rGround_}, {"r_sustain", &rSustain_},
                                 {"buffer_amps", &bufferAmps_}, {"c", &c_}})
               && tau0_ > 0. && c_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = 0., gate_ = attacking_ = false; }

    void setKnobs(const double* knob) noexcept override {
        for (size_t i = 0; i < share_.size(); ++i)
            share_[i] = share(knob[i]);
        sustain_ = prophet::Pot{supply_, pot_, 2. * rSustain_}.volts(knob[3]) / 2.;
        hold_ = -std::expm1(-1. / (tau0_ * fs_)), droop_ = bufferAmps_ / (c_ * fs_);
    }

    void step(const double* in, const double*, double* out) noexcept override {
        if (const bool on = in[0] > threshold_; on != gate_)
            attacking_ = gate_ = on;
        if (attacking_) {
            v_ += (target_ - v_) * share_[0] - droop_;
            if (v_ >= peak_)
                v_ = peak_, attacking_ = false;
        } else {
            // Past the attack Q1 charges at full rate, so the buffer's current cannot pull the output below its final level.
            const double to = gate_ ? sustain_ : 0.;
            v_ = v_ > to ? std::max(to, v_ + (to - v_) * share_[gate_ ? 1 : 2] - droop_) : v_ + (to - v_) * hold_;
        }
        out[0] = v_;
    }

private:
    /// The way to the target one sample goes: the inverted knob volts through their divider scale the current e-fold per VT,
    /// which is the data sheet's 60 mV a decade and its +3300 ppm/K.
    double share(double knob) const noexcept {
        const double gIn = 1. / (rIn_ + pot_ * knob * (1. - knob));
        const double control = (supply_ * (1. - knob) * gIn + shift_ / rShift_) / (gIn + 1. / rShift_ + 1. / rGround_);
        return -std::expm1(-std::exp(control / vt_) / (tau0_ * fs_));
    }

    double fs_ = 48000., vt_ = prophet::vt, threshold_ = 0., tau0_ = 0., target_ = 0., peak_ = 0., supply_ = 0., pot_ = 0., rIn_ = 0., rShift_ = 0., shift_ = 0., rGround_ = 0.;
    double rSustain_ = 0., sustain_ = 0., bufferAmps_ = 0., c_ = 0., hold_ = 0., droop_ = 0., v_ = 0.;
    std::array<double, 3> share_{};
    bool gate_ = false, attacking_ = false;
};

/// An OTA charging C376 towards the keyboard's volts, its bias the share of a long-tailed pair that GLIDE leaves it.
class ProphetGlide final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "gate"}; }
    std::vector<std::string> knobs() const override { return {"glide", "unison"}; }
    std::vector<std::string> outputs() const override { return {"pitch"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        fs_ = sampleRate;
        return prophet::read(block["params"], {{"base_volts", &base_}, {"tail", &tail_}, {"most", &most_}, {"c", &c_}});
    }

    void setKnobs(const double* knob) noexcept override {
        step_ = prophet::on(knob[1]) * std::min(tail_ / (1. + std::exp(base_ * knob[0] / prophet::vt)), most_) / (c_ * fs_);
        seeded_ = seeded_ && step_ > 0.;
    }

    void reset(const double* in, const double*, double* out) noexcept override { out[0] = volts_ = key_ = in[0], seeded_ = false; }

    void step(const double* in, const double*, double* out) noexcept override {
        key_ = in[0];
        const double x = (key_ - volts_) / (2. * prophet::vt);
        out[0] = volts_ = seeded_ ? volts_ + step_ * x * filters::gain(x) : key_;
        seeded_ = seeded_ || (step_ > 0. && in[1] > 1.);
    }

    /// The same charge in one go: the sinh of what is left decays exponentially.
    void skip(long long samples) noexcept override {
        constexpr double width = 2. * prophet::vt;
        volts_ = key_ - width * std::asinh(std::sinh((key_ - volts_) / width) * std::exp(-step_ / width * static_cast<double>(samples)));
    }

private:
    double fs_ = 48000., base_ = 0., tail_ = 0., most_ = 0., c_ = 1., step_ = 0., volts_ = 0., key_ = 0.;
    bool seeded_ = false; // a key has set the pitch the glide starts from
};

/// The LFO's switched waves against the pink noise by SOURCE MIX, through the mod wheel: `smooth` behind the frequency
/// summers' capacitor, `direct` for the pulse widths.
class ProphetWheel final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"saw", "tri", "square", "noise"}; }
    std::vector<std::string> knobs() const override { return {"saw", "tri", "square", "mix", "wheel"}; }
    std::vector<std::string> outputs() const override { return {"smooth", "direct"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        double tau = 0.;
        const bool read = prophet::read(p, {{"supply", &supply_}, {"pnp_is", &is_}, {"lfo_volts", &lfoVolts_}, {"r_lfo", &rLfo_}, {"r_noise", &rNoise_}, {"r_load", &rLoad_},
                                            {"noise_mean", &noiseMean_}, {"noise_gain", &noiseGain_}, {"tau", &tau}});
        share_ = -std::expm1(-1. / (tau * sampleRate));
        return read && filters::read(p["weights"], weights_, 3);
    }

    void setKnobs(const double* knob) noexcept override {
        for (size_t i = 0; i < fed_.size(); ++i)
            fed_[i] = prophet::on(knob[i]) * weights_[i];
        const double load = prophet::transport * rLoad_ * knob[4], mix = supply_ * knob[3];
        lfo_ = load * prophet::Bias{}(lfoVolts_ - mix, rLfo_, is_), noise_ = load * prophet::Bias{}(mix, rNoise_, is_);
    }

    void reset(const double*, const double*, double* out) noexcept override { pink_ = smooth_ = out[0] = out[1] = 0.; }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1, in + 2, in + 3};
        double both[2 * Factory::kRun];
        block(each, both, 1);
        out[0] = both[0], out[1] = both[Factory::kRun];
    }
    void block(const double* const* in, double* out, int samples) noexcept {
        if (lfo_ + noise_ == 0. && std::abs(smooth_) < 1e-9)
            return std::fill_n(out, 2 * Factory::kRun, 0.), void(smooth_ = 0.);
        for (int n = 0; n < samples; ++n) {
            pink_ += (noiseGain_ * (in[3][n] - noiseMean_) - pink_) * share_;
            const double direct = lfo_ * prophet::pair(fed_[0] * in[0][n] + fed_[1] * in[1][n] + fed_[2] * in[2][n]) + noise_ * prophet::pair(pink_);
            out[n] = smooth_ += (direct - smooth_) * share_, out[static_cast<int>(Factory::kRun) + n] = direct;
        }
    }

private:
    std::vector<double> weights_;
    std::array<double, 3> fed_{}; // the weights of the waves switched on
    double supply_ = 0., is_ = 0., lfoVolts_ = 0., rLfo_ = 0., rNoise_ = 0., rLoad_ = 0., noiseMean_ = 0., noiseGain_ = 0., share_ = 0.;
    double lfo_ = 0., noise_ = 0., pink_ = 0., smooth_ = 0.;
};

/// Volts at the filter's first input resistor `r_filter`.
class ProphetMixer final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"saw_a", "pulse_a", "saw_b", "tri_b", "pulse_b", "noise"}; }
    std::vector<std::string> knobs() const override { return {"osc_a", "osc_b", "saw_a", "pulse_a", "saw_b", "tri_b", "pulse_b", "noise"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        return prophet::read(p, {{"supply", &pot_.supply}, {"pot", &pot_.ohms}, {"r_amount", &pot_.load}, {"pnp_is", &is_}, {"r_filter", &rFilter_}, {"tri_offset", &triOffset_},
                                 {"noise_supply", &noiseSupply_}, {"r_noise", &rNoise_}, {"noise_mean", &noiseMean_}, {"noise_transfer", &noiseTransfer_}})
               && filters::read(p["weights"], weights_, 5);
    }

    void setKnobs(const double* knob) noexcept override {
        for (size_t osc = 0; osc < amps_.size(); ++osc)
            amps_[osc] = prophet::Bias{}(pot_.volts(knob[osc]), pot_.load, is_);
        for (size_t i = 0; i < fed_.size(); ++i)
            fed_[i] = prophet::on(knob[i + 2]) * weights_[i];
        noise_ = noiseTransfer_ * prophet::Bias{}(noiseSupply_ * knob[7], rNoise_, is_);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1, in + 2, in + 3, in + 4, in + 5};
        block(each, out, 1);
    }
    void block(const double* const* in, double* out, int samples) const noexcept {
        for (int n = 0; n < samples; ++n) {
            const double a = fed_[0] * in[0][n] + fed_[1] * in[1][n], b = fed_[2] * in[2][n] + fed_[3] * (in[3][n] - triOffset_) + fed_[4] * in[4][n];
            out[n] = rFilter_ * prophet::transport * (amps_[0] * prophet::pair(a) + amps_[1] * prophet::pair(b) + noise_ * (in[5][n] - noiseMean_));
        }
    }

private:
    prophet::Pot pot_;
    std::vector<double> weights_;
    std::array<double, 2> amps_{};
    std::array<double, 5> fed_{}; // the weights of the waves switched on
    double is_ = 0., rFilter_ = 0., triOffset_ = 0., noiseSupply_ = 0., rNoise_ = 0., noiseMean_ = 0., noiseTransfer_ = 0., noise_ = 0.;
};

/// `cutoff` in volts at one volt per octave, 0 where the filter's trimmers set its frequency.
class ProphetMod final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "env", "saw", "tri", "pulse", "wheel"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "env_amount", "mod_env", "mod_osc", "keyboard", "to_filter", "saw", "tri", "pulse", "wheel_filter"}; }
    std::vector<std::string> outputs() const override { return {"mod", "cutoff"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        return prophet::read(p, {{"supply", &supply_}, {"pot", &pot_}, {"pnp_is", &is_}, {"r_env_amount", &rEnv_}, {"r_mod_env", &rModEnv_}, {"r_mod_osc", &rModOsc_},
                                 {"env_full", &envFull_}, {"mod_env_full", &modEnvFull_}, {"r_bus", &rBus_}, {"r_sum", &rSum_}, {"r_mod_filter", &rModFilter_}, {"r_wheel", &rWheel_},
                                 {"offset", &offset_}, {"keyboard_offset", &keyboardOffset_}, {"tri_offset", &triOffset_}})
               && filters::read(p["weights"], weights_, 3);
    }

    void setKnobs(const double* knob) noexcept override {
        const auto amps = [&](size_t k, double r) { return prophet::transport * prophet::Bias{}(prophet::Pot{supply_, pot_, r}.volts(knob[k]), r, is_); };
        env_ = amps(1, rEnv_), modEnv_ = amps(2, rModEnv_), modOsc_ = amps(3, rModOsc_);
        for (size_t i = 0; i < fed_.size(); ++i)
            fed_[i] = prophet::on(knob[i + 6]) * weights_[i];
        cutoff_ = prophet::Pot{supply_, pot_, rSum_}.volts(knob[0]), wheel_ = prophet::on(knob[9]) * rSum_ / rWheel_, keyboard_ = prophet::on(knob[4]), toFilter_ = prophet::on(knob[5]);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1, in + 2, in + 3, in + 4, in + 5};
        double both[2 * Factory::kRun];
        block(each, both, 1);
        out[0] = both[0], out[1] = both[Factory::kRun];
    }
    void block(const double* const* in, double* out, int samples) const noexcept {
        double* const cutoff = out + Factory::kRun;
        for (int n = 0; n < samples; ++n) {
            const double osc = fed_[0] * in[2][n] + fed_[1] * (in[3][n] - triOffset_) + fed_[2] * in[4][n];
            const double bus = modEnv_ * std::min(in[1][n] / modEnvFull_, 1.) + modOsc_ * prophet::pair(osc);
            out[n] = std::clamp(rBus_ * bus, -prophet::rail, prophet::rail);
            cutoff[n] = offset_ + std::clamp(cutoff_ + wheel_ * in[5][n], -prophet::rail, prophet::rail) + keyboard_ * (in[0][n] + keyboardOffset_) + rSum_ * (env_ * std::min(in[1][n] / envFull_, 1.) + toFilter_ * out[n] / rModFilter_);
        }
    }

private:
    std::vector<double> weights_;
    std::array<double, 3> fed_{}; // the weights of the waves switched on
    double env_ = 0., modEnv_ = 0., modOsc_ = 0., cutoff_ = 0., wheel_ = 0., keyboard_ = 0., toFilter_ = 0.;
    double supply_ = 0., pot_ = 0., is_ = 0., rEnv_ = 0., rModEnv_ = 0., rModOsc_ = 0., envFull_ = 0., modEnvFull_ = 0., rBus_ = 0., rSum_ = 0., rModFilter_ = 0., rWheel_ = 1.;
    double offset_ = 0., keyboardOffset_ = 0., triOffset_ = 0.;
};

/// Four OTA stages with the frequency as a law, and a feedback whose clip is the resonance control's own current.
class Cem3320 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        double tau = 0., hz = 0., swing = 0.;
        if (!prophet::read(block["params"], {{"hz", &hz}, {"swing", &swing}, {"supply", &pot_.supply}, {"pot", &pot_.ohms}, {"r_control", &pot_.load},
                                             {"r_emitter", &rEmitter_}, {"r_filter", &rFilter_}, {"feedback", &feedback_}, {"gain", &gain_}, {"tau_out", &tau}})
            || !(hz > 0. && swing > 0.))
            return false;
        hz_ = std::numbers::pi * hz / sampleRate, swing_ = swing;
        loop_.settle = static_cast<float>(1. / (tau * sampleRate));
        return whistles_.load(block["params"]["whistle"]);
    }

    fast::Law<float> law(double knob) const noexcept {
        const double tail = std::max(pot_.volts(knob) / pot_.load, 1e-12), gm = feedback_ / (rEmitter_ + 2. * prophet::vt / tail);
        return {.hz = static_cast<float>(hz_), .kr = static_cast<float>(rFilter_ * gm), .limit = 1e9f, .vs = static_cast<float>(1. / swing_),
                .kVs = static_cast<float>(gm / tail), .c1 = 1.f, .open = 1.f, .rail = 1e9f};
    }
    void setKnobs(const double* knob) noexcept override { law_ = law(knob[0]), whistles_.tune(law_, knob[0]); }

    void reset(const double* in, const double*, double* out) noexcept override { rest_ = in[0], loop_ = {.settle = loop_.settle}, out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept {
        loop_.block(law_, in[1], samples, [&](int n) { return static_cast<float>(in[0][n] - rest_); },
                    [&](int n, float y, float held) { out[n] = std::clamp(gain_ * (y - held), -prophet::rail, prophet::rail); });
    }

private:
    prophet::Pot pot_;
    fast::Law<float> law_{};
    fast::Whistles whistles_;
    fast::Lean loop_;
    double hz_ = 0., swing_ = 1., rEmitter_ = 0., rFilter_ = 0., feedback_ = 0., gain_ = 0., rest_ = 0.;
};

/// The input is linear up to its diodes' whole current, `in_full` volts.
class ProphetVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "env"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }
    bool load(const wdf::json::Value& block, double) override {
        return prophet::read(block["params"], {{"in_full", &full_}, {"r_bias", &rBias_}, {"pnp_is", &is_}, {"r_out", &rOut_}, {"summer", &summer_}});
    }
    void reset(const double* in, const double*, double* out) noexcept override { gain_ = bias_(in[1], rBias_, is_), out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }
    /// The bias in straight lines over eight samples.
    void block(const double* const* in, double* out, int samples) noexcept {
        for (int from = 0, count; from < samples; from += count) {
            count = std::min(samples - from, 8);
            const double to = bias_(in[1][from + count - 1], rBias_, is_), rise = (to - gain_) / count;
            for (int n = 0; n < count; ++n) {
                const double volts = rOut_ * prophet::transport * (gain_ + (n + 1) * rise) * std::clamp(in[0][from + n] / full_, -1., 1.);
                out[from + n] = summer_ * std::clamp(volts, -prophet::rail, prophet::rail);
            }
            gain_ = to;
        }
    }

private:
    prophet::Bias bias_;
    double full_ = 1., rBias_ = 1., is_ = 0., rOut_ = 0., summer_ = 0., gain_ = 0.;
};

} // namespace livewdf::voicelite
