#pragma once

// The Prophet-5's own modules, each from the drawing's part values: `cem3340`, an oscillator with its frequency and width
// summers; `cem3310`, the envelope chip behind its control dividers; `prophet-mixer`, the two mixer OTAs; `prophet-mod`,
// the poly-mod bus and the filter's frequency summer; `cem3320`, the filter with its resonance pair on ota4's loop;
// `prophet-vca`, the final VCA into the voice summer. A switch with no label is on.

#include "VoiceLiteFilters.h"
#include "VoiceLiteOsc.h"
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
    std::vector<std::string> inputs() const override { return {"pitch", "bend", "mod"}; }
    std::vector<std::string> knobs() const override { return {"freq", "width", "keyboard", "low", "mod_freq", "mod_width"}; }
    std::vector<std::string> outputs() const override { return {"saw", "tri", "pulse"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        if (!prophet::read(p, {{"hz0", &hz0_}, {"octaves_per_volt", &octaves_}, {"supply", &freq_.supply}, {"pot", &freq_.ohms}, {"r_freq", &freq_.series},
                               {"r_sum", &rSum_}, {"tune", &tune_}, {"low_volts", &low_}, {"r_mod_freq", &rModFreq_}, {"width_supply", &width_.supply},
                               {"r_width", &width_.load}, {"r_width_sum", &rWidthSum_}, {"r_mod_width", &rModWidth_}, {"peak", &peak_}, {"pulse_high", &high_}})
            || !blep_.load(block["tables"]["blep"]))
            return false;
        width_.ohms = freq_.ohms, freq_.load = rSum_;
        hz0_ /= sampleRate;
        delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveforms wait in the ring
        for (auto& ring : rings_)
            ring.resize(static_cast<size_t>(blep_.taps));
        return delay_ == blep_.delay && delay_ < blep_.taps;
    }

    void reset(const double*, const double* knob, double* out) noexcept override {
        phase_ = 0., up_ = true, pos_ = 0;
        out[0] = peak_, out[1] = peak_ / 2., out[2] = high_ * width(knob, 0.);
        for (size_t i = 0; i < rings_.size(); ++i)
            std::ranges::fill(rings_[i], 0.), std::fill_n(rings_[i].begin(), delay_, out[i]);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        // The sources in series with the wiper push their current through the pot too.
        const double lower = freq_.ohms * knob[0], total = freq_.ohms + freq_.series, source = lower * (total - lower) / total;
        const double series = tune_ + in[1] + prophet::on(knob[3]) * low_;
        const double sum = freq_.volts(knob[0]) + series * rSum_ / (rSum_ + source) + prophet::on(knob[2]) * in[0]
                             + prophet::on(knob[4]) * in[2] * rSum_ / rModFreq_;
        const double inc = speed_(sum, [&](double volts) { return std::min(hz0_ * std::exp2(octaves_ * volts), .45); }), w = width(knob, in[2]);
        const auto jump = [&](size_t wave, double when, double height, double slope) { blep_.add(rings_[wave].data(), pos_, std::max(when, 1e-9), height, slope); };
        for (double at = 0.;;) {
            if (const bool up = phase_ < w; up != up_)
                up_ = up, jump(2, at, up ? high_ : -high_, 0.);
            const double edge = std::min(up_ && w < 1. ? w : 1., phase_ < .5 ? .5 : 1.), next = at + (edge - phase_) / inc;
            if (next > 1.) {
                phase_ += (1. - at) * inc;
                break;
            }
            at = next, phase_ = edge;
            if (edge == 1.)
                phase_ = 0., jump(0, at, -2. * peak_, 0.), jump(1, at, 0., 4. * peak_ * inc);
            else if (edge == .5)
                jump(1, at, 0., -4. * peak_ * inc);
        }
        const auto later = static_cast<size_t>((pos_ + delay_) % blep_.taps), now = static_cast<size_t>(pos_);
        rings_[0][later] += 2. * peak_ * phase_, rings_[1][later] += 2. * peak_ * std::min(phase_, 1. - phase_), rings_[2][later] += up_ ? high_ : 0.;
        for (size_t i = 0; i < rings_.size(); ++i)
            out[i] = std::exchange(rings_[i][now], 0.);
        pos_ = (pos_ + 1) % blep_.taps;
    }

private:
    /// The share of a period the pulse is high: half the saw against the width summer's volts.
    double width(const double* knob, double mod) const noexcept {
        return std::clamp(rWidthSum_ * (width_.volts(knob[1]) / width_.load - prophet::on(knob[5]) * mod / rModWidth_) / peak_, 0., 1.);
    }

    Blep blep_;
    prophet::Pot freq_, width_;
    std::array<std::vector<double>, 3> rings_;
    double hz0_ = 0., octaves_ = 1., rSum_ = 0., tune_ = 0., low_ = 0., rModFreq_ = 0., rWidthSum_ = 0., rModWidth_ = 0., peak_ = 0., high_ = 0., phase_ = 0.;
    Held speed_;
    int delay_ = 0, pos_ = 0;
    bool up_ = true;
};

class Cem3310 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate"}; }
    std::vector<std::string> knobs() const override { return {"attack", "decay", "release", "sustain"}; }
    std::vector<std::string> outputs() const override { return {"env"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs_ = sampleRate;
        return prophet::read(p, {{"threshold", &threshold_}, {"tau0", &tau0_}, {"target", &target_}, {"peak", &peak_}, {"supply", &supply_}, {"pot", &pot_},
                                 {"r_in", &rIn_}, {"r_shift", &rShift_}, {"shift_volts", &shift_}, {"r_ground", &rGround_}, {"r_sustain", &rSustain_}})
               && tau0_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = 0., gate_ = attacking_ = false, at_.fill(-1.); }

    void step(const double* in, const double* knob, double* out) noexcept override {
        for (size_t i = 0; i < at_.size(); ++i)
            if (std::exchange(at_[i], knob[i]) != knob[i])
                share_[i] = share(knob[i]);
        if (const bool on = in[0] > threshold_; on != gate_)
            attacking_ = gate_ = on;
        if (attacking_) {
            v_ += (target_ - v_) * share_[0];
            if (v_ >= peak_)
                v_ = peak_, attacking_ = false;
        } else {
            const double sustain = prophet::Pot{supply_, pot_, 2. * rSustain_}.volts(knob[3]) / 2.;
            v_ += gate_ ? (sustain - v_) * share_[1] : -v_ * share_[2];
        }
        out[0] = v_;
    }

private:
    /// The way to the target one sample goes: the inverted knob volts through their divider scale the current e-fold per VT.
    double share(double knob) const noexcept {
        const double gIn = 1. / (rIn_ + pot_ * knob * (1. - knob));
        const double control = (supply_ * (1. - knob) * gIn + shift_ / rShift_) / (gIn + 1. / rShift_ + 1. / rGround_);
        return -std::expm1(-std::exp(control / prophet::vt) / (tau0_ * fs_));
    }

    double fs_ = 48000., threshold_ = 0., tau0_ = 0., target_ = 0., peak_ = 0., supply_ = 0., pot_ = 0., rIn_ = 0., rShift_ = 0., shift_ = 0., rGround_ = 0.;
    double rSustain_ = 0., v_ = 0.;
    std::array<double, 3> at_{}, share_{};
    bool gate_ = false, attacking_ = false;
};

/// Volts at the filter's first input resistor `r_filter`.
class ProphetMixer final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"saw_a", "pulse_a", "saw_b", "tri_b", "pulse_b"}; }
    std::vector<std::string> knobs() const override { return {"osc_a", "osc_b", "saw_a", "pulse_a", "saw_b", "tri_b", "pulse_b"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        return prophet::read(p, {{"supply", &pot_.supply}, {"pot", &pot_.ohms}, {"r_amount", &pot_.load}, {"pnp_is", &is_}, {"r_filter", &rFilter_}, {"tri_offset", &triOffset_}})
               && filters::read(p["weights"], weights_, 5);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const auto fed = [&](size_t i) { return prophet::on(knob[i + 2]) * weights_[i] * (in[i] - (i == 3 ? triOffset_ : 0.)); };
        const auto ota = [&](size_t osc, double volts) {
            const double x = volts / (2. * prophet::vt);
            return bias_[osc](pot_.volts(knob[osc]), pot_.load, is_) * x * filters::gain(x);
        };
        out[0] = rFilter_ * prophet::transport * (ota(0, fed(0) + fed(1)) + ota(1, fed(2) + fed(3) + fed(4)));
    }

private:
    prophet::Pot pot_;
    std::vector<double> weights_;
    std::array<prophet::Bias, 2> bias_;
    double is_ = 0., rFilter_ = 0., triOffset_ = 0.;
};

/// `cutoff` in volts at one volt per octave, 0 where the filter's trimmers set its frequency.
class ProphetMod final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "env", "saw", "tri", "pulse"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "env_amount", "mod_env", "mod_osc", "keyboard", "to_filter", "saw", "tri", "pulse"}; }
    std::vector<std::string> outputs() const override { return {"mod", "cutoff"}; }

    bool load(const wdf::json::Value& block, double) override {
        const auto& p = block["params"];
        return prophet::read(p, {{"supply", &supply_}, {"pot", &pot_}, {"pnp_is", &is_}, {"r_env_amount", &rEnv_}, {"r_mod_env", &rModEnv_}, {"r_mod_osc", &rModOsc_},
                                 {"env_full", &envFull_}, {"mod_env_full", &modEnvFull_}, {"r_bus", &rBus_}, {"r_sum", &rSum_}, {"r_mod_filter", &rModFilter_},
                                 {"offset", &offset_}, {"keyboard_offset", &keyboardOffset_}, {"tri_offset", &triOffset_}})
               && filters::read(p["weights"], weights_, 3);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const auto amps = [&](size_t k, double r) { return prophet::transport * bias_[k - 1](prophet::Pot{supply_, pot_, r}.volts(knob[k]), r, is_); };
        const double osc = prophet::on(knob[6]) * weights_[0] * in[2] + prophet::on(knob[7]) * weights_[1] * (in[3] - triOffset_)
                           + prophet::on(knob[8]) * weights_[2] * in[4], x = osc / (2. * prophet::vt);
        const double bus = amps(2, rModEnv_) * std::min(in[1] / modEnvFull_, 1.) + amps(3, rModOsc_) * x * filters::gain(x);
        out[0] = std::clamp(rBus_ * bus, -prophet::rail, prophet::rail);
        out[1] = offset_ + prophet::Pot{supply_, pot_, rSum_}.volts(knob[0]) + prophet::on(knob[4]) * (in[0] + keyboardOffset_)
                 + rSum_ * (amps(1, rEnv_) * std::min(in[1] / envFull_, 1.) + prophet::on(knob[5]) * out[0] / rModFilter_);
    }

private:
    std::vector<double> weights_;
    std::array<prophet::Bias, 3> bias_; // of the env amount, mod env and mod osc knobs
    double supply_ = 0., pot_ = 0., is_ = 0., rEnv_ = 0., rModEnv_ = 0., rModOsc_ = 0., envFull_ = 0., modEnvFull_ = 0., rBus_ = 0., rSum_ = 0., rModFilter_ = 0.;
    double offset_ = 0., keyboardOffset_ = 0., triOffset_ = 0.;
};

/// ota4's loop with the frequency as a law instead of a table, and a feedback whose clip is the resonance control's own
/// current.
class Cem3320 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        double tau = 0.;
        if (!prophet::read(block["params"], {{"hz", &hz_}, {"swing", &loop_.vs}, {"supply", &pot_.supply}, {"pot", &pot_.ohms}, {"r_control", &pot_.load},
                                             {"r_emitter", &rEmitter_}, {"r_filter", &rFilter_}, {"feedback", &feedback_}, {"gain", &gain_}, {"tau_out", &tau}}))
            return false;
        fs_ = sampleRate;
        loop_.gh = std::tan(1. / (2. * tau * sampleRate));
        return hz_ > 0. && loop_.vs > 0.;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        loop_ = {false, 1, 1., loop_.vs, loop_.gh, {in[0], in[0], in[0], in[0]}, {}, in[0]};
        heard_ = out[0] = 0.;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double tail = std::max(pot_.volts(knob[0]) / pot_.load, 1e-12), gm = feedback_ / (rEmitter_ + 2. * prophet::vt / tail);
        const double g = g_(in[1], [&](double cv) { return std::tan(std::numbers::pi * std::clamp(hz_ * std::exp2(cv), 1., .45 * fs_) / fs_); }), held = loop_.sh;
        heard_ = (loop_.step(in[0], g, rFilter_ * gm * filters::gain(gm * heard_ / tail)) - held) / (1. + loop_.gh);
        out[0] = std::clamp(gain_ * heard_, -prophet::rail, prophet::rail);
    }

private:
    filters::Tpt4 loop_;
    Held g_;
    prophet::Pot pot_;
    double fs_ = 48000., hz_ = 0., rEmitter_ = 0., rFilter_ = 0., feedback_ = 0., gain_ = 0., heard_ = 0.;
};

/// The input is linear up to its diodes' whole current, `in_full` volts.
class ProphetVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "env"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }
    bool load(const wdf::json::Value& block, double) override {
        return prophet::read(block["params"], {{"in_full", &full_}, {"r_bias", &rBias_}, {"pnp_is", &is_}, {"r_out", &rOut_}, {"summer", &summer_}});
    }
    void reset(const double*, const double*, double* out) noexcept override { out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double volts = rOut_ * prophet::transport * bias_(in[1], rBias_, is_) * std::clamp(in[0] / full_, -1., 1.);
        out[0] = summer_ * std::clamp(volts, -prophet::rail, prophet::rail);
    }

private:
    prophet::Bias bias_;
    double full_ = 1., rBias_ = 1., is_ = 0., rOut_ = 0., summer_ = 0.;
};

} // namespace livewdf::voicelite
