#pragma once

// The Oberheim SEM's own modules, each from the drawing's part values: `sync-vco`, a sawtooth core with its pulse comparator,
// panel modulation and hard sync; `ads`, the one-capacitor envelope whose release is its decay; `sem-mixer`, the
// centre-detented mixer and filter modulation pots; `sem-select`, the Mode pot and the Band-pass and VCA switches.

#include "VoiceLiteOsc.h"

#include <array>

namespace livewdf::voicelite {

namespace sem {
/// ENV | EXT | LFO at 0, 0.5 and 1; nothing is patched into EXT.
inline double source(double position, double env, double lfo) noexcept { return position < .25 ? env : position > .75 ? lfo : 0.; }

/// A panel pot with its centre tap grounded, `half` ohms a side: amps per volt into a virtual ground.
struct CentreTap {
    double half = 25e3;
    static double turned(double position) noexcept { return std::abs(2. * position - 1.); }
    /// The volts on the track's end, taken off the wiper through `series`.
    double fromEnd(double position, double series) const noexcept {
        const double x = turned(position);
        return x / (series + half * x * (1. - x));
    }
    /// The volts behind `rs` on the wiper, taken off the track's end through `series`.
    double fromWiper(double position, double rs, double series) const noexcept {
        const double x = turned(position), tap = half * x, leg = half * (1. - x) + series, z = tap * leg / (tap + leg);
        return z / (rs + z) / leg;
    }
};
} // namespace sem

/// Its `sync` output is the fraction of the sample its core reset at, 0 for none, which the synced core reads in the same sample.
class SyncVco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pitch", "bend", "env", "lfo", "sync"}; }
    std::vector<std::string> knobs() const override { return {"freq", "width", "mod", "source", "sync"}; }
    std::vector<std::string> outputs() const override { return {"saw", "pulse", "sync"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rate_ = sampleRate;
        for (auto [key, to] : {std::pair{"hz0", &hz0_}, {"supply", &supply_}, {"pot", &pot_}, {"r_sum", &rSum_}, {"r_freq", &rFreq_},
                               {"r_width", &rWidth_}, {"init_width", &initWidth_}, {"r_source", &rSource_}, {"r_fm", &rFm_},
                               {"r_pwm", &rPwm_}, {"saw_low", &low_}, {"saw_span", &span_}, {"pulse_high", &high_}})
            *to = p[key].asDouble();
        for (auto [key, to] : {std::pair{"volts", &volts_}, {"cents", &cents_}})
            for (const auto& x : p[key].arrVal)
                to->push_back(x.asDouble());
        if (!blep_.load(block["tables"]["blep"]) || volts_.size() < 2 || volts_.size() != cents_.size() || !(hz0_ > 0. && span_ > 0. && rSource_ > 0.))
            return false;
        delay_ = static_cast<int>(blep_.delay); // whole samples: the naive waveform waits in the ring
        saw_.resize(static_cast<size_t>(blep_.taps)), pulse_.resize(saw_.size());
        return delay_ == blep_.delay && delay_ < blep_.taps;
    }

    void setKnobs(const double* knob) noexcept override {
        tuned_ = rSum_ * supply_ * knob[0] / (rFreq_ + pot_ * knob[0] * (1. - knob[0]));
        width_ = (initWidth_ + rSum_ * supply_ * (1. - knob[1]) / (rWidth_ + pot_ * knob[1] * (1. - knob[1])) - low_) / span_;
        fm_ = knob[2] < .5 ? rSum_ * tap_.fromWiper(knob[2], rSource_, rFm_) : 0.;
        pwm_ = knob[2] > .5 ? rSum_ * tap_.fromWiper(knob[2], rSource_, rPwm_) / span_ : 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        phase_ = 0., up_ = true, pos_ = 0;
        out[0] = low_ + span_ / 2., out[1] = high_ * std::clamp(width_, 0., 1.), out[2] = 0.;
        std::ranges::fill(saw_, 0.), std::ranges::fill(pulse_, 0.);
        std::fill_n(saw_.begin(), delay_, out[0]), std::fill_n(pulse_.begin(), delay_, out[1]);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double source = sem::source(knob[3], in[2], in[3]);
        const double octaves = in[0] + in[1] + tuned_ + fm_ * source;
        const double inc = speed_(octaves, [&](double o) { return std::min(hz0_ * std::exp2(o + table(volts_, cents_, o) / 1200.) / rate_, .45); });
        // the share of a period the pulse is high: where the ramp crosses the Pulse Width volts
        const double w = std::clamp(width_ - pwm_ * source, 0., 1.);
        double at = 0., sync = knob[4] > .5 ? in[4] : 0., wrapped = 0.;
        const auto jump = [&](std::vector<double>& ring, double volts) { blep_.add(ring.data(), pos_, std::max(at, 1e-9), volts, 0.); };
        for (;;) {
            if (const bool up = phase_ < w; up != up_)
                up_ = up, jump(pulse_, up ? high_ : -high_);
            const double edge = up_ && w < 1. ? w : 1., next = at + (edge - phase_) / inc;
            if (sync > 0. && sync <= std::min(next, 1.)) {
                phase_ += (sync - at) * inc, at = std::exchange(sync, 0.);
                jump(saw_, -span_ * std::exchange(phase_, 0.));
            } else if (next > 1.) {
                phase_ += (1. - at) * inc;
                break;
            } else {
                at = next, phase_ = edge;
                if (edge == 1.)
                    jump(saw_, -span_), phase_ = 0., wrapped = std::max(at, 1e-9);
            }
        }
        const auto later = static_cast<size_t>((pos_ + delay_) % blep_.taps), now = static_cast<size_t>(pos_);
        saw_[later] += low_ + span_ * phase_, pulse_[later] += up_ ? high_ : 0.;
        out[0] = std::exchange(saw_[now], 0.), out[1] = std::exchange(pulse_[now], 0.), out[2] = wrapped;
        pos_ = (pos_ + 1) % blep_.taps;
    }

private:
    Blep blep_;
    sem::CentreTap tap_;
    std::vector<double> volts_, cents_, saw_, pulse_;
    double rate_ = 48000., hz0_ = 0., supply_ = 0., pot_ = 0., rSum_ = 0., rFreq_ = 0., rWidth_ = 0., initWidth_ = 0., rSource_ = 0., rFm_ = 0.;
    double rPwm_ = 0., low_ = 0., span_ = 0., high_ = 0., phase_ = 0., tuned_ = 0., width_ = 0., fm_ = 0., pwm_ = 0.;
    Held speed_;
    int delay_ = 0, pos_ = 0;
    bool up_ = true;
};

class Ads final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate"}; }
    std::vector<std::string> knobs() const override { return {"attack", "decay", "sustain"}; }
    std::vector<std::string> outputs() const override { return {"env"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        for (auto [key, to] : {std::pair{"threshold", &threshold_}, {"c", &c_}, {"r_time", &rTime_}, {"r_attack", &rAttack_}, {"target", &target_},
                               {"peak", &peak_}, {"supply", &supply_}, {"r_gate", &rGate_}, {"pot", &pot_}, {"r_top", &rTop_}, {"r_bottom", &rBottom_}})
            *to = p[key].asDouble();
        c_ *= sampleRate;
        return c_ > 0. && rTime_ > 0. && rBottom_ > 0. && target_ > peak_;
    }

    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = 0., gate_ = attacking_ = false; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (const bool on = in[0] > threshold_; on != gate_)
            attacking_ = gate_ = on;
        const auto charge = [&](double volts, double ohms) { v_ -= (volts - v_) * std::expm1(-1. / (ohms * c_)); };
        const auto time = [&](double position) { return rTime_ * std::max(position, 1e-4); };
        if (attacking_) {
            charge(target_, rAttack_ + time(knob[0]));
            if (v_ >= peak_)
                v_ = peak_, attacking_ = false;
        } else {
            // the Sustain pot hangs on the buffered gate, loaded by the follower's divider, so gate off decays to 0
            const double lower = pot_ * knob[2], load = rTop_ + rBottom_, wiper = lower * load / (lower + load);
            charge(gate_ ? supply_ * wiper / (rGate_ + pot_ - lower + wiper) * rBottom_ / load : 0., time(knob[1]));
        }
        out[0] = v_;
    }

private:
    double threshold_ = 0., c_ = 0., rTime_ = 0., rAttack_ = 0., target_ = 0., peak_ = 0., supply_ = 0., rGate_ = 0., pot_ = 0., rTop_ = 0., rBottom_ = 0.;
    double v_ = 0.;
    bool gate_ = false, attacking_ = false;
};

class SemMixer final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"saw1", "pulse1", "saw2", "pulse2", "ext", "env", "lfo"}; }
    std::vector<std::string> knobs() const override { return {"mix1", "mix2", "mix3", "mod", "source"}; }
    std::vector<std::string> outputs() const override { return {"out", "cv"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rMix_ = p["r_mix"].asDouble(), rSum_ = p["r_sum"].asDouble(), rMod_ = p["r_mod"].asDouble();
        leak_ = -std::expm1(-1. / (p["c_mix"].asDouble() * rMix_ * sampleRate));
        return rMix_ > 0. && rMod_ > 0. && leak_ > 0.;
    }

    void setKnobs(const double* knob) noexcept override {
        for (size_t i = 0; i < share_.size(); ++i)
            share_[i] = rMix_ * tap_.fromEnd(knob[i], rMix_);
        swing_ = std::copysign(rSum_ * tap_.fromEnd(knob[3], rMod_), knob[3] - .5);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        std::copy_n(in, dc_.size(), dc_.begin());
        step(in, knob, out);
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        for (size_t i = 0; i < dc_.size(); ++i)
            dc_[i] += (in[i] - dc_[i]) * leak_;
        out[0] = 0.;
        for (size_t vco = 0; vco < 2; ++vco) {
            const size_t i = 2 * vco + (knob[vco] > .5);
            out[0] += (in[i] - dc_[i]) * share_[vco];
        }
        out[0] += (in[4] - dc_[4]) * share_[2]; // both ways, as EXT 1 and 2 hear the same
        out[1] = swing_ * sem::source(knob[4], in[5], in[6]);
    }

private:
    sem::CentreTap tap_;
    std::array<double, 5> dc_{};
    std::array<double, 3> share_{};
    double swing_ = 0., rMix_ = 0., rSum_ = 0., rMod_ = 0., leak_ = 0.;
};

class SemSelect final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"lp", "hp", "bp", "env"}; }
    std::vector<std::string> knobs() const override { return {"mode", "band_pass", "vca"}; }
    std::vector<std::string> outputs() const override { return {"out", "cv"}; }
    bool load(const wdf::json::Value& block, double) override { return (on_ = block["params"]["vca_on"].asDouble()) > 0.; }
    void reset(const double* in, const double* knob, double* out) noexcept override { step(in, knob, out); }
    void step(const double* in, const double* knob, double* out) noexcept override {
        out[0] = knob[1] > .5 ? in[2] : in[0] + knob[0] * (in[1] - in[0]);
        out[1] = knob[2] > .5 ? on_ : in[3];
    }

private:
    double on_ = 0.;
};

} // namespace livewdf::voicelite
