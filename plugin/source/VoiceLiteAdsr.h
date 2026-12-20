#pragma once

// adsr: closed-form RC segments, attack toward a target, release toward zero, the
// gate seen `delay` samples late.

#include "VoiceLite.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace livewdf::voicelite {

class Adsr final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "velocity"}; }
    std::vector<std::string> knobs() const override { return {"vel_to_level", "attack", "release"}; }
    std::vector<std::string> outputs() const override { return {"env"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        target_ = p["attack_target"].asDouble();
        threshold_ = p["threshold"].asDouble();
        delay_ = p["delay"].asInt();
        attackS_ = p["attack_s"].asDouble();
        releaseS_ = p["release_s"].asDouble();
        // The log taper's midpoint (~0.01) sets the pot's range: at 0 the time is taperMid× the fitted, at 1 it is 1/taperMid×.
        attackTaperMid_ = p["attack_taperMid"].asDouble(0.01);
        releaseTaperMid_ = p["release_taperMid"].asDouble(0.01);
        sampleRate_ = sampleRate;
        velVolts_ = p["vel_volts"].asDouble(3.8);
        vbe_ = p["vbe"].asDouble(1e9);
        return delay_ >= 0 && delay_ < kDelay && attackS_ > 0. && releaseS_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        gates_.fill(false);
        at_ = 0;
        v_ = 0.;
        out[0] = 0.;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        gates_[(at_ + delay_) % kDelay] = in[0] > threshold_;
        const bool high = gates_[at_ % kDelay];
        at_ = (at_ + 1) % kDelay;
        // knob[1] = attack (0..1), knob[2] = release (0..1): log-taper scaling matching the full engine's varres.
        // At 0.5 the fitted times play as fitted; the range is taperMid×..1/taperMid× (about 100:1 each way).
        const double attackScale = std::pow(attackTaperMid_, 1.0 - 2.0 * knob[1]);
        const double releaseScale = std::pow(releaseTaperMid_, 1.0 - 2.0 * knob[2]);
        const double a = 1. - std::exp(-1. / (attackS_ * attackScale * sampleRate_));
        const double r = 1. - std::exp(-1. / (releaseS_ * releaseScale * sampleRate_));
        v_ += high ? (target_ - v_) * a : -v_ * r;
        v_ = std::min(v_, velVolts_ * (1. - knob[0] * (1. - in[1])) + vbe_);
        out[0] = v_;
    }

private:
    static constexpr int kDelay = 8;
    std::array<bool, kDelay> gates_{};
    double target_ = 0., threshold_ = 0., v_ = 0., velVolts_ = 3.8, vbe_ = 1e9;
    double attackS_ = 0., releaseS_ = 0., attackTaperMid_ = 0.01, releaseTaperMid_ = 0.01, sampleRate_ = 1.;
    int delay_ = 0, at_ = 0;
};

} // namespace livewdf::voicelite
