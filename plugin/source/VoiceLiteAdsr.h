#pragma once

// adsr (fit-tools/voicelite/modules/adsr.py): closed-form RC segments, attack toward a target, release toward zero, the
// gate seen `delay` samples late.

#include "VoiceLite.h"

#include <array>
#include <cmath>

namespace livewdf::voicelite {

class Adsr final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate"}; }
    std::vector<std::string> outputs() const override { return {"env"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        target_ = p["attack_target"].asDouble();
        threshold_ = p["threshold"].asDouble();
        delay_ = p["delay"].asInt();
        attack_ = 1. - std::exp(-1. / (p["attack_s"].asDouble() * sampleRate));
        release_ = 1. - std::exp(-1. / (p["release_s"].asDouble() * sampleRate));
        return delay_ >= 0 && delay_ < kDelay && attack_ > 0. && release_ > 0.;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        gates_.fill(false);
        at_ = 0;
        v_ = 0.;
        out[0] = 0.;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        gates_[(at_ + delay_) % kDelay] = in[0] > threshold_;
        const bool high = gates_[at_ % kDelay];
        at_ = (at_ + 1) % kDelay;
        v_ += high ? (target_ - v_) * attack_ : -v_ * release_;
        out[0] = v_;
    }

private:
    static constexpr int kDelay = 8;
    std::array<bool, kDelay> gates_{};
    double target_ = 0., threshold_ = 0., attack_ = 0., release_ = 0., v_ = 0.;
    int delay_ = 0, at_ = 0;
};

} // namespace livewdf::voicelite
