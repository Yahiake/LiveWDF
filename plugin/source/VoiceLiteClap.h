#pragma once

// `clap-vca`: the TR-808 hand clap's comparators, which strike a capacitor again and again while a window is open, and the
// transistor pair and VCA it steers. Equations from the drawing's values; the names in step() are the drawing's.

#include "VoiceLiteDrum.h"

namespace livewdf::voicelite {

class ClapVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"pulse", "in", "accent"}; }
    std::vector<std::string> knobs() const override { return {"accent"}; }
    std::vector<std::string> outputs() const override { return {"out", "tail"}; } // tail: the bias of the amplifier that plays on after the bursts

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto per = [&](const char* ohms, const char* farads) { return 1. / (p[ohms].asDouble() * p[farads].asDouble() * sampleRate); };
        window_ = per("r_window", "c_window"), rise_ = per("r_rise", "c_saw"), leak_ = per("r_leak", "c_saw"), drain_ = per("r_drain", "c_saw");
        fall_ = 1. - std::exp(-per("r_fall", "c_saw")), sense_ = per("r_sense", "c_sense"), kick_ = static_cast<int>(std::lround(p["kick_s"].asDouble() * sampleRate));
        tailLeak_ = per("r_tail", "c_tail"), feed_ = per("r_feed", "c_first"), first_ = per("r_bias", "c_first"), second_ = per("r_bias", "c_second");
        offset_ = p["offset"].asDouble(), steer_ = p["steer"].asDouble(), share_ = p["share"].asDouble();
        rTailBase_ = p["r_tail_base"].asDouble(), rSawBase_ = p["r_saw_base"].asDouble(), rPair_ = p["r_pair"].asDouble(), gain_ = p["gain"].asDouble(), bf_ = p["bf"].asDouble(), plus_ = p["plus"].asDouble(15.), lift_ = p["lift"].asDouble(), limit_ = p["limit"].asDouble(plus_), switched_ = p["switched"].asBool(), nvt_ = p["nf"].asDouble() * drum::vt;
        return window_ > 0. && rise_ > 0. && leak_ > 0. && bf_ > 0. && nvt_ > 0. && rPair_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override {
        w_ = open, saw_ = sensed_ = supply * leak_ / (leak_ + drain_), held_ = low, tail_ = firstC_ = secondC_ = rest, current_ = out[0] = 0., out[1] = secondC_ - emitter, left_ = 0, was_ = false;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        // The strike empties the window capacitor; until it has climbed back to -5 V the sawtooth runs.
        w_ = in[0] > 2. ? supply : w_ + (open - w_) * window_;
        const bool runs = w_ < -5.;
        if (was_ && !runs)
            left_ = kick_; // the closing window's edge reaches the discharge transistor through its capacitor
        was_ = runs;
        const bool empties = sensed_ > (runs ? turn : 0.);
        if (const double to = empties ? high : low; to != held_)
            sensed_ += to - held_, held_ = to;
        saw_ += runs ? std::max(-diode - saw_, 0.) * rise_ : (supply - saw_) * leak_;
        saw_ -= saw_ * drain_;
        if (empties || left_ > 0)
            left_ -= left_ > 0, saw_ += (supply - saw_) * fall_;
        sensed_ += (saw_ - sensed_) * sense_;

        const double struck = in[0] - 2. * vbe + .15;
        tail_ = std::max(tail_ - (tail_ - rest) * tailLeak_, struck);
        const double before = firstC_;
        firstC_ = std::max(firstC_ + (tail_ - firstC_) * feed_ - (firstC_ - secondC_) * first_, struck);
        secondC_ += (before - secondC_ - std::max(secondC_ - tailOn, 0.)) * second_;

        // The pair shares one current; each base also carries its transistor's own share of it.
        const double tailBase = offset_ + steer_ * tail_, sawBase = share_ * (switched_ && (empties || left_ > 0) ? supply : saw_), total = (std::min(plus_ + lift_ * in[2] * knob[0], limit_) - vbe - std::min(tailBase, sawBase)) / rPair_;
        const double apart = tailBase + (total - current_) / bf_ * rTailBase_ - sawBase - current_ / bf_ * rSawBase_, on = 1. / (1. + std::exp(-apart / nvt_));
        current_ += (total * on - current_) / (1. + total * on * (1. - on) / nvt_ * (rTailBase_ + rSawBase_) / bf_);
        out[0] = gain_ * current_ * in[1], out[1] = secondC_ - emitter;
    }

private:
    static constexpr double supply = -15., open = .5, turn = -10.01, high = -1.88, low = -14.86, diode = .52, vbe = .6, rest = -.312, emitter = -.479, tailOn = .13;
    double window_ = 0., rise_ = 0., leak_ = 0., drain_ = 0., fall_ = 0., sense_ = 0., tailLeak_ = 0., feed_ = 0., first_ = 0., second_ = 0.;
    double offset_ = 0., steer_ = 0., share_ = 0., rTailBase_ = 0., rSawBase_ = 0., rPair_ = 0., gain_ = 0., bf_ = 0., nvt_ = 0.;
    double plus_ = 0., lift_ = 0., limit_ = 0.; // the pair's supply, the 909's rising with the accent
    double w_ = open, saw_ = 0., sensed_ = 0., held_ = low, tail_ = 0., firstC_ = 0., secondC_ = 0., current_ = 0.;
    int kick_ = 0, left_ = 0;
    bool was_ = false, switched_ = false; // switched_: the pair hears the discharge transistor, not the capacitor behind its resistor
};

} // namespace livewdf::voicelite
