#pragma once

// The TR-909's own drum parts, equations from the drawing's values: `accent-env`, a capacitor a gate charges to the accent;
// `triangle-vco`, the bass drum's integrator and comparator, restarted by each strike; `clip-vca`, the diode wave shaper
// into a saturated transistor that lets a signal through as its base current allows.

#include "VoiceLiteDrum.h"

namespace livewdf::voicelite {

class AccentEnv final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "accent"}; }
    std::vector<std::string> knobs() const override { return {"decay", "accent"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double c = p["c"].asDouble() * sampleRate;
        perC_ = 1. / c, charge_ = 1. - std::exp(-1. / (p["r_charge"].asDouble() * c));
        threshold_ = p["threshold"].asDouble(), gain_ = p["gain"].asDouble(), limit_ = p["limit"].asDouble(), offset_ = p["offset"].asDouble();
        gLeak_ = gFixed_ = drum::conductance(p["r_leak"].asDouble()), rest_ = p["rest"].asDouble(), gBase_ = drum::conductance(p["r_base"].asDouble()), rEnd_ = p["r_end"].asDouble();
        hold_ = static_cast<int>(std::lround(p["hold_s"].asDouble() * sampleRate)), decay_.load(p["decay"]);
        return c > 0. && charge_ > 0. && gain_ >= 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = rest_, left_ = 0; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (decay_.ohms > 0. && decay_.moved(knob[0]))
            gLeak_ = gFixed_ + 1. / (rEnd_ + decay_.lower());
        if (in[0] > threshold_)
            left_ = hold_ + 1;
        if (left_ > 0)
            --left_, v_ += std::max(std::min(gain_ * in[1] * knob[1], limit_) + offset_ - v_, 0.) * charge_;
        v_ -= (v_ * gLeak_ + std::max(v_ - vbe, 0.) * gBase_) * perC_;
        out[0] = v_;
    }

private:
    static constexpr double vbe = .5;
    drum::Pot decay_;
    double perC_ = 0., charge_ = 0., threshold_ = 0., gain_ = 0., limit_ = 0., offset_ = 0., gLeak_ = 0., gFixed_ = 0., rest_ = 0., gBase_ = 0., rEnd_ = 0., v_ = 0.;
    int hold_ = 0, left_ = 0;
};

class TriangleVco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "env"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rest_ = p["rest"].asDouble(), gain_ = p["gain"].asDouble(), limit_ = p["limit"].asDouble(), turn_ = p["turn"].asDouble();
        const double c = p["c"].asDouble() * sampleRate;
        slope_ = 1. / (p["r_in"].asDouble() * c), clear_ = 1. - std::exp(-1. / (p["r_reset"].asDouble() * c));
        sag_ = p["sag"].asDouble(), leakAbove_ = p["leak"].asDouble() * p["bf"].asDouble() / c, leakBelow_ = p["leak"].asDouble() * (p["br"].asDouble() + 1.) / c;
        held_ = p["r_reset"].asDouble() / p["r_in"].asDouble(), pull_ = p["r_reset"].asDouble() * p["i_reset"].asDouble();
        return c > 0. && slope_ > 0. && turn_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = 0., up_ = true; }

    void step(const double* in, const double*, double* out) noexcept override {
        const double volts = std::min(rest_ + gain_ * in[1], limit_);
        if (in[0] > 2.5) {
            up_ = true, v_ += (volts * held_ - pull_ - v_) * clear_;
        } else if (v_ += (up_ ? volts * slope_ - (v_ > 0. ? leakAbove_ : -leakBelow_) : (sag_ - volts) * slope_); std::abs(v_) > turn_ && (v_ > 0.) == up_) {
            v_ = std::copysign(2. * turn_, v_) - v_, up_ = !up_; // turned back on its way through the sample
        }
        out[0] = v_;
    }

private:
    double rest_ = 0., gain_ = 0., limit_ = 0., turn_ = 0., slope_ = 0., clear_ = 0., held_ = 0., pull_ = 0., v_ = 0.;
    double sag_ = 0., leakAbove_ = 0., leakBelow_ = 0.; // the inverter's saturated transistor; the reset transistor's gain on D12's leakage
    bool up_ = true;
};

class ClipVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in1", "in2", "in3", "env"}; }
    std::vector<std::string> knobs() const override { return {"amount"}; }
    std::vector<std::string> outputs() const override { return {"out", "shaped", "source"}; } // out: volts across r_out; source: siemens at the emitter

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto& r = p["r"].arrVal;
        if (r.size() != g_.size() || sampleRate <= 0.)
            return false;
        for (size_t i = 0; i < r.size(); ++i)
            sum_ += g_[i] = drum::conductance(r[i].asDouble());
        rSeries_ = p["r_series"].asDouble(), rShunt_ = p["r_shunt"].asDouble(), rOut_ = p["r_out"].asDouble();
        is_ = p["diode_is"].asDouble(), nvt_ = p["diode_n"].asDouble() * drum::vt, amount_.load(p["amount"]);
        const double is = p["is"].asDouble();
        const double nr = p["nr"].asDouble();
        vt_ = p["nf"].asDouble() * drum::vt, back_ = nr * drum::vt, skew_ = 1. / vt_ - 1. / back_, rBase_ = p["r_base"].asDouble(), forward_ = 1. / p["bf"].asDouble(), reverse_ = 1. / p["br"].asDouble();
        base_.load(rBase_, is * (forward_ + reverse_), vt_);
        divide(rSeries_);
        return sum_ > 0. && rShunt_ > 0. && rOut_ > 0. && is > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = out[1] = out[2] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (amount_.ohms > 0. && amount_.moved(knob[0]))
            divide(rSeries_ + amount_.lower());
        double shaped = (in[0] * g_[0] + in[1] * g_[1] + in[2] * g_[2]) * rNode_;
        if (is_ > 0.)
            shaped -= std::copysign(diode_.current(std::abs(shaped)) * rNode_, shaped);
        // Base current on both junctions; the collector sits on the divider, the emitter on the summing op-amp's ground.
        const double base = std::max(base_.current(in[3]), 0.), open = shaped * share_;
        const double skew = (in[3] - base * rBase_) * skew_; // NR above NF: it conducts with no volts across it
        double current = 0., source = 0.;
        for (int k = 0; k < 4 && base > 1e-12; ++k) {
            const double across = std::exp(-v_ / back_ - skew), on = base / (forward_ + reverse_ * across);
            const double into = on * (1. - across * (1. + reverse_)), slope = on * across * (1. + reverse_ + (1. - across * (1. + reverse_)) * reverse_ / (forward_ + reverse_ * across)) / back_;
            const double move = std::clamp((v_ - open + rCollector_ * into) / (1. + rCollector_ * slope), -.05, .05);
            v_ -= move, current = on * (1. - across + forward_) - slope * move, source = slope / (1. + rCollector_ * slope);
            if (std::abs(move) < 1e-4) // the slope takes the current the rest of the way
                break;
        }
        out[0] = current * rOut_, out[1] = shaped, out[2] = source;
    }

private:
    void divide(double series) {
        const double onward = 1. / (series + rShunt_);
        rNode_ = 1. / (sum_ + onward), share_ = rShunt_ * onward, rCollector_ = rShunt_ * (1. - share_);
        if (is_ > 0.)
            diode_.load(rNode_, is_, nvt_);
    }
    drum::Pot amount_;
    drum::Junction diode_, base_;
    std::array<double, 3> g_{};
    double sum_ = 0., rSeries_ = 0., rShunt_ = 0., rOut_ = 0., is_ = 0., nvt_ = 0., vt_ = 0., back_ = 0., skew_ = 0., rBase_ = 0., forward_ = 0., reverse_ = 0.;
    double rNode_ = 0., share_ = 0., rCollector_ = 0., v_ = 0.;
};

} // namespace livewdf::voicelite
