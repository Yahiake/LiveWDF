#pragma once

// The TR-909's own drum parts, equations from the drawing's values: `accent-env`, a capacitor a gate charges to the accent;
// `triangle-vco`, the bass drum's integrator and comparator, restarted by each strike; `triangle-bank`, the snare's and toms'
// two or three on one pitch supply; `clip-vca`, the diode wave shaper into a saturated transistor that lets a signal through
// as its base current allows.

#include "VoiceLiteDrum.h"

namespace livewdf::voicelite {

class AccentEnv final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "accent", "beside"}; } // beside: another envelope on the same base, which feeds this one once it lies lower
    std::vector<std::string> knobs() const override { return {"decay", "accent"}; }
    std::vector<std::string> outputs() const override { return {"out", "slow"}; } // slow: a second capacitor behind r_slow

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const double c = p["c"].asDouble() * sampleRate;
        perC_ = 1. / c, charge_ = 1. - std::exp(-1. / (p["r_charge"].asDouble() * c));
        threshold_ = p["threshold"].asDouble(), gain_ = p["gain"].asDouble(), limit_ = p["limit"].asDouble(), offset_ = p["offset"].asDouble();
        gLeak_ = gFixed_ = drum::conductance(p["r_leak"].asDouble()), rest_ = p["rest"].asDouble(), gBase_ = drum::conductance(p["r_base"].asDouble()), rEnd_ = p["r_end"].asDouble();
        hold_ = static_cast<int>(std::lround(p["hold_s"].asDouble() * sampleRate)), decay_.load(p["decay"]);
        gSlow_ = drum::conductance(p["r_slow"].asDouble()), perSlow_ = drum::conductance(p["c_slow"].asDouble() * sampleRate);
        gBeside_ = drum::conductance(p["r_beside"].asDouble()), sink_ = p["sink"].asDouble(), sinkGain_ = p["sink_gain"].asDouble(), shut_ = p["shut"].asBool();
        if (const double is = p["is"].asDouble(); is > 0.)
            base_.load(p["r_base"].asDouble(), is, p["n"].asDouble() * drum::vt);
        return c > 0. && charge_ > 0. && gain_ >= 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = slow_ = out[0] = out[1] = rest_, left_ = 0; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (decay_.ohms > 0. && decay_.moved(knob[0]))
            gLeak_ = gFixed_ + 1. / (rEnd_ + decay_.lower());
        if (in[0] > threshold_)
            left_ = hold_ + 1;
        if (left_ > 0)
            --left_, v_ += std::max(std::min(gain_ * in[1] * knob[1], limit_) + offset_ - v_, 0.) * charge_;
        const double onward = (v_ - slow_) * gSlow_, drives = gSlow_ > 0. ? slow_ : v_, back = std::max(std::min((in[2] - drives) * gBeside_, (vbe - drives) * gBase_), 0.);
        const double base = (base_.is > 0. ? std::max(base_.current(drives), 0.) : std::max(drives - vbe, 0.) * gBase_) - back;
        v_ -= ((v_ + sink_ + sinkGain_ * in[1] * knob[1]) * gLeak_ + (gSlow_ > 0. ? onward : base)) * perC_;
        v_ = std::max(v_, rest_);
        slow_ = shut_ && in[0] > threshold_ ? 0. : gSlow_ > 0. ? slow_ + (onward - base) * perSlow_ : v_;
        out[0] = v_, out[1] = slow_;
    }

private:
    static constexpr double vbe = .5;
    drum::Pot decay_;
    drum::Junction base_; // the base r_base feeds; without its `is` a drop of vbe stands in
    double perC_ = 0., charge_ = 0., threshold_ = 0., gain_ = 0., limit_ = 0., offset_ = 0., gLeak_ = 0., gFixed_ = 0., rest_ = 0., gBase_ = 0., rEnd_ = 0., v_ = 0.;
    double gSlow_ = 0., perSlow_ = 0., slow_ = 0., gBeside_ = 0., sink_ = 0., sinkGain_ = 0.; // the leak's far end below ground, and what the accent adds
    bool shut_ = false; // the strike's own pulse holds `slow` at ground
    int hold_ = 0, left_ = 0;
};

class TriangleVco final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "env"}; }
    std::vector<std::string> knobs() const override { return {"tune"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        rest_ = p["rest"].asDouble(), gain_ = p["gain"].asDouble(), limit_ = p["limit"].asDouble(), turn_ = p["turn"].asDouble();
        const double c = p["c"].asDouble() * sampleRate;
        slope_ = 1. / (p["r_in"].asDouble() * c), clear_ = 1. - std::exp(-1. / (p["r_reset"].asDouble() * c));
        sag_ = p["sag"].asDouble(), leakAbove_ = p["leak"].asDouble() * p["bf"].asDouble() / c, leakBelow_ = p["leak"].asDouble() * (p["br"].asDouble() + 1.) / c;
        held_ = p["r_reset"].asDouble() / p["r_in"].asDouble(), pull_ = p["r_reset"].asDouble() * p["i_reset"].asDouble();
        for (size_t i = 0; i < trim_.size(); ++i)
            trim_[i] = p["trim"].arrVal.at(i).asDouble();
        return c > 0. && slope_ > 0. && turn_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = 0., up_ = true; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double at = knob[0] * (trim_.size() - 1);
        const size_t below = std::min(static_cast<size_t>(at), trim_.size() - 2);
        const double volts = std::min(rest_ * std::lerp(trim_[below], trim_[below + 1], at - below) + gain_ * in[1], limit_);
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
    std::array<double, 5> trim_{}; // on `rest`, at Tune 0, 1/4 .. 1: what brings the tail to Accurate's pitch
    bool up_ = true;
};

class TriangleBank final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"gate", "env", "bend"}; } // bend: what the falling half gets on top
    std::vector<std::string> knobs() const override { return {"tune"}; }
    std::vector<std::string> outputs() const override { return {"out1", "out2", "out3"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto &c = p["c"].arrVal, &below = p["turn_below"].arrVal, &late = p["late_s"].arrVal;
        if (c.empty() || c.size() > perC_.size() || below.size() != c.size() || late.size() != c.size())
            return false;
        count_ = c.size();
        for (size_t i = 0; i < p["bus"].arrVal.size() && i < bus_.size(); ++i)
            bus_[i] = p["bus"].arrVal[i].asDouble();
        for (size_t i = 0; i < count_; ++i)
            perC_[i] = 1. / (c[i].asDouble() * sampleRate), below_[i] = below[i].asDouble(), late_[i] = late[i].asDouble() * sampleRate;
        tune_.load(p["tune"]), supply_ = p["supply"].asDouble(), rTop_ = p["r_top"].asDouble(), rBottom_ = p["r_bottom"].asDouble();
        rTune_ = p["r_tune"].asDouble(), gEnv_ = drum::conductance(p["r_env"].asDouble()), full_ = p["full"].asDouble(), turn_ = p["turn"].asDouble(), shared_ = p["shared"].asDouble(), sign_ = p["sign"].asDouble(1.);
        rIn_ = p["r_in"].asDouble(), held_ = p["r_reset"].asDouble() / rIn_, beta_ = p["mos_k"].asDouble(), gBack_ = p["g_back"].asDouble(), short_ = p["mos_short"].asDouble();
        return tune_.ohms > 0. && turn_ > 0. && rIn_ > 0. && beta_ > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = {}, up_.fill(true), std::fill_n(out, 3, 0.); }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (tune_.moved(knob[0])) {
            const double top = rTop_ + tune_.upper(), bottom = rBottom_ + tune_.lower(), wiper = rTune_ + top * bottom / (top + bottom);
            rest_ = supply_ * bottom / (top + bottom), lift_ = (full_ - rest_) * wiper * gEnv_ / (1. + wiper * gEnv_);
        }
        const double volts = rest_ + lift_ * in[1], falling = volts + in[2];
        // An inverter's transistor stands in series with r_in, the wider open the higher its supply.
        const double rise = volts / (rIn_ + 1. / (beta_ * (volts + falling - short_))), fall = falling / (rIn_ + 1. / (beta_ * (volts + falling - short_)));
        int low = 0;
        for (size_t i = 0; i < count_; ++i)
            low += !up_[i];
        for (size_t i = 0; i < count_; ++i) {
            double& v = v_[i];
            const double back = std::max(bus_[static_cast<size_t>(low)] - v, 0.) * gBack_, up = (rise + back) * perC_[i], down = (fall - back) * perC_[i];
            if (in[0] > 2.5) {
                up_[i] = true, v = volts * held_;
            } else if (up_[i]) {
                if (const double over = (v += up) - turn_ - up * late_[i]; over > 0.)
                    v -= over * (1. + down / up), up_[i] = false; // turned on its way through the sample
            } else if (const double over = -(v -= down) - below_[i] - (low > 1) * shared_ - down * late_[i]; over > 0.) {
                v += std::min(over, down) * (1. + up / down), up_[i] = true;
            }
            out[i] = sign_ * v;
        }
    }

private:
    drum::Pot tune_;
    std::array<double, 3> perC_{}, below_{}, late_{}, v_{};
    std::array<bool, 3> up_{};
    std::array<double, 4> bus_{}; // where the bus lies with none, one or more comparators low: beneath it a reset transistor passes gBack_ backwards
    double gBack_ = 0.;
    size_t count_ = 0;
    double supply_ = 0., rTop_ = 0., rBottom_ = 0., rTune_ = 0., gEnv_ = 0., full_ = 0., rest_ = 0., lift_ = 0., turn_ = 0., sign_ = 1.;
    double shared_ = 0.; // two comparators low at once hang on one bus and turn lower
    double rIn_ = 0., held_ = 0., beta_ = 0., short_ = 0.;
};

class ClipVca final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in1", "in2", "in3", "env", "env2", "boost", "side"}; }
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
        side_ = rShunt_ * drum::conductance(p["r_side"].asDouble());
        rBoost_ = p["r_boost"].asDouble(), gBoost_ = drum::conductance(p["r_boost_base"].asDouble()), boostBack_ = p["boost_br"].asDouble();
        is_ = p["diode_is"].asDouble(), nvt_ = p["diode_n"].asDouble() * drum::vt, amount_.load(p["amount"]);
        const double is = p["is"].asDouble();
        const double nr = p["nr"].asDouble();
        vt_ = p["nf"].asDouble() * drum::vt, back_ = nr * drum::vt, skew_ = 1. / vt_ - 1. / back_, rBase_ = p["r_base"].asDouble(), first_ = 1., forward_ = 1. / p["bf"].asDouble(), reverse_ = 1. / p["br"].asDouble();
        if (const double second = p["r_base2"].asDouble(); second > 0.)
            first_ = second / (second + rBase_), rBase_ *= first_;
        base_.load(rBase_, is * (forward_ + reverse_), vt_);
        divide(rSeries_);
        return sum_ > 0. && rShunt_ > 0. && rOut_ > 0. && is > 0.;
    }
    void reset(const double*, const double*, double* out) noexcept override { v_ = out[0] = out[1] = out[2] = 0.; }

    void step(const double* in, const double* knob, double* out) noexcept override {
        if (amount_.ohms > 0. && amount_.moved(knob[0]))
            divide(rSeries_ + amount_.lower());
        double shaped = (in[0] * g_[0] + in[1] * g_[1] + in[2] * g_[2]) * rNode_;
        // A second transistor passes more of in1 for the attack, as far as its own base current goes.
        if (const double drive = (in[5] - 1.2) * gBoost_; drive > 0.)
            shaped += std::clamp(std::copysign(std::max(std::abs(in[0]) - clamp, 0.), in[0]) / rBoost_, -drive * boostBack_, drive / forward_) * rNode_;
        if (is_ > 0.)
            shaped -= std::copysign(diode_.current(std::abs(shaped)) * rNode_, shaped);
        // Base current on both junctions; the collector sits on the divider, the emitter on the summing op-amp's ground.
        const double env = first_ * in[3] + (1. - first_) * in[4];
        const double base = std::max(base_.current(env), 0.), open = shaped * share_ + in[6] * side_;
        const double skew = (env - base * rBase_) * skew_; // NR above NF: it conducts with no volts across it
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
    static constexpr double clamp = .6;
    double first_ = 1., rBoost_ = 1., gBoost_ = 0., boostBack_ = 0., side_ = 0.; // first_: env's share of the base's drive beside env2; side: a source straight onto r_shunt
};

} // namespace livewdf::voicelite
