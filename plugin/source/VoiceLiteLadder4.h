#pragma once

// ladder4 (fit-tools/voicelite/modules/ladder4.py): per-stage-linearised one-step ZDF transistor ladder, input coupling
// highpass, fitted cutoff / output-gain / feedback maps over the knobs; the feedback is DC-coupled from the output volts.

#include "VoiceLite.h"

#include <array>
#include <cmath>
#include <numbers>

namespace livewdf::voicelite {

class Ladder4 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cutoff_cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto read = [](const wdf::json::Value& v) {
            std::vector<double> r;
            for (const auto& x : v.arrVal)
                r.push_back(x.asDouble());
            return r;
        };
        cut_ = read(p["cut_knots"]);
        res_ = read(p["res_knots_log"]);
        logFc_ = read(p["log_fc"]);
        logKr_ = read(p["log_kr"]);
        logGain_ = read(p["log_gain"]);
        offset_ = p["offset"].asDouble();
        bias_ = p["bias"].asDouble();
        const auto sat = read(p["sat"]);
        resShift_ = p["res_shift"].asDouble();
        octavesPerVolt_ = p["octaves_per_volt"].asDouble(1.);
        drive_ = p["drive"].asDouble();
        rate_ = sampleRate;
        const double k = 2. * p["in_tau_s"].asDouble() * sampleRate;
        hpB0_ = k / (1. + k);
        hpA1_ = (1. - k) / (1. + k);
        if (sat.size() != 4 || cut_.size() < 2 || res_.size() < 2 || logFc_.size() != cut_.size() || logKr_.size() != res_.size())
            return false;
        std::copy(sat.begin(), sat.end(), sat_.begin());
        return true;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        s_.fill(0.);
        d_.fill(0.);
        hpStart_ = in[0];
        hpZ_ = 0.;
        lastCut_ = lastRes_ = lastCv_ = NAN;
        maps(knob[0], knob[1], in[1]);
        out[0] = offset_;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        maps(knob[0], knob[1], in[1]);
        const double u0 = in[0] - hpStart_, hp = hpB0_ * u0 + hpZ_;
        hpZ_ = -hpB0_ * u0 - hpA1_ * hp;
        const double x = hp * drive_ + inBias_;
        std::array<double, 4> a, b;
        for (int i = 0; i < 4; ++i) {
            const double z = sat_[i] * d_[i];
            const double tn = std::abs(z) < 1e-4 ? 1. - z * z / 3. : std::tanh(z) / z;
            const double den = 1. + g_ * tn;
            a[i] = g_ * tn / den;
            b[i] = s_[i] / den;
        }
        const double A = a[0] * a[1] * a[2] * a[3];
        const double B = a[3] * a[2] * a[1] * b[0] + a[3] * a[2] * b[1] + a[3] * b[2] + b[3];
        const double y4lin = (A * x + B) / (1. + k_ * A);
        double prev = x - k_ * y4lin, p = prev;
        for (int i = 0; i < 4; ++i) {
            p = a[i] * p + b[i];
            const double v = std::tanh(sat_[i] * (prev - p)) / sat_[i];
            const double y = g_ * v + s_[i];
            s_[i] = s_[i] + 2. * g_ * v;
            d_[i] = prev - y;
            prev = y;
        }
        out[0] = gain_ * prev + offset_;
    }

private:
    void maps(double cut, double res, double cv) noexcept {
        if (cut == lastCut_ && res == lastRes_ && cv == lastCv_)
            return;
        lastCut_ = cut;
        lastRes_ = res;
        lastCv_ = cv;
        const double r = std::log(res + resShift_);
        const double fc = std::min(std::exp(table(cut_, logFc_, cut) + std::numbers::ln2 * octavesPerVolt_ * cv), 0.49 * rate_);
        g_ = std::tan(std::numbers::pi * fc / rate_);
        const double kf = std::exp(table(res_, logKr_, r));
        gain_ = std::exp(table(cut_, logGain_, cut));
        k_ = kf * gain_;
        inBias_ = bias_ - kf * offset_;
    }

    std::vector<double> cut_, res_, logFc_, logKr_, logGain_;
    std::array<double, 4> sat_{}, s_{}, d_{};
    double rate_ = 48000., resShift_ = 0., drive_ = 1., hpB0_ = 1., hpA1_ = 0., hpStart_ = 0., hpZ_ = 0.;
    double octavesPerVolt_ = 1., lastCut_ = NAN, lastRes_ = NAN, lastCv_ = NAN, g_ = 0., k_ = 0., gain_ = 1., offset_ = 0., bias_ = 0., inBias_ = 0.;
};

} // namespace livewdf::voicelite
