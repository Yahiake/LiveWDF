#pragma once

// ladder4 (fit-tools/voicelite/modules/ladder4.py): per-stage-linearised one-step ZDF transistor ladder whose stages are
// analog-matched one-poles (Full's filter is an analog response sampled without warping), a lead-lag after the loop,
// input coupling highpass, fitted cutoff / feedback / gain maps, and an output offset table of Full's DC levels.

#include "VoiceLite.h"

#include <algorithm>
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
        res_ = read(p["res_knots_log"]);
        const std::array<std::pair<const char*, std::vector<double>*>, 6> tables{
            {{"a", &a_}, {"gamma", &gamma_}, {"kr", &kr_}, {"delta", &delta_}, {"c", &c_}, {"eps", &eps_}}};
        for (const auto& [name, values] : tables) {
            *values = read(p[name]);
            if (values->size() != res_.size())
                return false;
        }
        offsetCut_ = read(p["offset_cut"]);
        offsetRes_ = read(p["offset_res"]);
        offset_.clear();
        for (const auto& row : p["offset"].arrVal)
            offset_.push_back(read(row));
        const auto sat = read(p["sat"]);
        cut0_ = p["cut0"].asDouble();
        resShift_ = p["res_shift"].asDouble();
        drive_ = p["drive"].asDouble();
        fpRatio_ = p["fp_ratio"].asDouble();
        fzRatio_ = p["fz_ratio"].asDouble();
        octavesPerVolt_ = p["octaves_per_volt"].asDouble(1.);
        rate_ = sampleRate;
        const double k = 2. * p["in_tau_s"].asDouble() * sampleRate;
        hpB0_ = k / (1. + k);
        hpA1_ = (1. - k) / (1. + k);
        if (sat.size() != 4 || res_.size() < 2 || offset_.size() != offsetCut_.size() || offsetCut_.size() < 2 || offsetRes_.size() < 2)
            return false;
        for (const auto& row : offset_)
            if (row.size() != offsetRes_.size())
                return false;
        std::copy(sat.begin(), sat.end(), sat_.begin());
        return true;
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        s_.fill(0.);
        d_.fill(0.);
        u1_ = v1_ = w1_ = 0.;
        hpStart_ = in[0];
        hpZ_ = 0.;
        lastCut_ = lastRes_ = lastCv_ = NAN;
        maps(knob[0], knob[1], in[1]);
        out[0] = offsetNow_;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        maps(knob[0], knob[1], in[1]);
        const double u0 = in[0] - hpStart_, hp = hpB0_ * u0 + hpZ_;
        hpZ_ = -hpB0_ * u0 - hpA1_ * hp;
        const double x = hp * drive_;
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
            s_[i] = y + c1_ * v;
            d_[i] = prev - y;
            prev = y;
        }
        const double v = kp_ * (prev + bp_ * u1_) + pp_ * v1_;
        const double w = (v - pz_ * v1_) / kz_ - bz_ * w1_;
        u1_ = prev, v1_ = v, w1_ = w;
        out[0] = gain_ * w + offsetNow_;
    }

private:
    struct Matched {
        double k, b, p;
    };
    Matched matched(double fc) const noexcept {
        const double wc = 2. * std::numbers::pi * fc, p = std::exp(-wc / rate_);
        const double an = 1. / std::sqrt(1. + std::pow(std::numbers::pi * rate_ / wc, 2.));
        const double k = ((1. - p) + an * (1. + p)) / 2.;
        return {k, ((1. - p) - an * (1. + p)) / (2. * k), p};
    }

    double offsetAt(double cut, double res) const noexcept {
        const auto locate = [](const std::vector<double>& knots, double x, size_t& i, double& w) {
            x = std::clamp(x, knots.front(), knots.back());
            i = std::clamp<size_t>(static_cast<size_t>(std::upper_bound(knots.begin(), knots.end(), x) - knots.begin()), 1, knots.size() - 1);
            w = (x - knots[i - 1]) / (knots[i] - knots[i - 1]);
        };
        size_t i, j;
        double wi, wj;
        locate(offsetCut_, cut, i, wi);
        locate(offsetRes_, res, j, wj);
        const auto row = [&](size_t r) { return offset_[r][j - 1] * (1. - wj) + offset_[r][j] * wj; };
        return row(i - 1) * (1. - wi) + row(i) * wi;
    }

    void maps(double cut, double res, double cv) noexcept {
        if (cut == lastCut_ && res == lastRes_ && cv == lastCv_)
            return;
        lastCut_ = cut;
        lastRes_ = res;
        lastCv_ = cv;
        const double r = std::log(res + resShift_), l = std::log(std::max(cut - cut0_, 1e-3));
        const auto at = [&](const std::vector<double>& t) { return table(res_, t, r); };
        const double fc = std::min(std::exp(at(a_) + at(gamma_) * l + std::numbers::ln2 * octavesPerVolt_ * cv), 4. * rate_);
        k_ = std::exp(at(kr_) + at(delta_) * l);
        gain_ = std::exp(at(c_) + at(eps_) * l) / drive_;
        const auto stage = matched(fc), lead = matched(fc * fpRatio_), lag = matched(fc * fzRatio_);
        g_ = stage.k / (1. - stage.k);
        c1_ = g_ * stage.b;
        kp_ = lead.k, bp_ = lead.b, pp_ = lead.p;
        kz_ = lag.k, bz_ = lag.b, pz_ = lag.p;
        offsetNow_ = offsetAt(cut, res);
    }

    std::vector<double> res_, a_, gamma_, kr_, delta_, c_, eps_, offsetCut_, offsetRes_;
    std::vector<std::vector<double>> offset_;
    std::array<double, 4> sat_{}, s_{}, d_{};
    double rate_ = 48000., cut0_ = 0., resShift_ = 0., drive_ = 1., fpRatio_ = 1., fzRatio_ = 1., octavesPerVolt_ = 1.;
    double hpB0_ = 1., hpA1_ = 0., hpStart_ = 0., hpZ_ = 0., u1_ = 0., v1_ = 0., w1_ = 0.;
    double lastCut_ = NAN, lastRes_ = NAN, lastCv_ = NAN, g_ = 0., c1_ = 0., k_ = 0., gain_ = 1., offsetNow_ = 0.;
    double kp_ = 1., bp_ = 0., pp_ = 0., kz_ = 1., bz_ = 0., pz_ = 0.;
};

} // namespace livewdf::voicelite
