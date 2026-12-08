#pragma once

// Filter module Lites (research/synth-module-lite-contract.md), the players of fit-tools/voicelite/modules/ota4.py and
// svf2.py: the same per-sample recursion in double, so a profile plays as torch fitted it.

#include "VoiceLite.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf::voicelite {

namespace filters {
inline bool read(const wdf::json::Value& v, std::vector<double>& out, size_t size) {
    if (!v.isArray() || v.arrVal.size() != size)
        return false;
    out.clear();
    for (const auto& x : v.arrVal) {
        if (!x.isNumber())
            return false;
        out.push_back(x.asDouble());
    }
    return true;
}

inline bool read(const wdf::json::Value& v, double& out) {
    if (!v.isNumber())
        return false;
    out = v.asDouble();
    return true;
}

/// tanh(v)/v, 1 at 0: a saturator as a gain, taken at the last sample's value
inline double gain(double v) noexcept { return std::abs(v) < 1e-6 ? 1. : std::tanh(v) / v; }

/// The cutoff law both filters share: knob volts plus cv through the fitted expo law, prewarped.
struct CutoffLaw {
    std::vector<double> knobKnots, kv, voltKnots, law;
    double fs = 48000.;
    bool load(const wdf::json::Value& p, double sampleRate) {
        fs = sampleRate;
        return read(p["cutKnots"], knobKnots, 11) && read(p["kv"], kv, 11) && read(p["lawKnots"], voltKnots, 13) &&
               read(p["law"], law, 13);
    }
    double g(double cv, double cutoff) const noexcept {
        const double fc = std::clamp(std::exp2(table(voltKnots, law, table(knobKnots, kv, cutoff) + cv)), 1., 0.45 * fs);
        return std::tan(std::numbers::pi * fc / fs);
    }
};
} // namespace filters

/// ota4: four OTA one-poles with tanh at each input, resonance from the fourth back to the first.
class Ota4 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        return law_.load(p, sampleRate) && filters::read(p["resKnots"], resKnots_, 11) && filters::read(p["k"], k_, 11) &&
               filters::read(p["vs"], vs_) && filters::read(p["gin"], gin_) && filters::read(p["c1"], c1_) &&
               filters::read(p["gout"], gout_);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        const double k = table(resKnots_, k_, knob[1]), x = gin_ * in[0], y4 = x / (c1_ + k);
        s_[0] = (x - k * y4) / c1_;
        s_[1] = s_[2] = s_[3] = y4;
        d_[0] = d_[1] = d_[2] = d_[3] = 0.;
        out[0] = gout_ * y4;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double g = law_.g(in[1], knob[0]), k = table(resKnots_, k_, knob[1]);
        double G[4], S[4];
        for (int i = 0; i < 4; ++i) {
            const double gt = g * filters::gain(d_[i]), c = i == 0 ? c1_ : 1.;
            G[i] = gt / (1. + gt * c);
            S[i] = s_[i] / (1. + gt * c);
        }
        const double A = G[0] * G[1] * G[2] * G[3];
        const double B = ((S[0] * G[1] + S[1]) * G[2] + S[2]) * G[3] + S[3];
        const double x = gin_ * in[0], y4 = (A * x + B) / (1. + k * A);
        double u = x - k * y4, y[4];
        for (int i = 0; i < 3; ++i) {
            y[i] = G[i] * u + S[i];
            u = y[i];
        }
        y[3] = y4;
        double prev = x - k * y4;
        for (int i = 0; i < 4; ++i) {
            s_[i] = 2. * y[i] - s_[i];
            d_[i] = (prev - (i == 0 ? c1_ : 1.) * y[i]) / vs_;
            prev = y[i];
        }
        out[0] = gout_ * y4;
    }

private:
    filters::CutoffLaw law_;
    std::vector<double> resKnots_, k_;
    double vs_ = 1., gin_ = 1., c1_ = 1., gout_ = 1.;
    double s_[4]{}, d_[4]{};
};

/// svf2: TPT state-variable filter with tanh at both integrator inputs and the diode-limited band-pass damping.
class Svf2 final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out", "bp", "hp"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        return law_.load(p, sampleRate) && filters::read(p["resKnots"], resKnots_, 11) && filters::read(p["d"], d_, 11) &&
               filters::read(p["a"], a_) && filters::read(p["vs"], vs_) && filters::read(p["cd"], cd_) && filters::read(p["vd"], vd_);
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        s1_ = hp_ = bp_ = 0.;
        s2_ = -a_ * in[0];
        out[0] = s2_;
        out[1] = out[2] = 0.;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double g = law_.g(in[1], knob[0]);
        const double g1 = g * filters::gain(hp_ / vs_), g2 = g * filters::gain(bp_ / vs_);
        const double D = table(resKnots_, d_, knob[1]) + cd_ * (1. - filters::gain(bp_ / vd_));
        hp_ = -(a_ * in[0] + s2_ + (g2 + D) * s1_) / (1. + g1 * (g2 + D));
        bp_ = g1 * hp_ + s1_;
        const double lp = g2 * bp_ + s2_;
        s1_ = 2. * bp_ - s1_;
        s2_ = 2. * lp - s2_;
        out[0] = lp;
        out[1] = bp_;
        out[2] = hp_;
    }

private:
    filters::CutoffLaw law_;
    std::vector<double> resKnots_, d_;
    double a_ = 0.45, vs_ = 23., cd_ = 0., vd_ = 1.;
    double s1_ = 0., s2_ = 0., hp_ = 0., bp_ = 0.;
};

/// sallen-key: TPT Sallen-Key low-pass, tanh at both OTA inputs, diode-limited feedback into the first capacitor.
class SallenKey final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        return law_.load(p, sampleRate) && filters::read(p["resKnots"], resKnots_, 11) && filters::read(p["r"], r_, 11) &&
               filters::read(p["kl"], kl_) && filters::read(p["kn"], kn_) && filters::read(p["vd"], vd_) &&
               filters::read(p["vs"], vs_) && filters::read(p["gin"], gin_);
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        s1_ = d1_ = d2_ = y_ = 0.;
        s2_ = gin_ * in[0];
        out[0] = s2_;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double g = law_.g(in[1], knob[0]), r = table(resKnots_, r_, knob[1]), x = gin_ * in[0];
        const double g1 = g * filters::gain(d1_), g2 = g * filters::gain(d2_);
        const double kf = r * (kl_ + kn_ * filters::gain(kn_ * r * y_ / vd_));
        const double y = (g2 * (g1 * x + s1_) + s2_ * (1. + g1)) / ((1. + g1) * (1. + g2) - g2 * kf);
        const double v1 = (g1 * x + s1_ + kf * y) / (1. + g1);
        s1_ = 2. * (v1 - kf * y) - s1_;
        s2_ = 2. * y - s2_;
        d1_ = (x - v1) / vs_;
        d2_ = (v1 - y) / vs_;
        y_ = y;
        out[0] = y;
    }

private:
    filters::CutoffLaw law_;
    std::vector<double> resKnots_, r_;
    double kl_ = 1., kn_ = 1.5, vd_ = 0.6, vs_ = 6.3, gin_ = 1.;
    double s1_ = 0., s2_ = 0., d1_ = 0., d2_ = 0., y_ = 0.;
};

/// diode-ladder: four coupled rung capacitors, diode-pair branches as tanh gains, input pair tanh, high-passed feedback.
class DiodeLadder final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        double fbhp = 0., outhp = 0.;
        const bool ok = law_.load(p, sampleRate) && filters::read(p["resKnots"], resKnots_, 11) && filters::read(p["k"], k_, 11) &&
                        filters::read(p["c1"], c1_) && filters::read(p["vin"], vin_) && filters::read(p["vs"], vs_) &&
                        filters::read(p["gin"], gin_) && filters::read(p["gout"], gout_) && filters::read(p["fbhp"], fbhp) &&
                        filters::read(p["outhp"], outhp);
        gf_ = std::tan(std::numbers::pi / sampleRate) * fbhp;
        go_ = std::tan(std::numbers::pi * outhp / sampleRate);
        return ok;
    }

    void reset(const double*, const double*, double* out) noexcept override {
        for (double* a : {s_, d_, hp_})
            std::fill(a, a + 5, 0.);
        out[0] = 0.;
    }

    void step(const double* in, const double* knob, double* out) noexcept override {
        const double g = law_.g(in[1], knob[0]), k = table(resKnots_, k_, knob[1]), x = gin_ * in[0];
        const double c[4] = {c1_, 1., 1., 1.};
        double w[4], di[4], lo[3], cs[4], e[4] = {g * filters::gain(d_[4]), 0., 0., 0.}, p[4], q[4];
        for (int i = 0; i < 4; ++i) {
            w[i] = g * filters::gain(d_[i]);
            cs[i] = c[i] * s_[i];
        }
        di[0] = c[0] + w[0];
        for (int i = 1; i < 4; ++i)
            di[i] = c[i] + w[i - 1] + w[i];
        for (int i = 0; i < 3; ++i)
            lo[i] = -w[i];
        thomas(lo, di, cs, p);
        thomas(lo, di, e, q);
        const double a = 1. / (1. + gf_), b = -hp_[0] / (1. + gf_);
        const double v4 = (p[3] + q[3] * (x - k * b)) / (1. + q[3] * k * a);
        const double fb = a * v4 + b, u = x - k * fb;
        double v[4];
        for (int i = 0; i < 4; ++i) {
            v[i] = p[i] + q[i] * u;
            s_[i] = 2. * v[i] - s_[i];
        }
        hp_[0] = 2. * (gf_ * fb + hp_[0]) - hp_[0];
        const double yo = (v[3] - hp_[1]) / (1. + go_);
        hp_[1] = 2. * (go_ * yo + hp_[1]) - hp_[1];
        for (int i = 0; i < 3; ++i)
            d_[i] = (v[i] - v[i + 1]) / vs_;
        d_[3] = v[3] / vs_;
        d_[4] = u / vin_;
        out[0] = gout_ * yo;
    }

private:
    /// symmetric tridiagonal solve: sub/super-diagonal `lo`, diagonal `di`
    static void thomas(const double* lo, const double* di, const double* rhs, double* x) noexcept {
        double c[3], d[4];
        c[0] = lo[0] / di[0];
        d[0] = rhs[0] / di[0];
        for (int i = 1; i < 4; ++i) {
            const double m = di[i] - lo[i - 1] * c[i - 1];
            if (i < 3)
                c[i] = lo[i] / m;
            d[i] = (rhs[i] - lo[i - 1] * d[i - 1]) / m;
        }
        x[3] = d[3];
        for (int i = 2; i >= 0; --i)
            x[i] = d[i] - c[i] * x[i + 1];
    }

    filters::CutoffLaw law_;
    std::vector<double> resKnots_, k_;
    double c1_ = 0.545, vin_ = 0.05, vs_ = 0.05, gin_ = 0.01, gout_ = 50., gf_ = 0., go_ = 0.;
    double s_[5]{}, d_[5]{}, hp_[5]{};
};

} // namespace livewdf::voicelite
