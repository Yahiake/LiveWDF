#pragma once

// Filter module Lites, the players of `ota4`, `ladder4`, `svf2` and `sallen-key`: one per-sample recursion in double each.

#include "VoiceLite.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <type_traits>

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

/// tanh(v)/v, 1 at 0: a saturator as a gain, taken at the last sample's value. Lambert's continued fraction to its ninth
/// term, within 1.3e-5 everywhere.
inline double gain(double v) noexcept {
    const double x = v * v;
    return x > 36. ? 1. / std::abs(v)
                   : (34459425. + x * (4729725. + x * (135135. + x * (990. + x)))) / (34459425. + x * (16216200. + x * (945945. + x * (13860. + x * 45.))));
}

/// tan(pi * hz * 2^octaves / fs), hz held between 1 and .45 fs: the exponent split and a series, the tangent by its continued
/// fraction, both within 1e-12.
inline double prewarp(double hz, double octaves, double fs) noexcept {
    const double whole = std::floor(octaves + .5), f = (octaves - whole) * std::numbers::ln2;
    double power = 1.;
    for (int n = 11; n > 0; --n)
        power = 1. + power * f * (1. / n);
    const double cycles = hz * power * std::bit_cast<double>(static_cast<std::uint64_t>(1023 + static_cast<std::int64_t>(std::clamp(whole, -900., 900.))) << 52);
    const double x = std::numbers::pi * std::clamp(cycles, 1., .45 * fs) / fs, y = x * x;
    return x * (654729075. - y * (91891800. - y * (2837835. - y * (25740. - y * 55.))))
         / (654729075. - y * (310134825. - y * (18918900. - y * (315315. - y * (1485. - y)))));
}

/// The cutoff law both filters share: knob volts plus cv through the fitted expo law, prewarped.
struct CutoffLaw {
    std::vector<double> knobKnots, kv, voltKnots, law;
    double fs = 48000., hz = 0.; // hz: the cutoff at cv 0, one octave per unit of cv, in place of the tables
    bool load(const wdf::json::Value& p, double sampleRate) {
        fs = sampleRate;
        return read(p["hz"], hz) || (read(p["cutKnots"], knobKnots, 11) && read(p["kv"], kv, 11) && read(p["lawKnots"], voltKnots, 13) &&
               read(p["law"], law, 13));
    }
    double g(double cv, double cutoff) noexcept {
        const double volts = hz > 0. ? cv : cv + knob_(cutoff, [&](double k) { return table(knobKnots, kv, k); });
        return g_(volts, [&](double v) {
            return hz > 0. ? prewarp(hz, v, fs) : prewarp(1., table(voltKnots, law, v), fs);
        });
    }

private:
    Held knob_, g_;
};
typedef float Lanes __attribute__((vector_size(16))); // four voices; SSE2 and NEON hold one in a register

/// Four TPT one-poles in a loop, the form ota4 and ladder4 share: stage i is y_i = g*(a_i*y_{i-1} -
/// b_i*y_i) + s_i with y_0 = x - k*hp(y_4); each tanh is a gain at last sample's argument, the loop solved in one step.
/// OTA: a_i = b_i/c_i of the stage's input difference; transistor ladder: a tanh per node (a_1 of the input pair).
struct Tpt4 {
    bool ladder = false;
    int passes = 1; // > 1: solve again with the gains at this sample's estimate
    double c1 = 1., vs = 1., gh = 0.;
    double s[4]{}, d[5]{}, sh = 0.;
    double kVs = 0., kLimit = 0., last = 0.; // a resonance OTA's tanh over y_4 and its output's clip; 0: a linear feedback
    double leak = 0., rail = 1e9; // an OTA's output resistance across each stage's capacitor, half a sample over its time constant; the stages' swing

    /// What a sample leaves for the next: `s`, `d`, `sh` and `last`, of one voice or of four.
    template <class T> struct State {
        T s[4], d[5], sh, last;
    };

    double step(double x, double g, double resonance) noexcept {
        State<double> now{{s[0], s[1], s[2], s[3]}, {d[0], d[1], d[2], d[3], d[4]}, sh, last};
        const double y = step<double>(now, x, g, resonance);
        std::copy_n(now.s, 4, s), std::copy_n(now.d, 5, d);
        sh = now.sh, last = now.last;
        return y;
    }

    /// Each tanh gain is held as numerator over denominator, so a stage divides once.
    template <class T> __attribute__((always_inline)) T step(State<T>& z, T x, T g, T resonance) const noexcept {
        using S = std::conditional_t<std::is_same_v<T, double>, double, float>;
        const auto of = [](double v) { return T{} + static_cast<S>(v); };
        struct Gain {
            T over, under;
        };
        const auto gain = [&](T v) {
            const T q = v * v;
            return Gain{q > S(36) ? of(1.) : S(34459425) + q * (S(4729725) + q * (S(135135) + q * (S(990) + q))),
                        q > S(36) ? (v < S(0) ? -v : v) : S(34459425) + q * (S(16216200) + q * (S(945945) + q * (S(13860) + q * S(45))))};
        };
        const T open = of(1. + leak), drive = of(c1), swing = of(1. / vs), high = of(gh), alpha = of(gh != 0. ? 1. / (1. + gh) : 1.), beta = -z.sh * alpha;
        T dn[5] = {z.d[0], z.d[1], z.d[2], z.d[3], z.d[4]}, y[4]{T{}, T{}, T{}, z.last};
        for (int pass = 0; pass < passes; ++pass) {
            T k = resonance;
            if (kVs > 0.) {
                const Gain held = gain(y[3] * of(1. / kVs));
                const T size = y[3] < S(0) ? -y[3] : y[3], over = resonance * held.over, limit = of(kLimit);
                k = (over * size > limit * held.under ? limit : over) / (over * size > limit * held.under ? size : held.under);
            }
            T N[5], D[5], G[4], H[4];
            for (int i = 0; i < 4 + ladder; ++i) {
                const Gain at = gain(dn[i]);
                N[i] = g * at.over, D[i] = at.under;
            }
            for (int i = 0; i < 4; ++i) {
                const T from = ladder ? D[i + 1] : of(1.);
                const T share = from / (ladder ? D[i] * (D[i + 1] * open + N[i + 1]) : D[i] * open + (i == 0 ? drive * N[0] : N[i]));
                G[i] = N[i] * share;
                H[i] = z.s[i] * D[i] * share;
            }
            const T A = G[0] * G[1] * G[2] * G[3];
            const T B = ((H[0] * G[1] + H[1]) * G[2] + H[2]) * G[3] + H[3];
            y[3] = (A * (x - k * beta) + B) / (S(1) + k * alpha * A);
            const T u = x - k * (alpha * y[3] + beta);
            y[0] = G[0] * u + H[0];
            y[1] = G[1] * y[0] + H[1];
            y[2] = G[2] * y[1] + H[2];
            dn[0] = (ladder ? u : u - drive * y[0]) * swing;
            for (int i = 0; i < 4; ++i)
                if (ladder)
                    dn[i + 1] = y[i] * swing;
                else if (i > 0)
                    dn[i] = (y[i - 1] - y[i]) * swing;
        }
        const T top = of(rail);
        for (int i = 0; i < 4; ++i) {
            const T held = y[i] > top ? top : y[i] < -top ? -top : y[i];
            z.s[i] = S(2) * held - z.s[i];
        }
        std::copy(dn, dn + 5, z.d);
        z.last = y[3];
        z.sh = S(2) * (high * y[3] + z.sh) * alpha - z.sh;
        return y[3];
    }
};

/// A filter on the Tpt4 loop, alone or in four voices at once: `feed` turns its inputs and knobs into the loop's x, g and k,
/// `heard` the loop's output, and the highpass state it was solved with, into its own.
template <class Filter> class OnLoop : public Module {
public:
    void step(const double* in, const double* knob, double* out) noexcept final {
        const auto [x, g, k] = own().feed(in, knob);
        const double held = loop_.sh;
        out[0] = own().heard(loop_.step(x, g, k), held);
    }

    /// `out` is null for a lane without a voice.
    static void four(Module* const* modules, const double* const* const* in, const double* const* knob, double* const* out, int from, int to) noexcept {
        Tpt4::State<Lanes> state{};
        const auto each = [&](auto&& move) {
            for (int v = 0; v < 4; ++v)
                if (out[v]) {
                    auto& loop = static_cast<Filter*>(modules[v])->loop_;
                    for (int i = 0; i < 4; ++i)
                        move(state.s[i], loop.s[i], v);
                    for (int i = 0; i < 5; ++i)
                        move(state.d[i], loop.d[i], v);
                    move(state.sh, loop.sh, v), move(state.last, loop.last, v);
                }
        };
        each([](Lanes& four, double& one, int v) { four[v] = static_cast<float>(one); });
        const Tpt4 law = static_cast<Filter*>(modules[0])->loop_;
        for (int n = from; n < to; ++n) {
            Lanes x{}, g{}, k{};
            for (int v = 0; v < 4; ++v)
                if (out[v]) {
                    const double now[] = {in[v][0][n], in[v][1][n]};
                    const auto feed = static_cast<Filter*>(modules[v])->feed(now, knob[v]);
                    x[v] = static_cast<float>(feed.x), g[v] = static_cast<float>(feed.g), k[v] = static_cast<float>(feed.k);
                }
            const Lanes held = state.sh, y = law.step<Lanes>(state, x, g, k);
            for (int v = 0; v < 4; ++v)
                if (out[v])
                    out[v][n] = static_cast<Filter*>(modules[v])->heard(y[v], held[v]);
        }
        each([](const Lanes& four, double& one, int v) { one = four[v]; });
    }

protected:
    struct Feed {
        double x, g, k;
    };
    Tpt4 loop_;

private:
    Filter& own() noexcept { return static_cast<Filter&>(*this); }
};
} // namespace filters

/// ota4: four OTA one-poles with tanh at each input, resonance from the fourth back to the first.
class Ota4 final : public filters::OnLoop<Ota4> {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        kVs_ = p["k_vs"].asDouble(), kLimit_ = p["k_limit"].asDouble(), rail_ = p["rail"].asDouble(1e9);
        if (const double tau = p["leak_s"].asDouble(); tau > 0.)
            leak_ = .5 / (tau * sampleRate);
        return law_.load(p, sampleRate) && filters::read(p["resKnots"], resKnots_, 11) && filters::read(p["k"], k_, 11) &&
               filters::read(p["vs"], vs_) && filters::read(p["gin"], gin_) && filters::read(p["c1"], c1_) &&
               filters::read(p["gout"], gout_);
    }

    void reset(const double* in, const double* knob, double* out) noexcept override {
        const double k = table(resKnots_, k_, knob[1]), x = gin_ * in[0], y4 = x / (c1_ + k);
        loop_ = {false, kVs_ > 0. ? 2 : 1, c1_, vs_, 0., {(x - k * y4) / c1_, y4, y4, y4}, {}, 0., kVs_, kLimit_, y4, leak_, rail_};
        out[0] = gout_ * y4;
    }

    Feed feed(const double* in, const double* knob) noexcept {
        return {gin_ * in[0], law_.g(in[1], knob[0]), res_(knob[1], [&](double r) { return table(resKnots_, k_, r); })};
    }
    double heard(double y, double) const noexcept { return gout_ * y; }

private:
    filters::CutoffLaw law_;
    std::vector<double> resKnots_, k_;
    double vs_ = 1., gin_ = 1., c1_ = 1., gout_ = 1., kVs_ = 0., kLimit_ = 0., leak_ = 0., rail_ = 1e9;
    Held res_;
};

/// ladder4: the transistor ladder on the Tpt4 loop, AC-coupled feedback, input coupling highpass, the Nyquist biquad after
/// the loop, k and a cents shift of the cutoff as tables over Resonance x Cutoff.
class Ladder4 final : public filters::OnLoop<Ladder4> {
public:
    std::vector<std::string> inputs() const override { return {"in", "cutoff_cv"}; }
    std::vector<std::string> knobs() const override { return {"cutoff", "resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        const auto grid = [](const wdf::json::Value& v, size_t rows, size_t cols, std::vector<double>& out) {
            out.clear();
            if (!v.isArray() || v.arrVal.size() != rows)
                return false;
            std::vector<double> row;
            for (const auto& r : v.arrVal) {
                if (!filters::read(r, row, cols))
                    return false;
                out.insert(out.end(), row.begin(), row.end());
            }
            return true;
        };
        double inTau = 0., fh = 0., c = 0., gout = 0., scale = 0., gin = 0., passes = 0.;
        if (!(p["res_knots"].isArray() && p["cut_knots"].isArray() && p["corr_knots"].isArray() &&
              filters::read(p["res_knots"], res_, p["res_knots"].arrVal.size()) && filters::read(p["cut_knots"], cut_, p["cut_knots"].arrVal.size()) &&
              filters::read(p["corr_knots"], corrKnots_, p["corr_knots"].arrVal.size()) && res_.size() >= 2 && cut_.size() >= 2 &&
              corrKnots_.size() >= 2 && grid(p["k"], res_.size(), cut_.size(), k_) && grid(p["cents"], res_.size(), cut_.size(), cents_) &&
              grid(p["corr"], corrKnots_.size(), 4, corr_) && filters::read(p["a"], a_) && filters::read(p["gamma"], gamma_) &&
              filters::read(p["cut0"], cut0_) && filters::read(p["octaves_per_volt"], octavesPerVolt_) && filters::read(p["c"], c) &&
              filters::read(p["gout"], gout) && filters::read(p["gin"], gin) && filters::read(p["scale"], scale) && filters::read(p["fh"], fh) &&
              filters::read(p["in_tau_s"], inTau) && filters::read(p["passes"], passes)))
            return false;
        loop_.passes = static_cast<int>(passes);
        rate_ = sampleRate, highest_ = std::log2(.45 * rate_);
        xGain_ = scale * gin;
        yGain_ = c * gout / scale;
        const double k = 2. * inTau * sampleRate;
        hpB0_ = k / (1. + k);
        hpA1_ = (1. - k) / (1. + k);
        loop_.gh = std::tan(std::numbers::pi * fh / sampleRate);
        return true;
    }

    void setKnobs(const double* knob) noexcept override {
        octaves_ = (a_ + gamma_ * std::log(std::max(knob[0] - cut0_, 1e-3))) * std::numbers::log2e + bilinear(cents_, knob[1], knob[0]) / 1200.;
        kNow_ = bilinear(k_, knob[1], knob[0]);
        lastCv_ = NAN;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        loop_ = {true, loop_.passes, 1., 1., loop_.gh, {}, {}, 0.};
        hpStart_ = in[0];
        hpZ_ = z1_ = z2_ = 0.;
        lastCv_ = NAN;
        out[0] = 0.;
    }

    Feed feed(const double* in, const double*) noexcept {
        if (in[1] != lastCv_)
            bend(in[1]);
        const double u0 = in[0] - hpStart_, hp = hpB0_ * u0 + hpZ_;
        hpZ_ = -hpB0_ * u0 - hpA1_ * hp;
        return {xGain_ * hp, g_, kNow_};
    }

    double heard(double y, double) noexcept {
        y *= yGain_;
        const double out = gN_ * y + z1_;
        z1_ = gN_ * b1_ * y - a1_ * out + z2_;
        z2_ = gN_ * b2_ * y - a2_ * out;
        return out;
    }

private:
    double bilinear(const std::vector<double>& t, double r, double c) const noexcept {
        const auto at = [](const std::vector<double>& knots, double x, size_t& i, double& w) {
            x = std::clamp(x, knots.front(), knots.back());
            i = std::clamp<size_t>(static_cast<size_t>(std::upper_bound(knots.begin(), knots.end(), x) - knots.begin()), 1, knots.size() - 1);
            w = (x - knots[i - 1]) / (knots[i] - knots[i - 1]);
        };
        size_t i, j;
        double w, v;
        at(res_, r, i, w);
        at(cut_, c, j, v);
        const auto row = [&](size_t ii) { return t[ii * cut_.size() + j - 1] * (1. - v) + t[ii * cut_.size() + j] * v; };
        return row(i - 1) * (1. - w) + row(i) * w;
    }

    void bend(double cv) noexcept {
        lastCv_ = cv;
        const double octaves = octaves_ + octavesPerVolt_ * cv, lf = std::min(octaves, highest_);
        g_ = filters::prewarp(1., octaves, rate_);
        const auto i = std::clamp<size_t>(static_cast<size_t>(std::ranges::upper_bound(corrKnots_, lf) - corrKnots_.begin()), 1, corrKnots_.size() - 1);
        const double w = std::clamp((lf - corrKnots_[i - 1]) / (corrKnots_[i] - corrKnots_[i - 1]), 0., 1.);
        const auto at = [&](size_t c) { return corr_[4 * (i - 1) + c] + (corr_[4 * i + c] - corr_[4 * (i - 1) + c]) * w; };
        b1_ = at(0), b2_ = at(1), a1_ = at(2), a2_ = at(3);
        gN_ = (1. + a1_ + a2_) / (1. + b1_ + b2_);
    }

    std::vector<double> res_, cut_, k_, cents_, corrKnots_, corr_;
    double rate_ = 48000., a_ = 0., gamma_ = 1., cut0_ = 0., octavesPerVolt_ = 1., xGain_ = 1., yGain_ = 1.;
    double hpB0_ = 1., hpA1_ = 0., hpStart_ = 0., hpZ_ = 0., z1_ = 0., z2_ = 0.;
    double octaves_ = 0., highest_ = 0., lastCv_ = NAN, g_ = 0., kNow_ = 0., b1_ = 0., b2_ = 0., a1_ = 0., a2_ = 0., gN_ = 1.;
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
        const double D = res_(knob[1], [&](double r) { return table(resKnots_, d_, r); }) + cd_ * (1. - filters::gain(bp_ / vd_));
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
    Held res_;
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
        const double g = law_.g(in[1], knob[0]), r = res_(knob[1], [&](double at) { return table(resKnots_, r_, at); }), x = gin_ * in[0];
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
    Held res_;
};

} // namespace livewdf::voicelite
