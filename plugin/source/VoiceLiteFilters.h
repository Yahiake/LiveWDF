#pragma once

// Filter module Lites, the players of `ota4`, `ladder4`, `svf2` and `sallen-key`: one per-sample recursion in double each.

#include "VoiceLite.h"

#include <algorithm>
#include <array>
#include <cmath>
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
            return std::tan(std::numbers::pi * std::clamp(hz > 0. ? hz * std::exp2(v) : std::exp2(table(voltKnots, law, v)), 1., 0.45 * fs) / fs);
        });
    }

private:
    Held knob_, g_;
};
#ifdef __GNUC__ // MSVC has no vector types; there each voice plays its filter alone
#define LIVEWDF_INLINE __attribute__((always_inline))
typedef double Lanes __attribute__((vector_size(16))); // two voices, in one SSE2 or NEON register
#else
#define LIVEWDF_INLINE
#endif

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

    /// What a sample leaves for the next: `s`, `d`, `sh` and `last`, of one voice or of two.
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
    template <class T> LIVEWDF_INLINE T step(State<T>& z, T x, T g, T resonance) const noexcept {
        const auto of = [](double v) { return T{} + v; };
        struct Gain {
            T over, under;
        };
        const auto gain = [&](T v) {
            const T q = v * v;
            return Gain{q > 36. ? of(1.) : 34459425. + q * (4729725. + q * (135135. + q * (990. + q))),
                        q > 36. ? (v < 0. ? -v : v) : 34459425. + q * (16216200. + q * (945945. + q * (13860. + q * 45.)))};
        };
        const T open = of(1. + leak), drive = of(c1), swing = of(1. / vs), high = of(gh), alpha = of(gh != 0. ? 1. / (1. + gh) : 1.), beta = -z.sh * alpha;
        T dn[5] = {z.d[0], z.d[1], z.d[2], z.d[3], z.d[4]}, y[4]{T{}, T{}, T{}, z.last};
        for (int pass = 0; pass < passes; ++pass) {
            T k = resonance;
            if (kVs > 0.) {
                const Gain held = gain(y[3] * of(1. / kVs));
                const T size = y[3] < 0. ? -y[3] : y[3], over = resonance * held.over, limit = of(kLimit);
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
            y[3] = (A * (x - k * beta) + B) / (1. + k * alpha * A);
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
            z.s[i] = 2. * held - z.s[i];
        }
        std::copy(dn, dn + 5, z.d);
        z.last = y[3];
        z.sh = 2. * (high * y[3] + z.sh) * alpha - z.sh;
        return y[3];
    }
};

/// A filter on the Tpt4 loop, alone or in two voices at once: `feed` turns its inputs and knobs into the loop's x, g and k,
/// `heard` the loop's output, and the highpass state it was solved with, into its own.
template <class Filter> class OnLoop : public Module {
public:
    void step(const double* in, const double* knob, double* out) noexcept final {
        const auto [x, g, k] = own().feed(in, knob);
        const double held = loop_.sh;
        out[0] = own().heard(loop_.step(x, g, k), held);
    }

#ifdef __GNUC__
    static void two(const std::array<Module*, 2>& modules, const std::array<const double* const*, 2>& in, const std::array<const double*, 2>& knob, const std::array<double*, 2>& out, int samples) noexcept {
        const std::array<Filter*, 2> own{static_cast<Filter*>(modules[0]), static_cast<Filter*>(modules[1])};
        Tpt4::State<Lanes> z;
        const auto each = [&](auto&& move) {
            for (int v = 0; v < 2; ++v) {
                auto& loop = own[static_cast<size_t>(v)]->loop_;
                for (int i = 0; i < 4; ++i)
                    move(z.s[i], loop.s[i], v);
                for (int i = 0; i < 5; ++i)
                    move(z.d[i], loop.d[i], v);
                move(z.sh, loop.sh, v), move(z.last, loop.last, v);
            }
        };
        each([](Lanes& pair, double& one, int v) { pair[v] = one; });
        const Tpt4 law = own[0]->loop_;
        for (int n = 0; n < samples; ++n) {
            const auto feed = [&](size_t v) {
                const double now[] = {in[v][0][n], in[v][1][n]};
                return own[v]->feed(now, knob[v]);
            };
            const auto a = feed(0), b = feed(1);
            const Lanes held = z.sh, y = law.step<Lanes>(z, Lanes{a.x, b.x}, Lanes{a.g, b.g}, Lanes{a.k, b.k});
            out[0][n] = own[0]->heard(y[0], held[0]), out[1][n] = own[1]->heard(y[1], held[1]);
        }
        each([](const Lanes& pair, double& one, int v) { one = pair[v]; });
    }
#endif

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
        for (int i = 0; i < 4; ++i) {
            corrCol_[i].resize(corrKnots_.size());
            for (size_t n = 0; n < corrKnots_.size(); ++n)
                corrCol_[i][n] = corr_[4 * n + i];
        }
        rate_ = sampleRate;
        xGain_ = scale * gin;
        yGain_ = c * gout / scale;
        const double k = 2. * inTau * sampleRate;
        hpB0_ = k / (1. + k);
        hpA1_ = (1. - k) / (1. + k);
        loop_.gh = std::tan(std::numbers::pi * fh / sampleRate);
        return true;
    }

    void reset(const double* in, const double*, double* out) noexcept override {
        loop_ = {true, loop_.passes, 1., 1., loop_.gh, {}, {}, 0.};
        hpStart_ = in[0];
        hpZ_ = z1_ = z2_ = 0.;
        lastCut_ = lastRes_ = lastCv_ = NAN;
        out[0] = 0.;
    }

    Feed feed(const double* in, const double* knob) noexcept {
        if (knob[0] != lastCut_ || knob[1] != lastRes_ || in[1] != lastCv_)
            maps(knob[0], knob[1], in[1]);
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

    bool settles() const noexcept override { return kNow_ < 4.; } // four equal poles ring for ever from here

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

    void maps(double cut, double res, double cv) noexcept {
        lastCut_ = cut;
        lastRes_ = res;
        lastCv_ = cv;
        const double l = std::log(std::max(cut - cut0_, 1e-3));
        const double fc = std::min(std::exp(a_ + gamma_ * l + std::numbers::ln2 * (octavesPerVolt_ * cv + bilinear(cents_, res, cut) / 1200.)),
                                   0.45 * rate_);
        g_ = std::tan(std::numbers::pi * fc / rate_);
        kNow_ = bilinear(k_, res, cut);
        const double lf = std::log2(fc);
        b1_ = table(corrKnots_, corrCol_[0], lf);
        b2_ = table(corrKnots_, corrCol_[1], lf);
        a1_ = table(corrKnots_, corrCol_[2], lf);
        a2_ = table(corrKnots_, corrCol_[3], lf);
        gN_ = (1. + a1_ + a2_) / (1. + b1_ + b2_);
    }

    std::vector<double> res_, cut_, k_, cents_, corrKnots_, corr_;
    std::array<std::vector<double>, 4> corrCol_;
    double rate_ = 48000., a_ = 0., gamma_ = 1., cut0_ = 0., octavesPerVolt_ = 1., xGain_ = 1., yGain_ = 1.;
    double hpB0_ = 1., hpA1_ = 0., hpStart_ = 0., hpZ_ = 0., z1_ = 0., z2_ = 0.;
    double lastCut_ = NAN, lastRes_ = NAN, lastCv_ = NAN, g_ = 0., kNow_ = 0., b1_ = 0., b2_ = 0., a1_ = 0., a2_ = 0., gN_ = 1.;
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

    void setKnobs(const double* knob) noexcept override { cutoff_ = knob[0], damp_ = table(resKnots_, d_, knob[1]); }

    void reset(const double* in, const double*, double* out) noexcept override {
        s1_ = hp_ = bp_ = 0., g_ = law_.g(in[1], cutoff_);
        s2_ = -a_ * in[0];
        out[0] = s2_;
        out[1] = out[2] = 0.;
    }

    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        play(each, out, 1, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept { play(in, out, Factory::kRun, samples); }

private:
    /// The cutoff in straight lines over eight samples, the outputs `stride` apart.
    void play(const double* const* in, double* out, size_t stride, int samples) noexcept {
        const double swing = 1. / vs_, bent = 1. / vd_;
        double s1 = s1_, s2 = s2_, hp = hp_, bp = bp_, g = g_; // on the stack: the core need not wait for memory between samples
        for (int from = 0, count; from < samples; from += count) {
            count = std::min(samples - from, 8);
            const double to = law_.g(in[1][from + count - 1], cutoff_), rise = (to - g) / count;
            for (int n = from; n < from + count; ++n) {
                g += rise;
                const double g1 = g * filters::gain(hp * swing), g2 = g * filters::gain(bp * swing);
                const double loss = g2 + damp_ + cd_ * (1. - filters::gain(bp * bent));
                hp = -(a_ * in[0][n] + s2 + loss * s1) / (1. + g1 * loss);
                bp = g1 * hp + s1;
                const double lp = g2 * bp + s2;
                s1 = 2. * bp - s1, s2 = 2. * lp - s2;
                double* const at = out + n;
                at[0] = lp, at[stride] = bp, at[2 * stride] = hp;
            }
            g = to;
        }
        s1_ = s1, s2_ = s2, hp_ = hp, bp_ = bp, g_ = g;
    }

    filters::CutoffLaw law_;
    std::vector<double> resKnots_, d_;
    double a_ = 0.45, vs_ = 23., cd_ = 0., vd_ = 1.;
    double s1_ = 0., s2_ = 0., hp_ = 0., bp_ = 0., cutoff_ = 0., damp_ = 0., g_ = 0.;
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
