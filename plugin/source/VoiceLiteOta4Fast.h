#pragma once

// The `ota4-fast` module Lite: ota4's four OTA stages and resonance OTA in single precision, up to four voices side by side. Each
// tanh is a gain at an argument carried on from the last two samples, so one pass does what takes ota4 two, and the numbers are
// tuned against Full in this arithmetic.

#include "VoiceLiteFilters.h"

#include <bit>
#include <tuple>

namespace livewdf::voicelite {

namespace fast {
#ifdef __GNUC__
typedef float F4 __attribute__((vector_size(16)));
inline F4 least(F4 a, float b) noexcept { return a < b ? a : F4{} + b; }
#else
struct F4 {
    float v[4];
    float operator[](int i) const noexcept { return v[i]; }
    template <class Op> static F4 each(Op&& op) noexcept { return {op(0), op(1), op(2), op(3)}; }
    friend F4 operator+(F4 a, F4 b) noexcept { return each([&](int i) { return a[i] + b[i]; }); }
    friend F4 operator-(F4 a, F4 b) noexcept { return each([&](int i) { return a[i] - b[i]; }); }
    friend F4 operator*(F4 a, F4 b) noexcept { return each([&](int i) { return a[i] * b[i]; }); }
    friend F4 operator/(F4 a, F4 b) noexcept { return each([&](int i) { return a[i] / b[i]; }); }
    friend F4 operator+(float a, F4 b) noexcept { return F4{a, a, a, a} + b; }
    friend F4 operator*(float a, F4 b) noexcept { return F4{a, a, a, a} * b; }
    friend F4 operator/(float a, F4 b) noexcept { return F4{a, a, a, a} / b; }
};
inline F4 least(F4 a, float b) noexcept { return F4::each([&](int i) { return std::min(a[i], b); }); }
#endif

template <class T> inline LIVEWDF_INLINE T exp2(T x) noexcept {
    x = x < -20.f ? T{} - 20.f : x > 20.f ? T{} + 20.f : x;
    const auto parts = [&](auto whole) {
        T f;
        if constexpr (std::is_same_v<T, float>)
            f = x - static_cast<float>(whole);
#ifdef __GNUC__
        else
            f = x - __builtin_convertvector(whole, T);
#endif
        const T series = 1.f + f * (.693147181f + f * (.240226507f + f * (.0555041087f + f * (.00961812911f + f * (.00133335581f + f * .000154035304f)))));
        return series * std::bit_cast<T>((whole + 127) << 23);
    };
    if constexpr (std::is_same_v<T, float>)
        return parts(static_cast<int>(x + 20.5f) - 20);
#ifdef __GNUC__
    else {
        typedef int Whole __attribute__((vector_size(sizeof(T))));
        return parts(__builtin_convertvector(x + 20.5f, Whole) - 20);
    }
#endif
}

/// tan(x) up to 1.42.
template <class T> inline LIVEWDF_INLINE T tan(T x) noexcept {
    const T y = x * x;
    return x * (10395.f - y * (1260.f - y * 21.f)) / (10395.f - y * (4725.f - y * (210.f - y)));
}

/// What the knobs and the tuning set, one lane per voice.
template <class T> struct Law {
    T hz{}, gr{}, ga{}, gb{}, kr{}, kg{}, limit{}, vs{}, kVs{}, c1{}, open{}, rail{}, lead{}, kLead{}, top = T{} + 1.41f;
};

template <class T> struct State {
    T s[4], d[4], was[4], y4, y4Was;
};

template <class T> struct Gain {
    T over, under;
};
template <class T> inline LIVEWDF_INLINE Gain<T> gain(T v) noexcept {
    const T q = v * v;
    return {q > 36.f ? T{} + 1.f : 34459425.f + q * (4729725.f + q * (135135.f + q * (990.f + q))),
            q > 36.f ? (v < 0.f ? -v : v) : 34459425.f + q * (16216200.f + q * (945945.f + q * (13860.f + q * 45.f)))};
}

/// The stages' g at `cv`, and in `most` that before its correction, which k follows too.
template <class T> inline LIVEWDF_INLINE T swept(const Law<T>& law, T cv, T& most) noexcept {
    T g = law.hz * exp2(cv);
    g = tan(g > law.top ? law.top : g);
    most = g > 3.f ? T{} + 3.f : g;
    return g * (law.gr + most * (law.ga + most * law.gb));
}

/// Where the fitted g turns back down, as an argument of its tan: opening the cutoff must not close it.
inline float peak(const Law<float>& law) noexcept {
    const float root = law.ga * law.ga - 3.f * law.gr * law.gb;
    return root > 0.f && std::sqrt(root) > law.ga ? std::min(law.top, std::atan(law.gr / (std::sqrt(root) - law.ga))) : law.top;
}

/// One sample: `hz` is over the sample rate, times pi; `vs` and `kVs` are one over the volts.
template <class T> inline LIVEWDF_INLINE T step(const Law<T>& law, State<T>& z, T x, T cv) noexcept {
    T most;
    const T g = swept(law, cv, most);
    const T from = z.y4 + law.kLead * (z.y4 - z.y4Was), size = from < 0.f ? -from : from;
    const auto held = gain(from * law.kVs);
    const T over = (law.kr + law.kg * most) * held.over;
    const auto clips = over * size > law.limit * held.under;
    const T k = (clips ? law.limit : over) / (clips ? size : held.under);
    T G[4], S[4], y[4];
    for (int i = 0; i < 4; ++i) {
        const auto at = gain((z.d[i] + law.lead * (z.d[i] - z.was[i])) * law.vs);
        const T n = g * at.over, share = 1.f / (at.under * law.open + (i ? n : n * law.c1));
        G[i] = n * share, S[i] = z.s[i] * at.under * share;
    }
    const T A = G[0] * G[1] * G[2] * G[3], B = ((S[0] * G[1] + S[1]) * G[2] + S[2]) * G[3] + S[3];
    y[3] = (A * x + B) / (1.f + k * A);
    const T u = x - k * y[3];
    y[0] = G[0] * u + S[0], y[1] = G[1] * y[0] + S[1], y[2] = G[2] * y[1] + S[2];
    std::copy(z.d, z.d + 4, z.was);
    z.d[0] = u - law.c1 * y[0];
    for (int i = 1; i < 4; ++i)
        z.d[i] = y[i - 1] - y[i];
    for (int i = 0; i < 4; ++i)
        z.s[i] = 2.f * (y[i] > law.rail ? law.rail : y[i] < -law.rail ? -law.rail : y[i]) - z.s[i];
    z.y4Was = z.y4, z.y4 = y[3];
    return y[3];
}

/// The same loop for one voice, its four stages in one register and little of a sample waiting for the last one: a stage's tanh
/// is (27 + v^2) / (27 + 9 v^2) where the two samples before the last lead, and the feedback returns y less `held`.
struct Lean {
    F4 s{}, d{}, was{}, old{}; // what drove each stage one, two and three samples ago
    float y4 = 0.f, y4Was = 0.f, held = 0.f, settle = 0.f; // `held`: the mean the feedback leaves out, at `settle` a sample

    LIVEWDF_INLINE float step(const Law<float>& law, float x, float g, float full) noexcept {
        const float w = ((1.f + law.kLead) * y4 - law.kLead * y4Was - held) * law.kVs, size = std::abs(w), r = w * w;
        const float k = std::min(full * (r < 9.f ? (27.f + r) / (27.f + 9.f * r) : 1.f / size), law.limit * law.kVs / size);
        const F4 v = (1.f + 2.f * law.lead) * law.vs * was + -2.f * law.lead * law.vs * old, q = least(v * v, 9.f), c = g * F4{law.c1, 1.f, 1.f, 1.f};
        const F4 share = 1.f / (27.f * law.open + 27.f * c + q * (9.f * law.open + c)), G = g * (27.f + q) * share, S = s * (27.f + 9.f * q) * share;
        const float g1 = G[0] * G[1], g3 = G[2] * G[3], a = g1 * g3, s1 = S[0] * G[1] + S[1], b = s1 * g3 + (S[2] * G[3] + S[3]);
        const float in = x + k * held, last = (b + a * in) * (1.f / (1.f + k * a)), u = in - k * last;
        const float y1 = G[0] * u + S[0], y2 = g1 * u + s1, y3 = g1 * G[2] * u + (s1 * G[2] + S[2]);
        const auto rail = [&](float y) { return std::clamp(y, -law.rail, law.rail); };
        s = 2.f * F4{rail(y1), rail(y2), rail(y3), rail(last)} - s;
        old = was, was = d, d = F4{u - law.c1 * y1, y1 - y2, y2 - y3, y3 - last};
        y4Was = y4, y4 = last, held += (last - held) * settle;
        return last;
    }

    /// Up to a run of Factory's.
    template <class In, class Out> void block(const Law<float>& law, const double* cv, int samples, In&& in, Out&& out) noexcept {
        float g[Factory::kRun], most[Factory::kRun];
        for (int n = 0; n < samples; ++n)
            g[n] = swept(law, static_cast<float>(cv[n]), most[n]);
        Lean z = *this; // on the stack: the core need not wait for memory between samples
        for (int n = 0; n < samples; ++n)
            out(n, z.step(law, in(n), g[n], law.kr + law.kg * most[n]), z.held);
        *this = z;
    }
};

/// The module's numbers, and the law they make of a resonance knob.
struct Numbers {
    double hz = 0., vs = 1., kVs = 1., limit = 1., c1 = 1., leak = 0., rail = 1e9, lead = 1., kLead = 0., gin = 1., gout = 1.;
    std::vector<double> resKnots, k, gMap, kMap; // corrections: g by g, g^2, r, r g and, if there, r^2 g; k by r, r^2 and g, with r the share of the full feedback

    bool load(const wdf::json::Value& p) {
        using filters::read;
        for (auto [key, to] : {std::pair{"hz", &hz}, {"vs", &vs}, {"k_vs", &kVs}, {"k_limit", &limit}, {"c1", &c1}, {"leak_s", &leak},
                               {"rail", &rail}, {"lead", &lead}, {"k_lead", &kLead}, {"gin", &gin}, {"gout", &gout}})
            *to = p[key].asDouble(*to);
        return hz > 0. && read(p["resKnots"], resKnots, p["k"].arrVal.size()) && read(p["k"], k, resKnots.size()) && read(p["g_map"], gMap, p["g_map"].arrVal.size()) && gMap.size() >= 4 && read(p["k_map"], kMap, 3);
    }
    Law<float> law(double knob, double fs) const noexcept {
        const double k0 = table(resKnots, k, knob), r = k0 / k.back();
        const auto f = [](double v) { return static_cast<float>(v); };
        return {f(std::numbers::pi * hz / fs), f(1. + gMap[2] * r), f(gMap[0] + r * (gMap[3] + (gMap.size() > 4 ? r * gMap[4] : 0.))), f(gMap[1]), f(k0 * (1. + r * (kMap[0] + r * kMap[1]))), f(k0 * kMap[2]), f(limit),
                f(1. / vs), f(1. / kVs), f(c1), f(1. + .5 / (leak * fs)), f(rail), f(lead), f(kLead)};
    }
};
} // namespace fast

class Ota4Fast final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        fs_ = sampleRate, lean_ = block["params"]["lean"].asBool();
        return numbers_.load(block["params"]);
    }
    void setKnobs(const double* knob) noexcept override { law_ = numbers_.law(knob[0], fs_); }
    void reset(const double*, const double*, double* out) noexcept override { state_ = {}, loop_ = {}, out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept {
        if (lean_)
            return loop_.block(law_, in[1], samples, [&](int n) { return drive(in[0][n]); }, [&](int n, float y, float) { out[n] = numbers_.gout * y; });
        for (int n = 0; n < samples; ++n)
            out[n] = numbers_.gout * fast::step(law_, state_, drive(in[0][n]), static_cast<float>(in[1][n]));
    }

#ifdef __GNUC__
    /// Up to four voices over a run, a null module where there is none.
    static void four(Module* const* modules, const double* const* const* in, double* const* out, int samples) noexcept {
        using fast::F4;
        fast::Law<F4> law{};
        fast::State<F4> state{};
        constexpr size_t laws = sizeof(fast::Law<float>) / sizeof(float), states = sizeof(fast::State<float>) / sizeof(float);
        const auto each = [&](auto&& take) {
            for (int v = 0; v < 4; ++v)
                if (modules[v])
                    take(*static_cast<Ota4Fast*>(modules[v]), v);
        };
        each([&](Ota4Fast& own, int v) {
            for (size_t i = 0; i < laws; ++i)
                reinterpret_cast<F4*>(&law)[i][v] = reinterpret_cast<const float*>(&own.law_)[i];
            for (size_t i = 0; i < states; ++i)
                reinterpret_cast<F4*>(&state)[i][v] = reinterpret_cast<const float*>(&own.state_)[i];
        });
        for (int n = 0; n < samples; ++n) {
            F4 x{}, cv{};
            each([&](Ota4Fast& own, int v) { x[v] = own.drive(in[v][0][n]), cv[v] = static_cast<float>(in[v][1][n]); });
            const F4 y = fast::step(law, state, x, cv);
            each([&](Ota4Fast& own, int v) { out[v][n] = own.numbers_.gout * y[v]; });
        }
        each([&](Ota4Fast& own, int v) {
            for (size_t i = 0; i < states; ++i)
                reinterpret_cast<float*>(&own.state_)[i] = reinterpret_cast<const F4*>(&state)[i][v];
        });
    }
#endif

private:
    // the OTA's offset: from exact silence no loop would start to whistle
    float drive(double in) const noexcept { return static_cast<float>(numbers_.gin * in) + 1e-3f; }
    fast::Numbers numbers_;
    fast::Law<float> law_{};
    fast::State<float> state_{};
    fast::Lean loop_;
    bool lean_ = false; // for an instrument of one voice, which has no others to share registers with
    double fs_ = 48000.;
};

/// `ota4-one`: the same cell with a saturator at its first stage and one in the feedback, the two that are heard, one division a
/// sample, and the cutoff in straight lines over eight samples. Optional `oct`: the cutoff's octaves are longer by this share.
class Ota4One final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs_ = sampleRate, own_.zero = static_cast<float>(p["zero"].asDouble()), own_.octave = static_cast<float>(1. + p["oct"].asDouble());
        return numbers_.load(p);
    }
    void setKnobs(const double* knob) noexcept override { own_.law = numbers_.law(knob[0], fs_), own_.law.top = fast::peak(own_.law); }
    void reset(const double*, const double*, double* out) noexcept override { own_.z = {}, out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept {
        play(own_, samples, [&](int n) { return drive(in[0][n]); }, [&](int n) { return static_cast<float>(in[1][n]); },
             [&](int n, float y) { out[n] = numbers_.gout * y; });
    }

#ifdef __GNUC__
    /// Up to four voices over a run, a null module where there is none.
    static void four(Module* const* modules, const double* const* const* in, double* const* out, int samples) noexcept {
        using fast::F4;
        Part<F4> all{};
        constexpr size_t floats = sizeof(Part<float>) / sizeof(float);
        const auto each = [&](auto&& take) {
            for (int v = 0; v < 4; ++v)
                if (modules[v])
                    take(*static_cast<Ota4One*>(modules[v]), v);
        };
        const auto read = [&](auto&& from) {
            F4 x{};
            each([&](Ota4One& own, int v) { x[v] = from(own, v); });
            return x;
        };
        each([&](Ota4One& own, int v) {
            for (size_t i = 0; i < floats; ++i)
                reinterpret_cast<F4*>(&all)[i][v] = reinterpret_cast<const float*>(&own.own_)[i];
        });
        play(all, samples, [&](int n) { return read([&](Ota4One& own, int v) { return own.drive(in[v][0][n]); }); },
             [&](int n) { return read([&](Ota4One&, int v) { return static_cast<float>(in[v][1][n]); }); },
             [&](int n, F4 y) { each([&](Ota4One& own, int v) { out[v][n] = own.numbers_.gout * y[v]; }); });
        each([&](Ota4One& own, int v) {
            for (size_t i = 0; i < sizeof(State<float>) / sizeof(float); ++i)
                reinterpret_cast<float*>(&own.own_.z)[i] = reinterpret_cast<const F4*>(&all.z)[i][v];
        });
    }
#endif

private:
    template <class T> struct State {
        T s[4], d, was, y4, y4Was, g, share, k; // share: of its input a stage without a saturator passes
    };
    template <class T> struct Part {
        State<T> z;
        fast::Law<T> law;
        T zero, octave;
    };
    template <class T> static LIVEWDF_INLINE fast::Gain<T> gain(T v) noexcept { // near enough to tune in
        const T q = v * v;
        return {q > 9.f ? T{} + 1.f : 27.f + q, q > 9.f ? (v < 0.f ? -v : v) : 27.f + 9.f * q};
    }
    template <class T> static void play(Part<T>& part, int samples, auto&& input, auto&& volts, auto&& output) noexcept {
        const auto law = part.law;
        const T zero = part.zero;
        auto z = part.z;
        for (int from = 0, count; from < samples; from += count) {
            count = std::min(samples - from, 8);
            T most;
            const T g = fast::swept(law, volts(from + count - 1) * part.octave, most), share = g / (law.open + g), k = law.kr + law.kg * most;
            const float per = 1.f / static_cast<float>(count);
            const T riseG = per * (g - z.g), riseShare = per * (share - z.share), riseK = per * (k - z.k);
            for (int n = from; n < from + count; ++n) {
                z.g += riseG, z.share += riseShare, z.k += riseK;
                const T x = input(n), p = z.share, keep = (1.f - p) / law.open;
                const auto fed = gain((z.y4 + law.kLead * (z.y4 - z.y4Was)) * law.kVs), first = gain((z.d + law.lead * (z.d - z.was)) * law.vs);
                const T through = z.g * first.over, stays = z.s[0] * first.under, under = law.open * first.under + law.c1 * through, cube = p * p * p;
                const T rest = keep * (z.s[1] * (p * p) + (z.s[2] * p + z.s[3])), back = z.k * fed.over;
                const T loop = fed.under * under + back * through * cube, one = 1.f / (fed.under * under * loop);
                const T y4 = ((through * x + stays) * cube + rest * under) * (fed.under * fed.under * under * one);
                const T u = x - back * y4 * (under * loop * one), y1 = (through * u + stays) * (fed.under * loop * one);
                const T y2 = p * y1 + keep * z.s[1], y3 = p * y2 + keep * z.s[2];
                z.was = z.d, z.d = u - law.c1 * y1;
                z.s[0] = 2.f * y1 - z.s[0], z.s[1] = 2.f * y2 - z.s[1], z.s[2] = 2.f * y3 - z.s[2], z.s[3] = 2.f * y4 - z.s[3];
                output(n, y4 + zero * (y4 - z.y4));
                z.y4Was = z.y4, z.y4 = y4;
            }
            z.g = g, z.share = share, z.k = k;
        }
        part.z = z;
    }
    float drive(double in) const noexcept { return static_cast<float>(numbers_.gin * in) + 1e-3f; } // the offset a loop whistles up from
    fast::Numbers numbers_;
    Part<float> own_{};
    double fs_ = 48000.;
};

/// `ladder4-fast`: the transistor ladder in the same arithmetic. Only its input pair saturates, the nodes above it hardly do.
/// Coupling highpasses before the loop and in the feedback, and a zero after it for what the bilinear poles lose at the top.
class Ladder4Fast final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs_ = sampleRate;
        const double w = 2. * p["in_tau_s"].asDouble() * fs_;
        hp_ = static_cast<float>(w / (1. + w)), gh_ = static_cast<float>(std::tan(std::numbers::pi * p["fh"].asDouble() / fs_)), zero_ = static_cast<float>(p["zero"].asDouble());
        return w > 0. && numbers_.load(p);
    }
    void setKnobs(const double* knob) noexcept override {
        law_ = numbers_.law(knob[0], fs_);
        law_.top = fast::peak(law_);
    }
    void reset(const double* in, const double*, double* out) noexcept override {
        state_ = {.x = static_cast<float>(in[0])}, now_ = at(in[1]), out[0] = 0.;
    }
    bool settles() const noexcept override { return law_.kr < 3.5f; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }

    /// The cutoff in straight lines over eight samples.
    void block(const double* const* in, double* out, int samples) noexcept {
        auto z = state_;
        const float open = 1.f / (1.f + gh_);
        for (int from = 0, count; from < samples; from += count) {
            count = std::min(samples - from, 8);
            const auto to = at(in[1][from + count - 1]);
            const float per = 1.f / static_cast<float>(count), riseG = per * (to.g - now_.g), riseK = per * (to.k - now_.k);
            for (int n = from; n < from + count; ++n) {
                const float g = now_.g += riseG, k = now_.k += riseK, back = k * open;
                const auto x = static_cast<float>(in[0][n]);
                z.in = hp_ * (x - z.x) + (2.f * hp_ - 1.f) * z.in, z.x = x;
                const float v = (z.d + law_.lead * (z.d - z.was)) * law_.vs, q = v * v;
                const float over = q > 9.f ? 1.f : 27.f + q, under = q > 9.f ? std::abs(v) : 27.f + 9.f * q; // tanh(v) / v, near enough to tune in
                const float a = g * g * g * g * over, b = (1.f - g) * ((z.s[0] * (g * g * g) + z.s[1] * (g * g)) + (z.s[2] * g + z.s[3]));
                // 1e-6 V: from exact silence no loop would start to whistle
                const float drive = z.in + 1e-6f - back * z.fed, loop = under + back * a, one = 1.f / (under * loop);
                const float last = (a * drive + b * under) * (under * one), u = drive - back * last;
                float y = u * (over * loop * one);
                for (int i = 0; i < 4; ++i)
                    std::tie(y, z.s[i]) = std::pair(g * y + (1.f - g) * z.s[i], 2.f * g * y + (1.f - 2.f * g) * z.s[i]);
                z.was = z.d, z.d = u;
                z.fed = z.fed * (1.f - gh_) * open + 2.f * open * gh_ * last;
                out[n] = numbers_.gout * (last + zero_ * (last - z.last));
                z.last = last;
            }
            now_ = to;
        }
        state_ = z;
    }

private:
    struct State {
        float s[4]{}, d = 0.f, was = 0.f, fed = 0.f, last = 0.f, in = 0.f, x = 0.f;
    };
    struct Loop {
        float g, k; // a stage's share of its input, and the feedback
    };
    Loop at(double cv) const noexcept {
        float most;
        const float g = fast::swept(law_, static_cast<float>(cv), most);
        return {g / (1.f + g), law_.kr + law_.kg * most};
    }
    fast::Numbers numbers_;
    fast::Law<float> law_{};
    State state_;
    Loop now_{};
    double fs_ = 48000.;
    float hp_ = 1.f, gh_ = 0.f, zero_ = 0.f;
};

} // namespace livewdf::voicelite
