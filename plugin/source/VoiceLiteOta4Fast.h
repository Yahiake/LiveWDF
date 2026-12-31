#pragma once

// The `ota4-fast` module Lite: ota4's four OTA stages and resonance OTA in single precision, up to four voices side by side. Each
// tanh is a gain at an argument carried on from the last two samples, so one pass does what takes ota4 two. The numbers are the
// circuit's, and `whistle` what VoiceLiteWhistle.h works out from them.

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

/// What the knobs set, one lane per voice: `hz` is over the sample rate, times pi; `vs` and `kVs` are one over the volts. What Whistles
/// adds: a stage's share of the cutoff and the feedback, what a steady tanh adds to them, and what `low` over the cutoff does, and
/// what more past `hinge`: the corner of the coupling or the leak that turns the loop's phase at the bottom.
constexpr float hinge = .06f, bottomless = .35f;
template <class T> struct Law {
    T hz{}, gr = T{} + 1.f, gSteady{}, gLow{}, gLower{}, kr{}, kSteady{}, kLow{}, kLower{}, low{}, limit{}, vs{}, kVs{}, c1{}, open{}, rail{};

    /// With one tanh in the feedback, which ends where its clip does.
    Law alone() const noexcept {
        auto law = *this;
        law.kVs = std::max(kVs, kr / limit), law.limit = law.rail = 1e9f;
        return law;
    }
};

/// One over the root of x, within 0.2 %.
template <class T> inline LIVEWDF_INLINE T overRoot(T x) noexcept {
    x = x + 1e-12f;
    T y;
    if constexpr (std::is_same_v<T, float>)
        y = std::bit_cast<float>(0x5f3759df - (std::bit_cast<int>(x) >> 1));
#ifdef __GNUC__
    else {
        typedef int Whole __attribute__((vector_size(sizeof(T))));
        y = std::bit_cast<T>(0x5f3759df - (std::bit_cast<Whole>(x) >> 1));
    }
#endif
    return y * (1.5f - .5f * x * y * y);
}

/// The square of a saturator's argument from its last two samples: a resonance is a sinusoid, which its frequency carries on.
/// Where its third harmonic nears the sample rate and would fold back on it, a steady share of its amplitude squared instead:
/// what passes as much of a sinusoid (the describing function) where a tanh is driven hard, and where it is not.
constexpr float driven = .617f, light = .75f;
template <class T> struct Square {
    T first, cross, second;
    LIVEWDF_INLINE Square operator*(T by) const noexcept { return {first * by, cross * by, second * by}; }
    template <class V> LIVEWDF_INLINE V operator()(V last, V before) const noexcept { return last * (first * last + cross * before) + second * before * before; }
};

/// The bilinear rule is exact at one frequency: g puts it where the loop whistles, which Whistles makes the law's.
template <class T> struct Tuned {
    T g, k;
    Square<T> next, later; // one sample on and driven hard, two on and not
};
template <class V, class T> inline LIVEWDF_INLINE Tuned<T> tuned(const Law<V>& law, T cv) noexcept {
    T w = law.hz * exp2(cv), bottom = law.low / w;
    bottom = bottom > bottomless ? T{} + bottomless : bottom;
    const T past = bottom > hinge ? bottom - hinge : T{};
    w = tan(w > 1.41f ? T{} + 1.41f : w);
    T c = 2.f / (1.f + w * w) - 1.f;
    c = c < -.5f ? T{} - .5f : c;
    const T far = 30.f * (1.f - c) - .6f, steady = far > 1.f ? T{} + 1.f : far < 0.f ? T{} : far, moving = 1.f - steady, n = 4.f * c * c - 1.f;
    const T power = steady / (1.f - c * c + 1e-9f), hard = driven * power, soft = light * power;
    return {w * (law.gr + steady * law.gSteady + bottom * law.gLow + past * law.gLower), law.kr + steady * law.kSteady + bottom * law.kLow + past * law.kLower,
            {(n + 1.f) * moving + hard, -2.f * c * (2.f * moving + hard), moving + hard},
            {n * n * moving + soft, -2.f * c * (2.f * n * moving + soft), (n + 1.f) * moving + soft}};
}

/// tanh(v) / v by v squared, up to 5.5 volts; from there on overRoot is it.
constexpr float most = 30.f;
template <class T> inline LIVEWDF_INLINE T over(T q) noexcept { return 945.f + q * (105.f + q); }
template <class T> inline LIVEWDF_INLINE T under(T q) noexcept { return 945.f + q * (420.f + 15.f * q); }

/// What VoiceLiteWhistle.h worked out from the module's numbers, in even steps of the resonance knob: where its circuit whistles
/// over its cutoff, and what the played loop needs to whistle there as loudly.
class Whistles {
public:
    static constexpr size_t columns = 9;
    bool load(const wdf::json::Value& rows) {
        rows_.clear();
        for (const auto& row : rows.arrVal) {
            auto& to = rows_.emplace_back();
            for (size_t i = 0; i < columns; ++i)
                to[i] = row.arrVal.size() == columns ? static_cast<float>(row.arrVal[i].asDouble()) : 0.f;
        }
        return rows_.size() > 1 && rows_.front()[0] > 0.f;
    }
    void tune(Law<float>& law, double knob) const noexcept {
        const double at = std::clamp(knob, 0., 1.) * static_cast<double>(rows_.size() - 1);
        const auto i = std::min(static_cast<size_t>(at), rows_.size() - 2);
        const auto part = static_cast<float>(at - static_cast<double>(i));
        const auto now = [&](size_t column) { return std::lerp(rows_[i][column], rows_[i + 1][column], part); };
        law.hz *= now(0), law.gr = now(1), law.gSteady = now(2), law.gLow = now(3), law.gLower = now(4);
        law.kr += now(5), law.kSteady = now(6), law.kLow = now(7), law.kLower = now(8);
    }

private:
    std::vector<std::array<float, columns>> rows_;
};

/// The loop for one voice, its four stages in one register and little of a sample waiting for the last one: the
/// feedback returns y less `held`.
struct Lean {
    F4 s{}, d{}, was{}, old{}; // what drove each stage one, two and three samples ago
    float y4 = 0.f, y4Was = 0.f, held = 0.f, settle = 0.f; // `held`: the mean the feedback leaves out, at `settle` a sample

    LIVEWDF_INLINE float step(const Law<float>& law, float x, const float* at, int wide) noexcept { // `at`: a lane of Tuned
        const auto one = [&](int i) { return at[i * wide]; };
        const Square<float> next{one(2), one(3), one(4)}, later{one(5), one(6), one(7)};
        const float g = one(0), full = one(1), r = next(y4 - held, y4Was - held) * (law.kVs * law.kVs), small = overRoot(r);
        const float k = std::min(full * std::min(over(r) / under(r), small), law.limit * law.kVs * small);
        const F4 q = least((law.vs * law.vs) * later(was, old), most), c = F4{law.c1, 1.f, 1.f, 1.f};
        const F4 through = g * over(q), stays = under(q), share = 1.f / (law.open * stays + c * through), G = through * share, S = s * stays * share;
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
#ifdef __GNUC__
        using Wide = F4;
#else
        using Wide = float;
#endif
        constexpr int wide = sizeof(Wide) / sizeof(float);
        Tuned<Wide> at[Factory::kRun / wide];
        for (int n = 0; n < samples; n += wide) {
            float volts[wide];
            for (int i = 0; i < wide; ++i)
                volts[i] = static_cast<float>(cv[std::min(n + i, samples - 1)]);
            at[n / wide] = tuned(law, std::bit_cast<Wide>(volts));
        }
        Lean z = *this; // on the stack: the core need not wait for memory between samples
        for (int n = 0; n < samples; ++n)
            out(n, z.step(law, in(n), reinterpret_cast<const float*>(&at[n / wide]) + n % wide, wide), z.held);
        *this = z;
    }
};

/// The module's numbers, and the law they make of a resonance knob.
struct Numbers {
    double hz = 0., vs = 1., kVs = 1., limit = 1e9, c1 = 1., leak = 0., rail = 1e9, gin = 1., gout = 1.;
    std::vector<double> resKnots, k;

    bool load(const wdf::json::Value& p) {
        using filters::read;
        for (auto [key, to] : {std::pair{"hz", &hz}, {"vs", &vs}, {"k_vs", &kVs}, {"k_limit", &limit}, {"c1", &c1}, {"leak_s", &leak},
                               {"rail", &rail}, {"gin", &gin}, {"gout", &gout}})
            *to = p[key].asDouble(*to);
        return hz > 0. && read(p["resKnots"], resKnots, p["k"].arrVal.size()) && read(p["k"], k, resKnots.size());
    }
    Law<float> law(double knob, double fs) const noexcept {
        const auto f = [](double v) { return static_cast<float>(v); };
        const double low = leak > 0. ? .5 / (leak * fs) : 0.;
        return {.hz = f(std::numbers::pi * hz / fs), .kr = f(table(resKnots, k, knob)), .low = f(low), .limit = f(limit),
                .vs = f(1. / vs), .kVs = f(1. / kVs), .c1 = f(c1), .open = f(1. + low), .rail = f(rail)};
    }
};
} // namespace fast

class Ota4Fast final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        fs_ = sampleRate;
        return numbers_.load(block["params"]) && whistles_.load(block["params"]["whistle"]);
    }
    void setKnobs(const double* knob) noexcept override { law_ = numbers_.law(knob[0], fs_), whistles_.tune(law_, knob[0]); }
    void reset(const double*, const double*, double* out) noexcept override { loop_ = {}, out[0] = 0.; }
    void step(const double* in, const double*, double* out) noexcept override {
        const double* const each[] = {in, in + 1};
        block(each, out, 1);
    }
    void block(const double* const* in, double* out, int samples) noexcept {
        loop_.block(law_, in[1], samples, [&](int n) { return drive(in[0][n]); }, [&](int n, float y, float) { out[n] = numbers_.gout * y; });
    }

private:
    // the OTA's offset: from exact silence no loop would start to whistle
    float drive(double in) const noexcept { return static_cast<float>(numbers_.gin * in) + 1e-3f; }
    fast::Numbers numbers_;
    fast::Whistles whistles_;
    double fs_ = 48000.;
    fast::Law<float> law_{};
    fast::Lean loop_;
};

/// `ota4-one`: the same cell with a saturator at its first stage and one in the feedback, the two that are heard, one division a
/// sample, and the cutoff in straight lines over eight samples.
class Ota4One final : public Module {
public:
    std::vector<std::string> inputs() const override { return {"in", "cv"}; }
    std::vector<std::string> knobs() const override { return {"resonance"}; }
    std::vector<std::string> outputs() const override { return {"out"}; }

    bool load(const wdf::json::Value& block, double sampleRate) override {
        const auto& p = block["params"];
        fs_ = sampleRate, own_.zero = static_cast<float>(p["zero"].asDouble());
        return numbers_.load(p) && whistles_.load(p["whistle"]);
    }
    void setKnobs(const double* knob) noexcept override { own_.law = numbers_.law(knob[0], fs_).alone(), whistles_.tune(own_.law, knob[0]); }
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
        T zero;
    };
    template <class T> struct Gain {
        T over, under;
    };
    template <class T> static LIVEWDF_INLINE Gain<T> gain(T q) noexcept {
        return {q > fast::most ? fast::overRoot(q) : fast::over(q), q > fast::most ? T{} + 1.f : fast::under(q)};
    }
    template <class T> static void play(Part<T>& part, int samples, auto&& input, auto&& volts, auto&& output) noexcept {
        const auto law = part.law;
        const T zero = part.zero, closed = 1.f / law.open;
        auto z = part.z;
        for (int from = 0, count; from < samples; from += count) {
            count = std::min(samples - from, 8);
            const auto at = fast::tuned(law, volts(from + count - 1));
            const T g = at.g, share = g / (law.open + g), k = at.k;
            const auto inFeedback = at.next * (law.kVs * law.kVs), inFirst = at.next * (law.vs * law.vs);
            const float per = 1.f / static_cast<float>(count);
            const T riseG = per * (g - z.g), riseShare = per * (share - z.share), riseK = per * (k - z.k);
            for (int n = from; n < from + count; ++n) {
                z.g += riseG, z.share += riseShare, z.k += riseK;
                const T x = input(n), p = z.share, keep = (1.f - p) * closed;
                const auto fed = gain(inFeedback(z.y4, z.y4Was)), first = gain(inFirst(z.d, z.was));
                const T through = z.g * first.over, stays = z.s[0] * first.under, under = law.open * first.under + law.c1 * through, both = fed.under * under, cube = p * p * p;
                const T rest = keep * (z.s[1] * (p * p) + (z.s[2] * p + z.s[3])), back = z.k * fed.over;
                const T loop = both + back * through * cube, one = 1.f / (both * loop);
                const T y4 = ((through * x + stays) * cube + rest * under) * (fed.under * both * one);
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
    fast::Whistles whistles_;
    double fs_ = 48000.;
    Part<float> own_{};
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
        const double w = 2. * p["in_tau_s"].asDouble() * sampleRate;
        hp_ = static_cast<float>(w / (1. + w)), gh_ = static_cast<float>(std::tan(std::numbers::pi * p["fh"].asDouble() / sampleRate)), zero_ = static_cast<float>(p["zero"].asDouble());
        fs_ = sampleRate;
        return w > 0. && numbers_.load(p) && whistles_.load(p["whistle"]);
    }
    void setKnobs(const double* knob) noexcept override { law_ = numbers_.law(knob[0], fs_), law_.low = gh_, whistles_.tune(law_, knob[0]); }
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
                const float q = to.next(z.d, z.was);
                const float over = q > fast::most ? fast::overRoot(q) : fast::over(q), under = q > fast::most ? 1.f : fast::under(q);
                const float a = g * g * g * g * over, b = (1.f - g) * ((z.s[0] * (g * g * g) + z.s[1] * (g * g)) + (z.s[2] * g + z.s[3]));
                // 1e-6 V: from exact silence no loop would start to whistle
                const float drive = z.in + 1e-6f - back * z.fed, loop = under + back * a, one = 1.f / (under * loop);
                const float last = (a * drive + b * under) * (under * one), u = drive - back * last;
                float y = u * (over * loop * one);
                for (int i = 0; i < 4; ++i)
                    std::tie(y, z.s[i]) = std::pair(g * y + (1.f - g) * z.s[i], 2.f * g * y + (1.f - 2.f * g) * z.s[i]);
                z.was = z.d, z.d = u;
                z.fed = z.fed * (1.f - gh_) * open - 2.f * open * gh_ * last;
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
        fast::Square<float> next;
    };
    Loop at(double cv) const noexcept {
        const auto tuned = fast::tuned(law_, static_cast<float>(cv));
        return {tuned.g / (1.f + tuned.g), tuned.k, tuned.next * (law_.vs * law_.vs)};
    }
    fast::Numbers numbers_;
    fast::Whistles whistles_;
    double fs_ = 48000.;
    fast::Law<float> law_{};
    State state_;
    Loop now_{};
    float hp_ = 1.f, gh_ = 0.f, zero_ = 0.f;
};

} // namespace livewdf::voicelite
