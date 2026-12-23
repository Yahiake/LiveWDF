#pragma once

// The gain kinds' Lite (amp, drive, preamp, power, EQ), defined once: layers of input EQ (biquad sections, RBJ designs the
// knobs move in dB and octaves), table clip ((table(x drive + bias) - table(bias)) level, knots evenly over [-range, range],
// linear or their monotone cubic between them, linear past them), output EQ, and FIRs whose taps (kfir) mix one set per
// corner of up to three knobs; every knob reaches its values through a fitted curve. Each block function is generic over the sample: float or double for the
// player, the fitter's vector of pieces, one per lane. Its adjoint sits beside it, as ModulationLite's backward does, and
// reads what the forward kept (each stage's input; sections and FIRs need zeros before it, FIRs also after the gradient).
// The player (LitePlayer.h) and the fit (LiteFit.cpp) call these; the fit keeps its parametrisation, loss and optimiser. The
// player's older clips (rational, knee, gate, rect, sag) stay there for the shipped Lites. The online adapter (LiteAdapt)
// calls these forwards and adjoints on its own short window, not the fit's loss (8192-sample chunks, raw parameters); the
// shipped Lites' rational clip it adapts with its own.

#include "dsp/UniformTable.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <type_traits>

// Workaround: the fit's lane build runs these on AVX2 vectors from AVX2 functions, and GCC passes a vector argument by a
// different ABI to a function not built for AVX2; that build defines this as its target, everyone else leaves it empty.
#ifndef LITE_LANE_TARGET
#define LITE_LANE_TARGET
#endif

namespace livewdf::lite {

// The lanes of a sample for the table's per-lane lookup: a float or double is one; the fitter's vector overloads these.
template <class T> requires std::is_floating_point_v<T> constexpr int laneCount(T) { return 1; }
template <class T> requires std::is_floating_point_v<T> T laneOf(T v, int) { return v; }
template <class T, class C> requires std::is_floating_point_v<T> void setLane(T& v, int, C value) { v = static_cast<T>(value); }

/// Knots read where they live: a knob's curve, evenly over positions [0, 1]; the clip's table.
template <class C> using Knots = wdf::UniformTableView<C>;
template <class C> Knots<C> curve(const C* values, int points) { return Knots<C>::over({values, static_cast<size_t>(points)}, 0, 1); }
// A warped knob curve sits at (i / (points - 1))^2: a log pot does most of its work near 0, more than one even segment holds.
template <class P> P onCurve(P position, bool warp = false) {
    position = std::clamp(position, P(0), P(1));
    return warp ? std::sqrt(position) : position;
}

/// A kfir corner's weight: bit k of `corner` set takes knob k at its position, clear at one minus it.
template <class Positions> float cornerWeight(int corner, int knobs, const Positions& position) {
    float weight = 1.f;
    for (int k = 0; k < knobs; ++k)
        weight *= (corner >> k & 1) != 0 ? position(k) : 1.f - position(k);
    return weight;
}

enum class Shape { lowCut, lowShelf, peak, highShelf };
/// b0, b1, b2, a1, a2 over a0.
template <class T> using Coefficients = std::array<T, 5>;

/// The RBJ cookbook section; T is double for the player, a dual number for the fit's coefficient slopes.
template <class T> Coefficients<T> rbj(Shape shape, T hz, T db, T q, double rate) {
    using std::cos, std::exp, std::sin, std::sqrt;
    const T w = hz * (2. * std::numbers::pi / rate), cw = cos(w), alpha = sin(w) / (2. * q), a = exp(db * (std::numbers::ln10 / 40.));
    std::array<T, 6> k{1. + alpha * a, -2. * cw, 1. - alpha * a, 1. + alpha / a, -2. * cw, 1. - alpha / a};
    if (shape == Shape::lowCut) {
        k = {(1. + cw) * .5, -1. * (1. + cw), (1. + cw) * .5, 1. + alpha, -2. * cw, 1. - alpha};
    } else if (shape == Shape::lowShelf) {
        const T s = 2. * sqrt(a) * alpha;
        k = {a * ((a + 1.) - (a - 1.) * cw + s), 2. * a * ((a - 1.) - (a + 1.) * cw), a * ((a + 1.) - (a - 1.) * cw - s),
             (a + 1.) + (a - 1.) * cw + s, -2. * ((a - 1.) + (a + 1.) * cw), (a + 1.) + (a - 1.) * cw - s};
    } else if (shape == Shape::highShelf) {
        const T s = 2. * sqrt(a) * alpha;
        k = {a * ((a + 1.) + (a - 1.) * cw + s), -2. * a * ((a - 1.) + (a + 1.) * cw), a * ((a + 1.) + (a - 1.) * cw - s),
             (a + 1.) - (a - 1.) * cw + s, 2. * ((a - 1.) - (a + 1.) * cw), (a + 1.) - (a - 1.) * cw - s};
    }
    return {k[0] / k[3], k[1] / k[3], k[2] / k[3], k[4] / k[3], k[5] / k[3]};
}

/// One section over a block in transposed direct form II, from state z1, z2; T the arithmetic, S the samples, y may be x.
template <class T, class S> LITE_LANE_TARGET void section(const Coefficients<T>& c, T& z1, T& z2, const S* x, S* y, int n) {
    const auto [b0, b1, b2, a1, a2] = c;
    T s1 = z1, s2 = z2;
    for (int t = 0; t < n; ++t) {
        const T in = static_cast<T>(x[t]), out = b0 * in + s1;
        s1 = b1 * in - a1 * out + s2;
        s2 = b2 * in - a2 * out;
        y[t] = static_cast<S>(out);
    }
    z1 = s1, z2 = s2;
}
/// section()'s adjoint from zero state over [from, n): g holds dL/dy, and dL/dx after when `input`; gc gains dL/dc.
template <class T, class S, class G> LITE_LANE_TARGET void sectionBackward(const Coefficients<T>& c, const S* x, const S* y, G* g, int from, int n, bool input,
                                                          Coefficients<T>& gc) {
    T u1{}, u2{};
    for (int t = n - 1; t >= from; --t) {
        const T u = static_cast<T>(g[t]) - c[3] * u1 - c[4] * u2;
        if (input)
            g[t] = static_cast<G>(c[0] * u + c[1] * u1 + c[2] * u2);
        gc[0] += u * static_cast<T>(x[t]), gc[1] += u * static_cast<T>(x[t - 1]), gc[2] += u * static_cast<T>(x[t - 2]);
        gc[3] -= u * static_cast<T>(y[t - 1]), gc[4] -= u * static_cast<T>(y[t - 2]);
        u2 = u1, u1 = u;
    }
}

/// y[t] = gain * sum taps[k] x[t - k] over a block, taps newest first; x holds `size` samples before x[0], y is not x.
template <class T, class S> LITE_LANE_TARGET void fir(const T* taps, int size, T gain, const S* x, S* y, int n) {
    int t = 0;
    // Scalars go tap by tap over a run of outputs: each output is still summed in tap order, and a run vectorises where a
    // sum per output waits on its own adds.
    if constexpr (std::is_arithmetic_v<T>)
        for (constexpr int run = 64; t < n; t += run) {
            const int m = std::min(run, n - t);
            T sums[run]{};
            for (int k = 0; k < size; ++k)
                for (int i = 0; i < m; ++i)
                    sums[i] += taps[k] * static_cast<T>(x[t + i - k]);
            for (int i = 0; i < m; ++i)
                y[t + i] = static_cast<S>(sums[i] * gain);
        }
    // Four outputs per pass over the taps, each summed in tap order as one output at a time would be.
    for (; t + 4 <= n; t += 4) {
        const S* newest = x + t;
        T s0{}, s1{}, s2{}, s3{};
        T x0 = static_cast<T>(newest[0]), x1 = static_cast<T>(newest[1]), x2 = static_cast<T>(newest[2]), x3 = static_cast<T>(newest[3]);
        int k = 0;
        // Four taps a pass with the window's registers renamed instead of moved.
        for (; k + 4 <= size; k += 4) {
            const T* c = taps + k;
            s0 += c[0] * x0, s1 += c[0] * x1, s2 += c[0] * x2, s3 += c[0] * x3, x3 = static_cast<T>(newest[-k - 1]);
            s0 += c[1] * x3, s1 += c[1] * x0, s2 += c[1] * x1, s3 += c[1] * x2, x2 = static_cast<T>(newest[-k - 2]);
            s0 += c[2] * x2, s1 += c[2] * x3, s2 += c[2] * x0, s3 += c[2] * x1, x1 = static_cast<T>(newest[-k - 3]);
            s0 += c[3] * x1, s1 += c[3] * x2, s2 += c[3] * x3, s3 += c[3] * x0, x0 = static_cast<T>(newest[-k - 4]);
        }
        for (; k < size; ++k) {
            s0 += taps[k] * x0, s1 += taps[k] * x1, s2 += taps[k] * x2, s3 += taps[k] * x3;
            x3 = x2, x2 = x1, x1 = x0, x0 = static_cast<T>(newest[-k - 1]);
        }
        y[t] = static_cast<S>(s0 * gain), y[t + 1] = static_cast<S>(s1 * gain), y[t + 2] = static_cast<S>(s2 * gain), y[t + 3] = static_cast<S>(s3 * gain);
    }
    for (; t < n; ++t) {
        T sum{};
        for (int k = 0; k < size; ++k)
            sum += taps[k] * static_cast<T>(x[t - k]);
        y[t] = static_cast<S>(sum * gain);
    }
}
/// fir()'s adjoint over [from, n): g holds dL/dy and zeros for `size` samples after n, dL/dx after; gTaps (size of them)
/// and gGain are set to dL/dtaps and dL/dgain.
template <class T, class S> LITE_LANE_TARGET void firBackward(const T* taps, int size, T gain, const S* x, S* g, int from, int n, T* gTaps, T& gGain) {
    std::fill_n(gTaps, size, T{});
    for (int t = from; t < n; ++t) {
        const T gt = static_cast<T>(g[t]);
        for (int k = 0; k < size; ++k)
            gTaps[k] += gt * static_cast<T>(x[t - k]);
    }
    gGain = T{};
    for (int k = 0; k < size; ++k)
        gGain += taps[k] * gTaps[k], gTaps[k] = gTaps[k] * gain;
    for (int t = from; t < n; ++t) {  // ascending in place: g at t reads t and later only
        T sum{};
        for (int k = 0; k < size; ++k)
            sum += taps[k] * static_cast<T>(g[t + k]);
        g[t] = static_cast<S>(sum * gain);
    }
}

/// The clip's table: `size` knots evenly over [-range, range], linear between them, or the cubic `smooth` holds (`size` of
/// them, from Knots::monotone), and past the ends.
template <class C> Knots<C> clipTable(const C* knots, int size, C range, const wdf::Hermite<C>* smooth = nullptr) {
    auto table = Knots<C>::over({knots, static_cast<size_t>(size)}, -range, range);
    table.hermite = {smooth, smooth ? static_cast<size_t>(size) : 0};
    return table;
}
template <class T, class C> LITE_LANE_TARGET T lookup(const Knots<C>& table, T u) {
    for (int i = 0; i < laneCount(u); ++i)
        setLane(u, i, table.at(static_cast<C>(laneOf(u, i))));
    return u;
}

/// The gain cell's attack/release peak detector (DynamicsLight's too): one step of `level` toward `x`.
template <class T> T follow(T level, T x, T attack, T release) { return level + (x > level ? attack : release) * (x - level); }

/// Supply sag on a table clip: the detector on the clip's driven input sets h = 1 + depth level, the input is driven h times
/// harder and the output is 1 / h, so a held loud note lowers the ceiling while the small-signal gain stays. Depth 0 is no sag.
struct Sag {
    static constexpr double attackSeconds = .02, releaseSeconds = .2;
    double attack = 0, release = 0;
    explicit Sag(double rate) : attack(1 - std::exp(-1 / (attackSeconds * rate))), release(1 - std::exp(-1 / (releaseSeconds * rate))) {}
};
// One sample of the detector per lane from `level`; the headroom h, at least a quarter.
template <class T, class D> LITE_LANE_TARGET T sagStep(const Sag& sag, D depth, T driven, T& level) {
    T h = driven;
    for (int i = 0; i < laneCount(driven); ++i) {
        const double e = follow<double>(laneOf(level, i), std::fabs(laneOf(driven, i)), sag.attack, sag.release);
        setLane(level, i, e);
        setLane(h, i, std::max(1 + laneOf(depth, i) * e, .25));
    }
    return h;
}

/// The table clip over a block, y may be x; with `sag` (its detector level carried in `sagLevel`) the detector level per sample
/// goes to `envelope` when given, for the adjoint.
template <class T, class S, class C> LITE_LANE_TARGET void clip(const Knots<C>& table, T drive, T bias, T level, const S* x, S* y, int n,
                                                                const Sag* sag = nullptr, T depth = {}, T* sagLevel = nullptr, S* envelope = nullptr) {
    const T zero = lookup(table, bias);
    if (sag == nullptr) {
        for (int t = 0; t < n; ++t)
            y[t] = static_cast<S>((lookup(table, static_cast<T>(x[t]) * drive + bias) - zero) * level);
        return;
    }
    for (int t = 0; t < n; ++t) {
        const T driven = static_cast<T>(x[t]) * drive, h = sagStep(*sag, depth, driven, *sagLevel);
        if (envelope)
            envelope[t] = static_cast<S>(*sagLevel);
        y[t] = static_cast<S>((lookup(table, driven * h + bias) - zero) * level / h);
    }
}
/// clip()'s adjoint over [from, n): g holds dL/dy, dL/dx after; gKnots gains dL/dknots over every lane, gDrive, gBias, gLevel
/// are set per lane. With sag, `envelope` is the forward's detector level, held fixed (the sidechain teacher-forced, as the
/// dynamics fit does), and gDepth is set per lane.
template <class T, class S, class C> LITE_LANE_TARGET void clipBackward(const Knots<C>& table, T drive, T bias, T level, const S* x, S* g,
                                                                        int from, int n, C* gKnots, T& gDrive, T& gBias, T& gLevel,
                                                                        T depth = {}, const S* envelope = nullptr, T* gDepth = nullptr) {
    const T zero = lookup(table, bias);
    T rest{};
    gDrive = gBias = gLevel = T{};
    if (gDepth)
        *gDepth = T{};
    for (int t = from; t < n; ++t) {
        T h = T{} + 1, e{};
        if (envelope) {
            e = static_cast<T>(envelope[t]);
            for (int i = 0; i < laneCount(h); ++i)
                if (const double v = 1 + laneOf(depth, i) * laneOf(e, i); v > .25)
                    setLane(h, i, v);
                else
                    setLane(h, i, .25), setLane(e, i, 0);
        }
        const T in = static_cast<T>(x[t]) * h, go = static_cast<T>(g[t]) / h, gy = go * level, u = in * drive + bias;
        T value = u, slope = u;
        for (int i = 0; i < laneCount(u); ++i) {
            const C ui = static_cast<C>(laneOf(u, i));
            C s;
            setLane(value, i, table.at(ui, s));
            setLane(slope, i, s);
            table.spread(ui, static_cast<C>(laneOf(gy, i)), gKnots);
        }
        gLevel += go * (value - zero);
        rest += gy;
        gDrive += gy * slope * in;
        gBias += gy * slope;
        if (gDepth)
            *gDepth += e * gy * (slope * drive * in - (value - zero)) / h;
        g[t] = static_cast<S>(gy * slope * drive * h);
    }
    T slope = bias;
    for (int i = 0; i < laneCount(bias); ++i) {
        const C bi = static_cast<C>(laneOf(bias, i));
        C s;
        table.at(bi, s);
        setLane(slope, i, s);
        table.spread(bi, -static_cast<C>(laneOf(rest, i)), gKnots);
    }
    gBias -= rest * slope;
}

} // namespace livewdf::lite
