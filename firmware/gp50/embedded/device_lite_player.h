#pragma once

// The GP-50's Lite player: plugin/source/LitePlayer.h as it was before main moved the desktop's to one model definition
// (GainLite.h), kept with its sized float layout that lite_player.c mirrors until both play from one player again.

#include "FittedRate.h"
#include "GainLite.h"
#include "lite_fir_ring.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <cmath>
#ifdef __ARM_FEATURE_SAT
#include <arm_acle.h>
#endif
#include <span>
#include <type_traits>
#include <utility>

// Knob moves and their level map: sized, not sped up, so the GP-50 DSP image fits its code bank. A layer's follow keeps
// its callees inlined: called out of line they fuse other products and round differently.
#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
#define LITE_KNOB_MOVE [[gnu::optimize("Os")]]
#define LITE_KNOB_MOVE_INLINED [[gnu::optimize("Os"), gnu::flatten]]
#else
#define LITE_KNOB_MOVE
#define LITE_KNOB_MOVE_INLINED
#endif
// 0 (the GP-50 DSP build): no reactive sections, bass curves, level maps or power drive, the blob version the control CPU
// refuses too and no pedal Lite has.
#ifndef LITE_PLAYER_REACTIVE
#define LITE_PLAYER_REACTIVE 1
#endif

namespace livewdf::gp50 {

/// How much a Lite holds; a profile that needs more does not load. A `sized` player holds its tables in the bytes after
/// it, each as large as the profile needs, instead of at these sizes.
struct LiteLimits {
    int branches, kernel, layers, biquads, knobs, knobControls;
    bool sized = false;
};
// Every shipped profile at 44.1 kHz; knob pairs on all twelve knobs.
inline constexpr LiteLimits deviceLiteLimits{1, 32, 8, 8, 12, 12 + 12 * 11 / 2, true};

/// Up to N values at an offset from itself, so the player and its tables stay valid as one block of bytes wherever it
/// is copied (TensorFlow Lite Micro's flat buffer plays its model the same way).
template <class T, size_t N>
struct LiteSpan {
    int32_t offset = 0;
    uint32_t count = 0;
    T* data() noexcept { return reinterpret_cast<T*>(reinterpret_cast<std::byte*>(this) + offset); }
    const T* data() const noexcept { return reinterpret_cast<const T*>(reinterpret_cast<const std::byte*>(this) + offset); }
    size_t size() const noexcept { return count; }
    T* begin() noexcept { return data(); }
    T* end() noexcept { return data() + count; }
    const T* begin() const noexcept { return data(); }
    const T* end() const noexcept { return data() + count; }
    T& operator[](size_t index) noexcept { return data()[index]; }
    const T& operator[](size_t index) const noexcept { return data()[index]; }
    void fill(const T& value) noexcept { std::fill(begin(), end(), value); }
};

template <class T, size_t N, bool sized>
using LiteTable = std::conditional_t<sized, LiteSpan<T, N>, std::array<T, N>>;

namespace lite {

// alpha clamped to [0, maxAlpha] by the caller, once per block.
inline float onePole(float input, float alpha, float& state) noexcept {
    state = alpha * state + (1.f - alpha) * input;
    return state;
}

inline float smoothAbs(float value) noexcept {
    return std::sqrt(value * value + 1.e-6f);
}

// std::bit_cast, which gcc 10's libstdc++ (the Nanocore SDK's compiler) does not have
template <class To, class From>
inline To bitCast(From from) noexcept {
    To to;
    std::memcpy(&to, &from, sizeof to);
    return to;
}

// 2^t for |t| < 126 within 3e-7 relative: an integer power of two times a degree-5 fit of 2^f on [-1/2, 1/2], as Cephes
// expf splits it; newlib's expf and exp2f cost six to twenty times as much on the M4.
inline float exp2Approx(float t) noexcept {
    const float nearest = (t + 12582912.f) - 12582912.f;
    const int whole = static_cast<int>(nearest);
    const float f = t - nearest;
    const float power = 1.00000012f + f * (.693146944f + f * (.240221217f + f * (.0555074252f + f * (.00967546925f + f * .00132669800f))));
    return power * bitCast<float>((whole + 127) << 23);
}

// log2 x for a normal x > 0: the exponent plus a degree-6 fit of log2 on [1, 2) (mod_player.h's mod_log2).
inline float log2Approx(float x) noexcept {
    const int bits = bitCast<int>(x);
    const float m = bitCast<float>((bits & 0x7FFFFF) | 0x3F800000) - 1.f;
    return static_cast<float>((bits >> 23) - 127) + m * (1.4425449f + m * (-.7181452f + m * (.4575485f + m * (-.2779042f + m * (.1217970f + m * -.0258411f)))));
}

// The sigmoid as 1/2 + tanh(x/2)/2 with JUCE's [7/6] Pade tanh (dsp::FastMathApproximations), clamped where it reaches 1:
// within 4.8e-5 everywhere (|tanh| stays below 1 up to the clamp), one division and no exp.
inline float sigmoidPade(float value) noexcept {
    const float z = std::clamp(value * .5f, -4.97f, 4.97f), z2 = z * z;
    const float t = z * (135135.f + z2 * (17325.f + z2 * (378.f + z2))) / (135135.f + z2 * (62370.f + z2 * (3150.f + z2 * 28.f)));
    return .5f + .5f * t;
}

inline float sigmoid(float value) noexcept {
    if (value >= 0.f) {
        const float term = std::exp(-value);
        return 1.f / (1.f + term);
    }
    const float term = std::exp(value);
    return term / (1.f + term);
}

inline float curveAt(std::span<const float> curve, float position) noexcept {
    const float scaled = std::clamp(position, 0.f, 1.f) * static_cast<float>(curve.size() - 1);
    const size_t point = std::min(static_cast<size_t>(scaled), curve.size() - 2);
    const float frac = scaled - static_cast<float>(point);
    return curve[point] + (curve[point + 1] - curve[point]) * frac;
}

} // namespace lite

/// A b/a section, transposed direct form II.
template <class Real>
struct LiteBiquad {
    Real b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0.;
    Real z1 = 0., z2 = 0.;
    void set(double b0In, double b1In, double b2In, double a1In, double a2In) noexcept {
        b0 = static_cast<Real>(b0In), b1 = static_cast<Real>(b1In), b2 = static_cast<Real>(b2In);
        a1 = static_cast<Real>(a1In), a2 = static_cast<Real>(a2In);
    }
    void process(float* samples, int frames) noexcept {
        const Real c0 = b0, c1 = b1, c2 = b2, d1 = a1, d2 = a2;
        Real s1 = z1, s2 = z2;
        for (int frame = 0; frame < frames; ++frame) {
            const float input = samples[frame];
            const Real output = c0 * input + s1;
            s1 = c1 * input - d1 * output + s2;
            s2 = c2 * input - d2 * output;
            samples[frame] = static_cast<float>(output);
        }
        z1 = s1, z2 = s2;
    }
    void reset() noexcept { z1 = z2 = 0.; }
};

/// In float a b/a recursion cannot place a low EQ band's poles within -84 dB, so a float section runs the same response
/// as a trapezoidal state-variable filter (Simper, "Solving the continuous SVF equations using trapezoidal integration",
/// Cytomic 2013), mapped from b/a in double through the bilinear transform: s = (1 - 1/z) / (g (1 + 1/z)) gives
/// (m0 s^2 + (m0 k + m1) s + m0 + m2) / (s^2 + k s + 1).
template <>
struct LiteBiquad<float> {
    float a1 = 1.f, a2 = 0.f, a3 = 0.f, m0 = 1.f, m1 = 0.f, m2 = 0.f;
    float ic1 = 0.f, ic2 = 0.f;
    void set(double b0, double b1, double b2, double a1In, double a2In) noexcept {
        const double g = std::sqrt((1. + a1In + a2In) / (1. - a1In + a2In)), d0 = 4. / (1. - a1In + a2In);
        const double k = (d0 - 1. - g * g) / g;
        const double c0 = (b0 + b1 + b2) * d0 / (4. * g * g), c1 = (b0 - b2) * d0 / (2. * g), c2 = (b0 - b1 + b2) * d0 / 4.;
        const double first = 1. / (1. + g * (g + k));
        a1 = static_cast<float>(first), a2 = static_cast<float>(g * first), a3 = static_cast<float>(g * g * first);
        m0 = static_cast<float>(c2), m1 = static_cast<float>(c1 - c2 * k), m2 = static_cast<float>(c0 - c2);
    }
    // With a2 = g a1 and a3 = g a2 taken out, v2 = s2 + g v1: the output is m0 x + (m1 + m2 g) v1 + m2 s2 and s2 moves
    // by 2 g v1, eight operations a sample.
    struct Step {
        float g1, g2, g, n0, n1, n2;
        float operator()(float input, float& s1, float& s2) const noexcept {
            const float v1 = g1 * s1 + g2 * (input - s2), output = n0 * input + n1 * v1 + n2 * s2;
            s1 = 2.f * v1 - s1;
            s2 += g * v1;
            return output;
        }
    };
    Step step(float gain) const noexcept {
        const float g = a3 / a2;
        return {a1, a2, 2.f * g, m0 * gain, (m1 + m2 * g) * gain, m2 * gain};
    }
    using Move = std::array<float, 4>;
    // Envelopes x and y through rows a and b add to the mid and low mixes and scale the frequency and the damping.
    [[gnu::noinline]] Step step(float gain, const Move& a, const Move& b, float x, float y) const noexcept {
        const auto by = [&](size_t i) { return a[i] * x + b[i] * y; };
        const float h = std::clamp(1.f + by(2), .3f, 3.2f), d = std::clamp(1.f + by(3), .28f, 3.5f);
        const float scale = 1.f / (1.f + (h * h - 1.f) * a3 + (h * d - 1.f) * (1.f - a1 - a3)), g = a3 / a2 * h, low = m2 + by(1);
        return {a1 * scale, a2 * h * scale, 2.f * g, m0 * gain, ((m1 + by(0)) * d + low * g) * gain, low * gain};
    }
    // Sections in pairs, so a sample is loaded and stored once per two; `gain` scales the last section's output. Moved
    // sections take rows 2i and 2i + 1 of `moves`, in their own instance so the plain one compiles as before.
    template <bool moved = false>
    static void process(std::span<LiteBiquad> sections, float* samples, int frames, float gain, const Move* moves = nullptr,
                        float x = 0.f, float y = 0.f) noexcept {
        const auto step = [&](size_t i, float g) {
            if constexpr (moved)
                return sections[i].step(g, moves[2 * i], moves[2 * i + 1], x, y);
            else
                return sections[i].step(g);
        };
        size_t at = 0;
        for (; at + 1 < sections.size(); at += 2) {
            auto &first = sections[at], &second = sections[at + 1];
            const Step one = step(at, 1.f), two = step(at + 1, at + 2 == sections.size() ? gain : 1.f);
            float s1 = first.ic1, s2 = first.ic2, t1 = second.ic1, t2 = second.ic2;
            for (int frame = 0; frame < frames; ++frame)
                samples[frame] = two(one(samples[frame], s1, s2), t1, t2);
            first.ic1 = s1, first.ic2 = s2, second.ic1 = t1, second.ic2 = t2;
        }
        if (at < sections.size()) {
            auto& last = sections[at];
            const Step one = step(at, gain);
            float s1 = last.ic1, s2 = last.ic2;
            for (int frame = 0; frame < frames; ++frame)
                samples[frame] = one(samples[frame], s1, s2);
            last.ic1 = s1, last.ic2 = s2;
        }
    }
    // Simper's coefficients from the prototype's g, k and mix, never through a b/a that float cannot hold.
    void setSvf(float g, float k, float m0In, float m1In, float m2In) noexcept {
        a1 = 1.f / (1.f + g * (g + k)), a2 = g * a1, a3 = g * a2;
        m0 = m0In, m1 = m1In, m2 = m2In;
    }
    void reset() noexcept { ic1 = ic2 = 0.f; }
};

/// `Real` is the biquads' arithmetic: double on desktop, float on the GP-50.
template <class Real, LiteLimits limits>
struct LitePlayer {
    static constexpr int maxBranches = limits.branches;
    static constexpr int maxKernel = limits.kernel;
    static constexpr int maxLayers = limits.layers;
    static constexpr int maxBiquads = limits.biquads;
    static constexpr int maxKnobs = limits.knobs;
    static constexpr int maxCurvePoints = 33;
    // A profile with knob_pairs plays every pair's product as one more knob control, after the knobs.
    static constexpr int knobControls = limits.knobControls;
    static constexpr int sharedControls = 3 + knobControls;
    static constexpr int layerControls = 6;
    static constexpr int maxKfirKnobs = 3;
    // Samples played stage by stage: each stage runs a chunk before the next, the same arithmetic per sample.
    static constexpr int chunk = 64;
    // The GP-50's float build may reorder sums, fold constants and approximate exp; desktop's double build keeps the
    // fitted arithmetic exactly.
    static constexpr bool device = std::is_same_v<Real, float>;

    using Biquad = LiteBiquad<Real>;
    template <class T, size_t N>
    using Table = LiteTable<T, N, limits.sized>;
    // The control signals (low, fast and slow envelope) of each sample of a chunk.
    using Signals = std::array<std::array<float, chunk>, 3>;

    // A preamp's biquad section that its knobs move: dB added and frequency scaled by octaves, per knob control. A table
    // band (a graphic EQ's) follows knob q through sections (g, k, zero k, m0, m2) at evenly spread positions, held in
    // knobOctaves so a device blob keeps its layout.
    struct Band {
        enum class Type { peak, lowCut, lowShelf, table, highShelf } type = Type::peak;
        Real hz = 1000., db = 0., q = .707, lowest = 20., highest = 20000.;
        Table<float, knobControls> knobDb{}, knobOctaves{};
        bool moves = false;
    };

    // The O Squeezer's block VCA (mod_player.h mod_block_vca_run) with its envelope every 8 samples: a soft gain cell
    // x / sqrt(1 + (saturation x)^2) at the law's gain, both ramped across the 8, and the cell's mean |output| as level;
    // expanding (a gate), the mean |input|, no drive and the law over (threshold / level)^4 - 1, a gate's cliff. row
    // (follow): attack and release in log2 per second, threshold, ratio, knee, drive; expand 0 or 1.
    struct Cell {
        std::array<float, 6> row;
        float change, expand, level, gain, saturation;
    };
    // Swept first-order all-pass stages (mod_player.h mod_phaser_run): every 8 samples each stage's coefficient t from
    // its table at the LFO's control plus its signal term m (k + q m), as d = p + r t, fb = r (1 - t^2), a = t. row:
    // the LFO's log2 cycles a sample, centre and swing in table points, the swing's slope over cycles a sample (the
    // LFO's own low-pass), the dry gain and how far the cycle has moved to its knob's. kfirTaps holds the LFO's cycle,
    // the four stages' tables, their p, r, k, q, states and signal terms, the high-pass ahead of them (d, fb, a, state)
    // and the cycle's move. knob_clip sets the loop's gain g (clipDrive - 1) from the stages' end back to before the
    // high-pass, solved without delay per group as mod_phaser_run does.
    struct Sweep {
        std::array<float, 6> row;
        float start, phase, control;
    };
    // An interpolated delay tap (Clouds' FxEngine, Surge's chorus) on an int16 line of `decimation`-sample means, read
    // before it is written, so the delay stays at least a block. Per block the recorded LFO cycle sets the delay at the
    // block's start phase, glided to from the last one across the block. row: the LFO's log2 cycles a sample, the delay's
    // centre and swing in samples, the feedback, dry and wet gains at the knobs (follow). A BBD's compander
    // (mod_player.h's MOD_COMPANDER) is kfirTaps[1]: k, e0, gamma, the detector's mix and gain of the compressor, which
    // runs on the line's samples and detects its own output, then the expander's, which runs on the line's output ahead
    // of the sections and detects it; gain = k (level + e0)^gamma, the expander's taken every four samples.
    struct Tap {
        std::array<float, 6> row;
        float start, phase, delay, sum;
        uint32_t decimation, write, edges;
        float squeeze, swell, swellGain;
    };

    struct Layer {
        int branches = 0, kernelSize = 0, biquadCount = 0;
        bool fir = true, clip = true, biquad = false, rail = false;
        std::array<float, maxBranches> branchGain{}, branchBias{};
        Table<std::array<float, maxKernel>, maxBranches> taps{};
        // The last kernelSize - 1 inputs, oldest first.
        Table<float, maxKernel - 1> history{};
        Table<Biquad, maxBiquads> biquads{};
        // Table clips have no envelope rows. Their knots occupy the first span and clipShape holds the range.
        Table<Table<float, std::max(sharedControls, maxCurvePoints)>, layerControls> controlMix{};
        // Device: per control row the three signal columns of controlMix and the knob columns' sum at the knobs. A
        // modulation part plays no clip, so it keeps its own values there and the blob keeps its layout.
        union {
            std::array<std::array<float, 4>, layerControls> folded{};
            Cell cell;
            Tap tap;
            Sweep sweep;
        };
        float postClipLowLeak = 0.f, inputGain = 1.f, overshootBeta = 0.f;
        float outputGain = 1.f, clipShape = 1.f, clipGateThreshold = .55f;
        float clipGateSharpness = 6.f, textureAmount = 0.f, railLow = 0.f, railHigh = 0.f;
        float previous = 0.f, lowState = 0.f, clipBias = 0.f;
        // The profile's features: sag (own envelope moves the bias), biasEnv (control row 4 does), memory
        // (slow envelope plus row 5 hardens the clip), edge (gated slope texture).
        bool sag = false, biasEnv = false, memory = false, edge = false;
        float sagAmount = 0.f, sagDecay = .988f, sagState = 0.f, hysteresis = 0.f, edgeAmount = 0.f, edgeGain = 4.f;
        int rows = 4, columns = sharedControls;
        // reactive and bassTap sit in knobbed's padding, so a device blob keeps its layout. A reactive layer's sections
        // move by its `folded` rows with the input envelopes (sagAmount, sagDecay, sagState) of the first two table clips.
        // A bass tap low-passes its input into signals[0] for a table clip's bass.
        bool knobbed = false, reactive = false, bassTap = false;
        enum class Part : uint8_t { none, cell, tap, sweep } part = Part::none;
        Real rate = fittedRate;
        Table<Band, maxBiquads> bands{};
        Table<float, knobControls> knobLevelDb{};
        float knobLevel = 1.f;
        // A kfir layer's FIR taps mix one set per corner of its knobs, multilinearly by their positions.
        int kfirKnobCount = 0;
        std::array<int, maxKfirKnobs> kfirKnobs{};
        Table<std::array<float, maxKernel>, 1 << maxKfirKnobs> kfirTaps{};
        // knob_clip: one knob's curves move the clip's drive (log), bias (added) and output (log).
        int clipKnob = -1;
        std::array<int, 3> clipPoints{};
        Table<Table<float, maxCurvePoints>, 3> clipCurves{};
        float clipDrive = 1.f, clipShift = 0.f, clipLevel = 1.f;
        // `exact` designs every section in double; the device's float design moves only the sections its knobs reach.
        template <bool exact = !device>
        LITE_KNOB_MOVE_INLINED void follow(const Table<float, knobControls>& knobs, const std::array<float, maxKnobs>& positions) noexcept;
        void foldKnobs(const Table<float, knobControls>& knobs) noexcept {
            for (size_t output = 0; clip && output < static_cast<size_t>(rows); ++output) {
                float sum = 0.f;
                for (size_t source = 3; source < static_cast<size_t>(columns); ++source)
                    sum += controlMix[output][source] * knobs[source - 3];
                folded[output] = {controlMix[output][0], controlMix[output][1], controlMix[output][2], sum};
            }
            // Every part starts with its six rows.
            for (size_t row = 0; part != Part::none && row < tap.row.size(); ++row) {
                float sum = controlMix[row][0];
                for (size_t source = 3; source < static_cast<size_t>(columns); ++source)
                    sum += controlMix[row][source] * knobs[source - 3];
                tap.row[row] = sum;
            }
        }
        // A table clip plays no FIR, so taps[0] holds its segments as lines (intercept, slope) over the index at its zero and
        // level, the last one repeated up to tableLines so one saturate clamps the index.
        static constexpr int tableLines = maxKernel / 2;
        [[gnu::noinline]] void foldTable() noexcept {
            const auto& knots = controlMix[0];
            const float zero = livewdf::lite::clipTable(knots.data(), static_cast<int>(knots.size()), clipShape).at(clipBias + clipShift);
            const float level = outputGain * clipLevel;
            float* line = taps[0].data();
            for (size_t i = 0; i < tableLines; ++i) {
                const size_t at = std::min(i, knots.size() - 2);
                line[2 * i + 1] = (knots[at + 1] - knots[at]) * level, line[2 * i] = (knots[at] - zero) * level - static_cast<float>(at) * line[2 * i + 1];
            }
        }
        void process(float* samples, int frames, const Signals& signals, const Table<float, knobControls>& knobs,
                     float lowInputGain, float lowAlpha, float maxAlpha) noexcept;
        [[gnu::noinline]] void clipBass(float* samples, int frames, const std::array<float, chunk>& lows, float drive, float bias,
                                        float level) noexcept;
        void playCell(float* samples, int frames) noexcept;
        void playSweep(float* samples, int frames) noexcept;
        void tapRead(float* samples, float* dry, int frames) noexcept;
        void tapWrite(float* samples, const float* dry, int frames) noexcept;
        void reset() noexcept;
    };

    struct Control {
        float lowInputGain = .3f, lowAlpha = .97f, maxAlpha = .99995f;
        float fastAlpha = .65f, slowAlpha = .985f;
        float lowState = 0.f, fastState = 0.f, slowState = 0.f;
        Table<float, knobControls> knobs{};
        void process(const float* input, int frames, Signals& signals) noexcept {
            float low = lowState, fast = fastState, slow = slowState;
            const float lowA = std::clamp(lowAlpha, 0.f, maxAlpha), fastA = std::clamp(fastAlpha, 0.f, maxAlpha), slowA = std::clamp(slowAlpha, 0.f, maxAlpha);
            for (int frame = 0; frame < frames; ++frame) {
                const float magnitude = lite::smoothAbs(input[frame]);
                signals[0][static_cast<size_t>(frame)] = lite::onePole(input[frame] * lowInputGain, lowA, low);
                signals[1][static_cast<size_t>(frame)] = lite::onePole(magnitude, fastA, fast);
                signals[2][static_cast<size_t>(frame)] = lite::onePole(magnitude, slowA, slow);
            }
            lowState = low, fastState = fast, slowState = slow;
        }
        void reset() noexcept { lowState = fastState = slowState = 0.f; }
    };

    void reset() noexcept;
    void process(float* samples, int frames, std::array<float, 4>* history = nullptr, int historyLayer = 0) noexcept;
    bool loaded() const noexcept { return loaded_; }
    /// `position` is on the pot the profile was fitted with.
    LITE_KNOB_MOVE void setKnob(int index, float position) noexcept;
    // A knob move spread over blocks, as a control ramps (the GP-50 rig): followRest() first, then one layer a block.
    bool followLayer(int layer) noexcept {
        if (layer < layerCount_ && layers_[static_cast<size_t>(layer)].knobbed)
            layers_[static_cast<size_t>(layer)].follow(control_.knobs, knobPositions_);
        return layer < layerCount_;
    }
    LITE_KNOB_MOVE void followRest() noexcept;
    // Rigs saved before a full-scale change keep their old value, so the Lite follows the document.
    void followFullScale(double volts) noexcept { gainScale_ *= fitFullScaleVolts_ > 0.f ? static_cast<float>(fitFullScaleVolts_ / volts) : 1.f; }

    Table<Layer, maxLayers> layers_{};
    Control control_{};
    Biquad bandLimit_{};
    std::array<float, maxKnobs> knobDefaults_{}, knobPositions_{};
    Table<Table<float, maxCurvePoints>, maxKnobs> knobCurves_{};
    std::array<int, maxKnobs> knobCurveSizes_{};
    // A knob's level_db: output gain (dB) over its position, folded into zeroFade_ on a knob move. The first
    // powerInputKnobs_ knobs' gains drive layer 4's clip instead (a whole amp's power stage).
    Table<Table<float, maxCurvePoints>, maxKnobs> knobLevelCurves_{};
    // level_map, one more entry after the knobs' level curves so a device blob keeps its layout: n knobs, then a half-dB
    // step per corner of theirs, faded in within 4/255 (a cut) or 16/255 (a boost) of it. Then optionally a pair table:
    // knobs x, y and z (-1: none), the percent of it that drives the power clip, nx, ny, x's and y's knots (position
    // * 255 - 128), the nx * ny half-dB cells over x and y and z's nx cells over x's knots.
    static constexpr size_t maxLevelMap = 440;
    LiteSpan<int8_t, maxLevelMap>& levelMap() noexcept {
        return reinterpret_cast<LiteSpan<int8_t, maxLevelMap>&>(knobLevelCurves_[static_cast<size_t>(knobCount_)]);
    }
    LITE_KNOB_MOVE void mapLevel(float& levelDb, float& driveDb) noexcept;
    [[gnu::noinline]] bool playReactive(Layer& stage, float* block, int n, std::array<float, chunk>& bass,
                                        const std::array<float, 2>& moves) noexcept;
    std::array<int, maxKnobs> knobLevelSizes_{};
    // A knob whose pot changed after the fit, on the device: the fitted pot's position over the panel's (setKnob maps).
    Table<Table<float, maxCurvePoints>, maxKnobs> knobPotCurves_{};
    std::array<int, maxKnobs> knobPotSizes_{};
    LITE_KNOB_MOVE float knobCurve(int index, float position) const noexcept;
    int layerCount_ = 0, knobCount_ = 0;
    bool knobPairs_ = false, knobWarp_ = false;
    std::array<bool, maxKnobs> zeroKnobs_{};
    int8_t powerInputKnobs_ = 0;
    float zeroFade_ = 1.f;
    float gainScale_ = 1.f, fitFullScaleVolts_ = 0.f;
    // skip: an FIR of the input, newest sample first, added after the layers, its gain a curve over one knob.
    int skipKnob_ = -1, skipSize_ = 0, skipPoints_ = 0;
    float skipGain_ = 0.f;
    std::array<float, maxKernel> skipTaps_{};
    std::array<float, maxKernel - 1> skipHistory_{};
    bool bandLimited_ = false;
    std::array<float, maxCurvePoints> skipCurve_{};
    // level_curve: an output gain (dB) over the input's smoothed power (dB), set per block and ramped across it. A GP-50
    // power Lite only hears its preamp's master as input level, so its level follows the master through this curve.
    std::array<float, maxCurvePoints> levelCurve_{};
    int levelPoints_ = 0;
    float levelLowDb_ = 0.f, levelSpanDb_ = 1.f, levelPower_ = 0.f, levelGain_ = 1.f;
    // powerInputKnobs_ and reactive_ (any layer reactive or a bass tap) take padding, so a device blob keeps its layout.
    bool loaded_ = false, knobsMoved_ = false, envelopeInactive_ = false, reactive_ = false;
    // A sized player's tables take `arenaBytes_` of the `arenaCapacity_` bytes after it.
    uint32_t arenaBytes_ = 0, arenaCapacity_ = 0;
    template <class T, size_t N>
    bool size(std::array<T, N>&, size_t count) noexcept { return count <= N; }
    template <class T, size_t N>
    bool size(LiteSpan<T, N>& table, size_t count) noexcept {
        const size_t at = (arenaBytes_ + alignof(T) - 1) / alignof(T) * alignof(T);
        if (count > N || at + count * sizeof(T) > arenaCapacity_)
            return false;
        std::byte* const first = reinterpret_cast<std::byte*>(this) + sizeof(*this) + at;
        for (size_t index = 0; index < count; ++index)
            new (first + index * sizeof(T)) T{};
        table.offset = static_cast<int32_t>(first - reinterpret_cast<std::byte*>(&table));
        table.count = static_cast<uint32_t>(count);
        arenaBytes_ = static_cast<uint32_t>(at + count * sizeof(T));
        return true;
    }
    // Sizes and offsets of the image, so a blob from another layout cannot load.
    static constexpr uint32_t layout() noexcept {
        uint32_t hash = 2166136261u;
        for (const size_t value : {sizeof(LitePlayer), sizeof(Layer), sizeof(Band), sizeof(Biquad), offsetof(LitePlayer, layers_),
                                   offsetof(LitePlayer, control_), offsetof(LitePlayer, knobCurves_), offsetof(LitePlayer, arenaBytes_),
                                   offsetof(Layer, taps), offsetof(Layer, biquads), offsetof(Layer, controlMix), offsetof(Layer, folded),
                                   offsetof(Layer, bands), offsetof(Layer, kfirTaps), offsetof(Layer, clipCurves), offsetof(Band, knobDb)})
            hash = (hash ^ static_cast<uint32_t>(value)) * 16777619u;
        return hash;
    }
};

// The fit's RBJ sections at the playing rate.
template <class Real, LiteLimits limits>
template <bool exact>
void LitePlayer<Real, limits>::Layer::follow(const Table<float, knobControls>& knobs,
                                             const std::array<float, maxKnobs>& positions) noexcept {
    if constexpr (device)
        for (int index = 0; index < biquadCount; ++index)
            if (const auto& band = bands[static_cast<size_t>(index)]; band.type == Band::Type::table) {
                const size_t points = band.knobOctaves.size() / 5;
                const float at = std::clamp(positions[static_cast<size_t>(band.q)], 0.f, 1.f) * static_cast<float>(points - 1);
                const size_t low = std::min(static_cast<size_t>(at), points - 2);
                std::array<float, 5> v;
                for (size_t i = 0; i < v.size(); ++i)
                    v[i] = band.knobOctaves[5 * low + i] + (band.knobOctaves[5 * low + 5 + i] - band.knobOctaves[5 * low + i]) * (at - static_cast<float>(low));
                biquads[static_cast<size_t>(index)].setSvf(v[0], v[1], v[3], v[3] * (v[2] - v[1]), v[4]);
            }
    if (kfirKnobCount > 0) {
        auto& mixed = taps[0];
        mixed.fill(0.f);
        for (int corner = 0; corner < 1 << kfirKnobCount; ++corner) {
            float weight = 1.f;
            for (int k = 0; k < kfirKnobCount; ++k) {
                const float position = positions[static_cast<size_t>(kfirKnobs[static_cast<size_t>(k)])];
                weight *= (corner >> k & 1) != 0 ? position : 1.f - position;
            }
            for (int tap = 0; tap < kernelSize; ++tap)
                mixed[static_cast<size_t>(tap)] += weight * kfirTaps[static_cast<size_t>(corner)][static_cast<size_t>(tap)];
        }
    }
    if (clipKnob >= 0) {
        const auto at = [&](size_t curve) {
            return lite::curveAt(std::span(clipCurves[curve]).first(static_cast<size_t>(clipPoints[curve])),
                                 positions[static_cast<size_t>(clipKnob)]);
        };
        std::array<float, 3> v;
        for (size_t curve = 0; curve < v.size(); ++curve)
            v[curve] = at(curve);
        clipDrive = std::exp(v[0]);
        clipShift = v[1];
        clipLevel = std::exp(v[2]);
        if (rows == 0 && controlMix.size() == 1)
            foldTable();
    }
    if constexpr (!exact) {
        float levelDb = 0.f;
        for (size_t k = 0; k < knobLevelDb.size(); ++k)
            levelDb += knobLevelDb[k] * knobs[k];
        knobLevel = lite::exp2Approx(levelDb * (3.32192809f / 20.f));
        for (int index = 0; index < biquadCount; ++index)
            if (const auto& band = bands[static_cast<size_t>(index)]; band.moves) {
                float db = band.db, octaves = 0.f;
                for (size_t k = 0; k < band.knobDb.size(); ++k) {
                    db += band.knobDb[k] * knobs[k];
                    octaves += band.knobOctaves[k] * knobs[k];
                }
                const float hz = std::min(std::clamp(band.hz * lite::exp2Approx(octaves), band.lowest, band.highest), .45f * rate);
                const float a = lite::exp2Approx(std::clamp(db, -30.f, 30.f) * (3.32192809f / 40.f)), k = 1.f / std::max(band.q, 1e-3f);
                const float g = std::tan(3.14159265f * hz / rate);
                // one setSvf for the four types: inlined four times it no longer fits the DSP's code RAM
                float sg = g, sk = k, m0 = 1.f, m1 = k / a * (a * a - 1.f), m2 = 0.f;
                if (band.type == Band::Type::lowCut)
                    m1 = -k, m2 = -1.f;
                else if (band.type == Band::Type::lowShelf)
                    sg = g / std::sqrt(a), m1 = k * (a - 1.f), m2 = a * a - 1.f;
                else if (band.type == Band::Type::highShelf)
                    sg = g * std::sqrt(a), m0 = a * a, m1 = k * (1.f - a) * a, m2 = 1.f - a * a;
                else
                    sk = k / a;
                biquads[static_cast<size_t>(index)].setSvf(sg, sk, m0, m1, m2);
            }
        return;
    }
    double levelDb = 0.;
    for (size_t k = 0; k < knobLevelDb.size(); ++k)
        levelDb += knobLevelDb[k] * knobs[k];
    knobLevel = static_cast<float>(std::pow(10., levelDb / 20.));
    for (int index = 0; index < biquadCount; ++index) {
        const auto& band = bands[static_cast<size_t>(index)];
        if (band.type == Band::Type::table)
            continue;
        double db = static_cast<double>(band.db), octaves = 0.;
        for (size_t k = 0; k < band.knobDb.size(); ++k) {
            db += band.knobDb[k] * knobs[k];
            octaves += band.knobOctaves[k] * knobs[k];
        }
        const double hz = std::min(std::clamp(static_cast<double>(band.hz) * ::exp2(octaves), static_cast<double>(band.lowest),
                                              static_cast<double>(band.highest)), .45 * static_cast<double>(rate));
        const double w = 2. * 3.141592653589793 * hz / static_cast<double>(rate), cw = std::cos(w);
        const double alpha = std::sin(w) / (2. * std::max(static_cast<double>(band.q), 1e-3));
        const double a = std::pow(10., std::clamp(db, -30., 30.) / 40.);
        std::array<double, 6> k{1. + alpha * a, -2. * cw, 1. - alpha * a, 1. + alpha / a, -2. * cw, 1. - alpha / a};
        if (band.type == Band::Type::lowCut) {
            k = {(1. + cw) * .5, -(1. + cw), (1. + cw) * .5, 1. + alpha, -2. * cw, 1. - alpha};
        } else if (band.type == Band::Type::lowShelf) {
            const double s = 2. * std::sqrt(a) * alpha;
            k = {a * ((a + 1.) - (a - 1.) * cw + s), 2. * a * ((a - 1.) - (a + 1.) * cw), a * ((a + 1.) - (a - 1.) * cw - s),
                 (a + 1.) + (a - 1.) * cw + s, -2. * ((a - 1.) + (a + 1.) * cw), (a + 1.) + (a - 1.) * cw - s};
        } else if (band.type == Band::Type::highShelf) {
            const double s = 2. * std::sqrt(a) * alpha;
            k = {a * ((a + 1.) + (a - 1.) * cw + s), -2. * a * ((a - 1.) + (a + 1.) * cw), a * ((a + 1.) + (a - 1.) * cw - s),
                 (a + 1.) - (a - 1.) * cw + s, 2. * ((a - 1.) - (a + 1.) * cw), (a + 1.) - (a - 1.) * cw - s};
        }
        biquads[static_cast<size_t>(index)].set(k[0] / k[3], k[1] / k[3], k[2] / k[3], k[4] / k[3], k[5] / k[3]);
    }
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::reset() noexcept {
    history.fill(0.f);
    for (auto& section : biquads) section.reset();
    previous = lowState = sagState = 0.f;
    if (part == Part::cell)
        cell.level = 0.f, cell.gain = 1.f, cell.saturation = cell.row[5];
    if (part == Part::sweep)
        sweep.phase = sweep.start, sweep.control = -1.f, std::fill_n(kfirTaps[5].data() + 16, 8, 0.f), kfirTaps[5][27] = 0.f;
    if (part == Part::tap)
        tap.phase = tap.start, tap.delay = tap.sum = tap.squeeze = tap.swell = tap.swellGain = 0.f, tap.write = tap.edges = 0;
}

// The tap reads its line into samples for the layer's sections and keeps the input in dry; tapWrite then mixes the two
// and writes the input plus the feedback of the wet signal. The line holds x * 2^14 with a copy of its first entry after
// its last, and is read at a Q15 position, so a sample is two loads, an integer lerp and one conversion; the wet signal
// stays at 2^29 times its level, which the loader takes out of its feedback and wet gains.
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::tapRead(float* samples, float* dry, int frames) noexcept {
    const float* shape = kfirTaps[0].data();
    const int16_t* line = reinterpret_cast<const int16_t*>(history.data());
    const uint32_t size = 2 * static_cast<uint32_t>(history.size()) - 1, end = size << 15;
    const float at = tap.phase * 32.f, f = at - static_cast<float>(static_cast<int>(at));
    const int i = static_cast<int>(at), j = (i + 1) & 31;
    const float to = tap.row[1] + tap.row[2] * (shape[i] + (shape[j] - shape[i]) * f);
    const float from = tap.delay > 0.f ? tap.delay : to;
    tap.phase += static_cast<float>(frames) * lite::exp2Approx(tap.row[0]);
    tap.phase -= static_cast<float>(static_cast<int>(tap.phase));
    tap.delay = to;
    const float decimation = static_cast<float>(tap.decimation), advance = 1.f / decimation, glide = (to - from) / static_cast<float>(frames);
    float read = static_cast<float>(tap.write + size) + (static_cast<float>(tap.edges) - .5f * (decimation - 1.f) - from - glide) * advance;
    uint32_t position = static_cast<uint32_t>((read < static_cast<float>(size) ? read : read - static_cast<float>(size)) * 32768.f);
    const uint32_t step = static_cast<uint32_t>((1.f - glide) * advance * 32768.f);
    for (int frame = 0; frame < frames; ++frame) {
        const int16_t* pair = line + (position >> 15);
        const int32_t a = pair[0];
        dry[frame] = samples[frame];
        samples[frame] = static_cast<float>(a * 32768 + (pair[1] - a) * static_cast<int32_t>(position & 32767));
        position += step;
        position = position >= end ? position - end : position;
    }
    if (kfirTaps.size() > 1) {
        const float *c = kfirTaps[1].data() + 5, k = c[0], e0 = c[1], gamma = c[2], mix = c[3], detect = c[4];
        float swell = tap.swell, gain = tap.swellGain;
        for (int frame = 0; frame < frames; ++frame) {
            swell += mix * (detect * std::fabs(samples[frame]) - swell);
            if (!(frame & 3))
                gain = k * lite::exp2Approx(gamma * lite::log2Approx(swell + e0));
            samples[frame] *= gain;
        }
        tap.swell = swell, tap.swellGain = gain;
    }
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::tapWrite(float* samples, const float* dry, int frames) noexcept {
    Tap t = tap;
    int16_t* line = reinterpret_cast<int16_t*>(history.data());
    const uint32_t size = 2 * static_cast<uint32_t>(history.size()) - 1;
    const float put = 16384.f / static_cast<float>(t.decimation), *c = kfirTaps.size() > 1 ? kfirTaps[1].data() : nullptr;
    for (int frame = 0; frame < frames; ++frame) {
        const float x = dry[frame], w = samples[frame];
        samples[frame] = t.row[4] * x + t.row[5] * w;
        t.sum += x + t.row[3] * w;
        if (++t.edges < t.decimation)
            continue;
        float v = t.sum * put;
        if (c) {
            v *= c[0] * lite::exp2Approx(c[2] * lite::log2Approx(t.squeeze + c[1]));
            t.squeeze += c[3] * (c[4] * std::fabs(v) - t.squeeze);
        }
#ifdef __ARM_FEATURE_SAT
        line[t.write] = static_cast<int16_t>(__ssat(static_cast<int>(v), 16));
#else
        line[t.write] = static_cast<int16_t>(std::clamp(static_cast<int>(v), -32768, 32767));
#endif
        t.write = t.write + 1 == size ? 0 : t.write + 1;
        t.sum = 0.f, t.edges = 0;
    }
    line[size] = line[0];
    tap.sum = t.sum, tap.squeeze = t.squeeze, tap.write = t.write, tap.edges = t.edges;
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::playSweep(float* samples, int frames) noexcept {
    const float *shape = kfirTaps[0].data(), *move = kfirTaps[6].data();
    float* const k = kfirTaps[5].data();                         // p[4], r[4], k[4], q[4], state[4], m[4]
    const float at = sweep.phase * 32.f, f = at - static_cast<float>(static_cast<int>(at));
    const int i = static_cast<int>(at), j = (i + 1) & 31;
    const float cycles = lite::exp2Approx(sweep.row[0]), swing = sweep.row[2] + sweep.row[3] * cycles;
    const float low = shape[i] + sweep.row[5] * move[i], high = shape[j] + sweep.row[5] * move[j];
    const float to = sweep.row[1] + swing * (low + (high - low) * f), from = sweep.control >= 0.f ? sweep.control : to;
    sweep.phase += static_cast<float>(frames) * cycles;
    sweep.phase -= static_cast<float>(static_cast<int>(sweep.phase));
    sweep.control = to;
    const float glide = (to - from) / static_cast<float>(frames), dry = sweep.row[4], g = clipDrive - 1.f;
    std::array<float, 4> d, fb, a, state;
    std::copy_n(k + 16, 4, state.begin());
    float highPass = k[27];
    for (int start = 0; start < frames; start += 8) {
        const float control = from + glide * static_cast<float>(start + 1);
        for (size_t stage = 0; stage < 4; ++stage) {
            const float m = k[20 + stage], q = std::clamp(control + m * (k[8 + stage] + k[12 + stage] * m), 0.f, 31.f);
            const int low = std::min(static_cast<int>(q), 30);
            const float* table = kfirTaps[1 + stage].data();
            const float t = table[low] + (table[low + 1] - table[low]) * (q - static_cast<float>(low));
            d[stage] = k[stage] + k[4 + stage] * t, fb[stage] = k[4 + stage] * (1.f - t * t), a[stage] = t;
        }
        const float gain = k[24] * d[0] * d[1] * d[2] * d[3], loop = g / (1.f - g * gain);
        std::array<float, 4> mid;
        for (int frame = start; frame < std::min(start + 8, frames); ++frame) {
            float v = samples[frame];
            if (g != 0.f) {
                float held = highPass;
                for (size_t stage = 0; stage < 4; ++stage)
                    held = d[stage] * held + state[stage];
                v += loop * (gain * v + held);
            }
            const float in = k[24] * v + highPass;
            highPass = k[25] * v - k[26] * highPass, v = in;
            for (size_t stage = 0; stage < 4; ++stage) {
                const float y = d[stage] * v + state[stage];
                state[stage] = fb[stage] * v - a[stage] * state[stage];
                mid[stage] = .5f * (v + y), v = y;
            }
            samples[frame] = dry * in + v;
        }
        for (size_t stage = 0; stage < 4; ++stage)
            k[20 + stage] = mid[stage];
    }
    std::copy_n(state.begin(), 4, k + 16);
    k[27] = highPass;
}

// knob_clip moves the cell's level sense (clipDrive) and its output (clipLevel).
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::playCell(float* samples, int frames) noexcept {
    Cell c = cell;
    const auto& [rise, fall, threshold, ratio, knee, drive] = c.row;
    const float change = c.change, expand = c.expand;
    const float eighth = -8.f / static_cast<float>(rate), attack = 1.f - lite::exp2Approx(rise * eighth);
    const float release = 1.f - lite::exp2Approx(fall * eighth);
    for (int at = 0; at < frames; at += 8) {
        const float level = c.level * clipDrive, below = threshold / std::max(level, 1e-9f), below2 = below * below;
        const float over = std::max(expand > 0.f ? below2 * below2 - 1.f : level - threshold, 0.f);
        const float target = 1.f / (1.f + ratio * over * (1.f + knee * over));
        const float saturation = drive * (1.f + change * (1.f - target));
        const float step = (target - c.gain) * .125f, grow = (saturation - c.saturation) * .125f;
        float gain = c.gain, drive = c.saturation, sum = 0.f;
        for (int frame = at; expand > 0.f && frame < std::min(at + 8, frames); ++frame) {
            sum += std::abs(samples[frame]);
            samples[frame] *= gain * clipLevel;
            gain += step;
        }
        for (int frame = at; expand == 0.f && frame < std::min(at + 8, frames); ++frame) {
            const float x = samples[frame], t = drive * x, u = gain * x / std::sqrt(1.f + t * t);
            samples[frame] = u * clipLevel;
            sum += std::abs(u);
            gain += step, drive += grow;
        }
        const float diff = sum * .125f - c.level;
        c.level += (diff > 0.f ? attack : release) * diff;
        c.gain = target, c.saturation = saturation;
    }
    cell.level = c.level, cell.gain = c.gain, cell.saturation = c.saturation;
}

// Row 1 of a table clip: the bass curve over the same knots, then its memory pole, input bias and input drive. The bass
// moves the input and bends the curve by its remembered size; the bend stops at the ends.
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::clipBass(float* samples, int frames, const std::array<float, chunk>& lows, float drive,
                                               float bias, float level) noexcept {
    const auto& knots = controlMix[0];
    const int points = static_cast<int>(knots.size());
    const auto table = livewdf::lite::clipTable(knots.data(), points, clipShape);
    const float* bend = controlMix[1].data();
    const float memory = bend[points], lowBias = bend[points + 1], lowDrive = bend[points + 2];
    const auto segment = [&](float in, int& at) {
        const float q = (in - table.lo) * table.scale;
        at = std::clamp(static_cast<int>(q), 0, points - 2);
        return q - static_cast<float>(at);
    };
    int at;
    float f = segment(bias, at);
    const float zero = knots[at] + f * (knots[at + 1] - knots[at]), rest = bend[at] + std::clamp(f, 0.f, 1.f) * (bend[at + 1] - bend[at]);
    float remembered = previous;
    for (int frame = 0; frame < frames; ++frame) {
        const float bass = lows[static_cast<size_t>(frame)], scale = std::max(.25f, 1.f + lowDrive * bass);
        f = segment((samples[frame] + lowBias * bass) * scale * drive + bias, at);
        const float size = std::min(std::abs(lite::onePole(bass, memory, remembered)) * 8.f, 1.f);
        samples[frame] = (knots[at] + f * (knots[at + 1] - knots[at]) - zero
                          + size * (bend[at] + std::clamp(f, 0.f, 1.f) * (bend[at + 1] - bend[at]) - rest)) * level / scale;
    }
    previous = remembered;
}

// The inputs before `samples` (the last kernelSize - 1, oldest first) and `samples` in one line, as CMSIS-DSP's FIR state.
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::process(
    float* samples, int frames, const Signals& signals, const Table<float, knobControls>& knobs,
    float lowInputGain, float lowAlpha, float maxAlpha) noexcept {
    std::array<float, chunk> dry;
    if (part == Part::tap)
        tapRead(samples, dry.data(), frames);
    if (fir && !(device && branches == 1 && lite_fir_ring(kernelSize, branchBias[0], taps[0].data(), history.data(), samples, frames,
                                                          clip || rail ? branchGain[0] : branchGain[0] * (outputGain * knobLevel)))) {
        // line[0] only feeds the slide after the last tap.
        const size_t kept = static_cast<size_t>(kernelSize - 1);
        std::array<float, maxKernel + chunk> line;
        line[0] = 0.f;
        std::copy_n(history.begin(), kept, line.begin() + 1);
        std::copy_n(samples, frames, line.begin() + 1 + static_cast<std::ptrdiff_t>(kept));
        auto gains = branchGain;
        if (device && !clip && !rail)
            for (auto& gain : gains)
                gain *= outputGain * knobLevel;
        int frame = 0;
        // Four outputs per pass over the taps, each summed in tap order as one output at a time would be.
        for (; frame + 4 <= frames; frame += 4) {
            const float* newest = line.data() + 1 + kept + static_cast<size_t>(frame);
            std::array<float, 4> fast{};
            for (int branch = 0; branch < branches; ++branch) {
                const auto& kernel = taps[static_cast<size_t>(branch)];
                const float bias = branchBias[static_cast<size_t>(branch)], gain = gains[static_cast<size_t>(branch)];
                float s0 = bias, s1 = bias, s2 = bias, s3 = bias;
                float x0 = newest[0], x1 = newest[1], x2 = newest[2], x3 = newest[3];
                int tap = 0;
                // Four taps a pass with the window's registers renamed instead of moved.
                for (; tap + 4 <= kernelSize; tap += 4) {
                    const float* c = kernel.data() + tap;
                    s0 += c[0] * x0, s1 += c[0] * x1, s2 += c[0] * x2, s3 += c[0] * x3, x3 = newest[-tap - 1];
                    s0 += c[1] * x3, s1 += c[1] * x0, s2 += c[1] * x1, s3 += c[1] * x2, x2 = newest[-tap - 2];
                    s0 += c[2] * x2, s1 += c[2] * x3, s2 += c[2] * x0, s3 += c[2] * x1, x1 = newest[-tap - 3];
                    s0 += c[3] * x1, s1 += c[3] * x2, s2 += c[3] * x3, s3 += c[3] * x0, x0 = newest[-tap - 4];
                }
                for (; tap < kernelSize; ++tap) {
                    const float c = kernel[static_cast<size_t>(tap)];
                    s0 += c * x0, s1 += c * x1, s2 += c * x2, s3 += c * x3;
                    x3 = x2, x2 = x1, x1 = x0, x0 = newest[-tap - 1];
                }
                fast[0] += s0 * gain, fast[1] += s1 * gain, fast[2] += s2 * gain, fast[3] += s3 * gain;
            }
            std::copy(fast.begin(), fast.end(), samples + frame);
        }
        for (; frame < frames; ++frame) {
            const float* newest = line.data() + 1 + kept + static_cast<size_t>(frame);
            float fast = 0.f;
            for (int branch = 0; branch < branches; ++branch) {
                const auto& kernel = taps[static_cast<size_t>(branch)];
                float sum = branchBias[static_cast<size_t>(branch)];
                for (int tap = 0; tap < kernelSize; ++tap)
                    sum += kernel[static_cast<size_t>(tap)] * newest[-tap];
                fast += sum * gains[static_cast<size_t>(branch)];
            }
            samples[frame] = fast;
        }
        std::copy_n(line.begin() + 1 + frames, kept, history.begin());
    }
    // The device scales a linear layer's output in its last stage.
    const bool foldTail = device && !clip && !rail;
    if (biquad) {
        if constexpr (device)
            Biquad::process(std::span(biquads).first(static_cast<size_t>(biquadCount)), samples, frames,
                            foldTail ? outputGain * knobLevel : 1.f);
        else
            for (int section = 0; section < biquadCount; ++section)
                biquads[static_cast<size_t>(section)].process(samples, frames);
    }
    if (part == Part::cell) {
        playCell(samples, frames);
        return;
    }
    if (part == Part::tap) {
        tapWrite(samples, dry.data(), frames);
        return;
    }
    if (part == Part::sweep) {
        playSweep(samples, frames);
        return;
    }
    if (rail) {
        for (int frame = 0; frame < frames; ++frame)
            samples[frame] = std::clamp(samples[frame] * outputGain, railLow, railHigh);
        return;
    }
    if (!clip) {
        for (int frame = 0; frame < frames && !foldTail; ++frame)
            samples[frame] = samples[frame] * outputGain * knobLevel;
        return;
    }

    if (rows == 0) {
        const auto& knots = controlMix[0];
        const int points = static_cast<int>(knots.size());
        const auto table = livewdf::lite::clipTable(knots.data(), points, clipShape);
        const float drive = inputGain * clipDrive, bias = clipBias + clipShift, level = outputGain * clipLevel;
        for (int frame = 0; LITE_PLAYER_REACTIVE && sagAmount > 0.f && frame < frames; ++frame)
            sagState = lite::onePole(std::abs(samples[frame]), sagDecay, sagState);
        if (!LITE_PLAYER_REACTIVE || controlMix.size() == 1) {
            const float* line = taps[0].data();
            const float a = drive * table.scale, b = (bias - table.lo) * table.scale;
            for (int frame = 0; frame < frames; ++frame) {
                const float q = samples[frame] * a + b;
                const int at = std::clamp(static_cast<int>(q), 0, tableLines - 1);
                samples[frame] = line[2 * at] + q * line[2 * at + 1];
            }
            return;
        }
        clipBass(samples, frames, signals[0], drive, bias, level);
        return;
    }
    const float shape = std::clamp(clipShape, .25f, 8.f), gateThreshold = std::clamp(clipGateThreshold, .1f, 1.5f);
    const float sharpness = std::clamp(clipGateSharpness, 1.f, 12.f), texture = std::clamp(textureAmount, 0.f, 2.f);
    const float rest = clipBias + clipShift, restAbs = lite::smoothAbs(rest), leak = std::clamp(postClipLowLeak, 0.f, 1.f);
    const float drive = inputGain * clipDrive, level = outputGain * clipLevel;
    const float lowA = std::clamp(lowAlpha, 0.f, maxAlpha), sagA = std::clamp(sagDecay, 0.f, maxAlpha);
    float last = previous, low = lowState, sagged = sagState;
    const auto mix = folded;
    // Device: no gate where the texture is below 1e-3 (it moves the hardness by less).
    const bool gated = !device || texture > 1e-3f || memory || edge;
    if constexpr (device) {
        // A layer whose envelopes move only the drive and bias rows (ungated, it never reads rows 1 and 5): every other
        // control is a per-block constant, so the sample loop is the drive, the bias, the overshoot, the rational clip and the restore.
        bool still = !gated && !sag;
        for (size_t output : {2, 3})
            still = still && mix[output][0] == 0.f && mix[output][1] == 0.f && mix[output][2] == 0.f;
        if (still) {
            const float spike = overshootBeta * std::max(0.f, 1.f + mix[3][3]), bias = rest + (biasEnv ? mix[4][3] : 0.f);
            const float hard = shape * std::max(.25f, 1.f + mix[2][3]), b = 1.f + hard * restAbs, restTerm = rest / b;
            const bool driveMoves = mix[0][0] != 0.f || mix[0][1] != 0.f || mix[0][2] != 0.f;
            const auto play = [&](auto movingBias, auto movingDrive) {
                for (int frame = 0; frame < frames; ++frame) {
                    const auto at = static_cast<size_t>(frame);
                    float c = mix[0][3];
                    if constexpr (decltype(movingDrive)::value)
                        c = c + mix[0][0] * signals[0][at] + mix[0][1] * signals[1][at] + mix[0][2] * signals[2][at];
                    const float driven = samples[frame] * drive * std::max(.25f, 1.f + c);
                    const float spiked = driven + spike * (driven - last);
                    last = driven;
                    float biased = spiked + bias;
                    if constexpr (decltype(movingBias)::value)
                        biased += mix[4][0] * signals[0][at] + mix[4][1] * signals[1][at] + mix[4][2] * signals[2][at];
                    const float clipped = biased / (1.f + hard * lite::smoothAbs(biased)) - restTerm;
                    samples[frame] = (clipped + leak * lite::onePole((spiked - clipped) * lowInputGain, lowA, low)) * level;
                }
            };
            if (biasEnv && (mix[4][0] != 0.f || mix[4][1] != 0.f || mix[4][2] != 0.f))
                play(std::true_type{}, std::true_type{});
            else if (driveMoves)
                play(std::false_type{}, std::true_type{});
            else
                play(std::false_type{}, std::false_type{});
            previous = last, lowState = low;
            return;
        }
    }
    for (int frame = 0; frame < frames; ++frame) {
        const auto at = static_cast<size_t>(frame);
        std::array<float, layerControls> controls{};
        if constexpr (device) {
            const float low = signals[0][at], fast = signals[1][at], slow = signals[2][at];
            for (size_t output = 0; output < layerControls; ++output)
                controls[output] = mix[output][3] + mix[output][0] * low + mix[output][1] * fast + mix[output][2] * slow;
        }
        for (size_t output = 0; output < static_cast<size_t>(device ? 0 : rows); ++output) {
            const auto& mix = controlMix[output];
            float sum = 0.f;
            sum += mix[0] * signals[0][at];
            sum += mix[1] * signals[1][at];
            sum += mix[2] * signals[2][at];
            for (size_t source = 3; source < static_cast<size_t>(columns); ++source)
                sum += mix[source] * knobs[source - 3];
            controls[output] = sum;
        }
        const float driveScale = std::max(.25f, 1.f + controls[0]);
        const float driven = device ? samples[frame] * drive * driveScale : samples[frame] * inputGain * clipDrive * driveScale;
        const float slope = driven - last;
        const float spiked = driven + overshootBeta * std::max(0.f, 1.f + controls[3]) * slope;
        last = driven;
        const float threshold = gateThreshold * std::max(.25f, 1.f + controls[1]);
        float bias = rest;
        if (biasEnv)
            bias += controls[4];
        if (sag)
            bias -= sagAmount * lite::onePole(std::max(0.f, spiked), sagA, sagged);
        float biased = spiked + bias;
        const float gateIn = (lite::smoothAbs(biased) - threshold) * sharpness;
        const float gate = !gated ? 0.f : device ? lite::sigmoidPade(gateIn) : lite::sigmoid(gateIn);
        float hardness = 1.f + controls[2] + texture * gate;
        if (memory)
            hardness += hysteresis * lite::sigmoid((lite::smoothAbs(signals[2][at] + controls[5]) - threshold) * sharpness);
        const float dynamicShape = shape * std::max(.25f, hardness);
        if (edge)
            biased += edgeAmount * gate * std::tanh(edgeGain * slope);
        float clipped;
        if constexpr (device) {  // one division for both terms
            const float a = 1.f + dynamicShape * lite::smoothAbs(biased), b = 1.f + dynamicShape * restAbs;
            clipped = (biased * b - rest * a) / (a * b);
        } else {
            clipped = biased / (1.f + dynamicShape * lite::smoothAbs(biased)) - rest / (1.f + dynamicShape * restAbs);
        }
        const float restored = lite::onePole((spiked - clipped) * lowInputGain, lowA, low);
        samples[frame] = device ? (clipped + leak * restored) * level : (clipped + leak * restored) * outputGain * clipLevel;
    }
    previous = last, lowState = low, sagState = sagged;
}

// A knob drives its control through a fitted taper, sampled at evenly spaced positions. A warped fit samples it at
// (i / (points - 1))^2 instead: a log pot does most of its work near 0, more than one even segment can hold.
template <class Real, LiteLimits limits>
float LitePlayer<Real, limits>::knobCurve(int index, float position) const noexcept {
    const auto points = static_cast<size_t>(knobCurveSizes_[static_cast<size_t>(index)]);
    return lite::curveAt(std::span(knobCurves_[static_cast<size_t>(index)]).first(points),
                         knobWarp_ ? std::sqrt(std::clamp(position, 0.f, 1.f)) : position);
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::setKnob(int index, float position) noexcept {
    if (const auto points = static_cast<size_t>(knobPotSizes_[static_cast<size_t>(index)]); points > 0)
        position = lite::curveAt(std::span(knobPotCurves_[static_cast<size_t>(index)]).first(points), position);
    const float value = knobCurve(index, position) - knobCurve(index, knobDefaults_[static_cast<size_t>(index)]);
    knobsMoved_ |= position != std::exchange(knobPositions_[static_cast<size_t>(index)], position);
    knobsMoved_ |= value != std::exchange(control_.knobs[static_cast<size_t>(index)], value);
    // Pairs in the fit's order (0,1), (0,2) ... (1,2) ...
    for (size_t i = 0, pair = static_cast<size_t>(knobCount_); knobPairs_ && i < static_cast<size_t>(knobCount_); ++i)
        for (size_t j = i + 1; j < static_cast<size_t>(knobCount_); ++j)
            control_.knobs[pair++] = control_.knobs[i] * control_.knobs[j];
}

template <class Real, LiteLimits limits>
#if defined(__arm__) && defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("Os")))
#endif
void LitePlayer<Real, limits>::reset() noexcept {
    control_.reset();
    if constexpr (device) {
        envelopeInactive_ = true;
        for (auto& layer : layers_) {
            if (layer.clip && layer.rows == 0 && layer.controlMix.size() == 1)
                layer.foldTable();
            if (!layer.clip || layer.rows == 0)
                continue;
            envelopeInactive_ &= !layer.sag && !layer.memory && !layer.edge && layer.textureAmount <= 1e-3f;
            for (const auto& mix : layer.folded)
                envelopeInactive_ &= mix[0] == 0.f && mix[1] == 0.f && mix[2] == 0.f;
        }
    }
    bandLimit_.reset();
    skipHistory_.fill(0.f);
    levelPower_ = 0.f;
    for (int index = 0; index < layerCount_; ++index)
        layers_[static_cast<size_t>(index)].reset();
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::followRest() noexcept {
    knobsMoved_ = false;
    if constexpr (device)
        for (int layer = 0; layer < layerCount_; ++layer)
            layers_[static_cast<size_t>(layer)].foldKnobs(control_.knobs);
    if (skipKnob_ >= 0)
        skipGain_ = lite::curveAt(std::span(skipCurve_).first(static_cast<size_t>(skipPoints_)),
                                  knobPositions_[static_cast<size_t>(skipKnob_)]);
    zeroFade_ = 1.f;
    for (size_t knob = 0; knob < static_cast<size_t>(knobCount_); ++knob)
        if (zeroKnobs_[knob])
            zeroFade_ *= std::clamp(knobPositions_[knob] * static_cast<float>(knobCurveSizes_[knob] - 1), 0.f, 1.f);
    float levelDb = 0.f, driveDb = 0.f;
    for (size_t knob = 0; knob < static_cast<size_t>(knobCount_); ++knob)
        if (knobLevelSizes_[knob] > 0)
            (static_cast<int>(knob) < powerInputKnobs_ ? driveDb : levelDb) +=
                lite::curveAt(std::span(knobLevelCurves_[knob]).first(static_cast<size_t>(knobLevelSizes_[knob])), knobPositions_[knob]);
    if (LITE_PLAYER_REACTIVE && knobLevelCurves_.size() > static_cast<size_t>(knobCount_))
        mapLevel(levelDb, driveDb);
    if (LITE_PLAYER_REACTIVE && powerInputKnobs_ > 0) {
        layers_[4].clipDrive = zeroFade_ * std::exp(.115129255f * driveDb);
        zeroFade_ = 1.f;
    }
    zeroFade_ *= std::exp(.115129255f * levelDb);
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::mapLevel(float& levelDb, float& driveDb) noexcept {
    const auto& map = levelMap();
    const int n = map[0];
    float distance = 0.f;
    int corner = 0;
    for (int i = 0; i < n; ++i) {
        const float x = knobPositions_[static_cast<size_t>(map[static_cast<size_t>(1 + i)])];
        distance = std::max(distance, std::min(x, 1.f - x));
        corner = 2 * corner + (x >= .5f);
    }
    if (const size_t end = 1 + static_cast<size_t>(n) + (size_t{1} << n); map.size() > end) {
        const int8_t* pair = map.data() + end;
        const int nx = pair[4], ny = pair[5];
        const int8_t *knots = pair + 6, *cells = knots + nx + ny;
        const auto fraction = [&](int knob, const int8_t* at, int count, int& j) {
            const float x = std::clamp(knobPositions_[static_cast<size_t>(knob)], 0.f, 1.f) * 255.f - 128.f;
            for (j = 0; j < count - 2 && x > at[j + 1]; ++j) {}
            return (x - at[j]) / (at[j + 1] - at[j]);
        };
        int a, b;
        const float u = fraction(pair[0], knots, nx, a), v = fraction(pair[1], knots + nx, ny, b);
        const int8_t* cell = cells + a * ny + b;
        const float low = cell[0] + v * (cell[1] - cell[0]), high = cell[ny] + v * (cell[ny + 1] - cell[ny]);
        float change = low + u * (high - low);
        if (pair[2] >= 0) {
            int j;
            const float r = fraction(pair[2], knots, nx, j);
            change += cells[nx * ny + j] + r * (cells[nx * ny + j + 1] - cells[nx * ny + j]);
        }
        driveDb += .005f * pair[3] * change;
        levelDb += .005f * (100 - pair[3]) * change;
    }
    const int step = map[1 + static_cast<size_t>(n) + static_cast<size_t>(corner)];
    const float w = std::max(0.f, 1.f - distance * (step > 0 ? 63.75f : 15.9375f));
    levelDb += .5f * step * w * w * (3.f - 2.f * w);
}

// Out of process() so the plain path keeps its registers.
template <class Real, LiteLimits limits>
bool LitePlayer<Real, limits>::playReactive(Layer& stage, float* block, int n, std::array<float, chunk>& bass,
                                            const std::array<float, 2>& moves) noexcept {
    if (stage.bassTap)
        for (size_t frame = 0; frame < static_cast<size_t>(n); ++frame)
            bass[frame] = lite::onePole(block[frame], control_.lowAlpha, stage.lowState);
    if (!stage.reactive)
        return false;
    Biquad::template process<true>(std::span(stage.biquads).first(static_cast<size_t>(stage.biquadCount)), block, n,
                                   stage.outputGain * stage.knobLevel, stage.folded.data(), moves[0], moves[1]);
    return true;
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::process(float* samples, int frames, std::array<float, 4>* history, int historyLayer) noexcept {
    if (!loaded_ || samples == nullptr)
        return;
    if (knobsMoved_) {
        for (int layer = 0; followLayer(layer); ++layer) {}
        followRest();
    }
    for (int at = 0; at < frames; at += chunk) {
        float* const block = samples + at;
        const int n = std::min(chunk, frames - at);
        if (bandLimited_) {
            if constexpr (device)
                Biquad::process(std::span(&bandLimit_, 1), block, n, 1.f);
            else
                bandLimit_.process(block, n);
        }
        std::array<float, chunk> input;
        if (skipKnob_ >= 0 || levelPoints_ > 0)
            std::copy_n(block, n, input.begin());
        Signals signals;
        if (!device || !envelopeInactive_ || history)
            control_.process(block, n, signals);

        // The reactive sections move with the table clips' envelopes as the last block left them.
        std::array<float, 2> moves{};
        for (int layer = 0, clips = 0; device && LITE_PLAYER_REACTIVE && reactive_ && layer < layerCount_ && clips < 2; ++layer)
            if (const auto& clip = layers_[static_cast<size_t>(layer)]; clip.clip && clip.rows == 0)
                moves[static_cast<size_t>(clips++)] = std::min(1.f, clip.sagAmount * clip.sagState);
        for (int layer = 0; layer < layerCount_; ++layer) {
            auto& stage = layers_[static_cast<size_t>(layer)];
            if (history != nullptr && layer == historyLayer)
                for (size_t frame = 0; frame < static_cast<size_t>(n); ++frame)
                    history[static_cast<size_t>(at) + frame] = {block[frame], signals[0][frame], signals[1][frame], signals[2][frame]};
            if constexpr (device)
                if (LITE_PLAYER_REACTIVE && reactive_ && playReactive(stage, block, n, signals[0], moves))
                    continue;
            stage.process(block, n, signals, control_.knobs, control_.lowInputGain, control_.lowAlpha, control_.maxAlpha);
        }
        if (skipKnob_ >= 0) {
            const size_t kept = static_cast<size_t>(skipSize_ - 1);
            std::array<float, maxKernel - 1 + chunk> line;
            std::copy_n(skipHistory_.begin(), kept, line.begin());
            std::copy_n(input.begin(), n, line.begin() + static_cast<std::ptrdiff_t>(kept));
            for (int frame = 0; frame < n; ++frame) {
                const float* newest = line.data() + kept + static_cast<size_t>(frame);
                float sum = 0.f;
                for (int tap = 0; tap < skipSize_; ++tap)
                    sum = sum + skipTaps_[static_cast<size_t>(tap)] * newest[-tap];
                block[frame] += skipGain_ * sum;
            }
            std::copy_n(line.begin() + n, kept, skipHistory_.begin());
        }
        if (levelPoints_ == 0) {
            const float gainScale = gainScale_, zeroFade = zeroFade_;
            if (gainScale != 1.f || zeroFade != 1.f)
                for (int frame = 0; frame < n; ++frame)
                    block[frame] = block[frame] * gainScale * zeroFade;
            continue;
        }
        float power = 0.f;
        for (int frame = 0; frame < n; ++frame)
            power += input[static_cast<size_t>(frame)] * input[static_cast<size_t>(frame)];
        power /= static_cast<float>(n);
        levelPower_ += (power > levelPower_ ? .05f : .01f) * (power - levelPower_);
        const float db = lite::curveAt(std::span(levelCurve_).first(static_cast<size_t>(levelPoints_)),
                                       (10.f * std::log10(levelPower_ + 1e-20f) - levelLowDb_) / levelSpanDb_);
        const float target = std::exp(.115129255f * db), step = (target - levelGain_) / static_cast<float>(n);
        for (int frame = 0; frame < n; ++frame)
            block[frame] = block[frame] * gainScale_ * zeroFade_ * (levelGain_ + step * static_cast<float>(frame + 1));
        levelGain_ = target;
    }
}

} // namespace livewdf::gp50
