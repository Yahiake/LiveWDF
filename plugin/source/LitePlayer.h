#pragma once

// The Lite player's per-sample half: plain data and no heap, so the same source plays on desktop, Android and the
// GP-50's Cortex-M4F. Loading a profile (JSON, rate moves, pot changes) is SuperSimplePowerAmp's, on the host.

#include "FittedRate.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <utility>

namespace livewdf {

/// How much a Lite holds; a profile that needs more does not load.
struct LiteLimits {
    int branches, kernel, layers, biquads, knobs, knobControls;
};
inline constexpr LiteLimits desktopLiteLimits{4, 128, 8, 32, 12, 12 + 12 * 11 / 2};

namespace lite {

inline float onePole(float input, float alpha, float maxAlpha, float& state) noexcept {
    alpha = std::clamp(alpha, 0.f, maxAlpha);
    state = alpha * state + (1.f - alpha) * input;
    return state;
}

inline float smoothAbs(float value) noexcept {
    return std::sqrt(value * value + 1.e-6f);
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

/// `Real` is the biquads' arithmetic.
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

    using Biquad = LiteBiquad<Real>;
    // The control signals (low, fast and slow envelope) of each sample of a chunk.
    using Signals = std::array<std::array<float, chunk>, 3>;

    // A preamp's biquad section that its knobs move: dB added and frequency scaled by octaves, per knob control.
    struct Band {
        enum class Type { peak, lowCut, lowShelf } type = Type::peak;
        Real hz = 1000., db = 0., q = .707, lowest = 20., highest = 20000.;
        std::array<float, knobControls> knobDb{}, knobOctaves{};
    };

    struct Layer {
        int branches = 0, kernelSize = 0, biquadCount = 0;
        bool fir = true, clip = true, biquad = false, rail = false, rect = false;
        std::array<float, maxBranches> branchGain{}, branchBias{};
        std::array<std::array<float, maxKernel>, maxBranches> taps{};
        // The last kernelSize - 1 inputs, oldest first.
        std::array<float, maxKernel - 1> history{};
        std::array<Biquad, maxBiquads> biquads{};
        std::array<std::array<float, sharedControls>, layerControls> controlMix{};
        float postClipLowLeak = 0.f, inputGain = 1.f, overshootBeta = 0.f;
        float outputGain = 1.f, clipShape = 1.f, clipKnee = 1.f, clipGateThreshold = .55f;
        float clipGateSharpness = 6.f, textureAmount = 0.f, railLow = 0.f, railHigh = 0.f;
        // The knee's gain over its table's variable, made at load: two std::pow a sample cost more than the rest of the clip.
        static constexpr size_t kneePoints = 1024;
        std::array<float, kneePoints + 1> kneeTable{};
        void tabulateKnee() noexcept {
            const double n = std::clamp(static_cast<double>(clipKnee), .5, 8.);
            for (size_t i = 0; i < kneePoints; ++i) {
                const double r = static_cast<double>(i) / (kneePoints - i), u = r * r;
                kneeTable[i] = static_cast<float>((1 + u) * std::pow(1 + std::pow(u, n), -1 / n));
            }
            kneeTable[kneePoints] = 1.f;
        }
        float previous = 0.f, lowState = 0.f, clipBias = 0.f;
        // The profile's features: sag (own envelope moves the bias), biasEnv (control row 4 does), memory
        // (slow envelope plus row 5 hardens the clip), edge (gated slope texture).
        bool sag = false, biasEnv = false, memory = false, edge = false;
        float sagAmount = 0.f, sagDecay = .988f, sagState = 0.f, hysteresis = 0.f, edgeAmount = 0.f, edgeGain = 4.f;
        int rows = 4, columns = sharedControls;
        bool knobbed = false;
        Real rate = fittedRate;
        std::array<Band, maxBiquads> bands{};
        std::array<float, knobControls> knobLevelDb{};
        float knobLevel = 1.f;
        // A kfir layer's FIR taps mix one set per corner of its knobs, multilinearly by their positions.
        int kfirKnobCount = 0;
        std::array<int, maxKfirKnobs> kfirKnobs{};
        std::array<std::array<float, maxKernel>, 1 << maxKfirKnobs> kfirTaps{};
        // knob_clip: one knob's curves move the clip's drive (log), bias (added) and output (log).
        int clipKnob = -1;
        std::array<int, 3> clipPoints{};
        std::array<std::array<float, maxCurvePoints>, 3> clipCurves{};
        float clipDrive = 1.f, clipShift = 0.f, clipLevel = 1.f;
        // clip_table: the clip is these knots over [-clipRange, clipRange], linear between them and past the ends
        std::array<float, 33> clipTable{};
        int clipTableSize = 0;
        float clipRange = 4.f;
        // rect: two diodes after a phase splitter, gp k(x - tp) + gn k(-x - tn) + leak x;
        // control rows 0-4 move leak, gp, gn, tp, tn.
        float rectGp = 0.f, rectGn = 0.f, rectTp = 0.f, rectTn = 0.f, rectWidth = .01f, rectLeak = 1.f;
        std::array<float, layerControls> controlsAt(size_t at, const Signals& signals,
                                                    const std::array<float, knobControls>& knobs) const noexcept;
        void follow(const std::array<float, knobControls>& knobs, const std::array<float, maxKnobs>& positions) noexcept;
        void process(float* samples, int frames, const Signals& signals, const std::array<float, knobControls>& knobs,
                     float lowInputGain, float lowAlpha, float maxAlpha) noexcept;
        void reset() noexcept;
    };

    struct Control {
        float lowInputGain = .3f, lowAlpha = .97f, maxAlpha = .99995f;
        float fastAlpha = .65f, slowAlpha = .985f;
        float lowState = 0.f, fastState = 0.f, slowState = 0.f;
        std::array<float, knobControls> knobs{};
        void process(const float* input, int frames, Signals& signals) noexcept {
            float low = lowState, fast = fastState, slow = slowState;
            for (int frame = 0; frame < frames; ++frame) {
                const float magnitude = lite::smoothAbs(input[frame]);
                signals[0][static_cast<size_t>(frame)] = lite::onePole(input[frame] * lowInputGain, lowAlpha, maxAlpha, low);
                signals[1][static_cast<size_t>(frame)] = lite::onePole(magnitude, fastAlpha, maxAlpha, fast);
                signals[2][static_cast<size_t>(frame)] = lite::onePole(magnitude, slowAlpha, maxAlpha, slow);
            }
            lowState = low, fastState = fast, slowState = slow;
        }
        void reset() noexcept { lowState = fastState = slowState = 0.f; }
    };

    void reset() noexcept;
    void process(float* samples, int frames, std::array<float, 4>* history = nullptr, int historyLayer = 0) noexcept;
    bool loaded() const noexcept { return loaded_; }
    /// `position` is on the pot the profile was fitted with.
    void setKnob(int index, float position) noexcept;
    // Rigs saved before a full-scale change keep their old value, so the Lite follows the document.
    void followFullScale(double volts) noexcept { gainScale_ *= fitFullScaleVolts_ > 0.f ? static_cast<float>(fitFullScaleVolts_ / volts) : 1.f; }

    std::array<Layer, maxLayers> layers_{};
    Control control_{};
    std::array<float, maxKnobs> knobDefaults_{}, knobPositions_{};
    std::array<std::array<float, maxCurvePoints>, maxKnobs> knobCurves_{};
    std::array<int, maxKnobs> knobCurveSizes_{};
    float knobCurve(int index, float position) const noexcept;
    int layerCount_ = 0, knobCount_ = 0;
    bool knobPairs_ = false, knobWarp_ = false;
    std::array<bool, maxKnobs> zeroKnobs_{};
    float zeroFade_ = 1.f;
    float gainScale_ = 1.f, fitFullScaleVolts_ = 0.f;
    // skip: an FIR of the input, newest sample first, added after the layers, its gain a curve over one knob.
    int skipKnob_ = -1, skipSize_ = 0, skipPoints_ = 0;
    float skipGain_ = 0.f;
    std::array<float, maxKernel> skipTaps_{};
    std::array<float, maxKernel - 1> skipHistory_{};
    bool bandLimited_ = false;
    std::array<float, maxCurvePoints> skipCurve_{};
    bool loaded_ = false, knobsMoved_ = false;
    // Last, so the player ends without tail padding: GCC copies a base that has some through a stack temporary as large as
    // the player, which overflows a loader thread's stack.
    Biquad bandLimit_{};
};

// The fit's RBJ sections at the playing rate.
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::follow(const std::array<float, knobControls>& knobs,
                                             const std::array<float, maxKnobs>& positions) noexcept {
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
        clipDrive = std::exp(at(0));
        clipShift = at(1);
        clipLevel = std::exp(at(2));
    }
    double levelDb = 0.;
    for (size_t k = 0; k < knobLevelDb.size(); ++k)
        levelDb += knobLevelDb[k] * knobs[k];
    knobLevel = static_cast<float>(std::pow(10., levelDb / 20.));
    for (int index = 0; index < biquadCount; ++index) {
        const auto& band = bands[static_cast<size_t>(index)];
        double db = static_cast<double>(band.db), octaves = 0.;
        for (size_t k = 0; k < band.knobDb.size(); ++k) {
            db += band.knobDb[k] * knobs[k];
            octaves += band.knobOctaves[k] * knobs[k];
        }
        const double hz = std::min(std::clamp(static_cast<double>(band.hz) * std::exp2(octaves), static_cast<double>(band.lowest),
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
        }
        biquads[static_cast<size_t>(index)].set(k[0] / k[3], k[1] / k[3], k[2] / k[3], k[4] / k[3], k[5] / k[3]);
    }
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::reset() noexcept {
    history.fill(0.f);
    for (auto& section : biquads) section.reset();
    previous = lowState = sagState = 0.f;
}

template <class Real, LiteLimits limits>
auto LitePlayer<Real, limits>::Layer::controlsAt(size_t at, const Signals& signals,
                                                 const std::array<float, knobControls>& knobs) const noexcept
    -> std::array<float, layerControls> {
    std::array<float, layerControls> controls{};
    for (size_t output = 0; output < static_cast<size_t>(rows); ++output) {
        const auto& mix = controlMix[output];
        float sum = 0.f;
        sum += mix[0] * signals[0][at];
        sum += mix[1] * signals[1][at];
        sum += mix[2] * signals[2][at];
        for (size_t source = 3; source < static_cast<size_t>(columns); ++source)
            sum += mix[source] * knobs[source - 3];
        controls[output] = sum;
    }
    return controls;
}

// The inputs before `samples` (the last kernelSize - 1, oldest first) and `samples` in one line, as CMSIS-DSP's FIR state.
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::process(
    float* samples, int frames, const Signals& signals, const std::array<float, knobControls>& knobs,
    float lowInputGain, float lowAlpha, float maxAlpha) noexcept {
    if (fir) {
        // line[0] only feeds the slide after the last tap.
        const size_t kept = static_cast<size_t>(kernelSize - 1);
        std::array<float, maxKernel + chunk> line;
        line[0] = 0.f;
        std::copy_n(history.begin(), kept, line.begin() + 1);
        std::copy_n(samples, frames, line.begin() + 1 + static_cast<std::ptrdiff_t>(kept));
        int frame = 0;
        // Four outputs per pass over the taps, each summed in tap order as one output at a time would be.
        for (; frame + 4 <= frames; frame += 4) {
            const float* newest = line.data() + 1 + kept + static_cast<size_t>(frame);
            std::array<float, 4> fast{};
            for (int branch = 0; branch < branches; ++branch) {
                const auto& kernel = taps[static_cast<size_t>(branch)];
                const float bias = branchBias[static_cast<size_t>(branch)], gain = branchGain[static_cast<size_t>(branch)];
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
                fast += sum * branchGain[static_cast<size_t>(branch)];
            }
            samples[frame] = fast;
        }
        std::copy_n(line.begin() + 1 + frames, kept, history.begin());
    }
    if (biquad)
        for (int section = 0; section < biquadCount; ++section)
            biquads[static_cast<size_t>(section)].process(samples, frames);
    if (rail) {
        for (int frame = 0; frame < frames; ++frame)
            samples[frame] = std::clamp(samples[frame] * outputGain, railLow, railHigh);
        return;
    }
    if (rect) {
        const float w2 = rectWidth * rectWidth;
        const auto knee = [w2](float u) { return .5f * (u + std::sqrt(u * u + w2)); };
        for (int frame = 0; frame < frames; ++frame) {
            const auto c = controlsAt(static_cast<size_t>(frame), signals, knobs);
            const float x = samples[frame], tp = rectTp + c[3], tn = rectTn + c[4];
            samples[frame] = ((rectGp + c[1]) * (knee(x - tp) - knee(-tp)) + (rectGn + c[2]) * (knee(-x - tn) - knee(-tn))
                              + (rectLeak + c[0]) * x) * outputGain;
        }
        return;
    }
    if (!clip) {
        for (int frame = 0; frame < frames; ++frame)
            samples[frame] = samples[frame] * outputGain * knobLevel;
        return;
    }

    if (clipTableSize) {
        const float h = static_cast<float>(clipTableSize - 1) / (2.f * clipRange);
        const auto table = [&](float u) {
            const float q = (u + clipRange) * h;
            const int k = std::clamp(static_cast<int>(std::floor(q)), 0, clipTableSize - 2);
            return clipTable[static_cast<size_t>(k)] + (clipTable[static_cast<size_t>(k + 1)] - clipTable[static_cast<size_t>(k)]) * (q - static_cast<float>(k));
        };
        const float rest = clipBias + clipShift, zero = table(rest), drive = inputGain * clipDrive, level = outputGain * clipLevel;
        for (int frame = 0; frame < frames; ++frame)
            samples[frame] = (table(samples[frame] * drive + rest) - zero) * level;
        return;
    }
    const float shape = std::clamp(clipShape, .25f, 8.f), gateThreshold = std::clamp(clipGateThreshold, .1f, 1.5f);
    const float sharpness = std::clamp(clipGateSharpness, 1.f, 12.f), texture = std::clamp(textureAmount, 0.f, 2.f);
    const float rest = clipBias + clipShift, restAbs = lite::smoothAbs(rest), leak = std::clamp(postClipLowLeak, 0.f, 1.f);
    const float knee = std::clamp(clipKnee, .5f, 8.f);
    const auto gain = [this](float u) {  // (1 + u^n)^(-1/n) = h(v) / (1 + u), h tabulated over v = sqrt(u) / (1 + sqrt(u))
        const float r = std::sqrt(u), v = r / (1.f + r) * kneePoints;
        const auto i = std::min(static_cast<size_t>(v), size_t{kneePoints - 1});
        return (kneeTable[i] + (kneeTable[i + 1] - kneeTable[i]) * (v - static_cast<float>(i))) / (1.f + u);
    };
    float last = previous, low = lowState, sagged = sagState;
    for (int frame = 0; frame < frames; ++frame) {
        const auto at = static_cast<size_t>(frame);
        const auto controls = controlsAt(at, signals, knobs);
        const float driveScale = std::max(.25f, 1.f + controls[0]);
        const float driven = samples[frame] * inputGain * clipDrive * driveScale;
        const float slope = driven - last;
        const float spiked = driven + overshootBeta * std::max(0.f, 1.f + controls[3]) * slope;
        last = driven;
        const float threshold = gateThreshold * std::max(.25f, 1.f + controls[1]);
        float bias = rest;
        if (biasEnv)
            bias += controls[4];
        if (sag)
            bias -= sagAmount * lite::onePole(std::max(0.f, spiked), sagDecay, maxAlpha, sagged);
        float biased = spiked + bias;
        const float gateIn = (lite::smoothAbs(biased) - threshold) * sharpness;
        const float gate = lite::sigmoid(gateIn);
        float hardness = 1.f + controls[2] + texture * gate;
        if (memory)
            hardness += hysteresis * lite::sigmoid((lite::smoothAbs(signals[2][at] + controls[5]) - threshold) * sharpness);
        const float dynamicShape = shape * std::max(.25f, hardness);
        if (edge)
            biased += edgeAmount * gate * std::tanh(edgeGain * slope);
        const float clipped = knee == 1.f ? biased / (1.f + dynamicShape * lite::smoothAbs(biased)) - rest / (1.f + dynamicShape * restAbs)
                                          : biased * gain(dynamicShape * lite::smoothAbs(biased)) - rest * gain(dynamicShape * restAbs);
        const float restored = lite::onePole((spiked - clipped) * lowInputGain, lowAlpha, maxAlpha, low);
        samples[frame] = (clipped + leak * restored) * outputGain * clipLevel;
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
    const float value = knobCurve(index, position) - knobCurve(index, knobDefaults_[static_cast<size_t>(index)]);
    knobsMoved_ |= position != std::exchange(knobPositions_[static_cast<size_t>(index)], position);
    knobsMoved_ |= value != std::exchange(control_.knobs[static_cast<size_t>(index)], value);
    // Pairs in the fit's order (0,1), (0,2) ... (1,2) ...
    for (size_t i = 0, pair = static_cast<size_t>(knobCount_); knobPairs_ && i < static_cast<size_t>(knobCount_); ++i)
        for (size_t j = i + 1; j < static_cast<size_t>(knobCount_); ++j)
            control_.knobs[pair++] = control_.knobs[i] * control_.knobs[j];
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::reset() noexcept {
    control_.reset();
    bandLimit_.reset();
    skipHistory_.fill(0.f);
    for (int index = 0; index < layerCount_; ++index)
        layers_[static_cast<size_t>(index)].reset();
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::process(float* samples, int frames, std::array<float, 4>* history, int historyLayer) noexcept {
    if (!loaded_ || samples == nullptr)
        return;
    if (std::exchange(knobsMoved_, false)) {
        for (int layer = 0; layer < layerCount_; ++layer)
            if (layers_[static_cast<size_t>(layer)].knobbed)
                layers_[static_cast<size_t>(layer)].follow(control_.knobs, knobPositions_);
        if (skipKnob_ >= 0)
            skipGain_ = lite::curveAt(std::span(skipCurve_).first(static_cast<size_t>(skipPoints_)),
                                      knobPositions_[static_cast<size_t>(skipKnob_)]);
        zeroFade_ = 1.f;
        for (size_t knob = 0; knob < static_cast<size_t>(knobCount_); ++knob)
            if (zeroKnobs_[knob])
                zeroFade_ *= std::clamp(knobPositions_[knob] * static_cast<float>(knobCurveSizes_[knob] - 1), 0.f, 1.f);
    }
    for (int at = 0; at < frames; at += chunk) {
        float* const block = samples + at;
        const int n = std::min(chunk, frames - at);
        if (bandLimited_)
            bandLimit_.process(block, n);
        std::array<float, chunk> input;
        std::copy_n(block, n, input.begin());
        Signals signals;
        control_.process(block, n, signals);
        for (int layer = 0; layer < layerCount_; ++layer) {
            if (history != nullptr && layer == historyLayer)
                for (size_t frame = 0; frame < static_cast<size_t>(n); ++frame)
                    history[static_cast<size_t>(at) + frame] = {block[frame], signals[0][frame], signals[1][frame], signals[2][frame]};
            layers_[static_cast<size_t>(layer)].process(
                block, n, signals, control_.knobs, control_.lowInputGain, control_.lowAlpha, control_.maxAlpha);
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
        for (int frame = 0; frame < n; ++frame)
            block[frame] = block[frame] * gainScale_ * zeroFade_;
    }
}

} // namespace livewdf
