#pragma once

// The Lite player's per-sample half: plain data and no heap, so the same source plays on desktop, Android and the
// GP-50's Cortex-M4F. Loading a profile (JSON, rate moves, pot changes) is SuperSimplePowerAmp's, on the host.

#include "FittedRate.h"
#include "GainLite.h"
#include "wdf/RuntimeKernelsX86.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>
#include <utility>

namespace livewdf {

/// How much a Lite holds; a profile that needs more does not load.
struct LiteLimits {
    int branches, kernel, layers, biquads, knobs, knobControls;
};
inline constexpr LiteLimits desktopLiteLimits{1, 128, 8, 32, 12, 12 + 12 * 11 / 2};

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

} // namespace lite

/// A b/a section, transposed direct form II.
template <class Real>
struct LiteBiquad {
    Real b0 = Real{} + 1., b1{}, b2{}, a1{}, a2{};
    Real z1{}, z2{};
    void set(double b0In, double b1In, double b2In, double a1In, double a2In) noexcept {
        b0 = static_cast<Real>(b0In), b1 = static_cast<Real>(b1In), b2 = static_cast<Real>(b2In);
        a1 = static_cast<Real>(a1In), a2 = static_cast<Real>(a2In);
    }
    lite::Coefficients<Real> coefficients() const noexcept { return {b0, b1, b2, a1, a2}; }
    void process(float* samples, int frames) noexcept { lite::section(coefficients(), z1, z2, samples, samples, frames); }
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
        lite::Shape type = lite::Shape::peak;
        Real hz = 1000., db = 0., q = .707, lowest = 20., highest = 20000.;
        std::array<float, knobControls> knobDb{}, knobOctaves{};
    };

    struct Layer {
        int branches = 0, kernelSize = 0, biquadCount = 0;
        bool fir = true, clip = true, biquad = false, rail = false, rect = false;
        std::array<float, maxBranches> branchGain{};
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
        // clip_table: the clip is these knots over [-clipRange, clipRange], linear between them (clip_smooth: their monotone
        // cubic, made at load and when the knots move) and past the ends
        std::array<float, 33> clipTable{};
        std::array<wdf::Hermite<float>, 33> clipCubic{};
        int clipTableSize = 0;
        bool clipSmooth = false;
        void tabulateClip() noexcept {
            if (clipSmooth)
                lite::clipTable(clipTable.data(), clipTableSize, clipRange).monotone(clipCubic.data());
        }
        lite::Knots<float> clipKnots() const noexcept {
            return lite::clipTable(clipTable.data(), clipTableSize, clipRange, clipSmooth ? clipCubic.data() : nullptr);
        }
        float clipRange = 4.f, sagDepth = 0.f, sagLevel = 0.f;  // lite::Sag on the table clip
        // rect: two diodes after a phase splitter, gp k(x - tp) + gn k(-x - tn) + leak x;
        // control rows 0-4 move leak, gp, gn, tp, tn.
        float rectGp = 0.f, rectGn = 0.f, rectTp = 0.f, rectTn = 0.f, rectWidth = .01f, rectLeak = 1.f;
        std::array<float, layerControls> controlsAt(size_t at, const Signals& signals,
                                                    const std::array<float, knobControls>& knobs) const noexcept;
        void follow(const std::array<float, knobControls>& knobs, const std::array<float, maxKnobs>& positions) noexcept;
        // `twin` is the other lane's, when a Sample holds both.
        template <size_t size, class Sample> static void chain(Biquad* sections, Biquad* twin, Sample* samples, int frames) noexcept;
        template <class Sample> void playBiquads(Layer* twin, Sample* wide, int frames) noexcept;
        void playLevel(float* samples, int frames) const noexcept;
        void process(float* samples, int frames, const Signals& signals, const std::array<float, knobControls>& knobs,
                     float lowInputGain, float lowAlpha, float maxAlpha) noexcept;
        void reset() noexcept;
        bool readsControls() const noexcept { return !rail && (rect || (clip && clipTableSize == 0)); }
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
    /// `process` on this lane and on `twin`.
    void processBoth(float* samples, LitePlayer& twin, float* twinSamples, int frames) noexcept;
    bool loaded() const noexcept { return loaded_; }
    /// Every layer, used or not, so a throw's Lite takes over where another one stood.
    template <class Walk> void walkState(Walk& walk) {
        for (auto& layer : layers_) {
            walk(layer.history), walk(layer.previous), walk(layer.lowState), walk(layer.sagState), walk(layer.sagLevel);
            for (auto& section : layer.biquads)
                walk(section.z1), walk(section.z2);
        }
        walk(control_.lowState), walk(control_.fastState), walk(control_.slowState);
        walk(skipHistory_), walk(bandLimit_.z1), walk(bandLimit_.z2);
    }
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
            const float weight = lite::cornerWeight(corner, kfirKnobCount, [&](int k) { return positions[static_cast<size_t>(kfirKnobs[static_cast<size_t>(k)])]; });
            for (int tap = 0; tap < kernelSize; ++tap)
                mixed[static_cast<size_t>(tap)] += weight * kfirTaps[static_cast<size_t>(corner)][static_cast<size_t>(tap)];
        }
    }
    if (clipKnob >= 0) {
        const auto at = [&](size_t curve) {
            return lite::curve(clipCurves[curve].data(), clipPoints[curve]).at(lite::onCurve(positions[static_cast<size_t>(clipKnob)]));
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
        const auto c = lite::rbj(band.type, hz, std::clamp(db, -30., 30.), std::max(static_cast<double>(band.q), 1e-3), static_cast<double>(rate));
        biquads[static_cast<size_t>(index)].set(c[0], c[1], c[2], c[3], c[4]);
    }
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::reset() noexcept {
    history.fill(0.f);
    for (auto& section : biquads) section.reset();
    previous = lowState = sagState = sagLevel = 0.f;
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

// A few sections in a row over a block with their state in registers: one section's adds wait on each other, a few
// sections' overlap.
template <class Real, LiteLimits limits>
template <size_t size, class Sample>
void LitePlayer<Real, limits>::Layer::chain(Biquad* sections, Biquad* twin, Sample* samples, int frames) noexcept {
    std::array<LiteBiquad<Sample>, size> group;
    if constexpr (std::is_same_v<Sample, Real>)
        std::copy_n(sections, size, group.begin());
    else
        std::transform(sections, sections + size, twin, group.begin(), [](const Biquad& a, const Biquad& b) {
            return LiteBiquad<Sample>{{a.b0, b.b0}, {a.b1, b.b1}, {a.b2, b.b2}, {a.a1, b.a1}, {a.a2, b.a2}, {a.z1, b.z1}, {a.z2, b.z2}};
        });
    for (int frame = 0; frame < frames; ++frame) {
        Sample x = samples[frame];
        for (auto& b : group) {
            const Sample out = b.b0 * x + b.z1;
            b.z1 = b.b1 * x - b.a1 * out + b.z2;
            b.z2 = b.b2 * x - b.a2 * out;
            x = out;
        }
        samples[frame] = x;
    }
    if constexpr (std::is_same_v<Sample, Real>)
        std::copy_n(group.begin(), size, sections);
    else
        for (size_t i = 0; i < size; ++i) {
            sections[i].z1 = group[i].z1[0], sections[i].z2 = group[i].z2[0];
            twin[i].z1 = group[i].z1[1], twin[i].z2 = group[i].z2[1];
        }
}

template <class Real, LiteLimits limits>
template <class Sample>
void LitePlayer<Real, limits>::Layer::playBiquads(Layer* twin, Sample* wide, int frames) noexcept {
    // In as few groups of up to four as hold them, of even size: a lone last section would wait on itself.
    for (int first = 0, groups = (biquadCount + 3) / 4; groups > 0; --groups) {
        const int size = (biquadCount - first + groups - 1) / groups;
        Biquad* const sections = &biquads[static_cast<size_t>(first)];
        Biquad* const others = twin ? &twin->biquads[static_cast<size_t>(first)] : nullptr;
        switch (size) {
            case 1: chain<1>(sections, others, wide, frames); break;
            case 2: chain<2>(sections, others, wide, frames); break;
            case 3: chain<3>(sections, others, wide, frames); break;
            case 4: chain<4>(sections, others, wide, frames); break;
        }
        first += size;
    }
}

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::playLevel(float* samples, int frames) const noexcept {
    for (int frame = 0; frame < frames; ++frame)
        samples[frame] = rail ? std::clamp(samples[frame] * outputGain, railLow, railHigh) : samples[frame] * outputGain * knobLevel;
}

// The inputs before `samples` (the last kernelSize - 1, oldest first) and `samples` in one line, as CMSIS-DSP's FIR state.
template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::Layer::process(
    float* samples, int frames, const Signals& signals, const std::array<float, knobControls>& knobs,
    float lowInputGain, float lowAlpha, float maxAlpha) noexcept {
    if (fir) {
        const size_t kept = static_cast<size_t>(kernelSize - 1);
        std::array<float, maxKernel + chunk> line;
        line[0] = 0.f;
        std::copy_n(history.begin(), kept, line.begin() + 1);
        std::copy_n(samples, frames, line.begin() + 1 + static_cast<std::ptrdiff_t>(kept));
#ifdef LIVEWDF_HAS_AVX2_KERNELS
        if (const auto fast = wdf::detail::runtimeKernels().fir)
            fast(taps[0].data(), kernelSize, branchGain[0], line.data() + 1 + kept, samples, frames);
        else
#endif
            lite::fir(taps[0].data(), kernelSize, branchGain[0], line.data() + 1 + kept, samples, frames);
        std::copy_n(line.begin() + 1 + frames, kept, history.begin());
    }
    if (biquad) {
        std::array<Real, chunk> wide;
        std::copy_n(samples, frames, wide.begin());
        playBiquads(nullptr, wide.data(), frames);
        for (int frame = 0; frame < frames; ++frame)
            samples[frame] = static_cast<float>(wide[static_cast<size_t>(frame)]);
    }
    if (rail || (!rect && !clip))
        return playLevel(samples, frames);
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
    if (clipTableSize) {
        const lite::Sag sag(static_cast<double>(rate));
        lite::clip(clipKnots(), inputGain * clipDrive, clipBias + clipShift, outputGain * clipLevel,
                   samples, samples, frames, sagDepth != 0.f ? &sag : nullptr, sagDepth, &sagLevel);
        return;
    }
    const float shape = std::clamp(clipShape, .25f, 8.f), gateThreshold = std::clamp(clipGateThreshold, .1f, 1.5f);
    const float sharpness = std::clamp(clipGateSharpness, 1.f, 12.f), texture = std::clamp(textureAmount, 0.f, 2.f);
    const float rest = clipBias + clipShift, restAbs = lite::smoothAbs(rest), leak = std::clamp(postClipLowLeak, 0.f, 1.f);
    const float knee = std::clamp(clipKnee, .5f, 8.f);
    const auto kneeCurve = lite::Knots<float>::over(kneeTable, 0.f, 1.f);
    const auto gain = [&kneeCurve](float u) {  // (1 + u^n)^(-1/n) = h(v) / (1 + u), h tabulated over v = sqrt(u) / (1 + sqrt(u))
        const float r = std::sqrt(u);
        return kneeCurve.at(r / (1.f + r)) / (1.f + u);
    };
    // In passes over the block, so that all but the detectors, exp and tanh run several samples at once.
    using Block = std::array<float, chunk>;
    std::array<Block, layerControls> controls;
    for (size_t output = 0; output < layerControls; ++output) {
        const auto& mix = controlMix[output];
        float held = 0.f;
        for (size_t source = 3; output < static_cast<size_t>(rows) && source < static_cast<size_t>(columns); ++source)
            held += mix[source] * knobs[source - 3];
        const std::array<float, 3> m = output < static_cast<size_t>(rows) ? std::array{mix[0], mix[1], mix[2]} : std::array{0.f, 0.f, 0.f};
        for (int frame = 0; frame < frames; ++frame)
            controls[output][frame] = m[0] * signals[0][frame] + m[1] * signals[1][frame] + m[2] * signals[2][frame] + held;
    }
    Block driven, slope, spiked, bias, biased, threshold, gate, hardness, clipped;
    for (int frame = 0; frame < frames; ++frame)
        driven[frame] = samples[frame] * inputGain * clipDrive * std::max(.25f, 1.f + controls[0][frame]);
    for (int frame = 0; frame < frames; ++frame) {
        slope[frame] = driven[frame] - (frame ? driven[frame - 1] : previous);
        spiked[frame] = driven[frame] + overshootBeta * std::max(0.f, 1.f + controls[3][frame]) * slope[frame];
        bias[frame] = biasEnv ? rest + controls[4][frame] : rest;
    }
    if (frames)
        previous = driven[frames - 1];
    float sagged = sagState, low = lowState;
    for (int frame = 0; sag && frame < frames; ++frame)
        bias[frame] -= sagAmount * lite::onePole(std::max(0.f, spiked[frame]), sagDecay, maxAlpha, sagged);
    for (int frame = 0; frame < frames; ++frame) {
        biased[frame] = spiked[frame] + bias[frame];
        threshold[frame] = gateThreshold * std::max(.25f, 1.f + controls[1][frame]);
        gate[frame] = (lite::smoothAbs(biased[frame]) - threshold[frame]) * sharpness;
    }
    for (int frame = 0; frame < frames; ++frame)
        gate[frame] = lite::sigmoid(gate[frame]);
    for (int frame = 0; frame < frames; ++frame)
        hardness[frame] = 1.f + controls[2][frame] + texture * gate[frame];
    for (int frame = 0; memory && frame < frames; ++frame)
        hardness[frame] += hysteresis * lite::sigmoid((lite::smoothAbs(signals[2][frame] + controls[5][frame]) - threshold[frame]) * sharpness);
    for (int frame = 0; edge && frame < frames; ++frame)
        biased[frame] += edgeAmount * gate[frame] * std::tanh(edgeGain * slope[frame]);
    for (int frame = 0; knee == 1.f && frame < frames; ++frame) {
        const float dynamicShape = shape * std::max(.25f, hardness[frame]);
        clipped[frame] = biased[frame] / (1.f + dynamicShape * lite::smoothAbs(biased[frame])) - rest / (1.f + dynamicShape * restAbs);
    }
    for (int frame = 0; knee != 1.f && frame < frames; ++frame) {
        const float dynamicShape = shape * std::max(.25f, hardness[frame]);
        clipped[frame] = biased[frame] * gain(dynamicShape * lite::smoothAbs(biased[frame])) - rest * gain(dynamicShape * restAbs);
    }
    for (int frame = 0; frame < frames; ++frame) {
        const float restored = lite::onePole((spiked[frame] - clipped[frame]) * lowInputGain, lowAlpha, maxAlpha, low);
        samples[frame] = (clipped[frame] + leak * restored) * outputGain * clipLevel;
    }
    sagState = sagged, lowState = low;
}

// A knob drives its control through a fitted taper.
template <class Real, LiteLimits limits>
float LitePlayer<Real, limits>::knobCurve(int index, float position) const noexcept {
    return lite::curve(knobCurves_[static_cast<size_t>(index)].data(), knobCurveSizes_[static_cast<size_t>(index)]).at(lite::onCurve(position, knobWarp_));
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
            skipGain_ = lite::curve(skipCurve_.data(), skipPoints_).at(lite::onCurve(knobPositions_[static_cast<size_t>(skipKnob_)]));
        zeroFade_ = 1.f;
        for (size_t knob = 0; knob < static_cast<size_t>(knobCount_); ++knob)
            if (zeroKnobs_[knob])
                zeroFade_ *= std::clamp(knobPositions_[knob] * static_cast<float>(knobCurveSizes_[knob] - 1), 0.f, 1.f);
    }
    const bool controlled = history != nullptr || std::any_of(layers_.begin(), layers_.begin() + layerCount_, [](const Layer& layer) { return layer.readsControls(); });
    for (int at = 0; at < frames; at += chunk) {
        float* const block = samples + at;
        const int n = std::min(chunk, frames - at);
        if (bandLimited_)
            bandLimit_.process(block, n);
        std::array<float, chunk> input;
        if (skipKnob_ >= 0)
            std::copy_n(block, n, input.begin());
        Signals signals;
        if (controlled)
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

template <class Real, LiteLimits limits>
void LitePlayer<Real, limits>::processBoth(float* samples, LitePlayer& twin, float* twinSamples, int frames) noexcept {
#ifdef __GNUC__ // MSVC has no vector types; there each lane plays alone
    // Sections with a rail or a level behind them, or an FIR, which is all an EQ derives to.
    const bool paired = loaded_ && twin.loaded_ && !bandLimited_ && !twin.bandLimited_ && knobCount_ + twin.knobCount_ == 0
        && std::equal(layers_.begin(), layers_.begin() + layerCount_, twin.layers_.begin(), twin.layers_.begin() + twin.layerCount_,
                      [](const Layer& a, const Layer& b) { return a.fir == b.fir && a.biquad == b.biquad && a.biquad != a.fir && a.biquadCount == b.biquadCount && !a.clip && !b.clip && !a.rect; });
    for (; paired && frames > 0; samples += chunk, twinSamples += chunk, frames -= chunk) {
        const int count = std::min(chunk, frames);
        for (size_t layer = 0; layer < static_cast<size_t>(layerCount_); ++layer) {
            if (layers_[layer].fir) {
                for (auto [player, played] : {std::pair{this, samples}, {&twin, twinSamples}})
                    player->layers_[layer].process(played, count, {}, player->control_.knobs, 0.f, 0.f, 0.f);
                continue;
            }
            typedef double Lanes __attribute__((vector_size(16)));
            std::array<Lanes, chunk> wide;
            for (int frame = 0; frame < count; ++frame)
                wide[static_cast<size_t>(frame)] = Lanes{samples[frame], twinSamples[frame]};
            layers_[layer].playBiquads(&twin.layers_[layer], wide.data(), count);
            for (int frame = 0; frame < count; ++frame)
                samples[frame] = static_cast<float>(wide[static_cast<size_t>(frame)][0]), twinSamples[frame] = static_cast<float>(wide[static_cast<size_t>(frame)][1]);
            layers_[layer].playLevel(samples, count);
            twin.layers_[layer].playLevel(twinSamples, count);
        }
        for (int frame = 0; frame < count; ++frame)
            samples[frame] = samples[frame] * gainScale_ * zeroFade_, twinSamples[frame] = twinSamples[frame] * twin.gainScale_ * twin.zeroFade_;
    }
    if (paired)
        return;
#endif
    process(samples, frames);
    twin.process(twinSamples, frames);
}

} // namespace livewdf
