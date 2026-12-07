#pragma once

#include "FittedRate.h"

#include <array>
#include <limits>
#include <string>

namespace wdf {
enum class PotTaper;
namespace json { struct Value; }
}

namespace livewdf {

/// A knob whose pot changed taper or turned round after its Lite was fitted, while the circuit stayed the same:
/// the Lite plays the position that put the wiper where it is now on the pot it was fitted with.
class PotChange {
public:
    static PotChange read(const wdf::json::Value& knob);
    float fittedPosition(float position) noexcept;

private:
    wdf::PotTaper taper_{}, fittedTaper_{};
    double mid_ = 0., fittedMid_ = 0.;
    bool reversed_ = false, changed_ = false;
    float played_ = std::numeric_limits<float>::quiet_NaN(), fitted_ = 0.f;
};

/// Hundreds of KB: a load keeps its models on the heap, since loads run on worker threads with 1 MB of stack on Android.
class SuperSimplePowerAmp {
public:
    bool load(const std::string& json, double rate = fittedRate);
    void reset() noexcept;
    void process(float* samples, int frames, std::array<float, 4>* history = nullptr, int historyLayer = 0) noexcept;
    bool loaded() const noexcept { return loaded_; }
    int knobIndex(const std::string& name) const noexcept;
    void setKnob(int index, float position) noexcept;
    // Rigs saved before a full-scale change keep their old value, so the Lite follows the document.
    void followFullScale(double volts) noexcept { gainScale_ *= fitFullScaleVolts_ > 0.f ? static_cast<float>(fitFullScaleVolts_ / volts) : 1.f; }

private:
    friend class LiteAdapt;
    static constexpr int maxBranches = 4;
    static constexpr int maxKernel = 128;
    static constexpr int maxLayers = 8;
    static constexpr int maxBiquads = 32;
    static constexpr int maxKnobs = 12;
    static constexpr int maxCurvePoints = 33;
    static constexpr int maxPairs = maxKnobs * (maxKnobs - 1) / 2;
    // A profile with knob_pairs plays every pair's product as one more knob control, after the knobs.
    static constexpr int knobControls = maxKnobs + maxPairs;
    static constexpr int sharedControls = 3 + knobControls;
    static constexpr int layerControls = 6;
    static constexpr int maxKfirKnobs = 3;

    // Double: a float recursion cannot place a low EQ band's poles within -84 dB.
    struct Biquad {
        double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0.;
        double z1 = 0., z2 = 0.;
        float process(float input) noexcept;
        void reset() noexcept { z1 = z2 = 0.; }
    };

    // A preamp's biquad section that its knobs move: dB added and frequency scaled by octaves, per knob control.
    struct Band {
        std::string type;
        double hz = 1000., db = 0., q = .707, lowest = 20., highest = 20000.;
        std::array<float, knobControls> knobDb{}, knobOctaves{};
    };

    struct Layer {
        int branches = 0, kernelSize = 0, biquadCount = 0;
        bool fir = true, clip = true, biquad = false, rail = false;
        std::array<float, maxBranches> branchGain{}, branchBias{};
        std::array<std::array<float, maxKernel>, maxBranches> taps{}, history{};
        std::array<Biquad, maxBiquads> biquads{};
        std::array<std::array<float, sharedControls>, layerControls> controlMix{};
        float postClipLowLeak = 0.f, inputGain = 1.f, overshootBeta = 0.f;
        float outputGain = 1.f, clipShape = 1.f, clipGateThreshold = .55f;
        float clipGateSharpness = 6.f, textureAmount = 0.f, railLow = 0.f, railHigh = 0.f;
        float previous = 0.f, lowState = 0.f, clipBias = 0.f;
        // The profile's features: sag (own envelope moves the bias), biasEnv (control row 4 does), memory
        // (slow envelope plus row 5 hardens the clip), edge (gated slope texture).
        bool sag = false, biasEnv = false, memory = false, edge = false;
        float sagAmount = 0.f, sagDecay = .988f, sagState = 0.f, hysteresis = 0.f, edgeAmount = 0.f, edgeGain = 4.f;
        int rows = 4, columns = sharedControls;
        bool knobbed = false;
        double rate = fittedRate;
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
        void follow(const std::array<float, knobControls>& knobs, const std::array<float, maxKnobs>& positions) noexcept;
        float process(float input, const std::array<float, sharedControls>& control,
                      float lowInputGain, float lowAlpha, float maxAlpha) noexcept;
        void reset() noexcept;
    };

    struct Control {
        float lowInputGain = .3f, lowAlpha = .97f, maxAlpha = .99995f;
        float fastAlpha = .65f, slowAlpha = .985f;
        float lowState = 0.f, fastState = 0.f, slowState = 0.f;
        std::array<float, knobControls> knobs{};
        std::array<float, sharedControls> process(float input) noexcept;
        void reset() noexcept { lowState = fastState = slowState = 0.f; }
    };

    std::array<Layer, maxLayers> layers_{};
    Control control_{};
    Biquad bandLimit_{};
    std::array<std::string, maxKnobs> knobNames_{};
    std::array<float, maxKnobs> knobDefaults_{}, knobPositions_{};
    std::array<std::array<float, maxCurvePoints>, maxKnobs> knobCurves_{};
    std::array<int, maxKnobs> knobCurveSizes_{};
    std::array<PotChange, maxKnobs> potChanges_{};
    float knobCurve(int index, float position) const noexcept;
    int layerCount_ = 0, knobCount_ = 0;
    bool knobPairs_ = false, knobWarp_ = false;
    std::array<bool, maxKnobs> zeroKnobs_{};
    float zeroFade_ = 1.f;
    float gainScale_ = 1.f, fitFullScaleVolts_ = 0.f;
    // skip: an FIR of the input, newest sample first, added after the layers, its gain a curve over one knob.
    int skipKnob_ = -1, skipSize_ = 0, skipPoints_ = 0;
    float skipGain_ = 0.f;
    std::array<float, maxKernel> skipTaps_{}, skipHistory_{};
    std::array<float, maxCurvePoints> skipCurve_{};
    bool loaded_ = false, knobsMoved_ = false;
};

} // namespace livewdf
