#pragma once

#include "SuperSimplePowerAmp.h"

#include <juce_dsp/juce_dsp.h>

#include <array>
#include <limits>

namespace livewdf {

/// The fallback's copy of the Lite, fitted on line to the exact amp it stands in for. While only the exact amp is
/// heard, every 256 samples one normalised gradient step moves the copy's last FIR, last clip and level, on the
/// error over the last 1024 samples (third-octave log powers plus 30 times the waveform error) of the two layers
/// run from rest over 2048 samples before them. The loaded profile stays as it is; a load starts the copy from it.
class LiteAdapt {
public:
    LiteAdapt();
    void load(const SuperSimplePowerAmp* base);
    void setKnob(int index, float position) noexcept { lite_.setKnob(index, position); }
    void process(float* samples, int frames) noexcept;
    /// The exact amp's output for the samples just processed; alone when only it was heard, so they may teach.
    void learn(const float* exact, int frames, bool alone) noexcept;
    /// The steps learn left, off the audio thread when a worker runs it before the next process.
    void adapt() noexcept;
    /// Before process: the steps stay only when this block teaches too, so a stretch and its fade in, which
    /// starts in the block before, play one parameter set.
    void settle(bool alone) noexcept;
    /// Back to the loaded profile, as a knob move or a different take needs it.
    void restore() noexcept;
    void interrupt() noexcept {
        recorded_ = exactRun_ = 0;
        pendingFrom_ = std::numeric_limits<long long>::max();
        pendingTo_ = 0;
        stepped_ = false;
    }

private:
    static constexpr int block = 256, window = 1024, warm = 2048, span = warm + window, ring = 4096, bands = 19;
    static constexpr int maxParams = SuperSimplePowerAmp::maxBranches * (SuperSimplePowerAmp::maxKernel + 1) + 10
        + SuperSimplePowerAmp::layerControls * SuperSimplePowerAmp::sharedControls;
    enum class Kind { direct, log, bounded, tanh };
    struct Param {
        float* value;
        Kind kind;
        double lo, hi;
    };
    static std::pair<double, double> valueAndSlope(const Param& param, double raw) noexcept;
    void step(long long end) noexcept;

    SuperSimplePowerAmp lite_;
    bool stepped_ = false;
    int fir_ = -1, clip_ = -1, count_ = 0, recorded_ = 0, exactRun_ = 0;
    long long written_ = 0, pendingFrom_ = std::numeric_limits<long long>::max(), pendingTo_ = 0;
    std::array<Param, maxParams> params_{};
    std::array<double, maxParams> raw_{}, grad_{};
    std::array<float, maxParams> base_{};
    std::array<std::pair<double, float>, maxParams> kept_{};
    std::array<std::array<float, 4>, ring> history_{};
    std::array<float, ring> exact_{};
    std::array<float, SuperSimplePowerAmp::maxKernel + span> input_{};
    std::array<float, span> firOut_{};
    std::array<double, span> driven_{}, restore_{}, gate_{};
    std::array<std::array<double, 5>, span> controls_{};
    std::array<double, window> pred_{}, hann_{};
    std::array<float, 2 * window> predSpectrum_{}, exactSpectrum_{};
    std::array<std::pair<int, int>, bands> bins_{};
    juce::dsp::FFT fft_{10};
};

} // namespace livewdf
