#pragma once

#include "SuperSimplePowerAmp.h"

#include <juce_dsp/juce_dsp.h>

#include <array>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace livewdf {

/// Two low-priority threads for a chain's one-off jobs, such as a unit's Lite tuning: both sides of a stereo rig at once.
class TuneWorker {
public:
    ~TuneWorker();
    /// The job runs whole, so it watches its own cancel.
    void run(std::function<void()> job);

private:
    void loop();
    std::mutex mutex_;
    std::condition_variable wake_;
    std::vector<std::function<void()>> jobs_;
    std::array<std::thread, 2> threads_;
    bool stopping_ = false;
};

/// Tunes a copy of a Lite to an exact circuit: after every 1024 samples one step moves every layer and the shared controls
/// towards it. The layers rerun the window from the state the copy played it from, scored on the log powers of 512-sample
/// frames plus 30 times the waveform error, and each parameter moves by 1e-3 over the root of its running mean squared
/// gradient. The loaded profile stays as it is.
class LiteAdapt {
public:
    LiteAdapt();
    void load(const SuperSimplePowerAmp& base);
    void setKnob(int index, float position) noexcept { played_.setKnob(index, position); }
    /// `steps` steps on pieces of input and the exact output, each played from rest and learnt after its first half:
    /// a unit's own Lite from the shipped one.
    void tune(const float* input, const float* exact, int length, int pieces, int steps) noexcept;
    std::vector<double> values() const;
    /// The values onto another copy of the same Lite, whose states play on; false for another Lite.
    static bool apply(SuperSimplePowerAmp& model, const std::vector<double>& values);

private:
    using Model = SuperSimplePowerAmp;
    static constexpr int window = 1024, ring = 4096, frame = 512, hop = 256, sections = 5, knots = 33;
    static constexpr int frameBands = 17, pad = Model::maxKernel;
    static constexpr int maxParams = 4 + Model::maxLayers * (Model::maxBranches * (Model::maxKernel + 1) + 10
        + 3 * sections + Model::layerControls * Model::sharedControls);
    using Sections = std::array<std::array<std::array<double, 5>, sections>, Model::maxLayers>;
    enum class Kind { direct, log, bounded, logBounded, tanh };
    struct Param {
        float* single;
        double* wide;
        Kind kind;
        double lo, hi;
        double get() const noexcept { return single != nullptr ? *single : *wide; }
        void set(double value) const noexcept {
            if (single != nullptr)
                *single = static_cast<float>(value);
            else
                *wide = value;
        }
    };
    static std::pair<double, double> valueAndSlope(const Param& param, double raw) noexcept;
    static double toRaw(const Param& param, double value) noexcept;
    // The playing copy's states at a window's start: the shared signals, the skip FIR's inputs before it and, per layer,
    // its FIR's inputs before it, its sections' states and its clip's last drive and restore.
    struct Start {
        std::array<float, 3> signals;
        std::array<float, Model::maxKernel - 1> skip;
        struct Layer {
            std::array<float, Model::maxKernel - 1> history;
            std::array<std::array<double, 2>, sections> z;
            float previous, low;
        };
        std::array<Layer, Model::maxLayers> layers;
    };
    static char kind(const Model& model, int index) noexcept;
    static int enumerate(Model& model, std::array<Param, maxParams>& into, std::array<int, Model::maxLayers>& offsets) noexcept;
    void process(float* samples, int frames) noexcept;
    void learn(const float* exact, int frames, bool alone) noexcept;
    void adapt() noexcept;
    void restore() noexcept;
    void step() noexcept;
    void forward(int layer) noexcept;
    void backward(int layer, bool input) noexcept;
    void frameLoss() noexcept;
    void sectionsTo(const Model& model, Sections& sections) const noexcept;
    void sectionsFrom(Model& model, const Sections& sections) const noexcept;
    float* wave(int boundary) noexcept { return waves_[static_cast<size_t>(boundary)].data() + pad; }

    Model lite_, played_;
    bool restored_ = false;
    int first_ = -1, last_ = -1, count_ = 0, recorded_ = 0, exactRun_ = 0, steps_ = 0;
    long long written_ = 0, pending_ = -1;
    double rateScale_ = 1.;
    std::array<int, Model::maxLayers> offsets_{};
    std::array<Param, maxParams> params_{}, plays_{};
    std::array<double, maxParams> raw_{}, grad_{}, base_{}, baseRaw_{}, meanSquare_{};
    Sections baseSections_{};
    std::array<std::array<float, 4>, ring> history_{};
    std::array<float, ring> exact_{};
    std::array<Start, ring / window> starts_{};
    Start start_{};
    std::array<float, window> jobIn_{}, jobExact_{};
    std::array<std::array<float, pad + window>, Model::maxLayers + 1> waves_{};
    // Each section's input, after two zeros its adjoint reads as the samples before the window.
    std::array<std::array<float, 2 + window>, sections + 1> sectionWaves_{};
    std::array<std::array<double, window>, 3> signals_{}, signalGrad_{};
    std::array<std::array<double, 5>, window> controls_{};
    std::array<double, window> driven_{}, restore_{}, gate_{}, gradOut_{}, gradIn_{}, scratch_{}, pred_{}, target_{};
    std::array<double, 2> lowGrad_{};
    std::array<double, frame> frameHann_{};
    std::array<float, 2 * frame> predSpectrum_{}, exactSpectrum_{};
    std::array<std::pair<int, int>, frameBands> frameBins_{};
    juce::dsp::FFT frameFft_{9};
};

} // namespace livewdf
