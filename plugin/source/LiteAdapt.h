#pragma once

#include "BlockWorker.h"
#include "SuperSimplePowerAmp.h"

#include <juce_dsp/juce_dsp.h>

#include <array>

namespace livewdf {

/// The fallback's copy of a Lite, fitted on line to the exact circuit it stands in for. While only the exact circuit is
/// heard, after every 1024 samples one step moves every layer and the shared controls towards it: the layers rerun the
/// window from the state the copy played it from, scored on the log powers of 512-sample frames plus 30 times the
/// waveform error, and each parameter moves by 2e-3 over the root of its running mean squared gradient. The steps run on
/// a second copy on a worker, so the audio thread never waits for one; the playing copy takes the parameters of the last
/// finished step. The loaded profile stays as it is.
class LiteAdapt {
    friend bool checkLiteNoAdapt(const juce::File& amp, const juce::File& wav);

public:
    enum class Layers { none, all };

    LiteAdapt();
    ~LiteAdapt();
    void load(const SuperSimplePowerAmp* base, Layers layers);
    void start() { worker_.start(false); }
    void setKnob(int index, float position) noexcept { played_.setKnob(index, position); }
    void process(float* samples, int frames) noexcept;
    void learn(const float* exact, int frames, bool alone) noexcept;
    /// Before process. A finished step plays only when this block teaches too, so a stretch and its fade in, which
    /// starts in the block before, play one parameter set. Offline the steps run here, so a render is repeatable.
    void adapt(bool alone, bool offline) noexcept;
    void restore() noexcept;
    void interrupt() noexcept {
        recorded_ = exactRun_ = 0;
        pending_ = -1;
    }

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
    // The playing copy's states at a window's start: the shared signals and, per layer, its FIR's inputs before it, its
    // sections' states and its clip's last drive, restore and sag level.
    struct Start {
        std::array<float, 3> signals;
        struct Layer {
            std::array<float, Model::maxKernel - 1> history;
            std::array<std::array<double, 2>, sections> z;
            float previous, low, sag;
        };
        std::array<Layer, Model::maxLayers> layers;
    };
    struct Job {
        LiteAdapt* adapt;
        void operator()() const noexcept { adapt->step(); }
    };
    char kind(int index) const noexcept;
    void finish(bool keep) noexcept;
    void step() noexcept;
    void forward(int layer) noexcept;
    void backward(int layer, bool input) noexcept;
    void frameLoss() noexcept;
    void sectionsTo(const Model& model, Sections& sections) const noexcept;
    void sectionsFrom(Model& model, const Sections& sections) const noexcept;
    float* wave(int boundary) noexcept { return waves_[static_cast<size_t>(boundary)].data() + pad; }

    Model lite_, played_;
    bool busy_ = false, restored_ = false;
    int first_ = -1, last_ = -1, count_ = 0, recorded_ = 0, exactRun_ = 0, steps_ = 0;
    long long written_ = 0, pending_ = -1;
    std::array<int, Model::maxLayers> offsets_{};
    std::array<Param, maxParams> params_{}, plays_{};
    std::array<double, maxParams> raw_{}, grad_{}, base_{}, baseRaw_{}, keptRaw_{}, kept_{}, meanSquare_{}, keptMeanSquare_{};
    Sections baseSections_{}, keptSections_{};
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
    Job job_{this};
    BlockWorker worker_;
};

} // namespace livewdf
