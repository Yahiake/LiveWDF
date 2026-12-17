#pragma once

#include "SuperSimplePowerAmp.h"

#include <juce_dsp/juce_dsp.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace livewdf {

class LiteAdapt;

/// One thread steps the fallback copies of every device in a chain, for at most 4 % of its core: the copy whose error
/// stands highest over its own settled error first, and a copy passed over four times next.
class AdaptWorker {
public:
    ~AdaptWorker();
    void add(LiteAdapt& adapt);
    void remove(LiteAdapt& adapt);
    /// A one-off job between two steps, such as a unit's Lite tuning; it runs whole, so it watches its own cancel.
    void run(std::function<void()> job);

private:
    void loop();
    std::mutex mutex_;
    std::condition_variable wake_;
    std::vector<LiteAdapt*> adapts_;
    std::vector<std::function<void()>> jobs_;
    std::thread thread_;
    bool stopping_ = false;
};

/// The fallback's copy of a Lite, fitted on line to the exact circuit it stands in for. While only the exact circuit is
/// heard, after every 1024 samples one step moves every layer and the shared controls towards it: the layers rerun the
/// window from the state the copy played it from, scored on the log powers of 512-sample frames plus 30 times the
/// waveform error, and each parameter moves by 1e-3 over the root of its running mean squared gradient. A copy whose error
/// has settled steps on every fourth window only. The steps run on a second copy on the chain's worker, so the audio thread
/// never waits for one; the playing copy takes the parameters of the last finished step. The loaded profile stays as it is.
class LiteAdapt {
    friend class AdaptWorker;

public:
    enum class Layers { none, all };

    LiteAdapt();
    ~LiteAdapt();
    void load(const SuperSimplePowerAmp* base, Layers layers);
    /// Message thread.
    void start(AdaptWorker& worker) {
        if (worker_ == nullptr)
            worker.add(*this);
    }
    bool started() const noexcept { return worker_ != nullptr; }
    void setKnob(int index, float position) noexcept { played_.setKnob(index, position); }
    void process(float* samples, int frames) noexcept;
    void learn(const float* exact, int frames, bool alone, float scale = 1.f) noexcept;
    /// Before process. A finished step plays only when this block teaches too, so a stretch and its fade in, which
    /// starts in the block before, play one parameter set. Offline the steps run here, so a render is repeatable.
    void adapt(bool alone, bool offline) noexcept;
    void restore() noexcept;
    /// Offline, `steps` steps on pieces of input and the exact output, each played from rest and learnt after its first half,
    /// the last two held out: a unit's own Lite from the shipped one, the values that did best on those.
    std::vector<double> tune(const float* input, const float* exact, int length, int pieces, int steps) noexcept;
    std::vector<double> values() const;
    /// The values onto another copy of the same Lite, whose states play on, as a finished step hands over; false for another Lite.
    static bool apply(SuperSimplePowerAmp& model, const std::vector<double>& values);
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
    enum State { idle, posted, stepping, stepped };
    static char kind(const Model& model, int index) noexcept;
    static int enumerate(Model& model, std::array<Param, maxParams>& into, std::array<int, Model::maxLayers>& offsets) noexcept;
    void finish(bool keep) noexcept;
    void step() noexcept;
    void forward(int layer) noexcept;
    void backward(int layer, bool input) noexcept;
    double frameLoss() noexcept;
    void sectionsTo(const Model& model, Sections& sections) const noexcept;
    void sectionsFrom(Model& model, const Sections& sections) const noexcept;
    float* wave(int boundary) noexcept { return waves_[static_cast<size_t>(boundary)].data() + pad; }

    Model lite_, played_;
    AdaptWorker* worker_ = nullptr;
    std::atomic<int> state_{idle};
    std::atomic<float> rank_{1.f};
    int passed_ = 0;
    bool restored_ = false, fast_ = true;
    int first_ = -1, last_ = -1, count_ = 0, recorded_ = 0, exactRun_ = 0, steps_ = 0;
    long long written_ = 0, pending_ = -1, jobEnd_ = 0, lastEnd_ = 0, lowAt_ = 0;
    double loss_ = -1., smoothed_ = -1., settled_ = -1., lowest_ = -1.;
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
};

} // namespace livewdf
