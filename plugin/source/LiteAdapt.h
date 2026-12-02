#pragma once

#include "BlockWorker.h"
#include "SuperSimplePowerAmp.h"

#include <juce_dsp/juce_dsp.h>

#include <array>
#include <vector>
#include <limits>

namespace livewdf {

/// The fallback's copy of the Lite, fitted on line to the exact amp it stands in for. While only the exact amp is
/// heard, every `every` x 256 samples one normalised gradient step moves the copy towards it, on the error over the last 1024
/// samples of the layers run over 2048 samples before them from the state the copy played there: with last, the last
/// FIR, last clip and level on third-octave log powers of the window plus 30 times the waveform error; with all, every
/// layer and the shared controls on the log powers of 512-sample frames plus the same waveform error. The steps run on
/// a second copy on a worker, so the audio thread never waits for one; the playing copy takes the parameters of the
/// last finished step. The loaded profile stays as it is.
class LiteAdapt {
public:
    enum class Layers { none, last, all };
    /// LIVEWDF_ADAPT=off|last|all, all when unset, so one build compares them by ear.
    static Layers fromEnvironment() noexcept;
    /// One step every this many 256-sample blocks; LIVEWDF_ADAPT_EVERY=<n> overrides it, so one build compares them.
    static constexpr int every = 2;
    static int everyFromEnvironment() noexcept;
    /// The bench's: counts the steps due and times each one taken.
    struct Counts {
        long long due = 0;
        std::vector<float> micros;
    };
    static inline Counts* counts = nullptr;

    LiteAdapt();
    ~LiteAdapt();
    void load(const SuperSimplePowerAmp* base, Layers layers);
    void start() { worker_.start(); }
    void setKnob(int index, float position) noexcept { played_.setKnob(index, position); }
    void process(float* samples, int frames) noexcept;
    void learn(const float* exact, int frames, bool alone) noexcept;
    /// Before process. A finished step plays only when this block teaches too, so a stretch and its fade in, which
    /// starts in the block before, play one parameter set. Offline the steps run here, so a render is repeatable.
    void adapt(bool alone, bool offline) noexcept;
    void restore() noexcept;
    void interrupt() noexcept {
        recorded_ = exactRun_ = 0;
        pendingFrom_ = std::numeric_limits<long long>::max();
        pendingTo_ = 0;
    }

private:
    using Model = SuperSimplePowerAmp;
    static constexpr int block = 256, window = 1024, warm = 2048, span = warm + window, ring = 4096, frame = 512;
    static constexpr int bands = 19, frameBands = 17, pad = Model::maxKernel, sections = 5;
    static constexpr int maxParams = 4 + Model::maxLayers * (Model::maxBranches * (Model::maxKernel + 1) + 10
        + 3 * sections + Model::layerControls * Model::sharedControls);
    using Sections = std::array<std::array<std::array<double, 5>, Model::maxBiquads>, Model::maxLayers>;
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
    // The playing copy's slow states at a 256-sample boundary: the shared signals, each layer's last drive and restore.
    struct Start {
        std::array<float, 3> signals;
        std::array<std::array<float, 2>, Model::maxLayers> clips;
    };
    struct Job {
        LiteAdapt* adapt;
        void operator()() const noexcept { adapt->run(); }
    };
    void run() noexcept;
    void finish(bool keep) noexcept;
    void step(long long end) noexcept;
    void forward(int layer) noexcept;
    void backward(int layer, bool input) noexcept;
    void windowLoss() noexcept;
    void frameLoss() noexcept;
    void sectionsTo(const Model& model, Sections& sections) const noexcept;
    void sectionsFrom(Model& model, const Sections& sections) const noexcept;
    float* wave(int boundary) noexcept { return waves_[static_cast<size_t>(boundary)].data() + pad; }

    Model lite_, played_;
    bool all_ = false, busy_ = false, restored_ = false;
    const int every_ = everyFromEnvironment();
    int first_ = -1, last_ = -1, count_ = 0, recorded_ = 0, exactRun_ = 0;
    long long written_ = 0, pendingFrom_ = std::numeric_limits<long long>::max(), pendingTo_ = 0, jobFrom_ = 0, jobTo_ = -1;
    std::array<int, Model::maxLayers> offsets_{};
    std::array<Param, maxParams> params_{}, plays_{};
    std::array<double, maxParams> raw_{}, grad_{}, base_{}, baseRaw_{}, keptRaw_{}, kept_{};
    Sections baseSections_{}, keptSections_{};
    std::array<std::array<float, 4>, ring> history_{}, jobHistory_{};
    std::array<float, ring> exact_{}, jobExact_{};
    std::array<Start, ring / block> starts_{}, jobStarts_{};
    Start begin_{};
    std::array<std::array<float, pad + span>, Model::maxLayers + 1> waves_{};
    std::array<std::array<float, span>, sections + 1> sectionWaves_{};
    std::array<std::array<double, span>, 3> signals_{}, signalGrad_{};
    std::array<std::array<double, 5>, span> controls_{};
    std::array<double, span> driven_{}, restore_{}, gate_{}, gradOut_{}, gradIn_{}, scratch_{};
    std::array<double, 2> lowGrad_{};
    std::array<double, window> hann_{}, pred_{}, target_{};
    std::array<double, frame> frameHann_{};
    std::array<float, 2 * window> predSpectrum_{}, exactSpectrum_{};
    std::array<std::pair<int, int>, bands> bins_{};
    std::array<std::pair<int, int>, frameBands> frameBins_{};
    juce::dsp::FFT fft_{10}, frameFft_{9};
    Job job_{this};
    BlockWorker worker_;
};

} // namespace livewdf
