#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace wdf {
struct LiveWDFDocument;
struct ProfileSection;
}

// Prepare Lite: a section's Lite fitted in process by fit-tools/autolite.py's recipe for its kind (drive, eq, preamp,
// power amp), on a piece pool rendered from the document as tools/lite_pool/POOL-SPEC.md says.
namespace livewdf::litefit {

struct Progress {
    std::string stage;
    double fraction = 0;     // of the whole job, pool render included
    double secondsLeft = -1; // estimate; below zero until there is one
};

struct Result {
    enum class Outcome { ok, failed, notCovered, cancelled } outcome = Outcome::failed;
    std::string profileJson;  // the Lite as the player loads it, when ok
    std::string message;      // why it failed or which kind is not covered yet
    double heldOutMel = -1;   // mel % (the scorers' mel_pct) on pool pieces the fit never saw, when ok
};

// The Lite of one section of the document: type and `when` say which (an empty type is the whole device, its kind found
// from its parts). Runs on `threads` worker threads at idle priority; cancel makes it return within about a second.
Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress);

// ------------------------------------------------------------------ the fit alone, for the bench and the parity test
enum class Kind { drive, eq, preamp, power, dynamics, modulation };

struct Knob {
    std::string name;
    double defaultValue = 0, effect = 0;  // effect: dB of the change at 0 or 1 against the default (the pool probe)
    bool level = false, isSwitch = false;
};

// A Lite training pool: input and target [piece][length], positions [piece][knob].
struct Pool {
    std::vector<Knob> knobs;
    int length = 32768;
    std::vector<float> input, target, positions;
    double fullScaleVolts = 0;  // the document's output full scale the pool was rendered at, 0: not an amp section
    std::string category;  // the Lite's fixed shape: clean, crunch, high gain, overdrive, distortion, fuzz, power
    std::vector<std::string> priors;  // shipped Lites of other devices of the kind: the start's type prior
    int pieces() const { return static_cast<int>(input.size() / static_cast<size_t>(length)); }
};

// The direct fit's setting for a kind, LIVEWDF_LITE_DIRECT="pieces,iterations,adam[,pool,length,batch]" over it: L-BFGS pieces
// and iterations, Adam steps, then the list both train on (the first of the kind's best pieces), the samples of each piece
// used and Adam's batch. Dynamics uses pieces and iterations only: its detector has no Adam stage. Named items after the list
// set the Lite's size: layers=biquad.clip.kfir (a power amp given layers starts fresh, not from its shipped profile) and
// points= knob-curve points, sections=2.1 the first sections each biquad layer plays (in order, the last count for the rest),
// taps= the newest FIR taps kept, table= segments of every clip's table, curvature= its smoothness weight; named items alone
// keep the kind's list. Without layers= a kind's pool category (clean, crunch, ...) picks the fixed shape.
struct Setting {
    int pieces = 0, iterations = 0, adam = 0, pool = 1600, length = 32768, batch = 16;
    std::vector<std::string> layers;
    std::vector<int> sections;
    int points = 0, taps = 0, table = 8;
    double curvature = 1e-2;
};
Setting setting(Kind kind);

// The fitted profile; start is the shipped profile a power fit continues from. Empty profile when cancelled.
Result fit(Kind kind, Pool pool, const std::string& start, int threads, const std::atomic<bool>& cancel,
           const std::function<void(const Progress&)>& progress, const std::function<void(const std::string&)>& log = {});

// Idle scheduling for the calling thread: Linux and Android SCHED_IDLE, Windows idle priority, macOS and iOS background QoS.
void lowerThreadPriority();

// fastfit.Model: the parameters it plays, in torch's named_parameters order and under torch's names.
struct Model {
    Model(std::vector<std::string> pattern, std::vector<Knob> knobs, std::vector<int> kfirKnobs, int curvePoints = 5, int clipKnob = -1);
    std::vector<int> pattern;  // per layer: 0 biquad, 1 clip, 2 kfir, 3 fir, 4 rect
    std::vector<Knob> knobs;
    std::vector<int> kfirKnobs, zeroKnobs;
    int curvePoints, eqLayer = -1;  // eqLayer: the one biquad layer knobs move (fastfit.prune); -1 unpruned
    int clipKnob;  // fastfit SHAPE_ROWS=K: this knob's 17-point curves move every clip's drive, bias and output; -1 none
    std::vector<int> sectionCount;  // per layer: the sections it plays, its first ones; the rest stay flat
    int tapCount;  // the newest FIR taps it plays
    int tableN = 0;  // segments of each clip's table, 0: the clip law of shipped Lites
    double curvature = 0;
    bool shelf = false;  // every biquad layer's first section a low shelf, not a low cut: the fit's choice
    bool knobWarp = false, biasEnv = true, tied = true;  // tied: every corner of the knob FIR plays corner 0's taps
    double polarity = 1;
    std::vector<std::pair<std::string, int>> names;  // name, first index in theta
    std::vector<double> theta;
    struct Layer {
        int freq = -1, gain = -1, q = -1, eq = -1, level = -1, out = -1, mix = -1, in = -1, over = -1, bias = -1;
        int shape = -1, threshold = -1, sharpness = -1, texture = -1, leak = -1, taps = -1, branch = -1, rect = -1, kclip = -1, knee = -1, table = -1;
        double unit = 1;  // rect: its thresholds' unit, the stage's measured input RMS, so they move apart from the knee
    };
    std::vector<Layer> layer;
    int control = 0, curve = 0;
    std::string profileJson(double fullScaleVolts = 0) const;
};

// The fitter's objective and its gradient over the last `samples` samples of each listed piece, scored after `leadIn`.
double lossAndGradient(const Model& model, Kind kind, const Pool& pool, const std::vector<int>& pieces, int samples, int leadIn,
                       std::vector<double>* gradient, int threads);

}
