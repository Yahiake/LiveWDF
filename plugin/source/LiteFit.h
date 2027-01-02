#pragma once

#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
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
    double loss = INFINITY;   // the fit's own, on the rows it held out plus on those it trained on, when it held any out
    double heldOutMel = -1;   // mel % (the scorers' mel_pct) on pool pieces the fit never saw, when ok
};

// The Lite of one section of the document: type and `when` say which (an empty type is the whole device, its kind found
// from its parts). Runs on `threads` worker threads at idle priority; cancel makes it return within about a second.
Result prepareLite(const wdf::LiveWDFDocument& document, const wdf::ProfileSection& section, int threads, const std::atomic<bool>& cancel,
                   const std::function<void(const Progress&)>& progress);

// ------------------------------------------------------------------ the fit alone, for the bench and the parity test
enum class Kind { drive, eq, preamp, power, dynamics, modulation, voice, delay };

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
    std::string category;  // the Lite's fixed shape: clean, crunch, high gain, overdrive, distortion, fuzz, power, eq
    std::vector<std::string> priors;  // shipped Lites of other devices of the kind: the start's type prior
    std::shared_ptr<const Pool> tones;  // Full's 1 kHz at toneLevels and a few knob rows: its harmonics are part of the loss
    int pieces() const { return static_cast<int>(input.size() / static_cast<size_t>(length)); }
};

constexpr double toneLevels[] = {-36, -18, -12, -6, 0};  // dBFS
// dB of the 2nd to 19th harmonic of a 1 kHz tone against its fundamental, over the piece's last 8192 samples; the fundamental's dBFS goes to `level`,
// the dB's derivative by each of those samples to `gradient`
double toneHarmonics(const float* piece, int length, double& level, double* gradient = nullptr);
// the fit's clip-amount term of a Lite against Full, both against the input: squared dB errors summed over the pieces added
struct ClipAmountError {
    static constexpr int bands = 7;
    double gain = 0, gainMean = 0, frames = 0, kurtosis = 0, kurtosisFrames = 0, share[bands] = {}, shareMean[bands] = {}, chunks = 0;
    void add(const float* input, const float* full, const float* lite, int length);
};
// How far a Lite plays from Full by what is heard, never sample by sample: a gate a few samples late or another noise is no miss.
struct LiteError {
    ClipAmountError clip;
    double mel = 0;  // dB summed over the pieces: 40 bands, one 60 dB under the piece's loudest or under -100 dBFS counts at that floor
    int pieces = 0;
    bool add(const float* input, const float* full, const float* lite, int length);  // false: Full is silent, nothing added
    // the mean mel error plus the squared clip-amount errors at the weight the fit gives them against it; 0 is Full, -1 nothing was heard
    double combined() const;
};
// a pool from or into the file LIVEWDF_LITE_POOL names; its tones are kept beside it as <file>.tones, no pieces for a shape without a clip
bool poolFile(const std::string& path, Pool& pool, bool write);

// The direct fit's setting for a kind, LIVEWDF_LITE_DIRECT="pieces,iterations,adam[,pool,length,batch]" over it: L-BFGS pieces
// and iterations, Adam steps, then the list both train on (the first of the kind's best pieces), the samples of each piece
// used and Adam's batch. Dynamics uses pieces and iterations only: its detector has no Adam stage; a voice its iterations. Named items after the list
// set the Lite's size: layers=biquad.clip.kfir, sections=2.1 the first sections each biquad layer
// plays (in order, the last count for the rest), taps= the newest FIR taps kept, table= segments of every clip's table,
// curvature= its smoothness weight; named items alone keep the kind's list. Without layers= the pool category (clean, crunch, ...)
// picks the fixed shape, table included. The category also says which extra rows the pool renders on the list's pieces: every
// min/max corner of the section's knobs, `edges` pieces per knob at its maximum alone, on which the fit ends by refitting the
// last knot of that knob's curve, and `edges` pieces with all of them at their maximum (one piece pins that corner's level, not its
// compression), then the same at their minimum (POOL-SPEC rule 8).
struct Setting {
    int pieces = 0, iterations = 0, adam = 0, pool = 1600, length = 32768, batch = 16;
    std::vector<std::string> layers;
    std::vector<int> sections;
    int taps = 0, table = 8;
    double curvature = 1e-2;
    bool corners = false, highShelf = false, sag = false;  // sag: the last clip plays lite::Sag
    int edges = 0;
};
Setting setting(Kind kind, std::string_view category = {});

// The fitted profile. Empty profile when cancelled. Each start past the first costs about another fit, so an in-app fit takes one;
// a number of its own, not the threads', because it changes which Lite comes out.
Result fit(Kind kind, Pool pool, int threads, const std::atomic<bool>& cancel,
           const std::function<void(const Progress&)>& progress, const std::function<void(const std::string&)>& log = {}, int starts = 1);

// Idle scheduling for the calling thread: Linux and Android SCHED_IDLE, Windows idle priority, macOS and iOS background QoS.
void lowerThreadPriority();
// Windows only, where std::async reuses its threads; elsewhere each job has a new one.
void restoreThreadPriority();

// fastfit.Model: the parameters it plays, in torch's named_parameters order and under torch's names.
struct Model {
    Model(std::vector<std::string> pattern, std::vector<Knob> knobs, std::vector<int> kfirKnobs, int curvePoints = 5, int clipKnob = -1,
          int table = Setting{}.table, bool knobPairs = false);
    std::vector<int> pattern;  // per layer: 0 biquad, 1 clip, 2 kfir, 3 fir
    std::vector<Knob> knobs;
    std::vector<int> kfirKnobs, zeroKnobs;
    int curvePoints, eqLayer = -1;  // eqLayer: the one biquad layer knobs move (fastfit.prune); -1 unpruned
    int clipKnob;  // fastfit SHAPE_ROWS=K: this knob's 17-point curves move every clip's drive, bias and output; -1 none
    int sagLayer = -1;  // the clip that plays lite::Sag
    std::vector<int> sectionCount;  // per layer: the sections it plays, its first ones; the rest stay flat
    int tapCount;  // the newest FIR taps it plays
    int tableN;  // segments of each clip's table
    double curvature = 0;
    bool shelf = false;  // every biquad layer's first section a low shelf, not a low cut: the fit's choice
    bool highShelf = false;
    bool knobWarp = false, tied = true;  // tied: every corner of the knob FIR plays corner 0's taps
    bool knobPairs;  // each biquad layer's level also follows every pair of knobs, the player's knob_pairs
    double polarity = 1;
    std::vector<std::pair<std::string, int>> names;  // name, first index in theta
    std::vector<double> theta;
    struct Layer {
        int freq = -1, gain = -1, q = -1, eq = -1, level = -1, out = -1, mix = -1, in = -1, over = -1, bias = -1;
        int shape = -1, threshold = -1, sharpness = -1, texture = -1, leak = -1, taps = -1, branch = -1, kclip = -1, knee = -1, table = -1, sag = -1;
    };
    std::vector<Layer> layer;
    int control = 0, curve = 0;
    std::string profileJson(double fullScaleVolts = 0) const;
};

// The fitter's objective and its gradient over the last `samples` samples of each listed piece, scored after `leadIn`.
double lossAndGradient(const Model& model, Kind kind, const Pool& pool, const std::vector<int>& pieces, int samples, int leadIn,
                       std::vector<double>* gradient, int threads);

}
