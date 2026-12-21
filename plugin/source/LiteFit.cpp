// The gain kinds' and the power amp's model and loss on LiteFitCore.h's driver. fit-tools/autolite.py's recipes ported from their
// fitters: drive and eq from loss-balance-grid-2026-12-03/fitter/iir, preamp from preamp-K-grid-2026-12-03/fitter (17-point
// curves, knob warp, level knobs fading out), power from fit-records-2026-12-03/autofit/iir finetune.py (band loss,
// FIR late-tap penalty). fastfit.py's model and objective, poolfit.py's stages: pool view, polarity, prune masks, then
// L-BFGS and Adam as the setting says.
// The gradient is hand-written: pieces sit in the lanes of a vector, one thread runs a pack through the model's forward pass
// (GainLite.h's, every intermediate kept, float like the fitter), the loss and its gradient, then the model's adjoints.
// Random draws use torch's CPU generator (mt19937), so a fit picks the pieces and batches the reference picks.
#if defined(LITEFIT_LANES) && defined(LIVEWDF_HAS_AVX2_KERNELS)
// AVX2 on the lane kernels only: library code they instantiate and implicit members stay baseline, so the copies the linker
// shares between this object and LiteFit.cpp's never need AVX2 (a file-wide -mavx2 or target pragma leaked into them)
#define LITEFIT_HOT __attribute__((target("avx2,fma")))
#else
#define LITEFIT_HOT
#endif
#define LITE_LANE_TARGET LITEFIT_HOT
#include "GainLite.h"
#include "LiteFitCore.h"
#include "spice/Circuit.h"
#if defined(LIVEWDF_BUILD_AVX2)
#include "wdf/RuntimeKernelsX86.h"
#endif

#include <juce_dsp/juce_dsp.h>

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <ranges>
#include <regex>
#include <span>

namespace livewdf::litefit {
namespace {

constexpr double lowVolumeWeight = .05, wMse = .2, wEdge = .04, wMel = .05, satWave = 2, satEdge = 4, satThr = 1.5, satSoft = .25, wLevel = .002,
                 wDc = 1, wLateTap = .005, wAmount = .01, melKnee = .1;
// experiment keep-grown-2026-12-18: the gradient check switches loss terms off one by one (bits: wave+edge, level, dc, mel, amount, bands, regularisers)
enum Term { termWave, termLevel, termDc, termMel, termAmount, termBands, termReg, terms };
int termMask = ~0;
double on(Term k) { return termMask >> k & 1; }
const int lossRound = std::getenv("LIVEWDF_LITE_KEEP_GROWN") ? std::atoi(std::getenv("LIVEWDF_LITE_KEEP_GROWN")) : 0;
// =14 only (failed its gradient check): the clip amount term's band parts as shares of power, smooth where a band or its distortion is empty
const bool shareAmount = lossRound == 14;
// =44..49: the knob-curve round below with one more change: =44 the smooth amount term (=20's), =45 + C (=24's), =46 + D (=25's),
// =47 + C and D, =48 the rectifier offer (=34's), =49 reciprocal shelf pairs (=19's)
const int knobBase = 41, curveRound = lossRound >= 44 && lossRound <= 50 ? knobBase : lossRound;
// =50: 41 with the clip drive bounded at 256 (48 dB) instead of 64 and a grown clip's start scan up to 48 dB: grown hard clips ended at
// drive 51-62, against the bound
// LIVEWDF_LITE_DRIVE_MAX=<bound> (12-21): a softer bound alone, the baseline next to the antialiased clip
const double driveMax = std::getenv("LIVEWDF_LITE_DRIVE_MAX") ? std::atof(std::getenv("LIVEWDF_LITE_DRIVE_MAX")) : lossRound == 50 ? 256 : 64;
// experiment keep-grown 12-21: LIVEWDF_LITE_ADAA fits and writes the antialiased table clip (clip_adaa)
const bool adaa = std::getenv("LIVEWDF_LITE_ADAA") != nullptr;
// =15: each kurtosis frame also compares its skewness, which flatness cannot see (asymmetric clipping)
const bool lopsided = lossRound == 15;
// =16: the share of each band's output power between the input's harmonic comb (hash, intermodulation), Work::teeth
const bool combAmount = lossRound == 16 || lossRound == 22 || lossRound == 24 || lossRound == 26 || lossRound == 45 || lossRound == 47;  // =26: C and D together, ratio forms
// =17: the share of the output a chunk-wide linear map of the input leaves, per input frame level bin (Work::amount)
const bool leftByLevel = lossRound == 17 || lossRound == 23 || lossRound == 25 || lossRound == 26 || lossRound == 46 || lossRound == 47;
// =22 (C), =23 (D): the same powers, not divided by the model's: compared as log(u + 1e-4) / 2 with u = the power over the
// target's band (C) or level bin (D) power plus 1e-3 of its total, as the =20 term
const bool combSmooth = lossRound == 22 || lossRound == 24 || lossRound == 45 || lossRound == 47,
           leftSmooth = lossRound == 23 || lossRound == 25 || lossRound == 46 || lossRound == 47;  // =24, =25: on =20's term
// =20, =21: the amount term from powers and moments of y over constants of the target and input (no log, no model quantity
// dividing), compared as log(u + d) with d a share of the target's scale: its slope stays bounded where a band, a frame or the
// distortion is empty
const bool smoothAmount = lossRound == 20 || lossRound == 21 || lossRound == 24 || lossRound == 25 || (lossRound >= 44 && lossRound <= 47);
// =27..30 (on =13): each knob curve is its first knot plus a running sum of softplus steps, so it never turns back (monotone
// networks' and isotonic splines' parametrisation); the coefficients that read it carry the sign
const bool monotoneKnobs = curveRound >= 27 && curveRound <= 30;
// =31..34: each knob curve is a smooth monotone curve through five points on its pot's track (fewPoints); =35..38 the same five points on
// the knob's rotation (a log pot's taper already spreads its work over the rotation; on the track the RAT's default sat in the first fifth)
// =39 (on 37), =40 (on 35): the curve runs from 0 to 1, its four steps a softmax, so the coefficients that read it carry the scale alone
const bool fewKnots = curveRound >= 31 && curveRound <= 43, fewOnTrack = curveRound <= 34, fewNormal = (curveRound >= 39 && curveRound <= 40) || curveRound == 42;
// =41 (on 35): knobs move a corner anywhere in 20 Hz-20 kHz (the player reads that range from the profile); the section's own range
// bounds only its corner at the knobs' defaults (a RAT's Filter sweeps its corner about six octaves, a high shelf's range is three)
// =42: 41 with the normalised curve (40's); =43: 41 with gains on +-30 dB
const bool wideKnobs = curveRound >= 41 && curveRound <= 43;
// LIVEWDF_LITE_POST_KNOBS=<name,...> (experiment): these knobs move nothing before the last clip, neither a section, a level nor the knob FIR
// (or found so in the pool, LIVEWDF_LITE_POST_AUTO)
bool postKnob(const Knob& knob) {
    static const std::string list = std::getenv("LIVEWDF_LITE_POST_KNOBS") ? "," + std::string(std::getenv("LIVEWDF_LITE_POST_KNOBS")) + "," : "";
    return knob.post || (!list.empty() && list.find("," + knob.name + ",") != std::string::npos);
}
// LIVEWDF_LITE_KNOB_LAYERS=<knob>=<layer>.<layer>;... (experiment, the schematic's stages): a knob moves only the layers listed for
// it, their sections, level, clip drive or knob FIR; a knob not listed moves none
bool knobOn(const Knob& knob, int layer) {
    static const char* masks = std::getenv("LIVEWDF_LITE_KNOB_LAYERS");
    if (!masks)
        return true;
    std::stringstream items(masks);
    for (std::string item; std::getline(items, item, ';');)
        if (item.find('=') == knob.name.size() && item.starts_with(knob.name)) {
            std::stringstream layers(item.substr(knob.name.size() + 1));
            for (std::string l; std::getline(layers, l, '.');)
                if (!l.empty() && std::atoi(l.c_str()) == layer)
                    return true;
            return false;
        }
    return false;
}
// LIVEWDF_LITE_DEFAULT_FIRST (experiment): the seed and a quarter of the L-BFGS budget on the pieces near the knobs' defaults first
// (every knob within .13 of its default: the pool holds none exactly there)
const bool defaultFirst = std::getenv("LIVEWDF_LITE_DEFAULT_FIRST") != nullptr;
bool atDefaults(const Pool& pool, int piece) {
    const size_t nk = pool.knobs.size();
    for (size_t o = 0; o < nk; o++)
        if (std::fabs(pool.positions[static_cast<size_t>(piece) * nk + o] - pool.knobs[o].defaultValue) > .13)
            return false;
    return true;
}
// LIVEWDF_LITE_POST_AUTO's measure: knob j's move from its low end to 1 per octave band 125 Hz-8 kHz on each piece the pool holds it
// at both, alone (the others at their defaults): the largest median move and the largest spread over the pieces (p90 - p10), in dB.
// A linear stage after the clipping moves loud and quiet pieces alike, one before it does not.
std::pair<double, double> knobMove(const Pool& pool, int P, size_t j) {
    const size_t nk = pool.knobs.size(), L = static_cast<size_t>(pool.length);
    const auto alone = [&](int i, float v) {
        for (size_t o = 0; o < nk; o++)
            if (pool.positions[static_cast<size_t>(i) * nk + o] != (o == j ? v : static_cast<float>(pool.knobs[o].defaultValue)))
                return false;
        return true;
    };
    std::vector<int> high, low;
    for (int i = 0; i < P; i++) {
        if (alone(i, 1))
            high.push_back(i);
        if (alone(i, pool.knobs[j].level ? .02f : 0.f))
            low.push_back(i);
    }
    constexpr int order = 13, n = 1 << order, bands = 7;
    if (high.empty() || high.size() != low.size() || L < static_cast<size_t>(n))
        return {0, 0};
    juce::dsp::FFT fft(order);
    std::vector<float> buffer(2 * n);
    const auto energy = [&](int i) {
        const float* y = pool.target.data() + static_cast<size_t>(i + 1) * L - n;
        std::ranges::fill(buffer, 0.f);
        for (int t = 0; t < n; t++)
            buffer[static_cast<size_t>(t)] = y[t] * static_cast<float>(.5 - .5 * std::cos(2 * std::numbers::pi * t / n));
        fft.performFrequencyOnlyForwardTransform(buffer.data(), true);
        std::array<double, bands> e{};
        for (int k = 1; k <= n / 2; k++)
            if (const int b = static_cast<int>(std::floor(std::log2(k * 48000.0 / n / 125) + .5)); b >= 0 && b < bands)
                e[static_cast<size_t>(b)] += static_cast<double>(buffer[static_cast<size_t>(k)]) * buffer[static_cast<size_t>(k)];
        return e;
    };
    std::array<std::vector<double>, bands> moves;
    for (size_t p = 0; p < high.size(); p++) {
        const auto in = [&](int i) { return pool.input.begin() + static_cast<std::ptrdiff_t>(static_cast<size_t>(i) * L); };
        if (!std::equal(in(high[p]), in(high[p] + 1), in(low[p])))
            return {0, 0};
        const auto a = energy(high[p]), b = energy(low[p]);
        for (size_t k = 0; k < bands; k++)
            moves[k].push_back(10 * std::log10((a[k] + 1e-20) / (b[k] + 1e-20)));
    }
    double effect = 0, spread = 0;
    for (auto& v : moves) {
        std::ranges::sort(v);
        const auto at = [&](double q) { return v[static_cast<size_t>(std::lround(q * static_cast<double>(v.size() - 1)))]; };
        effect = std::max(effect, std::abs(at(.5)));
        spread = std::max(spread, at(.9) - at(.1));
    }
    return {effect, spread};
}
// the five points' start: a straight line
const double fewStart[] = {0, std::log(std::expm1(.25)), std::log(std::expm1(.25)), std::log(std::expm1(.25)), std::log(std::expm1(.25)), 0};
// =34, =38: 33 / 37 with a full-wave rectifier among the clip offers (an octave fuzz's octave)
const bool rectOffer = lossRound == 34 || lossRound == 38 || lossRound == 48;
// =28..30, 32..34, 36..38: a squared barrier keeps every knob-moved corner and gain inside the player's clamps over the whole knob travel
const bool knobRange = (curveRound >= 28 && curveRound <= 30) || (curveRound >= 32 && curveRound <= 34) || (curveRound >= 36 && curveRound <= 39);
// =29, =30, 33, 34, 37, 38: section gains map onto +-30 dB, the player's clamp, instead of +-18; =30: Q from .1 instead of .3
const double gainSpan = (curveRound >= 29 && curveRound <= 30) || curveRound == 33 || curveRound == 34 || (curveRound >= 37 && curveRound <= 39) || curveRound == 43 ? 30 : 18,
             qFloor = curveRound == 30 ? .1 : .3;
constexpr double levelBinEdges[] = {6, 15, 30, 50};  // dB under the chunk's loudest input frame
constexpr int levelBins = static_cast<int>(std::size(levelBinEdges));
constexpr int chunk = 8192, kernelSize = 32, sections = 5, signals = 3, bandCount = 5, levelFrame = 1024, levelFrames = chunk / levelFrame;
constexpr int maxKnobs = 12, maxCorners = 8, maxCurve = 17, maxTable = 32, clipValues = 12 + maxTable, maxLayers = 7;
constexpr double tableRange = 4;  // the table clip's knots span [-range, range], their monotone cubic between them, linear past them
constexpr int kneeAt = clipValues - 1;  // the clip's knee exponent n: x (1 + |x|^n)^(-1/n), 1 the rational curve
#if defined(LITEFIT_LANES)
constexpr int lanes = 8;  // a ymm register, two NEON registers
#else
constexpr int lanes = 4;
#endif
constexpr double sampleRate = 48000, ln10 = 2.302585092994046, pi = 3.14159265358979323846;
enum Mode { biquad, clip, kfir, fir };
constexpr const char* modeName[] = {"biquad", "clip", "kfir", "fir"};
constexpr int lowCutSlot = sections + 1;  // a low cut wherever the search put it, whatever the first sections are
constexpr double sectionLo[] = {20, 40, 150, 150, 150, 1500, 20}, sectionHi[] = {120, 1200, 6000, 20000, 20000, 12000, 120};
constexpr double sectionFreq[] = {35, 180, 250, 500, 900}, sectionQ[] = {.707, .75, .9, .9, .9};
constexpr const char* sectionType[] = {"low_cut", "low_shelf", "peak", "high_shelf"};  // by lite::Shape
double sectionTop(int s, bool shelf) { return s == 0 && shelf ? sectionHi[1] : sectionHi[s]; }
lite::Shape sectionShape(int s, bool shelf) {
    return s == sections ? lite::Shape::highShelf : s == 0 ? shelf ? lite::Shape::lowShelf : lite::Shape::lowCut : s == 1 ? lite::Shape::lowShelf
        : s == lowCutSlot ? lite::Shape::lowCut : lite::Shape::peak;
}
// a row with a high shelf has it as the last section of the biquad layer after the last clip, the others go by their place
int slot(const Model& m, size_t l, int sec) {
    if (sec < std::ssize(m.places[l]))
        return m.places[l][static_cast<size_t>(sec)];
    const auto after = m.pattern.begin() + static_cast<std::ptrdiff_t>(l) + 1;
    return m.highShelf && sec == m.sectionCount[l] - 1 && std::find(m.pattern.begin(), after, clip) != after && std::find(after, m.pattern.end(), biquad) == m.pattern.end()
        ? sections : std::min(sec + m.slotFrom[l], sections - 1);
}
constexpr double bandEdges[] = {0, 300, 2000, 6000, 12000, 24000};

// autolite RECIPE per kind with the fitter defaults it leaves in place
struct Recipe {
    int curvePoints, eqLayer;
    double esr, balanceFloor, bands, rate;
    bool waveLog, lowVolume;
    double amount;  // the clip amount term's weight (fastfit LOSS_CLIPAMT)
};
Recipe recipe(Kind kind) {
    return kind == Kind::preamp ? Recipe{17, 2, 1, 1e-6, 0, .01, true, true, wAmount}
        : kind == Kind::power   ? Recipe{5, -1, .03, .003, 1e-4, .003, false, false, 0}
                                : Recipe{9, 5, 1, 1e-6, 0, .01, true, true, wAmount};
}

struct Cancelled {};

double sigmoid(double z) { return 1 / (1 + std::exp(-z)); }
double softplus(double z) { return std::max(z, 0.0) + std::log1p(std::exp(-std::fabs(z))); }
double bounded(double r, double lo, double hi) { return lo + (hi - lo) * sigmoid(r); }
// r inside [lo, hi] to within e^-4 of a log unit, smooth past the bounds where a clamp has no gradient; slope: its derivative
double softClamp(double r, double lo, double hi, double& slope) {
    slope = sigmoid(4 * (r - lo)) - sigmoid(4 * (r - hi));
    return lo + (softplus(4 * (r - lo)) - softplus(4 * (r - hi))) / 4;
}
double unclamped(double v, double lo, double hi) {  // softClamp's inverse by Newton, exact to the float bit inside the bounds
    double r = v, slope;
    for (int i = 0; i < 4; i++)
        r -= (softClamp(r, lo, hi, slope) - v) / slope;
    return r;
}
double rawBounded(double v, double lo, double hi) {
    const double p = std::clamp((v - lo) / (hi - lo), 1e-6, 1 - 1e-6);
    return std::log(p / (1 - p));
}

// ---------------------------------------------------------------- per-piece biquad coefficients, forward-mode duals
struct D5 {
    double v, d[5] = {};
    D5(double x = 0) : v(x) {}
};
D5 var(double x, int i) { D5 r(x); r.d[i] = 1; return r; }
#define LITEFIT_DUAL(op, dv)                         \
    D5 operator op(const D5& a, const D5& b) {       \
        D5 r(a.v op b.v);                            \
        for (int i = 0; i < 5; i++) r.d[i] = dv;     \
        return r;                                    \
    }
LITEFIT_DUAL(+, a.d[i] + b.d[i])
LITEFIT_DUAL(-, a.d[i] - b.d[i])
LITEFIT_DUAL(*, a.d[i] * b.v + a.v * b.d[i])
LITEFIT_DUAL(/, (a.d[i] * b.v - a.v * b.d[i]) / (b.v * b.v))
D5 chain(const D5& a, double v, double dv) { D5 r(v); for (int i = 0; i < 5; i++) r.d[i] = a.d[i] * dv; return r; }
D5 exp(const D5& a) { const double e = std::exp(a.v); return chain(a, e, e); }
D5 dsig(const D5& a) { const double s = sigmoid(a.v); return chain(a, s, s * (1 - s)); }
D5 cos(const D5& a) { return chain(a, std::cos(a.v), -std::sin(a.v)); }
D5 sin(const D5& a) { return chain(a, std::sin(a.v), std::cos(a.v)); }
D5 sqrt(const D5& a) { const double s = std::sqrt(a.v); return chain(a, s, .5 / s); }
D5 dclamp(const D5& a, double lo, double hi) { return a.v < lo ? D5(lo) : a.v > hi ? D5(hi) : a; }

// fastfit.group_coefficients for one section: (b0, b1, b2, a1, a2) and their derivatives by (freq, gain, q raw, knob
// octave move, knob dB move)
void sectionCoefficients(int s, bool shelf, double fr, double gr, double qr, double mf, double mg, double c[5], double dc[5][5]) {
    const D5 F = var(fr, 0), G = var(gr, 1), Q = var(qr, 2), MF = var(mf, 3), MG = var(mg, 4);
    const double lo = sectionLo[s], hi = sectionTop(s, shelf);
    D5 f = exp(D5(std::log(lo)) + D5(std::log(hi) - std::log(lo)) * dsig(F));
    f = dclamp(f * exp(MF * D5(std::log(2.0))), wideKnobs ? 20 : lo, wideKnobs ? 20000 : hi);
    const D5 g = dclamp(D5(-gainSpan) + D5(2 * gainSpan) * dsig(G) + MG * D5(6.0), -30, 30);
    const D5 q = dclamp(D5(qFloor) + D5(4 - qFloor) * dsig(Q), 1e-3, 1e30);
    const auto out = lite::rbj(sectionShape(s, shelf), f, g, q, sampleRate);
    for (size_t i = 0; i < 5; i++) {
        c[i] = out[i].v;
        for (size_t j = 0; j < 5; j++) dc[i][j] = out[i].d[j];
    }
}

// ---------------------------------------------------------------- four pieces side by side
#if defined(LITEFIT_LANES)
// eight float lanes per V in the lanes build: GCC and Clang left the lane loops below mostly scalar
typedef float Lanes __attribute__((vector_size(lanes * sizeof(float))));
struct alignas(sizeof(Lanes)) V {  // where AVX is off the vector type alone gets 16, and std::vector<V> allocates there
    Lanes a = {};
};
#define LITEFIT_VOP(op)                                                                      \
    LITEFIT_HOT inline V operator op(V x, V y) { return {x.a op y.a}; }                                  \
    LITEFIT_HOT inline V operator op(V x, double y) { return {x.a op static_cast<float>(y)}; }           \
    LITEFIT_HOT inline V operator op(double x, V y) { return {static_cast<float>(x) op y.a}; }           \
    LITEFIT_HOT inline V& operator op##=(V& x, V y) { return x = x op y; }
LITEFIT_VOP(+)
LITEFIT_VOP(-)
LITEFIT_VOP(*)
LITEFIT_VOP(/)
LITEFIT_HOT inline V operator-(V x) { return {-x.a}; }
LITEFIT_HOT inline V load(const float* p) { V r; std::memcpy(&r.a, p, sizeof r.a); return r; }
LITEFIT_HOT inline void store(float* p, V v) { std::memcpy(p, &v.a, sizeof v.a); }
#else
struct V {
    double a[lanes] = {};
};
#define LITEFIT_VOP(op)                                                                                         \
    inline V operator op(V x, V y) { for (int i = 0; i < lanes; ++i) x.a[i] = x.a[i] op y.a[i]; return x; }   \
    inline V operator op(V x, double y) { for (int i = 0; i < lanes; ++i) x.a[i] = x.a[i] op y; return x; }   \
    inline V operator op(double x, V y) { for (int i = 0; i < lanes; ++i) y.a[i] = x op y.a[i]; return y; }   \
    inline V& operator op##=(V& x, V y) { return x = x op y; }
LITEFIT_VOP(+)
LITEFIT_VOP(-)
LITEFIT_VOP(*)
LITEFIT_VOP(/)
inline V operator-(V x) { for (auto& v : x.a) v = -v; return x; }
inline V load(const float* p) { V r; for (int i = 0; i < lanes; ++i) r.a[i] = p[i]; return r; }
inline void store(float* p, V v) { for (int i = 0; i < lanes; ++i) p[i] = static_cast<float>(v.a[i]); }
#endif
template <typename F> LITEFIT_HOT V gather(F f) { V r; for (int i = 0; i < lanes; ++i) r.a[i] = f(i); return r; }
LITEFIT_HOT inline int laneCount(V) { return lanes; }
LITEFIT_HOT inline auto laneOf(V v, int i) { return v.a[i]; }
template <typename C> LITEFIT_HOT void setLane(V& v, int i, C value) { v.a[i] = value; }

// [time][lane] buffers hold `pad` zero steps before and after the model's: its FIRs and sections read back and ahead into them
constexpr int pad = kernelSize;
float* at(std::vector<float>& v, int t) { return v.data() + static_cast<size_t>(t + pad) * lanes; }
// one time step of such a buffer, as GainLite.h's block functions take it
struct Step {
    float a[lanes];
    LITEFIT_HOT explicit Step(V v) { store(a, v); }
    LITEFIT_HOT explicit operator V() const { return load(a); }
};
Step* steps(std::vector<float>& v) { return reinterpret_cast<Step*>(at(v, 0)); }

// ---------------------------------------------------------------- per evaluation and per piece derived values
struct Shared {
    const Model* m;
    Recipe r;
    int L, nk, nkf;
    double lg, la, fa, sa;
    double og[maxLayers], dog[maxLayers], bg[maxLayers], p[maxLayers][clipValues], dp[maxLayers][11];
    double knot[maxKnobs][maxCurve];  // each knob curve's knots
    wdf::Hermite<double> cubic[maxLayers][maxTable + 1];
    double below[maxLayers][maxTable + 1];  // the clip table's integral at its knots (clip_adaa)
};

// a smooth monotone curve through five points evenly on the track fraction r (the engine's own taper of the knob's pot: a linear track for
// a knob that is not a pot), Fritsch-Butland cubic: the points' first value and four softplus steps; duals by the five points' values
double fewStep(const double* raw, int q) {  // softmax over raw[1..4], shifted by their largest
    const double top = std::max({raw[1], raw[2], raw[3], raw[4]});
    double sum = 0;
    for (int p = 1; p < 5; p++)
        sum += std::exp(raw[p] - top);
    return std::exp(raw[q] - top) / sum;
}
D5 fewPoints(const double* raw, double r) {
    D5 v[5];
    for (int q = 0; q < 5; q++)
        v[q] = var(!q ? (fewNormal ? 0 : raw[0]) : v[q - 1].v + (fewNormal ? fewStep(raw, q) : softplus(raw[q])), q);
    const double h = .25, u = std::clamp(r / h - std::min(static_cast<int>(r / h), 3), 0.0, 1.0);
    const int k = std::min(static_cast<int>(r / h), 3);
    const auto secant = [&](int q) { return (v[q + 1] - v[q]) / D5(h); };
    const auto slope = [&](int q) { return q == 0 ? secant(0) : q == 4 ? secant(3) : D5(2) * secant(q - 1) * secant(q) / (secant(q - 1) + secant(q)); };
    return D5(2 * u * u * u - 3 * u * u + 1) * v[k] + D5((u * u * u - 2 * u * u + u) * h) * slope(k) + D5(3 * u * u - 2 * u * u * u) * v[k + 1] +
           D5((u * u * u - u * u) * h) * slope(k + 1);
}
D5 fewPointsKnot(const Model& m, int j, int i) {
    const Knob& k = m.knobs[static_cast<size_t>(j)];
    const double t = static_cast<double>(i) / (m.curvePoints - 1);
    const double pos = m.knobWarp ? t * t : t;
    return fewPoints(m.theta.data() + m.curve + j * m.curvePoints, fewOnTrack ? wdf::taperFraction(pos, static_cast<wdf::PotTaper>(k.taper), k.taperMid) : pos);
}

void knobKnots(const Model& m, int j, double* out) {
    const double* r = m.theta.data() + m.curve + j * m.curvePoints;
    for (int i = 0; i < m.curvePoints; i++)
        out[i] = fewKnots ? fewPointsKnot(m, j, i).v : !monotoneKnobs ? r[i] : i == 0 ? r[0] : out[i - 1] + softplus(r[i]);
}

Shared derive(const Model& m, const Recipe& r) {
    Shared s{};
    s.m = &m;
    s.r = r;
    s.L = static_cast<int>(m.pattern.size());
    s.nk = static_cast<int>(m.knobs.size());
    s.nkf = static_cast<int>(m.kfirKnobs.size());
    const double* c = m.theta.data() + m.control;
    s.lg = bounded(c[0], .25, 4);
    s.la = bounded(c[1], .9, .9999);
    s.fa = bounded(c[2], .2, .99);
    s.sa = bounded(c[3], .9, .99995);
    for (int j = 0; j < s.nk; j++)
        knobKnots(m, j, s.knot[j]);
    for (int l = 0; l < s.L; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const auto th = [&](int i) { return m.theta[static_cast<size_t>(i)]; };
        double slope;
        s.og[l] = std::exp(softClamp(th(at.out), std::log(1e-3), std::log(1e3), slope)); s.dog[l] = s.og[l] * slope;
        s.bg[l] = at.branch >= 0 ? th(at.branch) : 1;
        double *p = s.p[l], *d = s.dp[l];
        if (m.pattern[static_cast<size_t>(l)] != clip)
            continue;
        p[0] = std::exp(softClamp(th(at.in), std::log(.1), std::log(driveMax), d[0])); d[0] *= p[0];
        p[1] = 1.5 * sigmoid(th(at.over));
        p[2] = bounded(th(at.threshold), .1, 1.5);
        p[3] = bounded(th(at.sharpness), 1, 12);
        p[4] = bounded(th(at.shape), .25, 8);
        p[5] = bounded(th(at.texture), 0, 2);
        p[6] = bounded(th(at.leak), 0, .35);
        p[kneeAt] = std::exp(softClamp(th(at.knee), std::log(.5), std::log(8.0), slope));
        p[7] = at.sag >= 0 ? th(at.sag) : 0;
        p[9] = s.og[l];
        const double tb = std::tanh(th(at.bias));
        p[10] = 1.5 * tb; d[10] = 1.5 * (1 - tb * tb);
        if (at.table >= 0) {
            lite::clipTable(m.theta.data() + at.table, m.tableN + 1, tableRange).monotone(s.cubic[l]);
            lite::clipBelow(lite::clipTable(m.theta.data() + at.table, m.tableN + 1, tableRange, s.cubic[l]), s.below[l]);
        }
    }
    return s;
}

struct Lane {
    double k[maxKnobs], outScale;  // polarity times the fade of the LEVEL_ZERO knobs
    double knot[maxKnobs], rest[maxKnobs];  // on the knob curves at the position and at the default
    double coef[maxLayers][sections][5], dcoef[maxLayers][sections][5][5], lev[maxLayers];
    double w[maxCorners], taps[kernelSize];
    double gcoef[maxLayers][sections][5], glev[maxLayers], gog[maxLayers], gbr[maxLayers], gtaps[kernelSize], gk[maxKnobs], gp[maxLayers][clipValues];
    double kc[maxLayers][3], gkc[maxLayers][3];  // the K rows at the clip knob: log drive, bias, log output; their gradient
    double clipKnot;
};

void deriveLane(Lane& ln, const Shared& s, const float* pos) {
    const Model& m = *s.m;
    const int points = m.curvePoints;
    for (int j = 0; j < s.nk; j++) {
        const auto knob = lite::curve(s.knot[j], points);
        ln.knot[j] = lite::onCurve(static_cast<double>(pos[j]), m.knobWarp);
        ln.rest[j] = lite::onCurve(m.knobs[static_cast<size_t>(j)].defaultValue, m.knobWarp);
        ln.k[j] = knob.at(ln.knot[j]) - knob.at(ln.rest[j]);
    }
    ln.outScale = m.polarity;
    ln.clipKnot = m.clipKnob < 0 ? 0 : lite::onCurve(static_cast<double>(pos[m.clipKnob]));
    for (const int z : m.zeroKnobs)
        ln.outScale *= std::clamp(static_cast<double>(pos[z]) * (points - 1), 0.0, 1.0);
    for (int l = 0; l < s.L; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const double* th = m.theta.data();
        const int mode = m.pattern[static_cast<size_t>(l)];
        if (mode == biquad) {
            const double *eq = th + at.eq, *lm = th + at.level;
            for (int sec = 0; sec < sections; sec++) {
                double mg = 0, mf = 0;
                for (int j = 0; j < s.nk; j++) {
                    mg += eq[(sec * 2 + 0) * s.nk + j] * ln.k[j];
                    mf += eq[(sec * 2 + 1) * s.nk + j] * ln.k[j];
                }
                sectionCoefficients(slot(m, static_cast<size_t>(l), sec), m.shelf, th[at.freq + sec], th[at.gain + sec], th[at.q + sec], mf, mg, ln.coef[l][sec], ln.dcoef[l][sec]);
            }
            double e = 0;
            for (int j = 0; j < s.nk; j++)
                e += lm[j] * ln.k[j];
            for (int i = 0, pair = s.nk; m.knobPairs && i < s.nk; i++)
                for (int j = i + 1; j < s.nk; j++)
                    e += lm[pair++] * ln.k[i] * ln.k[j];
            ln.lev[l] = std::pow(10.0, e);  // LEVEL_DB / 20 = 1
        } else if (mode == kfir) {
            const int nc = 1 << s.nkf;
            for (int c = 0; c < nc; c++)
                ln.w[c] = lite::cornerWeight(c, s.nkf, [&](int i) { return pos[m.kfirKnobs[static_cast<size_t>(i)]]; });
            for (int j = 0; j < kernelSize; j++) {
                double sum = 0;
                for (int c = 0; c < nc; c++)
                    sum += ln.w[c] * th[at.taps + (m.tied ? 0 : c) * kernelSize + j];
                ln.taps[j] = sum;
            }
        } else if (mode == fir) {
            std::copy_n(th + at.taps, kernelSize, ln.taps);
        } else {
            for (int c = 0; c < 3; c++)  // fastfit.gain_curve
                ln.kc[l][c] = at.kclip < 0 ? 0 : lite::curve(th + at.kclip + c * maxCurve, maxCurve).at(ln.clipKnot);
        }
    }
    std::memset(ln.gcoef, 0, sizeof ln.gcoef); std::memset(ln.glev, 0, sizeof ln.glev); std::memset(ln.gog, 0, sizeof ln.gog);
    std::memset(ln.gbr, 0, sizeof ln.gbr); std::memset(ln.gtaps, 0, sizeof ln.gtaps); std::memset(ln.gk, 0, sizeof ln.gk);
    std::memset(ln.gp, 0, sizeof ln.gp); std::memset(ln.gkc, 0, sizeof ln.gkc);
}

// set by fit(): its kernels (own FFT, no gradient through the older warm-up); lossAndGradient, the
// parity test's entry, keeps the reference fitter's
std::atomic<bool> directRun{false};
bool directFit() { return directRun.load(std::memory_order_relaxed); }

// An n-point real FFT as an n/2-point complex radix-2 one plus the split, in juce::dsp::FFT's real-only layout (re, im of
// bins 0..n/2; the inverse reads them as a Hermitian spectrum and scales by 1/n). JUCE's fallback transforms a full n-point
// complex buffer and was most of a direct-fit evaluation.
template <typename T> struct RealFft {
    int n, h;
    std::vector<int> rev;
    std::vector<float> tr, ti, sr, si;  // per-stage twiddles (stage of half m at m - 1), split twiddles
    std::vector<T> re, im;
    explicit RealFft(int order) : n(1 << order), h(n / 2), rev(static_cast<size_t>(h)), tr(static_cast<size_t>(h)), ti(static_cast<size_t>(h)),
                                  sr(static_cast<size_t>(h)), si(static_cast<size_t>(h)), re(static_cast<size_t>(h)), im(static_cast<size_t>(h)) {
        for (int i = 0; i < h; i++)
            for (int b = 1, j = i; b < h; b <<= 1, j >>= 1)
                rev[static_cast<size_t>(i)] = (rev[static_cast<size_t>(i)] << 1) | (j & 1);
        for (int m = 1; m < h; m <<= 1)
            for (int j = 0; j < m; j++) {
                tr[static_cast<size_t>(m - 1 + j)] = static_cast<float>(std::cos(pi * j / m));
                ti[static_cast<size_t>(m - 1 + j)] = static_cast<float>(-std::sin(pi * j / m));
            }
        for (int k = 0; k < h; k++) {
            sr[static_cast<size_t>(k)] = static_cast<float>(std::cos(2 * pi * k / n));
            si[static_cast<size_t>(k)] = static_cast<float>(-std::sin(2 * pi * k / n));
        }
    }
    LITEFIT_HOT void complexFft(float sign) {  // sign -1: the inverse direction, unscaled
        for (int i = 0; i < h; i++)
            if (const int j = rev[static_cast<size_t>(i)]; j > i) {
                std::swap(re[static_cast<size_t>(i)], re[static_cast<size_t>(j)]);
                std::swap(im[static_cast<size_t>(i)], im[static_cast<size_t>(j)]);
            }
        for (int m = 1; m < h; m <<= 1)
            for (int i = 0; i < h; i += 2 * m) {
                T *ar = re.data() + i, *ai = im.data() + i, *br = ar + m, *bi = ai + m;
                const float *wr = tr.data() + m - 1, *wi = ti.data() + m - 1;
                for (int j = 0; j < m; j++) {
                    const T xr = br[j] * wr[j] - sign * bi[j] * wi[j], xi = br[j] * wi[j] * sign + bi[j] * wr[j];
                    br[j] = ar[j] - xr; bi[j] = ai[j] - xi;
                    ar[j] += xr; ai[j] += xi;
                }
            }
    }
    LITEFIT_HOT void forward(T* io) {
        for (int k = 0; k < h; k++) {
            re[static_cast<size_t>(k)] = io[2 * k];
            im[static_cast<size_t>(k)] = io[2 * k + 1];
        }
        complexFft(1);
        for (int k = 0; k <= h; k++) {
            const size_t a = static_cast<size_t>(k % h), b = static_cast<size_t>((h - k) % h), u = static_cast<size_t>(k % h);
            const T er = .5f * (re[a] + re[b]), ei = .5f * (im[a] - im[b]), or_ = .5f * (im[a] + im[b]), oi = .5f * (re[b] - re[a]);
            const float c = k == h ? -1.f : sr[u], d = k == h ? 0.f : si[u];
            io[2 * k] = er + c * or_ - d * oi;
            io[2 * k + 1] = ei + c * oi + d * or_;
        }
    }
    LITEFIT_HOT void inverse(T* io) {
        for (int k = 0; k < h; k++) {
            const T xr = io[2 * k], xi = io[2 * k + 1], yr = io[2 * (h - k)], yi = -io[2 * (h - k) + 1];
            const T er = .5f * (xr + yr), ei = .5f * (xi + yi), dr = .5f * (xr - yr), di = .5f * (xi - yi);
            const float c = sr[static_cast<size_t>(k)], d = -si[static_cast<size_t>(k)];
            const T or_ = dr * c - di * d, oi = dr * d + di * c;
            re[static_cast<size_t>(k)] = er - oi;
            im[static_cast<size_t>(k)] = ei + or_;
        }
        complexFft(-1);
        for (int k = 0; k < h; k++) {
            io[2 * k] = re[static_cast<size_t>(k)] / static_cast<float>(h);
            io[2 * k + 1] = im[static_cast<size_t>(k)] / static_cast<float>(h);
        }
    }
};

// ---------------------------------------------------------------- spectra: torch.stft (centre, reflect, periodic Hann) and its adjoint
struct Stft {
    int n, hop, length, frames, bins;
    juce::dsp::FFT fft;
    RealFft<float> fast;
    std::vector<double> hann, pad, kept;
    std::vector<float> spectrum;
    Stft(int order, int hop_, int length_)
        : n(1 << order), hop(hop_), length(length_), frames(length_ / hop_ + 1), bins(n / 2 + 1), fft(order), fast(order), hann(static_cast<size_t>(n)),
          pad(static_cast<size_t>(length_ + n)), kept(static_cast<size_t>(frames * bins * 2)), spectrum(static_cast<size_t>(2 * n)) {
        for (int i = 0; i < n; i++)
            hann[static_cast<size_t>(i)] = .5 - .5 * std::cos(2 * pi * i / n);
    }
    int reflect(int j) const { return j < 0 ? -j : j >= length ? 2 * (length - 1) - j : j; }
    // |X|^2 per [frame][bin]; with keep the spectra stay for the adjoint
    void power(const double* audio, double* out, bool keep) {
        for (int i = 0; i < length + n; i++)
            pad[static_cast<size_t>(i)] = audio[reflect(i - n / 2)];
        for (int f = 0; f < frames; f++) {
            for (int i = 0; i < n; i++)
                spectrum[static_cast<size_t>(i)] = static_cast<float>(pad[static_cast<size_t>(f * hop + i)] * hann[static_cast<size_t>(i)]);
            directFit() ? fast.forward(spectrum.data()) : fft.performRealOnlyForwardTransform(spectrum.data(), true);
            for (int k = 0; k < bins; k++) {
                const double re = spectrum[static_cast<size_t>(2 * k)], im = spectrum[static_cast<size_t>(2 * k + 1)];
                out[f * bins + k] = re * re + im * im;
                if (keep) {
                    kept[static_cast<size_t>((f * bins + k) * 2)] = re;
                    kept[static_cast<size_t>((f * bins + k) * 2 + 1)] = im;
                }
            }
        }
    }
    // the gradient by power [frame][bin] of the kept spectra, added onto gAudio
    void adjoint(const double* gPower, double* gAudio) {
        adjointSpectra(gAudio, [&](int f, int k, int part) { return gPower[f * bins + k] * kept[static_cast<size_t>((f * bins + k) * 2 + part)]; });
    }
    // half: half the gradient by the real (part 0) and imaginary (part 1) value of bin k of frame f
    template <typename Half> void adjointSpectra(double* gAudio, const Half& half) {
        std::fill(pad.begin(), pad.end(), 0.0);
        for (int f = 0; f < frames; f++) {
            for (int k = 0; k < bins; k++) {
                spectrum[static_cast<size_t>(2 * k)] = static_cast<float>(half(f, k, 0));
                spectrum[static_cast<size_t>(2 * k + 1)] = static_cast<float>(half(f, k, 1));
            }
            spectrum[0] *= 2;  // DC and Nyquist appear once in the inverse sum, twice in d|X|^2/dx
            spectrum[1] = 0;
            spectrum[static_cast<size_t>(2 * (bins - 1))] *= 2;
            spectrum[static_cast<size_t>(2 * (bins - 1) + 1)] = 0;
            directFit() ? fast.inverse(spectrum.data()) : fft.performRealOnlyInverseTransform(spectrum.data());
            for (int i = 0; i < n; i++)
                pad[static_cast<size_t>(f * hop + i)] += spectrum[static_cast<size_t>(i)] * double(n) * hann[static_cast<size_t>(i)];
        }
        for (int i = 0; i < length + n; i++)
            gAudio[reflect(i - n / 2)] += pad[static_cast<size_t>(i)];
    }
};

// the spectral term's bands: 64 HTK mel bands from 10 Hz to 24 kHz over the bins of one Stft
struct MelBank {
    static constexpr int bands = 64;
    int bins;
    std::vector<int> k0, k1;
    std::vector<double> w;
    explicit MelBank(int bins_) : bins(bins_), k0(bands, bins_), k1(bands, 0), w(static_cast<size_t>(bands * bins_)) {
        const auto hz2mel = [](double f) { return 2595.0 * std::log10(1.0 + f / 700.0); };
        const auto mel2hz = [](double m) { return 700.0 * (std::pow(10.0, m / 2595.0) - 1.0); };
        const double m0 = hz2mel(10.0), m1 = hz2mel(24000.0);
        std::vector<double> fp(bands + 2);
        for (int i = 0; i < bands + 2; i++)
            fp[static_cast<size_t>(i)] = mel2hz(m0 + (m1 - m0) * i / (bands + 1));
        for (int k = 0; k < bins; k++)
            for (int b = 0; b < bands; b++) {
                const size_t u = static_cast<size_t>(b);
                const double f = 24000.0 * k / (bins - 1), weight = std::max(0.0, std::min((f - fp[u]) / (fp[u + 1] - fp[u]), (fp[u + 2] - f) / (fp[u + 2] - fp[u + 1])));
                if (weight > 0) {
                    w[u * static_cast<size_t>(bins) + static_cast<size_t>(k)] = weight;
                    k0[u] = std::min(k0[u], k);
                    k1[u] = std::max(k1[u], k + 1);
                }
            }
    }
    void apply(const double* power, int frames, double* into) const {
        for (int f = 0; f < frames; f++)
            for (int b = 0; b < bands; b++) {
                double sum = 0;
                for (int k = k0[static_cast<size_t>(b)]; k < k1[static_cast<size_t>(b)]; k++)
                    sum += w[static_cast<size_t>(b * bins + k)] * power[f * bins + k];
                into[f * bands + b] = sum;
            }
    }
};

int band(int k, int n) {  // fastfit.GAP_BANDS: the band of bin k of an n-point spectrum, -1 for none
    const double f = sampleRate * k / n;
    for (int b = 0; b < bandCount; b++)
        if (f >= bandEdges[b] && f < bandEdges[b + 1])
            return b;
    return -1;
}

// fastfit.clip_amount of one chunk: how much y clips against its own input x, phase-free: gain per 1024-sample frame
// (the compression curve), level and nonlinear share (1 - input/output coherence) per band, frame kurtosis; w: the frames
// within 50 dB of the input's loudest
constexpr int amountFrames = chunk / 512 + 1, kurtFrames = chunk / 512 - 1;
constexpr double amountEdges[] = {40, 150, 400, 2000, 3000, 4500, 7000, 10000};
constexpr int amountBands = static_cast<int>(std::size(amountEdges)) - 1;
struct Amount {
    double gain[amountFrames], kurt[kurtFrames], skew[kurtFrames], m2[kurtFrames], level[amountBands], share[amountBands], between[amountBands], betweenAll[amountBands], left[levelBins], leftAll[levelBins], w[amountFrames], on;
};

// ---------------------------------------------------------------- one thread's buffers, [time][lane]
struct Work {
    int n = 0;
    std::vector<int> pattern;
    std::vector<float> x, out, g, y, gate, envelope, s[maxLayers][sections + 1];
    Stft spec[2]{{9, 256, chunk}, {11, 1024, chunk}}, bands{10, 512, chunk}, spectra{10, 512, chunk};
    const MelBank bank[2]{MelBank(spec[0].bins), MelBank(spec[1].bins)};
    std::vector<double> frame = std::vector<double>(chunk), gframe = std::vector<double>(chunk), specPower = std::vector<double>(static_cast<size_t>(spec[1].frames * spec[1].bins)),
        specGradient = specPower, specBands = std::vector<double>(static_cast<size_t>(spec[0].frames * MelBank::bands)),
                        bandPower = std::vector<double>(static_cast<size_t>(bands.frames * bands.bins)),
                        amountPower, amountBins, input = std::vector<double>(chunk), combPower, leftH, leftGrad;
    static constexpr int combFrames = chunk / 4096 + 1, combBins = static_cast<int>(10000 * 8192 / sampleRate) + 1;
    Stft comb{13, 4096, chunk};
    void resize(int samples, const std::vector<int>& shape) {
        if (n == samples && pattern == shape)
            return;
        n = samples;
        pattern = shape;
        const size_t size = static_cast<size_t>(samples + 2 * pad) * lanes;
        for (auto* v : {&x, &out, &g, &y, &gate, &envelope})
            v->assign(size, 0);
        for (size_t l = 0; l < shape.size(); l++) {
            for (int j = 0; j < (shape[l] == biquad ? sections + 1 : 1); j++)
                s[l][j].assign(size, 0);
        }
    }
    // what amount() needs of the input x, which stays the same over a fit: its spectra (floats widened, so kept exactly) and
    // its level per frame in dB
    static constexpr size_t amountSpectraOnly = static_cast<size_t>(amountFrames) * (1024 / 2 + 1) * 2;  // spectra: 1024-point frames
    static inline const size_t amountSpectra = amountSpectraOnly + (combAmount ? static_cast<size_t>(combFrames * combBins) : 0);  // then the teeth
    void inputSpectra(const double* x, float* X, double* lx) {
        const int F = spectra.frames, K = spectra.bins;
        amountPower.resize(static_cast<size_t>(F * K));
        spectra.power(x, amountPower.data(), true);
        std::copy(spectra.kept.begin(), spectra.kept.end(), X);
        for (int f = 0; f < F; f++)
            lx[f] = 10 * std::log10(std::accumulate(amountPower.data() + f * K, amountPower.data() + (f + 1) * K, 0.0) + 1e-12);
        if (!combAmount)
            return;
        combPower.resize(static_cast<size_t>(comb.frames * comb.bins));
        comb.power(x, combPower.data(), false);
        for (int f = 0; f < combFrames; f++)
            teeth(combPower.data() + f * comb.bins, X + amountSpectraOnly + f * combBins);
    }
    // the input's harmonic comb in one 8192-point frame up to 10 kHz: 1 within 2 bins of a partial standing 10 dB over its
    // neighbourhood (chords) or of a multiple of the frame's f0 (harmonic sum 60-1200 Hz, refined on the first 16 partials' peaks)
    static int combBand(int k) {
        for (int i = 0; i < amountBands; i++)
            if (const double hz = sampleRate * k / 8192; hz >= amountEdges[i] && hz < amountEdges[i + 1])
                return i;
        return -1;
    }
    static void teeth(const double* p, float* m) {
        const double top = *std::max_element(p, p + combBins);
        const auto mark = [&](double c) {
            for (long k = std::lround(c) - 2; k <= std::lround(c) + 2; k++)
                if (k >= 0 && k < combBins)
                    m[k] = 1;
        };
        std::fill(m, m + combBins, 0.0f);
        for (int k = 6; k + 6 < combBins; k++)
            if (p[k] > 1e-8 * top && p[k] >= p[k - 1] && p[k] >= p[k + 1] && p[k] > 10 * *std::min_element(p + k - 6, p + k + 7))
                mark(k);
        const auto at = [&](double c) { const long k = std::lround(c); return k < combBins ? std::sqrt(p[k]) : 0.0; };
        double best = 0, f0 = 0, num = 0, den = 0;
        for (double c = 60 * 8192 / sampleRate; c <= 1200 * 8192 / sampleRate; c += .25) {
            double sum = 0;
            for (int h = 1; h <= 8; h++)
                sum += at(h * c) - at((h - .5) * c);
            if (sum > best)
                best = sum, f0 = c;
        }
        for (int h = 1; f0 > 0 && h <= 16 && h * f0 + 2 < combBins; h++) {
            long k = std::lround(h * f0);
            for (const long j : {k - 1, k + 1})
                k = p[j] > p[k] ? j : k;
            num += std::sqrt(p[k]) * h * static_cast<double>(k), den += std::sqrt(p[k]) * h * h;
        }
        for (double c = den > 0 ? num / den : 0; c > 0 && c < combBins; c += num / den)
            mark(c);
    }
    // y's clip amount against x (its inputSpectra) into a; against a target t (weights by `scale`: gain, kurtosis, bands) also
    // the loss term, its gradient added onto gy
    double amount(const float* X, const double* lx, const double* y, Amount& a, const Amount* t, const double* scale, double* gy) {
        const int F = spectra.frames, K = spectra.bins;
        const double k10 = 10 / ln10;
        amountPower.resize(static_cast<size_t>(F * K));
        double* pyy = amountPower.data();
        spectra.power(y, pyy, true);
        const auto& Y = spectra.kept;
        double py[amountFrames], loudest = -1e300;
        for (int f = 0; f < F; f++) {
            py[f] = std::accumulate(pyy + f * K, pyy + (f + 1) * K, 0.0);
            a.gain[f] = 10 * std::log10(py[f] + 1e-12) - lx[f];
            loudest = std::max(loudest, lx[f]);
        }
        a.on = 0;
        for (int f = 0; f < F; f++)
            a.on = std::max(a.on, a.w[f] = lx[f] > loudest - 50 && lx[f] > -100 ? 1.0 : 0.0);
        std::vector<double>& syy = amountBins;  // per bin: syy, sxx, re and im of the cross spectrum
        syy.assign(static_cast<size_t>(K) * 4, 0.0);
        for (int f = 0; f < F; f++)
            for (int k = 0; k < K; k++) {
                const size_t u = static_cast<size_t>(f * K + k);
                double* b = syy.data() + k * 4;
                b[0] += pyy[u]; b[1] += static_cast<double>(X[2 * u]) * X[2 * u] + static_cast<double>(X[2 * u + 1]) * X[2 * u + 1];
                b[2] += X[2 * u] * Y[2 * u] + X[2 * u + 1] * Y[2 * u + 1];
                b[3] += X[2 * u] * Y[2 * u + 1] - X[2 * u + 1] * Y[2 * u];
            }
        const auto bandOf = [&](int k) { const double hz = sampleRate * k / spectra.n; int b = -1; for (int i = 0; i < amountBands; i++) if (hz >= amountEdges[i] && hz < amountEdges[i + 1]) b = i; return b; };
        double sum[amountBands] = {}, nonlinear[amountBands] = {};
        for (int k = 0; k < K; k++)
            if (const int b = bandOf(k); b >= 0) {
                const double* v = syy.data() + k * 4;
                sum[b] += v[0];
                nonlinear[b] += (1 - (v[2] * v[2] + v[3] * v[3]) / (v[0] * v[1] + 1e-20)) * v[0];  // coherence <= 1 (Cauchy-Schwarz)
            }
        // shareAmount: level = the band's share of the output's power, share = its nonlinear part over the band floored at 1e-3 of
        // that power; both compared by relativeError, so an empty band or distortion never puts a log's pole next to the fit
        constexpr double floorLevel = 1e-3, floorShare = 1e-2, floorBand = 1e-3;
        const double power = std::accumulate(sum, sum + amountBands, 1e-20);
        for (int b = 0; b < amountBands; b++) {
            a.level[b] = shareAmount ? sum[b] / power : 10 * std::log10(sum[b] + 1e-12);
            a.share[b] = shareAmount ? nonlinear[b] / (sum[b] + floorBand * power) : 10 * std::log10(nonlinear[b] / (sum[b] + 1e-12) + 1e-4);
        }
        double leftLoss = 0;
        if (leftByLevel) {
            // H = Sxy / Sxx per bin over the chunk; E = Y - H X per frame; share left = |E|^2 / |Y|^2 summed over the frames of a level
            // bin (from the input). Gradient, half by Re/Im of Y_f: c_f E_f - conj(Q) X_f / Sxx with Q = sum_g c_g conj(E_g) X_g
            int binOf[amountFrames];
            for (int f = 0; f < F; f++) {
                binOf[f] = -1;
                for (int i = levelBins - 1; i >= 0; i--)
                    binOf[f] = loudest - lx[f] < levelBinEdges[i] ? i : binOf[f];
            }
            leftH.assign(static_cast<size_t>(K) * 2, 0.0);
            for (int k = 0; k < K; k++)
                if (bandOf(k) >= 0) {
                    const double* v = syy.data() + k * 4;
                    leftH[2 * k] = v[2] / (v[1] + 1e-20), leftH[2 * k + 1] = v[3] / (v[1] + 1e-20);
                }
            const auto residual = [&](int f, int k, double& re, double& im) {
                const size_t u = static_cast<size_t>(f * K + k);
                const double hr = leftH[2 * k], hi = leftH[2 * k + 1];
                re = Y[2 * u] - (hr * X[2 * u] - hi * X[2 * u + 1]), im = Y[2 * u + 1] - (hr * X[2 * u + 1] + hi * X[2 * u]);
            };
            double all[levelBins] = {}, off[levelBins] = {}, total = 1e-20;
            for (int f = 0; f < F; f++)
                for (int k = 0; binOf[f] >= 0 && k < K; k++)
                    if (bandOf(k) >= 0) {
                        double re, im;
                        residual(f, k, re, im);
                        all[binOf[f]] += pyy[f * K + k], off[binOf[f]] += re * re + im * im;
                    }
            total = std::accumulate(all, all + levelBins, total);
            for (int i = 0; i < levelBins; i++)
                a.left[i] = leftSmooth ? off[i] : off[i] / (all[i] + floorBand * total), a.leftAll[i] = all[i];
            leftGrad.assign(t ? static_cast<size_t>(F * K) * 2 : 0, 0.0);
            if (t) {  // a share difference of .05 weighs as 1 dB in the band parts
                double c[levelBins], cSum = 0;
                const double tAll = std::accumulate(t->leftAll, t->leftAll + levelBins, 1e-30);
                for (int i = 0; leftSmooth && i < levelBins; i++) {
                    const double sig = t->leftAll[i] + 1e-3 * tAll, um = a.left[i] / sig + 1e-4, r = .5 * std::log(um / (t->left[i] / sig + 1e-4));
                    leftLoss += 60 * scale[2] * t->on * r * r;
                    c[i] = 2 * 60 * scale[2] * t->on * r * .5 / um / sig;
                }
                for (int i = 0; !leftSmooth && i < levelBins; i++) {
                    const double e = 20 * (a.left[i] - t->left[i]);
                    leftLoss += scale[2] * t->on * e * e;
                    c[i] = 2 * scale[2] * t->on * e * 20 / (all[i] + floorBand * total);
                    cSum += c[i] * a.left[i];
                }
                for (int k = 0; k < K; k++) {
                    if (bandOf(k) < 0)
                        continue;
                    double qr = 0, qi = 0;  // Q = sum c conj(E) X
                    for (int f = 0; f < F; f++)
                        if (binOf[f] >= 0) {
                            double re, im;
                            residual(f, k, re, im);
                            const size_t u = static_cast<size_t>(f * K + k);
                            qr += c[binOf[f]] * (re * X[2 * u] + im * X[2 * u + 1]), qi += c[binOf[f]] * (re * X[2 * u + 1] - im * X[2 * u]);
                        }
                    const double sxx = syy[static_cast<size_t>(k) * 4 + 1] + 1e-20;
                    for (int f = 0; f < F; f++) {
                        const size_t u = static_cast<size_t>(f * K + k);
                        const double byPower = binOf[f] >= 0 && !leftSmooth ? -c[binOf[f]] * a.left[binOf[f]] - floorBand * cSum : 0;
                        double re = 0, im = 0;
                        if (binOf[f] >= 0)
                            residual(f, k, re, im), re *= c[binOf[f]], im *= c[binOf[f]];
                        leftGrad[2 * u] = re - (qr * X[2 * u] + qi * X[2 * u + 1]) / sxx + byPower * Y[2 * u];
                        leftGrad[2 * u + 1] = im - (qr * X[2 * u + 1] - qi * X[2 * u]) / sxx + byPower * Y[2 * u + 1];
                    }
                }
            }
        }
        double m2[kurtFrames], m3[kurtFrames], m4[kurtFrames];
        for (int j = 0; j < kurtFrames; j++) {
            m2[j] = m3[j] = m4[j] = 0;
            for (int i = 0; i < 1024; i++) {
                const double v = y[j * 512 + i] * y[j * 512 + i];
                m2[j] += v / 1024;
                m3[j] += v * y[j * 512 + i] / 1024;
                m4[j] += v * v / 1024;
            }
            a.kurt[j] = 10 * std::log10(m4[j] / (m2[j] * m2[j] + 1e-20) + 1e-6);
            a.skew[j] = m3[j] / std::pow(m2[j] + 1e-10, 1.5);
        }
        double combAll[amountBands] = {}, combTotal = 1e-20;
        if (combAmount) {
            const int CK = comb.bins;
            combPower.resize(static_cast<size_t>(comb.frames * CK));
            comb.power(y, combPower.data(), t != nullptr);
            double off[amountBands] = {};
            for (int f = 0; f < combFrames; f++)
                for (int k = 0; k < combBins; k++)
                    if (const int b = combBand(k); b >= 0)
                        combAll[b] += combPower[static_cast<size_t>(f * CK + k)], off[b] += (1 - X[amountSpectraOnly + static_cast<size_t>(f * combBins + k)]) * combPower[static_cast<size_t>(f * CK + k)];
            combTotal = std::accumulate(combAll, combAll + amountBands, combTotal);
            for (int b = 0; b < amountBands; b++)
                a.between[b] = combSmooth ? off[b] : off[b] / (combAll[b] + floorBand * combTotal), a.betweenAll[b] = combAll[b];
        }
        if (smoothAmount)
            return smooth(X, y, a, t, scale, gy, syy, bandOf, leftLoss);
        if (!t)
            return 0;
        double loss = leftLoss, gFrame[amountFrames], gBand[amountBands], gShare[amountBands];
        for (int f = 0; f < F; f++) {
            const double e = a.gain[f] - t->gain[f];
            loss += scale[0] * t->w[f] * e * e;
            gFrame[f] = 2 * scale[0] * t->w[f] * e * k10 / (py[f] + 1e-12);
        }
        if (shareAmount) {
            // k10 (s - t) / sqrt((s + floor)(t + floor)): the dB difference near the target, bounded slope away from it
            const auto relativeError = [&](double s, double t, double floor, double& slope) {
                const double root = std::sqrt((s + floor) * (t + floor));
                slope = k10 * (s + t + 2 * floor) / (2 * (s + floor) * root);
                return k10 * (s - t) / root;
            };
            double byLevel[amountBands], byShare[amountBands], levelSum = 0, shareSum = 0;
            for (int b = 0; b < amountBands; b++) {
                double sl, ss;
                const double el = relativeError(a.level[b], t->level[b], floorLevel, sl), es = relativeError(a.share[b], t->share[b], floorShare, ss);
                loss += scale[2] * t->on * (el * el + es * es);
                byLevel[b] = 2 * scale[2] * t->on * el * sl;
                byShare[b] = 2 * scale[2] * t->on * es * ss / (sum[b] + floorBand * power);
                levelSum += byLevel[b] * a.level[b];
                shareSum += byShare[b] * a.share[b];
            }
            for (int b = 0; b < amountBands; b++) {  // by the nonlinear sum, and by the band sum through all shares
                gShare[b] = byShare[b];
                gBand[b] = (byLevel[b] - levelSum) / power - byShare[b] * a.share[b] - floorBand * shareSum;
            }
        } else
            for (int b = 0; b < amountBands; b++) {
                const double el = a.level[b] - t->level[b], es = a.share[b] - t->share[b], d = sum[b] + 1e-12;
                loss += scale[2] * t->on * (el * el + es * es);
                gBand[b] = 2 * scale[2] * t->on * el * k10 / d;
                gShare[b] = 2 * scale[2] * t->on * es * k10 / (nonlinear[b] / d + 1e-4) / d;  // by the nonlinear sum; minus share/d by the band sum
                gBand[b] -= gShare[b] * nonlinear[b] / d;
            }
        for (int k = 0; k < K; k++) {  // per bin: the gradient by syy (v[0]) and by |cross|^2 (v[2])
            double* v = syy.data() + k * 4;
            const int b = bandOf(k);
            const double c2 = v[2] * v[2] + v[3] * v[3], q = v[0] * v[1] + 1e-20, power = v[0];
            v[0] = b < 0 ? 0 : gBand[b] + gShare[b] * (1 - c2 * 1e-20 / (q * q));
            v[1] = b < 0 ? 0 : -gShare[b] * power / q;
        }
        for (int j = 0; j < kurtFrames; j++) {
            const double e = a.kurt[j] - t->kurt[j], g = 2 * scale[1] * t->w[j + 1] * e, d2 = m2[j] * m2[j] + 1e-20, r = k10 / (m4[j] / d2 + 1e-6);
            loss += scale[1] * t->w[j + 1] * e * e;
            const double g4 = g * r / d2, g2 = -g * r * m4[j] * 2 * m2[j] / (d2 * d2);
            for (int i = 0; i < 1024; i++) {
                const double v = y[j * 512 + i];
                gy[j * 512 + i] += (g4 * 4 * v * v * v + g2 * 2 * v) / 1024;
            }
            if (!lopsided)
                continue;
            const double es = a.skew[j] - t->skew[j], d = m2[j] + 1e-10, gs = 2 * scale[1] * t->w[j + 1] * es * 3 / (1024 * std::pow(d, 1.5));
            loss += scale[1] * t->w[j + 1] * es * es;
            for (int i = 0; i < 1024; i++) {
                const double v = y[j * 512 + i];
                gy[j * 512 + i] += gs * (v * v - m3[j] * v / d);
            }
        }
        if (combAmount) {  // a share difference of .05 weighs as 1 dB in the band parts; by power: through the share and both sums
            double byShare[amountBands], shareSum = 0;
            const double tAll = std::accumulate(t->betweenAll, t->betweenAll + amountBands, 1e-30);
            for (int b = 0; combSmooth && b < amountBands; b++) {
                const double sig = t->betweenAll[b] + 1e-3 * tAll, um = a.between[b] / sig + 1e-4, r = .5 * std::log(um / (t->between[b] / sig + 1e-4));
                loss += 60 * scale[2] * t->on * r * r;
                byShare[b] = 2 * 60 * scale[2] * t->on * r * .5 / um / sig;
            }
            for (int b = 0; !combSmooth && b < amountBands; b++) {
                const double e = 20 * (a.between[b] - t->between[b]);
                loss += scale[2] * t->on * e * e;
                byShare[b] = 2 * scale[2] * t->on * e * 20 / (combAll[b] + floorBand * combTotal);
                shareSum += byShare[b] * a.between[b];
            }
            const int CK = comb.bins;
            for (int f = 0; f < combFrames; f++)
                for (int k = 0; k < CK; k++) {
                    const int b = k < combBins ? combBand(k) : -1;
                    combPower[static_cast<size_t>(f * CK + k)] = b < 0 ? 0 : byShare[b] * (1 - X[amountSpectraOnly + static_cast<size_t>(f * combBins + k)] - (combSmooth ? 0 : a.between[b])) - (combSmooth ? 0 : floorBand * shareSum);
                }
            comb.adjoint(combPower.data(), gy);
        }
        // d|Y|^2 = 2 Y, d|sum conj(X) Y|^2 = 2 C X: half of each
        spectra.adjointSpectra(gy, [&](int f, int k, int part) {
            const size_t u = static_cast<size_t>(f * K + k);
            const double* v = syy.data() + k * 4;
            const double cx = v[2] * X[2 * u] - v[3] * X[2 * u + 1], cy = v[2] * X[2 * u + 1] + v[3] * X[2 * u];
            return (gFrame[f] + v[0]) * Y[2 * u + static_cast<size_t>(part)] + v[1] * (part ? cy : cx) + (leftByLevel ? leftGrad[2 * u + static_cast<size_t>(part)] : 0.0);
        });
        return loss;
    }
    // smoothAmount: a holds the features themselves: frame power without DC (gain), band power (level), band distortion power
    // sum (Syy - |Sxy|^2 / Sxx) (share), fourth and second moment per frame (kurt, m2). Against the target t each is divided by a
    // constant of t and the input and compared as log(u + d) / 2 (fourth moment: log(u + d^2) / 4); the weight 60 makes 1 dB cost
    // what it did as 0.01 per dB^2
    template <class BandOf>
    double smooth(const float* X, const double* y, Amount& a, const Amount* t, const double* scale, double* gy, std::vector<double>& syy, BandOf bandOf, double leftLoss) {
        const int F = spectra.frames, K = spectra.bins;
        const double* pyy = amountPower.data();
        const auto& Y = spectra.kept;
        constexpr double dLevel = 1e-3, dShare = 1e-4, weight = 60;
        for (int f = 0; f < F; f++)
            a.gain[f] = std::accumulate(pyy + f * K + 1, pyy + (f + 1) * K, 0.0);
        std::fill(a.level, a.level + amountBands, 0.0), std::fill(a.share, a.share + amountBands, 0.0);
        for (int k = 0; k < K; k++)
            if (const int b = bandOf(k); b >= 0) {
                const double* v = syy.data() + k * 4;
                a.level[b] += v[0], a.share[b] += v[0] - (v[2] * v[2] + v[3] * v[3]) / (v[1] + 1e-20);
            }
        for (int j = 0; j < kurtFrames; j++) {
            a.m2[j] = a.kurt[j] = 0;
            for (int i = 0; i < 1024; i++) {
                const double v = y[j * 512 + i] * y[j * 512 + i];
                a.m2[j] += v / 1024, a.kurt[j] += v * v / 1024;
            }
        }
        if (!t)
            return 0;
        // log of the amplitude over a floor d of the target's scale: slope at most 1 / 2d, and a 60 dB miss costs what it did in dB
        // (sqrt(u + d) grew with the amplitude: the start grid's loss was 4e6, =20 on e991184f)
        const auto phi = [](double u, double d, double& slope) { slope = .5 / (u + d); return .5 * std::log(u + d); };
        // a frame's scale is the target's own power there: a chunk-wide gain times the input's put the quiet frames of a compressing
        // target at u ~ 100 and weighed them 90 times a loud one (=20 on 8c87330f)
        double loss = leftLoss, pt = 0, ws = 0, m2w = 0, kw = 0, gFrame[amountFrames], gBand[amountBands], gShare[amountBands];
        for (int f = 0; f < F; f++)
            pt += t->w[f] * t->gain[f], ws += t->w[f];
        const double pBar = pt / std::max(ws, 1.0);
        for (int f = 0; f < F; f++) {
            const double sig = t->gain[f] + dLevel * pBar + 1e-30;
            double sm, st;
            const double r = phi(a.gain[f] / sig, dLevel, sm) - phi(t->gain[f] / sig, dLevel, st);
            loss += weight * scale[0] * t->w[f] * r * r;
            gFrame[f] = 2 * weight * scale[0] * t->w[f] * r * sm / sig;
        }
        const double sAll = std::accumulate(t->level, t->level + amountBands, 1e-30);
        for (int b = 0; b < amountBands; b++) {
            const double sig = t->level[b] + dLevel * sAll;
            double sl, sd, st;
            const double rl = phi(a.level[b] / sAll, dLevel, sl) - phi(t->level[b] / sAll, dLevel, st), rd = phi(std::max(a.share[b], 0.0) / sig, dShare, sd) - phi(std::max(t->share[b], 0.0) / sig, dShare, st);
            loss += weight * scale[2] * t->on * (rl * rl + rd * rd);
            gBand[b] = 2 * weight * scale[2] * t->on * rl * sl / sAll;
            gShare[b] = 2 * weight * scale[2] * t->on * rd * sd / sig;
        }
        for (int k = 0; k < K; k++) {  // per bin: by syy (v[0]) and by |cross|^2 (v[1])
            double* v = syy.data() + k * 4;
            const int b = bandOf(k);
            const double sxx = v[1] + 1e-20;
            v[0] = b < 0 ? 0 : gBand[b] + gShare[b];
            v[1] = b < 0 ? 0 : -gShare[b] / sxx;
        }
        for (int j = 0; j < kurtFrames; j++)
            m2w += t->w[j + 1] * t->m2[j], kw += t->w[j + 1];
        const double m2Bar = m2w / std::max(kw, 1.0);
        for (int j = 0; j < kurtFrames; j++) {
            const double sig2 = std::pow(t->m2[j] + dLevel * m2Bar + 1e-30, 2), d2 = dLevel * dLevel;
            const double um = a.kurt[j] / sig2, ut = t->kurt[j] / sig2, r = .25 * std::log((um + d2) / (ut + d2));
            loss += weight * scale[1] * t->w[j + 1] * r * r;
            const double g4 = 2 * weight * scale[1] * t->w[j + 1] * r * .25 / (um + d2) / sig2;
            for (int i = 0; i < 1024; i++) {
                const double v = y[j * 512 + i];
                gy[j * 512 + i] += g4 * 4 * v * v * v / 1024;
            }
        }
        if (combAmount) {  // =24: C's between-teeth power per band over the target's band, as in =22
            const double tAll = std::accumulate(t->betweenAll, t->betweenAll + amountBands, 1e-30);
            double byBand[amountBands];
            for (int b = 0; b < amountBands; b++) {
                const double sig = t->betweenAll[b] + 1e-3 * tAll, um = a.between[b] / sig + 1e-4, r = .5 * std::log(um / (t->between[b] / sig + 1e-4));
                loss += weight * scale[2] * t->on * r * r;
                byBand[b] = 2 * weight * scale[2] * t->on * r * .5 / um / sig;
            }
            for (int f = 0; f < combFrames; f++)
                for (int k = 0; k < comb.bins; k++) {
                    const int b = k < combBins ? combBand(k) : -1;
                    combPower[static_cast<size_t>(f * comb.bins + k)] = b < 0 ? 0 : byBand[b] * (1 - X[amountSpectraOnly + static_cast<size_t>(f * combBins + k)]);
                }
            comb.adjoint(combPower.data(), gy);
        }
        spectra.adjointSpectra(gy, [&](int f, int k, int part) {
            const size_t u = static_cast<size_t>(f * K + k);
            const double* v = syy.data() + k * 4;
            const double cx = v[2] * X[2 * u] - v[3] * X[2 * u + 1], cy = v[2] * X[2 * u + 1] + v[3] * X[2 * u];
            return ((k > 0 ? gFrame[f] : 0) + v[0]) * Y[2 * u + static_cast<size_t>(part)] + v[1] * (part ? cy : cx) + (leftByLevel ? leftGrad[2 * u + static_cast<size_t>(part)] : 0.0);
        });
        return loss;
    }
    // fastfit.band_db before the floor: power per [frame][band] of one chunk, and the most any frame holds over all bins
    double bandPowers(const double* audio, double* into, bool keep) {
        bands.power(audio, bandPower.data(), keep);
        double loudest = 0;
        for (int f = 0; f < bands.frames; f++) {
            double total = 0;
            std::fill(into + f * bandCount, into + (f + 1) * bandCount, 0.0);
            for (int k = 0; k < bands.bins; k++) {
                const double v = bandPower[static_cast<size_t>(f * bands.bins + k)];
                total += v;
                if (const int b = band(k, bands.n); b >= 0)
                    into[f * bandCount + b] += v;
            }
            loudest = std::max(loudest, total);
        }
        return loudest;
    }
};

// ---------------------------------------------------------------- targets: what prepare_target folds into weights
struct Target {
    std::vector<float> gate;  // per scored sample
    std::vector<double> power, mean, gatedPower;  // per chunk
    std::vector<double> levelDb, spec[2], specFloor[2];  // per chunk the level [level frame], the log band power [frame][band] of each Work::spec and its floor
    double levelFloor;  // 60 dB under the piece's loudest level frame, never under -100 dBFS
    std::vector<double> bands, floor;  // per chunk [frames][bands] in dB, and the floor under it
    std::vector<Amount> amount;  // per chunk
    std::vector<float> amountX;  // per chunk the input's spectra for Work::amount
    std::vector<double> amountLx;  // and its level per frame
};
struct Row {
    double a, b, c, d, z, weight, den;  // wave weight a + b gate, edge weight c + d gate gate', z, row weight, dc denominator
};
struct Batch {
    std::vector<int> pieces;
    int samples = 0, leadIn = 0, chunks = 0;
    std::vector<Target> targets;
    std::vector<Row> rows;
    double amountScale[3] = {};  // fastfit.clip_amount_loss: the weight over the batch's frames, kurtosis frames, bands
};

const float* scored(const Pool& pool, const Batch& b, size_t slot) {
    return pool.target.data() + static_cast<size_t>(b.pieces[slot]) * static_cast<size_t>(pool.length) + static_cast<size_t>(pool.length - b.samples + b.leadIn);
}

// thread-nanoseconds per phase of the evaluations (input copy, forward, loss, backward, lane chain, reduction, the clip amount
// inside loss): direct-fit timing experiment
std::atomic<long long> phaseNs[7];
long long nowNs() { return std::chrono::steady_clock::now().time_since_epoch().count(); }
void addPhase(int i, long long& since) { const long long t = nowNs(); phaseNs[i] += t - since; since = t; }

// ---------------------------------------------------------------- one pack of four pieces
struct Acc {
    std::vector<double> g;
    double gp[maxLayers][clipValues] = {}, gog[maxLayers] = {}, gbr[maxLayers] = {};
    void reset(size_t size) {
        g.assign(size, 0);
        std::memset(gp, 0, sizeof gp);
        std::fill(std::begin(gog), std::end(gog), 0);
        std::fill(std::begin(gbr), std::end(gbr), 0);
    }
    void add(const Acc& o) {
        for (size_t i = 0; i < g.size(); i++)
            g[i] += o.g[i];
        for (int l = 0; l < maxLayers; l++) {
            gog[l] += o.gog[l];
            gbr[l] += o.gbr[l];
            for (int i = 0; i < clipValues; i++)
                gp[l][i] += o.gp[l][i];
        }
    }
};

struct Pack {
    const Shared& s;
    Work& w;
    Lane* ln;
    const int N, from;  // backward runs over [from, N)

    LITEFIT_HOT V scale(int l) const { return gather([&](int i) { return ln[i].lev[l] * s.og[l]; }); }
    LITEFIT_HOT lite::Coefficients<V> coefficients(int l, int sec) const {
        lite::Coefficients<V> c;
        for (int k = 0; k < 5; k++)
            c[static_cast<size_t>(k)] = gather([&](int i) { return ln[i].coef[l][sec][k]; });
        return c;
    }
    LITEFIT_HOT void biquadForward(int l, std::vector<float>& out) {
        for (int sec = 0; sec < sections; sec++) {
            V z1, z2;
            lite::section(coefficients(l, sec), z1, z2, steps(w.s[l][sec]), steps(w.s[l][sec + 1]), N);
        }
        const V sc = scale(l);
        for (int t = 0; t < N; t++)
            store(at(out, t), load(at(w.s[l][sections], t)) * sc);
    }
    LITEFIT_HOT void newestFirst(V* taps) const {
        for (int j = 0; j < kernelSize; j++)
            taps[j] = gather([&](int i) { return ln[i].taps[kernelSize - 1 - j]; });
    }
    // kfir and fir: the causal 32-tap convolution times the branch and output gains
    LITEFIT_HOT void convForward(int l, std::vector<float>& out) {
        V tp[kernelSize];
        newestFirst(tp);
        lite::fir(tp, kernelSize, V{} + s.og[l] * s.bg[l], steps(w.s[l][0]), steps(out), N);
    }
    LITEFIT_HOT V drive(int l) const { return gather([&](int i) { return s.p[l][0] * std::exp(ln[i].kc[l][0]); }); }
    LITEFIT_HOT V bias(int l) const { return gather([&](int i) { return s.p[l][10] + ln[i].kc[l][1]; }); }
    LITEFIT_HOT V level(int l) const { return gather([&](int i) { return s.p[l][9] * std::exp(ln[i].kc[l][2]); }); }
    lite::Knots<double> table(int l) const { return lite::clipTable(s.m->theta.data() + s.m->layer[static_cast<size_t>(l)].table, s.m->tableN + 1, tableRange, s.cubic[l]); }
    LITEFIT_HOT void tableForward(int l, std::vector<float>& out) {
        if (l != s.m->sagLayer && adaa) {
            V u = V{} + std::numeric_limits<double>::quiet_NaN(), f;
            return lite::clipAntialiased(table(l), s.below[l], drive(l), bias(l), level(l), steps(w.s[l][0]), steps(out), N, u, f);
        }
        if (l != s.m->sagLayer)
            return lite::clip(table(l), drive(l), bias(l), level(l), steps(w.s[l][0]), steps(out), N);
        const lite::Sag sag(sampleRate);
        V detector;
        lite::clip(table(l), drive(l), bias(l), level(l), steps(w.s[l][0]), steps(out), N, &sag, V{} + s.p[l][7], &detector, steps(w.envelope));
    }
    LITEFIT_HOT void tableBackward(int l) {
        V gDrive, gBias, gLevel, gDepth;
        const bool sag = l == s.m->sagLayer;
        // every lane shares the knots, so the pack's knot gradient all goes into lane 0's
        if (adaa && !sag)
            lite::clipAntialiasedBackward(table(l), s.below[l], drive(l), bias(l), level(l), steps(w.s[l][0]), steps(w.g), from, N, ln[0].gp[l] + 11,
                                          gDrive, gBias, gLevel);
        else
            lite::clipBackward(table(l), drive(l), bias(l), level(l), steps(w.s[l][0]), steps(w.g), from, N, ln[0].gp[l] + 11, gDrive, gBias, gLevel,
                               V{} + s.p[l][7], sag ? steps(w.envelope) : nullptr, sag ? &gDepth : nullptr);
        for (int i = 0; i < lanes; i++) {
            Lane& a = ln[i];
            const double e0 = std::exp(a.kc[l][0]), e2 = std::exp(a.kc[l][2]);
            a.gkc[l][0] += gDrive.a[i] * s.p[l][0] * e0; a.gkc[l][1] += gBias.a[i]; a.gkc[l][2] += gLevel.a[i] * s.p[l][9] * e2;
            a.gp[l][0] += gDrive.a[i] * e0; a.gp[l][9] += gLevel.a[i] * e2; a.gp[l][10] += gBias.a[i]; a.gp[l][7] += gDepth.a[i];
        }
    }
    LITEFIT_HOT void biquadBackward(int l, bool needInputGradient) {
        {
            const V sc = scale(l);
            V acc;
            for (int t = from; t < N; t++) {
                const V gv = load(at(w.g, t));
                acc += gv * load(at(w.s[l][sections], t));
                store(at(w.g, t), gv * sc);
            }
            for (int i = 0; i < lanes; i++) {
                ln[i].glev[l] += acc.a[i] * s.og[l];
                ln[i].gog[l] += acc.a[i] * ln[i].lev[l];
            }
        }
        for (int sec = sections - 1; sec >= 0; sec--) {
            lite::Coefficients<V> gc{};
            lite::sectionBackward(coefficients(l, sec), steps(w.s[l][sec]), steps(w.s[l][sec + 1]), steps(w.g), from, N, needInputGradient || sec > 0, gc);
            for (int i = 0; i < lanes; i++)
                for (int k = 0; k < 5; k++)
                    ln[i].gcoef[l][sec][k] += gc[static_cast<size_t>(k)].a[i];
        }
    }
    LITEFIT_HOT void convBackward(int l) {
        V tp[kernelSize], gt[kernelSize], ga;
        newestFirst(tp);
        lite::firBackward(tp, kernelSize, V{} + s.og[l] * s.bg[l], steps(w.s[l][0]), steps(w.g), from, N, gt, ga);
        for (int i = 0; i < lanes; i++) {
            ln[i].gog[l] += ga.a[i] * s.bg[l];
            ln[i].gbr[l] += ga.a[i] * s.og[l];
            for (int j = 0; j < kernelSize; j++)
                ln[i].gtaps[kernelSize - 1 - j] += gt[j].a[i];
        }
    }
    // the objective on the scored part, its gradient into w.g (zero over the lead-in); the pack's share of the loss
    LITEFIT_HOT double loss(const Batch& b, const Row* rows, const Target* tg, int R) {
        const int nch = b.chunks, lead = N - nch * chunk;
        std::fill_n(at(w.g, 0), static_cast<size_t>(lead) * lanes, 0.0f);
        double total = 0;
        const int bandFrames = w.bands.frames;
        for (int c = 0; c < nch; c++) {
            const int o = lead + c * chunk, oy = c * chunk;
            const auto row = [&](int i) -> const Row& { return rows[i * nch + c]; };
            const V A = gather([&](int i) { return row(i).a; }), B = gather([&](int i) { return row(i).b; });
            const V C = gather([&](int i) { return row(i).c; }), D = gather([&](int i) { return row(i).d; });
            V wave, edge, m1, m2[levelFrames];
            for (int t = 0; t < chunk; t++) {
                const V pv = load(at(w.out, o + t)), yv = load(at(w.y, oy + t)), gv = load(at(w.gate, oy + t));
                const V e = pv - yv;
                wave += (A + B * gv) * e * e;
                m1 += pv;
                m2[t / levelFrame] += pv * pv;
                if (t) {
                    const V dd = (pv - load(at(w.out, o + t - 1))) - (yv - load(at(w.y, oy + t - 1)));
                    edge += (C + D * load(at(w.gate, oy + t - 1)) * gv) * dd * dd;
                }
            }
            V cw, dl[levelFrames], dcc, rw2;
            for (int i = 0; i < lanes; i++) {
                const Row& r = row(i);
                const Target& T = tg[i];
                const double wv = wave.a[i], z = r.z;
                total += on(termWave) * ((s.r.waveLog ? r.weight * z * std::log1p(wv / z) : r.weight * wv) + r.weight * edge.a[i]);
                cw.a[i] = on(termWave) * (s.r.waveLog ? r.weight * z / (z + wv) : r.weight);
                for (int f = 0; f < levelFrames; f++) {
                    const double ml = m2[f].a[i] / levelFrame + T.levelFloor, lv = 10 * std::log10(ml) - T.levelDb[static_cast<size_t>(c * levelFrames + f)];
                    total += on(termLevel) * wLevel * r.weight * lv * lv / R / levelFrames;
                    dl[f].a[i] = on(termLevel) * wLevel / R / levelFrames * r.weight * 2 * lv * 10 / (ln10 * ml) * 2.0 / levelFrame;
                }
                const double dv = m1.a[i] / chunk - T.mean[static_cast<size_t>(c)];
                total += on(termDc) * wDc * dv * dv / r.den / R;
                dcc.a[i] = on(termDc) * wDc / R * 2 * dv / r.den / chunk;
                rw2.a[i] = on(termWave) * 2 * r.weight;
            }
            for (int t = 0; t < chunk; t++) {
                const V pv = load(at(w.out, o + t)), yv = load(at(w.y, oy + t)), gv = load(at(w.gate, oy + t));
                V gr = cw * 2.0 * (A + B * gv) * (pv - yv) + dl[t / levelFrame] * pv + dcc;
                if (t) {
                    const V dd = (pv - load(at(w.out, o + t - 1))) - (yv - load(at(w.y, oy + t - 1)));
                    gr += rw2 * (C + D * load(at(w.gate, oy + t - 1)) * gv) * dd;
                }
                if (t + 1 < chunk) {
                    const V dd = (load(at(w.out, o + t + 1)) - pv) - (load(at(w.y, oy + t + 1)) - yv);
                    gr -= rw2 * (C + D * gv * load(at(w.gate, oy + t + 1))) * dd;
                }
                store(at(w.g, o + t), gr);
            }
            const double bandValues = static_cast<double>(R) * bandFrames * bandCount;
            for (int lane = 0; lane < lanes; lane++) {
                for (int t = 0; t < chunk; t++)
                    w.frame[static_cast<size_t>(t)] = at(w.out, o + t)[lane];
                std::fill(w.gframe.begin(), w.gframe.end(), 0.0);
                for (int z = 0; z < 2 && on(termMel); z++) {
                    // Huber at melKnee, L1's value beyond it: the IRLS weight 1 / max(|e|, .1) of the LM solver (cpp-lm/README.md)
                    Stft& st = w.spec[z];
                    const MelBank& mb = w.bank[z];
                    const int n = st.frames * MelBank::bands;
                    const double count = 2.0 * R * n, *floor = tg[lane].specFloor[z].data() + static_cast<size_t>(c * n), *tp = tg[lane].spec[z].data() + static_cast<size_t>(c * n);
                    st.power(w.frame.data(), w.specPower.data(), true);
                    mb.apply(w.specPower.data(), st.frames, w.specBands.data());
                    std::fill(w.specGradient.begin(), w.specGradient.end(), 0.0);
                    for (int i = 0; i < n; i++) {
                        const double pw = w.specBands[static_cast<size_t>(i)] + floor[i], delta = std::log(pw) - tp[i], ad = std::fabs(delta);
                        total += wMel * (ad < melKnee ? delta * delta / (2 * melKnee) : ad - melKnee / 2) / count;
                        const double gm = std::clamp(delta / melKnee, -1.0, 1.0) * wMel / count / pw;
                        const int f = i / MelBank::bands, b2 = i % MelBank::bands;
                        for (int k = mb.k0[static_cast<size_t>(b2)]; k < mb.k1[static_cast<size_t>(b2)]; k++)
                            w.specGradient[static_cast<size_t>(f * st.bins + k)] += mb.w[static_cast<size_t>(b2 * st.bins + k)] * gm;
                    }
                    st.adjoint(w.specGradient.data(), w.gframe.data());
                }
                if (s.r.amount > 0 && on(termAmount)) {
                    Amount a;
                    const long long since = nowNs();
                    total += w.amount(tg[lane].amountX.data() + Work::amountSpectra * static_cast<size_t>(c), tg[lane].amountLx.data() + amountFrames * c, w.frame.data(), a, &tg[lane].amount[static_cast<size_t>(c)], b.amountScale, w.gframe.data());
                    phaseNs[6] += nowNs() - since;
                }
                if (s.r.bands > 0 && on(termBands)) {  // fastfit.band_db against the target's, under the target's floor
                    double powers[64 * bandCount], gB[64 * bandCount];
                    w.bandPowers(w.frame.data(), powers, true);
                    const double floor = tg[lane].floor[static_cast<size_t>(c)], *td = tg[lane].bands.data() + static_cast<size_t>(c) * bandFrames * bandCount;
                    for (int i = 0; i < bandFrames * bandCount; i++) {
                        const double delta = 10 * std::log10(powers[i] + floor) - td[i];
                        total += s.r.bands * delta * delta / bandValues;
                        gB[i] = s.r.bands * 2 * delta / bandValues * 10 / (ln10 * (powers[i] + floor));
                    }
                    for (int f = 0; f < bandFrames; f++)
                        for (int k = 0; k < w.bands.bins; k++) {
                            const int bb = band(k, w.bands.n);
                            w.bandPower[static_cast<size_t>(f * w.bands.bins + k)] = bb < 0 ? 0 : gB[f * bandCount + bb];
                        }
                    w.bands.adjoint(w.bandPower.data(), w.gframe.data());
                }
                for (int t = 0; t < chunk; t++)
                    at(w.g, o + t)[lane] += static_cast<float>(w.gframe[static_cast<size_t>(t)]);
            }
        }
        return total;
    }

    // the model over the pack's pieces; with a batch also the loss and every gradient
    LITEFIT_HOT double run(const Pool& pool, const int* pieces, const Batch* b, int slot0, int R) {
        const size_t L = static_cast<size_t>(pool.length);
        long long since = nowNs();
        for (int i = 0; i < lanes; i++) {
            deriveLane(ln[i], s, pool.positions.data() + static_cast<size_t>(pieces[i]) * static_cast<size_t>(s.nk));
            const float* src = pool.input.data() + static_cast<size_t>(pieces[i]) * L + (L - static_cast<size_t>(N));
            for (int t = 0; t < N; t++)
                at(w.x, t)[i] = src[t];
        }
        w.s[0][0] = w.x;
        addPhase(0, since);
        for (int l = 0; l < s.L; l++) {
            auto& out = l + 1 < s.L ? w.s[l + 1][0] : w.out;
            const int mode = s.m->pattern[static_cast<size_t>(l)];
            mode == biquad ? biquadForward(l, out) : mode == clip ? tableForward(l, out) : convForward(l, out);
        }
        const V outScale = gather([&](int i) { return ln[i].outScale; });
        for (int t = 0; t < N; t++)
            store(at(w.out, t), load(at(w.out, t)) * outScale);
        addPhase(1, since);
        if (!b)
            return 0;
        const Target* tg = b->targets.data() + slot0;
        for (int i = 0; i < lanes; i++) {
            const float* y = scored(pool, *b, static_cast<size_t>(slot0 + i));
            for (int t = 0; t < b->chunks * chunk; t++) {
                at(w.y, t)[i] = y[t];
                at(w.gate, t)[i] = tg[i].gate[static_cast<size_t>(t)];
            }
        }
        addPhase(0, since);
        const double total = loss(*b, b->rows.data() + static_cast<size_t>(slot0) * static_cast<size_t>(b->chunks), tg, R);
        addPhase(2, since);
        for (int t = 0; t < N; t++)
            store(at(w.g, t), load(at(w.g, t)) * outScale);
        for (int l = s.L - 1; l >= 0; l--) {
            const int mode = s.m->pattern[static_cast<size_t>(l)];
            if (mode == biquad)
                biquadBackward(l, l > 0);
            else if (mode == clip)
                tableBackward(l);
            else
                convBackward(l);
        }
        addPhase(3, since);
        return total;
    }
};

// ---------------------------------------------------------------- per-lane and shared chain rule into theta
void laneChain(const Shared& s, const Lane& a, Acc& acc) {
    const Model& m = *s.m;
    double gk[maxKnobs];
    std::copy_n(a.gk, s.nk, gk);
    for (int l = 0; l < s.L; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const int mode = m.pattern[static_cast<size_t>(l)];
        acc.gog[l] += a.gog[l];
        acc.gbr[l] += a.gbr[l];
        if (mode == biquad) {
            double* g = acc.g.data();
            const double *eq = m.theta.data() + at.eq, *lm = m.theta.data() + at.level;
            for (int sec = 0; sec < sections; sec++) {
                double d[5] = {};
                for (int i = 0; i < 5; i++)
                    for (int j = 0; j < 5; j++)
                        d[j] += a.gcoef[l][sec][i] * a.dcoef[l][sec][i][j];
                g[at.freq + sec] += d[0]; g[at.gain + sec] += d[1]; g[at.q + sec] += d[2];
                for (int j = 0; j < s.nk; j++) {
                    g[at.eq + (sec * 2 + 1) * s.nk + j] += d[3] * a.k[j];
                    g[at.eq + (sec * 2 + 0) * s.nk + j] += d[4] * a.k[j];
                    gk[j] += d[3] * eq[(sec * 2 + 1) * s.nk + j] + d[4] * eq[(sec * 2 + 0) * s.nk + j];
                }
            }
            const double gl = a.glev[l] * a.lev[l] * ln10;
            for (int j = 0; j < s.nk; j++) {
                g[at.level + j] += gl * a.k[j];
                gk[j] += gl * lm[j];
            }
            for (int i = 0, pair = s.nk; m.knobPairs && i < s.nk; i++)
                for (int j = i + 1; j < s.nk; j++, pair++) {
                    g[at.level + pair] += gl * a.k[i] * a.k[j];
                    gk[i] += gl * lm[pair] * a.k[j];
                    gk[j] += gl * lm[pair] * a.k[i];
                }
        } else if (mode == kfir) {
            for (int c = 0; c < 1 << s.nkf; c++)
                for (int j = 0; j < kernelSize; j++)
                    acc.g[static_cast<size_t>(at.taps + (m.tied ? 0 : c) * kernelSize + j)] += a.w[c] * a.gtaps[j];
        } else if (mode == fir) {
            for (int j = 0; j < kernelSize; j++)
                acc.g[static_cast<size_t>(at.taps + j)] += a.gtaps[j];
        } else {
            for (int i = 0; i < 12 + m.tableN; i++)
                acc.gp[l][i] += a.gp[l][i];
            for (int c = 0; at.kclip >= 0 && c < 3; c++)
                lite::curve(m.theta.data() + at.kclip + c * maxCurve, maxCurve).spread(a.clipKnot, a.gkc[l][c], acc.g.data() + at.kclip + c * maxCurve);
        }
    }
    for (int j = 0; j < s.nk; j++) {
        const auto knob = lite::curve(s.knot[j], m.curvePoints);
        double* c = acc.g.data() + m.curve + j * m.curvePoints;
        knob.spread(a.knot[j], gk[j], c);
        knob.spread(a.rest[j], -gk[j], c);
    }
}

// fastfit.SEED_EDGES: the edge of seed band b (fractional b: its centre)
constexpr int seedBands = 24;
double seedEdge(double b) { return 80 * std::pow(200.0, b / seedBands); }

// fastfit.transfer_db: |Sxy| / Sxx over the quietest 30 % of the non-silent frames, the mean |H|^2 per seed band in dB
void transferDb(Stft& st, const float* x, const float* y, double* out) {
    std::vector<double> a(x, x + st.length), power(static_cast<size_t>(st.frames * st.bins)), e(static_cast<size_t>(st.frames));
    st.power(a.data(), power.data(), true);
    const std::vector<double> X = st.kept;
    for (int f = 0; f < st.frames; f++)
        e[static_cast<size_t>(f)] = std::accumulate(power.begin() + f * st.bins, power.begin() + (f + 1) * st.bins, 0.0);
    a.assign(y, y + st.length);
    st.power(a.data(), power.data(), true);
    const double floor = *std::max_element(e.begin(), e.end()) * 1e-6;
    std::vector<double> loud;
    std::copy_if(e.begin(), e.end(), std::back_inserter(loud), [&](double v) { return v > floor; });
    std::sort(loud.begin(), loud.end());
    const double at = .3 * static_cast<double>(loud.size() - 1);
    const size_t lo = static_cast<size_t>(at);
    const double quiet = loud[lo] + (lo + 1 < loud.size() ? (loud[lo + 1] - loud[lo]) * (at - static_cast<double>(lo)) : 0);
    for (int b = 0; b < seedBands; b++) {
        double sum = 0;
        int count = 0;
        for (int k = 0; k < st.bins; k++) {
            if (sampleRate * k / st.n < seedEdge(b) || sampleRate * k / st.n >= seedEdge(b + 1))
                continue;
            std::complex<double> sxy = 0;
            double sxx = 0;
            for (int f = 0; f < st.frames; f++)
                if (e[static_cast<size_t>(f)] > floor && e[static_cast<size_t>(f)] <= quiet) {
                    const size_t u = static_cast<size_t>((f * st.bins + k) * 2);
                    sxy += std::complex<double>(X[u], -X[u + 1]) * std::complex<double>(st.kept[u], st.kept[u + 1]);
                    sxx += X[u] * X[u] + X[u + 1] * X[u + 1];
                }
            const double h = std::abs(sxy) / std::max(sxx, 1e-20);
            sum += h * h;
            count++;
        }
        out[b] = 10 * std::log10(sum / count);
    }
}

// shared values' chain rule and the prune masks (fastfit.prune at the recipe's eq layer)
void sharedChain(const Shared& s, Acc& acc) {
    const Model& m = *s.m;
    const bool pruned = m.eqLayer >= 0;
    double* g = acc.g.data();
    const int lastClip = static_cast<int>(std::ranges::find(std::views::reverse(m.pattern), static_cast<int>(clip)).base() - m.pattern.begin()) - 1;
    for (int l = 0; l < lastClip; l++)
        for (int j = 0, pair = s.nk; m.pattern[static_cast<size_t>(l)] == biquad && j < s.nk; j++) {
            const auto& at = m.layer[static_cast<size_t>(l)];
            for (int i = j + 1; m.knobPairs && i < s.nk; i++, pair++)
                if (postKnob(m.knobs[static_cast<size_t>(j)]) || postKnob(m.knobs[static_cast<size_t>(i)]))
                    g[at.level + pair] = 0;
            if (!postKnob(m.knobs[static_cast<size_t>(j)]))
                continue;
            g[at.level + j] = 0;
            for (int row = 0; row < sections * 2; row++)
                g[at.eq + row * s.nk + j] = 0;
        }
    for (int l = 0; l < s.L; l++)
        for (int j = 0, pair = s.nk; j < s.nk; j++) {
            const auto& at = m.layer[static_cast<size_t>(l)];
            const bool on = knobOn(m.knobs[static_cast<size_t>(j)], l);
            if (m.pattern[static_cast<size_t>(l)] == clip && at.kclip >= 0 && j == m.clipKnob && !on)
                std::fill(g + at.kclip, g + at.kclip + 3 * maxCurve, 0.0);
            if (m.pattern[static_cast<size_t>(l)] != biquad)
                continue;
            for (int i = j + 1; m.knobPairs && i < s.nk; i++, pair++)
                if (!on || !knobOn(m.knobs[static_cast<size_t>(i)], l))
                    g[at.level + pair] = 0;
            if (on)
                continue;
            g[at.level + j] = 0;
            for (int row = 0; row < sections * 2; row++)
                g[at.eq + row * s.nk + j] = 0;
        }
    for (int l = 0; l < s.L; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const int mode = m.pattern[static_cast<size_t>(l)];
        double gog = acc.gog[l];
        if (mode == clip) {
            const double *gp = acc.gp[l], *d = s.dp[l];
            g[at.in] += gp[0] * d[0];
            gog += gp[9];
            g[at.bias] += gp[10] * d[10];
            if (at.sag >= 0)
                g[at.sag] += gp[7];
            for (int j = 0; j <= m.tableN; j++)
                g[at.table + j] += gp[11 + j];
        }
        g[at.out] += gog * s.dog[l];
        if (at.branch >= 0)
            g[at.branch] += acc.gbr[l];
        if (mode == biquad && pruned && l != m.eqLayer)
            std::fill(g + at.eq, g + at.eq + sections * 2 * s.nk, 0.0);
        if (const int n = m.sectionCount[static_cast<size_t>(l)]; mode == biquad && n < sections) {
            for (const int p : {at.freq, at.gain, at.q})
                std::fill(g + p + n, g + p + sections, 0.0);
            std::fill(g + at.eq + n * 2 * s.nk, g + at.eq + sections * 2 * s.nk, 0.0);
        }
        for (int c = 0; at.taps >= 0 && c < (mode == kfir ? 1 << m.kfirKnobs.size() : 1); c++)
            std::fill(g + at.taps + c * kernelSize, g + at.taps + c * kernelSize + kernelSize - m.tapCount, 0.0);
    }
    for (int j = 0; monotoneKnobs && j < s.nk; j++) {  // knot i = first + the steps up to i: each step gets the knots from it on
        double* c = g + m.curve + j * m.curvePoints, after = 0;
        for (int i = m.curvePoints - 1; i >= 0; i--) {
            after += c[i];
            c[i] = i ? after * sigmoid(m.theta[static_cast<size_t>(m.curve + j * m.curvePoints + i)]) : after;
        }
    }
    for (int j = 0; fewKnots && j < s.nk; j++) {  // knots -> the five points' values -> their first value and softplus steps
        double* c = g + m.curve + j * m.curvePoints, points[5] = {};
        for (int i = 0; i < m.curvePoints; i++) {
            const D5 knot = fewPointsKnot(m, j, i);
            for (int q = 0; q < 5; q++)
                points[q] += c[i] * knot.d[q];
        }
        std::fill_n(c, m.curvePoints, 0.0);
        const double* raw = m.theta.data() + m.curve + j * m.curvePoints;
        double after = 0, from[5], step[5], dot = 0;
        for (int q = 4; q >= 0; q--)
            from[q] = after += points[q];  // a step lifts every point from it on
        for (int q = 1; q < 5; q++)
            dot += (step[q] = fewStep(raw, q)) * from[q];
        for (int q = 0; q < 5; q++)
            c[q] = !fewNormal ? (q ? from[q] * sigmoid(raw[q]) : from[q]) : q ? step[q] * (from[q] - dot) : 0;
    }
}

// fastfit.spectral_seed's loss: the small-signal response (fastfit.response_db: biquads and levels at the piece's knobs, every
// clip as its input gain) per piece and seed band against the piece's transferDb; the gradient reaches the filters, the knob
// mappings and curves, the levels and the last output gain
double seedLoss(const Model& m, const Recipe& r, const Pool& pool, const std::vector<int>& pieces, const std::vector<double>& target, std::vector<double>* gradient,
                int threads) {
    const Shared s = derive(m, r);
    const double n = static_cast<double>(target.size()), k10 = 10 / ln10;
    constexpr size_t block = 16;  // pieces per partial sum, added up in block order: the same bits on any thread count
    const size_t blocks = (pieces.size() + block - 1) / block;
    std::vector<Acc> accs(blocks);
    std::vector<double> losses(blocks);
    parallel(threads, blocks, nullptr, [&](size_t, size_t k) {
        Acc& acc = accs[k];
        acc.reset(m.theta.size());
        double& loss = losses[k];
        for (size_t i = k * block; i < std::min(pieces.size(), (k + 1) * block); i++) {
            Lane ln{};
            deriveLane(ln, s, pool.positions.data() + static_cast<size_t>(pieces[i]) * static_cast<size_t>(s.nk));
            for (int b = 0; b < seedBands; b++) {
                const double w = 2 * pi * seedEdge(b + .5) / sampleRate;
                const std::complex<double> z[3] = {1.0, std::polar(1.0, -w), std::polar(1.0, -2 * w)};
                const auto num = [&](int l, int sec) { const double* c = ln.coef[l][sec]; return c[0] + c[1] * z[1] + c[2] * z[2]; };
                const auto den = [&](int l, int sec) { const double* c = ln.coef[l][sec]; return 1.0 + c[3] * z[1] + c[4] * z[2]; };
                double db = 0;
                for (int l = 0; l < s.L; l++) {
                    const int mode = m.pattern[static_cast<size_t>(l)];
                    if (mode == biquad) {
                        for (int sec = 0; sec < sections; sec++)
                            db += k10 * std::log(std::norm(num(l, sec)) / std::norm(den(l, sec)));
                        db += 2 * k10 * std::log(ln.lev[l]);
                    }
                    db += 2 * k10 * std::log(s.og[l] * (mode == clip ? s.p[l][0] : 1));
                }
                const double e = db - target[i * seedBands + static_cast<size_t>(b)], g = 2 * e / n;
                loss += e * e / n;
                for (int l = 0; gradient && l < s.L; l++)
                    if (m.pattern[static_cast<size_t>(l)] == biquad) {
                        for (int sec = 0; sec < sections; sec++) {
                            const auto N = num(l, sec), D = den(l, sec);
                            for (int j = 0; j < 3; j++)
                                ln.gcoef[l][sec][j] += g * 2 * k10 * std::real(std::conj(N) * z[j]) / std::norm(N);
                            for (int j = 1; j < 3; j++)
                                ln.gcoef[l][sec][2 + j] -= g * 2 * k10 * std::real(std::conj(D) * z[j]) / std::norm(D);
                        }
                        ln.glev[l] += g * 2 * k10 / ln.lev[l];
                    }
                acc.gog[s.L - 1] += g * 2 * k10;
            }
            if (gradient)
                laneChain(s, ln, acc);
        }
        return true;
    });
    Acc acc;
    acc.reset(m.theta.size());
    double loss = 0;
    for (size_t k = 0; k < blocks; k++) {
        acc.add(accs[k]);
        loss += losses[k];
    }
    if (gradient) {
        acc.gog[s.L - 1] /= s.og[s.L - 1];
        sharedChain(s, acc);
        *gradient = std::move(acc.g);
    }
    return loss;
}

// ---------------------------------------------------------------- the evaluator: threads, buffers, batches
class Kernel {
public:
    Kernel(int threads, const std::atomic<bool>* cancel, Recipe r) : r_(r), cancel_(cancel) {
        for (int i = 0; i < std::max(1, threads); i++)
            work_.push_back(std::make_unique<Work>());
    }

    // lowVolumeRows: the recipe's Adam stage weighs pieces with knob 0 below 0.05 down
    // memo: targets of pieces already prepared at these samples and lead-in, reused and added to
    Batch batch(const Pool& pool, std::vector<int> pieces, int samples, int leadIn, bool lowVolumeRows, std::map<int, Target>* memo = nullptr) {
        Batch b;
        b.pieces = std::move(pieces);
        b.samples = samples;
        b.leadIn = leadIn;
        b.chunks = (samples - leadIn) / chunk;
        const int nch = b.chunks, P = static_cast<int>(b.pieces.size());
        b.targets.resize(b.pieces.size());
        parallel(P, [&](Work& w, size_t, int i) {
            Target& T = b.targets[static_cast<size_t>(i)];
            if (const auto hit = memo ? memo->find(b.pieces[static_cast<size_t>(i)]) : std::map<int, Target>::iterator{}; memo && hit != memo->end()) {
                T = hit->second;
                return;
            }
            const float* y = scored(pool, b, static_cast<size_t>(i));
            T.gate.resize(static_cast<size_t>(nch) * chunk);
            for (auto* v : {&T.power, &T.mean, &T.gatedPower})
                v->resize(static_cast<size_t>(nch));
            T.levelDb.resize(static_cast<size_t>(nch * levelFrames));
            for (int z = 0; z < 2; z++)
                T.spec[z].resize(static_cast<size_t>(nch * w.spec[z].frames * MelBank::bands));
            T.amount.resize(r_.amount > 0 ? static_cast<size_t>(nch) : 0);
            T.amountX.resize(T.amount.size() * Work::amountSpectra);
            T.amountLx.resize(T.amount.size() * amountFrames);
            if (r_.bands > 0) {
                T.bands.resize(static_cast<size_t>(nch * w.bands.frames * bandCount));
                T.floor.resize(static_cast<size_t>(nch));
            }
            for (int c = 0; c < nch; c++) {
                const float* yc = y + c * chunk;
                double s2 = 0, s1 = 0, gy2 = 0;
                for (int t = 0; t < chunk; t++) {
                    s2 += static_cast<double>(yc[t]) * yc[t];
                    s1 += yc[t];
                }
                const double pw = s2 / chunk, rms = std::sqrt(pw + 1e-8);
                for (int t = 0; t < chunk; t++) {
                    const double g = sigmoid((std::sqrt(static_cast<double>(yc[t]) * yc[t] + 1e-6) - satThr * rms) / std::max(satSoft * rms, 1e-3));
                    T.gate[static_cast<size_t>(c * chunk + t)] = static_cast<float>(g);
                    gy2 += g * yc[t] * yc[t];
                }
                const size_t u = static_cast<size_t>(c);
                T.power[u] = pw; T.mean[u] = s1 / chunk; T.gatedPower[u] = gy2;
                double* level = T.levelDb.data() + u * levelFrames;
                for (int f = 0; f < levelFrames; f++)
                    level[f] = std::inner_product(yc + f * levelFrame, yc + (f + 1) * levelFrame, yc + f * levelFrame, 0.0) / levelFrame;
                for (int t = 0; t < chunk; t++)
                    w.frame[static_cast<size_t>(t)] = yc[t];
                for (int z = 0; z < 2; z++) {
                    const int n = w.spec[z].frames * MelBank::bands;
                    double* spec = T.spec[z].data() + u * static_cast<size_t>(n);
                    w.spec[z].power(w.frame.data(), w.specPower.data(), false);
                    w.bank[z].apply(w.specPower.data(), w.spec[z].frames, spec);
                }
                if (r_.amount > 0) {
                    const float* x = pool.input.data() + (y - pool.target.data()) + c * chunk;
                    std::copy_n(x, chunk, w.input.begin());
                    float* X = T.amountX.data() + u * Work::amountSpectra;
                    double* lx = T.amountLx.data() + u * amountFrames;
                    w.inputSpectra(w.input.data(), X, lx);
                    w.amount(X, lx, w.frame.data(), T.amount[u], nullptr, nullptr, nullptr);
                }
                if (r_.bands > 0) {
                    double* bands = T.bands.data() + u * static_cast<size_t>(w.bands.frames * bandCount);
                    T.floor[u] = w.bandPowers(w.frame.data(), bands, false) * 1e-7;
                    for (int i = 0; i < w.bands.frames * bandCount; i++)
                        bands[i] = 10 * std::log10(bands[i] + T.floor[u]);
                }
            }
            T.levelFloor = std::max(*std::max_element(T.levelDb.begin(), T.levelDb.end()) * 1e-6, 1e-10);
            for (double& v : T.levelDb)
                v = 10 * std::log10(v + T.levelFloor);
            // a floor per cell, from the target's level in it: 60 dB under the loudest band where the target is empty, 80 where it is not, so a
            // harmonic only the model has costs a bounded log error and not the curvature of log(power + tiny floor)
            for (int z = 0; z < 2; z++) {
                const double peak = std::max(*std::max_element(T.spec[z].begin(), T.spec[z].end()), 1e-30);
                T.specFloor[z].resize(T.spec[z].size());
                for (size_t i = 0; i < T.spec[z].size(); i++) {
                    const double x = std::clamp((10 * std::log10(T.spec[z][i] / peak + 1e-20) + 90) / 15, 0.0, 1.0);
                    T.specFloor[z][i] = std::max(peak * std::pow(10.0, (-60 - 20 * x * x * (3 - 2 * x)) / 10), 1e-10 * w.spec[z].n);
                    T.spec[z][i] = std::log(T.spec[z][i] + T.specFloor[z][i]);
                }
            }
        });
        for (size_t i = 0; memo && i < b.pieces.size(); i++)
            memo->emplace(b.pieces[i], b.targets[i]);
        const int R = P * nch;
        double frames = 0, kurt = 0, on = 0;
        for (const auto& T : b.targets)
            for (const Amount& a : T.amount) {
                frames += std::accumulate(a.w, a.w + amountFrames, 0.0);
                kurt += std::accumulate(a.w + 1, a.w + 1 + kurtFrames, 0.0);
                on += amountBands * a.on;
            }
        b.amountScale[0] = r_.amount / std::max(frames, 1.0);
        b.amountScale[1] = r_.amount / std::max(kurt, 1.0);
        b.amountScale[2] = r_.amount / std::max(on, 1.0);
        double e = 0;
        for (const auto& T : b.targets)
            for (const double pw : T.power)
                e += pw;
        e /= R;  // target.square().mean() is power.mean(): every chunk has the same length
        const double E = std::max(e, 1e-4), n = static_cast<double>(R) * chunk;
        b.rows.resize(static_cast<size_t>(R));
        for (int i = 0; i < P; i++)
            for (int c = 0; c < nch; c++) {
                const Target& T = b.targets[static_cast<size_t>(i)];
                const double pw = T.power[static_cast<size_t>(c)], scale = e / std::max(pw, r_.balanceFloor * e);
                Row& r = b.rows[static_cast<size_t>(i * nch + c)];
                r.a = (wMse + r_.esr / E) / n * scale;
                r.b = wMse * satWave / n * scale;
                r.c = wEdge / (n - R) * scale;
                r.d = wEdge * satEdge / (n - R) * scale;
                r.z = std::max(r.a * pw * chunk + r.b * T.gatedPower[static_cast<size_t>(c)], 1e-12);
                const bool quiet = !pool.knobs.empty() && pool.positions[static_cast<size_t>(b.pieces[static_cast<size_t>(i)]) * pool.knobs.size()] < .05f;
                r.weight = lowVolumeRows && r_.lowVolume && quiet ? lowVolumeWeight : 1.0;
                r.den = std::max(pw, 1e-4);
            }
        return b;
    }

    void setAmount(double weight) { r_.amount = weight; }

    double evaluate(const Model& m, const Pool& pool, const Batch& b, std::vector<double>* gradient) {
        const Shared s = derive(m, r_);
        const int P = static_cast<int>(b.pieces.size()), R = P * b.chunks;
        // one sum per pack, added up in pack order: per-thread sums would make the bits depend on which thread ran which pack
        std::vector<Acc> accs(static_cast<size_t>(P / lanes));
        std::vector<double> losses(accs.size(), 0.0);
        for (auto& a : accs)
            a.reset(m.theta.size());
        parallel(P / lanes, [&](Work& w, size_t, int index) {
            const int first = index * lanes;
            w.resize(b.samples, m.pattern);
            Lane ln[lanes];
            Pack pack{s, w, ln, b.samples, directFit() ? std::max(0, b.leadIn - chunk / 4) : 0};  // drops the gradient through older warm-up
            Acc& acc = accs[static_cast<size_t>(index)];
            losses[static_cast<size_t>(index)] = pack.run(pool, b.pieces.data() + first, &b, first, R);
            long long since = nowNs();
            for (const auto& lane : ln)
                laneChain(s, lane, acc);
            addPhase(4, since);
        });
        long long since = nowNs();
        double loss = on(termReg) ? lateTap(m, accs[0].g) + tableCurvature(m, accs[0].g) + (knobRange ? travel(s, accs[0].g) : 0) : 0;
        for (const double l : losses)
            loss += l;
        if (gradient) {
            Acc& total = accs[0];
            for (size_t t = 1; t < accs.size(); t++)
                total.add(accs[t]);
            sharedChain(s, total);
            *gradient = std::move(total.g);
        }
        addPhase(5, since);
        return loss;
    }

    // the model's output over the last `samples` samples of each piece, [piece][samples]
    std::vector<float> forward(const Model& m, const Pool& pool, std::vector<int> pieces, int samples) {
        const int P = static_cast<int>(pieces.size());
        while (pieces.size() % lanes)
            pieces.push_back(pieces.back());
        const Shared s = derive(m, r_);
        std::vector<float> out(static_cast<size_t>(P) * static_cast<size_t>(samples));
        parallel(static_cast<int>(pieces.size()) / lanes, [&](Work& w, size_t, int index) {
            const int first = index * lanes;
            w.resize(samples, m.pattern);
            Lane ln[lanes];
            Pack pack{s, w, ln, samples, 0};
            pack.run(pool, pieces.data() + first, nullptr, first, 0);
            for (int i = 0; i < lanes && first + i < P; i++)
                for (int t = 0; t < samples; t++)
                    out[static_cast<size_t>(first + i) * static_cast<size_t>(samples) + static_cast<size_t>(t)] = at(w.out, t)[i];
        });
        return out;
    }

private:
    template <typename Job> void parallel(int jobs, const Job& job) {
        if (!litefit::parallel(static_cast<int>(work_.size()), static_cast<size_t>(jobs), cancel_, [&](size_t t, size_t i) {
                job(*work_[t], t, static_cast<int>(i));
                return true;
            }))
            throw Cancelled{};
    }

    // fastfit.late_tap_penalty: the FIR layers' energy in their late taps, averaged with a zero term; its gradient into g
    static double lateTap(const Model& m, std::vector<double>& g) {
        std::vector<size_t> firs;
        for (size_t l = 0; l < m.pattern.size(); l++)
            if (m.pattern[l] == fir)
                firs.push_back(l);
        const double scale = wLateTap / static_cast<double>(1 + firs.size());
        const auto weight = [](int j) { return std::pow(1.0 - j / (kernelSize - 1.0), 4.0); };
        double total = 0;
        for (const size_t l : firs) {
            const double* taps = m.theta.data() + m.layer[l].taps;
            double energy = 0, late = 0;
            for (int j = 0; j < kernelSize; j++) {
                energy += taps[j] * taps[j];
                late += taps[j] * taps[j] * weight(j);
            }
            total += late / std::max(energy, 1e-8);
            for (int j = 0; j < kernelSize; j++)
                g[static_cast<size_t>(m.layer[l].taps + j)] +=
                    scale * 2 * taps[j] * (energy > 1e-8 ? (weight(j) * energy - late) / (energy * energy) : weight(j) / 1e-8);
        }
        return scale * total;
    }

    // every knob-moved section corner (octaves) and gain (per 6 dB) inside the player's clamps at both ends of every knob's travel:
    // the squared distance past them; the curves are monotone, so a knob's furthest move is at 0 or at 1
    static double travel(const Shared& s, std::vector<double>& g) {
        const Model& m = *s.m;
        double total = 0, kEnd[maxKnobs][2], at0[maxKnobs];
        for (int j = 0; j < s.nk; j++) {
            const auto knob = lite::curve(s.knot[j], m.curvePoints);
            at0[j] = lite::onCurve(m.knobs[static_cast<size_t>(j)].defaultValue, m.knobWarp);
            for (int e = 0; e < 2; e++)
                kEnd[j][e] = knob.at(static_cast<double>(e)) - knob.at(at0[j]);
        }
        for (int l = 0; l < s.L; l++) {
            const auto& at = m.layer[static_cast<size_t>(l)];
            if (m.pattern[static_cast<size_t>(l)] != biquad || at.eq < 0)
                continue;
            for (int sec = 0; sec < m.sectionCount[static_cast<size_t>(l)]; sec++) {
                const int slotAt = slot(m, static_cast<size_t>(l), sec);
                const double lo = std::log2(sectionLo[slotAt]), hi = std::log2(sectionTop(slotAt, m.shelf));
                const double sf = sigmoid(m.theta[static_cast<size_t>(at.freq + sec)]), sg = sigmoid(m.theta[static_cast<size_t>(at.gain + sec)]);
                // what = 1: corner, log2 f = lo + (hi - lo) sf + move; what = 0: gain / 6 = (-span + 2 span sg) / 6 + move
                for (int what = 0; what < 2; what++) {
                    const double base = what ? lo + (hi - lo) * sf : (-gainSpan + 2 * gainSpan * sg) / 6;
                    const double top = what ? hi : 5, bottom = what ? lo : -5;
                    const int row = at.eq + (sec * 2 + what) * s.nk;
                    for (int side = 0; side < 2; side++) {  // side 1: the highest the knobs reach, against the top
                        double reach = base;
                        int end[maxKnobs];
                        for (int j = 0; j < s.nk; j++) {
                            const double a = m.theta[static_cast<size_t>(row + j)];
                            end[j] = (a * (kEnd[j][1] - kEnd[j][0]) >= 0) == (side == 1);
                            reach += a * kEnd[j][end[j]];
                        }
                        const double past = side ? reach - top : bottom - reach;
                        if (past <= 0)
                            continue;
                        total += past * past;
                        const double d = 2 * past * (side ? 1 : -1);  // dLoss / d reach
                        g[static_cast<size_t>((what ? at.freq : at.gain) + sec)] += d * (what ? (hi - lo) * sf * (1 - sf) : 2 * gainSpan * sg * (1 - sg) / 6);
                        for (int j = 0; j < s.nk; j++) {
                            const double a = m.theta[static_cast<size_t>(row + j)];
                            g[static_cast<size_t>(row + j)] += d * kEnd[j][end[j]];
                            const auto knob = lite::curve(s.knot[j], m.curvePoints);
                            double* c = g.data() + m.curve + j * m.curvePoints;
                            knob.spread(static_cast<double>(end[j]), d * a, c);
                            knob.spread(at0[j], -d * a, c);
                        }
                    }
                }
            }
        }
        return total;
    }

    // the table clip's knots stay a smooth curve: their squared second differences, small against the loss
    static double tableCurvature(const Model& m, std::vector<double>& g) {
        double total = 0;
        for (const auto& at : m.layer)
            for (int j = 1; at.table >= 0 && j < m.tableN; j++) {
                const double* v = m.theta.data() + at.table, d2 = v[j - 1] - 2 * v[j] + v[j + 1];
                total += m.curvature * d2 * d2;
                for (int o = -1; o <= 1; o++)
                    g[static_cast<size_t>(at.table + j + o)] += m.curvature * 2 * d2 * (o ? 1 : -2);
            }
        return total;
    }

    Recipe r_;
    const std::atomic<bool>* cancel_;
    std::vector<std::unique_ptr<Work>> work_;
};

std::string number(double v) {
    char text[32];
    std::snprintf(text, sizeof text, "%.9g", v);
    return text;
}
template <typename F> std::string list(int n, F f) {
    std::string s = "[";
    for (int i = 0; i < n; i++)
        s += (i ? ", " : "") + f(i);
    return s + "]";
}
std::string quoted(const std::string& s) {
    std::string out = "\"";
    for (const char c : s)
        out += c == '"' || c == '\\' ? std::string("\\") + c : std::string(1, c);
    return out + "\"";
}

}  // namespace

#ifndef LITEFIT_LANES  // LiteFitLanes.cpp builds only the fit again
Model::Model(std::vector<std::string> shape, std::vector<Knob> k, std::vector<int> kfirs, int points, int gainKnob, int table, bool pairs)
    : knobs(std::move(k)), kfirKnobs(std::move(kfirs)), curvePoints(points), clipKnob(gainKnob), tableN(table), knobPairs(pairs) {
    for (const auto& name : shape)
        pattern.push_back(static_cast<int>(std::find_if(std::begin(modeName), std::end(modeName), [&](const char* m) { return name == m; }) - std::begin(modeName)));
    layer.resize(pattern.size());
    sectionCount.assign(pattern.size(), sections);
    slotFrom.assign(pattern.size(), 0);
    places.resize(pattern.size());
    tapCount = kernelSize;
    const int nk = static_cast<int>(knobs.size());
    const auto add = [&](const std::string& name, std::vector<double> values) {
        names.emplace_back(name, static_cast<int>(theta.size()));
        theta.insert(theta.end(), values.begin(), values.end());
        return names.back().second;
    };
    control = add("control.low_input_gain_raw", {rawBounded(.3, .25, 4)});
    add("control.low_alpha_raw", {rawBounded(.97, .9, .9999)});
    add("control.fast_env_alpha_raw", {rawBounded(.65, .2, .99)});
    add("control.slow_env_alpha_raw", {rawBounded(.985, .9, .99995)});
    for (size_t l = 0; l < pattern.size(); l++) {
        const std::string p = "layers." + std::to_string(l) + ".";
        auto& at = layer[l];
        const int mode = pattern[l];
        if (mode == fir) {
            at.branch = add(p + "branch_gain", {1.0});
            std::vector<double> taps(kernelSize, 0.0);
            taps[kernelSize - 1] = 1;
            at.taps = add(p + "fir_taps", taps);
        }
        if (mode == biquad) {
            std::vector<double> f, g, q;
            for (int sec = 0; sec < sections; sec++) {
                f.push_back(rawBounded(std::log(sectionFreq[sec] / sectionLo[sec]) / std::log(sectionHi[sec] / sectionLo[sec]), 0, 1));
                g.push_back(rawBounded(0, -gainSpan, gainSpan));
                q.push_back(rawBounded(sectionQ[sec], qFloor, 4));
            }
            at.freq = add(p + "biquad_freq_raw", f);
            at.gain = add(p + "biquad_gain_db_raw", g);
            at.q = add(p + "biquad_q_raw", q);
        }
        if (mode == clip) {
            at.mix = add(p + "control_mix_raw", std::vector<double>(static_cast<size_t>(6 * (signals + nk)), 0.0));
            at.in = add(p + "input_gain_raw", {std::log(4.25)});
            at.over = add(p + "overshoot_beta_raw", {-1.2});
        }
        at.out = add(p + "output_gain_raw", {0.0});
        if (mode == clip)
            at.bias = add(p + "clip_bias_raw", {0.0});
        if (mode == kfir) {
            std::vector<double> taps(static_cast<size_t>(kernelSize) << kfirKnobs.size(), 0.0);
            for (size_t c = 0; c < taps.size() / kernelSize; c++)
                taps[c * kernelSize + kernelSize - 1] = 1;
            at.taps = add(p + "kfir_taps", taps);
        }
        if (mode == biquad) {
            at.eq = add(p + "eq_mix", std::vector<double>(static_cast<size_t>(sections * 2 * nk), 0.0));
            at.level = add(p + "level_mix", std::vector<double>(static_cast<size_t>(knobPairs ? nk * (nk + 1) / 2 : nk), 0.0));
        }
        if (mode == clip) {
            at.shape = add(p + "clip_shape_raw", {rawBounded(1, .25, 8)});
            at.threshold = add(p + "clip_gate_threshold_raw", {rawBounded(.55, .1, 1.5)});
            at.sharpness = add(p + "clip_gate_sharpness_raw", {rawBounded(6, 1, 12)});
            at.texture = add(p + "texture_amount_raw", {rawBounded(0, 0, 2)});
            at.leak = add(p + "post_clip_low_leak_raw", {rawBounded(.04, 0, .35)});
            at.knee = add(p + "clip_knee_raw", {0.0});
            at.sag = add(p + "sag_depth", {0.0});
            if (clipKnob >= 0)
                at.kclip = add(p + "kclip", std::vector<double>(3 * maxCurve, 0.0));
        }
    }
    std::vector<double> curves;
    for (int j = 0; j < nk; j++)
        for (int i = 0; i < curvePoints; i++)
            curves.push_back(fewKnots ? fewStart[std::min(i, 5)] : !monotoneKnobs ? static_cast<double>(i) / (curvePoints - 1) : i ? std::log(std::expm1(1.0 / (curvePoints - 1))) : 0);
    curve = add("knob_curve", curves);
    for (size_t l = 0; l < pattern.size(); l++)
        if (pattern[l] == clip) {  // its knots start on the rational curve u / (1 + |u|)
            std::vector<double> knots;
            for (int j = 0; j <= tableN; j++)
                knots.push_back(tableRange * (2.0 * j / tableN - 1) / (1 + tableRange * std::abs(2.0 * j / tableN - 1)));
            layer[l].table = add("layers." + std::to_string(l) + ".clip_table", knots);
        }
}
#endif

namespace {
// fastfit.load_profile_json: a shipped profile as the model's raw parameters (float, as torch keeps them)
Model loadProfile(const std::string& text, int points) {
    const juce::var d = juce::JSON::parse(juce::String(text));
    const auto value = [](const juce::var& v) { return static_cast<double>(static_cast<float>(static_cast<double>(v))); };
    std::vector<std::string> shape;
    std::vector<int> kfirs;
    for (const auto& mode : *d["layer_pattern"].getArray())
        shape.push_back(mode.toString().toStdString());
    for (const auto& l : *d["layers"].getArray())
        if (l["kfir_knobs"].isArray())
            for (const auto& j : *l["kfir_knobs"].getArray())
                kfirs.push_back(static_cast<int>(j));
    std::vector<Knob> knobs;
    if (d["knobs"].isArray())
        for (const auto& k : *d["knobs"].getArray())
            knobs.push_back({k["name"].toString().toStdString(), static_cast<double>(k["default"])});
    Model m(shape, knobs, kfirs, points);
    m.tied = false;
    m.polarity = static_cast<double>(d.getProperty("gain_scale", 1.0)) < 0 ? -1 : 1;
    auto& th = m.theta;
    const int nk = static_cast<int>(knobs.size()), nc = signals + nk;
    const char* controls[] = {"low_input_gain", "low_alpha", "fast_env_alpha", "slow_env_alpha"};
    const double controlBounds[][2] = {{.25, 4}, {.9, .9999}, {.2, .99}, {.9, .99995}};
    for (int i = 0; i < 4; i++)
        th[static_cast<size_t>(m.control + i)] = static_cast<float>(rawBounded(value(d["control"][controls[i]]), controlBounds[i][0], controlBounds[i][1]));
    for (size_t l = 0; l < shape.size(); l++) {
        const juce::var& e = d["layers"][static_cast<int>(l)];
        const auto& at = m.layer[l];
        const auto set = [&](int index, double v) { if (index >= 0) th[static_cast<size_t>(index)] = static_cast<float>(v); };
        set(at.branch, value(e["branch_gain"][0]));
        for (int j = 0; at.taps >= 0 && j < kernelSize; j++)
            set(at.taps + j, value(m.pattern[l] == fir ? e["fir_taps"][0][j] : e["kfir_taps"][0][j]));
        for (int c = 1; m.pattern[l] == kfir && c < 1 << kfirs.size(); c++)
            for (int j = 0; j < kernelSize; j++)
                set(at.taps + c * kernelSize + j, value(e["kfir_taps"][c][j]));
        m.shelf = m.shelf || (at.freq >= 0 && e["biquad_sections"][0]["type"].toString() == "low_shelf");
        for (int i = 0; at.freq >= 0 && i < sections; i++) {
            const juce::var& sec = e["biquad_sections"][i];
            const juce::String type = sec["type"].toString();  // the range follows the type: grown sections sit anywhere
            const int place = type == "high_shelf" ? sections : i == 0 ? 0 : type == "low_cut" ? lowCutSlot : type == "low_shelf" ? 1
                : value(sec.getProperty("freq_max", i == 2 ? 6000.0 : 20000.0)) == 6000 ? 2 : 3;
            if (i < e["biquad_sections"].size())
                m.places[l].push_back(place);
            const double f = std::clamp(value(sec["freq_hz"]), sectionLo[place], sectionTop(place, m.shelf));
            set(at.freq + i, rawBounded(std::log(f / sectionLo[place]) / std::log(sectionTop(place, m.shelf) / sectionLo[place]), 0, 1));
            set(at.gain + i, rawBounded(value(sec["gain_db"]), -gainSpan, gainSpan));
            set(at.q + i, rawBounded(value(sec["q"]), qFloor, 4));
            for (int j = 0; j < nk && sec["knob_gain_db"].isArray(); j++) {
                set(at.eq + (i * 2) * nk + j, value(sec["knob_gain_db"][j]) / 6);
                set(at.eq + (i * 2 + 1) * nk + j, value(sec["knob_octaves"][j]));
            }
        }
        for (int j = 0; at.level >= 0 && j < nk && e["knob_level_db"].isArray(); j++)
            set(at.level + j, value(e["knob_level_db"][j]) / 20);
        for (int r = 0; at.mix >= 0 && r < std::min(6, e["control_mix"].size()); r++)
            for (int k = 0; k < std::min(nc, e["control_mix"][r].size()); k++)
                set(at.mix + r * nc + k, std::atanh(std::clamp(value(e["control_mix"][r][k]), -1.999999, 1.999999) / 2));
        set(at.in, std::log(value(e["input_gain"])));
        set(at.bias, std::atanh(std::clamp(value(e.getProperty("clip_bias", 0.0)) / 1.5, -.999999, .999999)));
        set(at.over, rawBounded(value(e["overshoot_beta"]) / 1.5, 0, 1));
        set(at.out, std::log(value(e["output_gain"])));
        set(at.shape, rawBounded(value(e.getProperty("clip_shape", 1.0)), .25, 8));
        set(at.threshold, rawBounded(value(e.getProperty("clip_gate_threshold", .55)), .1, 1.5));
        set(at.sharpness, rawBounded(value(e.getProperty("clip_gate_sharpness", 6.0)), 1, 12));
        set(at.texture, rawBounded(value(e.getProperty("texture_amount", 0.0)), 0, 2));
        set(at.leak, rawBounded(value(e.getProperty("post_clip_low_leak", .04)), 0, .35));
        set(at.knee, std::log(value(e.getProperty("clip_knee", 1.0))));
        if (e.hasProperty("sag_depth"))
            m.sagLayer = static_cast<int>(l), set(at.sag, value(e["sag_depth"]));
    }
    for (int j = 0; j < nk; j++) {  // F.interpolate(align_corners=True) onto the recipe's curve points
        const juce::var& c = d["knobs"][j]["curve"];
        const int n = c.size();
        for (int i = 0; n > 1 && i < points; i++) {
            const double x = static_cast<double>(i) * (n - 1) / (points - 1);
            const int lo = std::min(static_cast<int>(x), n - 2);
            th[static_cast<size_t>(m.curve + j * points + i)] = static_cast<float>(value(c[lo]) + (value(c[lo + 1]) - value(c[lo])) * (x - lo));
        }
        for (int i = points - 1; monotoneKnobs && n > 1 && i > 0; i--) {  // a turning curve comes in flattened where it falls
            double* k = th.data() + m.curve + j * points;
            k[i] = std::log(std::expm1(std::max(k[i] - k[i - 1], 1e-6)));
        }
        for (int i = 0; fewKnots && i < points; i++)
            th[static_cast<size_t>(m.curve + j * points + i)] = fewStart[std::min(i, 5)];
    }
    return m;
}
#include "LiteFitStart.h"

// GP-50 pedal slots: M4 instructions per 32-sample block at 44.1 kHz, pedal-fir-fee-2026-12-14/pedal-part-costs.json (16 fitted taps
// play as 15 there)
constexpr double slotsLite = 118, slotsGainNotOne = 193, slotsClip = 485;
constexpr double slotsBiquad[] = {56, 454, 771, 1174, 1481, 1884, 2191};  // by section count
constexpr std::pair<int, double> slotsFir[] = {{4, 369}, {8, 497}, {12, 842}, {16, 774}, {24, 2088}, {32, 2520}};  // by fitted taps
constexpr double maxSlots = 5000;  // a grown Lite's cap (owner, 2026-12-14)
double pedalSlots(const Model& m) {
    double total = slotsLite + (m.polarity == 1 ? 0 : slotsGainNotOne);
    for (size_t l = 0; l < m.pattern.size(); l++)
        total += m.pattern[l] == clip ? slotsClip : m.pattern[l] == biquad ? slotsBiquad[m.sectionCount[l]]
                                                   : std::ranges::find_if(slotsFir, [&](const auto& f) { return f.first >= m.tapCount; })->second;
    return total;
}

// Function-preserving growth (Net2Net, Chen, Goodfellow and Shlens 2016): small's trained parameters move into big, whose layers hold
// small's in order, sections by their slot; what small lacks stays neutral: a section at 0 dB, a FIR the unit impulse, a clip the
// identity table at unit drive and level. Taps past the tap count already play in the fit (only their gradient is held), so more taps
// keep them
Model grow(const Model& small, Model big) {
    std::vector<size_t> to;
    for (size_t l = 0, b = 0; l < small.pattern.size(); l++, b++) {
        while (big.pattern[b] != small.pattern[l])
            b++;
        to.push_back(b);
    }
    const auto at = [&](const std::string& name) {
        const size_t dot = name.find('.', 7);
        const std::string mapped = name.starts_with("layers.") ? "layers." + std::to_string(to[std::stoul(name.substr(7, dot - 7))]) + name.substr(dot) : name;
        return std::ranges::find(big.names, mapped, &std::pair<std::string, int>::first)->second;
    };
    const auto per = [](const std::string& name) { return name.ends_with("_raw") && name.find("biquad_") != std::string::npos ? 1 : name.ends_with("eq_mix") ? 2 : 0; };
    const int nk = static_cast<int>(small.knobs.size());
    for (size_t i = 0; i < small.names.size(); i++) {
        const auto& [name, from] = small.names[i];
        const int end = i + 1 < small.names.size() ? small.names[i + 1].second : static_cast<int>(small.theta.size()), into = at(name);
        if (!per(name)) {
            std::copy(small.theta.begin() + from, small.theta.begin() + end, big.theta.begin() + into);
            continue;
        }
        // the held sections play too (0 dB, not bit-exact in float): they stay where they are unless a played one takes their place
        const size_t l = std::stoul(name.substr(7));
        const int width = per(name) == 2 ? 2 * nk : 1;
        const std::vector<double> neutral(big.theta.begin() + into, big.theta.begin() + into + (end - from));
        std::copy(small.theta.begin() + from, small.theta.begin() + end, big.theta.begin() + into);
        for (int t = 0; t < big.sectionCount[to[l]]; t++) {
            const double* source = neutral.data() + t * width;
            for (int sec = 0; sec < small.sectionCount[l]; sec++)
                if (big.places[to[l]].empty() ? slot(big, to[l], t) == slot(small, l, sec) : t == sec)
                    source = small.theta.data() + from + sec * width;
            std::copy_n(source, width, big.theta.begin() + into + t * width);
        }
    }
    for (size_t b = 0; b < big.pattern.size(); b++)
        if (big.pattern[b] == clip && std::ranges::find(to, b) == to.end()) {
            big.theta[static_cast<size_t>(big.layer[b].in)] = unclamped(0, std::log(.1), std::log(driveMax));
            for (int j = 0; j <= big.tableN; j++)
                big.theta[static_cast<size_t>(big.layer[b].table + j)] = tableRange * (2.0 * j / big.tableN - 1);
        }
    big.polarity = small.polarity, big.shelf = small.shelf, big.tied = small.tied;
    big.eqLayer = small.eqLayer < 0 ? -1 : static_cast<int>(to[static_cast<size_t>(small.eqLayer)]);
    return big;
}
}  // namespace

#ifndef LITEFIT_LANES
std::string Model::profileJson(double fullScaleVolts) const {
    const int nk = static_cast<int>(knobs.size()), nc = signals + nk, L = static_cast<int>(pattern.size());
    const auto th = [&](int i) { return theta[static_cast<size_t>(i)]; };
    const Shared s = derive(*this, recipe(Kind::drive));
    std::string layersJson;
    for (int l = 0; l < L; l++) {
        const auto& at = layer[static_cast<size_t>(l)];
        const int mode = pattern[static_cast<size_t>(l)];
        const bool isClip = mode == clip;
        std::string sectionsJson = "[";
        for (int sec = 0; mode == biquad && sec < sectionCount[static_cast<size_t>(l)]; sec++) {
            double c[5], unused[5][5];
            const int place = slot(*this, static_cast<size_t>(l), sec);
            sectionCoefficients(place, shelf, th(at.freq + sec), th(at.gain + sec), th(at.q + sec), 0, 0, c, unused);
            sectionsJson += std::string(sec ? ", " : "") + "{\"type\": \"" + sectionType[static_cast<int>(sectionShape(place, shelf))] + "\", \"freq_hz\": " +
                number(std::exp(std::log(sectionLo[place]) + std::log(sectionTop(place, shelf) / sectionLo[place]) * sigmoid(th(at.freq + sec)))) +
                ", \"gain_db\": " + number(bounded(th(at.gain + sec), -gainSpan, gainSpan)) + ", \"q\": " + number(bounded(th(at.q + sec), qFloor, 4)) +
                ", \"b0\": " + number(c[0]) + ", \"b1\": " + number(c[1]) + ", \"b2\": " + number(c[2]) + ", \"a1\": " + number(c[3]) +
                ", \"a2\": " + number(c[4]);
            if (nk)
                sectionsJson += ", \"knob_gain_db\": " + list(nk, [&](int j) { return number(6 * th(at.eq + sec * 2 * nk + j)); }) +
                    ", \"knob_octaves\": " + list(nk, [&](int j) { return number(th(at.eq + (sec * 2 + 1) * nk + j)); }) +
                    ", \"freq_min\": " + number(wideKnobs ? 20 : sectionLo[place]) + ", \"freq_max\": " + number(wideKnobs ? 20000 : sectionTop(place, shelf));
            sectionsJson += "}";
        }
        sectionsJson += "]";
        std::string json = "{\"branch_gain\": [" + number(s.bg[l]) + "], \"branch_bias\": [0.0], \"fir_taps\": [" +
            list(tapCount, [&](int i) { return number(mode == fir ? th(at.taps + kernelSize - tapCount + i) : i ? 0 : .25); }) + "]" +
            ", \"input_gain\": " + number(isClip ? s.p[l][0] : 4.25) + ", \"overshoot_beta\": " + number(isClip ? s.p[l][1] : 1.5 * sigmoid(-1.2)) +
            ", \"output_gain\": " + number(s.og[l]) + ", \"clip_bias\": " + number(isClip ? s.p[l][10] : 0.0);
        if (at.table >= 0)
            json += std::string(adaa && l != sagLayer ? ", \"clip_adaa\": true" : "") + ", \"clip_smooth\": true, \"clip_range\": " + number(tableRange) + ", \"clip_table\": " + list(tableN + 1, [&](int j) { return number(th(at.table + j)); });
        if (l == sagLayer)
            json += ", \"sag_depth\": " + number(s.p[l][7]);
        if (at.kclip >= 0)
            json += ", \"knob_clip\": {\"knob\": " + std::to_string(clipKnob) + ", \"curve\": " +
                list(3, [&](int c) { return list(maxCurve, [&](int i) { return number(th(at.kclip + c * maxCurve + i)); }); }) + "}";
        if (mode == biquad && nk)
            json += ", \"knob_level_db\": " + list(knobPairs ? nk * (nk + 1) / 2 : nk, [&](int j) { return number(20 * th(at.level + j)); });
        if (mode == kfir)
            json += ", \"kfir_knobs\": " + list(static_cast<int>(kfirKnobs.size()), [&](int i) { return std::to_string(kfirKnobs[static_cast<size_t>(i)]); }) +
                ", \"kfir_taps\": " + list(1 << kfirKnobs.size(), [&](int c) { return list(tapCount, [&](int j) { return number(th(at.taps + c * kernelSize + kernelSize - tapCount + j)); }); });
        json += std::string(", \"layer_mode\": \"") + modeName[mode] + "\", \"fir_enabled\": " + (mode == fir ? "true" : "false") +
            ", \"clip_enabled\": " + (isClip ? "true" : "false") + ", \"biquad_enabled\": " + (mode == biquad ? "true" : "false") +
            ", \"biquad_sections\": " + sectionsJson + ", \"post_clip_low_leak\": " + number(isClip ? s.p[l][6] : .04) +
            ", \"control_mix\": " + list(6, [&](int j) { return list(nc, [&](int k) { return number(isClip ? 2 * std::tanh(th(at.mix + j * nc + k)) : 0.0); }); }) +
            ", \"clip_shape\": " + number(isClip ? s.p[l][4] : 1.0) + (isClip && s.p[l][kneeAt] != 1 ? ", \"clip_knee\": " + number(s.p[l][kneeAt]) : "") + ", \"clip_gate_threshold\": " + number(isClip ? s.p[l][2] : .55) +
            ", \"clip_gate_sharpness\": " + number(isClip ? s.p[l][3] : 6.0) + ", \"texture_amount\": " + number(isClip ? s.p[l][5] : 0.0) +
            ", \"edge_texture_amount\": 0.0, \"edge_texture_gain\": 4.0, \"hysteresis_amount\": 0.0, \"sag_amount\": 0.0, \"sag_decay\": 0.988}";
        layersJson += (l ? ",\n  " : "") + json;
    }
    std::string extra = fullScaleVolts > 0 ? ", \"fit_full_scale_volts\": " + number(fullScaleVolts) : "";
    extra += ", \"pedal_slots\": " + number(pedalSlots(*this));
    if (knobWarp)
        extra += ", \"knob_warp\": true";
    if (knobPairs)
        extra += ", \"features\": [\"knob_pairs\"]";
    if (!zeroKnobs.empty())
        extra += ", \"zero_knobs\": " + list(static_cast<int>(zeroKnobs.size()), [&](int i) { return std::to_string(zeroKnobs[static_cast<size_t>(i)]); });
    return "{\"branches\": 1, \"kernel_size\": " + std::to_string(tapCount) + ", \"num_layers\": " + std::to_string(L) + ", \"layer_pattern\": " +
        list(L, [&](int l) { return quoted(modeName[pattern[static_cast<size_t>(l)]]); }) +
        ", \"gain_scale\": " + number(polarity) + extra + ",\n \"control\": {\"low_input_gain\": " + number(s.lg) +
        ", \"low_alpha\": " + number(s.la) + ", \"fast_env_alpha\": " + number(s.fa) + ", \"slow_env_alpha\": " + number(s.sa) + "},\n \"layers\": [" +
        layersJson + "]" + (nk ? ",\n \"knobs\": " + list(nk, [&](int j) {
            return "{\"name\": " + quoted(knobs[static_cast<size_t>(j)].name) + ", \"default\": " + number(knobs[static_cast<size_t>(j)].defaultValue) +
                ", \"curve\": " + list(curvePoints, [&](int i) { return number(s.knot[j][i]); }) + "}";
        }) : std::string()) + "}\n";
}

double lossAndGradient(const Model& model, Kind kind, const Pool& pool, const std::vector<int>& pieces, int samples, int scoredFrom,
                       std::vector<double>* gradient, int threads) {
    Kernel kernel(threads, nullptr, recipe(kind));
    return kernel.evaluate(model, pool, kernel.batch(pool, pieces, samples, scoredFrom, scoredFrom > 0), gradient);
}
#endif

#if defined(LITEFIT_LANES)
#define fit fitLanes
#elif defined(LIVEWDF_LITE_LANES) && (defined(LIVEWDF_HAS_AVX2_KERNELS) || defined(__aarch64__))
#define LITEFIT_HAS_LANES
Result fitLanes(Kind kind, Pool pool, int threads, const std::atomic<bool>& cancel,
               const std::function<void(const Progress&)>& progress, const std::function<void(const std::string&)>& logLine);
#endif
Result fit(Kind kind, Pool pool, int threads, const std::atomic<bool>& cancel,
           const std::function<void(const Progress&)>& progress, const std::function<void(const std::string&)>& logLine) {
    directRun = true;
#if defined(LITEFIT_HAS_LANES)
#if defined(LIVEWDF_HAS_AVX2_KERNELS)
    if (directFit() && &wdf::detail::runtimeKernels() == &wdf::detail::avx2Kernels)
#else
    if (directFit())
#endif
        return fitLanes(kind, std::move(pool), threads, cancel, progress, logLine);
#endif
    using Clock = std::chrono::steady_clock;
    const auto log = [&](const std::string& line) { if (logLine) logLine(line); };
    Recipe r = recipe(kind);
    const auto began = Clock::now();
    auto stageBegan = began;
    Setting plan = setting(kind, pool.category);
    const double unit = 2.0 * plan.pieces * chunk;  // the samples of one L-BFGS evaluation
    double total = (5 + 1.25 * plan.iterations) * unit + static_cast<double>(plan.adam) * plan.batch * plan.length, done = 0;
    const auto report = [&](const char* stage, double units) {
        done += units;
        const double seconds = std::chrono::duration<double>(Clock::now() - began).count();
        if (progress)
            progress({stage, std::min(done / total, 1.0), done > 0 ? seconds * std::max(total - done, 0.0) / done : -1});
    };
    const auto stage = [&](const char* name, double sampleGradients, double loss) {
        const double seconds = std::chrono::duration<double>(Clock::now() - stageBegan).count();
        log(std::string("stage ") + name + ": " + number(seconds) + " s, " + number(sampleGradients / seconds / 1e6) + " M sample-gradients/s, loss " + number(loss));
        stageBegan = Clock::now();
    };
    Result result;
    try {
        // autolite.view: a device pool leads with its first level knob (the low-volume rows read column 0); every pool drops the
        // switches it holds still; amp pools come in the generator's order
        const int P = pool.pieces() - pool.fold;
        // experiment (keep-grown 12-21): each antialiased clip plays half a sample late, the shapes' two one sample, so the target goes one
        // sample later too and the waveform terms compare like with like
        for (int i = 0; adaa && i < pool.pieces(); i++)
            std::shift_right(pool.target.begin() + static_cast<long>(i) * pool.length, pool.target.begin() + static_cast<long>(i + 1) * pool.length, 1);
        const auto column = [&](size_t j, int i) { return pool.positions[static_cast<size_t>(i) * pool.knobs.size() + j]; };
        std::vector<size_t> order;
        for (size_t j = 0; j < pool.knobs.size() && kind != Kind::preamp && kind != Kind::power; j++)
            if (pool.knobs[j].level && order.empty())
                order.push_back(j);
        for (size_t j = 0; j < pool.knobs.size(); j++) {
            bool held = pool.knobs[j].isSwitch;
            for (int i = 1; held && i < P; i++)
                held = column(j, i) == column(j, 0);
            if ((order.empty() || j != order[0]) && !held)
                order.push_back(j);
        }
        // the player follows maxKnobs knobs: past that the weakest play at their default
        while (order.size() > static_cast<size_t>(maxKnobs))
            order.erase(std::ranges::min_element(order.begin() + 1, order.end(), {}, [&](size_t j) { return pool.knobs[j].effect; }));
        std::vector<Knob> knobs;
        std::vector<float> positions;
        for (const size_t j : order)
            knobs.push_back(pool.knobs[j]);
        for (int i = 0; i < pool.pieces(); i++)
            for (const size_t j : order)
                positions.push_back(column(j, i));
        pool.knobs = knobs;
        pool.positions = std::move(positions);
        const int nk = static_cast<int>(knobs.size());
        // experiment (keep-grown): LIVEWDF_LITE_POST_AUTO=<share>: a knob whose move spreads over the pieces less than this share of
        // the move itself acts after the clipping, as a named LIVEWDF_LITE_POST_KNOBS knob does
        for (size_t j = 0; std::getenv("LIVEWDF_LITE_POST_AUTO") && j < knobs.size(); j++)
            if (const auto [effect, spread] = knobMove(pool, P, j); !knobs[j].isSwitch && effect > 0) {
                knobs[j].post = pool.knobs[j].post = spread < std::atof(std::getenv("LIVEWDF_LITE_POST_AUTO")) * effect;
                log("knob " + knobs[j].name + " moves " + number(effect) + " dB, spread " + number(spread) + (knobs[j].post ? ": after the clipping" : ""));
            }

        std::vector<std::string> shape = {"biquad", "clip", "biquad", "kfir", "clip", "biquad"};
        std::vector<int> kfirKnobs, zeroKnobs;
        int gain = kind == Kind::preamp && nk > 0 ? 0 : -1;  // autolite's K candidate: the clips follow the preamp's first knob, a pedal's gain knob
        bool warp = false;
        if (kind == Kind::preamp) {  // autolite.candidates("preamp"): the knob FIR follows the two strongest tone knobs, by name
            const char* toneWords[][2] = {{"treble", "high"}, {"bass", "low"}, {"mid", nullptr}, {"contour", "tone"}};
            double top = 0;
            for (int j = 0; j < nk; j++) {
                auto name = juce::String(knobs[static_cast<size_t>(j)].name).toLowerCase();
                const bool tone = std::any_of(std::begin(toneWords), std::end(toneWords), [&](const auto& g) {
                    return name.contains(g[0]) || (g[1] && name.contains(g[1]));
                });
                if (tone && !knobs[static_cast<size_t>(j)].isSwitch && !knobs[static_cast<size_t>(j)].level) {
                    kfirKnobs.push_back(j);
                    top = std::max(top, knobs[static_cast<size_t>(j)].effect);
                }
            }
            std::stable_sort(kfirKnobs.begin(), kfirKnobs.end(), [&](int a, int b) {
                return (knobs[static_cast<size_t>(a)].effect < top - 40) < (knobs[static_cast<size_t>(b)].effect < top - 40);
            });
            kfirKnobs.resize(std::min<size_t>(kfirKnobs.size(), 3));
            if (kfirKnobs.empty())
                shape = {"biquad", "clip", "biquad", "clip", "biquad"};
            // a default inside the first step of the 17-point curve cannot be placed by it: warp the curve, let level knobs fade out
            for (const auto& k : knobs)
                warp = warp || (!k.isSwitch && k.defaultValue > 0 && k.defaultValue < 1.0 / (r.curvePoints - 1));
            for (int j = 0; j < nk && warp; j++)
                if (knobs[static_cast<size_t>(j)].level && !knobs[static_cast<size_t>(j)].isSwitch)
                    zeroKnobs.push_back(j);
        } else if (kind != Kind::power) {  // autolite.candidates("drive"): the tone knobs, else one tone knob and the gain knob
            const std::regex gainWord("gain|drive|dist|fuzz|sustain|attack|boost", std::regex::icase);
            std::vector<int> rest, tone;
            for (int j = 0; j < nk; j++)
                if (gain < 0 && !knobs[static_cast<size_t>(j)].isSwitch && std::regex_search(knobs[static_cast<size_t>(j)].name, gainWord))
                    gain = j;
            for (int j = 0; j < nk; j++)
                if (!knobs[static_cast<size_t>(j)].level && !knobs[static_cast<size_t>(j)].isSwitch)
                    rest.push_back(j);
            if (gain < 0 && rest.size() == 1)
                gain = rest[0];
            for (const int j : rest)
                if (j != gain)
                    tone.push_back(j);
            kfirKnobs.assign(tone.begin(), tone.begin() + std::min<std::ptrdiff_t>(3, std::ssize(tone)));
            if (tone.size() < 2 && gain >= 0)
                kfirKnobs.push_back(gain);
            std::erase_if(kfirKnobs, [&](int j) { return postKnob(knobs[static_cast<size_t>(j)]); });
            if (kfirKnobs.empty() && nk > 0)
                kfirKnobs.push_back(0);
        }
        shape = plan.layers.empty() ? shape : plan.layers;
        std::vector<std::string> target = shape;
        if (const auto at = std::ranges::find(target, std::string("kfir")); at != target.end())
            std::erase_if(kfirKnobs, [&](int j) { return !knobOn(knobs[static_cast<size_t>(j)], static_cast<int>(at - target.begin())); });
        shape = plan.start.empty() ? shape : plan.start;
        std::vector<int> counts = plan.startSections.empty() ? plan.sections : plan.startSections;
        std::vector<std::vector<int>> places;  // the found shape's section slots per biquad layer
        for (auto* layers : {&shape, &target})
            if (kfirKnobs.empty())  // no knob for it to follow (the player needs one): a plain FIR
                std::ranges::replace(*layers, std::string("kfir"), std::string("fir"));
        if (target.size() >= maxLayers || r.curvePoints < 2 || r.curvePoints > maxCurve
            || std::ranges::any_of(target, [](const std::string& name) { return std::ranges::find(modeName, name) == std::end(modeName); })
            || std::ranges::any_of(plan.sections, [](int n) { return n < 1 || n > sections; }) || plan.taps < 0 || plan.taps > kernelSize
            || plan.pieces < 1 || plan.table < 2 || plan.table > maxTable) {
            result.message = "the setting's layers or points are out of range";
            return result;
        }
        r.eqLayer = r.eqLayer < std::ssize(shape) && shape[static_cast<size_t>(std::max(r.eqLayer, 0))] == "biquad" ? r.eqLayer : -1;
        const auto fresh = [&](const std::vector<std::string>& layers) {
            Model m(layers, knobs, kfirKnobs, r.curvePoints, gain, plan.table, plan.edges > 0);
            m.knobPairs = false;  // the pairs stay at zero until the last stage: trained from the start they cost the default its fit
            m.knobWarp = warp;
            m.zeroKnobs = zeroKnobs;
            m.tapCount = plan.taps ? plan.taps : kernelSize;
            m.curvature = plan.curvature;
            m.highShelf = plan.highShelf;
            for (size_t l = 0; plan.sag && l < layers.size(); l++)
                if (m.pattern[l] == clip)
                    m.sagLayer = static_cast<int>(l);
            for (size_t l = 0, k = 0; l < layers.size(); l++) {
                if (m.pattern[l] == biquad && !counts.empty())
                    m.sectionCount[l] = counts[std::min(k, counts.size() - 1)];
                if (m.pattern[l] == biquad && k < plan.slotFrom.size())
                    m.slotFrom[l] = plan.slotFrom[k];
                if (m.pattern[l] == biquad && k < places.size())
                    m.places[l] = places[k];
                k += m.pattern[l] == biquad;
            }
            m.eqLayer = r.eqLayer;
            bool later = false;  // a high-gain Lite's second clip starts linear: started as driven as the first, the split scan overdrove it
            for (size_t l = 0; pool.category == "high gain" && l < layers.size(); l++)
                if (m.pattern[l] == clip && std::exchange(later, true))
                    m.theta[static_cast<size_t>(m.layer[l].in)] -= std::log(16.0), m.theta[static_cast<size_t>(m.layer[l].out)] += std::log(16.0);
            return m;
        };
        Model model = fresh(shape);

        const Setting& set = plan;
        // the direct fit trains on the whole rendered list, best pieces first (bestPieces): Adam and the polarity draw from it
        std::vector<int> kept(static_cast<size_t>(P));
        std::iota(kept.begin(), kept.end(), 0);
        const int K = static_cast<int>(kept.size());
        log("flatten: kept " + std::to_string(K) + " of " + std::to_string(P));
        Kernel kernel(threads, &cancel, r);
        const auto polarityCheck = [&] {  // poolfit: the mel loss cannot tell an inverted fit
            std::vector<int> pick;
            for (int i = 0; i < K; i += std::max(1, K / 128))
                pick.push_back(kept[static_cast<size_t>(i)]);
            const auto out = kernel.forward(model, pool, pick, pool.length);
            double sum = 0;
            for (size_t i = 0; i < pick.size(); i++) {
                const float* y = pool.target.data() + static_cast<size_t>(pick[i]) * static_cast<size_t>(pool.length);
                for (int t = leadIn; t < pool.length; t++)
                    sum += static_cast<double>(out[i * static_cast<size_t>(pool.length) + static_cast<size_t>(t)]) * y[t];
            }
            if (sum < 0)
                model.polarity = -model.polarity;
        };
        stage("pool view, flatten", 0, 0);

        // directfit.py: L-BFGS untied from the start on the list's best pieces, then Adam on the whole list
        const int directPieces = set.pieces, directIterations = set.iterations;
        // growth only proposes the shape (search then retrain, as DARTS does): its weights go and the found shape fits from the start
        // experiment (keep-grown-2026-12-18): LIVEWDF_LITE_KEEP_GROWN=1 exports the search's weights, =2 fits on from them;
        // 8 and 9 grow from the whole section menu (any type in any biquad layer, frequency and Q trained in the trial), 8 then as 6, 9 refits;
        // 10: that menu with the clip first, drop tests and a noise-and-price stop, then as 6; 11: 10 with the price alone as the bar;
        // 12: 11 with the clip count decided first, one clip against two after the same short fit, on the fold with the amount term on;
        // 13: 12 where a part the drop test took straight out again is not offered again
        const int keepGrown = std::getenv("LIVEWDF_LITE_KEEP_GROWN") ? std::atoi(std::getenv("LIVEWDF_LITE_KEEP_GROWN")) : 0;
        // 14: 13 with the clip amount term as shares of power (shareAmount) and on in every trial, drop test and clip test; 15: 13 with frame skewness in the amount term;
        // 16: 13 with the share between the input's harmonic comb per band in the amount term; 17: 13 with the share a linear map
        // leaves per input level bin; 18: 13 with every offer trained 12 iterations; 19: 13 with the shelves next to the first clip
        // offered as reciprocal pairs across it (equal and opposite gain, same frequency), so a trial can move what reaches the clip
        // and not the linear response; LIVEWDF_LITE_FORCE_PART: the first offer after the clip whose name starts so is taken, then
        // the search stops (selection-regret check)
        const bool fairMenu = keepGrown >= 8, pruned = keepGrown >= 10, clipCount = keepGrown >= 12;
        bool grown = false;
        for (bool search = !plan.start.empty() && pool.fold > 0;; search = false) {
            kernel.setAmount(r.amount);  // the list batch takes its amount weight from the kernel: every pass at the recipe's, scaled once below
            if (!grown)
                model = fresh(shape);
            const bool resplit = grown && keepGrown == 3;  // every clip back to its start, the split scan and table solve fit them again
            if (resplit) {
                const Model start = fresh(shape);
                for (size_t i = 0; i < start.names.size(); i++)
                    if (const auto& [name, at] = start.names[i]; name.starts_with("layers.") && start.pattern[std::stoul(name.substr(7))] == clip) {
                        const int end = i + 1 < start.names.size() ? start.names[i + 1].second : static_cast<int>(start.theta.size());
                        std::copy(start.theta.begin() + at, start.theta.begin() + end, model.theta.begin() + at);
                    }
            }
            std::vector<int> pieces(static_cast<size_t>(std::min(directPieces, K)));
            std::iota(pieces.begin(), pieces.end(), 0);  // the list's best, in list order: an earlier pass left kept in content order
            {
                // the subsets the start, the solve and the polarity take and Adam's draws go by list place: the list's best pieces
                // are put in an order of their content (FNV-1a of knobs and input, never the rendered target: its last bits vary with
                // load), so any order of the same pieces fits alike
                std::vector<std::uint64_t> content(static_cast<size_t>(P), 14695981039346656037ull);
                const size_t length = static_cast<size_t>(pool.length), knobCount = pool.knobs.size();
                for (size_t i = 0; i < static_cast<size_t>(P); i++)
                    for (const auto part : {std::span(pool.positions).subspan(i * knobCount, knobCount), std::span(pool.input).subspan(i * length, length)})
                        for (const auto byte : std::as_bytes(part))
                            content[i] = (content[i] ^ static_cast<std::uint64_t>(byte)) * 1099511628211ull;
                const auto byContent = [&](int a, int b) { return content[static_cast<size_t>(a)] < content[static_cast<size_t>(b)]; };
                std::ranges::sort(pieces, byContent);
                std::ranges::sort(kept, byContent);
                model.tied = false;
            }
            Batch first = kernel.batch(pool, pieces, 2 * chunk, chunk, true);
            // =5: a clip growth never trained keeps bias 0, a knot of its trained table, where the loss has a kink: 0.05 off it, the side
            // the list rows prefer (a fresh table is odd, so its knot at 0 has no kink and a fresh fit leaves 0 freely)
            for (size_t l = 0; grown && keepGrown == 5 && l < model.pattern.size(); l++)
                if (const size_t b = static_cast<size_t>(model.layer[l].bias); model.pattern[l] == clip && model.theta[b] == 0) {
                    double best = INFINITY, chosen = 0;
                    for (const double v : {.05, -.05}) {
                        model.theta[b] = std::atanh(v / 1.5);
                        if (const double loss = kernel.evaluate(model, pool, first, nullptr); loss < best)
                            best = loss, chosen = model.theta[b];
                    }
                    model.theta[b] = chosen;
                    log("clip " + std::to_string(l) + " bias off the knot: " + number(1.5 * std::tanh(chosen)) + ", list loss " + number(best));
                }
            if (kind != Kind::power && !grown) {  // a power amp fits from the fresh model
                const auto seed = [&](Model seeded, const Pool& from, const std::vector<int>& on) {
                    // directfit.py: fastfit.break_symmetry(model, 0), then fastfit.spectral_seed on the picked pieces
                    seeded.tied = false;
                    const double biquads = static_cast<double>(std::count(seeded.pattern.begin(), seeded.pattern.end(), biquad));
                    double nth = 0;
                    for (size_t l = 0; l < seeded.pattern.size(); l++) {
                        const auto& at = seeded.layer[l];
                        if (seeded.pattern[l] == biquad) {
                            for (int sec = 2; sec < sections; sec++)
                                seeded.theta[static_cast<size_t>(at.freq + sec)] += 4 * ((nth + .5) / biquads - .5);
                            nth++;
                        } else if (seeded.pattern[l] == clip)
                            seeded.theta[static_cast<size_t>(at.texture)] = rawBounded(.1, 0, 2);
                    }
                    Stft st(12, 1024, from.length - leadIn);
                    std::vector<int> linear;
                    std::vector<double> response;
                    const auto quiet = [&](const float* a) {
                        const int n = from.length - leadIn;
                        const double mean = std::accumulate(a, a + n, 0.0) / n;
                        return std::sqrt(std::accumulate(a, a + n, 0.0, [&](double sum, float v) { return sum + (v - mean) * (v - mean); }) / (n - 1)) <= 1e-6;
                    };
                    for (const int piece : on) {
                        const size_t at = static_cast<size_t>(piece) * static_cast<size_t>(from.length) + leadIn;
                        double db[seedBands];
                        if (quiet(from.input.data() + at) || quiet(from.target.data() + at))
                            continue;
                        transferDb(st, from.input.data() + at, from.target.data() + at, db);
                        if (std::all_of(db, db + seedBands, [](double v) { return std::isfinite(v); })) {
                            linear.push_back(piece);
                            response.insert(response.end(), db, db + seedBands);
                        }
                    }
                    const Objective seedObjective = [&](const Vec& x, Vec& g) {
                        Model m = seeded;
                        m.theta = x;
                        return seedLoss(m, r, from, linear, response, &g, threads);
                    };
                    const double before = seedLoss(seeded, r, from, linear, response, nullptr, threads);
                    if (defaultFirst) {  // the default's response first; at the default every knob's move is zero, so the knobs keep 0
                        std::vector<int> atDefault;
                        std::vector<double> its;
                        for (int piece = 0; piece < from.pieces() - from.fold; piece++) {  // the whole pool's: the start's pieces hold few
                            const size_t at = static_cast<size_t>(piece) * static_cast<size_t>(from.length) + leadIn;
                            double db[seedBands];
                            if (!atDefaults(from, piece) || quiet(from.input.data() + at) || quiet(from.target.data() + at))
                                continue;
                            transferDb(st, from.input.data() + at, from.target.data() + at, db);
                            if (std::all_of(db, db + seedBands, [](double v) { return std::isfinite(v); }))
                                atDefault.push_back(piece), its.insert(its.end(), db, db + seedBands);
                        }
                        seeded.theta = atDefault.empty() ? seeded.theta : lbfgs([&](const Vec& x, Vec& g) {
                            Model m = seeded;
                            m.theta = x;
                            return seedLoss(m, r, from, atDefault, its, &g, threads);
                        }, seeded.theta, 200, [](int, double, int) {});
                        log("spectral seed on " + std::to_string(atDefault.size()) + " default pieces first");
                    }
                    seeded.theta = lbfgs(seedObjective, seeded.theta, 200, [](int, double, int) {});
                    log("spectral seed dB^2 " + number(before) + " -> " + number(seedLoss(seeded, r, from, linear, response, nullptr, threads)));
                    return seeded;
                };
                double best;
                std::tie(best, model) = measuredStart(pool, pieces, first, kernel, shape, fresh, seed, log);
                stage("spectral seed", 0, 0);
                report("drive start", 5 * unit);
                stage("start grid", 0, best);
                {  // fastfit.fit polarity: the loudest quarter of the pieces, the sign of the correlation peak nearest lag 0 among those near
                   // the strongest, so a low-frequency lobe far out never sets it
                    const auto out = kernel.forward(model, pool, pieces, chunk);
                    std::vector<double> power;
                    for (const int piece : pieces) {
                        const float* y = pool.target.data() + static_cast<size_t>(piece + 1) * static_cast<size_t>(pool.length) - chunk;
                        double sum = 0;
                        for (int t = 0; t < chunk; t++)
                            sum += static_cast<double>(y[t]) * y[t];
                        power.push_back(sum / chunk);
                    }
                    auto sorted = power;
                    std::sort(sorted.begin(), sorted.end());
                    const double at = .75 * static_cast<double>(sorted.size() - 1), frac = at - std::floor(at);
                    const size_t lo = static_cast<size_t>(at);
                    const double quantile = sorted[lo] + (lo + 1 < sorted.size() ? (sorted[lo + 1] - sorted[lo]) * frac : 0);
                    constexpr int window = 128;
                    std::vector<double> cross(2 * window + 1);
                    for (int lag = -window; lag <= window; lag++)
                        for (size_t j = 0; j < pieces.size(); j++) {
                            if (power[j] < quantile)
                                continue;
                            const float* y = pool.target.data() + static_cast<size_t>(pieces[j] + 1) * static_cast<size_t>(pool.length) - chunk;
                            for (int t = window; t < chunk - window; t++)
                                cross[static_cast<size_t>(lag + window)] += static_cast<double>(out[j * chunk + static_cast<size_t>(t - lag)]) * y[t];
                        }
                    const auto size = [&](int i) { return i < 0 || i > 2 * window ? 0 : std::fabs(cross[static_cast<size_t>(i)]); };
                    int peak = static_cast<int>(std::ranges::max_element(cross, {}, [](double v) { return std::fabs(v); }) - cross.begin());
                    const double strongest = size(peak);
                    for (int i = 0; i <= 2 * window; i++)
                        if (size(i) >= .9 * strongest && size(i) >= size(i - 1) && size(i) >= size(i + 1) && std::abs(i - window) < std::abs(peak - window))
                            peak = i;
                    log("polarity: correlation peak " + number(cross[static_cast<size_t>(peak)]) + " at lag " + std::to_string(peak - window));
                    if (cross[static_cast<size_t>(peak)] < 0)
                        model.polarity = -model.polarity;
                }
                stage("polarity", 0, best);
            }

            // A block of parameters solved by one Gauss-Newton step on the per-piece normalised squared error, the columns by finite
            // differences: exact for the last clip's table, where the output is linear in the knots (separable least squares,
            // Golub and Pereyra 1973). A table's curvature penalty is a ridge on its second differences; kept only if the loss drops.
            const auto solve = [&](Model& m, const std::vector<int>& block, double damping, bool table) {
                std::vector<int> on;
                for (size_t i = 0, count = std::min<size_t>(32, pieces.size()); i < count; i++)
                    on.push_back(pieces[i * pieces.size() / count]);
                while (on.size() % lanes)
                    on.push_back(on.back());
                const size_t n = block.size();
                const auto base = kernel.forward(m, pool, on, chunk);
                std::vector<std::vector<float>> column(n);
                for (size_t j = 0; j < n; j++) {
                    Model moved = m;
                    const double step = 1e-2 * std::max(1.0, std::fabs(m.theta[static_cast<size_t>(block[j])]));
                    moved.theta[static_cast<size_t>(block[j])] += step;
                    column[j] = kernel.forward(moved, pool, on, chunk);
                    for (size_t i = 0; i < base.size(); i++)
                        column[j][i] = static_cast<float>((column[j][i] - base[i]) / step);
                }
                std::vector<double> A(n * n), b(n), f(n);
                for (size_t p = 0; p < on.size(); p++) {
                    const float* y = pool.target.data() + static_cast<size_t>(on[p] + 1) * static_cast<size_t>(pool.length) - chunk;
                    double energy = 0;
                    for (int t = 0; t < chunk; t++)
                        energy += static_cast<double>(y[t]) * y[t];
                    const double w = chunk / (energy + 1e-6 * chunk);
                    for (int t = 0; t < chunk; t++) {
                        const size_t at = p * chunk + static_cast<size_t>(t);
                        const double r = y[t] - base[at];
                        for (size_t i = 0; i < n; i++)
                            f[i] = column[i][at];
                        for (size_t i = 0; i < n; i++) {
                            b[i] += w * f[i] * r;
                            for (size_t k = 0; k <= i; k++)
                                A[i * n + k] += w * f[i] * f[k];
                        }
                    }
                }
                double trace = 0;
                for (size_t i = 0; i < n; i++)
                    trace += A[i * n + i];
                const double ridge = m.curvature * trace / static_cast<double>(n);
                for (size_t i = 0; i < n; i++)
                    A[i * n + i] += damping * trace / static_cast<double>(n) + 1e-9 * trace;
                for (size_t j = 1; table && j + 1 < n; j++) {  // the penalty on the second differences of theta + delta
                    const double* v = m.theta.data() + block[j];
                    const double d2 = v[-1] - 2 * v[0] + v[1], c[3] = {1, -2, 1};
                    for (int x = 0; x < 3; x++) {
                        b[j - 1 + static_cast<size_t>(x)] -= ridge * c[x] * d2;
                        for (int y = 0; y <= x; y++)
                            A[(j - 1 + static_cast<size_t>(x)) * n + j - 1 + static_cast<size_t>(y)] += ridge * c[x] * c[y];
                    }
                }
                for (size_t i = 0; i < n; i++) {  // Cholesky, lower triangle in place, then the two triangular solves
                    for (size_t k = 0; k < i; k++) {
                        double sum = A[i * n + k];
                        for (size_t j = 0; j < k; j++)
                            sum -= A[i * n + j] * A[k * n + j];
                        A[i * n + k] = sum / A[k * n + k];
                    }
                    double d = A[i * n + i];
                    for (size_t j = 0; j < i; j++)
                        d -= A[i * n + j] * A[i * n + j];
                    A[i * n + i] = std::sqrt(std::max(d, 1e-12 * trace));
                }
                for (size_t i = 0; i < n; i++) {
                    for (size_t j = 0; j < i; j++)
                        b[i] -= A[i * n + j] * b[j];
                    b[i] /= A[i * n + i];
                }
                for (size_t i = n; i-- > 0;) {
                    for (size_t j = i + 1; j < n; j++)
                        b[i] -= A[j * n + i] * b[j];
                    b[i] /= A[i * n + i];
                }
                Model solved = m;
                for (size_t j = 0; j < n; j++)
                    solved.theta[static_cast<size_t>(block[j])] += b[j];
                const double before = kernel.evaluate(m, pool, first, nullptr), after = kernel.evaluate(solved, pool, first, nullptr);
                if (after < before)
                    m = std::move(solved);
                return std::min(before, after);
            };
            // =6: a clip growth never trained (bias still 0) gets a start scan: 28 fixed points over its drive/output split and bias,
            // each scored forward on the list rows, the best three with their table solved directly, the best of those goes on
            const auto scanClip = [&](size_t l) {
                    const auto at = model.layer[l];
                    const auto scanBegan = Clock::now();
                    struct Candidate {
                        double loss;
                        int db;
                        double bias;
                        Model m;
                    };
                    std::vector<Candidate> scored;
                    for (const int db : {0, 12, 24, 36, 48})
                        for (const double bias : {0.0, .1, -.1, .3, -.3, .9, -.9}) {
                            if (db > 20 * std::log10(driveMax))
                                break;
                            Model m = model;
                            m.theta[static_cast<size_t>(at.in)] += db * std::numbers::ln10 / 20;
                            m.theta[static_cast<size_t>(at.out)] -= db * std::numbers::ln10 / 20;
                            m.theta[static_cast<size_t>(at.bias)] = std::atanh(bias / 1.5);
                            scored.push_back({kernel.evaluate(m, pool, first, nullptr), db, bias, std::move(m)});
                        }
                    std::ranges::sort(scored, {}, &Candidate::loss);
                    std::vector<int> knots(static_cast<size_t>(model.tableN + 1));
                    std::iota(knots.begin(), knots.end(), at.table);
                    double best = INFINITY;
                    for (size_t k = 0; k < 3; k++) {
                        const double loss = solve(scored[k].m, knots, 0, true);
                        log("clip " + std::to_string(l) + " start " + std::to_string(scored[k].db) + " dB bias " + number(scored[k].bias) + ": list loss " +
                            number(scored[k].loss) + ", table solved " + number(loss));
                        if (loss < best)
                            best = loss, model = scored[k].m;
                    }
                    stage("clip start scan", 0, best);
                    log("clip start scan " + number(std::chrono::duration<double>(Clock::now() - scanBegan).count()) + " s");
            };
            for (size_t l = 0; grown && (keepGrown == 6 || keepGrown == 8 || pruned) && model.tableN && l < model.pattern.size(); l++)
                if (model.pattern[l] == clip && model.theta[static_cast<size_t>(model.layer[l].bias)] == 0)
                    scanClip(l);
            for (size_t l = model.pattern.size(); l-- > 0 && model.tableN && (!grown || resplit);)
                if (model.pattern[l] == clip) {
                    std::vector<int> knots(static_cast<size_t>(model.tableN + 1));
                    std::iota(knots.begin(), knots.end(), model.layer[l].table);
                    // the gain before and after the clip is a flat direction the optimiser leaves where the piece order put it, too little
                    // drive plays too little compression: the split on a grid, each judged with its table solved (variable projection),
                    // where the clip dominates the sound
                    const bool scan = pool.category == "overdrive" || pool.category == "fuzz" || pool.category == "high gain";
                    Model scanned = model;
                    double best = INFINITY;
                    for (int db = scan ? -12 : 0; db <= (scan ? 48 : 0); db += 6) {
                        Model m = scanned;
                        m.theta[static_cast<size_t>(m.layer[l].in)] += db * std::numbers::ln10 / 20;
                        m.theta[static_cast<size_t>(m.layer[l].out)] -= db * std::numbers::ln10 / 20;
                        const double loss = solve(m, knots, 0, true);
                        log("clip split " + std::to_string(db) + " dB: list loss " + number(loss));
                        if (loss < best)
                            best = loss, model = std::move(m);
                    }
                    stage("table solve", 0, best);
                    if (!resplit)
                        break;
                }

            constexpr double f = .39;  // it swung from x.1 to x7.5 and fourfold between two copies of one pool: .39 is their median
            if (r.amount > 0) {  // at its own scale the clip-amount term outweighed the waveform tenfold; sized from each start model
                kernel.setAmount(r.amount * f);
                for (double& v : first.amountScale)
                    v *= f;
                log("amount weight " + number(first.amountScale[0]));
            }
            const Objective objective = [&](const Vec& x, Vec& g) {
                model.theta = x;
                return kernel.evaluate(model, pool, first, &g);
            };
            // the first sections low cuts (coupling caps) or low shelves (a tone stack): whichever fits the pieces better after a
            // short L-BFGS from the same start goes on, a low cut's zeros on the unit circle turn the bass by up to half a cycle
            constexpr int trialIterations = 15;
            if (!grown) {
                std::vector<Model> trials;
                std::vector<double> loss;
                for (const bool shelf : {false, true}) {
                    trials.push_back(model);
                    std::swap(model, trials.back());
                    model.shelf = shelf;
                    for (size_t l = 0; shelf && l < model.pattern.size(); l++)  // the shelf starts as a cut where the low cut was
                        if (model.pattern[l] == biquad)
                            model.theta[static_cast<size_t>(model.layer[l].gain)] = rawBounded(-12, -gainSpan, gainSpan);
                    model.theta = lbfgs(objective, model.theta, trialIterations, [](int, double, int) {});
                    loss.push_back(kernel.evaluate(model, pool, first, nullptr));
                    std::swap(model, trials.back());
                }
                model = trials[loss[1] < loss[0]];
                log("first sections " + std::string(model.shelf ? "low_shelf" : "low_cut") + ", trial loss low_cut " + number(loss[0]) + " low_shelf " + number(loss[1]));
            }
            // experiment keep-grown-2026-12-18, LIVEWDF_LITE_GRADCHECK: per loss term and parameter group, the analytic directional derivative
            // along the group's gradient against central differences at steps 1e-2..1e-5 on the L-BFGS rows
            const auto gradCheck = [&](const char* where) {
                static const char* termName[] = {"wave+edge", "level", "dc", "mel", "amount", "bands", "regularisers"};
                std::map<std::string, std::vector<int>> groups;
                for (size_t i = 0; i < model.names.size(); i++) {
                    const auto& name = model.names[i].first;
                    std::string group = "other clip";
                    for (const char* g : {"control.", "clip_bias", "kclip", "clip_table", "biquad_", "eq_mix", "kfir_taps", "fir_taps", "input_gain", "output_gain", "level_mix", "control_mix", "knob_curve"})
                        if (name.find(g) != std::string::npos) {
                            group = g;
                            break;
                        }
                    for (int j = model.names[i].second; j < (i + 1 < model.names.size() ? model.names[i + 1].second : static_cast<int>(model.theta.size())); j++)
                        groups[group].push_back(j);
                }
                for (int k = -1; k < terms; k++) {
                    termMask = k < 0 ? ~0 : 1 << k;
                    Vec g;
                    const double value = kernel.evaluate(model, pool, first, &g);
                    for (const auto& [name, idx] : groups) {
                        double norm = 0;
                        for (const int j : idx)
                            norm += g[static_cast<size_t>(j)] * g[static_cast<size_t>(j)];
                        if (norm == 0)
                            continue;
                        norm = std::sqrt(norm);
                        std::string line = std::string("gradcheck ") + where + " | " + (k < 0 ? "all" : termName[k]) + " " + number(value) + " | " + name + " | analytic " + number(norm) + " | central";
                        for (const double h : {1e-2, 1e-3, 1e-4, 1e-5}) {
                            Model up = model, down = model;
                            for (const int j : idx)
                                up.theta[static_cast<size_t>(j)] += h * g[static_cast<size_t>(j)] / norm, down.theta[static_cast<size_t>(j)] -= h * g[static_cast<size_t>(j)] / norm;
                            line += " " + number((kernel.evaluate(up, pool, first, nullptr) - kernel.evaluate(down, pool, first, nullptr)) / (2 * h));
                        }
                        log(line);
                    }
                }
                termMask = ~0;
            };
            if (grown && std::getenv("LIVEWDF_LITE_GRADCHECK"))
                gradCheck("search end");
            int evaluations = 0, iterationsDone = 0;
            double lbfgsLoss = 0;
            if (defaultFirst && !grown) {  // a quarter of the budget on the default pieces alone, then every row jointly
                std::vector<int> atDefault;
                for (int i = 0; i < pool.pieces() - pool.fold; i++)
                    if (atDefaults(pool, i))
                        atDefault.push_back(i);
                while (!atDefault.empty() && atDefault.size() % lanes)
                    atDefault.push_back(atDefault.back());
                if (!atDefault.empty()) {
                    const Batch defaults = kernel.batch(pool, atDefault, 2 * chunk, chunk, true);
                    model.theta = lbfgs([&](const Vec& x, Vec& g) {
                        Model m = model;
                        m.theta = x;
                        return kernel.evaluate(m, pool, defaults, &g);
                    }, model.theta, directIterations / 4, [](int, double, int) {});
                    iterationsDone = directIterations / 4;
                    log("L-BFGS on " + std::to_string(atDefault.size()) + " default pieces first");
                }
            }
            // =4: a stopped run starts again with its history reset (steepest descent) until the iteration budget is spent
            for (const int budget = (search ? directIterations / 4 : directIterations) - (grown ? 0 : trialIterations);;) {
                const int before = iterationsDone;
                evaluations = 0;
                model.theta = lbfgs(objective, model.theta, budget - iterationsDone, [&](int it, double loss, int evals) {
                    report("L-BFGS", (evals - evaluations) * unit);
                    evaluations = evals;
                    lbfgsLoss = loss;
                    iterationsDone++;
                    log("lbfgs iter " + std::to_string(it) + " loss " + number(loss) + " evals " + std::to_string(evals) + " seconds " +
                        number(std::chrono::duration<double>(Clock::now() - began).count()) + " phase thread-s copy/forward/loss/backward/chain/reduce/amount" +
                        list(7, [](int i) { return number(phaseNs[i] * 1e-9); }));
                });
                if (!grown || keepGrown != 4 || iterationsDone == before || iterationsDone >= budget)
                    break;
                log("lbfgs restart, history reset, after " + std::to_string(iterationsDone) + " iterations");
            }
            if (!grown && !search && std::getenv("LIVEWDF_LITE_GRADCHECK"))
                gradCheck("L-BFGS end");
            if (grown && std::getenv("LIVEWDF_LITE_LBFGS_TRACE")) {  // the largest gradient parts at the end, and the clip amount term's share
                Vec g;
                const double withAmount = kernel.evaluate(model, pool, first, &g);
                kernel.setAmount(0);
                const double without = kernel.evaluate(model, pool, first, nullptr);
                kernel.setAmount(r.amount * f);
                log("lbfgs end: loss " + number(withAmount) + " without the amount term " + number(without));
                std::vector<int> order(g.size());
                std::iota(order.begin(), order.end(), 0);
                std::ranges::partial_sort(order, order.begin() + 6, [&](int a, int b) { return std::fabs(g[a]) > std::fabs(g[b]); });
                for (int k = 0; k < 6; k++) {
                    const int i = order[k];
                    const auto at = std::ranges::upper_bound(model.names, i, {}, [](const auto& n) { return n.second; }) - 1;
                    log("lbfgs end gradient " + at->first + "[" + std::to_string(i - at->second) + "] " + number(g[i]) + " at " + number(model.theta[i]));
                }
            }
            report("L-BFGS", (1.25 * directIterations - evaluations) * unit);
            stage("L-BFGS", static_cast<double>(evaluations) * static_cast<double>(first.pieces.size()) * 2 * chunk, lbfgsLoss);
            polarityCheck();
            for (size_t l = 0; l < model.pattern.size(); l++)
                for (size_t c = 1; model.tied && model.pattern[l] == kfir && c < size_t{1} << kfirKnobs.size(); c++)
                    std::copy_n(model.theta.begin() + model.layer[l].taps, kernelSize, model.theta.begin() + model.layer[l].taps + static_cast<std::ptrdiff_t>(c * kernelSize));
            model.tied = false;

            // growth to the setting's layers and sections: each missing part a candidate switched in neutral (grow), its pull the drop of
            // the fold's loss after a few L-BFGS steps on its own parameters with the rest held, on a subset of the list (GradMax, Evci et
            // al. 2022, ranks by the gradient alone; a Gauss-Newton step on the waveform error raised the loss at a converged fit). The fold
            // is never trained on (forward selection on a held-out set, split by recording): read on the list, the pull bought loud rows
            // with quieter ones (staged-clip-2026-12-14). The strongest part goes in and L-BFGS fits it alone on the list. Every non-biquad
            // layer missing comes in at once (a second clip with the filter after it). Without the clip amount term: its gradient does not
            // match its loss (a step of 1e-4 along the slope raised the loss sevenfold the predicted fall), so line searches fail where it is on.
            if (search) {
                std::vector<int> spread;
                for (size_t k = 0, n = std::min<size_t>(32, pieces.size()); k < n; k++)
                    spread.push_back(pieces[k * pieces.size() / n]);
                while (spread.size() % lanes)
                    spread.push_back(spread.back());
                const Batch subset = kernel.batch(pool, spread, 2 * chunk, chunk, true);
                // the fold's loss counts its default and all-knobs-at-1 rows, each in three input level bands over its range, alike
                std::vector<Batch> fold;
                std::vector<std::pair<double, int>> level[2];
                for (int i = P; i < pool.pieces(); i++) {
                    const float* row = pool.positions.data() + static_cast<size_t>(i) * static_cast<size_t>(nk);
                    bool top = true;
                    for (size_t j = 0; j < static_cast<size_t>(nk); j++)
                        top = top && (knobs[j].isSwitch || row[j] == 1);
                    const float* x = pool.input.data() + static_cast<size_t>(i + 1) * static_cast<size_t>(pool.length) - chunk;
                    level[top].emplace_back(10 * std::log10(std::inner_product(x, x + chunk, x, 0.0) / chunk + 1e-30), i);
                }
                for (auto& rows : level) {
                    std::ranges::sort(rows);
                    std::vector<int> band[3];
                    for (const auto& [db, i] : rows)
                        if (const double hi = rows.back().first, lo = std::max(rows.front().first, hi - 60); db >= lo)
                            band[std::min(2, static_cast<int>(3 * (db - lo) / (hi - lo + 1e-9)))].push_back(i);
                    for (auto& b : band)
                        if (!b.empty()) {
                            std::vector<int> on;
                            for (size_t k = 0, n = std::min<size_t>(32, b.size()); k < n; k++)
                                on.push_back(b[k * b.size() / n]);
                            while (on.size() % lanes)
                                on.push_back(on.back());
                            fold.push_back(kernel.batch(pool, on, 2 * chunk, chunk, true));
                        }
                }
                const auto foldLoss = [&](const Model& m) {
                    double sum = 0;
                    for (const auto& b : fold)
                        sum += kernel.evaluate(m, pool, b, nullptr);
                    return sum / static_cast<double>(fold.size());
                };
                const auto named = [](const Model& m) {
                    std::vector<std::string> layers;
                    for (const int mode : m.pattern)
                        layers.emplace_back(modeName[mode]);
                    return layers;
                };
                struct Part {
                    std::string name;
                    Model m;
                    std::vector<int> block;
                    double cost, drop = 0;
                    std::vector<size_t> added = {};  // a clip part's new layers
                };
                constexpr int growIterations = 40;
                auto floorNames = plan.floor;  // main's row of the category: growth does not stop below its cost
                std::ranges::replace(floorNames, std::string("kfir"), std::string(kfirKnobs.empty() ? "fir" : "kfir"));
                Model low = fresh(floorNames.empty() ? shape : floorNames);
                for (size_t l = 0, k = 0; l < low.pattern.size() && !plan.floorSections.empty(); l++)
                    if (low.pattern[l] == biquad)
                        low.sectionCount[l] = plan.floorSections[std::min(k++, plan.floorSections.size() - 1)];
                const double floor = pedalSlots(low);
                const double trialAmount = shareAmount || keepGrown == 21 ? r.amount * f : 0;
                kernel.setAmount(trialAmount);
                double base = 1;
                const auto pulled = [&](Model m, const std::vector<int>& block, const Batch& on, int iterations) {
                    const double scale = 1e3 / base;  // lbfgs stops on a slope below 1e-9, which a converged fit's is
                    Vec x;
                    for (const int k : block)
                        x.push_back(m.theta[static_cast<size_t>(k)]);
                    x = lbfgs([&](const Vec& v, Vec& g) {
                        for (size_t i = 0; i < block.size(); i++)
                            m.theta[static_cast<size_t>(block[i])] = v[i];
                        Vec all;
                        const double l = kernel.evaluate(m, pool, on, &all);
                        g.clear();
                        for (const int k : block)
                            g.push_back(all[static_cast<size_t>(k)] * scale);
                        return l * scale;
                    }, x, iterations, [](int, double, int) {});
                    for (size_t i = 0; i < block.size(); i++)
                        m.theta[static_cast<size_t>(block[i])] = x[i];
                    return m;
                };
                const auto everything = [](const Model& m) {
                    std::vector<int> all(m.theta.size());
                    std::iota(all.begin(), all.end(), 0);
                    return all;
                };
                // =10: a part stays only if its fold drop beats the noise, 1.8 % (jcm800-pre's fixed fit on two pools 1e-6 apart), and its
                // price, the stop share per section's pedal slots; the same bar keeps every part already in (drop test)
                const double noise = keepGrown == 10 ? .018 : 0, perSlot = plan.growStop / (slotsBiquad[2] - slotsBiquad[1]);
                const auto keep = [&](double slots) { return std::max(noise, perSlot * slots); };
                bool clipFirst = pruned, forcedDone = false;
                const char* forced = std::getenv("LIVEWDF_LITE_FORCE_PART");
                std::vector<size_t> clipLayers;  // the grown clip and the layers that came with it
                std::set<std::string> refused;
                const auto without = [&](const Model& m, size_t l, int t) {  // section t of layer l gone, the rest move up
                    Model w = m;
                    for (int s = static_cast<int>(w.places[l].size()); s < w.sectionCount[l]; s++)
                        w.places[l].push_back(slot(m, l, s));
                    w.places[l].erase(w.places[l].begin() + t);
                    const auto& c = w.layer[l];
                    const auto th = [](const Model& x, int i) { return x.theta[static_cast<size_t>(i)]; };
                    for (int s = t; s < sections; s++) {
                        const bool last = s + 1 == sections;
                        for (const int i : {c.freq, c.gain, c.q})
                            w.theta[static_cast<size_t>(i + s)] = last ? i == c.gain ? rawBounded(0, -gainSpan, gainSpan) : th(m, i + s) : th(m, i + s + 1);
                        for (int j = 0; j < 2 * nk; j++)
                            w.theta[static_cast<size_t>(c.eq + s * 2 * nk + j)] = last ? 0 : th(m, c.eq + (s + 1) * 2 * nk + j);
                    }
                    w.sectionCount[l]--;
                    return w;
                };
                const auto shrink = [&](const Model& m, const std::vector<size_t>& cut) {  // grow()'s inverse: m without the cut layers
                    std::vector<std::string> names;
                    std::vector<size_t> from;
                    for (size_t l = 0; l < m.pattern.size(); l++)
                        if (std::ranges::find(cut, l) == cut.end())
                            names.emplace_back(modeName[m.pattern[l]]), from.push_back(l);
                    Model s = fresh(names);
                    for (size_t i = 0; i < s.names.size(); i++) {
                        const auto& [name, at] = s.names[i];
                        const int end = i + 1 < s.names.size() ? s.names[i + 1].second : static_cast<int>(s.theta.size());
                        const size_t dot = name.find('.', 7);
                        const std::string mapped = name.starts_with("layers.") ? "layers." + std::to_string(from[std::stoul(name.substr(7, dot - 7))]) + name.substr(dot) : name;
                        const int source = std::ranges::find(m.names, mapped, &std::pair<std::string, int>::first)->second;
                        std::copy_n(m.theta.begin() + source, end - at, s.theta.begin() + at);
                    }
                    for (size_t l = 0; l < from.size(); l++)
                        if (m.pattern[from[l]] == biquad) {
                            s.sectionCount[l] = m.sectionCount[from[l]], s.places[l] = m.places[from[l]];
                            for (int k = static_cast<int>(s.places[l].size()); k < s.sectionCount[l]; k++)
                                s.places[l].push_back(slot(m, from[l], k));
                        }
                    s.tapCount = m.tapCount, s.polarity = m.polarity, s.shelf = m.shelf, s.tied = m.tied;
                    s.eqLayer = m.eqLayer < 0 ? -1 : static_cast<int>(std::ranges::find(from, static_cast<size_t>(m.eqLayer)) - from.begin());
                    return s;
                };
                // drop test: each section, and the grown clip, taken out and scored forward on the fold; the cheapest under the bar goes,
                // the rest retrain briefly on the list (on the 32-piece subset the knob gains of corners it lacks ran off), until none is under it
                const auto dropTest = [&] {
                    for (;;) {
                        const double fb = foldLoss(model), slots = pedalSlots(model);
                        double least = INFINITY;
                        Model cut = model;
                        std::string what;
                        const auto consider = [&](Model m, const std::string& name) {
                            const double rise = foldLoss(m) - fb;
                            if (rise < keep(slots - pedalSlots(m)) * fb && rise < least)
                                least = rise, cut = std::move(m), what = name;
                        };
                        for (size_t l = 0; l < model.pattern.size(); l++)
                            for (int t = 0; model.pattern[l] == biquad && model.sectionCount[l] > 1 && t < model.sectionCount[l]; t++)
                                consider(without(model, l, t), "layer " + std::to_string(l) + " " + sectionType[static_cast<int>(sectionShape(slot(model, l, t), model.shelf))] + " " + std::to_string(t));
                        if (!clipLayers.empty())
                            consider(shrink(model, clipLayers), "clip");
                        if (what.empty())
                            return;
                        log("drop " + what + ": fold loss rise " + number(least / fb) + " of the fold loss");
                        if (what == "clip")
                            clipLayers.clear();
                        const auto all = everything(cut);
                        model = pulled(std::move(cut), all, first, 10);
                        stage(("dropped " + what).c_str(), 0, foldLoss(model));
                    }
                };
                for (int step = 0; !pruned || step < 40; step++) {
                    const auto layers = named(model);
                    const size_t firstClip = static_cast<size_t>(std::ranges::find(model.pattern, clip) - model.pattern.begin());
                    const auto shaped = [&](const std::vector<std::string>& names) {  // model's sections and taps on new layers
                        Model big = fresh(names);
                        for (size_t l = 0, b = 0; l < model.pattern.size(); l++, b++)
                            if (model.pattern[l] == biquad) {
                                while (big.pattern[b] != biquad)
                                    b++;
                                big.sectionCount[b] = model.sectionCount[l], big.slotFrom[b] = model.slotFrom[l], big.places[b] = model.places[l];
                            }
                        big.tapCount = model.tapCount;
                        return big;
                    };
                    std::vector<Part> parts;
                    int before = -1, after = -1, kBefore = 0, kAfter = 0;  // the biquad layers either side of the first clip, and their ordinal
                    for (size_t l = 0, k = 0; l < model.pattern.size(); l++)
                        if (model.pattern[l] == biquad) {
                            if (l < firstClip)
                                before = static_cast<int>(l), kBefore = static_cast<int>(k);
                            else if (after < 0)
                                after = static_cast<int>(l), kAfter = static_cast<int>(k);
                            k++;
                        }
                    const bool paired = (keepGrown == 19 || keepGrown == 49) && before >= 0 && after >= 0;
                    for (size_t l = 0, k = 0; l < model.pattern.size(); l++) {
                        if (model.pattern[l] != biquad)
                            continue;
                        Model big = shaped(layers);
                        const int n = ++big.sectionCount[l];
                        int t = n - 1;  // the new one, before a high shelf on the old menu
                        std::vector<std::pair<int, int>> menu;  // slot, start frequencies spread over its range (0: the old three)
                        if (fairMenu) {
                            for (int s = static_cast<int>(big.places[l].size()); s < n - 1; s++)
                                big.places[l].push_back(slot(model, l, s));
                            menu = {{lowCutSlot, 2 - pruned}, {1, 2 - pruned}, {3, 3 - 2 * pruned}, {sections, 2 - pruned}};
                            if (paired && (static_cast<int>(l) == before || static_cast<int>(l) == after))
                                menu = {{lowCutSlot, 1}, {3, 1}};
                        } else {
                            t -= slot(big, l, n - 1) == sections;
                            if (t + big.slotFrom[l] == 0)
                                big.slotFrom[l] = 2;
                            menu = {{slot(big, l, t), 0}};
                        }
                        if (k >= plan.sections.size() || n > plan.sections[k++] || n > sections || (!fairMenu && t + big.slotFrom[l] >= sections))
                            continue;
                        for (const auto& [at, starts] : menu) {
                            Model typed = big;
                            if (fairMenu)
                                typed.places[l].push_back(at);
                            const Model neutral = grow(model, typed);
                            const double lo = sectionLo[at], top = sectionTop(at, neutral.shelf);
                            // 1 dB off neutral: at 0 dB a section's frequency and Q have no gradient, so a short trial measured only its reach
                            for (int i = 0; i < (starts ? starts : 3); i++) {
                                const double hz = starts ? lo * std::pow(top / lo, (i + .5) / starts) : std::clamp(80 * std::pow(75.0, i / 2.0), lo, top);
                                Part p{std::string(l < firstClip ? "before " : "after ") + sectionType[static_cast<int>(sectionShape(at, neutral.shelf))] + " " +
                                           std::to_string(std::lround(hz)) + " Hz", neutral, {}, 0};
                                const auto& c = p.m.layer[l];
                                p.m.theta[static_cast<size_t>(c.freq + t)] = rawBounded(std::log(hz / lo) / std::log(top / lo), 0, 1);
                                p.m.theta[static_cast<size_t>(c.q + t)] = rawBounded(1, qFloor, 4);
                                p.m.theta[static_cast<size_t>(c.gain + t)] = rawBounded(1, -gainSpan, gainSpan);
                                p.block.push_back(c.gain + t);
                                for (int j = 0; j < nk; j++)
                                    p.block.push_back(c.eq + t * 2 * nk + j);
                                if (fairMenu)
                                    p.block.insert(p.block.end(), {c.freq + t, c.q + t});
                                parts.push_back(std::move(p));
                            }
                        }
                    }
                    for (const int at : {1, sections})
                        for (const double sign : {1.0, -1.0}) {
                            if (!paired)
                                break;
                            Model big = shaped(layers);
                            bool fits = true;
                            int t[2];
                            for (int i = 0; i < 2; i++) {
                                const size_t l = static_cast<size_t>(i ? after : before);
                                const int n = ++big.sectionCount[l], k = i ? kAfter : kBefore;
                                fits = fits && k < static_cast<int>(plan.sections.size()) && n <= plan.sections[static_cast<size_t>(k)] && n <= sections;
                                for (int s = static_cast<int>(big.places[l].size()); s < n - 1; s++)
                                    big.places[l].push_back(slot(model, l, s));
                                big.places[l].push_back(at);
                                t[i] = n - 1;
                            }
                            if (!fits)
                                continue;
                            const Model neutral = grow(model, big);
                            const double lo = sectionLo[at], top = sectionTop(at, neutral.shelf), hz = std::sqrt(lo * top);
                            Part p{std::string("pair ") + sectionType[static_cast<int>(sectionShape(at, neutral.shelf))] + " " + std::to_string(std::lround(hz)) +
                                       " Hz " + (sign > 0 ? "boost" : "cut") + " before", neutral, {}, 0};
                            for (int i = 0; i < 2; i++) {
                                const auto& c = p.m.layer[static_cast<size_t>(i ? after : before)];
                                p.m.theta[static_cast<size_t>(c.freq + t[i])] = rawBounded(std::log(hz / lo) / std::log(top / lo), 0, 1);
                                p.m.theta[static_cast<size_t>(c.q + t[i])] = rawBounded(1, qFloor, 4);
                                p.m.theta[static_cast<size_t>(c.gain + t[i])] = rawBounded(i ? -6 * sign : 6 * sign, -gainSpan, gainSpan);
                                p.block.insert(p.block.end(), {c.gain + t[i], c.freq + t[i], c.q + t[i]});
                                for (int j = 0; j < nk; j++)
                                    p.block.push_back(c.eq + t[i] * 2 * nk + j);
                            }
                            parts.push_back(std::move(p));
                        }
                    std::vector<std::string> next;
                    for (size_t i = 0, l = 0; i < target.size(); i++)
                        if (l < layers.size() && target[i] == layers[l])
                            next.push_back(target[i]), l++;
                        else if (target[i] != "biquad")
                            next.push_back(target[i]);
                    // the identity clip at drive 1 holds the signal inside the knots round silence, where the knots' slope is all it can
                    // change: the drive and the level after it split on a grid as the table solve's scan does
                    for (const double drive : {1.0, 4.0, 16.0, 0.0}) {  // 0: =34's full-wave rectifier, the table started at |u| / (1 + |u|)
                        if (next.size() == layers.size() || (!drive && !rectOffer))
                            break;
                        Part p{"clip", grow(model, shaped(next)), {}, 0};
                        for (size_t b = 0, l = 0; b < next.size(); b++)
                            if (l < layers.size() && next[b] == layers[l])
                                l++;
                            else if (p.added.push_back(b); next[b] != "clip")
                                p.name += "+" + next[b];
                            else if (p.block.empty()) {
                                const auto& c = p.m.layer[b];
                                p.m.theta[static_cast<size_t>(c.in)] = unclamped(std::log(drive ? drive : 4), std::log(.1), std::log(driveMax));
                                p.m.theta[static_cast<size_t>(c.out)] = unclamped(-std::log(drive ? drive : 4), std::log(1e-3), std::log(1e3));
                                for (int j = 0; j <= model.tableN; j++) {
                                    p.block.push_back(c.table + j);
                                    if (!drive)
                                        p.m.theta[static_cast<size_t>(c.table + j)] = std::fabs(p.m.theta[static_cast<size_t>(c.table + j)]);
                                }
                            }
                        p.name += drive ? " drive " + number(drive) : std::string(" rectifier");
                        parts.push_back(std::move(p));
                    }
                    std::erase_if(parts, [&](const Part& p) { return pedalSlots(p.m) > maxSlots || refused.contains(p.name); });
                    for (auto& p : parts)
                        p.cost = pedalSlots(p.m) - pedalSlots(model);
                    if (parts.empty()) {
                        log("grow stop: ceiling");
                        break;
                    }
                    base = kernel.evaluate(model, pool, subset, nullptr);
                    const double foldBase = foldLoss(model);
                    const bool force = std::exchange(clipFirst, false) && std::ranges::any_of(parts, [](const Part& p) { return !p.added.empty(); });
                    if (!force && clipLayers.empty() && clipCount)
                        std::erase_if(parts, [](const Part& p) { return !p.added.empty(); });
                    if (force) {  // the first clip offer (drive 1) goes in untried: the start scan places it
                        std::erase_if(parts, [](const Part& p) { return p.added.empty(); });
                        parts.erase(parts.begin() + 1, parts.end());
                        parts[0].drop = INFINITY;
                    } else if (keepGrown == 18) {
                        for (auto& p : parts)
                            p.drop = foldBase - foldLoss(p.m = pulled(p.m, p.block, subset, 12));
                    } else if (pruned) {  // 4 iterations each, the best three on the subset 8 more and onto the fold
                        for (auto& p : parts)
                            p.m = pulled(p.m, p.block, subset, 4), p.drop = -kernel.evaluate(p.m, pool, subset, nullptr);
                        std::ranges::sort(parts, std::ranges::greater{}, &Part::drop);
                        for (size_t i = 0; forced && i < parts.size(); i++)
                            log("trial rank " + std::to_string(i) + " " + parts[i].name);
                        for (size_t i = 0; i < parts.size(); i++)
                            parts[i].drop = i < 3 ? foldBase - foldLoss(parts[i].m = pulled(parts[i].m, parts[i].block, subset, 8)) : -INFINITY;
                    } else
                        for (auto& p : parts)
                            p.drop = foldBase - foldLoss(pulled(p.m, p.block, subset, fairMenu ? 12 : 4));
                    for (const auto& p : parts)
                        log("pull " + p.name + ": slots " + number(p.cost) + " fold drop " + number(p.drop) + " per slot " + number(p.drop / p.cost));
                    stage("pull", 0, foldBase);
                    const Part* best = nullptr;
                    const bool forcing = forced && !force;
                    for (const auto& p : parts)
                        if (forcing ? p.name.starts_with(forced) : pruned ? (force || p.drop > keep(p.cost) * foldBase) && (!best || p.drop / p.cost > best->drop / best->cost) : !best || p.drop > best->drop)
                            best = &p;
                    if (!best || (!pruned && best->drop <= plan.growStop * foldBase && pedalSlots(model) >= floor)) {
                        log(best ? "grow stop: " + best->name + " fold drop " + number(best->drop / foldBase) + " of the fold loss" : std::string("grow stop: no part beats the noise and its price"));
                        break;
                    }
                    kernel.setAmount(r.amount * f);
                    log("grow " + best->name + ": list loss " + number(kernel.evaluate(model, pool, first, nullptr)) + " -> " + number(kernel.evaluate(best->m, pool, first, nullptr)));
                    kernel.setAmount(trialAmount);
                    const std::string name = "grown " + best->name;
                    const Model prior = model;
                    model = force ? best->m : pulled(best->m, best->block, first, growIterations);
                    stage(name.c_str(), 0, kernel.evaluate(model, pool, first, nullptr));
                    if ((forcedDone = forcing))
                        break;
                    if (pruned && !best->added.empty()) {
                        clipLayers = best->added;
                        for (const size_t l : clipLayers)
                            if (model.pattern[l] == clip)
                                scanClip(l);
                        const Model one = clipCount ? pulled(prior, everything(prior), first, 20) : prior;
                        model = pulled(model, everything(model), first, 20);
                        if (clipCount) {
                            kernel.setAmount(r.amount * f);
                            const double withOne = foldLoss(one), withTwo = foldLoss(model);
                            kernel.setAmount(trialAmount);
                            log("clip count: fold loss with the amount term, one clip " + number(withOne) + " two " + number(withTwo));
                            if (withOne <= withTwo)
                                model = one, clipLayers.clear();
                        }
                    }
                    if (pruned)
                        dropTest();
                    if (keepGrown >= 13 && model.pattern == prior.pattern && model.sectionCount == prior.sectionCount)
                        refused.insert(best->name);
                }
                if (pruned && !forcedDone)
                    dropTest();
                kernel.setAmount(r.amount * f);
                shape = named(model);
                counts.clear(), plan.slotFrom.clear();
                for (size_t l = 0; l < model.pattern.size(); l++)
                    if (model.pattern[l] == biquad)
                        counts.push_back(model.sectionCount[l]), plan.slotFrom.push_back(model.slotFrom[l]), places.push_back(model.places[l]);
                plan.taps = model.tapCount;
                if (keepGrown == 7)  // control: the refit starts from main's row for the shape (its sections, default slots), not the grown model's
                    counts = plan.floorSections, plan.slotFrom.clear();
                log("search found " + list(static_cast<int>(shape.size()), [&](int i) { return shape[static_cast<size_t>(i)]; }) + " sections " +
                    list(static_cast<int>(counts.size()), [&](int i) { return std::to_string(counts[static_cast<size_t>(i)]); }) + " in " +
                    number(std::chrono::duration<double>(Clock::now() - began).count()) + " s");
            }
            if (!search)
                break;
            grown = keepGrown > 0 && keepGrown != 7 && keepGrown != 9;
            if (keepGrown == 1)
                break;
        }

        // poolfit ADAM_STEPS: a fresh random batch every step (torch.randint, seed 7), cosine rate down to 5 %
        std::mt19937 generator(7);
        double adamLoss = 0, batchSeconds = 0;
        std::map<int, Target> prepared;  // a short list's targets, each piece prepared once
        const int length = std::min(set.length, pool.length), batchSize = set.batch;
        const auto firstPass = randperm(K, 7);  // every piece once before the random draws, so each knob corner trains
        adam(model.theta, keepGrown == 1 && grown ? 0 : set.adam, r.rate, [&](int step, Vec& g) {
            std::vector<int> pick;
            for (int i = 0, at = step * batchSize; i < batchSize; i++, at++)
                pick.push_back(kept[at < K ? static_cast<std::uint32_t>(firstPass[static_cast<size_t>(at)]) : generator() % static_cast<std::uint32_t>(K)]);
            const auto batchBegan = Clock::now();
            const Batch batch = kernel.batch(pool, pick, length, leadIn, true, K <= 512 ? &prepared : nullptr);
            batchSeconds += std::chrono::duration<double>(Clock::now() - batchBegan).count();
            adamLoss = kernel.evaluate(model, pool, batch, &g);
            log("adam step " + std::to_string(step) + " loss " + number(adamLoss));
            report("Adam", static_cast<double>(batchSize) * length);
        });
        log("Adam batch targets " + number(batchSeconds) + " s");
        stage("Adam", static_cast<double>(set.adam) * batchSize * length, adamLoss);

        // the last knot of each knob's curve and, in the same solve, the knob pairs, on every row: the average over the panel left the
        // ends far off (clean-family, +19 dB at full Volume), a knot solved alone moved every corner too far for pairs fitted after it
        // to bring back, and pairs solved on the corner rows alone traded the level before a clip against the level after it
        std::vector<int> edges;
        std::vector<size_t> knots;
        for (int j = 0; set.edges && j < nk; j++) {
            const size_t before = edges.size();
            for (int i = 0; i < P; i++) {
                const float* row = pool.positions.data() + static_cast<size_t>(i) * static_cast<size_t>(nk);
                bool alone = row[j] == 1;
                for (int o = 0; alone && o < nk; o++)
                    alone = o == j || row[o] == static_cast<float>(knobs[static_cast<size_t>(o)].defaultValue);
                if (alone)
                    edges.push_back(i);
            }
            if (edges.size() > before && !fewKnots)
                knots.push_back(static_cast<size_t>(model.curve + (j + 1) * model.curvePoints - 1));
        }
        model.knobPairs = plan.edges > 0;
        for (const auto& at : model.layer)
            for (int p = nk; model.knobPairs && at.level >= 0 && p < nk * (nk + 1) / 2; p++)
                knots.push_back(static_cast<size_t>(at.level + p));
        if (!knots.empty()) {
            std::vector<int> rows(kept);
            while (rows.size() % lanes)
                rows.push_back(rows.back());
            const Batch batch = kernel.batch(pool, rows, length, leadIn, true);
            Vec x;
            for (const size_t k : knots)
                x.push_back(model.theta[k]);
            double edgeLoss = 0;
            x = lbfgs([&](const Vec& v, Vec& g) {
                for (size_t i = 0; i < knots.size(); i++)
                    model.theta[knots[i]] = v[i];
                Vec all;
                edgeLoss = kernel.evaluate(model, pool, batch, &all);
                g.resize(knots.size());
                for (size_t i = 0; i < knots.size(); i++)
                    g[i] = all[knots[i]];
                return edgeLoss;
            }, x, keepGrown == 1 && grown ? 0 : 20, [](int, double, int) {});
            for (size_t i = 0; i < knots.size(); i++)
                model.theta[knots[i]] = x[i];
            stage("last knots", 0, edgeLoss);
        }
        polarityCheck();

        log("pedal slots " + number(pedalSlots(model)));
        result.profileJson = model.profileJson(pool.fullScaleVolts);
        result.outcome = Result::Outcome::ok;
        stage("export", 0, 0);
        return result;
    } catch (const Cancelled&) {
        result.outcome = Result::Outcome::cancelled;
        return result;
    }
}

}
