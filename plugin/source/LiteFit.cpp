// The gain kinds' and the power amp's model and loss on LiteFitCore.h's driver. fit-tools/autolite.py's recipes ported from their
// fitters: drive and eq from loss-balance-grid-2026-12-03/fitter/iir, preamp from preamp-K-grid-2026-12-03/fitter (17-point
// curves, knob warp, level knobs fading out), power from fit-records-2026-12-03/autofit/iir finetune.py (from the shipped profile,
// band loss, FIR late-tap penalty). fastfit.py's model and objective, poolfit.py's stages: pool view and flatten, drive_start,
// polarity, prune masks, then L-BFGS and Adam as the setting says.
// The gradient is hand-written: pieces sit in the lanes of a 4-wide vector, one thread runs a pack of four through the
// forward pass (every intermediate kept, float like the fitter), the loss and its gradient, then the reverse-time adjoints.
// Random draws use torch's CPU generator (mt19937), so a fit picks the pieces and batches the reference picks.
// The recipe's symmetry break is not here: drive_start replaces the model it touched, so it never reaches the fit.
#include "LiteFitCore.h"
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
#include <regex>
#include <span>
#if defined(LITEFIT_LANES) && defined(LIVEWDF_HAS_AVX2_KERNELS)
#include <immintrin.h>
// AVX2 on the lane kernels only: library code they instantiate and implicit members stay baseline, so the copies the linker
// shares between this object and LiteFit.cpp's never need AVX2 (a file-wide -mavx2 or target pragma leaked into them)
#define LITEFIT_HOT __attribute__((target("avx2,fma")))
#else
#define LITEFIT_HOT
#endif

namespace livewdf::litefit {
namespace {

constexpr double lowVolumeWeight = .05, wMse = .2, wEdge = .04, wMel = .05, satWave = 2, satEdge = 4, satThr = 1.5, satSoft = .25, wLevel = .002,
                 wDc = 1, wLateTap = .005, wAmount = .01, melKnee = .1;
constexpr int chunk = 8192, kernelSize = 32, sections = 5, signals = 3, mels = 256, bandCount = 5;
constexpr int maxKnobs = 12, maxCorners = 8, maxCurve = 17, clipValues = 12 + 5 * (signals + maxKnobs), maxLayers = 7;
constexpr double tableRange = 4;  // the table clip's knots span [-range, range], linear between them and past the ends
constexpr int kneeAt = clipValues - 1;  // the clip's knee exponent n: x (1 + |x|^n)^(-1/n), 1 the rational curve
#if defined(LITEFIT_LANES)
constexpr int lanes = 8;  // a ymm register, two NEON registers
#else
constexpr int lanes = 4;
#endif
constexpr double sampleRate = 48000, ln10 = 2.302585092994046, pi = 3.14159265358979323846;
enum Mode { biquad, clip, kfir, fir, rect };
constexpr const char* modeName[] = {"biquad", "clip", "kfir", "fir", "rect"};
constexpr double sectionLo[] = {20, 40, 150, 150, 150}, sectionHi[] = {120, 1200, 6000, 20000, 20000};
constexpr double sectionFreq[] = {35, 180, 250, 500, 900}, sectionQ[] = {.707, .75, .9, .9, .9};
constexpr int sectionKind[] = {0, 1, 2, 2, 2};
constexpr const char* sectionType[] = {"low_cut", "low_shelf", "peak"};
double sectionTop(int s, bool shelf) { return s == 0 && shelf ? sectionHi[1] : sectionHi[s]; }
constexpr double bandEdges[] = {0, 300, 2000, 6000, 12000, 24000};

// autolite RECIPE per kind with the fitter defaults it leaves in place (lbfgsPieces 0: the power amp, which continues its shipped profile)
struct Recipe {
    int lbfgsPieces, lbfgsIterations, curvePoints, eqLayer;
    double esr, balanceFloor, bands, rate;
    bool waveLog, lowVolume;
    double amount;  // the clip amount term's weight (fastfit LOSS_CLIPAMT)
};
Recipe recipe(Kind kind) {
    return kind == Kind::preamp ? Recipe{512, 100, 17, 2, 1, 1e-6, 0, .01, true, true, wAmount}
        : kind == Kind::power   ? Recipe{0, 0, 5, -1, .03, .003, 1e-4, .003, false, false, 0}
                                : Recipe{256, 50, 9, 5, 1, 1e-6, 0, .01, true, true, wAmount};
}

struct Cancelled {};

double sigmoid(double z) { return 1 / (1 + std::exp(-z)); }
double bounded(double r, double lo, double hi) { return lo + (hi - lo) * sigmoid(r); }
double boundedSlope(double r, double lo, double hi) { const double s = sigmoid(r); return (hi - lo) * s * (1 - s); }
// r inside [lo, hi] to within e^-4 of a log unit, smooth past the bounds where a clamp has no gradient; slope: its derivative
double softClamp(double r, double lo, double hi, double& slope) {
    const auto softplus = [](double z) { return std::max(z, 0.0) + std::log1p(std::exp(-std::fabs(z))); };
    slope = sigmoid(4 * (r - lo)) - sigmoid(4 * (r - hi));
    return lo + (softplus(4 * (r - lo)) - softplus(4 * (r - hi))) / 4;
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
D5 dexp(const D5& a) { const double e = std::exp(a.v); return chain(a, e, e); }
D5 dsig(const D5& a) { const double s = sigmoid(a.v); return chain(a, s, s * (1 - s)); }
D5 dcos(const D5& a) { return chain(a, std::cos(a.v), -std::sin(a.v)); }
D5 dsin(const D5& a) { return chain(a, std::sin(a.v), std::cos(a.v)); }
D5 dsqrt(const D5& a) { const double s = std::sqrt(a.v); return chain(a, s, .5 / s); }
D5 dclamp(const D5& a, double lo, double hi) { return a.v < lo ? D5(lo) : a.v > hi ? D5(hi) : a; }

// fastfit.group_coefficients for one section: (b0, b1, b2, a1, a2) and their derivatives by (freq, gain, q raw, knob
// octave move, knob dB move)
void sectionCoefficients(int s, bool shelf, double fr, double gr, double qr, double mf, double mg, double c[5], double dc[5][5]) {
    const D5 F = var(fr, 0), G = var(gr, 1), Q = var(qr, 2), MF = var(mf, 3), MG = var(mg, 4);
    const double lo = sectionLo[s], hi = sectionTop(s, shelf);
    const int kind = s == 0 && shelf ? 1 : sectionKind[s];
    D5 f = dexp(D5(std::log(lo)) + D5(std::log(hi) - std::log(lo)) * dsig(F));
    f = dclamp(f * dexp(MF * D5(std::log(2.0))), lo, hi);
    const D5 g = dclamp(D5(-18.0) + D5(36.0) * dsig(G) + MG * D5(6.0), -30, 30);
    const D5 q = dclamp(D5(.3) + D5(3.7) * dsig(Q), 1e-3, 1e30);
    const D5 w0 = D5(2 * pi / sampleRate) * f, cw = dcos(w0), sw = dsin(w0), alpha = sw / (D5(2.0) * q);
    const D5 A = dexp(g * D5(ln10 / 40.0)), one(1.0), two(2.0);
    D5 b0, b1, b2, a0, a1, a2;
    if (kind == 0) {
        b0 = (one + cw) * D5(.5); b1 = D5(0) - (one + cw); b2 = b0; a0 = one + alpha; a1 = D5(-2.0) * cw; a2 = one - alpha;
    } else if (kind == 1) {
        const D5 sq = two * dsqrt(A) * alpha;
        b0 = A * ((A + one) - (A - one) * cw + sq); b1 = two * A * ((A - one) - (A + one) * cw); b2 = A * ((A + one) - (A - one) * cw - sq);
        a0 = (A + one) + (A - one) * cw + sq; a1 = D5(-2.0) * ((A - one) + (A + one) * cw); a2 = (A + one) + (A - one) * cw - sq;
    } else {
        b0 = one + alpha * A; b1 = D5(-2.0) * cw; b2 = one - alpha * A; a0 = one + alpha / A; a1 = D5(-2.0) * cw; a2 = one - alpha / A;
    }
    const D5 out[5] = {b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0};
    for (int i = 0; i < 5; i++) {
        c[i] = out[i].v;
        for (int j = 0; j < 5; j++) dc[i][j] = out[i].d[j];
    }
}

// ---------------------------------------------------------------- four pieces side by side
#if defined(LITEFIT_LANES)
// eight float lanes per V in the lanes build: GCC and Clang left the lane loops below mostly scalar
typedef float Lanes __attribute__((vector_size(lanes * sizeof(float))));
typedef int LaneBits __attribute__((vector_size(lanes * sizeof(float))));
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
LITEFIT_HOT inline V atLeast(V x, double lo) { return {x.a > static_cast<float>(lo) ? x.a : Lanes{} + static_cast<float>(lo)}; }
LITEFIT_HOT inline V above(V x, double edge, V g) { return {x.a > static_cast<float>(edge) ? g.a : Lanes{}}; }
#if defined(LIVEWDF_HAS_AVX2_KERNELS)
LITEFIT_HOT inline V root(V x) { return {_mm256_sqrt_ps(x.a)}; }
#else
inline V root(V x) { for (int i = 0; i < lanes; i++) x.a[i] = std::sqrt(x.a[i]); return x; }
#endif
LITEFIT_HOT inline V expv(V x) {  // |rel err| < 2e-7 on [-87, 87]
    const Lanes c = x.a < -87.f ? Lanes{} - 87.f : x.a > 87.f ? Lanes{} + 87.f : x.a, magic = Lanes{} + 12582912.f;
    const Lanes t = c * 1.44269504f + magic, n = t - magic, r = c - n * .693359375f + n * 2.12194440e-4f;
    Lanes p = Lanes{} + 1.f / 5040;
    for (const float k : {1.f / 720, 1.f / 120, 1.f / 24, 1.f / 6, .5f, 1.f, 1.f})
        p = p * r + k;
    return {p * reinterpret_cast<Lanes>((reinterpret_cast<LaneBits>(t) + 127) << 23)};
}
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
inline V atLeast(V x, double lo) { for (auto& v : x.a) v = v > lo ? v : lo; return x; }
inline V above(V x, double edge, V g) { for (int i = 0; i < lanes; ++i) g.a[i] = x.a[i] > edge ? g.a[i] : 0; return g; }
inline V root(V x) { for (auto& v : x.a) v = std::sqrt(v); return x; }
inline V expv(V x) {  // |rel err| < 1e-14 on [-700, 700]
    for (auto& v : x.a) {
        const double c = std::clamp(v, -700.0, 700.0), magic = 6755399441055744.0, t = c * 1.4426950408889634 + magic, n = t - magic;
        const double r = c - n * .6931471805599453 - n * 2.3190468138462996e-17;
        double p = 1.0 / 39916800;
        for (const double k : {1.0 / 3628800, 1.0 / 362880, 1.0 / 40320, 1.0 / 5040, 1.0 / 720, 1.0 / 120, 1.0 / 24, 1.0 / 6, .5, 1.0, 1.0})
            p = p * r + k;
        v = p * std::bit_cast<double>((std::bit_cast<long long>(t) + 1023) << 52);
    }
    return x;
}
#endif
LITEFIT_HOT inline V sigmoidv(V z) { return 1.0 / (1.0 + expv(-z)); }
LITEFIT_HOT inline V logv(V x) {  // x > 0: e ln 2 + 2 atanh(s), s = (m - 1) / (m + 1), m in [sqrt(1/2), sqrt(2))
    V e, m;
    for (int i = 0; i < lanes; i++) {
        int k;
        m.a[i] = std::frexp(x.a[i], &k) * 2;
        e.a[i] = k - 1;
        if (m.a[i] > 1.41421356) { m.a[i] /= 2; e.a[i] += 1; }
    }
    const V t = (m - 1.0) / (m + 1.0), t2 = t * t;
    V sum = V{} + 1.0 / 19;
    for (const double k : {1.0 / 17, 1.0 / 15, 1.0 / 13, 1.0 / 11, 1.0 / 9, 1.0 / 7, 1.0 / 5, 1.0 / 3, 1.0})
        sum = sum * t2 + k;
    return e * .6931471805599453 + 2.0 * t * sum;
}
template <typename F> LITEFIT_HOT V gather(F f) { V r; for (int i = 0; i < lanes; ++i) r.a[i] = f(i); return r; }

// ---------------------------------------------------------------- per evaluation and per piece derived values
struct Shared {
    const Model* m;
    Recipe r;
    int L, nk, nkf;
    double lg, la, fa, sa, dlg, dla, dfa, dsa;
    double og[maxLayers], dog[maxLayers], bg[maxLayers], p[maxLayers][clipValues], dp[maxLayers][12];
};

Shared derive(const Model& m, const Recipe& r) {
    Shared s{};
    s.m = &m;
    s.r = r;
    s.L = static_cast<int>(m.pattern.size());
    s.nk = static_cast<int>(m.knobs.size());
    s.nkf = static_cast<int>(m.kfirKnobs.size());
    const double* c = m.theta.data() + m.control;
    s.lg = bounded(c[0], .25, 4); s.dlg = boundedSlope(c[0], .25, 4);
    s.la = bounded(c[1], .9, .9999); s.dla = boundedSlope(c[1], .9, .9999);
    s.fa = bounded(c[2], .2, .99); s.dfa = boundedSlope(c[2], .2, .99);
    s.sa = bounded(c[3], .9, .99995); s.dsa = boundedSlope(c[3], .9, .99995);
    const int nc = signals + s.nk;
    for (int l = 0; l < s.L; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const auto th = [&](int i) { return m.theta[static_cast<size_t>(i)]; };
        double slope;
        s.og[l] = std::exp(softClamp(th(at.out), std::log(1e-3), std::log(1e3), slope)); s.dog[l] = s.og[l] * slope;
        s.bg[l] = at.branch >= 0 ? th(at.branch) : 1;
        double *p = s.p[l], *d = s.dp[l];
        if (m.pattern[static_cast<size_t>(l)] == rect) {  // gp, gn, tp, tn, knee width, leak, then k(-tp), k(-tn)
            const auto ex = [&](int i, double lo, double hi, double& dv) {
                const double v = std::exp(softClamp(th(at.rect + i), lo, hi, dv));
                dv *= v;
                return v;
            };
            p[0] = ex(0, -12, 6, d[0]); p[1] = ex(1, -12, 6, d[1]); p[4] = ex(4, -9, 2, d[4]);
            p[2] = th(at.rect + 2) * at.unit; p[3] = th(at.rect + 3) * at.unit; p[5] = th(at.rect + 5);
            p[6] = .5 * (std::hypot(p[2], p[4]) - p[2]); p[7] = .5 * (std::hypot(p[3], p[4]) - p[3]);
        }
        if (m.pattern[static_cast<size_t>(l)] != clip)
            continue;
        p[0] = std::exp(softClamp(th(at.in), std::log(.1), std::log(64.0), d[0])); d[0] *= p[0];
        const double ob = sigmoid(th(at.over));
        p[1] = 1.5 * ob; d[1] = 1.5 * ob * (1 - ob);
        p[2] = bounded(th(at.threshold), .1, 1.5); d[2] = boundedSlope(th(at.threshold), .1, 1.5);
        p[3] = bounded(th(at.sharpness), 1, 12); d[3] = boundedSlope(th(at.sharpness), 1, 12);
        p[4] = bounded(th(at.shape), .25, 8); d[4] = boundedSlope(th(at.shape), .25, 8);
        p[5] = bounded(th(at.texture), 0, 2); d[5] = boundedSlope(th(at.texture), 0, 2);
        p[6] = bounded(th(at.leak), 0, .35); d[6] = boundedSlope(th(at.leak), 0, .35);
        p[kneeAt] = std::exp(softClamp(th(at.knee), std::log(.5), std::log(8.0), d[11])); d[11] *= p[kneeAt];
        p[7] = s.lg; p[8] = s.la; p[9] = s.og[l]; d[9] = s.dog[l];
        const double tb = std::tanh(th(at.bias));
        p[10] = 1.5 * tb; d[10] = 1.5 * (1 - tb * tb);
        for (int j = 0; j < 5; j++)  // row 4 moves the bias only with the bias_env feature
            for (int k = 0; k < nc; k++)
                p[11 + j * nc + k] = j == 4 && !m.biasEnv ? 0 : 2 * std::tanh(th(at.mix + j * nc + k));
    }
    return s;
}

struct Lane {
    double k[maxKnobs], outScale;  // polarity times the fade of the LEVEL_ZERO knobs
    int ki[maxKnobs], kd[maxKnobs];
    double kf[maxKnobs], kdf[maxKnobs];  // knob curve index and fraction at the position and at the default
    double coef[maxLayers][sections][5], dcoef[maxLayers][sections][5][5], lev[maxLayers];
    double w[maxCorners], taps[kernelSize], base[maxLayers][5];
    double gcoef[maxLayers][sections][5], glev[maxLayers], gog[maxLayers], gbr[maxLayers], gtaps[kernelSize], gk[maxKnobs], gp[maxLayers][clipValues];
    double kc[maxLayers][3], gkc[maxLayers][3], kcf;  // the K rows at the clip knob: log drive, bias, log output; their gradient
    int kci;
};

void deriveLane(Lane& ln, const Shared& s, const float* pos) {
    const Model& m = *s.m;
    const int points = m.curvePoints;
    const double* curve = m.theta.data() + m.curve;
    for (int j = 0; j < s.nk; j++) {
        const auto at = [&](double p, int& i, double& f) {
            const double c = std::clamp(p, 0.0, 1.0), x = (m.knobWarp ? std::sqrt(c) : c) * (points - 1);
            i = std::min(static_cast<int>(std::floor(x)), points - 2);
            f = x - i;
            const double* v = curve + j * points;
            return v[i] + (v[i + 1] - v[i]) * f;
        };
        ln.k[j] = at(pos[j], ln.ki[j], ln.kf[j]) - at(m.knobs[static_cast<size_t>(j)].defaultValue, ln.kd[j], ln.kdf[j]);
    }
    ln.outScale = m.polarity;
    const double kx = m.clipKnob < 0 ? 0 : std::clamp(static_cast<double>(pos[m.clipKnob]), 0.0, 1.0) * (maxCurve - 1);
    ln.kci = std::min(static_cast<int>(kx), maxCurve - 2);
    ln.kcf = kx - ln.kci;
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
                sectionCoefficients(sec, m.shelf, th[at.freq + sec], th[at.gain + sec], th[at.q + sec], mf, mg, ln.coef[l][sec], ln.dcoef[l][sec]);
            }
            double e = 0;
            for (int j = 0; j < s.nk; j++)
                e += lm[j] * ln.k[j];
            ln.lev[l] = std::pow(10.0, e);  // LEVEL_DB / 20 = 1
        } else if (mode == kfir) {
            const int nc = 1 << s.nkf;
            for (int c = 0; c < nc; c++) {
                double w = 1;
                for (int i = 0; i < s.nkf; i++) {
                    const double p = pos[m.kfirKnobs[static_cast<size_t>(i)]];
                    w *= (c >> i & 1) ? p : 1 - p;
                }
                ln.w[c] = w;
            }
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
                ln.kc[l][c] = at.kclip < 0 ? 0 : th[at.kclip + c * maxCurve + ln.kci] * (1 - ln.kcf) + th[at.kclip + c * maxCurve + ln.kci + 1] * ln.kcf;
            const int nc = signals + s.nk;
            const double* mix = s.p[l] + 11;
            for (int j = 0; j < 5; j++) {
                double b = 0;
                for (int k = 0; k < s.nk; k++)
                    b += mix[j * nc + signals + k] * ln.k[k];
                ln.base[l][j] = b;
            }
        }
    }
    std::memset(ln.gcoef, 0, sizeof ln.gcoef); std::memset(ln.glev, 0, sizeof ln.glev); std::memset(ln.gog, 0, sizeof ln.gog);
    std::memset(ln.gbr, 0, sizeof ln.gbr); std::memset(ln.gtaps, 0, sizeof ln.gtaps); std::memset(ln.gk, 0, sizeof ln.gk);
    std::memset(ln.gp, 0, sizeof ln.gp); std::memset(ln.gkc, 0, sizeof ln.gkc);
}

// set by fit(): its kernels (own FFT, the mel over all lanes, no gradient through the older warm-up); lossAndGradient, the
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
    std::unique_ptr<RealFft<V>> wide;  // the direct fit: every lane in one transform
    std::vector<V> wideSpectrum, widePad, wideKept;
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
    // power() of every lane of lane-interleaved audio, as [lane][frame][bin]
    LITEFIT_HOT void powerLanes(const float* audio, double* out) {
        if (!wide) {
            wide = std::make_unique<RealFft<V>>(std::countr_zero(static_cast<unsigned>(n)));
            wideSpectrum.resize(static_cast<size_t>(n + 2));
            widePad.resize(static_cast<size_t>(length + n));
            wideKept.resize(kept.size());
        }
        for (int f = 0; f < frames; f++) {
            for (int i = 0; i < n; i++)
                wideSpectrum[static_cast<size_t>(i)] = load(audio + static_cast<size_t>(reflect(f * hop + i - n / 2)) * lanes) * hann[static_cast<size_t>(i)];
            wide->forward(wideSpectrum.data());
            for (int k = 0; k < bins; k++) {
                const V re = wideSpectrum[static_cast<size_t>(2 * k)], im = wideSpectrum[static_cast<size_t>(2 * k + 1)], pw = re * re + im * im;
                wideKept[static_cast<size_t>((f * bins + k) * 2)] = re;
                wideKept[static_cast<size_t>((f * bins + k) * 2 + 1)] = im;
                for (int lane = 0; lane < lanes; lane++)
                    out[(lane * frames + f) * bins + k] = pw.a[lane];
            }
        }
    }
    // adjoint() of powerLanes: the gradient by power [lane][frame][bin], added onto lane-interleaved gAudio
    LITEFIT_HOT void adjointLanes(const double* gPower, float* gAudio) {
        std::fill(widePad.begin(), widePad.end(), V{});
        for (int f = 0; f < frames; f++) {
            for (int k = 0; k < bins; k++) {
                const V g = gather([&](int lane) { return gPower[(lane * frames + f) * bins + k]; });
                wideSpectrum[static_cast<size_t>(2 * k)] = g * wideKept[static_cast<size_t>((f * bins + k) * 2)];
                wideSpectrum[static_cast<size_t>(2 * k + 1)] = g * wideKept[static_cast<size_t>((f * bins + k) * 2 + 1)];
            }
            wideSpectrum[0] *= V{} + 2.0;
            wideSpectrum[1] = V{};
            wideSpectrum[static_cast<size_t>(2 * (bins - 1))] *= V{} + 2.0;
            wideSpectrum[static_cast<size_t>(2 * (bins - 1) + 1)] = V{};
            wide->inverse(wideSpectrum.data());
            for (int i = 0; i < n; i++)
                widePad[static_cast<size_t>(f * hop + i)] += wideSpectrum[static_cast<size_t>(i)] * (double(n) * hann[static_cast<size_t>(i)]);
        }
        for (int i = 0; i < length + n; i++) {
            float* g = gAudio + static_cast<size_t>(reflect(i - n / 2)) * lanes;
            store(g, load(g) + widePad[static_cast<size_t>(i)]);
        }
    }
};

// the mel term: 8192-point frames, hop 2048, 256 HTK bands from 10 Hz to 24 kHz
struct MelBank {
    static constexpr int bins = chunk / 2 + 1;
    std::vector<int> k0, k1;
    std::vector<double> w;
    MelBank() : k0(mels, bins), k1(mels, 0), w(static_cast<size_t>(mels) * bins) {
        const auto hz2mel = [](double f) { return 2595.0 * std::log10(1.0 + f / 700.0); };
        const auto mel2hz = [](double m) { return 700.0 * (std::pow(10.0, m / 2595.0) - 1.0); };
        const double m0 = hz2mel(10.0), m1 = hz2mel(24000.0);
        std::vector<double> fp(mels + 2);
        for (int i = 0; i < mels + 2; i++)
            fp[static_cast<size_t>(i)] = mel2hz(m0 + (m1 - m0) * i / (mels + 1));
        for (int k = 0; k < bins; k++) {
            const double f = 24000.0 * k / (bins - 1);
            for (int b = 0; b < mels; b++) {
                const size_t u = static_cast<size_t>(b);
                const double weight = std::max(0.0, std::min((f - fp[u]) / (fp[u + 1] - fp[u]), (fp[u + 2] - f) / (fp[u + 2] - fp[u + 1])));
                if (weight > 0) {
                    w[u * bins + static_cast<size_t>(k)] = weight;
                    k0[u] = std::min(k0[u], k);
                    k1[u] = std::max(k1[u], k + 1);
                }
            }
        }
        for (int b = 0; b < mels; b++)
            if (k1[static_cast<size_t>(b)] <= k0[static_cast<size_t>(b)])
                k0[static_cast<size_t>(b)] = k1[static_cast<size_t>(b)] = 0;
    }
};
const MelBank& melBank() {
    static const MelBank bank;
    return bank;
}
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
    double gain[amountFrames], kurt[kurtFrames], level[amountBands], share[amountBands], w[amountFrames], on;
};

// ---------------------------------------------------------------- one thread's buffers, [time][lane]
struct Work {
    int n = 0;
    std::vector<int> pattern;
    std::vector<float> x, out, g, y, gate, c[signals], gc[signals], s[maxLayers][sections + 1], d[maxLayers], r[maxLayers];
    Stft mel{13, 2048, chunk}, bands{10, 512, chunk}, spectra{10, 512, chunk};
    std::vector<double> frame = std::vector<double>(chunk), gframe = std::vector<double>(chunk), melPower = std::vector<double>(static_cast<size_t>(mel.frames * mel.bins)),
                        bandPower = std::vector<double>(static_cast<size_t>(bands.frames * bands.bins)), lm = std::vector<double>(static_cast<size_t>(mels * mel.frames)), lanePower, laneGradient,
                        amountPower, amountBins, input = std::vector<double>(chunk);
    void resize(int samples, const std::vector<int>& shape) {
        if (n == samples && pattern == shape)
            return;
        n = samples;
        pattern = shape;
        const size_t size = static_cast<size_t>(samples) * lanes;
        for (auto* v : {&x, &out, &g, &y, &gate})
            v->assign(size, 0);
        for (int i = 0; i < signals; i++) {
            c[i].assign(size, 0);
            gc[i].assign(size, 0);
        }
        for (size_t l = 0; l < shape.size(); l++) {
            for (int j = 0; j < (shape[l] == biquad ? sections + 1 : 1); j++)
                s[l][j].assign(size, 0);
            if (shape[l] != biquad)
                d[l].assign(size, 0);
            if (shape[l] == clip)
                r[l].assign(size, 0);
        }
    }
    // log-mel of one chunk into `into` [mels][frames]
    void logMel(const double* audio, double* into, bool keep) {
        mel.power(audio, melPower.data(), keep);
        logMelOf(melPower.data(), into);
    }
    void logMelOf(const double* powers, double* into) const {
        const MelBank& mb = melBank();
        for (int f = 0; f < mel.frames; f++)
            for (int b = 0; b < mels; b++) {
                double sum = 0;
                const double *wb = mb.w.data() + static_cast<size_t>(b) * MelBank::bins, *power = powers + f * mel.bins;
                for (int k = mb.k0[static_cast<size_t>(b)]; k < mb.k1[static_cast<size_t>(b)]; k++)
                    sum += wb[k] * power[k];
                into[b * mel.frames + f] = std::log1p(sum);
            }
    }
    // what amount() needs of the input x, which stays the same over a fit: its spectra (floats widened, so kept exactly) and
    // its level per frame in dB
    static constexpr size_t amountSpectra = static_cast<size_t>(amountFrames) * (1024 / 2 + 1) * 2;  // spectra: 1024-point frames
    void inputSpectra(const double* x, float* X, double* lx) {
        const int F = spectra.frames, K = spectra.bins;
        amountPower.resize(static_cast<size_t>(F * K));
        spectra.power(x, amountPower.data(), true);
        std::copy(spectra.kept.begin(), spectra.kept.end(), X);
        for (int f = 0; f < F; f++)
            lx[f] = 10 * std::log10(std::accumulate(amountPower.data() + f * K, amountPower.data() + (f + 1) * K, 0.0) + 1e-12);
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
        for (int b = 0; b < amountBands; b++) {
            a.level[b] = 10 * std::log10(sum[b] + 1e-12);
            a.share[b] = 10 * std::log10(nonlinear[b] / (sum[b] + 1e-12) + 1e-4);
        }
        double m2[kurtFrames], m4[kurtFrames];
        for (int j = 0; j < kurtFrames; j++) {
            m2[j] = m4[j] = 0;
            for (int i = 0; i < 1024; i++) {
                const double v = y[j * 512 + i] * y[j * 512 + i];
                m2[j] += v / 1024;
                m4[j] += v * v / 1024;
            }
            a.kurt[j] = 10 * std::log10(m4[j] / (m2[j] * m2[j] + 1e-20) + 1e-6);
        }
        if (!t)
            return 0;
        double loss = 0, gFrame[amountFrames], gBand[amountBands], gShare[amountBands];
        for (int f = 0; f < F; f++) {
            const double e = a.gain[f] - t->gain[f];
            loss += scale[0] * t->w[f] * e * e;
            gFrame[f] = 2 * scale[0] * t->w[f] * e * k10 / (py[f] + 1e-12);
        }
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
        }
        // d|Y|^2 = 2 Y, d|sum conj(X) Y|^2 = 2 C X: half of each
        spectra.adjointSpectra(gy, [&](int f, int k, int part) {
            const size_t u = static_cast<size_t>(f * K + k);
            const double* v = syy.data() + k * 4;
            const double cx = v[2] * X[2 * u] - v[3] * X[2 * u + 1], cy = v[2] * X[2 * u + 1] + v[3] * X[2 * u];
            return (gFrame[f] + v[0]) * Y[2 * u + static_cast<size_t>(part)] + v[1] * (part ? cy : cx);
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
    std::vector<double> power, mean, gatedPower, levelDb;  // per chunk
    std::vector<double> mel;  // per chunk [mels][frames]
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
    double gctl[4] = {}, gp[maxLayers][clipValues] = {}, gog[maxLayers] = {}, gbr[maxLayers] = {};
    void reset(size_t size) {
        g.assign(size, 0);
        std::fill(std::begin(gctl), std::end(gctl), 0);
        std::memset(gp, 0, sizeof gp);
        std::fill(std::begin(gog), std::end(gog), 0);
        std::fill(std::begin(gbr), std::end(gbr), 0);
    }
    void add(const Acc& o) {
        for (size_t i = 0; i < g.size(); i++)
            g[i] += o.g[i];
        for (int i = 0; i < 4; i++)
            gctl[i] += o.gctl[i];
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

    float* at(std::vector<float>& v, int t) const { return v.data() + static_cast<size_t>(t) * lanes; }
    const float* at(const std::vector<float>& v, int t) const { return v.data() + static_cast<size_t>(t) * lanes; }

    LITEFIT_HOT void controls() {
        V s0, s1, s2;
        for (int t = 0; t < N; t++) {
            const V x = load(at(w.x, t)), ax = root(x * x + 1e-6);
            s0 = (1 - s.la) * (x * s.lg) + s.la * s0;
            s1 = (1 - s.fa) * ax + s.fa * s1;
            s2 = (1 - s.sa) * ax + s.sa * s2;
            store(at(w.c[0], t), s0); store(at(w.c[1], t), s1); store(at(w.c[2], t), s2);
        }
    }
    LITEFIT_HOT V scale(int l) const { return gather([&](int i) { return ln[i].lev[l] * s.og[l]; }); }
    LITEFIT_HOT V coef(int l, int sec, int c) const { return gather([&](int i) { return ln[i].coef[l][sec][c]; }); }
    LITEFIT_HOT void biquadForward(int l, std::vector<float>& out) {
        for (int sec = 0; sec < sections; sec++) {
            const V b0 = coef(l, sec, 0), b1 = coef(l, sec, 1), b2 = coef(l, sec, 2), a1 = coef(l, sec, 3), a2 = coef(l, sec, 4);
            V x1, x2, y1, y2;
            for (int t = 0; t < N; t++) {
                const V x = load(at(w.s[l][sec], t)), y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
                x2 = x1; x1 = x; y2 = y1; y1 = y;
                store(at(w.s[l][sec + 1], t), y);
            }
        }
        const V sc = scale(l);
        for (int t = 0; t < N; t++)
            store(at(out, t), load(at(w.s[l][sections], t)) * sc);
    }
    // kfir and fir: the causal 32-tap convolution (into w.d), times the branch and output gains
    LITEFIT_HOT void convForward(int l, std::vector<float>& out) {
        V tp[kernelSize];
        for (int j = 0; j < kernelSize; j++)
            tp[j] = gather([&](int i) { return ln[i].taps[j]; });
        const double gain = s.og[l] * s.bg[l];
        for (int t = 0; t < N; t++) {
            V a;
            for (int j = std::max(0, kernelSize - 1 - t); j < kernelSize; j++)
                a += tp[j] * load(at(w.s[l][0], t - (kernelSize - 1) + j));
            store(at(w.d[l], t), a);
            store(at(out, t), a * gain);
        }
    }
    LITEFIT_HOT V base(int l, int j) const { return gather([&](int i) { return ln[i].base[l][j]; }); }
    LITEFIT_HOT V drive(int l) const { return gather([&](int i) { return s.p[l][0] * std::exp(ln[i].kc[l][0]); }); }
    LITEFIT_HOT V bias(int l) const { return gather([&](int i) { return s.p[l][10] + ln[i].kc[l][1]; }); }
    LITEFIT_HOT V level(int l) const { return gather([&](int i) { return s.p[l][9] * std::exp(ln[i].kc[l][2]); }); }
    LITEFIT_HOT V restAbs(int l, bool inverse) const {
        return gather([&](int i) { const double b = s.p[l][10] + ln[i].kc[l][1], r = std::sqrt(b * b + 1e-6); return inverse ? 1 / r : r; });
    }
    // the clip's gain q = (1 + u^n)^(-1/n) at u = sh |sb|, u^(n - 1) / (1 + u^n) (q's slope over u is -q times it) and d ln q / dn
    struct Knee {
        V q, wu, dn;
    };
    LITEFIT_HOT static Knee knee(V u, double n) {
        const V lu = logv(u);
        if (n == 1) {
            const V q = 1.0 / (1.0 + u);
            return {q, q, logv(1.0 + u) - u * q * lu};
        }
        const V un = expv(lu * n), L = logv(1.0 + un), w = un / (1.0 + un);
        return {expv(L * (-1 / n)), w / u, (L * (1 / n) - w * lu) * (1 / n)};
    }
    // the table clip at u, per lane: the knots' value, slope over u, segment and place in it
    LITEFIT_HOT V tableAt(int l, V u, V* slope = nullptr, int* seg = nullptr, double* frac = nullptr) const {
        const int n = s.m->tableN;
        const double h = n / (2 * tableRange), *v = s.m->theta.data() + s.m->layer[static_cast<size_t>(l)].table;
        V y;
        for (int i = 0; i < lanes; i++) {
            const double q = (u.a[i] + tableRange) * h;
            const int k = std::clamp(static_cast<int>(std::floor(q)), 0, n - 1);
            y.a[i] = v[k] + (v[k + 1] - v[k]) * (q - k);
            if (slope)
                slope->a[i] = (v[k + 1] - v[k]) * h, seg[i] = k, frac[i] = q - k;
        }
        return y;
    }
    LITEFIT_HOT void tableForward(int l, std::vector<float>& out) {
        const V p0 = drive(l), p9 = level(l), p10 = bias(l), zero = tableAt(l, p10);
        for (int t = 0; t < N; t++)
            store(at(out, t), (tableAt(l, load(at(w.s[l][0], t)) * p0 + p10) - zero) * p9);
    }
    LITEFIT_HOT void tableBackward(int l, bool first) {
        const V p0 = drive(l), p9 = level(l), p10 = bias(l), zero = tableAt(l, p10);
        V acc0, acc9, acc10, rest, slope;
        int seg[lanes];
        double frac[lanes];
        for (int t = from; t < N; t++) {
            const V x = load(at(w.s[l][0], t)), go = load(at(w.g, t)), gy = go * p9;
            const V y = tableAt(l, x * p0 + p10, &slope, seg, frac);
            acc9 += go * (y - zero);
            rest += gy;
            for (int i = 0; i < lanes; i++) {
                ln[i].gp[l][11 + seg[i]] += gy.a[i] * (1 - frac[i]);
                ln[i].gp[l][12 + seg[i]] += gy.a[i] * frac[i];
            }
            acc0 += gy * slope * x;
            acc10 += gy * slope;
            store(at(w.g, t), gy * slope * p0);
            for (int k = 0; first && k < signals; k++)
                store(at(w.gc[k], t), V{});
        }
        tableAt(l, p10, &slope, seg, frac);
        acc10 -= rest * slope;
        for (int i = 0; i < lanes; i++) {
            Lane& a = ln[i];
            a.gp[l][11 + seg[i]] -= rest.a[i] * (1 - frac[i]);
            a.gp[l][12 + seg[i]] -= rest.a[i] * frac[i];
            const double e0 = std::exp(a.kc[l][0]), e2 = std::exp(a.kc[l][2]);
            a.gkc[l][0] += acc0.a[i] * s.p[l][0] * e0; a.gkc[l][1] += acc10.a[i]; a.gkc[l][2] += acc9.a[i] * s.p[l][9] * e2;
            a.gp[l][0] += acc0.a[i] * e0; a.gp[l][9] += acc9.a[i] * e2; a.gp[l][10] += acc10.a[i];
        }
    }
    LITEFIT_HOT void clipForward(int l, std::vector<float>& out) {
        if (s.m->tableN)
            return tableForward(l, out);
        const int nc = signals + s.nk;
        const double* p = s.p[l];
        const double* m = p + 11;
        V bs[5];
        for (int j = 0; j < 5; j++)
            bs[j] = base(l, j);
        const V p0 = drive(l), p9 = level(l), p10 = bias(l), rest = restAbs(l, false);
        V previous, restore;
        for (int t = 0; t < N; t++) {
            const V c0 = load(at(w.c[0], t)), c1 = load(at(w.c[1], t)), c2 = load(at(w.c[2], t));
            V mv[5];
            for (int j = 0; j < 5; j++)
                mv[j] = bs[j] + m[j * nc] * c0 + m[j * nc + 1] * c1 + m[j * nc + 2] * c2;
            const V d = load(at(w.s[l][0], t)) * p0 * atLeast(1.0 + mv[0], .25);
            const V sp = d + p[1] * atLeast(1.0 + mv[3], 0) * (d - previous);
            const V sb = sp + p10 + mv[4], sa = root(sb * sb + 1e-6);
            const V gate = sigmoidv((sa - p[2] * atLeast(1.0 + mv[1], .25)) * p[3]);
            const V sh = p[4] * atLeast(1.0 + mv[2] + p[5] * gate, .25);
            const V cl = p[kneeAt] == 1 ? sb / (1.0 + sh * sa) - p10 / (1.0 + sh * rest) : sb * knee(sh * sa, p[kneeAt]).q - p10 * knee(sh * rest, p[kneeAt]).q;
            restore = p[8] * restore + (1.0 - p[8]) * ((sp - cl) * p[7]);
            store(at(out, t), (cl + p[6] * restore) * p9);
            store(at(w.d[l], t), d);
            store(at(w.r[l], t), restore);
            previous = d;
        }
    }

    // rect: gp k(x - tp) + gn k(-x - tn) + leak x, k(u) = (u + sqrt(u^2 + w^2)) / 2, zero at rest
    LITEFIT_HOT void rectForward(int l, std::vector<float>& out) {
        const double* p = s.p[l];
        const double w2 = p[4] * p[4];
        for (int t = 0; t < N; t++) {
            const V x = load(at(w.s[l][0], t)), up = x - p[2], un = -x - p[3];
            const V y = p[0] * (.5 * (up + root(up * up + w2)) - p[6]) + p[1] * (.5 * (un + root(un * un + w2)) - p[7]) + p[5] * x;
            store(at(out, t), y * s.og[l]);
        }
    }
    LITEFIT_HOT void rectBackward(int l) {
        const double* p = s.p[l];
        const double knee = p[4], w2 = knee * knee, r0p = std::hypot(p[2], knee), r0n = std::hypot(p[3], knee);
        V acc[6], gog;
        for (int t = from; t < N; t++) {
            const V x = load(at(w.s[l][0], t)), up = x - p[2], un = -x - p[3], rp = root(up * up + w2), rn = root(un * un + w2);
            const V kp = .5 * (up + rp) - p[6], kn = .5 * (un + rn) - p[7], sp = .5 * (1.0 + up / rp), sn = .5 * (1.0 + un / rn);
            const V go = load(at(w.g, t)), gy = go * s.og[l];
            gog += go * (p[0] * kp + p[1] * kn + p[5] * x);
            acc[0] += gy * kp;
            acc[1] += gy * kn;
            acc[2] += gy * (p[0] * (.5 * (1 - p[2] / r0p) - sp));
            acc[3] += gy * (p[1] * (.5 * (1 - p[3] / r0n) - sn));
            acc[4] += gy * (.5 * knee) * (p[0] * (1.0 / rp - 1 / r0p) + p[1] * (1.0 / rn - 1 / r0n));
            acc[5] += gy * x;
            store(at(w.g, t), gy * (p[0] * sp - p[1] * sn + p[5]));
        }
        for (int i = 0; i < lanes; i++) {
            ln[i].gog[l] += gog.a[i];
            for (int j = 0; j < 6; j++)
                ln[i].gp[l][j] += acc[j].a[i];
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
            const V b0 = coef(l, sec, 0), b1 = coef(l, sec, 1), b2 = coef(l, sec, 2), a1 = coef(l, sec, 3), a2 = coef(l, sec, 4);
            V u1, u2, s0, s1, s2, t1, t2;
            const auto& x = w.s[l][sec];
            const auto& y = w.s[l][sec + 1];
            const bool gx = needInputGradient || sec > 0;
            for (int t = N - 1; t >= from; t--) {
                const V ui = load(at(w.g, t)) - a1 * u1 - a2 * u2;
                if (gx)
                    store(at(w.g, t), b0 * ui + b1 * u1 + b2 * u2);
                s0 += ui * load(at(x, t));
                if (t >= 1) {
                    s1 += ui * load(at(x, t - 1));
                    t1 += ui * load(at(y, t - 1));
                }
                if (t >= 2) {
                    s2 += ui * load(at(x, t - 2));
                    t2 += ui * load(at(y, t - 2));
                }
                u2 = u1;
                u1 = ui;
            }
            for (int i = 0; i < lanes; i++) {
                double* gc = ln[i].gcoef[l][sec];
                gc[0] += s0.a[i]; gc[1] += s1.a[i]; gc[2] += s2.a[i]; gc[3] -= t1.a[i]; gc[4] -= t2.a[i];
            }
        }
    }
    LITEFIT_HOT void convBackward(int l) {
        V tp[kernelSize], gt[kernelSize], ga;
        for (int j = 0; j < kernelSize; j++)
            tp[j] = gather([&](int i) { return ln[i].taps[j]; });
        const double gain = s.og[l] * s.bg[l];
        for (int t = from; t < N; t++) {
            const V gv = load(at(w.g, t));
            ga += gv * load(at(w.d[l], t));
            const V gf = gv * gain;
            for (int j = std::max(0, kernelSize - 1 - t); j < kernelSize; j++)
                gt[j] += gf * load(at(w.s[l][0], t - (kernelSize - 1) + j));
        }
        for (int t = from; t < N; t++) {  // ascending in place: the gradient at t only reads t and later
            V a;
            for (int j = std::max(0, t + (kernelSize - 1) - (N - 1)); j < kernelSize; j++)
                a += tp[j] * load(at(w.g, t + (kernelSize - 1) - j));
            store(at(w.g, t), a * gain);
        }
        for (int i = 0; i < lanes; i++) {
            ln[i].gog[l] += ga.a[i] * s.bg[l];
            ln[i].gbr[l] += ga.a[i] * s.og[l];
            for (int j = 0; j < kernelSize; j++)
                ln[i].gtaps[j] += gt[j].a[i];
        }
    }
    LITEFIT_HOT void clipBackward(int l, bool first) {
        if (s.m->tableN)
            return tableBackward(l, first);
        const int nc = signals + s.nk;
        const double* p = s.p[l];
        const double* m = p + 11;
        V bs[5], acc[12], sig[5 * signals], tot[5], carryR, carryD;
        for (int j = 0; j < 5; j++)
            bs[j] = base(l, j);
        const V p0 = drive(l), p9 = level(l), p10 = bias(l), rest = restAbs(l, false), invRest = restAbs(l, true);
        for (int t = N - 1; t >= from; t--) {
            const V cc[signals] = {load(at(w.c[0], t)), load(at(w.c[1], t)), load(at(w.c[2], t))};
            V mv[5];
            for (int j = 0; j < 5; j++)
                mv[j] = bs[j] + m[j * nc] * cc[0] + m[j * nc + 1] * cc[1] + m[j * nc + 2] * cc[2];
            const V d = load(at(w.d[l], t)), dprev = t > 0 ? load(at(w.d[l], t - 1)) : V{};
            const V r = load(at(w.r[l], t)), rprev = t > 0 ? load(at(w.r[l], t - 1)) : V{};
            const V bf = atLeast(1.0 + mv[3], 0), be = p[1] * bf;
            const V sp = d + be * (d - dprev);
            const V sb = sp + p10 + mv[4], sa = root(sb * sb + 1e-6);
            const V mtt = 1.0 + mv[1], thr = p[2] * atLeast(mtt, .25);
            const V gate = sigmoidv((sa - thr) * p[3]);
            const V mm = 1.0 + mv[2] + p[5] * gate, mmc = atLeast(mm, .25), sh = p[4] * mmc;
            const Knee k1 = knee(sh * sa, p[kneeAt]), k0 = knee(sh * rest, p[kneeAt]);
            const V c1 = sb * k1.q, c0 = p10 * k0.q, cl = c1 - c0;
            const V uu = (sp - cl) * p[7];
            const V go = load(at(w.g, t));
            acc[9] += go * (cl + p[6] * r);
            V gcl = go * p9;
            const V gr = gcl * p[6] + carryR;
            acc[6] += gcl * r;
            acc[8] += gr * (rprev - uu);
            const V gu = gr * (1.0 - p[8]);
            carryR = p[8] * gr;
            acc[7] += gu * (sp - cl);
            V gsp = gu * p[7];
            gcl -= gu * p[7];
            V gsb = gcl * k1.q;
            const V gden = -gcl * c1 * k1.wu, gden0 = gcl * c0 * k0.wu;
            const V gsh = gden * sa + gden0 * rest;
            V gsa = gden * sh;
            acc[10] -= gcl * k0.q - gden0 * sh * p10 * invRest;
            acc[11] += gcl * (c1 * k1.dn - c0 * k0.dn);
            acc[4] += gsh * mmc;
            const V gmm = above(mm, .25, gsh * p[4]);
            acc[5] += gmm * gate;
            const V gz = gmm * p[5] * gate * (1.0 - gate);
            gsa += gz * p[3];
            acc[3] += gz * (sa - thr);
            const V gthr = -gz * p[3];
            acc[2] += gthr * atLeast(mtt, .25);
            const V gtm = above(mtt, .25, gthr * p[2]);
            gsb += gsa * sb * (1.0 / sa);
            acc[10] += gsb;
            gsp += gsb;
            const V gd = gsp * (1.0 + be) + carryD;
            carryD = -be * gsp;
            acc[1] += gsp * (d - dprev) * bf;
            const V gbm = above(1.0 + mv[3], 0, gsp * (d - dprev) * p[1]);
            const V drive = atLeast(1.0 + mv[0], .25), xv = load(at(w.s[l][0], t));
            store(at(w.g, t), gd * p0 * drive);
            acc[0] += gd * xv * drive;
            const V gdm = above(1.0 + mv[0], .25, gd * xv * p0);
            const V gj[5] = {gdm, gtm, gmm, gbm, gsb};
            for (int j = 0; j < 5; j++)
                tot[j] += gj[j];
            for (int k = 0; k < signals; k++) {
                V gck;
                for (int j = 0; j < 5; j++) {
                    sig[j * signals + k] += gj[j] * cc[k];
                    gck += gj[j] * m[j * nc + k];
                }
                store(at(w.gc[k], t), first ? gck : load(at(w.gc[k], t)) + gck);
            }
        }
        for (int i = 0; i < lanes; i++) {
            Lane& a = ln[i];
            double* gp = a.gp[l];
            const double e0 = std::exp(a.kc[l][0]), e2 = std::exp(a.kc[l][2]);
            a.gkc[l][0] += acc[0].a[i] * p[0] * e0; a.gkc[l][1] += acc[10].a[i]; a.gkc[l][2] += acc[9].a[i] * p[9] * e2;
            for (int k = 0; k < 11; k++)
                gp[k] += acc[k].a[i] * (k == 0 ? e0 : k == 9 ? e2 : 1.0);
            gp[kneeAt] += acc[11].a[i];
            for (int j = 0; j < 5; j++) {
                for (int k = 0; k < signals; k++)
                    gp[11 + j * nc + k] += sig[j * signals + k].a[i];
                for (int k = 0; k < s.nk; k++)
                    gp[11 + j * nc + signals + k] += tot[j].a[i] * a.k[k];
            }
            for (int k = 0; k < s.nk; k++) {
                double sum = 0;
                for (int j = 0; j < 5; j++)
                    sum += tot[j].a[i] * m[j * nc + signals + k];
                a.gk[k] += sum;
            }
        }
    }
    LITEFIT_HOT void controlsBackward(double gctl[4]) {
        const double al[3] = {s.la, s.fa, s.sa};
        V u0, u1, u2, da[3], dg;
        for (int t = N - 1; t >= from; t--) {
            const V x = load(at(w.x, t)), ax = root(x * x + 1e-6);
            const V y0 = t ? load(at(w.c[0], t - 1)) : V{}, y1 = t ? load(at(w.c[1], t - 1)) : V{}, y2 = t ? load(at(w.c[2], t - 1)) : V{};
            u0 = load(at(w.gc[0], t)) + al[0] * u0;
            u1 = load(at(w.gc[1], t)) + al[1] * u1;
            u2 = load(at(w.gc[2], t)) + al[2] * u2;
            da[0] += u0 * (y0 - x * s.lg);
            da[1] += u1 * (y1 - ax);
            da[2] += u2 * (y2 - ax);
            dg += u0 * x;
        }
        for (int i = 0; i < lanes; i++) {
            gctl[0] += (1 - al[0]) * dg.a[i];
            gctl[1] += da[0].a[i];
            gctl[2] += da[1].a[i];
            gctl[3] += da[2].a[i];
        }
    }

    // the objective on the scored part, its gradient into w.g (zero over the lead-in); the pack's share of the loss
    LITEFIT_HOT double loss(const Batch& b, const Row* rows, const Target* tg, int R) {
        const int nch = b.chunks, lead = N - nch * chunk;
        std::fill(w.g.begin(), w.g.begin() + static_cast<std::ptrdiff_t>(lead) * lanes, 0.0f);
        double total = 0;
        const MelBank& mb = melBank();
        const int frames = w.mel.frames, bandFrames = w.bands.frames;
        for (int c = 0; c < nch; c++) {
            const int o = lead + c * chunk, oy = c * chunk;
            const auto row = [&](int i) -> const Row& { return rows[i * nch + c]; };
            const V A = gather([&](int i) { return row(i).a; }), B = gather([&](int i) { return row(i).b; });
            const V C = gather([&](int i) { return row(i).c; }), D = gather([&](int i) { return row(i).d; });
            V wave, edge, m1, m2;
            for (int t = 0; t < chunk; t++) {
                const V pv = load(at(w.out, o + t)), yv = load(at(w.y, oy + t)), gv = load(at(w.gate, oy + t));
                const V e = pv - yv;
                wave += (A + B * gv) * e * e;
                m1 += pv;
                m2 += pv * pv;
                if (t) {
                    const V dd = (pv - load(at(w.out, o + t - 1))) - (yv - load(at(w.y, oy + t - 1)));
                    edge += (C + D * load(at(w.gate, oy + t - 1)) * gv) * dd * dd;
                }
            }
            V cw, dl, dcc, rw2;
            for (int i = 0; i < lanes; i++) {
                const Row& r = row(i);
                const Target& T = tg[i];
                const double wv = wave.a[i], z = r.z;
                total += (s.r.waveLog ? r.weight * z * std::log1p(wv / z) : r.weight * wv) + r.weight * edge.a[i];
                cw.a[i] = s.r.waveLog ? r.weight * z / (z + wv) : r.weight;
                const double ml = m2.a[i] / chunk, lv = 10 * std::log10(ml + 1e-10) - T.levelDb[static_cast<size_t>(c)];
                total += wLevel * r.weight * lv * lv / R;
                dl.a[i] = wLevel / R * r.weight * 2 * lv * 10 / (ln10 * (ml + 1e-10)) * 2.0 / chunk;
                const double dv = m1.a[i] / chunk - T.mean[static_cast<size_t>(c)];
                total += wDc * dv * dv / r.den / R;
                dcc.a[i] = wDc / R * 2 * dv / r.den / chunk;
                rw2.a[i] = 2 * r.weight;
            }
            for (int t = 0; t < chunk; t++) {
                const V pv = load(at(w.out, o + t)), yv = load(at(w.y, oy + t)), gv = load(at(w.gate, oy + t));
                V gr = cw * 2.0 * (A + B * gv) * (pv - yv) + dl * pv + dcc;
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
            const double count = static_cast<double>(R) * mels * frames, bandValues = static_cast<double>(R) * bandFrames * bandCount;
            const bool wide = directFit();
            const size_t perLane = w.melPower.size();
            if (wide) {
                w.lanePower.resize(perLane * lanes);
                w.laneGradient.resize(perLane * lanes);
                w.mel.powerLanes(at(w.out, o), w.lanePower.data());
            }
            for (int lane = 0; lane < lanes; lane++) {
                for (int t = 0; t < chunk; t++)
                    w.frame[static_cast<size_t>(t)] = w.out[static_cast<size_t>(o + t) * lanes + static_cast<size_t>(lane)];
                std::fill(w.gframe.begin(), w.gframe.end(), 0.0);
                if (wide)
                    w.logMelOf(w.lanePower.data() + perLane * static_cast<size_t>(lane), w.lm.data());
                else
                    w.logMel(w.frame.data(), w.lm.data(), true);
                const double* tm = tg[lane].mel.data() + static_cast<size_t>(c) * mels * frames;
                double* gP = wide ? w.laneGradient.data() + perLane * static_cast<size_t>(lane) : w.melPower.data();
                std::fill(gP, gP + perLane, 0.0);
                for (int f = 0; f < frames; f++)
                    for (int b2 = 0; b2 < mels; b2++) {
                        const double lm = w.lm[static_cast<size_t>(b2 * frames + f)], delta = lm - tm[b2 * frames + f];
                        // Huber at melKnee, L1's value beyond it: the IRLS weight 1 / max(|e|, .1) of the LM solver (cpp-lm/README.md)
                        const double ad = std::fabs(delta);
                        total += wMel * (ad < melKnee ? delta * delta / (2 * melKnee) : ad - melKnee / 2) / count;
                        const double gm = std::clamp(delta / melKnee, -1.0, 1.0) * wMel / count / std::exp(lm);  // 1 / (1 + mel)
                        const double* wb = mb.w.data() + static_cast<size_t>(b2) * MelBank::bins;
                        for (int k = mb.k0[static_cast<size_t>(b2)]; k < mb.k1[static_cast<size_t>(b2)]; k++)
                            gP[f * w.mel.bins + k] += wb[k] * gm;
                    }
                if (!wide)
                    w.mel.adjoint(gP, w.gframe.data());
                if (s.r.amount > 0) {
                    Amount a;
                    const long long since = nowNs();
                    total += w.amount(tg[lane].amountX.data() + Work::amountSpectra * static_cast<size_t>(c), tg[lane].amountLx.data() + amountFrames * c, w.frame.data(), a, &tg[lane].amount[static_cast<size_t>(c)], b.amountScale, w.gframe.data());
                    phaseNs[6] += nowNs() - since;
                }
                if (s.r.bands > 0) {  // fastfit.band_db against the target's, under the target's floor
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
                    w.g[static_cast<size_t>(o + t) * lanes + static_cast<size_t>(lane)] += static_cast<float>(w.gframe[static_cast<size_t>(t)]);
            }
            if (wide)
                w.mel.adjointLanes(w.laneGradient.data(), at(w.g, o));
        }
        return total;
    }

    // the model over the pack's pieces; with a batch also the loss and every gradient
    LITEFIT_HOT double run(const Pool& pool, const int* pieces, const Batch* b, int slot0, int R, double gctl[4]) {
        const size_t L = static_cast<size_t>(pool.length);
        long long since = nowNs();
        for (int i = 0; i < lanes; i++) {
            deriveLane(ln[i], s, pool.positions.data() + static_cast<size_t>(pieces[i]) * static_cast<size_t>(s.nk));
            const float* src = pool.input.data() + static_cast<size_t>(pieces[i]) * L + (L - static_cast<size_t>(N));
            for (int t = 0; t < N; t++)
                w.x[static_cast<size_t>(t) * lanes + static_cast<size_t>(i)] = src[t];
        }
        w.s[0][0] = w.x;
        addPhase(0, since);
        controls();
        for (int l = 0; l < s.L; l++) {
            auto& out = l + 1 < s.L ? w.s[l + 1][0] : w.out;
            const int mode = s.m->pattern[static_cast<size_t>(l)];
            mode == biquad ? biquadForward(l, out) : mode == clip ? clipForward(l, out) : mode == rect ? rectForward(l, out) : convForward(l, out);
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
                w.y[static_cast<size_t>(t) * lanes + static_cast<size_t>(i)] = y[t];
                w.gate[static_cast<size_t>(t) * lanes + static_cast<size_t>(i)] = tg[i].gate[static_cast<size_t>(t)];
            }
        }
        addPhase(0, since);
        const double total = loss(*b, b->rows.data() + static_cast<size_t>(slot0) * static_cast<size_t>(b->chunks), tg, R);
        addPhase(2, since);
        for (int t = 0; t < N; t++)
            store(at(w.g, t), load(at(w.g, t)) * outScale);
        bool lastClip = true;
        for (int l = s.L - 1; l >= 0; l--) {
            const int mode = s.m->pattern[static_cast<size_t>(l)];
            if (mode == biquad)
                biquadBackward(l, l > 0);
            else if (mode == clip)
                clipBackward(l, std::exchange(lastClip, false));
            else if (mode == rect)
                rectBackward(l);
            else
                convBackward(l);
        }
        controlsBackward(gctl);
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
        } else if (mode == kfir) {
            for (int c = 0; c < 1 << s.nkf; c++)
                for (int j = 0; j < kernelSize; j++)
                    acc.g[static_cast<size_t>(at.taps + (m.tied ? 0 : c) * kernelSize + j)] += a.w[c] * a.gtaps[j];
        } else if (mode == fir) {
            for (int j = 0; j < kernelSize; j++)
                acc.g[static_cast<size_t>(at.taps + j)] += a.gtaps[j];
        } else {
            for (int i = 0; i < std::max(11 + 5 * (signals + s.nk), 12 + m.tableN); i++)
                acc.gp[l][i] += a.gp[l][i];
            acc.gp[l][kneeAt] += a.gp[l][kneeAt];
            for (int c = 0; at.kclip >= 0 && c < 3; c++) {
                acc.g[static_cast<size_t>(at.kclip + c * maxCurve + a.kci)] += a.gkc[l][c] * (1 - a.kcf);
                acc.g[static_cast<size_t>(at.kclip + c * maxCurve + a.kci + 1)] += a.gkc[l][c] * a.kcf;
            }
        }
    }
    for (int j = 0; j < s.nk; j++) {
        double* c = acc.g.data() + m.curve + j * m.curvePoints;
        c[a.ki[j]] += gk[j] * (1 - a.kf[j]); c[a.ki[j] + 1] += gk[j] * a.kf[j];
        c[a.kd[j]] -= gk[j] * (1 - a.kdf[j]); c[a.kd[j] + 1] -= gk[j] * a.kdf[j];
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
    const int nc = signals + s.nk;
    const bool pruned = m.eqLayer >= 0;
    double* g = acc.g.data();
    double glg = acc.gctl[0], gla = acc.gctl[1];
    for (int l = 0; l < s.L; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const int mode = m.pattern[static_cast<size_t>(l)];
        double gog = acc.gog[l];
        if (mode == clip) {
            const double *gp = acc.gp[l], *d = s.dp[l];
            g[at.in] += gp[0] * d[0]; g[at.over] += gp[1] * d[1]; g[at.threshold] += gp[2] * d[2]; g[at.sharpness] += gp[3] * d[3];
            g[at.shape] += gp[4] * d[4]; g[at.texture] += gp[5] * d[5]; g[at.leak] += gp[6] * d[6];
            glg += gp[7]; gla += gp[8]; gog += gp[9];
            g[at.bias] += gp[10] * d[10];
            g[at.knee] += gp[kneeAt] * d[11];
            for (int j = 0; at.table >= 0 && j <= m.tableN; j++)
                g[at.table + j] += gp[11 + j];
            for (int j = 0; j < 5 && at.table < 0; j++)
                for (int k = 0; k < nc; k++) {
                    const double t = std::tanh(m.theta[static_cast<size_t>(at.mix + j * nc + k)]);
                    if ((k < signals || j == 0 || !pruned) && (j != 4 || m.biasEnv))
                        g[at.mix + j * nc + k] += gp[11 + j * nc + k] * 2 * (1 - t * t);
                }
        }
        if (mode == rect) {
            const double *gp = acc.gp[l], *d = s.dp[l];
            g[at.rect] += gp[0] * d[0]; g[at.rect + 1] += gp[1] * d[1]; g[at.rect + 2] += gp[2] * at.unit;
            g[at.rect + 3] += gp[3] * at.unit; g[at.rect + 4] += gp[4] * d[4]; g[at.rect + 5] += gp[5];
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
    g[m.control] += glg * s.dlg;
    g[m.control + 1] += gla * s.dla;
    g[m.control + 2] += acc.gctl[2] * s.dfa;
    g[m.control + 3] += acc.gctl[3] * s.dsa;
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
            for (auto* v : {&T.power, &T.mean, &T.gatedPower, &T.levelDb})
                v->resize(static_cast<size_t>(nch));
            T.mel.resize(static_cast<size_t>(nch) * mels * static_cast<size_t>(w.mel.frames));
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
                T.power[u] = pw; T.mean[u] = s1 / chunk; T.gatedPower[u] = gy2; T.levelDb[u] = 10 * std::log10(pw + 1e-10);
                for (int t = 0; t < chunk; t++)
                    w.frame[static_cast<size_t>(t)] = yc[t];
                w.logMel(w.frame.data(), T.mel.data() + u * mels * static_cast<size_t>(w.mel.frames), false);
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
            losses[static_cast<size_t>(index)] = pack.run(pool, b.pieces.data() + first, &b, first, R, acc.gctl);
            long long since = nowNs();
            for (const auto& lane : ln)
                laneChain(s, lane, acc);
            addPhase(4, since);
        });
        long long since = nowNs();
        double loss = lateTap(m, accs[0].g) + tableCurvature(m, accs[0].g);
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
            double unused[4];
            pack.run(pool, pieces.data() + first, nullptr, first, 0, unused);
            for (int i = 0; i < lanes && first + i < P; i++)
                for (int t = 0; t < samples; t++)
                    out[static_cast<size_t>(first + i) * static_cast<size_t>(samples) + static_cast<size_t>(t)] = w.out[static_cast<size_t>(t) * lanes + static_cast<size_t>(i)];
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

// scorepass.spectral's mel_pct: 40 log bands 40 Hz-18 kHz of the 2048-point STFT magnitude, per frame sum|lite - full| over
// sum full, the median over frames above 1e-3 of the loudest, in percent
double melPercent(Stft& stft, const float* full, const float* lite) {
    std::vector<double> in(static_cast<size_t>(stft.length)), pf(static_cast<size_t>(stft.frames * stft.bins)), pl(pf.size());
    std::copy_n(full, stft.length, in.begin());
    stft.power(in.data(), pf.data(), false);
    std::copy_n(lite, stft.length, in.begin());
    stft.power(in.data(), pl.data(), false);
    std::vector<double> energy, relative;
    for (int f = 0; f < stft.frames; f++) {
        double e = 0, d = 0;
        for (int b = 0; b < 40; b++) {
            const double lo = 40 * std::pow(450.0, b / 40.0), hi = 40 * std::pow(450.0, (b + 1) / 40.0);
            double tb = 0, lb = 0;
            for (int k = static_cast<int>(std::ceil(lo * stft.n / sampleRate)); k < stft.bins && k * sampleRate / stft.n < hi; k++) {
                tb += std::sqrt(pf[static_cast<size_t>(f * stft.bins + k)]);
                lb += std::sqrt(pl[static_cast<size_t>(f * stft.bins + k)]);
            }
            e += tb;
            d += std::fabs(lb - tb);
        }
        energy.push_back(e);
        relative.push_back(d / std::max(e, 1e-30));
    }
    const double loudest = *std::max_element(energy.begin(), energy.end());
    std::vector<double> kept;
    for (size_t f = 0; f < energy.size(); f++)
        if (energy[f] > loudest * 1e-3)
            kept.push_back(relative[f]);
    if (kept.empty())
        return 0;
    std::sort(kept.begin(), kept.end());
    return 50 * (kept[(kept.size() - 1) / 2] + kept[kept.size() / 2]);
}

}  // namespace

#ifndef LITEFIT_LANES  // LiteFitLanes.cpp builds only the fit again
Model::Model(std::vector<std::string> shape, std::vector<Knob> k, std::vector<int> kfirs, int points, int gainKnob)
    : knobs(std::move(k)), kfirKnobs(std::move(kfirs)), curvePoints(points), clipKnob(gainKnob) {
    for (const auto& name : shape)
        pattern.push_back(static_cast<int>(std::find_if(std::begin(modeName), std::end(modeName), [&](const char* m) { return name == m; }) - std::begin(modeName)));
    layer.resize(pattern.size());
    sectionCount.assign(pattern.size(), sections);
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
            taps[0] = .25;
            at.taps = add(p + "fir_taps", taps);
        }
        if (mode == biquad) {
            std::vector<double> f, g, q;
            for (int sec = 0; sec < sections; sec++) {
                f.push_back(rawBounded(std::log(sectionFreq[sec] / sectionLo[sec]) / std::log(sectionHi[sec] / sectionLo[sec]), 0, 1));
                g.push_back(rawBounded(0, -18, 18));
                q.push_back(rawBounded(sectionQ[sec], .3, 4));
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
        if (mode == rect)  // gp, gn log; tp, tn in units; knee width log; leak
            at.rect = add(p + "rect_raw", {0.0, 0.0, .1, -.1, std::log(.01), 0.0});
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
            at.level = add(p + "level_mix", std::vector<double>(static_cast<size_t>(nk), 0.0));
        }
        if (mode == clip) {
            at.shape = add(p + "clip_shape_raw", {rawBounded(1, .25, 8)});
            at.threshold = add(p + "clip_gate_threshold_raw", {rawBounded(.55, .1, 1.5)});
            at.sharpness = add(p + "clip_gate_sharpness_raw", {rawBounded(6, 1, 12)});
            at.texture = add(p + "texture_amount_raw", {rawBounded(0, 0, 2)});
            at.leak = add(p + "post_clip_low_leak_raw", {rawBounded(.04, 0, .35)});
            at.knee = add(p + "clip_knee_raw", {0.0});
            if (clipKnob >= 0)
                at.kclip = add(p + "kclip", std::vector<double>(3 * maxCurve, 0.0));
        }
    }
    std::vector<double> curves;
    for (int j = 0; j < nk; j++)
        for (int i = 0; i < curvePoints; i++)
            curves.push_back(static_cast<double>(i) / (curvePoints - 1));
    curve = add("knob_curve", curves);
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
    m.biasEnv = d["features"].isArray() && d["features"].getArray()->contains("bias_env");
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
            const double f = std::clamp(value(sec["freq_hz"]), sectionLo[i], sectionTop(i, m.shelf));
            set(at.freq + i, rawBounded(std::log(f / sectionLo[i]) / std::log(sectionTop(i, m.shelf) / sectionLo[i]), 0, 1));
            set(at.gain + i, rawBounded(value(sec["gain_db"]), -18, 18));
            set(at.q + i, rawBounded(value(sec["q"]), .3, 4));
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
    }
    for (int j = 0; j < nk; j++) {  // F.interpolate(align_corners=True) onto the recipe's curve points
        const juce::var& c = d["knobs"][j]["curve"];
        const int n = c.size();
        for (int i = 0; n > 1 && i < points; i++) {
            const double x = static_cast<double>(i) * (n - 1) / (points - 1);
            const int lo = std::min(static_cast<int>(x), n - 2);
            th[static_cast<size_t>(m.curve + j * points + i)] = static_cast<float>(value(c[lo]) + (value(c[lo + 1]) - value(c[lo])) * (x - lo));
        }
    }
    return m;
}
#include "LiteFitStart.h"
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
            sectionCoefficients(sec, shelf, th(at.freq + sec), th(at.gain + sec), th(at.q + sec), 0, 0, c, unused);
            sectionsJson += std::string(sec ? ", " : "") + "{\"type\": \"" + sectionType[sec == 0 && shelf ? 1 : sectionKind[sec]] + "\", \"freq_hz\": " +
                number(std::exp(std::log(sectionLo[sec]) + std::log(sectionTop(sec, shelf) / sectionLo[sec]) * sigmoid(th(at.freq + sec)))) +
                ", \"gain_db\": " + number(bounded(th(at.gain + sec), -18, 18)) + ", \"q\": " + number(bounded(th(at.q + sec), .3, 4)) +
                ", \"b0\": " + number(c[0]) + ", \"b1\": " + number(c[1]) + ", \"b2\": " + number(c[2]) + ", \"a1\": " + number(c[3]) +
                ", \"a2\": " + number(c[4]);
            if (nk)
                sectionsJson += ", \"knob_gain_db\": " + list(nk, [&](int j) { return number(6 * th(at.eq + sec * 2 * nk + j)); }) +
                    ", \"knob_octaves\": " + list(nk, [&](int j) { return number(th(at.eq + (sec * 2 + 1) * nk + j)); }) +
                    ", \"freq_min\": " + number(sectionLo[sec]) + ", \"freq_max\": " + number(sectionTop(sec, shelf));
            sectionsJson += "}";
        }
        sectionsJson += "]";
        std::string json = "{\"branch_gain\": [" + number(s.bg[l]) + "], \"branch_bias\": [0.0], \"fir_taps\": [" +
            list(tapCount, [&](int i) { return number(mode == fir ? th(at.taps + kernelSize - tapCount + i) : i ? 0 : .25); }) + "]" +
            ", \"input_gain\": " + number(isClip ? s.p[l][0] : 4.25) + ", \"overshoot_beta\": " + number(isClip ? s.p[l][1] : 1.5 * sigmoid(-1.2)) +
            ", \"output_gain\": " + number(s.og[l]) + ", \"clip_bias\": " + number(isClip ? s.p[l][10] : 0.0);
        if (mode == rect)
            json += ", \"rect\": " + list(6, [&](int i) { return number(s.p[l][i]); });
        if (at.table >= 0)
            json += ", \"clip_range\": " + number(tableRange) + ", \"clip_table\": " + list(tableN + 1, [&](int j) { return number(th(at.table + j)); });
        if (at.kclip >= 0)
            json += ", \"knob_clip\": {\"knob\": " + std::to_string(clipKnob) + ", \"curve\": " +
                list(3, [&](int c) { return list(maxCurve, [&](int i) { return number(th(at.kclip + c * maxCurve + i)); }); }) + "}";
        if (mode == biquad && nk)
            json += ", \"knob_level_db\": " + list(nk, [&](int j) { return number(20 * th(at.level + j)); });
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
    if (knobWarp)
        extra += ", \"knob_warp\": true";
    if (!zeroKnobs.empty())
        extra += ", \"zero_knobs\": " + list(static_cast<int>(zeroKnobs.size()), [&](int i) { return std::to_string(zeroKnobs[static_cast<size_t>(i)]); });
    return "{\"branches\": 1, \"kernel_size\": " + std::to_string(tapCount) + ", \"num_layers\": " + std::to_string(L) + ", \"layer_pattern\": " +
        list(L, [&](int l) { return quoted(modeName[pattern[static_cast<size_t>(l)]]); }) + (biasEnv ? ", \"features\": [\"bias_env\"]" : "") +
        ", \"gain_scale\": " + number(polarity) + extra + ",\n \"control\": {\"low_input_gain\": " + number(s.lg) +
        ", \"low_alpha\": " + number(s.la) + ", \"fast_env_alpha\": " + number(s.fa) + ", \"slow_env_alpha\": " + number(s.sa) + "},\n \"layers\": [" +
        layersJson + "]" + (nk ? ",\n \"knobs\": " + list(nk, [&](int j) {
            return "{\"name\": " + quoted(knobs[static_cast<size_t>(j)].name) + ", \"default\": " + number(knobs[static_cast<size_t>(j)].defaultValue) +
                ", \"curve\": " + list(curvePoints, [&](int i) { return number(th(curve + j * curvePoints + i)); }) + "}";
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
Result fitLanes(Kind kind, Pool pool, const std::string& start, int threads, const std::atomic<bool>& cancel,
               const std::function<void(const Progress&)>& progress, const std::function<void(const std::string&)>& logLine);
#endif
// The Lite's fixed shape per category (owner, 2026-12-10): its layers, the sections of each biquad layer in order, the FIR taps
struct Shape {
    std::string_view category;
    std::vector<std::string> layers;
    std::vector<int> sections;
    int taps;
};
const Shape shapes[] = {
    {"clean", {"biquad", "clip", "kfir", "biquad"}, {1, 1}, 4},
    {"crunch", {"biquad", "clip", "kfir", "biquad"}, {2, 1}, 4},
    {"high gain", {"biquad", "clip", "kfir", "clip", "biquad"}, {2, 2}, 8},
    {"overdrive", {"biquad", "clip", "kfir", "biquad"}, {2, 1}, 4},
    {"distortion", {"biquad", "clip", "kfir", "biquad"}, {2, 2}, 4},
    {"fuzz", {"biquad", "clip", "kfir", "clip", "biquad"}, {1, 1}, 4},
    {"power", {"biquad", "clip", "biquad", "clip", "fir", "clip"}, {1, 1}, 4},
};

Result fit(Kind kind, Pool pool, const std::string& start, int threads, const std::atomic<bool>& cancel,
           const std::function<void(const Progress&)>& progress, const std::function<void(const std::string&)>& logLine) {
    directRun = true;
#if defined(LITEFIT_HAS_LANES)
#if defined(LIVEWDF_HAS_AVX2_KERNELS)
    if (directFit() && &wdf::detail::runtimeKernels() == &wdf::detail::avx2Kernels)
#else
    if (directFit())
#endif
        return fitLanes(kind, std::move(pool), start, threads, cancel, progress, logLine);
#endif
    using Clock = std::chrono::steady_clock;
    const auto log = [&](const std::string& line) { if (logLine) logLine(line); };
    Recipe r = recipe(kind);
    const auto began = Clock::now();
    auto stageBegan = began;
    Setting plan = setting(kind);
    r.curvePoints = plan.points ? plan.points : r.curvePoints;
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
        // autolite.view: a device pool leads with its first level knob (the low-volume rows read column 0); an eq pool drops the
        // switches it holds still; amp pools come in the generator's order
        const int P = pool.pieces();
        const auto column = [&](size_t j, int i) { return pool.positions[static_cast<size_t>(i) * pool.knobs.size() + j]; };
        std::vector<size_t> order;
        for (size_t j = 0; j < pool.knobs.size() && kind != Kind::preamp && kind != Kind::power; j++)
            if (pool.knobs[j].level && order.empty())
                order.push_back(j);
        for (size_t j = 0; j < pool.knobs.size(); j++) {
            bool held = kind == Kind::eq && pool.knobs[j].isSwitch;
            for (int i = 1; held && i < P; i++)
                held = column(j, i) == column(j, 0);
            if ((order.empty() || j != order[0]) && !held)
                order.push_back(j);
        }
        std::vector<Knob> knobs;
        std::vector<float> positions;
        for (const size_t j : order)
            knobs.push_back(pool.knobs[j]);
        for (int i = 0; i < P; i++)
            for (const size_t j : order)
                positions.push_back(column(j, i));
        pool.knobs = knobs;
        pool.positions = std::move(positions);
        const int nk = static_cast<int>(knobs.size());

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
            if (kfirKnobs.empty())
                kfirKnobs.push_back(0);
        }
        if (const auto fixed = std::ranges::find(shapes, pool.category, &Shape::category); plan.layers.empty() && fixed != std::end(shapes))
            plan.layers = fixed->layers, plan.sections = fixed->sections, plan.taps = fixed->taps;
        shape = plan.layers.empty() ? shape : plan.layers;
        if (shape.size() >= maxLayers || r.curvePoints < 2 || r.curvePoints > maxCurve
            || std::ranges::any_of(shape, [](const std::string& name) { return std::ranges::find(modeName, name) == std::end(modeName); })
            || std::ranges::any_of(plan.sections, [](int n) { return n < 1 || n > sections; }) || plan.taps < 0 || plan.taps > kernelSize
            || plan.table < 2 || plan.table > 32) {
            result.message = "the setting's layers or points are out of range";
            return result;
        }
        r.eqLayer = r.eqLayer < std::ssize(shape) && shape[static_cast<size_t>(std::max(r.eqLayer, 0))] == "biquad" ? r.eqLayer : -1;
        const auto fresh = [&](const std::vector<std::string>& layers) {
            Model m(layers, knobs, kfirKnobs, r.curvePoints, gain);
            m.knobWarp = warp;
            m.zeroKnobs = zeroKnobs;
            m.tapCount = plan.taps ? plan.taps : kernelSize;
            m.tableN = plan.table;
            m.curvature = plan.curvature;
            m.biasEnv = false;
            for (size_t l = 0; l < layers.size() && m.tableN; l++)
                if (m.pattern[l] == clip) {  // its knots start on the rational curve u / (1 + |u|)
                    m.layer[l].table = static_cast<int>(m.theta.size());
                    m.names.emplace_back("layers." + std::to_string(l) + ".clip_table", m.layer[l].table);
                    for (int j = 0; j <= m.tableN; j++)
                        m.theta.push_back(tableRange * (2.0 * j / m.tableN - 1) / (1 + tableRange * std::abs(2.0 * j / m.tableN - 1)));
                }
            for (size_t l = 0, k = 0; l < layers.size(); l++) {
                if (m.pattern[l] == biquad && !plan.sections.empty())
                    m.sectionCount[l] = plan.sections[std::min(k++, plan.sections.size() - 1)];
                if (m.pattern[l] == fir)  // its start tap among the kept ones
                    std::swap(m.theta[static_cast<size_t>(m.layer[l].taps)], m.theta[static_cast<size_t>(m.layer[l].taps + kernelSize - m.tapCount)]);
            }
            m.eqLayer = r.eqLayer < 0 ? -1 : r.eqLayer + static_cast<int>(layers.size() - shape.size());  // past the inserted rect
            return m;
        };
        Model model = kind == Kind::power && plan.layers.empty() ? loadProfile(start, r.curvePoints) : fresh(shape);
        if (model.knobs.size() != knobs.size()) {
            result.message = "the pool's knobs do not match the shipped profile's";
            return result;
        }

        const Flat flat = flatten(pool);
        const Setting& set = plan;
        // the direct fit trains on the whole rendered list, best pieces first (bestPieces): Adam and the polarity draw from it
        std::vector<int> kept = flat.kept, heldOut = flat.heldOut;
        if (set.pieces) {
            kept.resize(static_cast<size_t>(P));
            std::iota(kept.begin(), kept.end(), 0);
            heldOut.clear();
        }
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
        if (r.lbfgsPieces || directPieces) {
            std::vector<int> pieces;
            if (directPieces) {
                pieces.assign(kept.begin(), kept.begin() + std::min(directPieces, K));
                // the subsets the start, the solve and the polarity take and Adam's draws go by list place: the list's best pieces
                // are put in an order of their content (FNV-1a of knobs, input and target), so any order of the same pieces fits alike
                std::vector<std::uint64_t> content(static_cast<size_t>(P), 14695981039346656037ull);
                const size_t length = static_cast<size_t>(pool.length), knobCount = pool.knobs.size();
                for (size_t i = 0; i < static_cast<size_t>(P); i++)
                    for (const auto part : {std::span(pool.positions).subspan(i * knobCount, knobCount), std::span(pool.input).subspan(i * length, length), std::span(pool.target).subspan(i * length, length)})
                        for (const auto byte : std::as_bytes(part))
                            content[i] = (content[i] ^ static_cast<std::uint64_t>(byte)) * 1099511628211ull;
                const auto byContent = [&](int a, int b) { return content[static_cast<size_t>(a)] < content[static_cast<size_t>(b)]; };
                std::ranges::sort(pieces, byContent);
                std::ranges::sort(kept, byContent);
                model.tied = false;
            }
            for (const int i : randperm(K, 0))
                if (static_cast<int>(pieces.size()) < r.lbfgsPieces && !directPieces)
                    pieces.push_back(kept[static_cast<size_t>(i)]);
            Batch first = directPieces ? kernel.batch(pool, pieces, 2 * chunk, chunk, true) : kernel.batch(pool, pieces, chunk, 0, false);
            if (kind != Kind::power) {  // a power amp starts from its shipped profile
                const auto seed = [&](Model seeded, const Pool& from, const std::vector<int>& on) {
                    if (!directPieces)
                        return seeded;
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
                    seeded.theta = lbfgs(seedObjective, seeded.theta, 200, [](int, double, int) {});
                    log("spectral seed dB^2 " + number(before) + " -> " + number(seedLoss(seeded, r, from, linear, response, nullptr, threads)));
                    return seeded;
                };
                // fastfit.drive_start: every clip's drive scaled alike over a grid, the output level matched, the best kept
                double best = INFINITY;
                const auto drive = [&](Model& candidate, double scale) {
                    candidate.tied = !directPieces;
                    for (size_t l = 0; l < candidate.pattern.size(); l++)
                        if (candidate.pattern[l] == clip) {
                            candidate.theta[static_cast<size_t>(candidate.layer[l].in)] += std::log(scale);
                            if (directPieces)  // directfit.scale_drives: the small-signal gain the seed fitted stays
                                candidate.theta[static_cast<size_t>(candidate.layer[l].out)] -= std::log(scale);
                        }
                };
                // successive halving (Jamieson and Talwalkar 2016): every start on an eighth of the pieces, the best three on all of them
                std::vector<int> few;
                for (size_t j = 0; j < pieces.size() && few.size() < std::max<size_t>(lanes, pieces.size() / 8 / lanes * lanes); j += 8)
                    few.push_back(pieces[j]);
                const Batch firstFew = directPieces ? kernel.batch(pool, few, 2 * chunk, chunk, true) : kernel.batch(pool, few, chunk, 0, false);
                std::vector<std::pair<Model, std::string>> starts;
                const auto score = [&](Model candidate, const std::vector<int>& on, const Batch& b, const std::string& name) {
                    const auto out = kernel.forward(candidate, pool, on, chunk);
                    double pp = 0, pt = 0;
                    for (size_t j = 0; j < on.size(); j++) {
                        const float* y = pool.target.data() + static_cast<size_t>(on[j] + 1) * static_cast<size_t>(pool.length) - chunk;
                        for (int t = 0; t < chunk; t++) {
                            const double p = out[j * chunk + static_cast<size_t>(t)];
                            pp += p * p;
                            pt += p * y[t];
                        }
                    }
                    candidate.theta[static_cast<size_t>(candidate.layer.back().out)] += std::log(pp <= 1e-12 ? 1.0 : std::clamp(pt / pp, .05, 20.0));
                    const double loss = kernel.evaluate(candidate, pool, b, nullptr);
                    log("drive_start " + name + " loss " + number(loss));
                    return std::pair{loss, std::move(candidate)};
                };
                const auto consider = [&](Model candidate, const std::string& name) { starts.emplace_back(std::move(candidate), name); };
                const bool measured = directPieces && !std::getenv("LIVEWDF_LITE_OLD_START");
                if (measured)
                    std::tie(best, model) = measuredStart(pool, pieces, first, kernel, shape, fresh, seed, log);
                const Model seeded = measured ? model : seed(fresh(shape), pool, pieces);
                stage("spectral seed", 0, 0);
                for (int i = 0; i < 13 && !measured; i++) {
                    Model candidate = seeded;
                    drive(candidate, .25 * std::pow(64.0, i / 12.0));
                    consider(candidate, "drive " + number(.25 * std::pow(64.0, i / 12.0)));
                }
                if (kind == Kind::drive && !measured) {  // a full-wave rectifier stage (octave fuzz) after the first filter, the clips near-linear
                    constexpr int rectAt = 3;
                    auto withRect = shape;
                    withRect.insert(withRect.begin() + rectAt, "rect");
                    const Model rectified = seed(fresh(withRect), pool, pieces);
                    Model front = fresh({shape.begin(), shape.begin() + rectAt});  // what the stage hears: its knee scale
                    std::copy_n(rectified.theta.begin(), front.curve, front.theta.begin());  // the same layout up to the stage, the knob curves last
                    std::copy(rectified.theta.begin() + rectified.curve, rectified.theta.end(), front.theta.begin() + front.curve);
                    const auto heard = kernel.forward(front, pool, pieces, chunk);
                    std::vector<double> levels(pieces.size());
                    for (size_t j = 0; j < pieces.size(); j++)
                        for (int t = 0; t < chunk; t++)
                            levels[j] += heard[j * chunk + static_cast<size_t>(t)] * heard[j * chunk + static_cast<size_t>(t)] / chunk;
                    std::sort(levels.begin(), levels.end());
                    const double median = std::sqrt(levels[levels.size() / 2]), quiet = std::sqrt(levels[levels.size() / 10]) / median;
                    for (int i = -3; i <= 2; i++)  // thresholds off centre by a tenth of the median, or a dead zone at the quiet tenth
                        for (const double dead : {0.0, quiet}) {
                            Model candidate = rectified;
                            drive(candidate, 1.0 / 16);
                            const double knee = std::clamp(median * std::pow(4.0, i), std::exp(-9.0), std::exp(2.0));
                            auto& at = candidate.layer[rectAt];
                            at.unit = median;
                            candidate.theta[static_cast<size_t>(at.rect + 2)] = dead ? dead : .1;
                            candidate.theta[static_cast<size_t>(at.rect + 3)] = dead ? dead : -.1;
                            candidate.theta[static_cast<size_t>(at.rect + 4)] = std::log(knee);
                            consider(candidate, "rect knee " + number(knee) + (dead ? " dead " + number(dead * median) : ""));
                        }
                    stage("rect seed", 0, 0);
                }
                std::vector<std::pair<double, size_t>> ranked;
                for (size_t i = 0; i < starts.size(); i++)
                    if (const double loss = score(starts[i].first, few, firstFew, starts[i].second + " (few)").first; !std::isnan(loss))
                        ranked.emplace_back(loss, i);
                std::sort(ranked.begin(), ranked.end());
                std::vector<size_t> finalists;  // the best three and each family's best (plain clip, rectifier): families only compete on all pieces
                for (const auto& [loss, i] : ranked) {
                    const auto family = starts[i].second.substr(0, starts[i].second.find(' ') + 1);
                    if (finalists.size() < 3 || std::ranges::none_of(finalists, [&](size_t f) { return starts[f].second.starts_with(family); }))
                        finalists.push_back(i);
                }
                for (const size_t i : finalists)
                    if (auto [loss, candidate] = score(starts[i].first, pieces, first, starts[i].second); loss < best) {
                        best = loss;
                        model = std::move(candidate);
                    }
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
            for (size_t l = model.pattern.size(); l-- > 0 && model.tableN;)
                if (model.pattern[l] == clip) {
                    std::vector<int> knots(static_cast<size_t>(model.tableN + 1));
                    std::iota(knots.begin(), knots.end(), model.layer[l].table);
                    stage("table solve", 0, solve(model, knots, 0, true));
                    break;
                }

            if (r.amount > 0 && directPieces) {  // the clip-amount term starts at the size of the rest of the loss: at its own scale it
                const double with = kernel.evaluate(model, pool, first, nullptr);  // outweighed the waveform tenfold
                kernel.setAmount(0);
                const double rest = kernel.evaluate(model, pool, first, nullptr), f = rest / std::max(with - rest, 1e-12);
                kernel.setAmount(r.amount * f);
                for (double& v : first.amountScale)
                    v *= f;
                log("clip amount term x" + number(f));
            }
            const Objective objective = [&](const Vec& x, Vec& g) {
                model.theta = x;
                return kernel.evaluate(model, pool, first, &g);
            };
            // the first sections low cuts (coupling caps) or low shelves (a tone stack): whichever fits the pieces better after a
            // short L-BFGS from the same start goes on, a low cut's zeros on the unit circle turn the bass by up to half a cycle
            constexpr int trialIterations = 15;
            if (directPieces) {
                std::vector<Model> trials;
                std::vector<double> loss;
                for (const bool shelf : {false, true}) {
                    trials.push_back(model);
                    std::swap(model, trials.back());
                    model.shelf = shelf;
                    for (size_t l = 0; shelf && l < model.pattern.size(); l++)  // the shelf starts as a cut where the low cut was
                        if (model.pattern[l] == biquad)
                            model.theta[static_cast<size_t>(model.layer[l].gain)] = rawBounded(-12, -18, 18);
                    model.theta = lbfgs(objective, model.theta, trialIterations, [](int, double, int) {});
                    loss.push_back(kernel.evaluate(model, pool, first, nullptr));
                    std::swap(model, trials.back());
                }
                model = trials[loss[1] < loss[0]];
                log("first sections " + std::string(model.shelf ? "low_shelf" : "low_cut") + ", trial loss low_cut " + number(loss[0]) + " low_shelf " + number(loss[1]));
            }
            int evaluations = 0;
            double lbfgsLoss = 0;
            model.theta = lbfgs(objective, model.theta, directPieces ? directIterations - trialIterations : r.lbfgsIterations, [&](int it, double loss, int evals) {
                report("L-BFGS", (evals - evaluations) * unit);
                evaluations = evals;
                lbfgsLoss = loss;
                log("lbfgs iter " + std::to_string(it) + " loss " + number(loss) + " evals " + std::to_string(evals) + " seconds " +
                    number(std::chrono::duration<double>(Clock::now() - began).count()) + " phase thread-s copy/forward/loss/backward/chain/reduce/amount" +
                    list(7, [](int i) { return number(phaseNs[i] * 1e-9); }));
            });
            report("L-BFGS", (1.25 * directIterations - evaluations) * unit);
            stage("L-BFGS", static_cast<double>(evaluations) * static_cast<double>(first.pieces.size()) * (directPieces ? 2 * chunk : chunk), lbfgsLoss);
            polarityCheck();
            for (size_t l = 0; l < model.pattern.size(); l++)
                for (size_t c = 1; model.tied && model.pattern[l] == kfir && c < size_t{1} << kfirKnobs.size(); c++)
                    std::copy_n(model.theta.begin() + model.layer[l].taps, kernelSize, model.theta.begin() + model.layer[l].taps + static_cast<std::ptrdiff_t>(c * kernelSize));
            model.tied = false;
        }

        // poolfit ADAM_STEPS: a fresh random batch every step (torch.randint, seed 7), cosine rate down to 5 %
        std::mt19937 generator(7);
        double adamLoss = 0, batchSeconds = 0;
        std::map<int, Target> prepared;  // a short list's targets, each piece prepared once
        const int length = std::min(set.length, pool.length), batchSize = set.batch;
        adam(model.theta, set.adam, r.rate, [&](int step, Vec& g) {
            std::vector<int> pick;
            for (int i = 0; i < batchSize; i++)
                pick.push_back(kept[generator() % static_cast<std::uint32_t>(K)]);
            const auto batchBegan = Clock::now();
            const Batch batch = kernel.batch(pool, pick, length, leadIn, true, set.pieces && K <= 512 ? &prepared : nullptr);
            batchSeconds += std::chrono::duration<double>(Clock::now() - batchBegan).count();
            adamLoss = kernel.evaluate(model, pool, batch, &g);
            log("adam step " + std::to_string(step) + " loss " + number(adamLoss));
            report("Adam", static_cast<double>(batchSize) * length);
        });
        log("Adam batch targets " + number(batchSeconds) + " s");
        stage("Adam", static_cast<double>(set.adam) * batchSize * length, adamLoss);
        polarityCheck();

        std::vector<int> unseen;  // up to 64 of the pieces flatten left out, spread over them
        for (size_t i = 0, n = std::min<size_t>(64, heldOut.size()); i < n; i++)
            unseen.push_back(heldOut[i * heldOut.size() / n]);
        const int scored = pool.length - leadIn;
        Stft spectra(11, 512, scored);
        const auto out = kernel.forward(model, pool, unseen, pool.length);
        double mel = 0;
        for (size_t i = 0; i < unseen.size(); i++)
            mel += melPercent(spectra, pool.target.data() + static_cast<size_t>(unseen[i] + 1) * static_cast<size_t>(pool.length) - scored,
                              out.data() + (i + 1) * static_cast<size_t>(pool.length) - scored);
        result.heldOutMel = unseen.empty() ? -1 : mel / static_cast<double>(unseen.size());
        result.profileJson = model.profileJson(pool.fullScaleVolts);
        result.outcome = Result::Outcome::ok;
        stage("held-out mel, export", 0, result.heldOutMel);
        return result;
    } catch (const Cancelled&) {
        result.outcome = Result::Outcome::cancelled;
        return result;
    }
}

}
