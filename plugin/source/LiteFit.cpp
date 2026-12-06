// The drive recipe of fit-tools/autolite.py, ported unchanged from its fitter (loss-balance-grid-2026-12-03/fitter/iir:
// fastfit.py's model and objective, poolfit.py's stages): pool view and flatten, drive_start, polarity, prune masks, L-BFGS
// with torch's strong-Wolfe search on 256 pieces, the knob FIR untied, Adam with a cosine rate on batches of 16.
// The gradient is hand-written: pieces sit in the lanes of a 4-wide vector, one thread runs a pack of four through the
// forward pass (every intermediate kept, float like the fitter), the loss and its gradient, then the reverse-time adjoints.
// Random draws use torch's CPU generator (mt19937), so a fit picks the pieces and batches the reference picks.
// The recipe's symmetry break is not here: drive_start replaces the model it touched, so it never reaches the fit.
#include "LiteFit.h"

#include <juce_dsp/juce_dsp.h>

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iterator>
#include <memory>
#include <random>
#include <regex>
#include <thread>

namespace livewdf::litefit {
namespace {

// autolite RECIPE["drive"] and the fitter's defaults it leaves in place
constexpr int skip = 8192, lbfgsPieces = 256, lbfgsIterations = 50, lbfgsHistory = 30, adamSteps = 1000, adamBatch = 16, flattenPerBin = 200;
constexpr double adamRate = .01, lowVolumeWeight = .05;
constexpr double wMse = .2, wEdge = .04, wEsr = 1, wMel = .05, satWave = 2, satEdge = 4, satThr = 1.5, satSoft = .25, wLevel = .002, wDc = 1,
                 balanceFloor = 1e-6;
constexpr int chunk = 8192, kernelSize = 32, sections = 5, signals = 3, curvePoints = 5, eqLayer = 5;
constexpr int fftOrder = 13, nfft = 1 << fftOrder, hop = 2048, frames = chunk / hop + 1, bins = nfft / 2 + 1, mels = 256;
constexpr int maxKnobs = 12, maxCorners = 8, clipValues = 11 + 5 * (signals + maxKnobs), lanes = 4, layers = 6;
constexpr double sampleRate = 48000, ln10 = 2.302585092994046, pi = 3.14159265358979323846;
enum Kind { biquad, clip, kfir };
constexpr Kind pattern[layers] = {biquad, clip, biquad, kfir, clip, biquad};
constexpr const char* patternName[] = {"biquad", "clip", "kfir"};
constexpr double sectionLo[] = {20, 40, 150, 150, 150}, sectionHi[] = {120, 1200, 6000, 20000, 20000};
constexpr double sectionFreq[] = {35, 180, 250, 500, 900}, sectionQ[] = {.707, .75, .9, .9, .9};
constexpr int sectionKind[] = {0, 1, 2, 2, 2};
constexpr const char* sectionType[] = {"low_cut", "low_shelf", "peak"};

struct Cancelled {};

double sigmoid(double z) { return 1 / (1 + std::exp(-z)); }
double bounded(double r, double lo, double hi) { return lo + (hi - lo) * sigmoid(r); }
double boundedSlope(double r, double lo, double hi) { const double s = sigmoid(r); return (hi - lo) * s * (1 - s); }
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
void sectionCoefficients(int s, double fr, double gr, double qr, double mf, double mg, double c[5], double dc[5][5]) {
    const D5 F = var(fr, 0), G = var(gr, 1), Q = var(qr, 2), MF = var(mf, 3), MG = var(mg, 4);
    const double lo = sectionLo[s], hi = sectionHi[s];
    D5 f = dexp(D5(std::log(lo)) + D5(std::log(hi) - std::log(lo)) * dsig(F));
    f = dclamp(f * dexp(MF * D5(std::log(2.0))), lo, hi);
    const D5 g = dclamp(D5(-18.0) + D5(36.0) * dsig(G) + MG * D5(6.0), -30, 30);
    const D5 q = dclamp(D5(.3) + D5(3.7) * dsig(Q), 1e-3, 1e30);
    const D5 w0 = D5(2 * pi / sampleRate) * f, cw = dcos(w0), sw = dsin(w0), alpha = sw / (D5(2.0) * q);
    const D5 A = dexp(g * D5(ln10 / 40.0)), one(1.0), two(2.0);
    D5 b0, b1, b2, a0, a1, a2;
    if (sectionKind[s] == 0) {
        b0 = (one + cw) * D5(.5); b1 = D5(0) - (one + cw); b2 = b0; a0 = one + alpha; a1 = D5(-2.0) * cw; a2 = one - alpha;
    } else if (sectionKind[s] == 1) {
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
inline V sigmoidv(V z) { return 1.0 / (1.0 + expv(-z)); }
template <typename F> V gather(F f) { V r; for (int i = 0; i < lanes; ++i) r.a[i] = f(i); return r; }

// ---------------------------------------------------------------- per evaluation and per piece derived values
struct Shared {
    const DriveModel* m;
    int nk, nkf;
    double lg, la, fa, sa, dlg, dla, dfa, dsa;
    double og[layers], dog[layers], p[layers][clipValues], dp[layers][11];
};

Shared derive(const DriveModel& m) {
    Shared s{};
    s.m = &m;
    s.nk = static_cast<int>(m.knobs.size());
    s.nkf = static_cast<int>(m.kfirKnobs.size());
    const double* c = m.theta.data() + m.control;
    s.lg = bounded(c[0], .25, 4); s.dlg = boundedSlope(c[0], .25, 4);
    s.la = bounded(c[1], .9, .9999); s.dla = boundedSlope(c[1], .9, .9999);
    s.fa = bounded(c[2], .2, .99); s.dfa = boundedSlope(c[2], .2, .99);
    s.sa = bounded(c[3], .9, .99995); s.dsa = boundedSlope(c[3], .9, .99995);
    const int nc = signals + s.nk;
    for (int l = 0; l < layers; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const double r = m.theta[static_cast<size_t>(at.out)], rc = std::clamp(r, std::log(1e-3), std::log(1e3));
        s.og[l] = std::exp(rc); s.dog[l] = r == rc ? s.og[l] : 0;
        if (pattern[l] != clip)
            continue;
        double *p = s.p[l], *d = s.dp[l];
        const auto th = [&](int i) { return m.theta[static_cast<size_t>(i)]; };
        const double ri = th(at.in), ric = std::clamp(ri, std::log(.1), std::log(64.0));
        p[0] = std::exp(ric); d[0] = ri == ric ? p[0] : 0;
        const double ob = sigmoid(th(at.over));
        p[1] = 1.5 * ob; d[1] = 1.5 * ob * (1 - ob);
        p[2] = bounded(th(at.threshold), .1, 1.5); d[2] = boundedSlope(th(at.threshold), .1, 1.5);
        p[3] = bounded(th(at.sharpness), 1, 12); d[3] = boundedSlope(th(at.sharpness), 1, 12);
        p[4] = bounded(th(at.shape), .25, 8); d[4] = boundedSlope(th(at.shape), .25, 8);
        p[5] = bounded(th(at.texture), 0, 2); d[5] = boundedSlope(th(at.texture), 0, 2);
        p[6] = bounded(th(at.leak), 0, .35); d[6] = boundedSlope(th(at.leak), 0, .35);
        p[7] = s.lg; p[8] = s.la; p[9] = s.og[l]; d[9] = s.dog[l];
        const double tb = std::tanh(th(at.bias));
        p[10] = 1.5 * tb; d[10] = 1.5 * (1 - tb * tb);
        for (int j = 0; j < 5; j++)
            for (int k = 0; k < nc; k++)
                p[11 + j * nc + k] = 2 * std::tanh(th(at.mix + j * nc + k));
    }
    return s;
}

struct Lane {
    double k[maxKnobs];
    int ki[maxKnobs], kd[maxKnobs];
    double kf[maxKnobs], kdf[maxKnobs];  // knob curve index and fraction at the position and at the default
    double coef[layers][sections][5], dcoef[layers][sections][5][5], lev[layers];
    double w[maxCorners], taps[kernelSize], base[layers][5];
    double gcoef[layers][sections][5], glev[layers], gog[layers], gtaps[kernelSize], gk[maxKnobs], gp[layers][clipValues];
};

void deriveLane(Lane& ln, const Shared& s, const float* pos) {
    const DriveModel& m = *s.m;
    const double* curve = m.theta.data() + m.curve;
    for (int j = 0; j < s.nk; j++) {
        const auto at = [&](double p, int& i, double& f) {
            const double x = std::clamp(p, 0.0, 1.0) * (curvePoints - 1);
            i = std::min(static_cast<int>(std::floor(x)), curvePoints - 2);
            f = x - i;
            const double* c = curve + j * curvePoints;
            return c[i] + (c[i + 1] - c[i]) * f;
        };
        ln.k[j] = at(pos[j], ln.ki[j], ln.kf[j]) - at(m.knobs[static_cast<size_t>(j)].defaultValue, ln.kd[j], ln.kdf[j]);
    }
    for (int l = 0; l < layers; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        const double* th = m.theta.data();
        if (pattern[l] == biquad) {
            const double *eq = th + at.eq, *lm = th + at.level;
            for (int sec = 0; sec < sections; sec++) {
                double mg = 0, mf = 0;
                for (int j = 0; j < s.nk; j++) {
                    mg += eq[(sec * 2 + 0) * s.nk + j] * ln.k[j];
                    mf += eq[(sec * 2 + 1) * s.nk + j] * ln.k[j];
                }
                sectionCoefficients(sec, th[at.freq + sec], th[at.gain + sec], th[at.q + sec], mf, mg, ln.coef[l][sec], ln.dcoef[l][sec]);
            }
            double e = 0;
            for (int j = 0; j < s.nk; j++)
                e += lm[j] * ln.k[j];
            ln.lev[l] = std::pow(10.0, e);  // LEVEL_DB / 20 = 1
        } else if (pattern[l] == kfir) {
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
        } else {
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
    std::memset(ln.gtaps, 0, sizeof ln.gtaps); std::memset(ln.gk, 0, sizeof ln.gk); std::memset(ln.gp, 0, sizeof ln.gp);
}

// ---------------------------------------------------------------- the mel term: 8192-point frames, hop 2048, 256 HTK bands
struct MelBank {
    std::vector<int> k0, k1;
    std::vector<double> w, hann;
    MelBank() : k0(mels, bins), k1(mels, 0), w(static_cast<size_t>(mels) * bins), hann(nfft) {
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
        for (int n = 0; n < nfft; n++)
            hann[static_cast<size_t>(n)] = .5 - .5 * std::cos(2 * pi * n / nfft);
    }
};
const MelBank& melBank() {
    static const MelBank bank;
    return bank;
}
int reflect(int j) { return j < 0 ? -j : j >= chunk ? 2 * (chunk - 1) - j : j; }

// ---------------------------------------------------------------- one thread's buffers, [time][lane]
struct Work {
    int n = 0;
    std::vector<float> x, out, f3, g, y, gate, c[signals], gc[signals], s[layers][sections + 1], d[layers], r[layers];
    juce::dsp::FFT fft{fftOrder};
    std::vector<float> spectrum = std::vector<float>(2 * nfft);
    std::vector<double> pad = std::vector<double>(chunk + nfft), gpad = std::vector<double>(chunk + nfft), frame = std::vector<double>(chunk),
                        lm = std::vector<double>(mels * frames), kept = std::vector<double>(static_cast<size_t>(frames) * bins * 2);
    void resize(int samples) {
        if (n == samples)
            return;
        n = samples;
        const size_t size = static_cast<size_t>(samples) * lanes;
        for (auto* v : {&x, &out, &f3, &g, &y, &gate})
            v->assign(size, 0);
        for (int i = 0; i < signals; i++) {
            c[i].assign(size, 0);
            gc[i].assign(size, 0);
        }
        for (int l = 0; l < layers; l++) {
            for (int j = 0; j < (pattern[l] == biquad ? sections + 1 : 1); j++)
                s[l][j].assign(size, 0);
            if (pattern[l] == clip) {
                d[l].assign(size, 0);
                r[l].assign(size, 0);
            }
        }
    }
    // log-mel of one chunk into lm [mels][frames]; the spectra stay in kept for the adjoint
    void logMel(const double* audio, double* into, bool keep) {
        const MelBank& mb = melBank();
        for (int i = 0; i < chunk + nfft; i++)
            pad[static_cast<size_t>(i)] = audio[reflect(i - nfft / 2)];
        for (int f = 0; f < frames; f++) {
            for (int i = 0; i < nfft; i++)
                spectrum[static_cast<size_t>(i)] = static_cast<float>(pad[static_cast<size_t>(f * hop + i)] * mb.hann[static_cast<size_t>(i)]);
            fft.performRealOnlyForwardTransform(spectrum.data(), true);
            double power[bins];
            for (int k = 0; k < bins; k++) {
                const double re = spectrum[static_cast<size_t>(2 * k)], im = spectrum[static_cast<size_t>(2 * k + 1)];
                power[k] = re * re + im * im;
                if (keep) {
                    kept[static_cast<size_t>((f * bins + k) * 2)] = re;
                    kept[static_cast<size_t>((f * bins + k) * 2 + 1)] = im;
                }
            }
            for (int b = 0; b < mels; b++) {
                double sum = 0;
                const double* wb = mb.w.data() + static_cast<size_t>(b) * bins;
                for (int k = mb.k0[static_cast<size_t>(b)]; k < mb.k1[static_cast<size_t>(b)]; k++)
                    sum += wb[k] * power[k];
                into[b * frames + f] = std::log1p(sum);
            }
        }
    }
};

// ---------------------------------------------------------------- targets: what prepare_target folds into weights
struct Target {
    std::vector<float> gate;  // per scored sample
    std::vector<double> power, mean, gatedPower, levelDb;  // per chunk
    std::vector<double> mel;  // per chunk [mels][frames]
};
struct Row {
    double a, b, c, d, z, weight, den;  // wave weight a + b gate, edge weight c + d gate gate', z, row weight, dc denominator
};
struct Batch {
    std::vector<int> pieces;
    int samples = 0, leadIn = 0, chunks = 0;
    std::vector<Target> targets;
    std::vector<Row> rows;
};

const float* scored(const Pool& pool, const Batch& b, size_t slot) {
    return pool.target.data() + static_cast<size_t>(b.pieces[slot]) * static_cast<size_t>(pool.length) + static_cast<size_t>(pool.length - b.samples + b.leadIn);
}

// ---------------------------------------------------------------- one pack of four pieces
struct Acc {
    std::vector<double> g;
    double gctl[4] = {}, gp[layers][clipValues] = {}, gog[layers] = {};
    void reset(size_t size) {
        g.assign(size, 0);
        std::fill(std::begin(gctl), std::end(gctl), 0);
        std::memset(gp, 0, sizeof gp);
        std::fill(std::begin(gog), std::end(gog), 0);
    }
};

struct Pack {
    const Shared& s;
    Work& w;
    Lane* ln;
    const int N;

    float* at(std::vector<float>& v, int t) const { return v.data() + static_cast<size_t>(t) * lanes; }
    const float* at(const std::vector<float>& v, int t) const { return v.data() + static_cast<size_t>(t) * lanes; }

    void controls() {
        V s0, s1, s2;
        for (int t = 0; t < N; t++) {
            const V x = load(at(w.x, t)), ax = root(x * x + 1e-6);
            s0 = (1 - s.la) * (x * s.lg) + s.la * s0;
            s1 = (1 - s.fa) * ax + s.fa * s1;
            s2 = (1 - s.sa) * ax + s.sa * s2;
            store(at(w.c[0], t), s0); store(at(w.c[1], t), s1); store(at(w.c[2], t), s2);
        }
    }
    V scale(int l) const { return gather([&](int i) { return ln[i].lev[l] * s.og[l] * (l == layers - 1 ? s.m->polarity : 1.0); }); }
    V coef(int l, int sec, int c) const { return gather([&](int i) { return ln[i].coef[l][sec][c]; }); }
    void biquadForward(int l, std::vector<float>& out) {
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
    void kfirForward(int l, std::vector<float>& out) {
        V tp[kernelSize];
        for (int j = 0; j < kernelSize; j++)
            tp[j] = gather([&](int i) { return ln[i].taps[j]; });
        const double og = s.og[l];
        for (int t = 0; t < N; t++) {
            V a;
            for (int j = std::max(0, kernelSize - 1 - t); j < kernelSize; j++)
                a += tp[j] * load(at(w.s[l][0], t - (kernelSize - 1) + j));
            store(at(w.f3, t), a);
            store(at(out, t), a * og);
        }
    }
    V base(int l, int j) const { return gather([&](int i) { return ln[i].base[l][j]; }); }
    void clipForward(int l, std::vector<float>& out) {
        const int nc = signals + s.nk;
        const double* p = s.p[l];
        const double* m = p + 11;
        V bs[5];
        for (int j = 0; j < 5; j++)
            bs[j] = base(l, j);
        const double restAbs = std::sqrt(p[10] * p[10] + 1e-6);
        V previous, restore;
        for (int t = 0; t < N; t++) {
            const V c0 = load(at(w.c[0], t)), c1 = load(at(w.c[1], t)), c2 = load(at(w.c[2], t));
            V mv[5];
            for (int j = 0; j < 5; j++)
                mv[j] = bs[j] + m[j * nc] * c0 + m[j * nc + 1] * c1 + m[j * nc + 2] * c2;
            const V d = load(at(w.s[l][0], t)) * p[0] * atLeast(1.0 + mv[0], .25);
            const V sp = d + p[1] * atLeast(1.0 + mv[3], 0) * (d - previous);
            const V sb = sp + p[10] + mv[4], sa = root(sb * sb + 1e-6);
            const V gate = sigmoidv((sa - p[2] * atLeast(1.0 + mv[1], .25)) * p[3]);
            const V sh = p[4] * atLeast(1.0 + mv[2] + p[5] * gate, .25);
            const V cl = sb / (1.0 + sh * sa) - p[10] / (1.0 + sh * restAbs);
            restore = p[8] * restore + (1.0 - p[8]) * ((sp - cl) * p[7]);
            store(at(out, t), (cl + p[6] * restore) * p[9]);
            store(at(w.d[l], t), d);
            store(at(w.r[l], t), restore);
            previous = d;
        }
    }

    void biquadBackward(int l, bool needInputGradient) {
        {
            const V sc = scale(l);
            V acc;
            for (int t = 0; t < N; t++) {
                const V gv = load(at(w.g, t));
                acc += gv * load(at(w.s[l][sections], t));
                store(at(w.g, t), gv * sc);
            }
            const double pl = l == layers - 1 ? s.m->polarity : 1.0;
            for (int i = 0; i < lanes; i++) {
                ln[i].glev[l] += acc.a[i] * s.og[l] * pl;
                ln[i].gog[l] += acc.a[i] * ln[i].lev[l] * pl;
            }
        }
        for (int sec = sections - 1; sec >= 0; sec--) {
            const V b0 = coef(l, sec, 0), b1 = coef(l, sec, 1), b2 = coef(l, sec, 2), a1 = coef(l, sec, 3), a2 = coef(l, sec, 4);
            V u1, u2, s0, s1, s2, t1, t2;
            const auto& x = w.s[l][sec];
            const auto& y = w.s[l][sec + 1];
            const bool gx = needInputGradient || sec > 0;
            for (int t = N - 1; t >= 0; t--) {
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
    void kfirBackward(int l) {
        V tp[kernelSize], gt[kernelSize], ga;
        for (int j = 0; j < kernelSize; j++)
            tp[j] = gather([&](int i) { return ln[i].taps[j]; });
        const double og = s.og[l];
        for (int t = 0; t < N; t++) {
            const V gv = load(at(w.g, t));
            ga += gv * load(at(w.f3, t));
            const V gf = gv * og;
            for (int j = std::max(0, kernelSize - 1 - t); j < kernelSize; j++)
                gt[j] += gf * load(at(w.s[l][0], t - (kernelSize - 1) + j));
        }
        for (int t = 0; t < N; t++) {  // ascending in place: the gradient at t only reads t and later
            V a;
            for (int j = std::max(0, t + (kernelSize - 1) - (N - 1)); j < kernelSize; j++)
                a += tp[j] * load(at(w.g, t + (kernelSize - 1) - j));
            store(at(w.g, t), a * og);
        }
        for (int i = 0; i < lanes; i++) {
            ln[i].gog[l] += ga.a[i];
            for (int j = 0; j < kernelSize; j++)
                ln[i].gtaps[j] += gt[j].a[i];
        }
    }
    void clipBackward(int l, bool first) {
        const int nc = signals + s.nk;
        const double* p = s.p[l];
        const double* m = p + 11;
        V bs[5], acc[11], sig[5 * signals], tot[5], carryR, carryD;
        for (int j = 0; j < 5; j++)
            bs[j] = base(l, j);
        const double restAbs = std::sqrt(p[10] * p[10] + 1e-6);
        for (int t = N - 1; t >= 0; t--) {
            const V cc[signals] = {load(at(w.c[0], t)), load(at(w.c[1], t)), load(at(w.c[2], t))};
            V mv[5];
            for (int j = 0; j < 5; j++)
                mv[j] = bs[j] + m[j * nc] * cc[0] + m[j * nc + 1] * cc[1] + m[j * nc + 2] * cc[2];
            const V d = load(at(w.d[l], t)), dprev = t > 0 ? load(at(w.d[l], t - 1)) : V{};
            const V r = load(at(w.r[l], t)), rprev = t > 0 ? load(at(w.r[l], t - 1)) : V{};
            const V bf = atLeast(1.0 + mv[3], 0), be = p[1] * bf;
            const V sp = d + be * (d - dprev);
            const V sb = sp + p[10] + mv[4], sa = root(sb * sb + 1e-6);
            const V mtt = 1.0 + mv[1], thr = p[2] * atLeast(mtt, .25);
            const V gate = sigmoidv((sa - thr) * p[3]);
            const V mm = 1.0 + mv[2] + p[5] * gate, mmc = atLeast(mm, .25), sh = p[4] * mmc;
            const V iden = 1.0 / (1.0 + sh * sa), iden0 = 1.0 / (1.0 + sh * restAbs), c1 = sb * iden, c0 = p[10] * iden0, cl = c1 - c0;
            const V uu = (sp - cl) * p[7];
            const V go = load(at(w.g, t));
            acc[9] += go * (cl + p[6] * r);
            V gcl = go * p[9];
            const V gr = gcl * p[6] + carryR;
            acc[6] += gcl * r;
            acc[8] += gr * (rprev - uu);
            const V gu = gr * (1.0 - p[8]);
            carryR = p[8] * gr;
            acc[7] += gu * (sp - cl);
            V gsp = gu * p[7];
            gcl -= gu * p[7];
            V gsb = gcl * iden;
            const V gden = -gcl * c1 * iden, gden0 = gcl * c0 * iden0;
            const V gsh = gden * sa + gden0 * restAbs;
            V gsa = gden * sh;
            acc[10] -= gcl * iden0 - gden0 * sh * p[10] * (1.0 / restAbs);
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
            store(at(w.g, t), gd * p[0] * drive);
            acc[0] += gd * xv * drive;
            const V gdm = above(1.0 + mv[0], .25, gd * xv * p[0]);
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
            for (int k = 0; k < 11; k++)
                gp[k] += acc[k].a[i];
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
    void controlsBackward(double gctl[4]) {
        const double al[3] = {s.la, s.fa, s.sa};
        V u0, u1, u2, da[3], dg;
        for (int t = N - 1; t >= 0; t--) {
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
    double loss(const Batch& b, const Row* rows, const Target* tg, int R) {
        const int nch = b.chunks, lead = N - nch * chunk;
        std::fill(w.g.begin(), w.g.begin() + static_cast<std::ptrdiff_t>(lead) * lanes, 0.0f);
        double total = 0;
        const MelBank& mb = melBank();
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
                total += r.weight * z * std::log1p(wv / z) + r.weight * edge.a[i];
                cw.a[i] = r.weight * z / (z + wv);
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
            const double count = static_cast<double>(R) * mels * frames;
            for (int lane = 0; lane < lanes; lane++) {
                for (int t = 0; t < chunk; t++)
                    w.frame[static_cast<size_t>(t)] = w.out[static_cast<size_t>(o + t) * lanes + static_cast<size_t>(lane)];
                w.logMel(w.frame.data(), w.lm.data(), true);
                const double* tm = tg[lane].mel.data() + static_cast<size_t>(c) * mels * frames;
                std::fill(w.gpad.begin(), w.gpad.end(), 0.0);
                for (int f = 0; f < frames; f++) {
                    double gP[bins] = {};
                    for (int b2 = 0; b2 < mels; b2++) {
                        const double lm = w.lm[static_cast<size_t>(b2 * frames + f)], delta = lm - tm[b2 * frames + f];
                        total += wMel * std::fabs(delta) / count;
                        const double gm = (delta > 0 ? 1.0 : delta < 0 ? -1.0 : 0.0) * wMel / count / std::exp(lm);  // 1 / (1 + mel)
                        const double* wb = mb.w.data() + static_cast<size_t>(b2) * bins;
                        for (int k = mb.k0[static_cast<size_t>(b2)]; k < mb.k1[static_cast<size_t>(b2)]; k++)
                            gP[k] += wb[k] * gm;
                    }
                    const double* X = w.kept.data() + static_cast<size_t>(f) * bins * 2;
                    for (int k = 0; k < bins; k++) {
                        w.spectrum[static_cast<size_t>(2 * k)] = static_cast<float>(gP[k] * X[2 * k]);
                        w.spectrum[static_cast<size_t>(2 * k + 1)] = static_cast<float>(gP[k] * X[2 * k + 1]);
                    }
                    w.spectrum[0] *= 2;  // DC and Nyquist appear once in the inverse sum, twice in d|X|^2/dx
                    w.spectrum[1] = 0;
                    w.spectrum[2 * (bins - 1)] *= 2;
                    w.spectrum[2 * (bins - 1) + 1] = 0;
                    w.fft.performRealOnlyInverseTransform(w.spectrum.data());
                    for (int i = 0; i < nfft; i++)
                        w.gpad[static_cast<size_t>(f * hop + i)] += w.spectrum[static_cast<size_t>(i)] * double(nfft) * mb.hann[static_cast<size_t>(i)];
                }
                std::fill(w.frame.begin(), w.frame.end(), 0.0);
                for (int i = 0; i < chunk + nfft; i++)
                    w.frame[static_cast<size_t>(reflect(i - nfft / 2))] += w.gpad[static_cast<size_t>(i)];
                for (int t = 0; t < chunk; t++)
                    w.g[static_cast<size_t>(o + t) * lanes + static_cast<size_t>(lane)] += static_cast<float>(w.frame[static_cast<size_t>(t)]);
            }
        }
        return total;
    }

    // the model over the pack's pieces; with a batch also the loss and every gradient
    double run(const Pool& pool, const int* pieces, const Batch* b, int slot0, int R, double gctl[4]) {
        const size_t L = static_cast<size_t>(pool.length);
        for (int i = 0; i < lanes; i++) {
            deriveLane(ln[i], s, pool.positions.data() + static_cast<size_t>(pieces[i]) * static_cast<size_t>(s.nk));
            const float* src = pool.input.data() + static_cast<size_t>(pieces[i]) * L + (L - static_cast<size_t>(N));
            for (int t = 0; t < N; t++)
                w.x[static_cast<size_t>(t) * lanes + static_cast<size_t>(i)] = src[t];
        }
        w.s[0][0] = w.x;
        controls();
        biquadForward(0, w.s[1][0]);
        clipForward(1, w.s[2][0]);
        biquadForward(2, w.s[3][0]);
        kfirForward(3, w.s[4][0]);
        clipForward(4, w.s[5][0]);
        biquadForward(5, w.out);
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
        const double total = loss(*b, b->rows.data() + static_cast<size_t>(slot0) * static_cast<size_t>(b->chunks), tg, R);
        biquadBackward(5, true);
        clipBackward(4, true);
        kfirBackward(3);
        biquadBackward(2, true);
        clipBackward(1, false);
        biquadBackward(0, false);
        controlsBackward(gctl);
        return total;
    }
};

// ---------------------------------------------------------------- per-lane and shared chain rule into theta
void laneChain(const Shared& s, const Lane& a, Acc& acc) {
    const DriveModel& m = *s.m;
    double gk[maxKnobs];
    std::copy_n(a.gk, s.nk, gk);
    for (int l = 0; l < layers; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        acc.gog[l] += a.gog[l];
        if (pattern[l] == biquad) {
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
        } else if (pattern[l] == kfir) {
            for (int c = 0; c < 1 << s.nkf; c++)
                for (int j = 0; j < kernelSize; j++)
                    acc.g[static_cast<size_t>(at.taps + (m.tied ? 0 : c) * kernelSize + j)] += a.w[c] * a.gtaps[j];
        } else {
            for (int i = 0; i < 11 + 5 * (signals + s.nk); i++)
                acc.gp[l][i] += a.gp[l][i];
        }
    }
    for (int j = 0; j < s.nk; j++) {
        double* c = acc.g.data() + m.curve + j * curvePoints;
        c[a.ki[j]] += gk[j] * (1 - a.kf[j]); c[a.ki[j] + 1] += gk[j] * a.kf[j];
        c[a.kd[j]] -= gk[j] * (1 - a.kdf[j]); c[a.kd[j] + 1] -= gk[j] * a.kdf[j];
    }
}

// shared values' chain rule and the prune masks (fastfit.prune at the recipe's eq layer)
void sharedChain(const Shared& s, Acc& acc) {
    const DriveModel& m = *s.m;
    const int nc = signals + s.nk;
    double* g = acc.g.data();
    double glg = acc.gctl[0], gla = acc.gctl[1];
    for (int l = 0; l < layers; l++) {
        const auto& at = m.layer[static_cast<size_t>(l)];
        double gog = acc.gog[l];
        if (pattern[l] == clip) {
            const double *gp = acc.gp[l], *d = s.dp[l];
            g[at.in] += gp[0] * d[0]; g[at.over] += gp[1] * d[1]; g[at.threshold] += gp[2] * d[2]; g[at.sharpness] += gp[3] * d[3];
            g[at.shape] += gp[4] * d[4]; g[at.texture] += gp[5] * d[5]; g[at.leak] += gp[6] * d[6];
            glg += gp[7]; gla += gp[8]; gog += gp[9];
            g[at.bias] += gp[10] * d[10];
            for (int j = 0; j < 5; j++)
                for (int k = 0; k < nc; k++) {
                    const double t = std::tanh(m.theta[static_cast<size_t>(at.mix + j * nc + k)]);
                    if (k < signals || j == 0)
                        g[at.mix + j * nc + k] += gp[11 + j * nc + k] * 2 * (1 - t * t);
                }
        }
        g[at.out] += gog * s.dog[l];
        if (pattern[l] == biquad && l != eqLayer)
            std::fill(g + at.eq, g + at.eq + sections * 2 * s.nk, 0.0);
    }
    g[m.control] += glg * s.dlg;
    g[m.control + 1] += gla * s.dla;
    g[m.control + 2] += acc.gctl[2] * s.dfa;
    g[m.control + 3] += acc.gctl[3] * s.dsa;
}

// ---------------------------------------------------------------- the evaluator: threads, buffers, batches
class Kernel {
public:
    Kernel(int threads, const std::atomic<bool>* cancel) : cancel_(cancel) {
        for (int i = 0; i < std::max(1, threads); i++)
            work_.push_back(std::make_unique<Work>());
    }

    Batch batch(const Pool& pool, std::vector<int> pieces, int samples, int leadIn, bool lowVolumeRows) {
        Batch b;
        b.pieces = std::move(pieces);
        b.samples = samples;
        b.leadIn = leadIn;
        b.chunks = (samples - leadIn) / chunk;
        const int nch = b.chunks, P = static_cast<int>(b.pieces.size());
        b.targets.resize(b.pieces.size());
        parallel(P, [&](Work& w, int i) {
            Target& T = b.targets[static_cast<size_t>(i)];
            const float* y = scored(pool, b, static_cast<size_t>(i));
            T.gate.resize(static_cast<size_t>(nch) * chunk);
            for (auto* v : {&T.power, &T.mean, &T.gatedPower, &T.levelDb})
                v->resize(static_cast<size_t>(nch));
            T.mel.resize(static_cast<size_t>(nch) * mels * frames);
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
                w.logMel(w.frame.data(), T.mel.data() + u * mels * frames, false);
            }
        });
        const int R = P * nch;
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
                const double pw = T.power[static_cast<size_t>(c)], scale = e / std::max(pw, balanceFloor * e);
                Row& r = b.rows[static_cast<size_t>(i * nch + c)];
                r.a = (wMse + wEsr / E) / n * scale;
                r.b = wMse * satWave / n * scale;
                r.c = wEdge / (n - R) * scale;
                r.d = wEdge * satEdge / (n - R) * scale;
                r.z = std::max(r.a * pw * chunk + r.b * T.gatedPower[static_cast<size_t>(c)], 1e-12);
                const float level = pool.positions[static_cast<size_t>(b.pieces[static_cast<size_t>(i)]) * pool.knobs.size()];
                r.weight = lowVolumeRows && level < .05f ? lowVolumeWeight : 1.0;
                r.den = std::max(pw, 1e-4);
            }
        return b;
    }

    double evaluate(const DriveModel& m, const Pool& pool, const Batch& b, std::vector<double>* gradient) {
        const Shared s = derive(m);
        const int P = static_cast<int>(b.pieces.size()), R = P * b.chunks;
        std::vector<Acc> accs(work_.size());
        std::vector<double> losses(work_.size(), 0.0);
        for (auto& a : accs)
            a.reset(m.theta.size());
        parallelPacks(P, [&](Work& w, size_t thread, int first) {
            w.resize(b.samples);
            Lane ln[lanes];
            Pack pack{s, w, ln, b.samples};
            Acc& acc = accs[thread];
            losses[thread] += pack.run(pool, b.pieces.data() + first, &b, first, R, acc.gctl);
            for (const auto& lane : ln)
                laneChain(s, lane, acc);
        });
        double loss = 0;
        for (const double l : losses)
            loss += l;
        if (gradient) {
            Acc& total = accs[0];
            for (size_t t = 1; t < accs.size(); t++) {
                for (size_t i = 0; i < total.g.size(); i++)
                    total.g[i] += accs[t].g[i];
                for (int i = 0; i < 4; i++)
                    total.gctl[i] += accs[t].gctl[i];
                for (int l = 0; l < layers; l++) {
                    total.gog[l] += accs[t].gog[l];
                    for (int i = 0; i < clipValues; i++)
                        total.gp[l][i] += accs[t].gp[l][i];
                }
            }
            sharedChain(s, total);
            *gradient = std::move(total.g);
        }
        return loss;
    }

    // the model's output over the last `samples` samples of each piece, [piece][samples]
    std::vector<float> forward(const DriveModel& m, const Pool& pool, std::vector<int> pieces, int samples) {
        const int P = static_cast<int>(pieces.size());
        while (pieces.size() % lanes)
            pieces.push_back(pieces.back());
        const Shared s = derive(m);
        std::vector<float> out(static_cast<size_t>(P) * static_cast<size_t>(samples));
        parallelPacks(static_cast<int>(pieces.size()), [&](Work& w, size_t, int first) {
            w.resize(samples);
            Lane ln[lanes];
            Pack pack{s, w, ln, samples};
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
        std::atomic<int> next{0};
        std::vector<std::thread> threads;
        for (size_t t = 0; t < work_.size(); t++)
            threads.emplace_back([&, t] {
                const juce::ScopedNoDenormals noDenormals;  // float adjoints decay into denormals, which cost 10-100x per operation
                for (int i; (i = next++) < jobs && !(cancel_ && *cancel_);)
                    job(*work_[t], i);
            });
        for (auto& thread : threads)
            thread.join();
        if (cancel_ && *cancel_)
            throw Cancelled{};
    }
    template <typename Job> void parallelPacks(int pieces, const Job& job) {
        std::atomic<int> next{0};
        std::vector<std::thread> threads;
        for (size_t t = 0; t < work_.size(); t++)
            threads.emplace_back([&, t] {
                const juce::ScopedNoDenormals noDenormals;  // float adjoints decay into denormals, which cost 10-100x per operation
                for (int p; (p = next++) < pieces / lanes && !(cancel_ && *cancel_);)
                    job(*work_[t], t, p * lanes);
            });
        for (auto& thread : threads)
            thread.join();
        if (cancel_ && *cancel_)
            throw Cancelled{};
    }

    const std::atomic<bool>* cancel_;
    std::vector<std::unique_ptr<Work>> work_;
};

// ---------------------------------------------------------------- torch's CPU generator
std::vector<int> randperm(int n, std::uint32_t seed) {
    std::mt19937 g(seed);
    std::vector<int> r(static_cast<size_t>(n));
    for (int i = 0; i < n; i++)
        r[static_cast<size_t>(i)] = i;
    for (int i = 0; i < n - 1; i++)
        std::swap(r[static_cast<size_t>(i)], r[static_cast<size_t>(i + static_cast<int>(g() % static_cast<std::uint32_t>(n - i)))]);
    return r;
}

// ---------------------------------------------------------------- L-BFGS: fastfit.lbfgs and torch's _strong_wolfe
using Vec = std::vector<double>;
double dot(const Vec& a, const Vec& b) {
    double s = 0;
    for (size_t i = 0; i < a.size(); i++)
        s += a[i] * b[i];
    return s;
}
Vec axpy(const Vec& x, double t, const Vec& d) {
    Vec r(x);
    for (size_t i = 0; i < r.size(); i++)
        r[i] += t * d[i];
    return r;
}
using Objective = std::function<double(const Vec&, Vec&)>;

double cubicInterpolate(double x1, double f1, double g1, double x2, double f2, double g2, const double* bounds = nullptr) {
    const double lo = bounds ? bounds[0] : std::min(x1, x2), hi = bounds ? bounds[1] : std::max(x1, x2);
    const double d1 = g1 + g2 - 3 * (f1 - f2) / (x1 - x2), d2s = d1 * d1 - g1 * g2;
    if (d2s < 0)
        return (lo + hi) / 2;
    const double d2 = std::sqrt(d2s);
    const double at = x1 <= x2 ? x2 - (x2 - x1) * ((g2 + d2 - d1) / (g2 - g1 + 2 * d2)) : x1 - (x1 - x2) * ((g1 + d2 - d1) / (g1 - g2 + 2 * d2));
    return std::min(std::max(at, lo), hi);
}

struct Step {
    double f;
    Vec g;
    double t;
    int evals;
};
Step strongWolfe(const Objective& obj, const Vec& x, double t, const Vec& d, double f, const Vec& g, double gtd) {
    constexpr double c1 = 1e-4, c2 = .9, toleranceChange = 1e-9;
    constexpr int maxLs = 25;
    double dNorm = 0;
    for (const double v : d)
        dNorm = std::max(dNorm, std::fabs(v));
    Vec gNew;
    double fNew = obj(axpy(x, t, d), gNew);
    int evals = 1;
    double gtdNew = dot(gNew, d);
    double tPrev = 0, fPrev = f, gtdPrev = gtd;
    Vec gPrev = g;
    bool done = false;
    int ls = 0;
    std::array<double, 2> br{}, brF{}, brGtd{};
    std::array<Vec, 2> brG;
    int size = 0;
    while (ls < maxLs) {
        if (fNew > f + c1 * t * gtd || (ls > 1 && fNew >= fPrev)) {
            br = {tPrev, t}; brF = {fPrev, fNew}; brG = {gPrev, gNew}; brGtd = {gtdPrev, gtdNew}; size = 2;
            break;
        }
        if (std::fabs(gtdNew) <= -c2 * gtd) {
            br[0] = t; brF[0] = fNew; brG[0] = gNew; size = 1; done = true;
            break;
        }
        if (gtdNew >= 0) {
            br = {tPrev, t}; brF = {fPrev, fNew}; brG = {gPrev, gNew}; brGtd = {gtdPrev, gtdNew}; size = 2;
            break;
        }
        const double bounds[2] = {t + .01 * (t - tPrev), t * 10};
        const double previous = t;
        t = cubicInterpolate(tPrev, fPrev, gtdPrev, t, fNew, gtdNew, bounds);
        tPrev = previous; fPrev = fNew; gPrev = gNew; gtdPrev = gtdNew;
        fNew = obj(axpy(x, t, d), gNew);
        evals++;
        gtdNew = dot(gNew, d);
        ls++;
    }
    if (ls == maxLs) {
        br = {0, t}; brF = {f, fNew}; brG = {g, gNew}; size = 2;
    }
    bool insufficient = false;
    int low = brF[0] <= brF[size - 1] ? 0 : 1, high = 1 - low;
    while (!done && ls < maxLs) {
        if (std::fabs(br[1] - br[0]) * dNorm < toleranceChange)
            break;
        t = cubicInterpolate(br[0], brF[0], brGtd[0], br[1], brF[1], brGtd[1]);
        const double bMax = std::max(br[0], br[1]), bMin = std::min(br[0], br[1]), eps = .1 * (bMax - bMin);
        if (std::min(bMax - t, t - bMin) < eps) {
            if (insufficient || t >= bMax || t <= bMin) {
                t = std::fabs(t - bMax) < std::fabs(t - bMin) ? bMax - eps : bMin + eps;
                insufficient = false;
            } else {
                insufficient = true;
            }
        } else {
            insufficient = false;
        }
        fNew = obj(axpy(x, t, d), gNew);
        evals++;
        gtdNew = dot(gNew, d);
        ls++;
        if (fNew > f + c1 * t * gtd || fNew >= brF[static_cast<size_t>(low)]) {
            br[static_cast<size_t>(high)] = t; brF[static_cast<size_t>(high)] = fNew; brG[static_cast<size_t>(high)] = gNew; brGtd[static_cast<size_t>(high)] = gtdNew;
            low = brF[0] <= brF[1] ? 0 : 1;
            high = 1 - low;
        } else {
            if (std::fabs(gtdNew) <= -c2 * gtd) {
                done = true;
            } else if (gtdNew * (br[static_cast<size_t>(high)] - br[static_cast<size_t>(low)]) >= 0) {
                br[static_cast<size_t>(high)] = br[static_cast<size_t>(low)]; brF[static_cast<size_t>(high)] = brF[static_cast<size_t>(low)];
                brG[static_cast<size_t>(high)] = brG[static_cast<size_t>(low)]; brGtd[static_cast<size_t>(high)] = brGtd[static_cast<size_t>(low)];
            }
            br[static_cast<size_t>(low)] = t; brF[static_cast<size_t>(low)] = fNew; brG[static_cast<size_t>(low)] = gNew; brGtd[static_cast<size_t>(low)] = gtdNew;
        }
    }
    return {brF[static_cast<size_t>(low)], brG[static_cast<size_t>(low)], br[static_cast<size_t>(low)], evals};
}

Vec lbfgs(const Objective& obj, Vec x, int iterations, const std::function<void(int, double, int)>& progress) {
    Vec g;
    double loss = obj(x, g);
    std::vector<Vec> steps, diffs;
    int evals = 1;
    for (int it = 0; it < iterations; it++) {
        Vec q(g.size());
        for (size_t i = 0; i < g.size(); i++)
            q[i] = -g[i];
        std::vector<double> alphas;
        for (size_t i = steps.size(); i-- > 0;) {
            const double alpha = dot(steps[i], q) / dot(diffs[i], steps[i]);
            for (size_t j = 0; j < q.size(); j++)
                q[j] -= alpha * diffs[i][j];
            alphas.push_back(alpha);
        }
        if (!steps.empty()) {
            const double h = dot(steps.back(), diffs.back()) / dot(diffs.back(), diffs.back());
            for (auto& v : q)
                v *= h;
        }
        for (size_t i = 0; i < steps.size(); i++) {
            const double c = alphas[steps.size() - 1 - i] - dot(diffs[i], q) / dot(diffs[i], steps[i]);
            for (size_t j = 0; j < q.size(); j++)
                q[j] += c * steps[i][j];
        }
        const double gtd = dot(g, q);
        if (gtd > -1e-9)
            break;
        double gAbs = 0;
        for (const double v : g)
            gAbs += std::fabs(v);
        const Step s = strongWolfe(obj, x, it || !steps.empty() ? 1.0 : std::min(1.0, 1.0 / gAbs), q, loss, g, gtd);
        Vec step(q.size()), diff(q.size());
        double stepMax = 0;
        for (size_t j = 0; j < q.size(); j++) {
            step[j] = s.t * q[j];
            x[j] += step[j];
            diff[j] = s.g[j] - g[j];
            stepMax = std::max(stepMax, std::fabs(step[j]));
        }
        if (dot(diff, step) > 1e-10) {
            steps.push_back(step);
            diffs.push_back(diff);
            if (static_cast<int>(steps.size()) > lbfgsHistory) {
                steps.erase(steps.begin());
                diffs.erase(diffs.begin());
            }
        }
        loss = s.f;
        g = s.g;
        evals += s.evals;
        progress(it, loss, evals);
        if (evals >= iterations * 1.25 || stepMax <= 1e-12)
            break;
    }
    return x;
}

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

DriveModel::DriveModel(std::vector<Knob> k, std::vector<int> kfirs) : knobs(std::move(k)), kfirKnobs(std::move(kfirs)) {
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
    for (int l = 0; l < layers; l++) {
        const std::string p = "layers." + std::to_string(l) + ".";
        auto& at = layer[static_cast<size_t>(l)];
        if (pattern[l] == biquad) {
            std::vector<double> f, g, q;
            for (int s = 0; s < sections; s++) {
                f.push_back(rawBounded(std::log(sectionFreq[s] / sectionLo[s]) / std::log(sectionHi[s] / sectionLo[s]), 0, 1));
                g.push_back(rawBounded(0, -18, 18));
                q.push_back(rawBounded(sectionQ[s], .3, 4));
            }
            at.freq = add(p + "biquad_freq_raw", f);
            at.gain = add(p + "biquad_gain_db_raw", g);
            at.q = add(p + "biquad_q_raw", q);
        }
        if (pattern[l] == clip) {
            at.mix = add(p + "control_mix_raw", std::vector<double>(static_cast<size_t>(6 * (signals + nk)), 0.0));
            at.in = add(p + "input_gain_raw", {std::log(4.25)});
            at.over = add(p + "overshoot_beta_raw", {-1.2});
        }
        at.out = add(p + "output_gain_raw", {0.0});
        if (pattern[l] == clip)
            at.bias = add(p + "clip_bias_raw", {0.0});
        if (pattern[l] == kfir) {
            std::vector<double> taps(static_cast<size_t>(kernelSize) << kfirKnobs.size(), 0.0);
            for (size_t c = 0; c < taps.size() / kernelSize; c++)
                taps[c * kernelSize + kernelSize - 1] = 1;
            at.taps = add(p + "kfir_taps", taps);
        }
        if (pattern[l] == biquad) {
            at.eq = add(p + "eq_mix", std::vector<double>(static_cast<size_t>(sections * 2 * nk), 0.0));
            at.level = add(p + "level_mix", std::vector<double>(static_cast<size_t>(nk), 0.0));
        }
        if (pattern[l] == clip) {
            at.shape = add(p + "clip_shape_raw", {rawBounded(1, .25, 8)});
            at.threshold = add(p + "clip_gate_threshold_raw", {rawBounded(.55, .1, 1.5)});
            at.sharpness = add(p + "clip_gate_sharpness_raw", {rawBounded(6, 1, 12)});
            at.texture = add(p + "texture_amount_raw", {rawBounded(0, 0, 2)});
            at.leak = add(p + "post_clip_low_leak_raw", {rawBounded(.04, 0, .35)});
        }
    }
    std::vector<double> curves;
    for (int j = 0; j < nk; j++)
        for (int i = 0; i < curvePoints; i++)
            curves.push_back(static_cast<double>(i) / (curvePoints - 1));
    curve = add("knob_curve", curves);
}

std::string DriveModel::profileJson() const {
    const int nk = static_cast<int>(knobs.size()), nc = signals + nk;
    const auto th = [&](int i) { return theta[static_cast<size_t>(i)]; };
    const Shared s = derive(*this);
    std::string layersJson;
    for (int l = 0; l < layers; l++) {
        const auto& at = layer[static_cast<size_t>(l)];
        const bool isClip = pattern[l] == clip;
        std::string sectionsJson = "[";
        for (int sec = 0; pattern[l] == biquad && sec < sections; sec++) {
            double c[5], unused[5][5];
            sectionCoefficients(sec, th(at.freq + sec), th(at.gain + sec), th(at.q + sec), 0, 0, c, unused);
            sectionsJson += std::string(sec ? ", " : "") + "{\"type\": \"" + sectionType[sectionKind[sec]] + "\", \"freq_hz\": " +
                number(std::exp(std::log(sectionLo[sec]) + std::log(sectionHi[sec] / sectionLo[sec]) * sigmoid(th(at.freq + sec)))) +
                ", \"gain_db\": " + number(bounded(th(at.gain + sec), -18, 18)) + ", \"q\": " + number(bounded(th(at.q + sec), .3, 4)) +
                ", \"b0\": " + number(c[0]) + ", \"b1\": " + number(c[1]) + ", \"b2\": " + number(c[2]) + ", \"a1\": " + number(c[3]) +
                ", \"a2\": " + number(c[4]) + ", \"knob_gain_db\": " + list(nk, [&](int j) { return number(6 * th(at.eq + sec * 2 * nk + j)); }) +
                ", \"knob_octaves\": " + list(nk, [&](int j) { return number(th(at.eq + (sec * 2 + 1) * nk + j)); }) +
                ", \"freq_min\": " + number(sectionLo[sec]) + ", \"freq_max\": " + number(sectionHi[sec]) + "}";
        }
        sectionsJson += "]";
        const double inputGain = isClip ? s.p[l][0] : 4.25;
        std::string json = "{\"branch_gain\": [1.0], \"branch_bias\": [0.0], \"fir_taps\": [" + list(kernelSize, [](int i) { return number(i ? 0 : .25); }) + "]" +
            ", \"input_gain\": " + number(inputGain) + ", \"overshoot_beta\": " + number(isClip ? s.p[l][1] : 1.5 * sigmoid(-1.2)) +
            ", \"output_gain\": " + number(s.og[l]) + ", \"clip_bias\": " + number(isClip ? s.p[l][10] : 0.0);
        if (pattern[l] == biquad)
            json += ", \"knob_level_db\": " + list(nk, [&](int j) { return number(20 * th(at.level + j)); });
        if (pattern[l] == kfir)
            json += ", \"kfir_knobs\": " + list(static_cast<int>(kfirKnobs.size()), [&](int i) { return std::to_string(kfirKnobs[static_cast<size_t>(i)]); }) +
                ", \"kfir_taps\": " + list(1 << kfirKnobs.size(), [&](int c) { return list(kernelSize, [&](int j) { return number(th(at.taps + c * kernelSize + j)); }); });
        json += std::string(", \"layer_mode\": \"") + patternName[pattern[l]] + "\", \"fir_enabled\": false, \"clip_enabled\": " + (isClip ? "true" : "false") +
            ", \"biquad_enabled\": " + (pattern[l] == biquad ? "true" : "false") + ", \"biquad_sections\": " + sectionsJson +
            ", \"post_clip_low_leak\": " + number(isClip ? s.p[l][6] : .04) +
            ", \"control_mix\": " + list(6, [&](int j) { return list(nc, [&](int k) { return number(isClip ? 2 * std::tanh(th(at.mix + j * nc + k)) : 0.0); }); }) +
            ", \"clip_shape\": " + number(isClip ? s.p[l][4] : 1.0) + ", \"clip_gate_threshold\": " + number(isClip ? s.p[l][2] : .55) +
            ", \"clip_gate_sharpness\": " + number(isClip ? s.p[l][3] : 6.0) + ", \"texture_amount\": " + number(isClip ? s.p[l][5] : 0.0) +
            ", \"edge_texture_amount\": 0.0, \"edge_texture_gain\": 4.0, \"hysteresis_amount\": 0.0, \"sag_amount\": 0.0, \"sag_decay\": 0.988}";
        layersJson += (l ? ",\n  " : "") + json;
    }
    return "{\"branches\": 1, \"kernel_size\": 32, \"num_layers\": 6, \"layer_pattern\": " + list(layers, [](int l) { return quoted(patternName[pattern[l]]); }) +
        ", \"features\": [\"bias_env\"], \"gain_scale\": " + number(polarity) + ",\n \"control\": {\"low_input_gain\": " + number(s.lg) +
        ", \"low_alpha\": " + number(s.la) + ", \"fast_env_alpha\": " + number(s.fa) + ", \"slow_env_alpha\": " + number(s.sa) + "},\n \"layers\": [" +
        layersJson + "],\n \"knobs\": " + list(nk, [&](int j) {
            return "{\"name\": " + quoted(knobs[static_cast<size_t>(j)].name) + ", \"default\": " + number(knobs[static_cast<size_t>(j)].defaultValue) +
                ", \"curve\": " + list(curvePoints, [&](int i) { return number(th(curve + j * curvePoints + i)); }) + "}";
        }) + "}\n";
}

double lossAndGradient(const DriveModel& model, const Pool& pool, const std::vector<int>& pieces, int samples, int leadIn, bool lowVolumeRows,
                       std::vector<double>* gradient, int threads) {
    Kernel kernel(threads, nullptr);
    return kernel.evaluate(model, pool, kernel.batch(pool, pieces, samples, leadIn, lowVolumeRows), gradient);
}

std::string fitDrive(Pool pool, int threads, const std::atomic<bool>& cancel, const std::function<void(const std::string&)>& log) {
    using Clock = std::chrono::steady_clock;
    auto began = Clock::now();
    const auto stage = [&](const char* name, double sampleGradients, double loss) {
        const double seconds = std::chrono::duration<double>(Clock::now() - began).count();
        log(std::string("stage ") + name + ": " + number(seconds) + " s, " + number(sampleGradients / seconds / 1e6) + " M sample-gradients/s, loss " + number(loss));
        began = Clock::now();
    };
    try {
        // autolite.view: the first level knob leads (the low-volume rows read column 0)
        const int nk = static_cast<int>(pool.knobs.size()), P = pool.pieces();
        std::vector<int> order;
        for (int j = 0; j < nk; j++)
            if (pool.knobs[static_cast<size_t>(j)].level && order.empty())
                order.push_back(j);
        for (int j = 0; j < nk; j++)
            if (order.empty() || j != order[0])
                order.push_back(j);
        std::vector<Knob> knobs;
        for (const int j : order)
            knobs.push_back(pool.knobs[static_cast<size_t>(j)]);
        std::vector<float> positions(pool.positions.size());
        for (int i = 0; i < P; i++)
            for (int j = 0; j < nk; j++)
                positions[static_cast<size_t>(i * nk + j)] = pool.positions[static_cast<size_t>(i * nk + order[static_cast<size_t>(j)])];
        pool.knobs = knobs;
        pool.positions = std::move(positions);

        // autolite.candidates("drive"): the knob FIR follows the tone knobs, else one tone knob and the gain knob
        const std::regex gainWord("gain|drive|dist|fuzz|sustain|attack|boost", std::regex::icase);
        std::vector<int> rest, tone;
        int gain = -1;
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
        std::vector<int> kfirKnobs(tone.begin(), tone.begin() + std::min<std::ptrdiff_t>(3, std::ssize(tone)));
        if (tone.size() < 2 && gain >= 0)
            kfirKnobs.push_back(gain);
        if (kfirKnobs.empty())
            kfirKnobs.push_back(0);

        // poolfit POOL_FLATTEN: per 6 dB bin of input level, at most 200 pieces
        std::vector<int> bin(static_cast<size_t>(P));
        for (int i = 0; i < P; i++) {
            const float* x = pool.input.data() + static_cast<size_t>(i) * static_cast<size_t>(pool.length) + skip;
            const int n = pool.length - skip;
            double sum = 0, sq = 0;
            for (int t = 0; t < n; t++)
                sum += x[t];
            const double mean = sum / n;
            for (int t = 0; t < n; t++)
                sq += (x[t] - mean) * (x[t] - mean);
            const double db = 20 * std::log10(std::sqrt(sq / (n - 1)) + 1e-9);
            bin[static_cast<size_t>(i)] = std::clamp(static_cast<int>(std::floor((db + 66) / 6)), 0, 10);
        }
        std::vector<int> kept;
        for (int b = 0; b <= 10; b++) {
            std::vector<int> members;
            for (int i = 0; i < P; i++)
                if (bin[static_cast<size_t>(i)] == b)
                    members.push_back(i);
            const auto perm = randperm(static_cast<int>(members.size()), 5);
            for (size_t i = 0; i < std::min<size_t>(perm.size(), flattenPerBin); i++)
                kept.push_back(members[static_cast<size_t>(perm[i])]);
        }
        const int K = static_cast<int>(kept.size());
        log("flatten: kept " + std::to_string(K) + " of " + std::to_string(P));

        Kernel kernel(threads, &cancel);
        std::vector<int> pieces;
        for (const int i : randperm(K, 0))
            if (static_cast<int>(pieces.size()) < lbfgsPieces)
                pieces.push_back(kept[static_cast<size_t>(i)]);
        const Batch first = kernel.batch(pool, pieces, chunk, 0, false);
        stage("pool view, flatten, targets", 0, 0);

        // fastfit.drive_start: every clip's drive scaled alike over a grid, the output level matched, the best kept
        DriveModel model(knobs, kfirKnobs);
        double best = INFINITY;
        for (int i = 0; i < 13; i++) {
            DriveModel candidate(knobs, kfirKnobs);
            for (int l = 0; l < layers; l++)
                if (pattern[l] == clip)
                    candidate.theta[static_cast<size_t>(candidate.layer[static_cast<size_t>(l)].in)] += std::log(.25 * std::pow(64.0, i / 12.0));
            const auto out = kernel.forward(candidate, pool, pieces, chunk);
            double pp = 0, pt = 0;
            for (size_t r = 0; r < pieces.size(); r++) {
                const float* y = pool.target.data() + static_cast<size_t>(pieces[r] + 1) * static_cast<size_t>(pool.length) - chunk;
                for (int t = 0; t < chunk; t++) {
                    const double p = out[r * chunk + static_cast<size_t>(t)];
                    pp += p * p;
                    pt += p * y[t];
                }
            }
            candidate.theta[static_cast<size_t>(candidate.layer[layers - 1].out)] += std::log(pp <= 1e-12 ? 1.0 : std::clamp(pt / pp, .05, 20.0));
            const double loss = kernel.evaluate(candidate, pool, first, nullptr);
            log("drive_start drive " + number(.25 * std::pow(64.0, i / 12.0)) + " loss " + number(loss));
            if (loss < best) {
                best = loss;
                model = candidate;
            }
        }
        {  // fastfit.fit polarity: the loudest quarter of the pieces, at the lag where model and target line up best
            const auto out = kernel.forward(model, pool, pieces, chunk);
            std::vector<double> power;
            for (const int piece : pieces) {
                const float* y = pool.target.data() + static_cast<size_t>(piece + 1) * static_cast<size_t>(pool.length) - chunk;
                double s = 0;
                for (int t = 0; t < chunk; t++)
                    s += static_cast<double>(y[t]) * y[t];
                power.push_back(s / chunk);
            }
            auto sorted = power;
            std::sort(sorted.begin(), sorted.end());
            const double at = .75 * static_cast<double>(sorted.size() - 1), frac = at - std::floor(at);
            const size_t lo = static_cast<size_t>(at);
            const double quantile = sorted[lo] + (lo + 1 < sorted.size() ? (sorted[lo + 1] - sorted[lo]) * frac : 0);
            double strongest = 0;
            for (int lag = -32; lag <= 32; lag++) {
                double sum = 0;
                for (size_t r = 0; r < pieces.size(); r++) {
                    if (power[r] < quantile)
                        continue;
                    const float* y = pool.target.data() + static_cast<size_t>(pieces[r] + 1) * static_cast<size_t>(pool.length) - chunk;
                    for (int t = 32; t < chunk - 32; t++)
                        sum += static_cast<double>(out[r * chunk + static_cast<size_t>(t + lag)]) * y[t];
                }
                if (std::fabs(sum) > std::fabs(strongest))
                    strongest = sum;
            }
            if (strongest < 0)
                model.polarity = -model.polarity;
        }
        stage("drive start", 26.0 * lbfgsPieces * chunk, best);

        const Objective objective = [&](const Vec& x, Vec& g) {
            model.theta = x;
            return kernel.evaluate(model, pool, first, &g);
        };
        int evaluations = 0;
        double lbfgsLoss = 0;
        model.theta = lbfgs(objective, model.theta, lbfgsIterations, [&](int it, double loss, int evals) {
            evaluations = evals;
            lbfgsLoss = loss;
            log("lbfgs iter " + std::to_string(it) + " loss " + number(loss) + " evals " + std::to_string(evals));
        });
        stage("L-BFGS", static_cast<double>(evaluations) * lbfgsPieces * chunk, lbfgsLoss);

        const auto polarityCheck = [&] {  // poolfit: the mel loss cannot tell an inverted fit
            std::vector<int> pick;
            for (int i = 0; i < K; i += std::max(1, K / 128))
                pick.push_back(kept[static_cast<size_t>(i)]);
            const auto out = kernel.forward(model, pool, pick, pool.length);
            double sum = 0;
            for (size_t r = 0; r < pick.size(); r++) {
                const float* y = pool.target.data() + static_cast<size_t>(pick[r]) * static_cast<size_t>(pool.length);
                for (int t = skip; t < pool.length; t++)
                    sum += static_cast<double>(out[r * static_cast<size_t>(pool.length) + static_cast<size_t>(t)]) * y[t];
            }
            if (sum < 0)
                model.polarity = -model.polarity;
        };
        polarityCheck();
        const int taps = model.layer[3].taps;
        for (size_t c = 1; c < size_t{1} << kfirKnobs.size(); c++)
            std::copy_n(model.theta.begin() + taps, kernelSize, model.theta.begin() + taps + static_cast<std::ptrdiff_t>(c * kernelSize));
        model.tied = false;

        // poolfit ADAM_STEPS: a fresh random batch every step (torch.randint, seed 7), cosine rate down to 5 %
        std::mt19937 generator(7);
        Vec m1(model.theta.size(), 0.0), m2(model.theta.size(), 0.0), g;
        double adamLoss = 0;
        for (int step = 0; step < adamSteps; step++) {
            const double rate = adamRate * (.05 + .95 * .5 * (1 + std::cos(pi * step / adamSteps)));
            std::vector<int> pick;
            for (int i = 0; i < adamBatch; i++)
                pick.push_back(kept[generator() % static_cast<std::uint32_t>(K)]);
            adamLoss = kernel.evaluate(model, pool, kernel.batch(pool, pick, pool.length, skip, true), &g);
            const double c1 = 1 - std::pow(.9, step + 1), c2 = std::sqrt(1 - std::pow(.999, step + 1));
            for (size_t i = 0; i < g.size(); i++) {
                m1[i] += (g[i] - m1[i]) * .1;
                m2[i] = m2[i] * .999 + .001 * g[i] * g[i];
                model.theta[i] -= rate / c1 * m1[i] / (std::sqrt(m2[i]) / c2 + 1e-8);
            }
            log("adam step " + std::to_string(step) + " loss " + number(adamLoss));
        }
        stage("Adam", static_cast<double>(adamSteps) * adamBatch * pool.length, adamLoss);
        polarityCheck();
        auto json = model.profileJson();
        stage("export", 0, 0);
        return json;
    } catch (const Cancelled&) {
        return {};
    }
}

}
