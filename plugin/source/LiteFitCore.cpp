// LiteFitCore.h: the parts every kind's fit shares.
#include "LiteFitCore.h"

#if defined(_WIN32)
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <pthread.h>
#endif

#include <juce_audio_basics/juce_audio_basics.h>
#include <juce_dsp/juce_dsp.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <random>
#include <sstream>
#include <thread>

namespace livewdf::litefit {
namespace {
constexpr int lbfgsHistory = 30, flattenPerBin = 200;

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
    int low = size == 2 && brF[1] < brF[0] ? 1 : 0, high = 1 - low;  // a NaN loss stays at 0: one bracket has no second gradient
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

}  // namespace

void lowerThreadPriority() {
#if defined(_WIN32)
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_IDLE);
#elif defined(__APPLE__)
    pthread_set_qos_class_self_np(QOS_CLASS_BACKGROUND, 0);
#else
    sched_param lowest{};  // Linux and Android, as KeepAwake does
    pthread_setschedparam(pthread_self(), SCHED_IDLE, &lowest);
#endif
}

bool parallel(int threads, size_t count, const std::atomic<bool>* cancel, const std::function<bool(size_t, size_t)>& job) {
    std::atomic<size_t> next{0};
    std::atomic<bool> ok{true};
    std::vector<std::thread> running;
    for (size_t t = 0; t < static_cast<size_t>(std::max(1, threads)); t++)
        running.emplace_back([&, t] {
            lowerThreadPriority();
            const juce::ScopedNoDenormals noDenormals;  // float adjoints decay into denormals, which cost 10-100x per operation
            for (size_t i; ok && !(cancel && *cancel) && (i = next++) < count;)
                ok = job(t, i) && ok;
        });
    for (auto& thread : running)
        thread.join();
    return ok && !(cancel && *cancel);
}

Vec lbfgs(const Objective& obj, Vec x, int iterations, const std::function<void(int, double, int)>& progress) {
    Vec g;
    double loss = obj(x, g);
    std::vector<Vec> steps, diffs;
    std::vector<double> losses;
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
        const Step s = strongWolfe(obj, x, steps.empty() ? std::min(1.0, 1.0 / gAbs) : 1.0, q, loss, g, gtd);
        evals += s.evals;
        double stepMax = 0;
        if (std::isfinite(s.f)) {  // else the line search ended on an overflow: x stays the last finite point
            Vec step(q.size()), diff(q.size());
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
            progress(it, loss, evals);
            losses.push_back(loss);
        }
        const bool settled = losses.size() > 20 && loss > .99 * losses[losses.size() - 21];  // under 1 % in 20 steps
        if (settled || evals >= iterations * 1.25)
            break;
        if (stepMax <= 1e-12) {  // a failed line search: once more from steepest descent, as Ceres and minFunc do
            if (steps.empty())
                break;
            steps.clear();
            diffs.clear();
        }
    }
    return x;
}

void adam(Vec& x, int steps, double rate, const std::function<void(int, Vec&)>& gradientOf) {
    Vec m1(x.size(), 0.0), m2(x.size(), 0.0), g;
    for (int step = 0; step < steps; step++) {
        // a linear warm-up over the first 120 steps: from the L-BFGS point a full first step multiplied the loss up to twentyfold
        const double at = rate * std::min(1.0, (step + 1) / 120.0) * (.05 + .95 * .5 * (1 + std::cos(std::numbers::pi * step / steps)));
        gradientOf(step, g);
        const double c1 = 1 - std::pow(.9, step + 1), c2 = std::sqrt(1 - std::pow(.999, step + 1));
        for (size_t i = 0; i < g.size(); i++) {
            m1[i] += (g[i] - m1[i]) * .1;
            m2[i] = m2[i] * .999 + .001 * g[i] * g[i];
            x[i] -= at / c1 * m1[i] / (std::sqrt(m2[i]) / c2 + 1e-8);
        }
    }
}

Vec leastSquares(const std::function<void(const Vec&, Vec&)>& residuals, Vec x, const Vec& low, const Vec& high, int iterations, int threads,
                 const std::atomic<bool>& cancel, double* loss) {
    const size_t n = x.size();
    const auto play = [&](const std::vector<Vec>& points) {
        std::vector<Vec> out(points.size());
        parallel(threads, points.size(), &cancel, [&](size_t, size_t i) { return residuals(points[i], out[i]), true; });
        return out;
    };
    const auto cost = [](const Vec& r) {
        const double sum = r.empty() ? INFINITY : dot(r, r);
        return std::isfinite(sum) ? sum : INFINITY;
    };
    Vec at = play({x})[0];
    double best = cost(at), damping = 1e-3;
    for (int it = 0; it < iterations && !cancel && std::isfinite(best); it++) {
        std::vector<Vec> points(n, x);
        Vec step(n);
        for (size_t j = 0; j < n; j++) {
            const double h = 1e-5 * std::max(1., std::fabs(x[j]));
            points[j][j] += step[j] = x[j] + h > high[j] ? -h : h;
        }
        auto columns = play(points);
        if (cancel)
            break;
        std::vector<Vec> normal(n, Vec(n));
        Vec slope(n);
        parallel(threads, n, &cancel, [&](size_t, size_t j) {
            for (size_t i = 0; i < at.size(); i++)
                columns[j][i] = std::isfinite(columns[j][i]) ? (columns[j][i] - at[i]) / step[j] : 0;
            return true;
        });
        parallel(threads, n, &cancel, [&](size_t, size_t j) {
            slope[j] = dot(columns[j], at);
            for (size_t k = 0; k <= j; k++)
                normal[j][k] = dot(columns[j], columns[k]);
            return true;
        });
        // the damped steps of growing damping are played together, and the best one is taken
        std::vector<Vec> tries;
        for (double d = damping; d < damping * 1e6; d *= 10) {
            Vec to = x, y = slope;
            auto l = normal;
            for (size_t j = 0; j < n; j++) {
                l[j][j] += d * normal[j][j] + 1e-12;
                for (size_t k = 0; k < j; k++) {
                    for (size_t m = 0; m < k; m++)
                        l[j][k] -= l[j][m] * l[k][m];
                    l[j][k] /= l[k][k];
                    l[j][j] -= l[j][k] * l[j][k];
                    y[j] -= l[j][k] * y[k];
                }
                l[j][j] = std::sqrt(std::max(l[j][j], 1e-12));
                y[j] /= l[j][j];
            }
            for (size_t j = n; j-- > 0;) {
                for (size_t k = j + 1; k < n; k++)
                    y[j] -= l[k][j] * y[k];
                y[j] /= l[j][j];
                to[j] = std::clamp(x[j] - y[j], low[j], high[j]);
            }
            tries.push_back(std::move(to));
        }
        auto played = play(tries);
        const auto winner = static_cast<size_t>(std::ranges::min_element(played, {}, cost) - played.begin());
        const double reached = cost(played[winner]);
        if (!(reached < best))
            break;
        damping = std::max(damping * std::pow(10., static_cast<double>(winner) - 1), 1e-9);
        const bool settled = reached > .999 * best;
        x = tries[winner], at = std::move(played[winner]), best = reached;
        if (settled)
            break;
    }
    if (loss)
        *loss = best;
    return x;
}

Result bestStart(int starts, int threads, const std::function<void(const std::string&)>& log, const std::function<Result(std::uint32_t, bool, int)>& fitFrom) {
    std::vector<Result> fits(static_cast<size_t>(starts));
    parallel(std::min(starts, threads), fits.size(), nullptr, [&](size_t, size_t i) {
        fits[i] = fitFrom(static_cast<std::uint32_t>(i), starts > 1, threads / starts);
        return true;
    });
    const auto loss = [](const Result& r) { return std::isfinite(r.loss) ? r.loss : INFINITY; };
    const auto best = std::ranges::min_element(fits, {}, loss);
    for (size_t i = 0; log && i < fits.size(); i++)
        log("start " + std::to_string(i) + " loss " + std::to_string(loss(fits[i])) + (i == static_cast<size_t>(best - fits.begin()) ? ", kept" : ""));
    return *best;
}

std::vector<int> randperm(int n, std::uint32_t seed) {
    std::mt19937 g(seed);
    std::vector<int> r(static_cast<size_t>(n));
    for (int i = 0; i < n; i++)
        r[static_cast<size_t>(i)] = i;
    for (int i = 0; i < n - 1; i++)
        std::swap(r[static_cast<size_t>(i)], r[static_cast<size_t>(i + static_cast<int>(g() % static_cast<std::uint32_t>(n - i)))]);
    return r;
}

Flat flatten(const Pool& pool) {
    const int P = pool.pieces();
    Flat f;
    std::vector<int> bin(static_cast<size_t>(P));
    f.level.resize(static_cast<size_t>(P));
    for (int i = 0; i < P; i++) {
        const float* x = pool.input.data() + static_cast<size_t>(i) * static_cast<size_t>(pool.length) + leadIn;
        const int n = pool.length - leadIn;
        double sum = 0, sq = 0;
        for (int t = 0; t < n; t++)
            sum += x[t];
        const double mean = sum / n;
        for (int t = 0; t < n; t++)
            sq += (x[t] - mean) * (x[t] - mean);
        const double db = f.level[static_cast<size_t>(i)] = 20 * std::log10(std::sqrt(sq / (n - 1)) + 1e-9);
        bin[static_cast<size_t>(i)] = std::clamp(static_cast<int>(std::floor((db + 66) / 6)), 0, 10);
    }
    for (int b = 0; b <= 10; b++) {
        std::vector<int> members;
        for (int i = 0; i < P; i++)
            if (bin[static_cast<size_t>(i)] == b)
                members.push_back(i);
        const auto perm = randperm(static_cast<int>(members.size()), 5);
        for (size_t i = 0; i < perm.size(); i++)
            (i < flattenPerBin ? f.kept : f.heldOut).push_back(members[static_cast<size_t>(perm[i])]);
    }
    return f;
}

std::vector<float> spectra(const float* x, int length, Floors& floor, bool measure) {
    std::vector<float> out;
    for (size_t r = 0; r < floor.size(); ++r) {
        const int order = 11 - 2 * static_cast<int>(r);
        const auto first = out.size();
        const int n = 1 << order;
        juce::dsp::FFT fft(order);
        juce::dsp::WindowingFunction<float> hann(static_cast<size_t>(n), juce::dsp::WindowingFunction<float>::hann, false);
        std::vector<float> frame(static_cast<size_t>(2 * n));
        for (int at = 0; at + n <= length; at += n / 4) {
            std::fill(std::copy_n(x + at, n, frame.begin()), frame.end(), 0.f);
            hann.multiplyWithWindowingTable(frame.data(), static_cast<size_t>(n));
            fft.performFrequencyOnlyForwardTransform(frame.data(), true);
            for (int k = 0; k <= n / 2; ++k)
                out.push_back(frame[static_cast<size_t>(k)] * frame[static_cast<size_t>(k)]);
        }
        if (measure)
            floor[r] = 1e-6 * *std::max_element(out.begin() + static_cast<std::ptrdiff_t>(first), out.end()) + 1e-20;
        for (auto v = out.begin() + static_cast<std::ptrdiff_t>(first); v != out.end(); ++v)
            *v = static_cast<float>(10 * std::log10(*v + floor[r]));
    }
    return out;
}


double spectralLoss(const std::vector<float>& target, const float* x, int length, Floors& floor) {
    const auto p = spectra(x, length, floor, false);
    double sum = 0;
    for (size_t b = 0; b < p.size(); ++b)
        sum += (p[b] - target[b]) * (p[b] - target[b]);
    return sum / static_cast<double>(p.size());
}

Vec casesLoss(int threads, const std::atomic<bool>& cancel, size_t points, size_t first, size_t end, const std::function<double(size_t, size_t)>& job) {
    const size_t count = end - first;
    std::vector<double> each(points * count);
    parallel(threads, each.size(), &cancel, [&](size_t, size_t j) { return each[j] = job(j / count, first + j % count), true; });
    Vec loss(points);
    for (size_t j = 0; j < each.size(); ++j)
        loss[j / count] += each[j];
    return loss;
}

Objective forwardDifferences(const std::function<Vec(const std::vector<Vec>&)>& losses, double step) {
    return [=](const Vec& x, Vec& g) {
        std::vector<Vec> points{x};
        for (size_t d = 0; d < x.size(); ++d)
            (points.emplace_back(x))[d] += step;
        const Vec loss = losses(points);
        g.resize(x.size());
        for (size_t d = 0; d < x.size(); ++d)
            g[d] = loss[d + 1] < 1e30 ? (loss[d + 1] - loss[0]) / step : 0;
        return loss[0];
    };
}

namespace {
constexpr int tone = 8192, period = 48;
const Vec& toneWindow() {
    static const Vec window = [] {
        Vec v;
        for (int t = 0; t < tone; ++t) {
            const double w = 2 * std::numbers::pi * t / tone;
            v.push_back((.42 - .5 * std::cos(w) + .08 * std::cos(2 * w)) / (.21 * tone));
        }
        return v;
    }();
    return window;
}
std::complex<double> toneTurn(size_t h, int t) { return std::polar(1., -2 * std::numbers::pi * (static_cast<int>(h) * t % period) / period); }
}  // namespace

Harmonics harmonics(const float* piece) {
    double folded[period] = {};
    for (int t = 0; t < tone; ++t)
        folded[t % period] += toneWindow()[static_cast<size_t>(t)] * piece[t];
    Harmonics out{};
    for (size_t h = 1; h < out.size(); ++h)
        for (int t = 0; t < period; ++t)
            out[h] += folded[t] * toneTurn(h, t);
    return out;
}

void harmonicsAdjoint(const Harmonics& by, double* gradient) {
    double folded[period] = {};
    for (size_t h = 1; h < by.size(); ++h)
        for (int t = 0; t < period; ++t)
            folded[t] += std::real(std::conj(by[h]) * toneTurn(h, t));
    for (int t = 0; t < tone; ++t)
        gradient[t] = toneWindow()[static_cast<size_t>(t)] * folded[t % period];
}

double toneHarmonics(const float* piece, int length, double& level) {
    const Harmonics part = harmonics(piece + length - tone);
    double power = 1e-30;
    for (size_t h = 2; h < part.size(); ++h)
        power += std::norm(part[h]);
    level = 10 * std::log10(std::norm(part[1]) + 1e-30);
    return 10 * std::log10(power) - level;
}

// The Lite's fixed shape per category (owner, 2026-12-10): its layers, the sections of each biquad layer in order, the FIR taps,
// the clip table's segments and the pool's extra rows. Clean, crunch and power from gp50-fast-lite-2026-12-13 (clean-family,
// crunch-corners, power-coverage).
namespace {
struct Shape {
    std::string_view category;
    std::vector<std::string> layers;
    std::vector<int> sections;
    int taps, table = 8;
    bool corners = false;
    int edges = 0;
    bool highShelf = false, sag = false;
};
const Shape shapes[] = {
    {"clean", {"biquad", "clip", "kfir", "biquad"}, {3, 3}, 8, 12, true, 16},
    {"crunch", {"biquad", "clip", "kfir", "biquad"}, {3, 3}, 8, 12, true, 16},
    {"high gain", {"biquad", "clip", "kfir", "clip", "biquad"}, {3, 3}, 8, 12, true, 16},
    {"overdrive", {"biquad", "clip", "kfir", "biquad"}, {2, 1}, 4, 8, true, 16, true},
    {"distortion", {"biquad", "clip", "kfir", "clip", "biquad"}, {3, 3}, 8, 8, true, 16, true},
    {"fuzz", {"biquad", "clip", "kfir", "clip", "biquad"}, {4, 4}, 8, 12, true, 16, false},
    {"power", {"biquad", "clip", "biquad"}, {5, 3}, 0, 8, true, 16, true, true},
    {"eq", {"biquad", "biquad", "biquad"}, {}, 0},
    {"whole", {"biquad", "clip", "biquad", "kfir", "clip", "biquad"}, {3, 3, 3}, 8, 12, true, 16, false, true},
};
}  // namespace

Setting setting(Kind kind, std::string_view category) {
    Setting s = kind == Kind::dynamics ? Setting{48, 30, 0} : kind == Kind::modulation ? Setting{64, 60, 0} : kind == Kind::voice ? Setting{0, 20, 0} : kind == Kind::delay ? Setting{0, 10, 0} : Setting{128, 240, 1200, 256, 16384, 32};
    if (const char* direct = std::getenv("LIVEWDF_LITE_DIRECT"); direct && *direct) {
        int* list[] = {&s.pieces, &s.iterations, &s.adam, &s.pool, &s.length, &s.batch};
        size_t next = 0;
        std::stringstream items(direct);
        for (std::string item; std::getline(items, item, ',');) {
            const auto eq = item.find('=');
            if (eq == std::string::npos) {
                if (next == 0)
                    s = {};
                if (next < std::size(list))
                    *list[next++] = std::atoi(item.c_str());
            } else if (item.compare(0, eq, "layers") == 0) {
                std::stringstream names(item.substr(eq + 1));
                for (std::string name; std::getline(names, name, '.');)
                    s.layers.push_back(name);
            } else if (item.compare(0, eq, "sections") == 0) {
                std::stringstream counts(item.substr(eq + 1));
                for (std::string n; std::getline(counts, n, '.');)
                    s.sections.push_back(std::atoi(n.c_str()));
            } else if (item.compare(0, eq, "table") == 0) {
                s.table = std::atoi(item.c_str() + eq + 1);
            } else if (item.compare(0, eq, "curvature") == 0) {
                s.curvature = std::atof(item.c_str() + eq + 1);
            } else if (item.compare(0, eq, "taps") == 0) {
                s.taps = std::atoi(item.c_str() + eq + 1);
            }
        }
    }
    if (const auto fixed = std::ranges::find(shapes, category, &Shape::category); fixed != std::end(shapes)) {
        if (s.layers.empty())
            s.layers = fixed->layers, s.sections = fixed->sections, s.taps = fixed->taps, s.table = fixed->table;
        s.corners = fixed->corners, s.edges = fixed->edges, s.highShelf = fixed->highShelf, s.sag = fixed->sag;
    }
    return s;
}

}
