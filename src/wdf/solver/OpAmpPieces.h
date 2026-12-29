#pragma once

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "wdf/DenseTopology.h"

// Experiment, all off by default: LIVEWDF_OPAMP_TRIAL lists "full" (no line search in op-amp circuits), "pieces"
// (each op-amp held on one affine piece of its clamp per Newton iterate), "sharpen" (from the first step that crosses a
// clamp, a gentle corner that sharpens step by step to the hard one) and "cap<n>" (at most n steps a solve, a
// miss commits its last tangent). LIVEWDF_OPAMP_CENSUS prints each engine's step counts when it goes.
namespace wdf::solver {

struct OpAmpTrial {
    bool full = false, pieces = false, sharpen = false, census = false;
    int cap = 0;
    bool soft = false;   // "soft": the model's tanh rails; "knee<volts>": a C1 knee of that half-width instead
    double knee = 0.0;
    static const OpAmpTrial& flags() noexcept {
        static const OpAmpTrial f = [] {
            OpAmpTrial t;
            t.census = std::getenv("LIVEWDF_OPAMP_CENSUS") != nullptr;
            if (const char* e = std::getenv("LIVEWDF_OPAMP_TRIAL")) {
                t.full = std::strstr(e, "full");
                t.pieces = std::strstr(e, "pieces");
                if (const char* k = std::strstr(e, "knee"))
                    t.knee = std::atof(k + 4);
                t.sharpen = std::strstr(e, "sharpen");
                t.soft = t.knee > 0.0 || std::strstr(e, "soft");
                if (const char* c = std::strstr(e, "cap"))
                    t.cap = std::atoi(c + 3);
            }
            return t;
        }();
        return f;
    }
};

/// The current sample's counts.
struct OpAmpSample {
    int block = 0, joint = 0, deepest = 0, halvings = 0, railHalvings = 0, cuts = 0, soft = 0, otherRail = 0, sourceSteps = 0;
    int depth() const noexcept { return std::max(deepest, block + joint); }
    void nextSolve() noexcept { deepest = depth(), block = joint = 0; }
};
inline thread_local OpAmpSample opAmpSample;

struct OpAmpCensus {
    std::array<long long, 129> depth{};
    long long samples = 0, longOnes = 0, longRail = 0, longHalvings = 0, halvings = 0, otherRail = 0, otherRailSolved = 0,
              sourceSteps = 0, cuts = 0, soft = 0, failed = 0, rejected = 0;
    int K = 0, amps = 0, blocks = 0, latches = 0;
    OpAmpCensus() = default;
    OpAmpCensus(const OpAmpCensus&) {}
    OpAmpCensus& operator=(const OpAmpCensus&) { return *this; }
    void add(bool converged, bool stateRejected) noexcept {
        const auto& s = opAmpSample;
        ++samples, ++depth[static_cast<size_t>(std::min(s.depth(), 128))];
        halvings += s.halvings, sourceSteps += s.sourceSteps > 0, cuts += s.cuts > 0, soft += s.soft > 0;
        otherRail += s.otherRail > 0, otherRailSolved += s.otherRail > 0 && converged;
        failed += !converged, rejected += stateRejected;
        if (s.depth() > 8)
            ++longOnes, longRail += s.railHalvings > 0, longHalvings += s.halvings;
    }
    ~OpAmpCensus() {
        if (!OpAmpTrial::flags().census || samples < 48000 || !amps)
            return;
        long long over[3]{}, seen = 0;
        int top = 0, p50 = -1, p99 = 0;
        for (int d = 0; d < 129; ++d) {
            const long long n = depth[static_cast<size_t>(d)];
            over[0] += d > 8 ? n : 0, over[1] += d > 12 ? n : 0, over[2] += d > 16 ? n : 0;
            top = n ? d : top, seen += n;
            p50 = p50 < 0 && 2 * seen >= samples ? d : p50;
            p99 = 100 * (seen - n) < 99 * samples ? d : p99;
        }
        std::fprintf(stderr, "CENSUS K=%d amps=%d blocks=%d latches=%d samples=%lld p50=%d p99=%d max=%d over8=%lld over12=%lld "
            "over16=%lld railShare=%.3f halvPerLong=%.2f halvings=%lld otherRail=%lld otherRailSolved=%lld sourceSteps=%lld "
            "cuts=%lld soft=%lld failed=%lld rejected=%lld\n", K, amps, blocks, latches, samples, p50, p99, top, over[0], over[1], over[2],
            longOnes ? double(longRail) / double(longOnes) : 0., longOnes ? double(longHalvings) / double(longOnes) : 0.,
            halvings, otherRail, otherRailSolved, sourceSteps, cuts, soft, failed, rejected);
    }
};

/// Active set over the op-amps' clamps: each iterate solves the affine law of the held piece exactly, and an amp that
/// left its piece moves to the next one, never past the linear piece in one step. From the ninth iterate one amp moves
/// at a time, lowest index first (Murty's least-index rule, finite for P-matrices).
struct OpAmpPieces {
    std::array<signed char, 128> at{};
    /// Corner sharpness of each step after a clamp is crossed: the corner rounds the last (1 - s) of the half swing.
    static constexpr std::array<double, 5> sharpness{0.0, 0.75, 0.95, 0.99, 1.0};
    size_t stage = sharpness.size() - 1;
    bool on = false, sharpen = OpAmpTrial::flags().sharpen, moved = false, pending = false;

    /// `devices(f)` calls f on each root device of the solve. `it` < 0 takes the pieces from the law.
    template<class Ctx, class Devices>
    void choose(const Ctx& ctx, const Devices& devices, const double* v, int it) noexcept {
        moved = pending = false;
        devices([&](const RootDevice& dev) {
            if (dev.kind != DeviceKind::OpAmp || dev.compIndex >= at.size() || ctx.opAmps[dev.compIndex].softRails)
                return;
            const auto l = law(ctx, dev);
            const double raw = l.bias + l.gain * (v[dev.portBase + 1] - v[dev.portBase + 2]);
            const double slack = 1e-9 * (1.0 + std::abs(raw));
            auto& p = at[dev.compIndex];
            const int want = raw > l.hi ? 1 : raw < l.lo ? -1 : 0;
            if (it < 0 || sharpen) {
                moved |= p != want;
                p = static_cast<signed char>(want);
                return;
            }
            if (want == p || std::abs(raw - (raw > .5 * (l.lo + l.hi) ? l.hi : l.lo)) < slack)
                return;
            if (it >= 8 && moved) {
                pending = true;
                return;
            }
            p = static_cast<signed char>(p != 0 ? 0 : want);
            moved = true;
            pending |= p != want;
        });
        if (it < 0) {
            moved = false;
        } else if (sharpen) {
            stage = stage + 1 < sharpness.size() ? stage + 1 : moved && !started ? 0 : stage;
            moved |= started && !finished;
            finished = started && stage + 1 == sharpness.size();
            started |= stage == 0;
            pending = stage + 1 < sharpness.size();
        }
    }

    /// Replace the op-amps' currents, and with `J` their Jacobian rows, by those of the held pieces.
    template<class Ctx, class Devices>
    void apply(const Ctx& ctx, const Devices& devices, const double* v, double* i, double* J) const noexcept {
        devices([&](const RootDevice& dev) {
            if (dev.kind != DeviceKind::OpAmp || dev.compIndex >= at.size() || ctx.opAmps[dev.compIndex].softRails)
                return;
            const auto& oa = ctx.opAmps[dev.compIndex];
            const auto l = law(ctx, dev);
            const int o = dev.portBase, p = at[dev.compIndex];
            const double raw = l.bias + l.gain * (v[o + 1] - v[o + 2]);
            double source = p > 0 ? l.hi : p < 0 ? l.lo : raw, slope = p ? 0.0 : 1.0;
            if (const double w = .5 * (l.hi - l.lo) * (1.0 - sharpness[stage]); w > 0.0) {
                const auto over = [w](double x) { return x <= -w ? 0.0 : x >= w ? x : (x + w) * (x + w) / (4.0 * w); };
                const auto rate = [w](double x) { return std::clamp((x + w) / (2.0 * w), 0.0, 1.0); };
                source = raw - over(raw - l.hi) + over(l.lo - raw);
                slope = 1.0 - rate(raw - l.hi) - rate(l.lo - raw);
            }
            const double weight = oa.outputVoltageWeight();
            double g = 0.0;
            i[o] = oa.outputCurrent(weight * v[o] - source, g);
            if (oa.hasClassABOutput())
                g = std::max(g, 1.0 / oa.outputImpedance);
            const double embedded = oa.hasClassABOutput() && oa.outputResistanceEmbedded ? 1.0 / oa.outputImpedance : 0.0;
            if (embedded > 0.0)
                i[o] -= embedded * v[o];
            if (J) {
                double* row = J + static_cast<size_t>(o) * ctx.K;
                row[o] = weight * g - embedded;
                row[o + 1] = -slope * l.gain * g;
                row[o + 2] = -row[o + 1];
            }
        });
    }

private:
    bool started = false, finished = false;
    struct Law { double bias, gain, lo, hi; };
    template<class Ctx>
    static Law law(const Ctx& ctx, const RootDevice& dev) noexcept {
        const auto j = dev.compIndex;
        const auto& oa = ctx.opAmps[j];
        double lo = oa.railLow(), hi = oa.railHigh();
        if (ctx.staticMode)
            return {0.0, oa.openLoopGain, lo, hi};
        const double a = std::clamp(ctx.opAmpAlpha[j], 0.0, 1.0), prev = ctx.opAmpVp[j], dv = ctx.opAmpMaxDv[j];
        if (std::isfinite(dv)) {
            const double from = std::clamp(prev - dv, lo, hi), to = std::clamp(prev + dv, lo, hi);
            lo = from, hi = to;
        }
        return {prev / (1.0 + a), a * oa.openLoopGain / (1.0 + a), lo, hi};
    }
};

}  // namespace wdf::solver
