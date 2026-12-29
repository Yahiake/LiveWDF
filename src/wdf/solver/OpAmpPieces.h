#pragma once

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "wdf/DenseTopology.h"
#include "devices/Devices.h"

// Experiment, all off by default: LIVEWDF_OPAMP_TRIAL lists "full" (no line search in op-amp circuits), "pieces"
// (each op-amp held on one affine piece of its clamp per Newton iterate), "sharpen" (from the first step that crosses a
// clamp, a gentle corner that sharpens step by step to the hard one), "place" (pieces, and each trial puts every junction
// and class-AB output on its own law where the rest of the circuit, linearised, meets it) and "cap<n>" (at most n steps a solve, a
// miss commits its last tangent). LIVEWDF_OPAMP_CENSUS prints each engine's step counts when it goes.
namespace wdf::solver {

struct OpAmpTrial {
    bool full = false, pieces = false, sharpen = false, place = false, census = false;
    int cap = 0;
    bool soft = false;   // "soft": the model's tanh rails; "knee<volts>": a C1 knee of that half-width instead
    double knee = 0.0;
    static const OpAmpTrial& flags() noexcept {
        static const OpAmpTrial f = [] {
            OpAmpTrial t;
            t.census = std::getenv("LIVEWDF_OPAMP_CENSUS") != nullptr;
            if (const char* e = std::getenv("LIVEWDF_OPAMP_TRIAL")) {
                t.full = std::strstr(e, "full") || std::strstr(e, "place");
                t.place = std::strstr(e, "place");
                t.pieces = t.place || std::strstr(e, "pieces");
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
    std::array<signed char, 128> at{}, left{};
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
            if (want == p || std::abs(raw - (raw > .5 * (l.lo + l.hi) ? l.hi : l.lo)) < slack) {
                left[dev.compIndex] = 0;
                return;
            }
            if (it >= 8 && moved) {
                pending = true;
                return;
            }
            // From one rail the loop asked for the linear piece, whose answer falls back past that rail: the loop
            // gain is positive there, and the piece that holds is the other rail.
            const int from = left[dev.compIndex];
            left[dev.compIndex] = static_cast<signed char>(p);
            p = static_cast<signed char>(p != 0 ? 0 : want == from ? -want : want);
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
            double slope;
            const double source = clamped(l, p, raw, slope);
            const double weight = oa.outputVoltageWeight();
            double g = 0.0;
            i[o] = oa.outputCurrent(weight * v[o] - source, g);
            if (oa.hasClassABOutput() && !OpAmpTrial::flags().place)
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

    /// Class-AB outputs start at the current of the last sample, whatever the new source voltage is, and junctions no
    /// higher than their current allows: a cut sample leaves them off their laws.
    template<class Ctx, class Devices>
    void start(const Ctx& ctx, const Devices& devices, double* v, const double* i) const noexcept {
        devices([&](const RootDevice& dev) {
            const int o = dev.portBase;
            if (dev.kind == DeviceKind::Bjt) {
                const auto& m = ctx.bjts[dev.compIndex];
                const double s = m.pnp ? -1.0 : 1.0, current = std::abs(i[o]) + std::abs(i[o + 1]);
                const double be = std::min(s * v[o + 1], ceiling(m.diode.vcrit, m.diode.nvt, m.diode.isat, 0.0, current));
                const double bc = std::min(s * (v[o + 1] - v[o]), ceiling(m.diodeBc.vcrit, m.diodeBc.nvt, m.diodeBc.isat, 0.0, current));
                v[o + 1] = s * be, v[o] = s * (be - bc);
            } else if (dev.kind == DeviceKind::Diode) {
                if (const auto& m = diode(ctx, dev); !m.stack && !(m.perveance > 0.0))
                    v[o] = std::min(v[o], ceiling(m.vcrit, m.nvt, m.isat, m.rs, i[o]));
            }
            if (dev.kind != DeviceKind::OpAmp || dev.compIndex >= at.size() || !ctx.opAmps[dev.compIndex].hasClassABOutput())
                return;
            const auto& oa = ctx.opAmps[dev.compIndex];
            const double top = .9 * oa.outputCurrentLimit;
            double g;
            v[o] = source(ctx, dev, v) + oa.classABVoltageError(std::clamp(oa.physicalOutputCurrent(v[o], i[o]), -top, top), g);
        });
    }

    /// `vt` holds the full Newton step `v + dv` from the laws `i`, `J` at `v`. Take the op-amps' next pieces there, then
    /// move each class-AB output and junction onto its law: at the current the step predicts for an output, and for a
    /// junction where its law meets the load line of the linearised rest. `response(port, a, b, row, minus)` is the drop of
    /// v[row] (less v[minus]) with `a` amperes more drawn at the port and `b` at the next.
    template<class Ctx, class Devices, class Response>
    void place(const Ctx& ctx, const Devices& devices, int it, const double* v, const double* dv, const double* i,
               const double* J, double* vt, const Response& response) noexcept {
        choose(ctx, devices, vt, it);
        const auto K = static_cast<size_t>(ctx.K);
        devices([&](const RootDevice& dev) {
            const int o = dev.portBase;
            const double* row = J + static_cast<size_t>(o) * K + o;
            if (dev.kind == DeviceKind::OpAmp && ctx.opAmps[dev.compIndex].hasClassABOutput()) {
                const auto& oa = ctx.opAmps[dev.compIndex];
                const double limit = oa.outputCurrentLimit, from = oa.physicalOutputCurrent(v[o], i[o]);
                const double src = source(ctx, dev, vt), error = vt[o] - src;
                const double to = oa.physicalOutputCurrent(vt[o], i[o] + row[0] * dv[o] + row[1] * dv[o + 1] + row[2] * dv[o + 2]);
                double g;
                const double top = oa.classABVoltageError(limit, g);
                if (std::abs(from) >= limit) {
                    if (error * std::copysign(1.0, from) < top)
                        vt[o] = src + oa.classABVoltageError(std::copysign(.9 * limit, from), g);
                } else if (std::abs(to) >= .9 * limit && (std::abs(from) < .89 * limit || from * to < 0.0)) {
                    vt[o] = src + oa.classABVoltageError(std::copysign(.9 * limit, to), g);
                } else if (std::abs(to) < .999 * limit) {
                    vt[o] = src + oa.classABVoltageError(to, g);
                } else {
                    vt[o] = src + std::copysign(std::max(std::abs(error), 1.0001 * top), to);
                }
            } else if (dev.kind == DeviceKind::Bjt) {
                const auto& m = ctx.bjts[dev.compIndex];
                const double s = m.pnp ? -1.0 : 1.0;
                const auto junction = [&](const auto& d, double from, double to, auto&& r) {
                    double y, slope;
                    d.eval(from, y, slope);
                    return std::abs(to - from) <= .2 * d.nvt ? to : meet(from, to - from, y, slope, r(), [&](double x, double& i1, double& g1) { d.eval(x, i1, g1); });
                };
                const double be = junction(m.diode, s * v[o + 1], s * vt[o + 1], [&] { return response(o, 1.0, 1.0 / m.Bf, o + 1, -1); });
                const double bc = junction(m.diodeBc, s * (v[o + 1] - v[o]), s * (vt[o + 1] - vt[o]),
                                           [&] { return response(o, -1.0 - 1.0 / m.Br, 1.0 / m.Br, o + 1, o); });
                vt[o + 1] = s * be;
                vt[o] = s * (be - bc);
            } else if (dev.kind == DeviceKind::Diode) {
                const auto& m = diode(ctx, dev);
                if (m.perveance > 0.0 || std::abs(dv[o]) <= .2 * (m.stack ? m.stack->nvt : m.nvt))
                    return;
                const RootDevice* twin = nullptr;
                const auto z = [&](int r, int c) { return ctx.Z[static_cast<size_t>(r) * K + static_cast<size_t>(c)]; };
                devices([&](const RootDevice& other) {
                    const int q = other.portBase;
                    if (other.kind == DeviceKind::Diode && q != o && std::abs(z(o, o) + z(o, q)) <= 1e-9 * z(o, o) &&
                        std::abs(z(o, o) - z(q, q)) <= 1e-9 * z(o, o))
                        twin = &other;
                });
                if (twin && twin->portBase < o)
                    return;
                const int q = twin ? twin->portBase : o;
                const double slope = row[0] + (twin ? J[static_cast<size_t>(q) * K + q] : 0.0);
                const auto pairLaw = [&](double x, double& y, double& dy) {
                    m.eval(x, y, dy);
                    if (twin) {
                        double y2, dy2;
                        diode(ctx, *twin).eval(-x, y2, dy2);
                        y -= y2, dy += dy2;
                    }
                };
                const double x = meet(v[o], dv[o], i[o] - (twin ? i[q] : 0.0), slope, response(o, 1.0, 0.0, o, -1), pairLaw);
                vt[o] = x;
                if (twin)
                    vt[q] = -x;
            }
        });
    }

private:
    /// Where a junction's law meets the load line that the step `dv` from `from` leaves it: `r` is the drop per ampere
    /// with every law on its tangent, this one's own `slope` still in it.
    template<class Law>
    static double meet(double from, double dv, double current, double slope, double r, const Law& law) noexcept {
        if (!(r > 0.0))
            return from + dv;
        r /= std::max(1.0 - slope * r, 1e-12);
        const double wave = from + dv + r * (current + slope * dv);
        double lo = std::min(0.0, wave), hi = std::max(0.0, wave), x = std::clamp(from, lo, hi);
        for (int n = 0; n < 40; ++n) {
            double y, dy;
            law(x, y, dy);
            const double f = x + r * y - wave;
            (f > 0.0 ? hi : lo) = x;
            double next = x - f / (1.0 + r * dy);
            if (!(next > lo && next < hi))
                next = .5 * (lo + hi);
            const bool done = std::abs(next - x) < 1e-9;
            x = next;
            if (done)
                break;
        }
        return x;
    }
    template<class Ctx>
    static const DiodeModel& diode(const Ctx& ctx, const RootDevice& dev) noexcept {
        return ctx.comp.template of<DiodeDevice>()[dev.compIndex].model;
    }
    template<class Ctx>
    double source(const Ctx& ctx, const RootDevice& dev, const double* v) const noexcept {
        const auto l = law(ctx, dev);
        double slope;
        return clamped(l, at[dev.compIndex], l.bias + l.gain * (v[dev.portBase + 1] - v[dev.portBase + 2]), slope);
    }
    template<class Law>
    double clamped(const Law& l, int piece, double raw, double& slope) const noexcept {
        slope = piece ? 0.0 : 1.0;
        const double w = .5 * (l.hi - l.lo) * (1.0 - sharpness[stage]);
        if (!(w > 0.0))
            return piece > 0 ? l.hi : piece < 0 ? l.lo : raw;
        const auto over = [w](double x) { return x <= -w ? 0.0 : x >= w ? x : (x + w) * (x + w) / (4.0 * w); };
        const auto rate = [w](double x) { return std::clamp((x + w) / (2.0 * w), 0.0, 1.0); };
        slope = 1.0 - rate(raw - l.hi) - rate(l.lo - raw);
        return raw - over(raw - l.hi) + over(l.lo - raw);
    }
    /// Highest voltage a junction can have at `current`, once past the critical one.
    static double ceiling(double vcrit, double nvt, double is, double rs, double current) noexcept {
        return vcrit > 0.0 ? std::max(vcrit, nvt * std::log1p(std::abs(current) / is) + rs * std::abs(current)) : 1e300;
    }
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
