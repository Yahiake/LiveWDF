#pragma once

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <limits>

#include "wdf/DenseTopology.h"
#include "devices/Devices.h"

namespace wdf::solver {

/// Active set over the op-amps' clamps: each iterate solves the affine law of the held piece exactly, and an amp that
/// left its piece moves to the next one, never past the linear piece in one step. From the ninth iterate one amp moves
/// at a time, lowest index first (Murty's least-index rule, finite for P-matrices).
struct OpAmpPieces {
    static constexpr size_t kAmps = 128;
    std::array<signed char, kAmps> at, left, was, turns, rested;  // set by the first `choose`, so an unused solve pays nothing
    std::array<double, kAmps> drawn, slope;  ///< each amp's output current and conductance where its law was last taken
    bool on = false, moved = false, pending = false, reordered = false;

    /// `devices(f)` calls f on each root device of the solve. `free` takes the pieces from the law.
    template<class Ctx, class Devices>
    void choose(const Ctx& ctx, const Devices& devices, const double* v, int it, bool free = false) noexcept {
        moved = pending = false;
        was = at;
        // From one rail the loop asked for the linear piece, whose answer falls back past that rail: the loop gain is
        // positive there, and the piece that holds is the other rail.
        const auto following = [&](const RootDevice& dev, int want) {
            return at[dev.compIndex] != 0 ? 0 : want == left[dev.compIndex] ? -want : want;
        };
        // Of the amps that go back to a piece one at a time, the furthest past its clamp. The others follow the chain together.
        const RootDevice* only = nullptr;
        const auto back = [&](const RootDevice& dev, int want) { return ctx.picks->seen(dev.portBase, following(dev, want) + 1); };
        if (double most = 0.; !free && ctx.picks && ctx.picks->returned)
            devices([&](const RootDevice& dev) {
                if (dev.kind != DeviceKind::OpAmp || dev.compIndex >= at.size() || ctx.opAmps[dev.compIndex].softRails || ctx.picks->holds(dev.portBase))
                    return;
                const auto l = law(ctx, dev);
                const double raw = l.bias + l.gain * (v[dev.portBase + 1] - v[dev.portBase + 2]);
                const int p = at[dev.compIndex];
                const double past = p > 0 ? l.hi - raw : p < 0 ? raw - l.lo : std::max(raw - l.hi, l.lo - raw);
                if (past > most && back(dev, raw > l.hi ? 1 : raw < l.lo ? -1 : 0))
                    most = past, only = &dev;
            });
        devices([&](const RootDevice& dev) {
            if (dev.kind != DeviceKind::OpAmp || dev.compIndex >= at.size() || ctx.opAmps[dev.compIndex].softRails)
                return;
            const auto l = law(ctx, dev);
            const double raw = l.bias + l.gain * (v[dev.portBase + 1] - v[dev.portBase + 2]);
            const double slack = 1e-9 * (1.0 + std::abs(raw));
            auto& p = at[dev.compIndex];
            const int want = raw > l.hi ? 1 : raw < l.lo ? -1 : 0;
            const auto held = [&] { return ctx.picks && ctx.picks->holds(dev.portBase); };
            if (held()) {
                p = static_cast<signed char>(ctx.picks->piece(dev.portBase) - 1);
                left[dev.compIndex] = 0;
                pending |= p == 0 && want != 0;  // no output stands past its rail
                return;
            }
            if (free) {
                p = static_cast<signed char>(want);
                left[dev.compIndex] = turns[dev.compIndex] = rested[dev.compIndex] = 0;
                return;
            }
            if (want == p || std::abs(raw - (raw > .5 * (l.lo + l.hi) ? l.hi : l.lo)) < slack) {
                left[dev.compIndex] = 0;
                return;
            }
            if ((it >= 8 && moved) || (only && only != &dev && back(dev, want))) {
                pending = true;
                return;
            }
            // A clamp that came back to the linear piece goes round for ever while the rest of the loop never settles: stay there two steps.
            if (p == 0 && turns[dev.compIndex] >= 2 && rested[dev.compIndex]++ < 2) {
                pending = true;
                return;
            }
            turns[dev.compIndex] += p != 0;
            const int next = following(dev, want);
            left[dev.compIndex] = static_cast<signed char>(p);
            const int to = ctx.picks ? ctx.picks->go(dev.portBase, p + 1, next + 1, ctx.remaining) - 1 : next;
            moved |= to != p;
            p = static_cast<signed char>(to);
            pending |= p != want && (p == 0 || !held());
        });
    }

    template<class Ctx, class Devices>
    void stand(const Ctx& ctx, const Devices& devices) const noexcept {
        devices([&](const RootDevice& dev) {
            if (ctx.picks && dev.kind == DeviceKind::OpAmp && dev.compIndex < at.size() && !ctx.opAmps[dev.compIndex].softRails)
                ctx.picks->stand(dev.portBase, at[dev.compIndex] + 1);
        });
    }

    /// Replace the op-amps' currents and Jacobian rows by those of the held pieces.
    template<class Ctx, class Devices>
    void apply(const Ctx& ctx, const Devices& devices, const double* v, double* i, double* J) noexcept {
        devices([&](const RootDevice& dev) {
            if (dev.kind != DeviceKind::OpAmp || dev.compIndex >= at.size() || ctx.opAmps[dev.compIndex].softRails)
                return;
            const auto& oa = ctx.opAmps[dev.compIndex];
            const auto l = law(ctx, dev);
            const int o = dev.portBase, p = at[dev.compIndex];
            const double raw = l.bias + l.gain * (v[o + 1] - v[o + 2]);
            double open;
            const double source = clamped(l, p, raw, open);
            const double weight = oa.outputVoltageWeight();
            double g = 0.0;
            drawn[dev.compIndex] = i[o] = oa.outputCurrent(weight * v[o] - source, g);
            slope[dev.compIndex] = g;
            const double embedded = oa.hasClassABOutput() && oa.outputResistanceEmbedded ? 1.0 / oa.outputImpedance : 0.0;
            if (embedded > 0.0)
                i[o] -= embedded * v[o];
            double* row = J + static_cast<size_t>(o) * ctx.K;
            row[o] = weight * g - embedded;
            row[o + 1] = -open * l.gain * g;
            row[o + 2] = -row[o + 1];
        });
    }

    /// After `choose` moved a piece: the same tangents `i`, `J` at `v` with the new pieces, every other device untouched.
    template<class Ctx, class Devices>
    void swap(const Ctx& ctx, const Devices& devices, const double* v, double* i, double* J) const noexcept {
        devices([&](const RootDevice& dev) {
            const auto j = dev.compIndex;
            if (dev.kind != DeviceKind::OpAmp || j >= at.size() || at[j] == was[j])
                return;
            const auto l = law(ctx, dev);
            const int o = dev.portBase;
            double* row = J + static_cast<size_t>(o) * ctx.K;
            const double g = slope[j], raw = l.bias + l.gain * (v[o + 1] - v[o + 2]);
            double open;
            i[o] += g * clamped(l, was[j], raw, open);
            i[o] -= g * clamped(l, at[j], raw, open);
            row[o + 1] = -open * l.gain * g;
            row[o + 2] = -row[o + 1];
        });
    }
    static constexpr int kSwaps = 3;

    /// Class-AB outputs start at the current of the last sample, whatever the new source voltage is, and junctions no
    /// higher than their current allows: a cut sample leaves them off their laws.
    template<class Ctx, class Devices>
    void start(const Ctx& ctx, const Devices& devices, double* v, const double* i) const noexcept {
        devices([&](const RootDevice& dev) {
            const int o = dev.portBase;
            junctions(ctx, dev, v, i, v + o);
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
    /// junction where its law meets the load line of the linearised rest. The devices still to place follow each junction
    /// moved: two in series placed apart would undo each other for ever. `draw(port, a, b)` draws `a` amperes more at the
    /// port and `b` at the next; `drop(row)` is what that takes off v[row].
    template<class Ctx, class Devices, class Draw, class Drop>
    void place(const Ctx& ctx, const Devices& devices, int it, const double* v, const double* dv, const double* i,
               const double* J, double* vt, const Draw& draw, const Drop& drop, bool inOrder = false) noexcept {
        reordered = false;
        choose(ctx, devices, vt, it);
        std::bitset<1024> placed;
        const auto follow = [&](int first, double moved, double r) {
            if (moved != 0.0 && r > 0.0)
                devices([&](const RootDevice& other) {
                    if (other.kind == DeviceKind::Bjt && placed[other.portBase])
                        return;
                    for (int p = other.kind == DeviceKind::Bjt ? other.portBase : std::max(first, other.portBase); other.kind != DeviceKind::OpAmp && p < other.portBase + other.numPorts; ++p)
                        vt[p] += drop(p) * moved / r;
                });
        };
        const auto K = static_cast<size_t>(ctx.K);
        // Both junctions of a transistor at once: one at a time they trade the shared current back and forth.
        const auto transistor = [&](const RootDevice& dev) {
            const int o = dev.portBase;
            const auto& m = ctx.bjts[dev.compIndex];
            const double s = m.pnp ? -1.0 : 1.0, *row = J + static_cast<size_t>(o) * K + o, *next = row + K;
            placed.set(o);
            const auto limited = [&](double x0, double x1, double& y0, double& y1) {
                bool hit = false;
                const double be = m.diode.limit(s * x1, s * y1, hit), bc = m.diodeBc.limit(s * (x1 - x0), s * (y1 - y0), hit);
                y0 = s * (be - bc), y1 = s * be;
            };
            const double d0 = vt[o] - v[o], d1 = vt[o + 1] - v[o + 1];
            const double i0 = i[o] + row[0] * d0 + row[1] * d1, i1 = i[o + 1] + next[0] * d0 + next[1] * d1;
            draw(o, 1.0, 0.0);
            const double h00 = drop(o), h10 = drop(o + 1);
            draw(o, 0.0, 1.0);
            const double h01 = drop(o), h11 = drop(o + 1);
            const double a00 = 1.0 - h00 * row[0] - h01 * next[0], a01 = -h00 * row[1] - h01 * next[1];
            const double a10 = -h10 * row[0] - h11 * next[0], a11 = 1.0 - h10 * row[1] - h11 * next[1];
            const double det = a00 * a11 - a01 * a10;
            if (!(det > 1e-12)) {
                limited(v[o], v[o + 1], vt[o], vt[o + 1]);
                return;
            }
            const double r00 = (a11 * h00 - a01 * h10) / det, r01 = (a11 * h01 - a01 * h11) / det;
            const double r10 = (a00 * h10 - a10 * h00) / det, r11 = (a00 * h11 - a10 * h01) / det;
            const double w0 = vt[o] + r00 * i0 + r01 * i1, w1 = vt[o + 1] + r10 * i0 + r11 * i1;
            double x0 = v[o], x1 = v[o + 1];
            for (int n = 0; n < rounds(ctx); ++n) {
                spend(ctx);
                const auto y = m.evaluateValidatedTerminals(x0, x1);
                const double f0 = x0 + r00 * y.iC + r01 * y.iB - w0, f1 = x1 + r10 * y.iC + r11 * y.iB - w1;
                const double g00 = 1.0 + r00 * y.diC_dVce + r01 * y.diB_dVce, g01 = r00 * y.diC_dVbe + r01 * y.diB_dVbe;
                const double g10 = r10 * y.diC_dVce + r11 * y.diB_dVce, g11 = 1.0 + r10 * y.diC_dVbe + r11 * y.diB_dVbe;
                const double under = g00 * g11 - g01 * g10;
                double y0 = x0 - (g11 * f0 - g01 * f1) / under, y1 = x1 - (g00 * f1 - g10 * f0) / under;
                limited(x0, x1, y0, y1);
                if (!std::isfinite(y0) || !std::isfinite(y1))
                    break;
                const bool done = std::max(std::abs(y0 - x0), std::abs(y1 - x1)) < 1e-9;
                x0 = y0, x1 = y1;
                if (done)
                    break;
            }
            spend(ctx);
            const auto y = m.evaluateValidatedTerminals(x0, x1);
            draw(o, y.iC - i0 - row[0] * (x0 - vt[o]) - row[1] * (x1 - vt[o + 1]), y.iB - i1 - next[0] * (x0 - vt[o]) - next[1] * (x1 - vt[o + 1]));
            follow(o + dev.numPorts, -1.0, 1.0);
            vt[o] = x0, vt[o + 1] = x1;
        };
        devices([&](const RootDevice& dev) {
            const int o = dev.portBase;
            const double* row = J + static_cast<size_t>(o) * K + o;
            if (dev.kind == DeviceKind::OpAmp && ctx.opAmps[dev.compIndex].hasClassABOutput()) {
                const auto& oa = ctx.opAmps[dev.compIndex];
                const double limit = oa.outputCurrentLimit, from = drawn[dev.compIndex];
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
                // In a loop the transistor with the furthest to go comes first, down a chain the signal's order is better.
                const RootDevice *furthest = nullptr, *next = nullptr;
                double most = .02;
                devices([&](const RootDevice& other) {
                    if (other.kind != DeviceKind::Bjt || placed[other.portBase])
                        return;
                    const int q = other.portBase;
                    const auto& m = ctx.bjts[other.compIndex];
                    const double s = m.pnp ? -1.0 : 1.0, from = s * (v[q + 1] - v[q]), to = s * (vt[q + 1] - vt[q]);
                    const double span = std::max(std::abs(vt[q + 1] - v[q + 1]) / m.nfVt, std::max(from, to) > 0.0 ? std::abs(to - from) / m.nrVt : 0.0);
                    if (span > .02 && !next)
                        next = &other;
                    if (span > most)
                        furthest = &other, most = span;
                });
                reordered |= furthest != next;
                if (furthest)
                    transistor(inOrder ? *next : *furthest);
            } else if (dev.kind == DeviceKind::Jfet || dev.kind == DeviceKind::Mosfet) {
                if (std::max(std::abs(vt[o] - v[o]), std::abs(vt[o + 1] - v[o + 1])) <= .1)
                    return;
                // The drain current where the square law meets the load line both voltages move on: it only falls along it.
                draw(o, 1.0, 0.0);
                const double h0 = drop(o), h1 = drop(o + 1), rest = 1.0 - row[0] * h0 - row[1] * h1;
                if (!(rest > 1e-9))
                    return;
                const double tangent = i[o] + row[0] * (vt[o] - v[o]) + row[1] * (vt[o + 1] - v[o + 1]);
                const double r0 = h0 / rest, r1 = h1 / rest, w0 = vt[o] + r0 * tangent, w1 = vt[o + 1] + r1 * tangent;
                const auto drain = [&](double amps) {
                    spend(ctx);
                    return withFet(ctx.comp, dev.kind, dev.compIndex, [&](const auto& m) {
                        const auto y = m.evaluate(w1 - r1 * amps, w0 - r0 * amps);
                        return std::array{y.id, y.did_ds, y.did_gs};
                    });
                };
                double x = 0.0, a = 0.0, b = drain(0.0)[0];  // between no current and that of no load
                for (int n = 0; b != 0.0 && n < rounds(ctx); ++n) {
                    const auto [id, gds, gm] = drain(x);
                    const double f = x - id;
                    ((f > 0.0) == (b > 0.0) ? b : a) = x;
                    double next = x - f / (1.0 + r0 * gds + r1 * gm);
                    if (!((next - a) * (next - b) <= 0.0))
                        next = .5 * (a + b);
                    const bool done = std::abs(next - x) <= 1e-9 * std::abs(next);
                    x = next;
                    if (done)
                        break;
                }
                const double d0 = w0 - r0 * x - vt[o], d1 = w1 - r1 * x - vt[o + 1];
                draw(o, x - tangent - row[0] * d0 - row[1] * d1, 0.0);
                follow(o + dev.numPorts, -1.0, 1.0);
                vt[o] += d0, vt[o + 1] += d1;
            } else if (dev.kind == DeviceKind::Diode) {
                const auto& m = diode(ctx, dev);
                if (m.perveance > 0.0)
                    return;
                const RootDevice* twin = nullptr;
                const auto z = [&](int r, int c) { return ctx.Z[static_cast<size_t>(r) * K + static_cast<size_t>(c)]; };
                devices([&](const RootDevice& other) {
                    const int q = other.portBase;
                    if (other.kind == DeviceKind::Diode && q != o && std::abs(z(o, o) + z(o, q)) <= 1e-9 * z(o, o) &&
                        std::abs(z(o, o) - z(q, q)) <= 1e-9 * z(o, o) && ctx.vOc[o] + ctx.vOc[q] <= 1e-6)
                        twin = &other;
                });
                // Two diodes across one branch, a supply between them where they clamp to its rails.
                const double both = twin ? ctx.vOc[o] + ctx.vOc[twin->portBase] : 0.0;
                if (twin && twin->portBase < o)
                    vt[o] = both - vt[twin->portBase];
                if ((twin && twin->portBase < o) || std::abs(vt[o] - v[o]) <= .2 * (m.stack ? m.stack->nvt : m.nvt))
                    return;
                const int q = twin ? twin->portBase : o;
                const double slope = row[0] + (twin ? J[static_cast<size_t>(q) * K + q] : 0.0);
                bool limited = false;
                const double bound = m.limit(v[o], vt[o], limited);
                const auto pairLaw = [&](double x, double& y, double& dy) {
                    spend(ctx);
                    m.eval(x, y, dy);
                    if (twin) {
                        spend(ctx);
                        double y2, dy2;
                        diode(ctx, *twin).eval(both - x, y2, dy2);
                        y -= y2, dy += dy2;
                    }
                };
                draw(o, 1.0, 0.0);
                const double r = drop(o);
                const double x = meet(v[o], vt[o] - v[o], i[o] - (twin ? i[q] : 0.0), slope, r, bound,
                                      [&](double amps) { return amps < 0.0 && twin ? both - reach(diode(ctx, *twin), -amps) : reach(m, amps); }, pairLaw, rounds(ctx));
                follow(o + 1, x - vt[o], r);
                vt[o] = x;
            }
        });
    }

    /// A saturated output is a voltage, and so is a junction past what its current allows, while a cut commits currents:
    /// bring those ports back through the network, all at once, for they drive each other.
    template<class Ctx>
    static void intoRails(const Ctx& ctx, double* v, double* i) noexcept {
        constexpr int most = 32;
        const auto K = static_cast<size_t>(ctx.K);
        int set[most];
        double weight[most], series[most], past[most], m[most][most + 1];
        for (int round = 0, n = 0; round < 3; ++round) {
            const int before = n;
            const auto hold = [&](int port, double w, double ohms, double by) {
                const auto at = std::find(set, set + n, port) - set;
                if (at == n && (by == 0.0 || n == most))
                    return;
                n += at == n;
                set[at] = port, weight[at] = w, series[at] = ohms, past[at] = by;
            };
            for (const auto& dev : ctx.rootDevices)  // the slots go to the op-amps first
                if (dev.kind == DeviceKind::OpAmp && !ctx.opAmps[dev.compIndex].softRails) {
                    const auto& oa = ctx.opAmps[dev.compIndex];
                    const auto l = law(ctx, dev);
                    const double at = oa.sourceVoltageFromSolverCurrent(v[dev.portBase], i[dev.portBase]);
                    hold(dev.portBase, oa.outputVoltageWeight(), oa.outputImpedance, at - std::clamp(at, l.lo, l.hi));
                }
            for (const auto& dev : ctx.rootDevices)
                if (dev.kind == DeviceKind::Bjt || dev.kind == DeviceKind::Diode) {
                    double to[2];
                    junctions(ctx, dev, v, i, to);
                    for (int p = 0; p < (dev.kind == DeviceKind::Bjt ? 2 : 1); ++p)
                        hold(dev.portBase + p, 1.0, 0.0, v[dev.portBase + p] - to[p]);
                }
            if (n == before)
                return;
            for (int r = 0; r < n; ++r) {
                for (int c = 0; c < n; ++c)
                    m[r][c] = weight[r] * ctx.Z[static_cast<size_t>(set[r]) * K + set[c]] + (r == c ? series[r] : 0.0);
                m[r][n] = past[r];
            }
            for (int c = 0; c < n; ++c) {
                std::swap_ranges(m[c], m[c] + n + 1, *std::max_element(m + c, m + n, [c](const auto& a, const auto& b) { return std::abs(a[c]) < std::abs(b[c]); }));
                if (!std::isfinite(m[c][c]))
                    return;
                if (!(std::abs(m[c][c]) > 1e-3 * ctx.Z[static_cast<size_t>(set[c]) * (K + 1)]))  // the others hold it already
                    std::fill_n(m[c], n + 1, 0.0), m[c][c] = 1.0;
                for (int r = 0; r < n; ++r)
                    if (const double f = r == c ? 0.0 : m[r][c] / m[c][c]; f != 0.0)
                        for (int k = c; k <= n; ++k)
                            m[r][k] -= f * m[c][k];
            }
            for (int c = 0; c < n; ++c) {
                const double amps = m[c][n] / m[c][c];
                i[set[c]] += amps;
                for (size_t r = 0; r < K; ++r)
                    v[r] -= ctx.Z[r * K + set[c]] * amps;
            }
        }
    }

private:
    /// The port voltages of a transistor or diode with no junction higher than its current allows.
    template<class Ctx>
    static void junctions(const Ctx& ctx, const RootDevice& dev, const double* v, const double* i, double* to) noexcept {
        const int o = dev.portBase;
        if (dev.kind == DeviceKind::Bjt) {
            const auto& m = ctx.bjts[dev.compIndex];
            const double s = m.pnp ? -1.0 : 1.0, current = std::abs(i[o]) + std::abs(i[o + 1]);
            const double be = std::min(s * v[o + 1], ceiling(m.diode.vcrit, m.diode.nvt, m.diode.isat, 0.0, current));
            const double bc = std::min(s * (v[o + 1] - v[o]), ceiling(m.diodeBc.vcrit, m.diodeBc.nvt, m.diodeBc.isat, 0.0, current));
            to[1] = s * be, to[0] = s * (be - bc);
        } else if (dev.kind == DeviceKind::Diode) {
            const auto& m = diode(ctx, dev);
            to[0] = m.stack || m.perveance > 0.0 ? v[o] : std::min(v[o], ceiling(m.vcrit, m.nvt, m.isat, m.rs, i[o]));
        }
    }
    /// Placing junctions shares `placing` law evaluations a sample; spent, each placement still takes two rounds.
    template<class Ctx>
    static int rounds(const Ctx& ctx) noexcept { return ctx.placing > 0 ? 16 : 2; }
    template<class Ctx>
    static void spend(const Ctx& ctx) noexcept { --ctx.placing, ++ctx.deviceEvals; }
    /// The furthest voltage at which a junction can draw `amps`.
    static double reach(const DiodeModel& m, double amps) noexcept {
        if (m.stack || m.perveance > 0.0 || !(m.isat > 0.0))
            return std::copysign(std::numeric_limits<double>::infinity(), amps);
        if (amps >= 0.0)
            return m.nvt * std::log1p(amps / m.isat) + m.rs * amps;
        return m.bv > 0.0 ? m.breakdownV - reach(m.breakdownLaw ? *m.breakdownLaw : m, -amps) : -std::numeric_limits<double>::infinity();
    }
    /// Where a junction's law meets the load line that the step `dv` from `from` leaves it: `r` is the drop per ampere
    /// with every law on its tangent, this one's own `slope` still in it. A line that does not fall has no point to
    /// trust and takes `bound`, the classic limited step. Newton starts at the far end, which it never overshoots.
    template<class Reach, class Law>
    static double meet(double from, double dv, double current, double slope, double r, double bound, const Reach& far, const Law& law, int most) noexcept {
        const double rest = 1.0 - slope * r;
        if (!(r > 0.0 && rest > 1e-9))
            return bound;
        r /= rest;
        const double wave = from + dv + r * (current + slope * dv), end = far(wave / r);
        double lo = wave > 0.0 ? 0.0 : std::max(wave, end), hi = wave > 0.0 ? std::min(wave, end) : 0.0;
        double x = !std::isfinite(end) ? std::clamp(from, lo, hi) : wave > 0.0 ? hi : lo;
        for (int n = 0; n < most; ++n) {
            double y, dy;
            law(x, y, dy);
            const double f = x + r * y - wave;
            (f > 0.0 ? hi : lo) = x;
            double next = x - f / (1.0 + r * dy);
            if (!(next >= lo && next <= hi))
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
    static double clamped(const Law& l, int piece, double raw, double& slope) noexcept {
        slope = piece ? 0.0 : 1.0;
        return piece > 0 ? l.hi : piece < 0 ? l.lo : raw;
    }
    /// Highest voltage a junction can have at `current`, once past the critical one.
    static double ceiling(double vcrit, double nvt, double is, double rs, double current) noexcept {
        return vcrit > 0.0 ? std::max(vcrit, nvt * std::log1p(std::abs(current) / is) + rs * std::abs(current)) : 1e300;
    }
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
