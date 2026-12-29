#pragma once

#include "wdf/solver/RootNewton.h"

#include <array>
#include <atomic>
#include <cstdlib>

namespace wdf::solver {

/// Preview's setting "Exact tube solve", on by default; off plays the solves before it. LIVEWDF_TUBE_SOLVE=0|1 overrides
/// it, for benches and tests.
inline std::atomic<bool> gTubeSolve{[] { const char* on = std::getenv("LIVEWDF_TUBE_SOLVE"); return !on || *on != '0'; }()};
inline void setTubeSolve(bool on) {
    if (!std::getenv("LIVEWDF_TUBE_SOLVE"))
        gTubeSolve.store(on, std::memory_order_relaxed);
}

// A root of triodes and at most two quadric pentodes in bounded work: from the last sample's root, at most `steps` Newton
// steps of one factorisation, one evaluation of each tube and closed forms. In place of step limits and a line search each
// step ends with every tube exactly on its own law, where that meets the load line the linearised network gives it
// (nonlinear elimination: Lanzkron, Rose and Wilkes 1996; Cai and Keyes 2002). A sample still open after the last step
// plays that step's currents with the port voltages every linear equation gives them, as LiveSPICE does.
class TubeSolve {
public:
    static constexpr int steps = 8, maxPorts = 64;

    static bool eligible(const NewtonContext& ctx) noexcept {
        return gTubeSolve.load(std::memory_order_relaxed) && !ctx.staticMode && !ctx.frozen && ctx.K <= maxPorts &&
            ctx.pentodes.size() <= 2 && std::ranges::all_of(ctx.rootDevices, [&](const RootDevice& d) {
                if (d.kind == DeviceKind::Triode)
                    return true;
                if (d.kind != DeviceKind::Pentode)
                    return false;
                const Pentode& m = ctx.pentodes[d.compIndex];
                return m.modelKind == PentodeModelKind::Reefman && m.useReefman && m.reefman.quadric != nullptr;
            });
    }

    /// `kept`: ii and J are the laws' at vv, the last root.
    static void solve(NewtonContext& ctx, bool kept, double tol, const BlockView& view) noexcept {
        const int K = ctx.K;
        std::array<double, maxPorts> last{};
        bool mixed = false;
        if (!kept) {
            RootNewton::pinDomains(ctx, view);
            RootNewton::currentsInto(ctx, ctx.vv, ctx.ii, ctx.J);
        }
        RootNewton::residualInto(ctx, ctx.vv, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
        double base = RootNewton::maxAbs(ctx.F, K);
        for (int it = 0; it < steps && base >= ctx.modeTol; ++it) {
            ++ctx.newtonIters;
            std::array<double, 2> aboveTangent{};
            if (!newtonStep(ctx, aboveTangent)) {
                project(ctx);
                break;
            }
            // Inside the powered stop the tangent lands the sample, unless its step crosses a knee.
            if (base < tol && RootNewton::maxAbs(ctx.dv, K) <= 1e-2) {
                tangentCurrents(ctx, aboveTangent, ctx.ii);
                for (int r = 0; r < K; ++r)
                    ctx.vv[r] += ctx.dv[r];
                base = 0.;
                break;
            }
            ontoLaws(ctx, aboveTangent);
            // A step that undoes the last one cycles between two active sets: Anderson's depth one mix (Walker and Ni 2011).
            // Never twice in a row, which shrinks onto a knee that is no root.
            double dot = 0., now = 0., was = 0.;
            for (int r = 0; r < K; ++r) {
                const double d = ctx.vt[r] - ctx.vv[r];
                dot += d * last[r], now += d * d, was += last[r] * last[r];
            }
            mixed = !mixed && dot < -.5 * std::sqrt(now * was) && now > .25 * was;
            if (mixed) {
                const double keep = (was - dot) / (now - 2. * dot + was);
                for (double& d : ctx.dv) d *= keep;
                for (double& i : aboveTangent) i *= keep;
                ontoLaws(ctx, aboveTangent);
            }
            for (int r = 0; r < K; ++r)
                last[r] = ctx.vt[r] - ctx.vv[r];
            RootNewton::currentsInto(ctx, ctx.vt, ctx.iv, ctx.Jt);
            RootNewton::residualInto(ctx, ctx.vt, ctx.vOc, ctx.Z, ctx.iv, ctx.ft);
            base = RootNewton::maxAbs(ctx.ft, K);
            if (it + 1 == steps && !(base < tol)) {
                ctx.ii.swap(ctx.bestI);
                project(ctx);
                break;
            }
            ctx.vv.swap(ctx.vt);
            ctx.ii.swap(ctx.iv);
            ctx.J.swap(ctx.Jt);
            ctx.F.swap(ctx.ft);
        }
        ctx.keptBest = false;
        ctx.lastResidual = base;
        ctx.lastConverged = base < tol;
    }

private:
    /// Port voltages from the currents `ii`: every linear equation holds.
    static void project(NewtonContext& ctx) noexcept {
        RootNewton::residualInto(ctx, ctx.vOc, ctx.vOc, ctx.Z, ctx.ii, ctx.F);
        for (int r = 0; r < ctx.K; ++r)
            ctx.vv[r] = ctx.vOc[r] - ctx.F[r];
    }

    /// The Newton step `dv`, a conducting pentode grid moved to where its exact law meets the rest of the linearised network.
    /// A grid's tangent alone walks down the exponential one thermal voltage a step.
    static bool newtonStep(NewtonContext& ctx, std::array<double, 2>& aboveTangent) noexcept {
        const int n = ctx.nRed;
        int pivots[maxPorts];
        RootNewton::assemble(ctx);
        if (!detail::factorLUData(ctx.Mr.data(), pivots, n))
            return false;
        detail::solveLUData(ctx.Mr.data(), pivots, ctx.rN.data(), n);
        RootNewton::expand(ctx, ctx.rN.data(), ctx.F.data(), ctx.dv.data());
        for (const auto& dev : ctx.rootDevices) {
            if (dev.kind != DeviceKind::Pentode)
                continue;
            const int g = dev.portBase + 1;
            const double slope = ctx.J[g * ctx.K + g], tangent = ctx.vv[g] + ctx.dv[g];
            const int j = static_cast<int>(std::find(ctx.redCol.begin(), ctx.redCol.begin() + n, g) - ctx.redCol.begin());
            if (j == n || !(tangent > 0. || slope * ctx.Z[g * ctx.K + g] > .01))
                continue;
            double unit[maxPorts]{}, answer[maxPorts];
            constexpr double none[maxPorts]{};
            unit[j] = 1.;
            detail::solveLUData(ctx.Mr.data(), pivots, unit, n);
            RootNewton::expand(ctx, unit, none, answer);
            const double z = -answer[g], rest = 1. - z * slope;
            if (!(z > 0. && rest > 1e-12))
                continue;
            const double offset = ctx.ii[g] - slope * ctx.vv[g];
            double ig, dig;
            const double v = PentodePairSolve::grid(ctx.pentodes[dev.compIndex].reefman, (tangent + z * offset) / rest, z / rest, ig, dig);
            const double above = ig - (offset + slope * v);
            for (int r = 0; r < ctx.K; ++r)
                ctx.dv[r] += answer[r] * above;
            aboveTangent[dev.compIndex] = above;
        }
        return true;
    }

    /// `i` = the currents of the step `dv` from `ii`.
    static void tangentCurrents(const NewtonContext& ctx, const std::array<double, 2>& aboveTangent, std::vector<double>& i) noexcept {
        for (const auto& dev : ctx.rootDevices) {
            const int o = dev.portBase;
            for (int r = o; r < o + dev.numPorts; ++r) {
                double sum = ctx.ii[r];
                for (int c = o; c < o + dev.numPorts; ++c)
                    sum += ctx.J[r * ctx.K + c] * ctx.dv[c];
                i[r] = sum;
            }
            if (dev.kind == DeviceKind::Pentode)
                i[o + 1] += aboveTangent[dev.compIndex];
        }
    }

    /// vt, bestI: the step's end with each triode (its domain included), pentode grid and coupled plate pair solved exactly on
    /// the load line its tangent currents define.
    static void ontoLaws(NewtonContext& ctx, const std::array<double, 2>& aboveTangent) noexcept {
        const int K = ctx.K;
        auto &v = ctx.vt, &i = ctx.bestI;
        const auto z = [&](int a, int b) { return ctx.Z[a * K + b]; };
        for (int r = 0; r < K; ++r)
            v[r] = ctx.vv[r] + ctx.dv[r];
        tangentCurrents(ctx, aboveTangent, i);
        for (const auto& dev : ctx.rootDevices) {
            const int p = dev.portBase;
            if (dev.kind == DeviceKind::Triode) {
                const int g = p + 2;
                const double plate = v[p] + z(p, p) * i[p] + z(p, g) * i[g], grid = v[g] + z(g, p) * i[p] + z(g, g) * i[g];
                auto& pin = const_cast<unsigned char&>(ctx.triodeDomainPin[p]);
                pin = RootClosedForms::solveTriode(ctx.comp.of<TriodeDevice>()[dev.compIndex].model, plate, grid, ctx.Z.data(), p, K, i[p], i[g]);
                v[p] = pin == 1 ? i[p] * TriodeModel::kShort * z(p, p) : plate - z(p, p) * i[p] - z(p, g) * i[g];
                v[g] = grid - z(g, p) * i[p] - z(g, g) * i[g];
            } else if (const int g = p + 1; z(g, g) > 0.) {
                double dig;
                v[g] = PentodePairSolve::grid(ctx.pentodes[dev.compIndex].reefman, v[g] + z(g, g) * i[g], z(g, g), i[g], dig);
            }
        }
        if (const RootDevice* pair = RootNewton::coupledPentodes(ctx)) {
            const int l = pair[0].portBase, r = pair[1].portBase;
            const double cold[2][3] = {{-1., v[l + 1], v[l + 2]}, {-1., v[r + 1], v[r + 2]}};
            const double driveL = v[l] + z(l, l) * i[l] + z(l, r) * i[r], driveR = v[r] + z(r, l) * i[l] + z(r, r) * i[r];
            DerkDPlate left, right;
            double plateL, plateR;
            if (left.at(ctx.pentodes[pair[0].compIndex], cold[0], 0.) && right.at(ctx.pentodes[pair[1].compIndex], cold[1], 0.) &&
                solvePentodePlatePair(left, right, driveL, driveR, z(l, l), z(r, r), z(l, r), plateL, plateR)) {
                v[l] = plateL, v[r] = plateR;
                i[l] = left.current(plateL), i[r] = right.current(plateR);
            }
        }
    }
};

} // namespace wdf::solver
