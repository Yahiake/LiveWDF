#pragma once

#include "wdf/solver/RootNewton.h"

#include <algorithm>
#include <cmath>

namespace wdf::solver {

/// Newton on the tubes' drives q = vOc - Zoff i, where every triode and the output pair answer i = R(q) exactly on their own
/// load lines, so the error left in a step is the network's alone. A corner two tubes push each other across makes the sharp
/// slopes flip for ever. How far a step undoes the last one then softens the whole circuit at once: the step is cut to land
/// between the two, and every slope is averaged over the stretch its tube just crossed, sharp again as the error falls. The residual is always the
/// real circuit's (Jacobian smoothing, Chen, Qi and Sun 1998; Bui and Elman 2018), so running out of steps leaves the last
/// linearised currents, never a rounded tube's.
class DriveNewton {
    static constexpr int nMax = 32;
    static constexpr double kFade = .25;  ///< the share of the last step's gentleness that stays

    struct Unit {
        const RootDevice* dev;
        int base, n, port[6];
        double q[6], i[6], S[6][6];
        PentodePairSolve::Warm warm;
    };
    struct Net {
        const NewtonContext& ctx;
        Unit unit[nMax / 2]{};
        int units = 0, n = 0, port[nMax]{}, own[nMax]{};
        explicit Net(const NewtonContext& c) noexcept : ctx(c) {}
        double z(int a, int b) const noexcept { return ctx.Z[static_cast<size_t>(port[a]) * ctx.K + port[b]]; }
        /// Impedance a unit solves itself. Output grids solve alone, so what couples them (a shared bias feed) is network.
        bool inside(int a, int b) const noexcept {
            const Unit& u = unit[own[a]];
            return own[a] == own[b] && !(u.n == 6 && a != b && (a - u.base) % 3 == 1);
        }
        /// Row t of vOc - Zoff i, or of -Zoff i alone.
        double drive(const double* i, int t, bool open = true) const noexcept {
            double s = open ? ctx.vOc[port[t]] : 0.;
            for (int u = 0; u < n; ++u)
                if (!inside(t, u))
                    s -= z(t, u) * i[u];
            return s;
        }
    };

    static bool gather(Net& net) noexcept {
        const NewtonContext& ctx = net.ctx;
        const RootDevice* pair = ctx.pentodes.empty() ? nullptr : RootNewton::eliminablePair(ctx, nMax - 6, true);
        if (ctx.staticMode || ctx.frozen || (!ctx.pentodes.empty() && !pair) || 2 * ctx.rootDevices.size() + 2 > nMax)
            return false;
        for (const auto& d : ctx.rootDevices) {
            if (d.kind == DeviceKind::Pentode && &d != pair)
                continue;
            if (d.kind != DeviceKind::Pentode && !(d.kind == DeviceKind::Triode && d.numActiveRows == 2))
                return false;
            Unit& u = net.unit[net.units];
            u.dev = &d, u.base = net.n, u.n = &d == pair ? 6 : 2, u.warm = {};
            for (int k = 0; k < u.n; ++k) {
                u.port[k] = &d == pair ? pair[k / 3].portBase + k % 3 : d.portBase + 2 * k;
                net.port[net.n] = u.port[k], net.own[net.n++] = net.units;
            }
            ++net.units;
        }
        return net.units > 0;
    }

    /// `u`'s currents and their slopes at its drive.
    static bool respond(NewtonContext& ctx, Unit& u) noexcept {
        const auto z = [&](int a, int b) { return ctx.Z[static_cast<size_t>(u.port[a]) * ctx.K + u.port[b]]; };
        if (u.n == 2) {
            ++ctx.deviceEvals;
            const auto& m = ctx.comp.of<TriodeDevice>()[u.dev->compIndex].model;
            const int pin = RootClosedForms::solveTriode(m, u.q[0], u.q[1], ctx.Z.data(), u.dev->portBase, ctx.K, u.i[0], u.i[1]);
            const_cast<unsigned char&>(ctx.triodeDomainPin[u.dev->portBase]) = static_cast<unsigned char>(pin);
            const double vp = pin == 1 ? 0. : u.q[0] - z(0, 0) * u.i[0] - z(0, 1) * u.i[1], vg = u.q[1] - z(1, 0) * u.i[0] - z(1, 1) * u.i[1];
            double g = 0., p = 0., dig = 0.;
            m.gridCurrent(vg, dig);
            if (pin == 0) {
                const auto c = m.evaluateQuadric(vg, vp);
                g = c.dvgk, p = c.dvpk;
            } else if (pin == 1)
                p = 1. / (TriodeModel::kShort * z(0, 0));
            // S = J (I + Z J)^-1 with J = [p g; 0 dig].
            const double a = 1. + z(0, 0) * p, b = z(0, 0) * g + z(0, 1) * dig, c = z(1, 0) * p, d = 1. + z(1, 0) * g + z(1, 1) * dig;
            const double det = a * d - b * c;
            u.S[0][0] = (p * d - g * c) / det, u.S[0][1] = (g * a - p * b) / det;
            u.S[1][0] = -dig * c / det, u.S[1][1] = dig * a / det;
            return std::isfinite(det) && det != 0.;
        }
        double Zp[6][6], v[6], J[6][6]{}, W[36]{};
        for (int a = 0; a < 6; ++a) {
            W[7 * a] = 1.;
            for (int b = 0; b < 6; ++b)
                Zp[a][b] = a % 3 == 1 && a != b ? 0. : z(a, b);
        }
        const ReefmanPentode* tubes[2] = {&ctx.pentodes[u.dev[0].compIndex].reefman, &ctx.pentodes[u.dev[1].compIndex].reefman};
        for (int tries = 0; PentodePairSolve::eliminate(tubes, u.q, Zp, u.warm, u.warm, 1e-4, v, u.i, J, ctx.deviceEvals) == PentodePairSolve::Miss; ++tries) {
            u.warm = {};
            if (tries)
                return false;
        }
        if (!PentodePairSolve::sensitivity(Zp, J, W, 6))
            return false;
        for (int a = 0; a < 6; ++a)
            for (int b = 0; b < 6; ++b) {
                u.S[a][b] = 0.;
                for (int k = a / 3 * 3; k < a / 3 * 3 + 3; ++k)
                    u.S[a][b] += J[a][k] * W[6 * k + b];
            }
        return true;
    }

    /// The network's currents `i` for the units' slopes, each output grid on its own law instead of its tangent: a tangent
    /// walks down that exponential one thermal voltage a step.
    static bool linearSolve(const Net& net, double* i) noexcept {
        const int n = net.n;
        double A[nMax * nMax];
        int pivots[nMax];
        for (int t = 0; t < n; ++t) {
            const Unit& u = net.unit[net.own[t]];
            const int s = t - u.base;
            std::fill_n(A + t * n, n, 0.);
            A[t * n + t] = 1., i[t] = u.i[s];
            for (int k = 0; k < u.n; ++k) {
                const int m = u.base + k;
                i[t] += u.S[s][k] * (net.ctx.vOc[net.port[m]] - u.q[k]);
                for (int c = 0; c < n; ++c)
                    if (!net.inside(m, c))
                        A[t * n + c] += u.S[s][k] * net.z(m, c);
            }
        }
        if (!detail::factorLUData(A, pivots, n))
            return false;
        detail::solveLUData(A, pivots, i, n);
        for (int k = 0; k < net.units; ++k)
            for (int g = 1; net.unit[k].n == 6 && g < 6; g += 3) {
                const int t = net.unit[k].base + g;
                double x[nMax]{}, ig, dig;
                x[t] = 1.;
                detail::solveLUData(A, pivots, x, n);
                if (!(x[t] > 1e-9))
                    continue;
                const double rest = -net.drive(x, t, false) / x[t], z = rest + net.z(t, t);
                if (!(z > 0.))
                    continue;
                PentodePairSolve::grid(net.ctx.pentodes[net.unit[k].dev[g / 3].compIndex].reefman, net.drive(i, t) + rest * i[t], z, ig, dig);
                const double add = (ig - i[t]) / x[t];
                for (int r = 0; r < n; ++r)
                    i[r] += add * x[r];
            }
        return true;
    }

public:
    /// False when a device has no exact answer here; the caller then takes its own pass.
    static bool solve(NewtonContext& ctx, int maxIter, double tol) noexcept {
        Net net(ctx);
        if (!gather(net))
            return false;
        double i[nMax], moved[nMax]{}, error = 0., gentle = 0.;
        for (int t = 0; t < net.n; ++t) {
            Unit& u = net.unit[net.own[t]];
            double& q = u.q[t - u.base] = ctx.vv[net.port[t]];
            for (int c = 0; c < u.n; ++c)
                q += net.inside(t, u.base + c) ? net.z(t, u.base + c) * ctx.ii[u.port[c]] : 0.;
            i[t] = ctx.ii[net.port[t]];
        }
        bool ok = true, solved = false;
        for (int k = 0; k < net.units; ++k) {
            Unit& u = net.unit[k];
            if (u.n == 6) {
                double v[6];
                for (int c = 0; c < 6; ++c)
                    v[c] = ctx.vv[u.port[c]];
                const ReefmanPentode* tubes[2] = {&ctx.pentodes[u.dev[0].compIndex].reefman, &ctx.pentodes[u.dev[1].compIndex].reefman};
                u.warm = PentodePairSolve::warmAt(tubes, v, i + u.base);
            }
            ok &= respond(ctx, u);
        }
        const bool lands = ctx.powerTubes;
        for (int it = 0; ok && linearSolve(net, i); ++it) {
            double q[nMax], step = 1., far = 0., undone = 0., length = 0.;
            for (int t = 0; t < net.n; ++t) {
                q[t] = net.drive(i, t);
                const double d = q[t] - net.unit[net.own[t]].q[t - net.unit[net.own[t]].base];
                far = std::max(far, std::abs(d)), undone -= d * moved[t], length += moved[t] * moved[t];
            }
            // Inside the loose stop one linear step takes the rest out, unless it crosses a knee.
            if ((solved = lands && it > 0 && error < tol && far <= 1e-2))
                break;
            // Out of steps: the currents on the last tangents stand.
            if (it == maxIter || ctx.remaining <= 0 || (it > 0 && ctx.spent()))
                break;
            ++ctx.newtonIters, --ctx.remaining;
            // A step back past the last start leaves the root between the two: take the middle.
            if (ctx.raw & NewtonContext::Sharpen && undone > .7 * length)
                step -= .5 * std::min(undone / length, 1.);
            Unit was[nMax / 2];
            std::copy_n(net.unit, net.units, was);
            for (int tries = 0; tries < 4; ++tries, step *= .5) {
                ok = true;
                for (int k = 0; k < net.units; ++k) {
                    Unit& u = net.unit[k];
                    for (int c = 0; c < u.n; ++c)
                        u.q[c] = was[k].q[c] + step * (q[u.base + c] - was[k].q[c]);
                    u.warm = was[k].warm;
                    ok &= respond(ctx, u);
                }
                if (ok)
                    break;
            }
            if (!ok)
                break;
            double now[nMax], next = 0., back = 0., size = 0.;
            for (int t = 0; t < net.n; ++t)
                now[t] = net.unit[net.own[t]].i[t - net.unit[net.own[t]].base];
            for (int t = 0; t < net.n; ++t) {
                const int c = t - net.unit[net.own[t]].base;
                const double d = net.unit[net.own[t]].q[c] - was[net.own[t]].q[c];
                next = std::max(next, std::abs(net.drive(now, t) - net.unit[net.own[t]].q[c]));
                back -= d * moved[t], size += moved[t] * moved[t], moved[t] = d;
            }
            if (!std::isfinite(next))
                break;
            const double reversed = size > 0. ? std::clamp(back / size, 0., 1.) : 0., left = it > 0 && error > 0. ? std::min(1., next / error) : 0.;
            gentle = ctx.raw & NewtonContext::Sharpen && next >= tol ? std::max(reversed * left, kFade * gentle) : 0.;
            error = next;
            if ((solved = error < (lands ? ctx.modeTol : tol))) {
                std::copy_n(now, net.n, i);
                break;
            }
            ctx.limitHits += gentle > 1e-3;
            for (int k = 0; gentle > 1e-3 && k < net.units; ++k) {
                Unit& u = net.unit[k];
                double length = 0.;
                for (int c = 0; c < u.n; ++c)
                    length += moved[u.base + c] * moved[u.base + c];
                for (int r = 0; length > 1e-6 && r < u.n; ++r) {
                    double off = u.i[r] - was[k].i[r];
                    for (int c = 0; c < u.n; ++c)
                        off -= u.S[r][c] * moved[u.base + c];
                    for (int c = 0; c < u.n; ++c)
                        u.S[r][c] += gentle * off * moved[u.base + c] / length;
                }
            }
        }
        std::fill_n(ctx.ii.data(), ctx.K, 0.);
        for (int t = 0; t < net.n; ++t)
            ctx.ii[net.port[t]] = i[t];
        RootNewton::projectCurrents(ctx);
        ctx.keptBest = false;
        ctx.lastResidual = ctx.bestFn = error;
        ctx.lastConverged = solved;
        if (!solved && ctx.tangentEnd)
            ctx.remaining = -1;
        return true;
    }
};

} // namespace wdf::solver
