#pragma once

#include "wdf/solver/RootNewton.h"

#include <algorithm>
#include <cmath>

namespace wdf::solver {

/// Newton on the devices' drives q = vOc - Zoff i, where every device answers i = R(q) in closed form on its own load line, so
/// the error left in a step is the network's alone. A corner two devices push each other across makes the sharp slopes flip for
/// ever. How far a step undoes the last one then softens the whole circuit at once: the step is cut to land between the two, and
/// every slope is averaged over the stretch its device just crossed, sharp again as the error falls. The residual is always the
/// real circuit's (Jacobian smoothing, Chen, Qi and Sun 1998; Bui and Elman 2018), so running out of steps leaves the last
/// linearised currents, never a rounded law's.
class DriveNewton {
    static constexpr int nMax = 32;
    static constexpr double kFade = .25;  ///< the share of the last step's gentleness that stays

    struct Unit {
        const RootDevice *dev, *mate;  ///< mate: the pentode on the same output transformer
        int base, n, port[6];
        double q[6], i[6], S[6][6];
    };
    struct Net {
        const NewtonContext& ctx;
        Unit unit[nMax]{};
        int units = 0, n = 0, port[nMax]{}, own[nMax]{};
        explicit Net(const NewtonContext& c) noexcept : ctx(c) {}
        bool paired(const RootDevice& d) const noexcept { return std::any_of(unit, unit + units, [&](const Unit& u) { return u.mate == &d; }); }
        double z(int a, int b) const noexcept { return ctx.Z[static_cast<size_t>(port[a]) * ctx.K + port[b]]; }
        /// Impedance a unit solves itself. In pentodes: each grid's own and the plates', which leaves the answer in closed form;
        /// the screens' and what couples the grids (a shared bias feed) is network. An op-amp's inputs carry no current.
        bool inside(int a, int b) const noexcept {
            const Unit& u = unit[own[a]];
            return own[a] == own[b] && (u.dev->kind == DeviceKind::Pentode ? PentodePairSolve::closed(a - u.base, b - u.base) : u.dev->kind != DeviceKind::OpAmp || b == u.base);
        }
        bool screen(int t) const noexcept { return unit[own[t]].dev->kind == DeviceKind::Pentode && (t - unit[own[t]].base) % 3 == 2; }
        double off[nMax * nMax], open[nMax];  ///< Zoff and vOc in the units' order
        void lay() noexcept {
            for (int t = 0; t < n; ++t) {
                open[t] = ctx.vOc[port[t]];
                for (int u = 0; u < n; ++u)
                    off[t * n + u] = inside(t, u) ? 0. : z(t, u);
            }
        }
        /// Zoff i, row t.
        double fed(const double* i, int t) const noexcept {
            double s = 0.;
            for (int u = 0; u < n; ++u)
                s += off[t * n + u] * i[u];
            return s;
        }
        double drive(const double* i, int t) const noexcept { return open[t] - fed(i, t); }
    };

    /// Whether the device answers its own load line in closed form.
    static bool exact(const NewtonContext& ctx, const RootDevice& d) noexcept {
        const size_t c = d.compIndex;
        const auto own = [&](int a) { return ctx.Z[static_cast<size_t>(d.portBase + a) * (ctx.K + 1)]; };
        switch (d.kind) {
        case DeviceKind::Triode:
            return d.numActiveRows == 2;
        case DeviceKind::Pentode: {
            const auto& m = ctx.pentodes[c];
            return own(0) > 0. && own(1) > 0. && (m.modelKind == PentodeModelKind::Koren || (m.useReefman && m.reefman.quadric));
        }
        case DeviceKind::Diode: {
            const auto& m = ctx.comp.of<DiodeDevice>()[c].model;
            return own(0) > 0. && !m.stack && m.perveance == 0. && m.isat > 0.;
        }
        case DeviceKind::ControlledRes:
            return !ctx.comp.otaCurrentLaw[c] && ctx.comp.dbx200Crossover[c] == 0.;
        case DeviceKind::OpAmp:
            return !ctx.opAmps[c].hasClassABOutput() && !ctx.opAmps[c].softRails;
        default:
            return false;
        }
    }

    /// The next pentode across the output transformer, which pulls this plate the other way. Four tubes make two such pairs.
    static const RootDevice* otherSide(const Net& net, const RootDevice& d) noexcept {
        const NewtonContext& ctx = net.ctx;
        const RootDevice* best = nullptr;
        double most = 0.;
        for (const RootDevice* o = &d + 1; o != ctx.rootDevices.data() + ctx.rootDevices.size(); ++o)
            if (o->kind == DeviceKind::Pentode && !net.paired(*o))
                if (const double z = ctx.Z[static_cast<size_t>(d.portBase) * ctx.K + o->portBase]; z < most)
                    best = o, most = z;
        return best;
    }

    static bool gather(Net& net) noexcept {
        const NewtonContext& ctx = net.ctx;
        if (ctx.staticMode || ctx.frozen)
            return false;
        for (const auto& d : ctx.rootDevices) {
            if (net.paired(d))
                continue;
            const RootDevice* mate = d.kind == DeviceKind::Pentode ? otherSide(net, d) : nullptr;
            Unit& u = net.unit[net.units];
            const bool triode = d.kind == DeviceKind::Triode;
            u.dev = &d, u.mate = mate, u.base = net.n, u.n = triode ? 2 : mate ? 6 : d.numPorts;
            if (net.n + u.n > nMax || !exact(ctx, d) || (mate && !exact(ctx, *mate)))
                return false;
            for (int k = 0; k < u.n; ++k) {
                u.port[k] = k < 3 ? d.portBase + (triode ? 2 : 1) * k : mate->portBase + k - 3;
                net.port[net.n] = u.port[k], net.own[net.n++] = net.units;
            }
            ++net.units;
        }
        net.lay();
        return net.units > 0;
    }

    /// `u`'s currents and their slopes at its drive.
    static bool respond(NewtonContext& ctx, Unit& u) noexcept {
        const auto z = [&](int a, int b) { return ctx.Z[static_cast<size_t>(u.port[a]) * ctx.K + u.port[b]]; };
        const size_t comp = u.dev->compIndex;
        switch (u.dev->kind) {
        case DeviceKind::Diode: {
            // The junction with the load line's resistance in series is the same closed law.
            ++ctx.deviceEvals;
            const auto& m = ctx.comp.of<DiodeDevice>()[comp].model;
            if (m.bv != 0. && u.q[0] <= -m.bv)
                return false;
            DiodeModel(m.isat, m.n, m.rs + z(0, 0), m.rp).eval(u.q[0], u.i[0], u.S[0][0]);
            return true;
        }
        case DeviceKind::ControlledRes:
            u.S[0][0] = 1. / (std::max(ctx.ctrlResValues[comp], 1e-12) + z(0, 0));
            u.i[0] = u.S[0][0] * u.q[0];
            return true;
        case DeviceKind::OpAmp: {
            ++ctx.deviceEvals;
            const auto& amp = ctx.opAmps[comp];
            const double prev = ctx.opAmpVp[comp], alpha = std::clamp(ctx.opAmpAlpha[comp], 0., 1.), gain = alpha * amp.openLoopGain / (1. + alpha);
            const auto source = [&](double d) { double slope; return OpAmpEngineLaw::sourceVoltage(amp, d, prev, alpha, ctx.opAmpMaxDv[comp], false, &slope); };
            // i = g (weight out - s), s = clamp(prev / (1 + alpha) + gain (in - (z1 - z2) i)).
            const double low = source(-1e9), high = source(1e9), weight = amp.outputVoltageWeight(), g = 1. / (amp.outputImpedance + weight * z(0, 0));
            const double loop = gain * (z(1, 0) - z(2, 0)) * g, open = prev / (1. + alpha) + gain * (u.q[1] - u.q[2]) - loop * weight * u.q[0];
            const bool held = loop >= 1. || open <= (1. - loop) * low || open >= (1. - loop) * high;
            const double s = loop >= 1. ? open + loop * high >= high ? high : low : std::clamp(open / (1. - loop), low, high);
            const double in = held ? 0. : gain / (1. - loop), out = held ? 0. : -loop * weight / (1. - loop);
            std::fill_n(u.S[0], 18, 0.);
            u.S[0][0] = g * (weight - out), u.S[0][1] = -g * in, u.S[0][2] = g * in;
            u.i[0] = g * (weight * u.q[0] - s), u.i[1] = u.i[2] = 0.;
            return true;
        }
        case DeviceKind::Triode: {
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
        default:
            break;
        }
        double Zp[6][6]{};
        for (int a = 0; a < u.n; ++a)
            for (int b = 0; b < u.n; ++b)
                Zp[a][b] = PentodePairSolve::closed(a, b) ? z(a, b) : 0.;
        const Pentode* tubes[2] = {&ctx.pentodes[comp], u.mate ? &ctx.pentodes[u.mate->compIndex] : nullptr};
        if (!u.mate)
            u.q[3] = u.i[3] = 0.;
        return PentodePairSolve::atScreens(tubes, u.q, Zp, u.i, u.S, ctx.deviceEvals);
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
                i[t] += u.S[s][k] * (net.open[m] - u.q[k]);
                for (int c = 0; c < n; ++c)
                    A[t * n + c] += u.S[s][k] * net.off[m * n + c];
            }
        }
        if (!detail::factorLUData(A, pivots, n))
            return false;
        detail::solveLUData(A, pivots, i, n);
        for (int k = 0; k < net.units; ++k)
            for (int g = 1; net.unit[k].dev->kind == DeviceKind::Pentode && g < net.unit[k].n; g += 3) {
                const int t = net.unit[k].base + g;
                if (net.unit[k].S[g][g] < 1e-9 && net.drive(i, t) < -1.)
                    continue;  // stays off, its tangent is its law
                double x[nMax]{}, ig, dig;
                x[t] = 1.;
                detail::solveLUData(A, pivots, x, n);
                if (!(x[t] > 1e-9))
                    continue;
                const double rest = net.fed(x, t) / x[t], z = rest + net.z(t, t);
                if (!(z > 0.))
                    continue;
                const auto& tube = net.ctx.pentodes[(g > 3 ? net.unit[k].mate : net.unit[k].dev)->compIndex];
                const double fed = net.drive(i, t) + rest * i[t];
                tube.modelKind == PentodeModelKind::Koren ? PentodePairSolve::grid(tube.koren, fed, z, ig, dig) : PentodePairSolve::grid(tube.reefman, fed, z, ig, dig);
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
        for (int k = 0; k < net.units; ++k)
            ok &= respond(ctx, net.unit[k]);
        if (!ok)
            return false;
        for (int it = 0; linearSolve(net, i); ++it) {
            double q[nMax], step = 1., far = 0., undone = 0., length = 0.;
            for (int t = 0; t < net.n; ++t) {
                q[t] = net.drive(i, t);
                if (net.screen(t))  // current only pulls a screen down from its supply
                    q[t] = std::clamp(q[t], 0., std::max(net.open[t], 0.));
                const double d = q[t] - net.unit[net.own[t]].q[t - net.unit[net.own[t]].base];
                far = std::max(far, std::abs(d)), undone -= d * moved[t], length += moved[t] * moved[t];
            }
            // Inside the stop the last tangents take the rest out, unless that crosses a knee.
            if ((solved = it > 0 && error < tol && far <= 1e-2))
                break;
            // Out of steps: the currents on the last tangents stand.
            if (it == maxIter || ctx.remaining <= 0 || (it > 0 && ctx.spent()))
                break;
            ++ctx.newtonIters, --ctx.remaining;
            // A step back past the last start leaves the root between the two: take the middle.
            if (ctx.raw & NewtonContext::Sharpen && undone > .7 * length)
                step -= .5 * std::min(undone / length, 1.);
            Unit was[nMax];
            std::copy_n(net.unit, net.units, was);
            for (int tries = 0; tries < 4; ++tries, step *= .5) {
                ok = true;
                for (int k = 0; k < net.units; ++k) {
                    Unit& u = net.unit[k];
                    for (int c = 0; c < u.n; ++c)
                        u.q[c] = was[k].q[c] + step * (q[u.base + c] - was[k].q[c]);
                    ok &= respond(ctx, u);
                }
                if (ok)
                    break;
            }
            if (!ok)
                return false;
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
            ctx.softened += gentle > 1e-3;
            for (int k = 0; gentle > 1e-3 && k < net.units; ++k) {
                Unit& u = net.unit[k];
                double length = 0.;  // over grids and plates, where the corners are
                for (int c = 0; c < u.n; ++c)
                    length += net.screen(u.base + c) ? 0. : moved[u.base + c] * moved[u.base + c];
                for (int r = 0; length > 1e-6 && r < u.n; ++r) {
                    double off = u.i[r] - was[k].i[r];
                    for (int c = 0; c < u.n; ++c)
                        off -= u.S[r][c] * moved[u.base + c];
                    for (int c = 0; c < u.n; ++c)
                        u.S[r][c] += net.screen(u.base + c) ? 0. : gentle * off * moved[u.base + c] / length;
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
