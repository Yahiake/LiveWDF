#pragma once

#include "wdf/solver/PentodePlatePair.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>

namespace wdf::solver {

/// Preview's linearised start solves an eligible pentode pair by elimination (RootNewton::solvePairPass): the setting
/// "Exact output tube solve", on by default. LIVEWDF_PAIR_SOLVE=0|1 overrides it, for benches and tests.
inline std::atomic<bool> gPairSolve{[] { const char* on = std::getenv("LIVEWDF_PAIR_SOLVE"); return !on || *on != '0'; }()};
inline void setPairSolve(bool on) {
    if (!std::getenv("LIVEWDF_PAIR_SOLVE"))
        gPairSolve.store(on, std::memory_order_relaxed);
}

// A push-pull pentode pair solved exactly at a drive q on its six ports (plate, grid, screen of each tube, the rest of
// the circuit held): v = q - Zp i. Every quadric law is Ip = E P(vp), Is = E S(vp) with emission E(vg, vs). For a given
// E the plate is DerkDPlate's quadratic and the screen follows, so one tube is one monotone scalar in E bracketed by
// [0, E(vg, Vs0)]. The grids couple to nothing in the pair and solve first, in closed form (Wright omega). One tube cut
// off: one scalar; both on: 2-D Newton on the plates; a plate driven below its cathode: the two scalars in turn. Double
// precision throughout: in float a plate's ulp at power-tube voltages is above Preview's stop.
class PentodePairSolve {
public:
    /// The Newton steps one `eliminate` may take, whatever it has to try: the solve's cost has a ceiling.
    static constexpr int kSteps = 6;

    /// Warm start across iterates and samples: each tube's emission and plate, and the last case. `open`: the steps ran out, so the
    /// answer is the best iterate and no root yet. `seed`: that iterate was far off, so the next call starts from each tube alone.
    struct Warm {
        double E[2]{-1., -1.}, plate[2]{};
        int pairCase = 0;
        bool open = false, seed = false;
    };
    enum Case { Off, OneOff, BothOn, PlateOff };
    using Tubes = const ReefmanPentode* const (&)[2];

    /// The warm start at a root with the pair's port voltages v and currents i.
    static Warm warmAt(Tubes t, const double* v, const double* i) noexcept {
        Warm w;
        for (int k = 0; k < 2; ++k)
            w.E[k] = std::max(i[3 * k + 2] / split(*t[k], v[3 * k]).S, 0.), w.plate[k] = v[3 * k];
        w.pairCase = w.E[0] > 0. && w.E[1] > 0. && w.plate[0] > 0. && w.plate[1] > 0. ? BothOn : OneOff;
        return w;
    }

    /// Ports v, currents i and the laws' Jacobian J at the pair's root, from the estimate `ahead`, else from the last root `st`.
    /// `evals` counts emission evaluations and on-tests.
    static Case eliminate(Tubes t, const double* q, const double (&Zp)[6][6], const Warm& ahead, Warm& st, double itol, double* v,
                          double* i, double (&J)[6][6], long long& evals) noexcept {
        double vg[2], ig[2], dig[2];
        for (int k = 0; k < 2; ++k)
            vg[k] = grid(*t[k], q[3 * k + 1], Zp[3 * k + 1][3 * k + 1], ig[k], dig[k]);
        const bool on0 = on(*t[0], vg[0], q[2], evals), on1 = on(*t[1], vg[1], q[5], evals);
        One s[2];
        for (int k = 0; k < 2; ++k)
            s[k] = {q[3 * k], q[3 * k + 2], 0., split(*t[k], q[3 * k]), 0., 0.};
        const auto drive = [&](int o, const One& k, int kk) {
            return One{q[3 * o] - Zp[3 * o][3 * kk] * k.E * k.s.P, q[3 * o + 2] - Zp[3 * o + 2][3 * kk + 2] * k.E * k.s.S, 0., {}, 0., 0.};
        };
        const bool seeded = std::exchange(st.seed, false);
        int steps = 0;
        const auto alone = [&](int k, double E0, double vp0, double vs0) {
            return tube(*t[k], E0, vp0, vg[k], vs0, Zp[3 * k][3 * k], Zp[3 * k + 2][3 * k + 2], itol, evals, steps);
        };
        Case c = Off;
        if (on0 != on1) {
            // A non-negative screen mutual only lowers the partner's screen: it stays off.
            const int k = on0 ? 0 : 1, o = 1 - k;
            s[k] = alone(k, ahead.E[k], q[3 * k], q[3 * k + 2]);
            s[o] = drive(o, s[k], k);
            s[o].s = split(*t[o], s[o].vp);
            c = OneOff;
        } else if (on0) {
            c = bothDriven(t, q, Zp, vg, ahead, st, itol, s, evals, steps, seeded, alone, drive);
        }
        st.pairCase = c;
        st.open = s[0].open || s[1].open;
        for (int k = 0; k < 2; ++k) {
            const int p = 3 * k, g = p + 1, sc = p + 2;
            v[p] = s[k].vp, v[g] = vg[k], v[sc] = s[k].vs;
            i[p] = s[k].E * s[k].s.P, i[g] = ig[k], i[sc] = s[k].E * s[k].s.S;
            for (int a = p; a < p + 3; ++a)
                std::fill(J[a] + p, J[a] + p + 3, 0.);
            if (s[k].E > 0.) {
                J[p][p] = s[k].E * s[k].s.dP, J[p][g] = s[k].eg * s[k].s.P, J[p][sc] = s[k].es * s[k].s.P;
                J[sc][p] = s[k].E * s[k].s.dS, J[sc][g] = s[k].eg * s[k].s.S, J[sc][sc] = s[k].es * s[k].s.S;
            }
            J[g][g] = dig[k];
            st.E[k] = s[k].E, st.plate[k] = s[k].vp;
        }
        return c;
    }

    /// B (6 x n, row-major) := (I + Zp J)^-1 B: how the pair's ports follow its drive. J is eliminate's, one block per tube.
    /// A grid's row of I + Zp J is its diagonal alone, so the grids solve first and leave plates and screens a 4 x 4.
    static bool sensitivity(const double (&Zp)[6][6], const double (&J)[6][6], double* B, int n) noexcept {
        constexpr int ps[4] = {0, 2, 3, 5};
        for (const int g : {1, 4}) {
            const double d = 1. + Zp[g][g] * J[g][g];
            if (!(std::abs(d) > 0.))
                return false;
            for (int j = 0; j < n; ++j)
                B[g * n + j] /= d;
        }
        double A[4][6]{};
        int perm[4] = {0, 1, 2, 3};
        for (int a = 0; a < 4; ++a) {
            A[a][ps[a]] = 1.;
            for (int k = 0; k < 6; ++k)
                for (int c = k / 3 * 3; c < k / 3 * 3 + 3 && Zp[ps[a]][k] != 0.; ++c)
                    A[a][c] += Zp[ps[a]][k] * J[k][c];
            for (int j = 0; j < n; ++j)
                B[ps[a] * n + j] -= A[a][1] * B[n + j] + A[a][4] * B[4 * n + j];
        }
        // LU with partial pivoting over the columns ps: multipliers below the diagonal, reciprocal pivots on it.
        for (int c = 0; c < 4; ++c) {
            int p = c;
            for (int r = c + 1; r < 4; ++r)
                p = std::abs(A[r][ps[c]]) > std::abs(A[p][ps[c]]) ? r : p;
            if (!(std::abs(A[p][ps[c]]) > 0.))
                return false;
            std::swap(A[p], A[c]);
            std::swap(perm[p], perm[c]);
            A[c][ps[c]] = 1. / A[c][ps[c]];
            for (int r = c + 1; r < 4; ++r) {
                A[r][ps[c]] *= A[c][ps[c]];
                for (int k = c + 1; k < 4; ++k)
                    A[r][ps[k]] -= A[r][ps[c]] * A[c][ps[k]];
            }
        }
        for (int j = 0; j < n; ++j) {
            double x[4];
            for (int a = 0; a < 4; ++a) {
                x[a] = B[ps[perm[a]] * n + j];
                for (int k = 0; k < a; ++k)
                    x[a] -= A[a][ps[k]] * x[k];
            }
            for (int a = 3; a >= 0; --a) {
                for (int k = a + 1; k < 4; ++k)
                    x[a] -= A[a][ps[k]] * x[k];
                x[a] *= A[a][ps[a]];
            }
            for (int a = 0; a < 4; ++a)
                B[ps[a] * n + j] = x[a];
        }
        return true;
    }

private:
    struct Split {
        double P = 0., S = 0., dP = 0., dS = 0.;
    };
    struct One {
        double vp = 0., vs = 0., E = 0.;
        Split s;
        double eg = 0., es = 0.;
        bool open = false;
    };
    /// The iterate with the smallest residual, in volts.
    struct Best {
        One s[2];
        double left = std::numeric_limits<double>::infinity();
    };

    static Split split(const ReefmanPentode& t, double vp) noexcept {
        const auto& q = *t.quadric;
        if (vp < 0.)
            return {0., q.rho + q.sigma, 0., 0.};
        const double k = 1. / (1. + q.beta * vp);
        return {q.plate * (1. - k) + q.lambda * vp, q.rho + q.sigma * k, q.plate * q.beta * k * k + q.lambda,
                -q.sigma * q.beta * k * k};
    }

    static double emission(const ReefmanPentode& t, double vg, double vs, double& eg, double& es,
                           long long& evals) noexcept {
        ++evals;
        double e = 0.;
        eg = es = 0.;
        if (vs > 0.)
            t.quadric->emission(vg, vs, e, eg, es);
        eg *= t.count, es *= t.count;
        return e * t.count;
    }

    static bool on(const ReefmanPentode& t, double vg, double vs, long long& evals) noexcept {
        ++evals;
        const auto& q = *t.quadric;
        for (int j = 0; j < 5 && vs > 0.; ++j)
            if (vg + q.av[j] * vs - q.knot[j] > 0.)
                return true;
        return false;
    }

    static double grid(const ReefmanPentode& t, double qg, double zgg, double& ig, double& dig) noexcept {
        // vg + zgg ig(vg) = qg. Below the law's cutoff ig is constant; above it vg = c - Vt w with
        // w e^w = (a / Vt) e^(c / Vt), Fritsch's iteration for w.
        const double is = t.grid_is * t.count, a = zgg * is, vt = t.grid_vt, c = qg + a;
        ig = -is, dig = 0.;
        if (c < -37. * vt)
            return c;
        const double z = c / vt + std::log(a / vt);
        double w = z > 1. ? z - std::log(z) + std::log(z) / z : std::exp(z) / (1. + std::exp(z));
        for (int it = 0; it < 8 && w > 0.; ++it) {
            const double r = z - w - std::log(w), w1 = w + 1., u = w1 * (w1 + 2. * r / 3.);
            w *= 1. + r / w1 * (u - .5 * r) / (u - r);
            if (std::abs(r) < 1e-14)
                break;
        }
        ig = vt * w / zgg - is, dig = (ig + is) / vt;
        return c - vt * w;
    }

    static One tube(const ReefmanPentode& t, double E0, double vp0, double vg, double vs0, double zpp, double zss,
                    double itol, long long& evals, int& steps) noexcept {
        const auto& q = *t.quadric;
        const auto plate = [&](double E) { return DerkDPlate{1. / q.beta, E * q.lambda, E * q.plate, E}.isolatedVoltage(vp0, zpp); };
        double lo = 0., hi = std::numeric_limits<double>::infinity(), eg = 0., es = 0.;
        const auto bracket = [&] { double g, s; hi = emission(t, vg, vs0, g, s, evals); };
        if (E0 < 0.)
            bracket();
        if (hi <= 0.)
            return {vp0, vs0, 0., split(t, vp0), 0., 0.};
        double E = E0 < 0. ? .5 * hi : std::clamp(E0, lo, hi);
        bool open = false;
        while (!open) {
            ++steps;
            const double vp = plate(E);
            const Split s = split(t, vp);
            const double dvp = vp <= 0. ? 0. : -(zpp * s.P) / (1. + E * zpp * s.dP);
            const double vs = vs0 - E * zss * s.S, dvs = -zss * s.S - E * zss * s.dS * dvp;
            const double r = E - emission(t, vg, vs, eg, es, evals), dr = 1. - es * dvs;
            (r < 0. ? lo : hi) = E;
            const double step = dr > 0. ? -r / dr : 1e300;
            // The last step is taken without another evaluation: the error it leaves is its square.
            if (std::abs(step) * (zpp * s.P + zss * s.S + 1.) <= itol) {
                E += step;
                break;
            }
            double next = E + step;
            if (!(lo < next && next < hi) && std::isinf(hi))
                bracket();
            E = lo < next && next < hi ? next : .5 * (lo + hi);
            open = steps >= kSteps;
        }
        const double vp = plate(E);
        const Split s = split(t, vp);
        return {vp, vs0 - E * zss * s.S, E, s, eg, es, open};
    }

    /// Both drives above cutoff: Newton on both plates from the estimate, or from the last root when that walks a plate below zero.
    /// Without either, or after a far-off answer, the stronger tube alone and then the other at its drive.
    static Case bothDriven(Tubes t, const double* q, const double (&Zp)[6][6], const double* vg, const Warm& ahead, Warm& st, double itol,
                           One (&s)[2], long long& evals, int& steps, bool seeded, const auto& alone, const auto& drive) noexcept {
        Best best;
        for (const Warm* w : {&ahead, static_cast<const Warm*>(&st)})
            if (!seeded && steps < kSteps && w->pairCase == BothOn && w->plate[0] > 0. && w->plate[1] > 0. &&
                both(t, w->plate[0], w->plate[1], q, Zp, vg, itol, s, evals, steps, best, w == &ahead))
                return BothOn;
        const auto power = [&](int j) { return ahead.E[j] * split(*t[j], ahead.plate[j]).P; };
        const int k = power(0) >= power(1) ? 0 : 1, o = 1 - k;
        // A plate below its cathode draws nothing and ties its tube to the other by the screen mutual alone.
        const auto pull = [&](double E, double vp) { return vp <= 0. ? Zp[3 * k + 2][3 * o + 2] * std::max(E, 0.) * split(*t[o], vp).S : 0.; };
        double E[2] = {ahead.E[0], ahead.E[1]}, shift = pull(E[o], ahead.plate[o]);
        while (steps < kSteps) {
            s[k] = alone(k, E[k], q[3 * k], q[3 * k + 2] - shift);
            s[o] = drive(o, s[k], k);
            const bool off = !on(*t[o], vg[o], s[o].vs, evals), left = steps < kSteps;
            if (!off && left)
                s[o] = alone(o, E[o], s[o].vp, s[o].vs);
            else
                s[o].E = off ? 0. : std::max(E[o], 0.), s[o].s = split(*t[o], s[o].vp), s[o].open = !off;
            const double moved = pull(s[o].E, s[o].vp) - shift;
            if (std::abs(moved) < itol && (off || s[o].vp <= 0.))
                return off ? OneOff : PlateOff;
            if (!off && s[o].vp > 0.) {
                if (left && both(t, std::max(s[0].vp, 1e-3), std::max(s[1].vp, 1e-3), q, Zp, vg, itol, s, evals, steps, best, false))
                    return BothOn;
                break;
            }
            shift += moved, E[0] = s[0].E, E[1] = s[1].E;
        }
        if (std::isfinite(best.left))
            s[0] = best.s[0], s[1] = best.s[1], st.seed = !seeded && best.left > .1;
        s[0].open = true;
        return BothOn;
    }

    /// Both tubes on: Newton on the two plates (given the plates, the plate rows give E = Ip / P and the screens follow).
    static bool both(Tubes t, double x0, double x1, const double* q, const double (&Zp)[6][6], const double* vg,
                     double itol, One (&o)[2], long long& evals, int& steps, Best& best, bool estimate) noexcept {
        const double det = Zp[0][0] * Zp[3][3] - Zp[0][3] * Zp[3][0];
        const double Y[2][2] = {{Zp[3][3] / det, -Zp[0][3] / det}, {-Zp[3][0] / det, Zp[0][0] / det}};
        const double Zs[2][2] = {{Zp[2][2], Zp[2][5]}, {Zp[5][2], Zp[5][5]}};
        double x[2] = {x0, x1}, Ip[2], f[2];
        const auto at = [&] {
            for (int k = 0; k < 2; ++k) {
                Ip[k] = Y[k][0] * (q[0] - x[0]) + Y[k][1] * (q[3] - x[1]);
                o[k].s = split(*t[k], x[k]);
                o[k].E = Ip[k] / o[k].s.P;
            }
            for (int k = 0; k < 2; ++k)
                o[k].vs = q[3 * k + 2] - (Zs[k][0] * o[0].E * o[0].s.S + Zs[k][1] * o[1].E * o[1].s.S);
            return o[0].s.P > 0. && o[1].s.P > 0.;
        };
        bool ok = false;
        while (steps < kSteps && at()) {
            ++steps;
            for (int k = 0; k < 2; ++k)
                f[k] = emission(*t[k], vg[k], o[k].vs, o[k].eg, o[k].es, evals);
            double left = 0.;
            for (int k = 0; k < 2; ++k)
                left = std::max(left, std::abs(o[k].E - f[k]) * (Zp[3 * k][3 * k] * o[k].s.P + Zp[3 * k + 2][3 * k + 2] * o[k].s.S));
            if (left < best.left) {
                best = {{o[0], o[1]}, left};
                best.s[0].vp = x[0], best.s[1].vp = x[1];
            }
            double dE[2][2], dIs[2][2], Jm[2][2];
            for (int k = 0; k < 2; ++k)
                for (int j = 0; j < 2; ++j)
                    dE[k][j] = (-Y[k][j] - (k == j ? o[k].E * o[k].s.dP : 0.)) / o[k].s.P;
            for (int k = 0; k < 2; ++k)
                for (int j = 0; j < 2; ++j)
                    dIs[k][j] = dE[k][j] * o[k].s.S + (k == j ? o[k].E * o[k].s.dS : 0.);
            for (int k = 0; k < 2; ++k)
                for (int j = 0; j < 2; ++j)
                    Jm[k][j] = -Y[k][j] + o[k].es * (Zs[k][0] * dIs[0][j] + Zs[k][1] * dIs[1][j]) * o[k].s.P -
                               (k == j ? f[k] * o[k].s.dP : 0.);
            const double r0 = Ip[0] - f[0] * o[0].s.P, r1 = Ip[1] - f[1] * o[1].s.P;
            const double dj = Jm[0][0] * Jm[1][1] - Jm[0][1] * Jm[1][0];
            if (dj == 0. || !std::isfinite(dj))
                break;
            const double d0 = (Jm[1][1] * r0 - Jm[0][1] * r1) / dj, d1 = (-Jm[1][0] * r0 + Jm[0][0] * r1) / dj;
            double s = 1.;
            while ((x[0] - s * d0 <= 0. || x[1] - s * d1 <= 0.) && s > 1e-3)
                s *= .5;
            if (estimate && s < 1.)
                break;
            x[0] = std::max(x[0] - s * d0, 1e-9), x[1] = std::max(x[1] - s * d1, 1e-9);
            if (s == 1. && std::max(std::abs(d0), std::abs(d1)) < itol) {
                ok = true;
                break;
            }
        }
        if (!ok || !at() || o[0].E < 0. || o[1].E < 0.)
            return false;
        o[0].vp = x[0], o[1].vp = x[1];
        return true;
    }
};

} // namespace wdf::solver
