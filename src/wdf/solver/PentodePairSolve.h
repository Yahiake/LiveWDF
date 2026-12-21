#pragma once

#include "wdf/solver/PentodePlatePair.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <utility>

namespace wdf::solver {

// A push-pull pentode pair solved exactly at a drive q on its six ports (plate, grid, screen of each tube, the rest of
// the circuit held): v = q - Zp i. Every quadric law is Ip = E P(vp), Is = E S(vp) with emission E(vg, vs). For a given
// E the plate is DerkDPlate's quadratic and the screen follows, so one tube is one monotone scalar in E bracketed by
// [0, E(vg, Vs0)]. The grids couple to nothing in the pair and solve first, in closed form (Wright omega). One tube cut
// off: one scalar; both on: 2-D Newton on the plates; a plate driven below its cathode: the two scalars in turn. Double
// precision throughout: in float a plate's ulp at power-tube voltages is above Preview's stop.
/// Diag, LWDF_CLOSED_COUNT=1: how the pair pass and its closed-form tubes went, on stderr at exit.
struct ClosedCount {
    static inline const bool on = std::getenv("LWDF_CLOSED_COUNT") != nullptr;
    static inline long long cases[5], gridOn, tubes, firstRegion, moved, plateOff, noRoot, polishMiss, passes, passMiss;
    ~ClosedCount() {
        if (on)
            std::fprintf(stderr, "closed-count eliminate off %lld oneoff %lld bothon %lld plateoff %lld miss %lld gridon %lld | "
                         "tubes %lld first-region %lld moved %lld plate-below-cathode %lld no-root %lld polish-miss %lld | "
                         "passes %lld pass-miss %lld\n", cases[0], cases[1], cases[2], cases[3], cases[4], gridOn, tubes,
                         firstRegion, moved, plateOff, noRoot, polishMiss, passes, passMiss);
    }
};
inline ClosedCount gClosedCountReport;

class PentodePairSolve {
public:
    /// Warm start across iterates and samples: each tube's emission and plate, and the last case.
    struct Warm {
        double E[2]{-1., -1.}, plate[2]{};
        int pairCase = 0;
    };
    enum Case { Off, OneOff, BothOn, PlateOff, Miss };
    using Tubes = const ReefmanPentode* const (&)[2];

    /// The warm start at a root with the pair's port voltages v and currents i.
    static Warm warmAt(Tubes t, const double* v, const double* i) noexcept {
        Warm w;
        for (int k = 0; k < 2; ++k)
            w.E[k] = std::max(i[3 * k + 2] / split(*t[k], v[3 * k]).S, 0.), w.plate[k] = v[3 * k];
        w.pairCase = w.E[0] > 0. && w.E[1] > 0. && w.plate[0] > 0. && w.plate[1] > 0. ? BothOn : OneOff;
        return w;
    }

    /// Ports v, currents i and the laws' Jacobian J at the pair's root. `evals` counts emission evaluations and on-tests.
    static Case eliminate(Tubes t, const double* q, const double (&Zp)[6][6], Warm& st, double itol, double* v,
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
        const auto alone = [&](int k, double E0, double vp0, double vs0) {
            if (t[k]->quadric->closedForm())
                return closedTube(*t[k], E0, vp0, vg[k], vs0, Zp[3 * k][3 * k], Zp[3 * k + 2][3 * k + 2], itol, evals);
            return tube(*t[k], E0, vp0, vg[k], vs0, Zp[3 * k][3 * k], Zp[3 * k + 2][3 * k + 2], itol, evals);
        };
        Case c = Off;
        if (on0 != on1) {
            // A non-negative screen mutual only lowers the partner's screen: it stays off.
            const int k = on0 ? 0 : 1, o = 1 - k;
            s[k] = alone(k, st.E[k], q[3 * k], q[3 * k + 2]);
            s[o] = drive(o, s[k], k);
            s[o].s = split(*t[o], s[o].vp);
            c = OneOff;
        } else if (on0) {
            c = st.pairCase == BothOn && st.plate[0] > 0. && st.plate[1] > 0. &&
                both(t, st.plate[0], st.plate[1], q, Zp, vg, itol, s, evals) ? BothOn : Miss;
            if (c == Miss) {
                // Seeds: each tube alone, the stronger one's current moves the other's drive.
                One r[2] = {alone(0, st.E[0], q[0], q[2]), alone(1, st.E[1], q[3], q[5])};
                const int k = r[0].E * r[0].s.P >= r[1].E * r[1].s.P ? 0 : 1, o = 1 - k;
                One d = drive(o, r[k], k);
                if (!on(*t[o], vg[o], d.vs, evals)) {
                    s[k] = r[k];
                    s[o] = d;
                    s[o].s = split(*t[o], d.vp);
                    c = OneOff;
                } else {
                    r[o] = alone(o, st.E[o], d.vp, d.vs);
                    if (r[o].vp <= 0.) {
                        for (int pass = 0; pass < 3; ++pass) {
                            const double shift = Zp[3 * k + 2][3 * o + 2] * r[o].E * r[o].s.S;
                            r[k] = alone(k, r[k].E, q[3 * k], q[3 * k + 2] - shift);
                            d = drive(o, r[k], k);
                            r[o] = alone(o, r[o].E, d.vp, d.vs);
                        }
                        if (r[o].vp <= 0.) {
                            s[0] = r[0], s[1] = r[1];
                            c = PlateOff;
                        }
                    }
                    if (c != PlateOff && both(t, std::max(r[0].vp, 1e-3), std::max(r[1].vp, 1e-3), q, Zp, vg, itol, s, evals))
                        c = BothOn;
                }
            }
        }
        if (ClosedCount::on) {
            ++ClosedCount::cases[c];
            ClosedCount::gridOn += ig[0] > -t[0]->grid_is * t[0]->count || ig[1] > -t[1]->grid_is * t[1]->count;
        }
        if (c == Miss) {
            st.pairCase = Miss;
            return c;
        }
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
        st.pairCase = c;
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
        int steps = 0;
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
                    double itol, long long& evals) noexcept {
        const auto& q = *t.quadric;
        const auto plate = [&](double E) { return DerkDPlate{1. / q.beta, E * q.lambda, E * q.plate, E}.isolatedVoltage(vp0, zpp); };
        double lo = 0., hi = std::numeric_limits<double>::infinity(), eg = 0., es = 0.;
        const auto bracket = [&] { double g, s; hi = emission(t, vg, vs0, g, s, evals); };
        if (E0 < 0.)
            bracket();
        if (hi <= 0.)
            return {vp0, vs0, 0., split(t, vp0), 0., 0., 0};
        double E = E0 < 0. ? .5 * hi : std::clamp(E0, lo, hi);
        int it = 0;
        for (; it < 80; ++it) {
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
        }
        const double vp = plate(E);
        const Split s = split(t, vp);
        return {vp, vs0 - E * zss * s.S, E, s, eg, es, it + 1};
    }

    /// A closed-form tube alone: the quartic's emission, then one step of `tube` as polish and residual check. A miss
    /// (no consistent root, or a residual the step does not clear) leaves the tube to `tube`'s own iteration.
    static One closedTube(const ReefmanPentode& t, double E0, double vp0, double vg, double vs0, double zpp, double zss,
                          double itol, long long& evals) noexcept {
        const double Eq = closedEmission(t, E0, vp0, vg, vs0, zpp, zss);
        One o = tube(t, Eq >= 0. ? Eq : E0, vp0, vg, vs0, zpp, zss, itol, evals);
        if (ClosedCount::on)
            ++ClosedCount::tubes, ClosedCount::noRoot += Eq < 0., ClosedCount::polishMiss += Eq >= 0. && o.steps > 1;
        return o;
    }

    /// The emission of a closed-form tube alone (one screen weight a, knots ascending, no fade), or -1 if no hinge region
    /// holds a root. In region j, E = f_j(u) = A2 u^2 - 2 B1 u + C0 with u = vg + a vs; the plate row gives
    /// E = (vp0 - vp) / (zpp P(vp)), the screen row vs = vs0 - zss E S(vp), so u is a ratio of quadratics in vp and
    /// E = f_j(u) is a quartic in vp (a plate below its cathode has P = 0: a quadratic in E). Along the load line u rises
    /// with vp, so a root whose u lies in region j is the tube's only root. The walk starts in the warm emission's region
    /// and, on a miss, the side of the region's upper knot the load line crosses on tells which way the root lies.
    static double closedEmission(const ReefmanPentode& t, double E0, double vp0, double vg, double vs0, double zpp,
                                 double zss) noexcept {
        const auto& q = *t.quadric;
        const double a = q.av[0], U0 = vg + a * vs0, n = t.count, b = q.beta;
        int top = 0;
        while (top < 5 && q.knot[top] < U0)
            ++top;
        if (top == 0 || vs0 <= 0.)
            return 0.;
        double A2[5], B1[5], C0[5], Ek[5];
        for (int j = 0; j < top; ++j) {
            const double c = n * q.coef[j], k = q.knot[j];
            A2[j] = (j ? A2[j - 1] : 0.) + c, B1[j] = (j ? B1[j - 1] : 0.) + c * k, C0[j] = (j ? C0[j - 1] : 0.) + c * k * k;
            Ek[j] = (A2[j] * k - 2. * B1[j]) * k + C0[j];
        }
        int j = top - 1;
        if (E0 >= 0.)
            while (j > 0 && Ek[j] > E0)
                --j;
        const double tolU = 1e-9 * (1. + std::abs(U0));
        // The law has no fade: a screen at or below its cathode is outside the form (u = vg + a vs > vg).
        const auto inRegion = [&](int r, double u) {
            return u > vg && u >= q.knot[r] - tolU && u <= (r + 1 < top ? q.knot[r + 1] : U0) + tolU;
        };
        const bool plateOn = vp0 > 0.;
        if (ClosedCount::on && !plateOn)
            ++ClosedCount::plateOff;
        const double sOff = q.rho + q.sigma, gam = a * zss * sOff;
        const double r = zss / zpp, q1 = q.plate * b + q.lambda, q2 = q.lambda * b;  // vp P(vp) (1 + b vp) / vp = q1 vp + q2 vp^2
        const double N[3] = {-a * r * sOff * vp0, U0 * q1 - a * r * (q.rho * b * vp0 - sOff), U0 * q2 + a * r * q.rho * b};
        const double V[3] = {0., q1, q2}, L[3] = {vp0, b * vp0 - 1., -b};
        const auto mul = [](const double* x, const double* y, double* z) {
            z[0] = x[0] * y[0], z[1] = x[0] * y[1] + x[1] * y[0], z[2] = x[0] * y[2] + x[1] * y[1] + x[2] * y[0];
            z[3] = x[1] * y[2] + x[2] * y[1], z[4] = x[2] * y[2];
        };
        double LV[5], NN[5], NV[5], VV[5];
        mul(L, V, LV), mul(N, N, NN), mul(N, V, NV), mul(V, V, VV);
        const auto rootIn = [&](int rg) {
            if (!plateOn) {
                double e[3];
                const int m = poly::realQuadraticRoots(A2[rg] * gam * gam, 2. * gam * (B1[rg] - A2[rg] * U0) - 1.,
                                                       (A2[rg] * U0 - 2. * B1[rg]) * U0 + C0[rg], e);
                for (int i = 0; i < m; ++i)
                    if (e[i] >= 0. && inRegion(rg, U0 - gam * e[i]))
                        return e[i];
                return -1.;
            }
            double p[5], x[4], sc = 1.;
            for (int k = 0; k < 5; ++k, sc *= vp0)
                p[k] = (LV[k] - zpp * (A2[rg] * NN[k] - 2. * B1[rg] * NV[k] + C0[rg] * VV[k])) * sc;
            const int m = p[4] != 0. ? poly::realQuarticRoots(p[3] / p[4], p[2] / p[4], p[1] / p[4], p[0] / p[4], x)
                                     : poly::realCubicRoots(p[3], p[2], p[1], p[0], x);
            for (int i = 0; i < m; ++i) {
                const double vp = x[i] * vp0, vpl = vp * (q1 + q2 * vp);
                if (vp > 0. && vp <= vp0 && inRegion(rg, (N[0] + vp * (N[1] + vp * N[2])) / vpl))
                    return (vp0 - vp) * (1. + b * vp) / (zpp * vpl);
            }
            return -1.;
        };
        double E = rootIn(j);
        if (E >= 0.) {
            ClosedCount::firstRegion += ClosedCount::on;
            return E;
        }
        // Past the upper knot's emission the load line sits below that knot: the root lies lower, else higher.
        int dir = -1;
        if (j + 1 < top) {
            const double Eu = Ek[j + 1];
            double u = U0 - gam * Eu;
            if (plateOn) {
                const double vp = DerkDPlate{1. / b, Eu * q.lambda, Eu * q.plate, Eu}.isolatedVoltage(vp0, zpp);
                u = vg + a * (vs0 - Eu * zss * (q.rho + q.sigma / (1. + b * vp)));
            }
            dir = u >= q.knot[j + 1] ? 1 : -1;
        }
        ClosedCount::moved += ClosedCount::on;
        for (j += dir; j >= 0 && j < top; j += dir)
            if ((E = rootIn(j)) >= 0.)
                return E;
        return -1.;
    }

    /// Both tubes on: Newton on the two plates (given the plates, the plate rows give E = Ip / P and the screens follow).
    static bool both(Tubes t, double x0, double x1, const double* q, const double (&Zp)[6][6], const double* vg,
                     double itol, One (&o)[2], long long& evals) noexcept {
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
        for (int it = 0; it < 40 && at(); ++it) {
            for (int k = 0; k < 2; ++k)
                f[k] = emission(*t[k], vg[k], o[k].vs, o[k].eg, o[k].es, evals);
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
