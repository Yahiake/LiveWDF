#pragma once

#include "wdf/solver/PentodePlatePair.h"

#include <algorithm>
#include <array>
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
    /// The lab's bound on the Newton steps of one `eliminate`, 0 for none; each solve inside it takes at least one.
    /// `unfinished`: the last answer stopped there, so the outer step may not call itself converged on it.
    static inline thread_local int innerBound = 0, innerUsed = 0;
    /// What all calls of one sample share, 0 for no limit; `innerSteps` counts them. Each call still takes one.
    static inline thread_local int innerPool = 0, innerMost = 0;
    /// The limits of one sample; a DC solve on the same thread has none.
    struct Rounds {
        Rounds(int pool, int most, bool keep) noexcept { innerPool = pool, innerBound = innerMost = most, keepBest = keep, innerSteps = 0; }
        ~Rounds() { innerPool = innerBound = innerMost = 0, keepBest = false; }
    };
    static inline thread_local long long innerSteps = 0;
    static inline thread_local bool unfinished = false;
    /// `innerkeep`: `innerBound` steps for the whole call, and its best iterate as the answer when they run out.
    static inline thread_local bool keepBest = false;
    /// What the calls of one engine did; `left` counts unfinished answers by their residual, 2^(bin - 48) V.
    struct Stats {
        long long calls = 0, kept = 0, misses = 0;
        int callMax = 0;
        double leftMax = 0.;
        std::array<long long, 64> left{};
    };
    static inline thread_local Stats* stats = nullptr;
    static bool spent(int it) noexcept { return it > 0 && innerBound && innerUsed >= innerBound; }
    /// Warm start across iterates and samples: each tube's emission and plate, and the last case.
    struct Warm {
        double E[2]{-1., -1.}, plate[2]{};
        int pairCase = 0;
        bool seed = false;  ///< `innerkeep`: Newton on both plates ran out of steps, so the next call starts from each tube alone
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

    /// Ports v, currents i and the laws' Jacobian J at the pair's root, from the estimate `ahead`, else from the last root `st`.
    /// `evals` counts emission evaluations and on-tests.
    static Case eliminate(Tubes t, const double* q, const double (&Zp)[6][6], const Warm& ahead, Warm& st, double itol, double* v,
                          double* i, double (&J)[6][6], long long& evals) noexcept {
        innerUsed = 0, unfinished = false;
        if (innerPool)
            innerBound = static_cast<int>(std::clamp<long long>(innerPool - innerSteps, 1, innerMost));
        double vg[2], ig[2], dig[2];
        for (int k = 0; k < 2; ++k)
            vg[k] = grid(*t[k], q[3 * k + 1], Zp[3 * k + 1][3 * k + 1], ig[k], dig[k]);
        const bool on0 = on(*t[0], vg[0], q[2], evals), on1 = on(*t[1], vg[1], q[5], evals);
        One s[2];
        bool seed = false;
        for (int k = 0; k < 2; ++k)
            s[k] = {q[3 * k], q[3 * k + 2], 0., split(*t[k], q[3 * k]), 0., 0.};
        const auto drive = [&](int o, const One& k, int kk) {
            return One{q[3 * o] - Zp[3 * o][3 * kk] * k.E * k.s.P, q[3 * o + 2] - Zp[3 * o + 2][3 * kk + 2] * k.E * k.s.S, 0., {}, 0., 0.};
        };
        bool unsettled = false;
        const auto alone = [&](int k, double E0, double vp0, double vs0) {
            return tube(*t[k], E0, vp0, vg[k], vs0, Zp[3 * k][3 * k], Zp[3 * k + 2][3 * k + 2], itol, evals, unsettled);
        };
        Case c = Off;
        if (on0 != on1) {
            // A non-negative screen mutual only lowers the partner's screen: it stays off.
            const int k = on0 ? 0 : 1, o = 1 - k;
            s[k] = alone(k, ahead.E[k], q[3 * k], q[3 * k + 2]);
            s[o] = drive(o, s[k], k);
            s[o].s = split(*t[o], s[o].vp);
            c = OneOff;
        } else if (on0 && keepBest && innerBound) {
            c = bothOnKept(t, q, Zp, vg, ahead, st, itol, s, evals, seed);
        } else if (on0) {
            c = Miss;
            for (const Warm* w : {&ahead, static_cast<const Warm*>(&st)})
                if (c == Miss && w->pairCase == BothOn && w->plate[0] > 0. && w->plate[1] > 0. &&
                    both(t, w->plate[0], w->plate[1], q, Zp, vg, itol, s, evals, 10))
                    c = BothOn;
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
                        double shift = 0.;
                        for (int pass = 0; pass < 3; ++pass) {
                            shift = Zp[3 * k + 2][3 * o + 2] * r[o].E * r[o].s.S;
                            r[k] = alone(k, r[k].E, q[3 * k], q[3 * k + 2] - shift);
                            d = drive(o, r[k], k);
                            r[o] = alone(o, r[o].E, d.vp, d.vs);
                        }
                        // Three passes over the screen mutual that have not settled it are no answer.
                        unsettled |= r[o].vp <= 0. && std::abs(Zp[3 * k + 2][3 * o + 2] * r[o].E * r[o].s.S - shift) >= itol;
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
        if (stats) {
            ++stats->calls, stats->callMax = std::max(stats->callMax, innerUsed);
            stats->misses += c == Miss || unsettled;
            if (unfinished && c != Miss && !unsettled) {
                double left = 0., eg, es;
                long long uncounted = 0;
                for (int k = 0; k < 2; ++k)
                    left = std::max(left, std::abs(s[k].E - emission(*t[k], vg[k], s[k].vs, eg, es, uncounted)) *
                                              (Zp[3 * k][3 * k] * s[k].s.P + Zp[3 * k + 2][3 * k + 2] * s[k].s.S));
                ++stats->kept, stats->leftMax = std::max(stats->leftMax, left);
                ++stats->left[size_t(std::clamp(left > 0. ? std::ilogb(left) + 48 : 0, 0, 63))];
            }
        }
        if (c == Miss || unsettled) {
            st.pairCase = Miss;
            return Miss;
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
        st.seed = seed;
        return c;
    }

    /// The impedances `atScreens` solves: each grid's own and the plates'.
    static bool closed(int a, int b) noexcept { return a % 3 == 0 ? b % 3 == 0 : a % 3 == 1 && a == b; }

    /// One tube, or two on a transformer, at given screen voltages q[2], q[5]: grids, emissions and plates follow one after the
    /// other, one law evaluation a tube, and nothing iterates to a tolerance. S = di/dq.
    static bool atScreens(const Pentode* const (&t)[2], const double* q, const double (&Zp)[6][6], double* i, double (&S)[6][6], long long& evals) noexcept {
        struct Law {
            double E = 0., eg = 0., es = 0., is = 0., sg = 0., ss = 0.;  // plate emission and a screen current of its own, with slopes
            DerkDPlate plate{1., 0., 0., 0.};
        } law[2];
        double vp[2] = {q[0], q[3]};
        bool arc = false;
        for (int k = 0; k < 2 && t[k]; ++k) {
            const int g = 3 * k + 1;
            const bool koren = t[k]->modelKind == PentodeModelKind::Koren;
            auto& w = law[k];
            double dig;
            const double vg = koren ? grid(t[k]->koren, q[g], Zp[g][g], i[g], dig) : grid(t[k]->reefman, q[g], Zp[g][g], i[g], dig);
            const double follows = 1. / (1. + Zp[g][g] * dig);
            std::fill_n(S[g], 6, 0.);
            S[g][g] = dig * follows;
            if (koren) {
                ++evals;
                const auto c = t[k]->koren.eval(vg, q[g + 1], t[k]->koren.kvb);
                const double unit = 1. / std::atan(1.);
                w = {c.ip * unit, c.dip_dvgk * unit * follows, c.dip_dvsk * unit, c.is, c.dis_dvgk * follows, c.dis_dvsk};
                vp[k] = q[g - 1] - Zp[g - 1][0] * i[0] - Zp[g - 1][3] * i[3];
                arc = true;
            } else {
                w.E = emission(t[k]->reefman, vg, q[g + 1], w.eg, w.es, evals);
                w.eg *= follows;
                const auto& m = *t[k]->reefman.quadric;
                w.plate = {1. / m.beta, w.E * m.lambda, w.E * m.plate, w.E};
            }
        }
        const double mutual = Zp[0][3];
        // Koren's arctangent goes through the hyperbola that touches it, which a few rounds make exact.
        for (int round = 0; round < (arc ? 5 : 1); ++round) {
            for (int k = 0; k < 2 && t[k]; ++k)
                if (t[k]->modelKind == PentodeModelKind::Koren && law[k].E > 0.)
                    law[k].plate = DerkDPlate::through(law[k].E, t[k]->koren.kvb, std::max(vp[k], .05));
            if (const int on = law[0].E > 0. ? 0 : 1; mutual == 0. || !(law[0].E > 0. && law[1].E > 0.)) {
                vp[on] = law[on].plate.isolatedVoltage(q[3 * on], Zp[3 * on][3 * on]);
                vp[1 - on] = law[1 - on].plate.isolatedVoltage(q[3 - 3 * on] - mutual * law[on].plate.current(vp[on]), Zp[3 - 3 * on][3 - 3 * on]);
            } else if (!solvePentodePlatePair(law[0].plate, law[1].plate, q[0], q[3], Zp[0][0], Zp[3][3], mutual, vp[0], vp[1]))
                return false;
        }
        Split s[2];
        for (int k = 0; k < 2 && t[k]; ++k)
            if (t[k]->modelKind != PentodeModelKind::Koren)
                s[k] = split(t[k]->reefman, vp[k]);
            else if (const double x = vp[k] / t[k]->koren.kvb; x > 0.)
                s[k] = {std::atan(x), 0., 1. / (t[k]->koren.kvb * (1. + x * x)), 0.};
        // The plates' slopes dvp/dq = M^-1 (dq_p - Zpp dIp at fixed plates), M = I + Zpp diag(dIp/dvp).
        const double g0 = law[0].E * s[0].dP, g1 = law[1].E * s[1].dP, m00 = 1. + Zp[0][0] * g0, m01 = mutual * g1, m10 = mutual * g0, m11 = 1. + Zp[3][3] * g1;
        const double det = m00 * m11 - m01 * m10;
        if (!(std::abs(det) > 0.))
            return false;
        for (int c = 0; c < 6; ++c) {
            const int j = c / 3;
            const double held = c % 3 == 1 ? law[j].eg : c % 3 == 2 ? law[j].es : 0.;  // dE/dq
            const double r0 = (c == 0) - Zp[0][3 * j] * held * s[j].P, r1 = (c == 3) - Zp[3][3 * j] * held * s[j].P;
            const double dv[2] = {(m11 * r0 - m01 * r1) / det, (m00 * r1 - m10 * r0) / det};
            for (int k = 0; k < 2; ++k) {
                S[3 * k][c] = law[k].E * s[k].dP * dv[k] + (k == j ? held * s[k].P : 0.);
                S[3 * k + 2][c] = law[k].E * s[k].dS * dv[k] + (k == j ? held * s[k].S + (c % 3 == 1 ? law[k].sg : c % 3 == 2 ? law[k].ss : 0.) : 0.);
            }
        }
        for (int k = 0; k < 2; ++k)
            i[3 * k] = law[k].E * s[k].P, i[3 * k + 2] = law[k].E * s[k].S + law[k].is;
        return true;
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

public:
    template<class Tube>
    static double grid(const Tube& t, double qg, double zgg, double& ig, double& dig) noexcept {
        // vg + zgg ig(vg) = qg. Below the law's cutoff ig is constant; above it vg = c - Vt w with
        // w e^w = (a / Vt) e^(c / Vt), Fritsch's iteration for w.
        const double is = t.grid_is * t.count, a = zgg * is, vt = t.grid_vt, c = qg + a;
        ig = -is, dig = 0.;
        if (c < -37. * vt)
            return c;
        const double z = c / vt + std::log(a / vt);
        const double l = z > 1. ? std::log(z) : std::exp(z);
        double w = z > 1. ? z - l + l / z : l / (1. + l);
        for (int it = 0; it < 8 && w > 0.; ++it) {
            const double r = z - w - std::log(w), w1 = w + 1., u = w1 * (w1 + 2. * r / 3.);
            w *= 1. + r / w1 * (u - .5 * r) / (u - r);
            if (std::abs(r) < 1e-4)  // the iteration is of fourth order
                break;
        }
        ig = vt * w / zgg - is, dig = (ig + is) / vt;
        return c - vt * w;
    }
private:

    static One tube(const ReefmanPentode& t, double E0, double vp0, double vg, double vs0, double zpp, double zss,
                    double itol, long long& evals, bool& unsettled) noexcept {
        const auto& q = *t.quadric;
        const auto plate = [&](double E) { return DerkDPlate{1. / q.beta, E * q.lambda, E * q.plate, E}.isolatedVoltage(vp0, zpp); };
        double lo = 0., hi = std::numeric_limits<double>::infinity(), eg = 0., es = 0.;
        const auto bracket = [&] { double g, s; hi = emission(t, vg, vs0, g, s, evals); };
        if (E0 < 0.)
            bracket();
        if (hi <= 0.)
            return {vp0, vs0, 0., split(t, vp0), 0., 0.};
        double E = E0 < 0. ? .5 * hi : std::clamp(E0, lo, hi);
        int it = 0;
        for (; it < 80; ++it) {
            if (spent(it)) {
                unfinished = true;
                break;
            }
            ++innerUsed, ++innerSteps;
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
        unsettled |= it == 80;
        const double vp = plate(E);
        const Split s = split(t, vp);
        return {vp, vs0 - E * zss * s.S, E, s, eg, es};
    }

    /// The best iterate of a kept solve and its residual in volts.
    struct Kept {
        One s[2];
        double left = std::numeric_limits<double>::infinity();
    };

    /// Both drives above cutoff, on one budget: from the estimate, from the last root once the estimate walks a plate below zero, or, when
    /// neither had both tubes on, the stronger tube alone and then the other at its drive.
    static Case bothOnKept(Tubes t, const double* q, const double (&Zp)[6][6], const double* vg, const Warm& ahead, const Warm& st,
                           double itol, One (&s)[2], long long& evals, bool& seed) noexcept {
        const auto left = [] { return innerUsed < innerBound; };
        Kept best;
        for (const Warm* w : {&ahead, &st})
            if (left() && !st.seed && w->pairCase == BothOn && w->plate[0] > 0. && w->plate[1] > 0. &&
                both(t, w->plate[0], w->plate[1], q, Zp, vg, itol, s, evals, innerBound, &best, w == &ahead))
                return BothOn;
        bool unsettled = false;
        const auto power = [&](int j) { return ahead.E[j] * split(*t[j], ahead.plate[j]).P; };
        const int k = power(0) >= power(1) ? 0 : 1, o = 1 - k;
        const auto alone = [&](int j, double E0, double vp0, double vs0) {
            return tube(*t[j], E0, vp0, vg[j], vs0, Zp[3 * j][3 * j], Zp[3 * j + 2][3 * j + 2], itol, evals, unsettled);
        };
        // A plate below its cathode draws nothing and ties its tube to the other by the screen mutual alone.
        const auto pull = [&](double E, double vp) { return vp <= 0. ? Zp[3 * k + 2][3 * o + 2] * std::max(E, 0.) * split(*t[o], vp).S : 0.; };
        double E[2] = {ahead.E[0], ahead.E[1]}, shift = pull(E[o], ahead.plate[o]);
        while (left()) {
            unfinished = false;
            s[k] = alone(k, E[k], q[3 * k], q[3 * k + 2] - shift);
            s[o] = One{q[3 * o] - Zp[3 * o][3 * k] * s[k].E * s[k].s.P, q[3 * o + 2] - Zp[3 * o + 2][3 * k + 2] * s[k].E * s[k].s.S, 0., {}, 0., 0.};
            const bool off = !on(*t[o], vg[o], s[o].vs, evals), more = left();
            if (!off && more)
                s[o] = alone(o, E[o], s[o].vp, s[o].vs);
            else {
                s[o].E = off ? 0. : std::max(E[o], 0.), s[o].s = split(*t[o], s[o].vp);
                unfinished |= !off;
            }
            const double moved = pull(s[o].E, s[o].vp) - shift;
            if (std::abs(moved) < itol && (off || s[o].vp <= 0.))
                return off ? OneOff : PlateOff;
            if (!off && s[o].vp > 0.) {
                if (more && both(t, std::max(s[0].vp, 1e-3), std::max(s[1].vp, 1e-3), q, Zp, vg, itol, s, evals, innerBound, &best))
                    return BothOn;
                break;
            }
            shift += moved, E[0] = s[0].E, E[1] = s[1].E;
        }
        unfinished = true;
        if (std::isfinite(best.left))
            s[0] = best.s[0], s[1] = best.s[1], seed = !st.seed && best.left > .1;
        return BothOn;
    }

    /// Both tubes on: Newton on the two plates (given the plates, the plate rows give E = Ip / P and the screens follow).
    static bool both(Tubes t, double x0, double x1, const double* q, const double (&Zp)[6][6], const double* vg,
                     double itol, One (&o)[2], long long& evals, int maxSteps = 40, Kept* best = nullptr, bool first = false) noexcept {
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
        for (int it = 0; it < maxSteps && at(); ++it) {
            if (best ? innerUsed >= innerBound : spent(it)) {
                ok = unfinished = !best;
                break;
            }
            ++innerUsed, ++innerSteps;
            for (int k = 0; k < 2; ++k)
                f[k] = emission(*t[k], vg[k], o[k].vs, o[k].eg, o[k].es, evals);
            if (best) {
                double left = 0.;
                for (int k = 0; k < 2; ++k)
                    left = std::max(left, std::abs(o[k].E - f[k]) * (Zp[3 * k][3 * k] * o[k].s.P + Zp[3 * k + 2][3 * k + 2] * o[k].s.S));
                if (left < best->left)
                    best->left = left, best->s[0] = o[0], best->s[1] = o[1], best->s[0].vp = x[0], best->s[1].vp = x[1];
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
            if (first && s < 1.)
                break;
            x[0] = std::max(x[0] - s * d0, 1e-9), x[1] = std::max(x[1] - s * d1, 1e-9);
            if (s == 1. && std::max(std::abs(d0), std::abs(d1)) < itol) {
                ok = true;
                unfinished = false;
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
