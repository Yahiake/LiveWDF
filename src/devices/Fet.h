#pragma once

// One square-law field-effect transistor, generic over its law. A law (the
// JFET's Is0/Vp, the MOSFET's K/Vth) says only what differs between them:
// threshold, ohmic scale, the saturation current and its cubic, the region
// boundary tolerance and the reference solver's current scales. Everything
// else here is shared, after Bernardini, Vergani and Sarti, "Wave Digital
// Modeling of Nonlinear 3-terminal Devices for Virtual Analog Applications",
// CSSP 39, 2020, DOI 10.1007/s00034-019-01331-7.
//
// Forward law with vov = vGS - Vt, current from drain to source:
//   cut-off     vov <= 0:              Id = 0
//   ohmic       vov > 0, vDS < vov:    Id = k (vov vDS - vDS^2/2)(1 + lambda vDS)
//   saturation  vov > 0, vDS >= vov:   law-specific, k/2 vov^2 (1 + lambda vDS)
// For vDS < 0 source and drain swap roles (vGS' = vGS - vDS, vDS' = -vDS,
// Id = -Id'), continuous in current and both derivatives at vDS = 0; that is
// an extension, not paper content. P-channel is the mirror
// Id_p(vGS, vDS) = -Id_n(-vGS, -vDS), derivatives unchanged.
//
// The engine sees a two-port group, port 0 drain-source carrying Id and port
// 1 gate-source carrying none, so vDS = voDS - zd Id and vGS = voGS - zg Id.
// With A = voDS, B = voGS - Vt, L0 = 1 + lambda A, L1 = -lambda zd each region
// becomes a cubic in Id:
//   ohmic       u0 = B A - A^2/2, u1 = -B zd - A zg + A zd, u2 = zg zd - zd^2/2,
//               c3 = k u2 L1, c2 = k (u2 L0 + u1 L1), c1 = k (u1 L0 + u0 L1) - 1,
//               c0 = k u0 L0
//   saturation  q2 Id^2 + q1 Id + q0 from the law, c3 = q2 L1,
//               c2 = q2 L0 + q1 L1, c1 = q1 L0 + q0 L1 - 1, c0 = q0 L0
// Reverse conduction solves the same cubics in the swapped orientation:
// A_r = -voDS, voGS_r = voGS - voDS, zg_r = zd - zg, Id = -Id_r. Roots that
// break their own region or half-plane are rejected; of the rest the one
// nearest the previous sample's current wins (smallest |Id| on a cold start).
// A bracketed scalar reference, which never uses the cubics, is the fallback
// and the tests' independent root set.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>

#include "devices/PolynomialRoots.h"

namespace wdf {

template <class L>
concept FetLaw = requires(const L l, double x) {
    { l.valid() } -> std::same_as<bool>;
    { l.threshold() } -> std::same_as<double>;
    { l.ohmicScale() } -> std::same_as<double>;
    { l.boundaryTol(x, x) } -> std::same_as<double>;
    { l.saturation(x, x, x) } -> std::same_as<std::array<double, 3>>;
    { l.saturationCubic(x, x) } -> std::same_as<std::array<double, 3>>;
    { l.currentScale() } -> std::same_as<double>;
    { l.nearCurrent(x, x) } -> std::same_as<double>;
    l.lambda;
    l.pChannel;
};

template <FetLaw Law>
struct FetModel {
    enum class Region { Invalid, Cutoff, Ohmic, Saturation };

    struct Evaluation {
        double id = 0.0;      // A, drain -> source
        double did_ds = 0.0;
        double did_gs = 0.0;
        Region region = Region::Invalid;
        bool valid = false;
    };

    struct GroupSolution {
        bool ok = false;
        double id = 0.0;
        Region region = Region::Invalid;
        double residual = 0.0;
        bool usedReference = false;
    };

    struct RootSet {
        std::array<GroupSolution, 12> roots{};
        int count = 0;
    };

    Law p;

    constexpr FetModel() = default;
    constexpr explicit FetModel(const Law& law) : p(law) {}

    bool valid() const noexcept { return p.valid(); }

    /// The forward law, `vds >= 0`.
    Evaluation evaluateForward(double vgs, double vds) const noexcept {
        Evaluation e;
        if (!valid() || !std::isfinite(vgs) || !std::isfinite(vds) || vds < 0.0)
            return e;
        const double vov = vgs - p.threshold();
        if (!std::isfinite(vov))
            return e;
        if (!(vov > 0.0)) {
            e.region = Region::Cutoff;
            e.valid = true;
            return e;
        }
        const double L = 1.0 + p.lambda * vds;
        if (!std::isfinite(L))
            return e;
        if (vds < vov - p.boundaryTol(vov, vds)) {
            const double k = p.ohmicScale();
            const double u = vov * vds - 0.5 * vds * vds;
            e.id = k * u * L;
            e.did_ds = k * ((vov - vds) * L + p.lambda * u);
            e.did_gs = k * vds * L;
            e.region = Region::Ohmic;
        } else {
            const auto [id, didDs, didGs] = p.saturation(vgs, vov, L);
            e.id = id;
            e.did_ds = didDs;
            e.did_gs = didGs;
            e.region = Region::Saturation;
        }
        return finished(e);
    }

    /// The forward law plus the reversed extension and the P-channel mirror.
    Evaluation evaluate(double vgs, double vds) const noexcept {
        if (!p.pChannel)
            return evaluateN(vgs, vds);
        Evaluation e = evaluateN(-vgs, -vds);
        if (!e.valid)
            return {};
        e.id = -e.id;
        return finished(e);
    }

    /// Closed-form group solve in the forward orientation, rejecting roots
    /// whose own port equation lands at `vDS < 0`.
    GroupSolution solveForwardGroup(double voDs, double voGs, double zdd, double zgd,
                                       double seedId) const noexcept {
        GroupSolution out;
        if (!valid() || !std::isfinite(voDs) || !std::isfinite(voGs) ||
            !std::isfinite(zdd) || !std::isfinite(zgd))
            return out;

        const double seed = std::isfinite(seedId) ? seedId : 0.0;
        const double A = voDs;
        const double B = voGs - p.threshold();
        const double L0 = 1.0 + p.lambda * A;
        const double L1 = -p.lambda * zdd;
        if (!std::isfinite(B) || !std::isfinite(L0) || !std::isfinite(L1))
            return out;

        double bestResidual = std::numeric_limits<double>::infinity();
        double bestId = 0.0;
        Region bestRegion = Region::Invalid;

        const auto better = [&](double id, double residual) {
            if (!std::isfinite(bestResidual))
                return true;
            const double d = std::abs(id - seed);
            const double bd = std::abs(bestId - seed);
            const double tol = 1.0e-14 * (1.0 + std::max(d, bd));
            if (d < bd - tol)
                return true;
            if (d > bd + tol)
                return false;
            // Equal distance to the seed: the smaller root, then the better
            // residual, so a cold start is deterministic.
            const double a = std::abs(id);
            const double b = std::abs(bestId);
            const double magTol = 1.0e-14 * (1.0 + std::max(a, b));
            if (a < b - magTol)
                return true;
            if (a > b + magTol)
                return false;
            return residual < bestResidual;
        };

        const auto consider = [&](double id, Region expected) {
            if (!std::isfinite(id))
                return;
            double vds = A - zdd * id;
            const double vgs = voGs - zgd * id;
            if (!std::isfinite(vds) || !std::isfinite(vgs))
                return;
            const double vdsTol = 1.0e-12 * (1.0 + std::abs(A) + std::abs(zdd * id));
            if (vds < -vdsTol)
                return;
            if (vds < 0.0)
                vds = 0.0;
            const Evaluation e = evaluateForward(vgs, vds);
            // Both laws agree on the ohmic/saturation boundary, and rounding can put
            // a root there on the other cubic's side (zgd == zdd keeps every root on it).
            const bool onBoundary = expected != Region::Cutoff &&
                                    e.region != Region::Cutoff &&
                                    std::abs(vds - (vgs - p.threshold())) <= vdsTol;
            if (!e.valid || (e.region != expected && !onBoundary))
                return;
            const double residual = std::abs(e.id - id);
            if (residual > 1.0e-7 * (1.0 + std::abs(id)))
                return;
            if (better(id, residual)) {
                bestResidual = residual;
                bestId = id;
                bestRegion = e.region;
            }
        };

        // Zero is the closest root to a cold start, so cut-off skips both cubics.
        consider(0.0, Region::Cutoff);
        if (bestRegion == Region::Cutoff && seed == 0.0) {
            out.ok = true;
            out.region = Region::Cutoff;
            return out;
        }

        // Both cubics, even with a warm start: with gate feedback each region
        // can hold a root, and continuity, not order, must pick.
        double roots[3];
        const auto solveCubic = [&](double q2, double q1, double q0, double scale,
                                    Region region) {
            const int n = poly::realCubicRoots(scale * q2 * L1, scale * (q2 * L0 + q1 * L1),
                                               scale * (q1 * L0 + q0 * L1) - 1.0,
                                               scale * q0 * L0, roots);
            for (int i = 0; i < n; ++i)
                consider(roots[i], region);
        };
        const auto [s2, s1, s0] = p.saturationCubic(zgd, B);
        solveCubic(s2, s1, s0, 1.0, Region::Saturation);
        solveCubic(zgd * zdd - 0.5 * zdd * zdd, -B * zdd - A * zgd + A * zdd,
                   B * A - 0.5 * A * A, p.ohmicScale(), Region::Ohmic);

        if (std::isfinite(bestResidual)) {
            out.ok = true;
            out.id = bestId;
            out.region = bestRegion;
            out.residual = bestResidual;
        }
        return out;
    }

    /// Closed-form two-port group solve; `zdd = Z[ds,ds]`, `zgd = Z[gs,ds]`.
    GroupSolution solveGroup(double voDs, double voGs, double zdd, double zgd,
                                double seedId = 0.0) const noexcept {
        if (!valid() || !std::isfinite(voDs) || !std::isfinite(voGs) ||
            !std::isfinite(zdd) || !std::isfinite(zgd))
            return {};
        const double seed = std::isfinite(seedId) ? seedId : 0.0;
        if (!p.pChannel)
            return solveGroupN(voDs, voGs, zdd, zgd, seed);
        GroupSolution out = solveGroupN(-voDs, -voGs, zdd, zgd, -seed);
        if (out.ok)
            out.id = -out.id;
        return out;
    }

    /// Independent bracketed root set for `i = f(vo - Z*i)`: scan, bisect every
    /// sign change, keep points with a small constitutive residual.
    RootSet solveReferenceRoots(double voDs, double voGs, double zdd, double zgd,
                                   double xLo, double xHi, int scan = 256) const noexcept {
        RootSet out;
        if (!valid() || !std::isfinite(voDs) || !std::isfinite(voGs) ||
            !std::isfinite(zdd) || !std::isfinite(zgd) || !std::isfinite(xLo) ||
            !std::isfinite(xHi) || !(xHi > xLo) || scan < 4)
            return out;

        const auto addRoot = [&](double id) {
            if (!std::isfinite(id))
                return;
            const Evaluation e = evaluate(voGs - zgd * id, voDs - zdd * id);
            if (!e.valid)
                return;
            const double residual = std::abs(e.id - id);
            if (residual > 1.0e-9 * (1.0 + std::abs(id)))
                return;
            for (int i = 0; i < out.count; ++i) {
                GroupSolution& r = out.roots[static_cast<size_t>(i)];
                if (std::abs(r.id - id) <= 1.0e-8 * (1.0 + std::abs(id))) {
                    if (residual < r.residual)
                        r = {true, id, e.region, residual, false};
                    return;
                }
            }
            if (out.count < static_cast<int>(out.roots.size()))
                out.roots[static_cast<size_t>(out.count++)] = {true, id, e.region, residual, false};
        };

        const auto g = [&](double id) {
            const Evaluation e = evaluate(voGs - zgd * id, voDs - zdd * id);
            return e.valid ? (e.id - id) : std::numeric_limits<double>::quiet_NaN();
        };

        addRoot(0.0);

        const auto scanRange = [&](double lo, double hi, int count) {
            if (!(hi > lo) || count < 4)
                return;
            double prevX = lo;
            double prevG = g(prevX);
            for (int i = 1; i <= count; ++i) {
                const double x = lo + (hi - lo) * static_cast<double>(i) / static_cast<double>(count);
                const double gx = g(x);
                if (std::isfinite(gx) && std::abs(gx) <= 1.0e-12 * (1.0 + std::abs(x)))
                    addRoot(x);
                if (std::isfinite(prevG) && std::isfinite(gx) && prevG != 0.0 && gx != 0.0 &&
                    ((prevG < 0.0) != (gx < 0.0))) {
                    double a = prevX;
                    double b = x;
                    double ga = prevG;
                    for (int it = 0; it < 100; ++it) {
                        const double mid = 0.5 * (a + b);
                        const double gm = g(mid);
                        if (!std::isfinite(gm))
                            break;
                        addRoot(mid);
                        if (std::abs(gm) <= 1.0e-14 * (1.0 + std::abs(mid)))
                            break;
                        if ((ga < 0.0) != (gm < 0.0)) {
                            b = mid;
                        } else {
                            a = mid;
                            ga = gm;
                        }
                    }
                }
                prevX = x;
                prevG = gx;
            }
        };

        // A near scan keeps small roots visible under a wide gate bound, and a
        // dense tiny scan separates close root pairs (0.79 mA and 2.38 mA) that
        // a coarse step jumps over.
        double xNear = std::max(p.nearCurrent(voDs, voGs), 1.0e-12);
        if (std::abs(zdd) > 1.0e-9)
            xNear = std::max(xNear, 10.0 * std::abs(voDs) / std::abs(zdd));
        xNear = std::min(xNear, 1.0e6);
        const double nearLo = std::max(xLo, -xNear);
        const double nearHi = std::min(xHi, xNear);
        if (nearHi > nearLo)
            scanRange(nearLo, nearHi, std::max(64, scan / 2));
        const double xTiny = std::min(xNear, std::max(20.0 * p.currentScale(), 1.0e-6));
        const double tinyLo = std::max(xLo, -xTiny);
        const double tinyHi = std::min(xHi, xTiny);
        if (tinyHi > tinyLo)
            scanRange(tinyLo, tinyHi, std::max(512, scan * 2));
        scanRange(xLo, xHi, scan);
        return out;
    }

    RootSet solveReferenceRoots(double voDs, double voGs, double zdd, double zgd) const noexcept {
        const double x = referenceBound(voDs, voGs, zdd, zgd);
        return solveReferenceRoots(voDs, voGs, zdd, zgd, -x, x);
    }

    /// One root of the reference set, by the closed form's continuity policy.
    GroupSolution solveReference(double voDs, double voGs, double zdd, double zgd,
                                    double xLo, double xHi, int scan = 256,
                                    double seedId = 0.0) const noexcept {
        const RootSet roots = solveReferenceRoots(voDs, voGs, zdd, zgd, xLo, xHi, scan);
        if (roots.count == 0)
            return {};
        const double seed = std::isfinite(seedId) ? seedId : 0.0;
        GroupSolution best = roots.roots[0];
        for (int i = 1; i < roots.count; ++i) {
            const GroupSolution& candidate = roots.roots[static_cast<size_t>(i)];
            const double d = std::abs(candidate.id - seed);
            const double bd = std::abs(best.id - seed);
            const double tol = 1.0e-14 * (1.0 + std::max(d, bd));
            if (d < bd - tol) {
                best = candidate;
            } else if (d <= bd + tol) {
                const double a = std::abs(candidate.id);
                const double b = std::abs(best.id);
                const double magTol = 1.0e-14 * (1.0 + std::max(a, b));
                if (a < b - magTol || (a <= b + magTol && candidate.residual < best.residual))
                    best = candidate;
            }
        }
        return best;
    }

    GroupSolution solveReferenceSeeded(double voDs, double voGs, double zdd, double zgd,
                                          double seedId) const noexcept {
        const double x = referenceBound(voDs, voGs, zdd, zgd);
        return solveReference(voDs, voGs, zdd, zgd, -x, x, 256, seedId);
    }

    GroupSolution solveReference(double voDs, double voGs, double zdd, double zgd) const noexcept {
        return solveReferenceSeeded(voDs, voGs, zdd, zgd, 0.0);
    }

private:
    static Evaluation finished(Evaluation e) noexcept {
        e.valid = std::isfinite(e.id) && std::isfinite(e.did_ds) && std::isfinite(e.did_gs);
        if (!e.valid)
            e.region = Region::Invalid;
        return e;
    }

    Evaluation evaluateN(double vgs, double vds) const noexcept {
        if (!valid() || !std::isfinite(vgs) || !std::isfinite(vds))
            return {};
        if (vds >= 0.0)
            return evaluateForward(vgs, vds);
        const Evaluation r = evaluateForward(vgs - vds, -vds);
        if (!r.valid)
            return {};
        Evaluation e;
        e.id = -r.id;
        e.did_gs = -r.did_gs;
        e.did_ds = r.did_gs + r.did_ds;
        e.region = r.region;
        return finished(e);
    }

    GroupSolution solveGroupN(double voDs, double voGs, double zdd, double zgd,
                                 double seed) const noexcept {
        const auto reverse = [&] {
            GroupSolution r = solveForwardGroup(-voDs, voGs - voDs, zdd, zdd - zgd, -seed);
            if (r.ok)
                r.id = -r.id;
            return r;
        };
        // A passive port (zdd >= 0) holds a root in one orientation only: the
        // other's current would push vDS further into the wrong half-plane.
        if (zdd >= 0.0)
            return voDs >= 0.0 ? solveForwardGroup(voDs, voGs, zdd, zgd, seed) : reverse();

        GroupSolution best = solveForwardGroup(voDs, voGs, zdd, zgd, seed);
        const GroupSolution r = reverse();
        if (r.ok && std::isfinite(r.id)) {
            const double d = std::abs(r.id - seed);
            const double bd = std::abs(best.id - seed);
            // A tie at vDS = 0 is one physical point; the forward one stays.
            if (!best.ok || !std::isfinite(best.id) ||
                d < bd - 1.0e-14 * (1.0 + std::max(d, bd)))
                best = r;
        }
        return best.ok && std::isfinite(best.id) ? best : GroupSolution{};
    }

    double referenceBound(double voDs, double voGs, double zdd, double zgd) const noexcept {
        double xMax = 1000.0 * p.currentScale();
        if (std::abs(zdd) > 1.0e-9)
            xMax = std::max(xMax, 10.0 * std::abs(voDs) / std::abs(zdd));
        // A negligible gate transimpedance leaves the current unbounded by the
        // gate; dividing by it would scan a 1e6-wide range and miss the root near 0.
        if (std::abs(zgd) > 1.0e-6)
            xMax = std::max(xMax, 10.0 * std::abs(voGs) / std::abs(zgd));
        xMax = std::min(xMax, 1.0e6);
        return xMax > 0.0 && std::isfinite(xMax) ? xMax : 1.0;
    }
};

}  // namespace wdf
