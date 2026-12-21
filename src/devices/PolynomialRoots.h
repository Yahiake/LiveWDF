#pragma once

// Stable real-root helpers shared by the closed-form transistor models.
//
// The JFET and MOSFET group solves both reduce, in a given operating region, to
// a scalar cubic in the device current. The coefficients are collected from the
// device law and the LiveWDF port equations; this header only finds their real
// roots. It deliberately says nothing about which root is physically valid --
// that check belongs to the device, because the region inequalities are part of
// the model, not part of the algebra.
//
// The cubic path is the same numerically careful Cardano form the JFET has used
// since the first implementation: scale first, fall back to the quadratic path
// when the leading coefficient is negligible, and handle the near-zero
// discriminant explicitly so repeated roots are reported once rather than as a
// cluster of nearly equal values.

#include <algorithm>
#include <cmath>
#include <limits>

namespace wdf::poly {

inline int realQuadraticRoots(double a, double b, double c, double out[3]) noexcept {
    const double scale = std::max({std::abs(a), std::abs(b), std::abs(c)});
    if (!(scale > 0.0) || !std::isfinite(scale))
        return 0;
    a /= scale;
    b /= scale;
    c /= scale;

    constexpr double kDegenerate = 1.0e-14;
    if (std::abs(a) <= kDegenerate) {
        if (std::abs(b) <= kDegenerate)
            return 0;
        out[0] = -c / b;
        return std::isfinite(out[0]) ? 1 : 0;
    }

    double disc = b * b - 4.0 * a * c;
    const double discScale = b * b + std::abs(4.0 * a * c);
    if (disc < 0.0) {
        if (disc > -kDegenerate * (discScale + 1.0e-300))
            disc = 0.0;
        else
            return 0;
    }
    const double sq = std::sqrt(std::max(0.0, disc));
    if (sq == 0.0) {
        out[0] = -b / (2.0 * a);
        return std::isfinite(out[0]) ? 1 : 0;
    }

    // Stable form: avoid subtracting nearly equal roots.
    const double q = -0.5 * (b + (b >= 0.0 ? sq : -sq));
    int n = 0;
    if (q != 0.0) {
        const double r0 = q / a;
        if (std::isfinite(r0))
            out[n++] = r0;
    }
    const double r1 = c / q;
    if (std::isfinite(r1)) {
        bool duplicate = false;
        for (int i = 0; i < n; ++i)
            if (std::abs(out[i] - r1) <= 1.0e-13 * (1.0 + std::abs(r1)))
                duplicate = true;
        if (!duplicate)
            out[n++] = r1;
    }
    return n;
}

inline int realCubicRoots(double a3, double a2, double a1, double a0, double out[3]) noexcept {
    const double scale = std::max({std::abs(a3), std::abs(a2), std::abs(a1), std::abs(a0)});
    if (!(scale > 0.0) || !std::isfinite(scale))
        return 0;
    a3 /= scale;
    a2 /= scale;
    a1 /= scale;
    a0 /= scale;

    constexpr double kDegenerate = 1.0e-13;
    if (std::abs(a3) <= kDegenerate)
        return realQuadraticRoots(a2, a1, a0, out);

    // Depressed cubic x^3 + A x^2 + B x + C = 0 -> y^3 + p y + q = 0.
    const double A = a2 / a3;
    const double B = a1 / a3;
    const double C = a0 / a3;
    if (!std::isfinite(A) || !std::isfinite(B) || !std::isfinite(C))
        return 0;

    const double p = B - A * A / 3.0;
    const double q = 2.0 * A * A * A / 27.0 - A * B / 3.0 + C;
    const double shift = A / 3.0;
    const double q2 = q * q / 4.0;
    const double p3 = p * p * p / 27.0;
    const double disc = q2 + p3;
    if (!std::isfinite(disc))
        return 0;

    const double discTol = 1.0e-14 * (std::abs(q2) + std::abs(p3) + 1.0e-300);
    if (disc > discTol) {
        const double sq = std::sqrt(disc);
        const double u = std::cbrt(-q / 2.0 + sq);
        const double v = std::cbrt(-q / 2.0 - sq);
        out[0] = u + v - shift;
        return std::isfinite(out[0]) ? 1 : 0;
    }

    if (disc < -discTol) {
        if (!(p < 0.0))
            return 0;
        const double m = 2.0 * std::sqrt(-p / 3.0);
        if (!(m > 0.0))
            return 0;
        double arg = 3.0 * q / (p * m);
        arg = std::clamp(arg, -1.0, 1.0);
        const double theta = std::acos(arg) / 3.0;
        constexpr double kTwoPiOver3 = 2.0943951023931954923;
        for (int k = 0; k < 3; ++k) {
            out[k] = m * std::cos(theta - static_cast<double>(k) * kTwoPiOver3) - shift;
            if (!std::isfinite(out[k]))
                return 0;
        }
        return 3;
    }

    // Discriminant is zero (within rounding): a double root and a simple one.
    const double u = std::cbrt(-q / 2.0);
    out[0] = 2.0 * u - shift;
    out[1] = -u - shift;
    if (!std::isfinite(out[0]) || !std::isfinite(out[1]))
        return 0;
    if (std::abs(out[0] - out[1]) <= 1.0e-13 * (1.0 + std::abs(out[1])))
        return 1;
    return 2;
}

/// Real roots of the monic quartic x^4 + a x^3 + b x^2 + c x + d: Orellana and De Michele's OQS (ACM TOMS 46(2), 2020,
/// Algorithm 1010). The dominant root of the resolvent cubic gives the LDL^T split into two real quadratics; their
/// coefficients are picked among the paper's estimates against cancellation and refined by Newton. Ferrari's closed
/// form loses roots in double at these magnitudes (the paper's tables). Complex pairs are dropped; a split with
/// d2 > 0 has none real.
inline int realQuarticRoots(double a, double b, double c, double d, double out[4]) noexcept {
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const auto rel = [](double x, double ref) { return ref == 0. ? std::abs(x) : std::abs((x - ref) / ref); };
    if (d == 0.) {
        out[0] = 0.;
        return 1 + realCubicRoots(1., a, b, c, out + 1);
    }
    // Dominant root of the resolvent phi^3 + g phi + h, computed from the shifted quartic that minimises b'.
    const double disc = 9. * a * a - 24. * b;
    const double den = 3. * a + std::copysign(std::sqrt(std::max(disc, 0.)), a);
    const double s = disc >= 0. ? (den != 0. ? -2. * b / den : 0.) : -.25 * a;
    const double as = a + 4. * s, bs = b + 3. * s * (a + 2. * s), cs = c + s * (2. * b + s * (3. * a + 4. * s)),
                 ds = d + s * (c + s * (b + s * (a + s)));
    const double g = as * cs - 4. * ds - bs * bs / 3., h = (as * cs + 8. * ds - 2. * bs * bs / 9.) * bs / 3. - cs * cs - as * as * ds;
    const double Q = -g / 3., R = h / 2.;
    double phi;
    if (R * R < Q * Q * Q) {
        const double theta = std::acos(std::clamp(R / std::sqrt(Q * Q * Q), -1., 1.));
        constexpr double pi = 3.14159265358979323846;
        phi = -2. * std::sqrt(Q) * std::cos(theta < pi / 2. ? theta / 3. : (theta + 2. * pi) / 3.);
    } else {
        const double A = -std::copysign(std::cbrt(std::abs(R) + std::sqrt(R * R - Q * Q * Q)), R);
        phi = A + (A != 0. ? Q / A : 0.);
    }
    int cubicSteps = 0;
    for (double f = (phi * phi + g) * phi + h, fo; std::abs(f) >= eps * std::max({std::abs(phi * phi * phi), std::abs(g * phi), std::abs(h)});) {
        if (++cubicSteps > 8)
            break;
        const double df = 3. * phi * phi + g;
        if (df == 0.)
            break;
        const double po = phi;
        fo = f, phi -= f / df, f = (phi * phi + g) * phi + h;
        if (f == 0.)
            break;
        if (std::abs(f) >= std::abs(fo)) {
            phi = std::abs(f) > std::abs(fo) ? po : phi;
            break;
        }
    }
    if (!std::isfinite(phi))
        return 0;
    // LDL^T: l2 and d2 from the estimate that best satisfies all three of their equations.
    const double l1 = .5 * a, l3 = b / 6. + .5 * phi, del2 = c - a * l3;
    const auto errL = [&](double l2, double d2) {
        return rel(d2 + l1 * l1 + 2. * l3, b) + rel(2. * d2 * l2 + 2. * l1 * l3, c) + rel(d2 * l2 * l2 + l3 * l3, d);
    };
    double d2 = 2. * b / 3. - phi - l1 * l1, l2 = 0., best = std::numeric_limits<double>::infinity();
    {
        const double d21 = d2, l22 = del2 != 0. ? 2. * (d - l3 * l3) / del2 : 0.;
        const double cand[3][2] = {{d21 != 0. ? del2 / (2. * d21) : 0., d21}, {l22, l22 != 0. ? del2 / (2. * l22) : 0.}, {l22, d21}};
        for (int k = 0; k < 3; ++k)
            if ((k != 0 || d21 != 0.) && (k == 0 || del2 != 0.) && (k != 1 || l22 != 0.) && errL(cand[k][0], cand[k][1]) < best)
                best = errL(cand[k][0], cand[k][1]), l2 = cand[k][0], d2 = cand[k][1];
    }
    const auto errQ = [&](const double (&z)[4]) {
        return rel(z[0] + z[2], a) + rel(z[1] + z[0] * z[2] + z[3], b) + rel(z[1] * z[2] + z[0] * z[3], c) + rel(z[1] * z[3], d);
    };
    // z = alpha1, beta1, alpha2, beta2 of (x^2 + alpha1 x + beta1)(x^2 + alpha2 x + beta2).
    double z[4];
    bool real = false;
    if (d2 < 0.) {
        const double sd = std::sqrt(-d2);
        z[0] = l1 + sd, z[1] = l3 + sd * l2, z[2] = l1 - sd, z[3] = l3 - sd * l2;
        (std::abs(z[3]) <= std::abs(z[1]) ? z[3] : z[1]) = d / (std::abs(z[3]) <= std::abs(z[1]) ? z[1] : z[3]);
        const bool firstTrusted = std::abs(z[0]) > std::abs(z[2]);
        const int k = firstTrusted ? 0 : 2, o = 2 - k;  // z[k] trusted, z[o] re-estimated
        const double bk = z[k + 1], bo = z[o + 1];
        const double est[3] = {bo != 0. ? (c - z[k] * bk) / bo : NAN, z[k] != 0. ? (b - bk - bo) / z[k] : NAN, a - z[k]};
        double e = std::numeric_limits<double>::infinity(), pick = z[o];
        for (const double x : est) {
            if (!std::isfinite(x))
                continue;
            double t[4] = {z[0], z[1], z[2], z[3]};
            t[o] = x;
            if (errQ(t) < e)
                e = errQ(t), pick = x;
        }
        z[o] = pick;
        real = true;
    }
    if (std::abs(d2) <= eps * std::max({std::abs(2. * b / 3.), std::abs(phi), l1 * l1})) {
        const double d3 = d - l3 * l3;
        if (d3 <= 0.) {
            const double sd = std::sqrt(-d3);
            double t[4] = {l1, l3 + sd, l1, l3 - sd};
            (std::abs(t[1]) > std::abs(t[3]) ? t[3] : t[1]) = d / (std::abs(t[1]) > std::abs(t[3]) ? t[1] : t[3]);
            if (!real || errQ(t) < errQ(z))
                std::copy(t, t + 4, z), real = true;
        }
    }
    if (!real)
        return 0;
    for (int it = 0; it < 8; ++it) {
        const double e = errQ(z);
        if (e == 0.)
            break;
        const double F[4] = {z[1] * z[3] - d, z[1] * z[2] + z[0] * z[3] - c, z[1] + z[0] * z[2] + z[3] - b, z[0] + z[2] - a};
        const double C1 = z[0] - z[2], C2 = z[3] - z[1], C3 = z[1] * z[2] - z[0] * z[3];
        const double det = z[1] * z[1] - z[1] * (z[2] * C1 + 2. * z[3]) + z[3] * (z[0] * C1 + z[3]);
        if (det == 0.)
            break;
        const double Ji[4][4] = {{C1, C2, C3, -z[1] * C2 - z[0] * C3},
                                 {z[0] * C1 + C2, -z[1] * C1, -z[1] * C2, -z[1] * C3},
                                 {-C1, -C2, -C3, z[2] * C3 + z[3] * C2},
                                 {-z[2] * C1 - C2, z[3] * C1, z[3] * C2, z[3] * C3}};
        double n[4];
        for (int r = 0; r < 4; ++r)
            n[r] = z[r] - (Ji[r][0] * F[0] + Ji[r][1] * F[1] + Ji[r][2] * F[2] + Ji[r][3] * F[3]) / det;
        if (!(errQ(n) <= e))
            break;
        std::copy(n, n + 4, z);
    }
    int count = 0;
    for (int k = 0; k < 4; k += 2) {
        const double al = z[k], be = z[k + 1], D = al * al - 4. * be;
        if (D < 0.)
            continue;
        const double big = al >= 0. ? -.5 * (al + std::sqrt(D)) : .5 * (-al + std::sqrt(D));
        out[count++] = big;
        out[count++] = big != 0. ? be / big : 0.;
    }
    return count;
}

}  // namespace wdf::poly
