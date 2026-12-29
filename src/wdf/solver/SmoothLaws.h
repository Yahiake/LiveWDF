#pragma once

#include "devices/Pentode.h"
#include "devices/Triode.h"

#include <algorithm>
#include <atomic>
#include <cstdio>

/// Tube laws with their hard joins blended, to measure what the joins cost a bounded Newton solve. Every blend is the
/// quadratic knee LiveSPICE uses on its pentode grid; parameters stay ours and the derivatives are exact.
namespace wdf::solver {

enum SmoothLaw { SmoothPentodeGrid = 1, SmoothTriodeGrid = 2, SmoothCutoff = 4, SmoothPlateZero = 8, PublishedLaws = 16, WideJoins = 32 };
inline int gSmoothLaws = 0;
/// One sharpness for every corner: 1 the wide joins, 0 the laws as they stand. Per thread: the sections solve side by side.
inline thread_local double gRoundness = 1.;
inline thread_local int gRoundLaws = 0;
inline int smoothLaws() noexcept { return gSmoothLaws | gRoundLaws; }
inline constexpr double kRoundLevels[] = {1., .5, .25, .1, .03, 0.};
inline void setRoundLevel(int level) noexcept {
    gRoundness = kRoundLevels[std::min(level, 5)];
    gRoundLaws = gRoundness > 0. ? 47 : 0;
}
/// Samples that ended at each level, and those that needed the schedule.
struct RoundCounts {
    std::atomic<long long> ended[6]{}, scheduled = 0;
    ~RoundCounts() {
        if (scheduled)
            std::printf("round schedule: %lld samples, ended at level 0..5: %lld %lld %lld %lld %lld %lld\n", scheduled.load(), ended[0].load(), ended[1].load(), ended[2].load(), ended[3].load(), ended[4].load(), ended[5].load());
    }
};
inline RoundCounts gRoundCounts;

struct SmoothLaws {
    struct Value {
        double f, d;
    };
    /// max(x, 0) with a quadratic blend over +-w.
    static constexpr Value ramp(double x, double w) noexcept {
        if (x >= w)
            return {std::max(x, 0.), x > 0. ? 1. : 0.};
        return x <= -w ? Value{0., 0.} : Value{(x + w) * (x + w) / (4. * w), (x + w) / (2. * w)};
    }
    static Value softPower(double gain, double slope, double x, double power) noexcept {
        double sp, sg;
        softplusSigmoid(slope * x, sp, sg);
        const double i = gain * std::pow(sp / slope, power);
        return {i, sp > 0. ? power * i * slope * sg / sp : 0.};
    }

    static double width(double narrow, double wide) noexcept { return smoothLaws() & WideJoins ? wide * gRoundness : narrow; }
    /// A plate voltage that closes smoothly at zero, from above only when wide.
    static Value plate(double v, double narrow, double wide) noexcept {
        const double w = width(narrow, wide);
        return ramp(smoothLaws() & WideJoins ? v - w : v, w);
    }

    static Value triodeGrid(double v) noexcept {
        // The three lines' crossings and slope steps.
        constexpr double at[] = {-0.0745, 0.228616, 0.803333}, step[] = {1. / 3494., 1. / 1550. - 1. / 3494., 1. / 1100. - 1. / 1550.};
        Value i{0., 0.};
        for (int k = 0; k < 3; ++k) {
            const Value r = ramp(v - at[k], width(.05, .25));
            i.f += step[k] * r.f, i.d += step[k] * r.d;
        }
        return i;
    }
    static Value pentodeGrid(double v) noexcept {
        // Least squares on 1 nA (e^(v / 25 mV) - 1) up to 1.5 mA: 0.05 mA rms, 0.11 mA at worst.
        const Value r = ramp(v - .37818, std::max(.092106, width(0., .5)));
        return {.108071 * r.f, .108071 * r.d};
    }

    /// Plate and grid current; `hard` is the law and grid slope as they stand, kept for the joins not blended.
    static TriodeModel::Currents triode(const TriodeModel& m, double vgk, double vpk, const TriodeModel::Currents& hard,
                                        double& ig, double& dig) noexcept {
        if (smoothLaws() & PublishedLaws) {
            // Dempwolf and Zolzer, DAFx-11, RSD-1.
            const Value g = softPower(6.177e-4, 9.901, vgk, 1.314), k = softPower(2.242e-3, 3.4, vpk / 103.2 + vgk, 1.26);
            ig = g.f + 8.025e-8, dig = g.d;
            return {k.f - ig, k.d - g.d, k.d / 103.2};
        }
        if (m.gridConducts && smoothLaws() & SmoothTriodeGrid) {
            const Value g = triodeGrid(vgk);
            ig = g.f, dig = g.d;
        }
        if (!(smoothLaws() & (SmoothCutoff | SmoothPlateZero)))
            return hard;
        const Value q = ramp(vpk + m.cg * vgk + m.c0, smoothLaws() & SmoothCutoff ? width(4., 10.) : 0.);
        const double ip = m.p.kP2 * q.f * q.f, dq = m.two_kP2 * q.f * q.d;
        if (!(smoothLaws() & SmoothPlateZero))
            return {ip, m.cg * dq, dq};
        const Value p = plate(vpk, 1., 2.);
        const double soft = width(1., 3.), cold = std::exp(-p.f / soft), on = 1. - cold;
        return {ip * on, m.cg * dq * on, dq * on + ip * cold * p.d / soft};
    }

    static PentodeCurrents pentode(const ReefmanPentode& m, double vgk, double vsk, double vpk) noexcept {
        PentodeCurrents c;
        if (smoothLaws() & PublishedLaws) {
            // Koren's published cards.
            KorenPentode k = m.quadric == &kQuadric6V6S    ? KorenPentode{10.7, 1.31, 1672., 4500., 41.16, 12.7}
                             : m.quadric == &kQuadric6L6GC ? KorenPentode{8.7, 1.35, 1460., 4500., 48., 12.}
                                                           : KorenPentode::el34();
            c = k.eval(vgk, vsk, vpk);
            c.ig = c.dig_dvgk = 0.;
        } else {
            const auto& t = *m.quadric;
            const double w = smoothLaws() & SmoothCutoff ? width(.5, 2.) : 0.;
            double e = 0., eg = 0., es = 0.;
            for (int j = 0; j < 5 && vsk > 0.; ++j) {
                const Value h = ramp(vgk + t.av[j] * vsk - t.knot[j], w);
                e += t.coef[j] * h.f * h.f;
                eg += 2. * t.coef[j] * h.f * h.d;
                es += 2. * t.coef[j] * t.av[j] * h.f * h.d;
            }
            constexpr double f2 = QuadricEmission::screenFade * QuadricEmission::screenFade;
            const double d = vsk * vsk + f2, fade = vsk * vsk / d;
            es = es * fade + e * 2. * vsk * f2 / (d * d);
            e *= fade, eg *= fade;
            const Value p = smoothLaws() & SmoothPlateZero ? plate(vpk, 2., 3.) : ramp(vpk, 0.);
            const double k = 1. / (1. + t.beta * p.f), dk = -t.beta * k * k;
            const double toPlate = t.plate * (1. - k) + t.lambda * p.f, toScreen = t.rho + t.sigma * k;
            c.ip = e * toPlate, c.dip_dvgk = eg * toPlate, c.dip_dvsk = es * toPlate;
            c.dip_dvpk = e * (t.lambda - t.plate * dk) * p.d;
            c.is = e * toScreen, c.dis_dvgk = eg * toScreen, c.dis_dvsk = es * toScreen;
            c.dis_dvpk = e * t.sigma * dk * p.d;
            m.evalGrid(vgk, c.ig, c.dig_dvgk);
        }
        if (smoothLaws() & (SmoothPentodeGrid | PublishedLaws)) {
            const Value g = pentodeGrid(vgk);
            c.ig = g.f, c.dig_dvgk = g.d;
        }
        c.scale(m.count);
        return c;
    }
};

}  // namespace wdf::solver
