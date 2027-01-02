#pragma once

// Semiconductor junction and warm vacuum-diode laws.
//
// The Shockley junction and its extended form are used by the
// netlist `D` element (`src/spice/SpiceNet.h`), where `rs` is the SPICE diode's
// own `RS`. With `rp > 0` this is the extended Shockley diode model of
// Bernardini et al. (Bernardini, Werner, Maffezzoni, Sarti, 144th AES Conv.,
// 2018; Bernardini, Maffezzoni, Sarti, IEEE/ACM TASLP 2019; and the closed-form
// Wright-Omega inversion in Bernardini et al., IEEE/ACM TASLP 2021, Sec. IV.B,
// eqns (43)-(55), as implemented in Giampiccolo/Ravasi/Bernardini's ATTILA,
// `extendedSchockleyDiodeScat.m`): the Shockley junction with a parallel
// resistor on top,
//
//     i = Is * (exp((v - i*Rs) / (n*Vt)) - 1) + (v - i*Rs) / Rp
//
// `Rp == 0` is the plain SPICE junction law, and the closed form degenerates
// into it exactly; `Rp = 1e6` is the core default. The extension's whole point
// is that it bounds the
// conductance into [1/(Rp+Rs), 1/Rs]: the plain law's deep-reverse saturation
// flushes its conductance to exactly zero and leaves Newton with a zero
// gradient to ride, which is where the reference engines diverge and this one
// stalls. With the floor in place that stall is structurally impossible.
//
// Absorbing the series drop turns it into the omega equation, so `eval` is one
// omega seed plus two Halley refinements, and never an iteration to
// convergence:
//
//     g1 = 1 + Rs/Rp,   c = n*Vt*g1,   s = Is*Rs/c,   z = s + ln(s)
//     w  = wrightOmega(z + v/c)
//     i  = (n*Vt/Rs)*w - Is*Rp/(Rp+Rs) + v/(Rp+Rs)
//     di = (w/Rs + 1/Rp) * (Rp/(Rp+Rs)) / (1 + w)
//
// The seed is Stefano D'Angelo's fourth-order approximation (DAFx-19, see
// devices/WrightOmega.h), which is what wdf's diode library runs. The paper's
// omega4 is float-quality -- a ~5e-4 residual -- and this engine's Newton gates
// are 1e-12, so the two Halley steps lift the same seed to machine precision.
// wdf's pair library seeds its pair solve on `omega4` alone; this engine seeds
// the same eqn (39) start with `wrightOmega` and finishes the port inversion
// with a few guarded-Newton steps on the exact branch laws. Rp ->
// infinity degenerates to the plain
// Shockley formulas
//
//     w = omega(Is*Rs/nVt + ln(Is*Rs/nVt) + v/nVt),  i = (n*Vt/Rs)*w - Is,
//     di = w / (Rs*(1 + w))
//
// term for term; the same omega path serves both laws.
//
// The alternative -- the naive `i = Is*(exp(v/nVt) - 1)` -- is what a WDF
// diode usually gets, and it is the reason diode clippers are famous for
// diverging: the exponential's derivative outgrows any Newton step. The omega
// form is the *exact* solution of the series system, so there is nothing to
// diverge from.

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "devices/Device.h"
#include "devices/WrightOmega.h"

namespace wdf {

/// Thermal voltage at 27 degC with ngspice's constants (25.8649170 mV). Shared
/// by every Shockley-law device, which today is just the netlist diode.
inline constexpr double kThermalVoltage = 1.38064852e-23 * 300.15 / 1.6021766208e-19;

/// Every model's parameters are given at this temperature, SPICE's TNOM.
inline constexpr double kNominalCelsius = 27.0;

/// The absolute temperature over the nominal one.
inline constexpr double warmth(double celsius) noexcept { return (celsius + 273.15) / (kNominalCelsius + 273.15); }

/// SPICE's EG, in eV, and XTI of a junction.
struct Material {
    std::string_view name;
    double gap, xti;

    /// What the saturation current of a junction with an emission coefficient of 1 grows by.
    double saturationGrowth(double warmth) const noexcept {
        return std::exp(xti * std::log(warmth) + gap / kThermalVoltage * (1.0 - 1.0 / warmth));
    }
};
inline constexpr Material kSilicon{"silicon", 1.11, 3.0}, kGermanium{"germanium", 0.67, 3.0},
    kSchottky{"schottky", 0.69, 2.0}, kLed{"led", 1.9, 3.0};

/// A stack of diodes and leak resistors folded into one two-terminal law
/// (spice/DiodeStackFold.h): its exact current and slope on a uniform voltage grid,
/// read back as a cubic Hermite and continued on the end tangents.
struct DiodeStack {
    double lo = 0.0, step = 1.0, nvt = kThermalVoltage;
    std::vector<double> current, slope;

    void eval(double v, double& i, double& di) const noexcept {
        const double x = (v - lo) / step;
        const int last = static_cast<int>(current.size()) - 1;
        if (!(x > 0.0) || x >= last) {
            const int end = x > 0.0 ? last : 0;
            di = slope[end];
            i = current[end] + di * (v - lo - end * step);
            return;
        }
        const int k = static_cast<int>(x);
        const double t = x - k, t2 = t * t, t3 = t2 * t;
        const double p0 = current[k], p1 = current[k + 1], m0 = slope[k] * step, m1 = slope[k + 1] * step;
        i = (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 + (3 * t2 - 2 * t3) * p1 + (t3 - t2) * m1;
        di = ((6 * t2 - 6 * t) * (p0 - p1) + (3 * t2 - 4 * t + 1) * m0 + (3 * t2 - 2 * t) * m1) / step;
    }
};

/// A two-terminal semiconductor junction or a space-charge-limited vacuum plate.
struct DiodeModel {
    double isat = 1e-9;  // IS, amperes
    double n = 1.0;      // emission coefficient (SPICE's `N`, the paper's eta)
    double rs = 1.0;     // series resistance, ohms (SPICE's `RS`, the paper's Rs)
    double rp = 0.0;     // parallel resistance, ohms; 0 keeps the plain law
    double nvt = 1.0;    // n * Vt, derived
    double z0 = 0.0;     // plain-law (rp == 0) omega constant; meaningless when rs == 0
    double zext = 0.0;   // extended-law omega constant: s + ln(s), s = Is*Rs/(nVt*(1+Rs/Rp))
    double vcrit = 0.0;  // the knee boundary `limit` works against (see there)
    double inv_nvt = (nvt > 0.0) ? (1.0 / nvt) : 0.0;
    double inv_rs = (rs > 0.0) ? (1.0 / rs) : 0.0;
    double nvt_over_rs = (rs > 0.0) ? (nvt / rs) : 0.0;
    double isat_over_nvt = (nvt > 0.0) ? (isat / nvt) : 0.0;
    // Extended-law derived constants, zero on the plain law (rp == 0):
    double inv_rp = 0.0;      // 1/Rp
    double inv_c = 0.0;       // 1/(nVt*(1 + Rs/Rp))
    double inv_g1 = 0.0;      // 1/(1 + Rs/Rp)
    double isat_g1 = 0.0;     // Is*inv_g1 = Is*Rp/(Rp+Rs)
    double inv_rple = 0.0;    // 1/(Rp + Rs)
    double bv = 0.0;          // intrinsic reverse breakdown voltage; 0 disables breakdown
    double ibv = 1e-3;        // avalanche current at a junction voltage of -BV
    double breakdownV = 0.0;  // terminal voltage at the onset of avalanche current
    double breakdownI = 0.0;  // forward-law terminal current at that voltage
    double nbv = 0.0;         // breakdown emission coefficient (SPICE NBV); 0 mirrors the forward law

    double perveance = 0.0;   // A/V^(3/2) for a hot vacuum diode plate
    std::shared_ptr<const DiodeStack> stack;  // a folded stack; `rs` is then only the resistance a port absorbed
    std::shared_ptr<const DiodeModel> breakdownLaw;  // the NBV exponential, when NBV is set

    /// `exp` of this overflows a double. Clamping the exponent past it keeps the
    /// law finite instead of producing `inf`/`NaN` for the Newton to chew on.
    static constexpr double kMaxExponent = 700.0;

    DiodeModel() = default;

    static DiodeModel vacuumPlate(double perveance, double series = 0.0) noexcept {
        DiodeModel result;
        result.perveance = perveance;
        result.rs = series;
        return result;
    }

    DiodeModel(double saturation, double emission, double series, double parallel = 0.0,
               double breakdown = 0.0, double avalancheCurrent = 1e-3,
               double breakdownEmission = 0.0) noexcept
        : isat(saturation),
          n(emission),
          rs(series),
          rp(parallel),
          nvt(emission * kThermalVoltage),
          z0(series > 0.0 ? std::log(saturation * series / (emission * kThermalVoltage)) +
                               saturation * series / (emission * kThermalVoltage)
                          : 0.0),
          zext(parallel > 0.0 && series > 0.0
                   ? saturation * series /
                         (emission * kThermalVoltage * (1.0 + series / parallel)) +
                         std::log(saturation * series /
                                  (emission * kThermalVoltage * (1.0 + series / parallel)))
                   : 0.0),
          vcrit(emission > 0.0 && saturation > 0.0
                    ? emission * kThermalVoltage *
                          std::log(emission * kThermalVoltage /
                                   (std::sqrt(2.0) * saturation))
                    : 0.0),
          inv_nvt(emission > 0.0 ? 1.0 / (emission * kThermalVoltage) : 0.0),
          inv_rs(series > 0.0 ? 1.0 / series : 0.0),
          nvt_over_rs(series > 0.0 ? (emission * kThermalVoltage) / series : 0.0),
          isat_over_nvt(emission > 0.0 ? saturation / (emission * kThermalVoltage) : 0.0),
          inv_rp(parallel > 0.0 ? 1.0 / parallel : 0.0),
          inv_c(parallel > 0.0 && series > 0.0
                    ? 1.0 / (emission * kThermalVoltage * (1.0 + series / parallel))
                    : 0.0),
          inv_g1(parallel > 0.0 && series > 0.0 ? 1.0 / (1.0 + series / parallel) : 0.0),
          isat_g1(parallel > 0.0 && series > 0.0
                      ? saturation / (1.0 + series / parallel)
                      : 0.0),
          inv_rple(parallel + series > 0.0 ? 1.0 / (parallel + series) : 0.0),
          bv(breakdown), ibv(avalancheCurrent), nbv(breakdownEmission) {
        if (bv > 0.0) {
            // MiSTer-Discrete circuit-compiler 0176f12 adds an opposite
            // exponential with a shifted knee. Using expm1 instead of exp
            // makes its incremental current zero at the knee and keeps the
            // LiveWDF law continuous. Below the knee the original diode's
            // reverse saturation is held at its value there. The Rs and Rp
            // are still shared, so the displaced problem is one forward
            // Shockley solve, even when the root absorbs the port resistance.
            // https://github.com/jopdorp/MiSTer-Discrete/commit/0176f12d209a7ab06593fb2232af4f3f4f5821c9
            // With NBV (ngspice and LTspice's breakdown emission) the reverse
            // exponential gets its own saturation IBV*exp(-BV/(NBV*Vt)): it
            // starts at zero volts and passes IBV at BV, so a soft zener knee
            // never reaches into the forward law.
            double junctionV = nvt * std::log1p(ibv / isat) - bv;
            if (nbv > 0.0) {
                const double nvtb = nbv * kThermalVoltage;
                breakdownLaw = std::make_shared<const DiodeModel>(ibv * std::exp(-bv / nvtb), nbv,
                                                                  rs, rp);
                junctionV = nvtb * std::log1p(std::exp(-bv / nvtb));
            }
            breakdownI = isat * std::expm1(junctionV * inv_nvt) + junctionV * inv_rp;
            breakdownV = junctionV + rs * breakdownI;
        }
    }

    /// A physical junction (IS, N > 0, RS, RP >= 0) whose breakdown knee, if
    /// mirrored, sits past the forward law's own reverse current at IBV.
    bool valid() const noexcept {
        if (perveance > 0.0 || stack)
            return true;
        return isat > 0.0 && n > 0.0 && rs >= 0.0 && rp >= 0.0 && std::isfinite(bv) && bv >= 0.0 &&
               std::isfinite(ibv) && ibv > 0.0 && std::isfinite(nbv) && nbv >= 0.0 &&
               !(bv > 0.0 && nbv == 0.0 && bv <= nvt * std::log1p(ibv / isat));
    }

    /// Same junction law after absorbing an external series resistance.
    DiodeModel withSeriesResistance(double resistance) const noexcept {
        if (perveance > 0.0)
            return vacuumPlate(perveance, resistance);
        if (stack) {
            auto result = *this;
            result.rs = resistance;
            return result;
        }
        return DiodeModel(isat, n, resistance, rp, bv, ibv, nbv);
    }

    static DiodeModel folded(std::shared_ptr<const DiodeStack> law) noexcept {
        DiodeModel result;
        result.rs = 0.0;
        result.stack = std::move(law);
        return result;
    }

    /// Current through the diode and its derivative, at the voltage across it
    /// (`v` positive = forward). Allocation-free and branch-predictable, so it
    /// is what the audio loop calls: one omega seed and two Halley refinements,
    /// no iteration to convergence. (The bare `omega4` is float-quality --
    /// residual ~5e-4 -- and this engine's Newton gates are 1e-12, so the
    /// refinement is what makes the closed form usable as a truth function.)
    void eval(double v, double& i, double& di) const noexcept {
        if (stack) {
            evalStack(v, i, di);
            return;
        }
        if (perveance > 0.0) {
            if (v <= 0.0) {
                i = di = 0.0;
                return;
            }
            double root = std::sqrt(v);
            if (rs > 0.0) {
                // For intrinsic voltage u and V = u + R*K*u^(3/2),
                // t = sqrt(V/u) is the positive root of t^3 - t = R*K*sqrt(V).
                constexpr double twoOverRootThree = 1.1547005383792515;
                const double arg = (3.0 / twoOverRootThree) * rs * perveance * root;
                const double t = twoOverRootThree * (arg <= 1.0
                    ? std::cos(std::acos(arg) / 3.0)
                    : std::cosh(std::acosh(arg) / 3.0));
                root /= t;
            }
            i = perveance * root * root * root;
            const double slope = 1.5 * perveance * root;
            di = slope / (1.0 + rs * slope);
            return;
        }
        if (bv > 0.0 && v < breakdownV) {
            (breakdownLaw ? *breakdownLaw : *this).evalForwardLaw(breakdownV - v, i, di);
            i = breakdownI - i;
            return;
        }
        evalForwardLaw(v, i, di);
    }

private:
    void evalStack(double v, double& i, double& di) const noexcept {
        // u + rs*i(u) = v rises at least as fast as u and keeps v's sign, so a guarded Newton stays inside [0, v].
        double lo = std::min(0.0, v), hi = std::max(0.0, v), u = v;
        if (rs > 0.0) {
            stack->eval(0.0, i, di);
            u = v / (1.0 + rs * di);
            for (int n = 0; n < 64; ++n) {
                stack->eval(u, i, di);
                const double f = u + rs * i - v;
                (f > 0.0 ? hi : lo) = u;
                double next = u - f / (1.0 + rs * di);
                if (!(next > lo && next < hi)) next = 0.5 * (lo + hi);
                const bool done = std::abs(next - u) <= 1e-13 * (1.0 + std::abs(v));
                u = next;
                if (done) break;
            }
        }
        stack->eval(u, i, di);
        di /= 1.0 + rs * di;
    }

    void evalForwardLaw(double v, double& i, double& di) const noexcept {
        if (rs > 0.0) {
            if (rp > 0.0) {
                const double w = wrightOmega(zext + v * inv_c);
                i = nvt_over_rs * w - isat_g1 + v * inv_rple;
                di = (w * inv_rs + inv_rp) * inv_g1 / (1.0 + w);
            } else {
                const double w = wrightOmega(z0 + v * inv_nvt);
                i = nvt_over_rs * w - isat;
                di = (w * inv_rs) / (1.0 + w);
            }
            return;
        }
        // Rs == 0: with no series resistance the law is explicit in `v`, and it
        // is the one case the omega form cannot reach (`z` diverges as Rs -> 0).
        // The exponent is clamped at the overflow point and the law is continued
        // past it on its own tangent: still finite, still positive, still
        // Newton-stable. No reference diode comes near this -- it is a guard
        // against a bad iterate, not a working regime. The Rp term keeps the
        // conductance bounded here too (a plain law just adds nothing).
        const double x = v * inv_nvt;
        const double e = std::exp(x < kMaxExponent ? x : kMaxExponent);
        i = isat * (e - 1.0) + v * inv_rp;
        di = isat_over_nvt * e + inv_rp;
    }

public:
    /// SPICE's `pnjlim`, as the junction's own predicate: move the terminal
    /// voltage from `vold` toward `vnew` without letting the exponential leave
    /// the range in which a Newton linearisation means anything.
    ///
    /// This is not a device constraint. The law is smooth and monotone
    /// everywhere. It is a statement about the *iterate*: past `vcrit` the
    /// conductance `dI/dV` grows like the current itself, so a Newton step taken
    /// from out there is either enormous or (far more often, on a cold start)
    /// absurdly small -- and the iteration then makes no progress for its whole
    /// budget while reporting only "did not converge". Two distinct failures, so
    /// two halves to the rule.
    ///
    /// The extended law does not need this clamp at all: its conductance is
    /// bounded on both sides by construction, so the iterate cannot outrun a
    /// linearisation. Only the plain law takes it.
    ///
    /// `limited` reports whether either fired, for the caller's diagnostics.
    double limit(double vold, double vnew, bool& limited) const noexcept {
        if (perveance > 0.0)
            return vnew;
        if (stack) {
            // An outward step past two local thermal voltages goes logarithmically, the stack's own pnjlim.
            double i, di;
            stack->eval(vold, i, di);
            const double step = vnew - vold, scale = std::max(stack->nvt, di > 0.0 ? std::abs(i) / di : 0.0);
            if (step * vnew <= 0.0 || std::abs(step) <= 2.0 * scale)
                return vnew;
            limited = true;
            return vold + std::copysign(scale * std::log1p(std::abs(step) / scale), step);
        }
        if (bv > 0.0 && vnew < breakdownV && rs == 0.0)
            return breakdownV - (breakdownLaw ? *breakdownLaw : *this)
                                    .limitForward(breakdownV - vold, breakdownV - vnew, limited);
        if (rp > 0.0)
            return vnew;  // bounded conductance: nothing to guard
        return limitForward(vold, vnew, limited);
    }

private:
    double limitForward(double vold, double vnew, bool& limited) const noexcept {
        // A non-physical model (no `vcrit`) disables the clamp rather than
        // producing `NaN` from it; the parser refuses such a model up front.
        if (!(vcrit > 0.0) || vnew <= vcrit || std::abs(vnew - vold) <= 2.0 * nvt)
            return vnew;
        limited = true;
        if (vold > 0.0) {
            const double arg = 1.0 + (vnew - vold) / nvt;
            return arg > 0.0 ? vold + nvt * std::log(arg) : vcrit;
        }
        return nvt * std::log(vnew / nvt);
    }
};

/// The alias `devices/Pentode.h` carries for the pentode grid diode of `Tubes.lib`
/// -- the same Shockley law under a grid-flavoured name; `test_diode.cpp` pins it.
using GridDiode = DiodeModel;

/// An anti-parallel diode pair (e.g. a clipping stage in a TS808, a Rat, a
/// Distortion+): the port solve keeps a closed-form start, so the branch models
/// need not match for it to run -- symmetric branches make the start exact, and
/// the finish on the exact laws is what keeps an asymmetric pair.
///
/// Current law for a pair across terminal voltage v:
///     i_net = i1(v) - i2(-v)
/// which for identical branches with `rs == 0` is
///     i_net = 2*Is*sinh(v/nVt) + 2*v/Rp,   di = 2*Is*cosh(v/nVt)/nVt + 2/Rp,
/// the pair conductance bounded by the parallel terms.
///
/// Under the Thevenin port constraint v = vo - Rp*i_net, eqn (39) of the Werner
/// paper -- in wdf's pair library (`wdf_lib_diode_pair.h`, Jatin Chowdhury's
/// wdf_compiler) -- supplies the closed-form dual-omega start for the port
/// voltage:
///     b = a - 2*nVt*sgn(a)*[omega(ln(R_eff*Is/nVt) + |a|/nVt)
///                           - omega(ln(R_eff*Is/nVt) - |a|/nVt)]
/// with R_eff = Rp + Rs, then i = (vo - b)/(2*R_eff) and v = vo - Rp*i. It
/// assumes the two branches carry equal-and-opposite currents, which the
/// extended law's constant term (-Is*Rp/(Rp+Rs)) breaks, so it is a start and
/// not the root: the port equation v + Rp*(i1(v) - i2(-v)) = vo carries two
/// exponentials and admits no single-omega inversion. It is finished with a
/// few guarded-Newton steps on the exact branch laws -- the residual's
/// derivative is >= 1, so one bracket keeps the steps inside it and the
/// convergence is global (1-4 evaluations from the eqn (39) start).
struct AntiParallelDiodeModel {
    DiodeModel d1;
    DiodeModel d2;
    double isat = 1e-9;
    double rs = 0.0;
    double nvt = 1.0;
    bool symmetrical = true;
    double inv_nvt = 1.0;
    mutable double cachedRp = -1.0;
    mutable double cachedLogTerm = 0.0;

    AntiParallelDiodeModel() = default;
    AntiParallelDiodeModel(const DiodeModel& a, const DiodeModel& b) noexcept
        : d1(a), d2(b) {
        symmetrical = a.perveance == 0.0 && b.perveance == 0.0 &&
                      (std::abs(a.isat - b.isat) < 1e-15 * a.isat) &&
                      (std::abs(a.n - b.n) < 1e-6) &&
                      (std::abs(a.rs - b.rs) < 1e-6 * (a.rs + 1.0)) &&
                      (std::abs(a.rp - b.rp) <= 1e-9 * (a.rp + 1.0)) &&
                      a.bv == b.bv && a.ibv == b.ibv && a.nbv == b.nbv;
        isat = a.isat;
        rs = a.rs;
        nvt = a.nvt;
        inv_nvt = (nvt > 0.0) ? (1.0 / nvt) : 0.0;
    }

    /// Solves the port equation v = vo - Rp*i_net. The branch laws are exact;
    /// eqn (39) of the Werner paper (in wdf's pair library, `wdf_lib_diode_pair.h`,
    /// Jatin Chowdhury's wdf_compiler) supplies the closed-form dual-omega
    /// start:
    ///
    ///     z = ln(R_eff*Is/nVt),  R_eff = Rp + Rs
    ///     b = vo - 2*nVt*sgn(vo)*[omega(z + |vo|/nVt) - omega(z - |vo|/nVt)]
    ///     i = (vo - b) / (2*R_eff),   v = vo - Rp*i
    ///
    /// The start is asymptotic in the branch split: it assumes the two branches
    /// carry equal-and-opposite currents, which the extended law's constant
    /// (-Is*Rp/(Rp+Rs)) breaks, so the port equation itself
    ///     v + Rp*(i1(v) - i2(-v)) = vo
    /// still needs its inversion finished -- with two exponentials on each
    /// branch there is no single-omega closed form for it. The residual
    ///     f(v) = v - vo + Rp*(i1(v) - i2(-v))
    /// is strictly increasing, f'(v) = 1 + Rp*(di1 + di2) >= 1, so the root is
    /// unique and a bracket plus guarded Newton on the exact laws converges
    /// globally. From the eqn (39) start that is 1-4 evaluations on audio
    /// samples; no table and no scan are involved.
    void solvePort(double vo, double Rp, double& vOut, double& i1, double& i2) const noexcept {
        if (vo == 0.0) {
            // Both junctions sit at zero voltage, so both branch currents are
            // exactly zero whatever the models are.
            vOut = 0.0;
            i1 = 0.0;
            i2 = 0.0;
            return;
        }

        double v = vo;

        // eqn (39): the paper's dual-omega start for the pair.
        if (symmetrical && Rp > 0.0) {
            const double rEff = Rp + rs;
            const double sgn = (vo > 0.0) ? 1.0 : -1.0;
            const double absA = std::abs(vo);
            double logTerm;
            if (cachedRp == Rp) {
                logTerm = cachedLogTerm;
            } else {
                logTerm = std::log(rEff * isat / nvt);
                cachedRp = Rp;
                cachedLogTerm = logTerm;
            }
            const double argPlus = logTerm + absA * inv_nvt;
            const double argMinus = logTerm - absA * inv_nvt;
            const double wPlus = wrightOmega(argPlus);
            const double wMinus = (argMinus > -50.0) ? wrightOmega(argMinus) : 0.0;
            const double b = vo - 2.0 * nvt * sgn * (wPlus - wMinus);
            const double iNet = (vo - b) / (2.0 * rEff);
            v = vo - Rp * iNet;
        }

        // Finish on the exact branch laws. f is strictly increasing, so a
        // bracket around the root always exists and a Newton step kept inside
        // it cannot leave it -- convergence is global, stiff ports included.
        auto evalPort = [&](double x, double& j1, double& j2, double& df) noexcept {
            double dp1 = 0.0, dp2 = 0.0;
            d1.eval(x, j1, dp1);
            d2.eval(-x, j2, dp2);
            df = 1.0 + Rp * (dp1 + dp2);
            return x - vo + Rp * (j1 - j2);
        };

        double j1 = 0.0, j2 = 0.0, df = 0.0;
        double f = evalPort(v, j1, j2, df);
        double lo = v, hi = v;
        if (f > 0.0) {
            // The root is below the start; walk down until the residual
            // changes sign. The walk only needs signs, so its currents go
            // to throw-aways and j1/j2 stay the seed's.
            hi = v;
            double w = v - (1.0 + std::abs(vo));
            double tw1 = 0.0, tw2 = 0.0, twd = 0.0;
            for (;;) {
                const double fw = evalPort(w, tw1, tw2, twd);
                if (fw < 0.0) {
                    lo = w;
                    break;
                }
                const double wn = w - (v - w);
                if (!(wn < w))
                    break;
                w = wn;
            }
        } else if (f < 0.0) {
            // The root is above the start; walk up until the residual changes
            // sign.
            lo = v;
            double w = v + (1.0 + std::abs(vo));
            double tw1 = 0.0, tw2 = 0.0, twd = 0.0;
            for (;;) {
                const double fw = evalPort(w, tw1, tw2, twd);
                if (fw > 0.0) {
                    hi = w;
                    break;
                }
                const double wn = w + (w - v);
                if (!(wn > w))
                    break;
                w = wn;
            }
        }

        constexpr int kMaxSteps = 24;
        for (int it = 0; it < kMaxSteps; ++it) {
            if (f == 0.0)
                break;
            const double nvNewton = v - f / df;
            if (nvNewton == v) {
                // The step underflowed: v is the root to the last bit.
                break;
            }
            double nv = nvNewton;
            if (lo != hi && !(nv > lo && nv < hi))
                nv = 0.5 * (lo + hi);
            if (!(std::abs(nv - v) > 1e-12 * (1.0 + std::abs(v))))
                break;
            v = nv;
            f = evalPort(v, j1, j2, df);
            if (f > 0.0)
                hi = v;
            else if (f < 0.0)
                lo = v;
            else
                break;
        }

        vOut = v;
        i1 = j1;
        i2 = j2;
    }
};

// --------------------------------------------------------------------------- //
// Named diode device registry (Cathodyne table, DAFx / SPICE models)
// --------------------------------------------------------------------------- //

/// One selectable diode model and its parameters.
struct DiodeEntry {
    const char* name;
    double isat;
    double n;
    double rs;
    double rp;
    double bv = 0.0;
    double ibv = 1e-3;

    double perveance = 0.0;
    double nbv = 0.0;
    Material material = kSilicon;

    /// The card at another temperature. kT/q only ever meets an emission coefficient, so those carry it.
    DiodeEntry warmed(double warmth) const noexcept {
        DiodeEntry card = *this;
        if (perveance > 0.0 || n < 0.5)  // a tube, or an ideal rectifier's stand-in
            return card;
        card.isat *= std::pow(material.saturationGrowth(warmth), 1.0 / n);
        card.n *= warmth;
        card.nbv *= warmth;
        return card;
    }

    DiodeModel model() const noexcept {
        return perveance > 0.0 ? DiodeModel::vacuumPlate(perveance, rs)
                               : DiodeModel(isat, n, rs, rp, bv, ibv, nbv);
    }
};

/// The original Cathodyne 1N4148 card uses the ATTILA extended Shockley fit
/// with a 1 Mohm conductance floor.
inline constexpr DiodeEntry kDiodeTable[] = {
    {"1N4148", 4.352e-9, 1.905, 0.56, 1e6},
    // Nexperia's 1N4148 fit, whose 5.827 Gohm shunt is its reverse leakage.
    // https://assets.nexperia.com/documents/spice-model/1N4148.txt
    {"1N914",  4.352e-9, 1.906, 0.6458, 5.827e9, 110.0, 1e-4},
    {"1N4007", 1.0e-6, 1.0, 0.04, 1e6},
    // 1N458A low-leakage diode: the 1N4148's emission and series resistance,
    // saturation current from its 1.0 V at 7 mA limit, shunt from 25 nA at 125 V.
    {"1N458A", 1.06e-11, 1.905, 0.56, 5e9},
    // Diodes Inc. 1N4003 static SPICE parameters. CJO and TT are not used here.
    // https://www.diodes.com/spice/download/337/1N4003.spice.txt
    {"1N4003", 76.9e-12, 1.45, 0.042, 0.0, 200.0, 5.0e-6},
    // 1N4004: the 1N4003 die in its 400 V grade.
    {"1N4004", 76.9e-12, 1.45, 0.042, 0.0, 400.0, 5.0e-6},
    // MiSTer-Discrete circuits/parts/d1n34a.lib: typical germanium VF, no vendor card.
    {"1N34A",  2.6e-6, 1.6, 4.0, 1e6, 0.0, 1e-3, 0.0, 0.0, kGermanium},
    {"1N5819", 1.0e-6, 1.0, 0.05, 1e6, 0.0, 1e-3, 0.0, 0.0, kSchottky},
    // ROHM 1SS133 in LTspice standard.dio. Only the static junction law is
    // represented here (IS, N, RS); junction capacitance is not modelled.
    {"1SS133", 1.0e-10, 1.5, 0.4, 1e6},
    // Generic small red clipping LED; no specific Marshall production bin.
    // https://www.eevblog.com/forum/projects/led-spice-model-in-eagle/
    {"Red-LED-1V8", 93.2e-12, 3.73, 0.042, 1e6, 4.0, 10e-6, 0.0, 0.0, kLed},
    // From jopdorp/MiSTer-Discrete circuit-compiler@692e777, circuits/parts/.
    // The MA150 card there uses the Nexperia 1N4148 fit as a proxy. Name the
    // substitution explicitly in the picker too. The 1S2075 and 1N4002 source
    // cards have no parallel resistor.
    {"MA150-Proxy",    4.352e-9, 1.906, 0.6458, 1e6, 110.0, 1e-4},
    {"1S2075",        1.387e-9, 1.702, 1.53,   0.0, 75.0, 100e-15},
    {"1N4002",        14.11e-9, 1.984, 0.03389, 0.0},
    // Intrinsic BV subtracts IZT * Rs from the documented terminal voltage.
    {"1N5231B",       1e-14,    1.0,  17.0,    1e6, 5.1 - 0.02 * 17.0, 0.02},
    {"1N5236B",       1e-14,    1.0,   6.0,    1e6, 7.5 - 0.02 * 6.0,  0.02},
    {"1N5240B",       1e-14,    1.0,  17.0,    1e6, 10.0 - 0.02 * 17.0, 0.02},
    // NBV and RS fit the typical I-V shape of Motorola's 500 mW DO-35 family
    // (general data, fig. 11), anchored at each part's own Vz at IZT. RS stops at
    // 3.6 ohm, where VF reaches its 1.5 V maximum at 200 mA; RP 1e8 keeps under the
    // 0.1 uA leakage. ~/Documents/livewdf-datasheets/zeners/motorola-fig11-typical.json
    {"1N746", 1e-14, 1.0, 3.6, 1e8, 3.3 - 0.02 * 3.6, 0.02, 0.0, 12.66},
    {"1N748", 1e-14, 1.0, 3.6, 1e8, 3.9 - 0.02 * 3.6, 0.02, 0.0, 12.65},
    {"1N749", 1e-14, 1.0, 3.6, 1e8, 4.3 - 0.02 * 3.6, 0.02, 0.0, 12.36},
    {"1N751", 1e-14, 1.0, 0.0, 1e8, 5.1, 0.02, 0.0, 6.12},
    {"1N754", 1e-14, 1.0, 3.6, 1e8, 6.8 - 0.02 * 3.6, 0.02, 0.0, 0.98},
    {"1N757", 1e-14, 1.0, 3.6, 1e8, 9.1 - 0.02 * 3.6, 0.02, 0.0, 3.13},
    // The Randall RG100's unnumbered "4V Z": no 4.0 V zener exists, 3.9 V is
    // the nearest. Vishay BZX55 IZT of 5 mA, same typical shape as the 1N748.
    {"BZX55C3V9", 1e-14, 1.0, 3.6, 1e8, 3.9 - 0.005 * 3.6, 0.005, 0.0, 12.51},
    // Fit to Toshiba's typical 25 °C IF-VF curve, 0.15-100 mA, within 3 mV:
    // ~/Documents/livewdf-datasheets/diodes/1S1588/. The LTspice card reads 60-90 mV low
    // where the DS-1A clips and 0.5 V high at 100 mA.
    {"1S1588", 1.188e-11, 1.505, 2.804, 0.0},
    // Rohm 1S2473: the 1N4148 law with IS for VF 0.92 V at 100 mA and leakage 0.01 uA at 35 V (typical).
    {"1S2473", 2.37e-9, 1.905, 0.56, 3.5e9},
    // RCA 5U4-GB (1954), p. 2, one plate, filament at 5 V. Fit to the 20–110 V curve.
    // https://frank.pocnet.net/sheets/049/5/5U4GB.pdf
    {"5U4GB", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.00079},
    // Philips GZ34 (1958), p. 6, one anode. Fit to the 100–600 mA curve.
    // https://frank.pocnet.net/sheets/030/g/GZ34.pdf
    {"GZ34", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.00396},
};

inline constexpr int kNumDiodes = static_cast<int>(sizeof(kDiodeTable) / sizeof(kDiodeTable[0]));

/// Finds a diode by name ("1N4148", "D1N914", etc.), case-insensitive.
/// Leading 'D' is stripped if not found directly, matching SPICE naming conventions.
inline const DiodeEntry* findDiodeByName(std::string_view name) noexcept {
    auto iequals = [](std::string_view a, std::string_view b) noexcept {
        if (a.size() != b.size())
            return false;
        for (size_t i = 0; i < a.size(); ++i) {
            char ca = (a[i] >= 'A' && a[i] <= 'Z') ? static_cast<char>(a[i] + 32) : a[i];
            char cb = (b[i] >= 'A' && b[i] <= 'Z') ? static_cast<char>(b[i] + 32) : b[i];
            if (ca != cb)
                return false;
        }
        return true;
    };

    for (const auto& e : kDiodeTable) {
        if (iequals(name, e.name))
            return &e;
    }
    // Also try stripping leading 'd' or 'D' if present (e.g. D1N4148 -> 1N4148)
    if (name.size() > 1 && (name.front() == 'd' || name.front() == 'D')) {
        std::string_view stripped = name.substr(1);
        for (const auto& e : kDiodeTable) {
            if (iequals(stripped, e.name))
                return &e;
        }
    }
    return nullptr;
}

/// A diode, as an element (`D1 anode cathode <model>`). LiveWDF step G.
///
/// Unlike `Res`/`Cap`/`Ind` this is **not** an element port: it is nonlinear, so
/// it does not reduce to a conductance. It becomes a *root port* instead --
/// exactly like each of a tube's three -- and the Newton solve finds its
/// current. That is the whole point of the element: it is the test of whether
/// the root abstraction is genuinely device-independent, or whether it only ever
/// worked because every root happened to be a triode.
///
/// `model` is SPICE's junction law with its own `RS` inside it; the rest of the
/// series resistance a diode sees is the network's, and stays in `Z`.
struct Diode {
    std::string a, b;  // anode, cathode
    DiodeModel model;
    std::string name;
};

struct DiodeDevice {
    static constexpr std::string_view type = "diode", cardKey = "model", defaultCard = "1N4148";
    static constexpr std::array<std::string_view, 2> pins{"anode", "cathode"};
    using Model = DiodeModel;
    using Element = Diode;
    static std::array<PortPins, 1> rootPorts(const Diode& e) { return {{{e.a, e.b}}}; }
    static std::array<Swing, 1> swing(const DiodeModel& m) { return {m.perveance > 0.0 ? Swing::Plate : Swing::Diode}; }
    static constexpr std::string_view prefix = "D";
    static FlowPins flow(const Diode& e, const auto&) { return {{e.a, e.b}, {e.a, e.b}}; }
    static std::array<std::string_view, 2> nodes(const Diode& e) { return {e.a, e.b}; }
    static constexpr std::array active{0};
    // A part's values override its card one by one, so placing a card writes none of them.
    using Values = DiodeEntry;
    static constexpr Param<Values> params[] = {
        {"isat", "Is", "A", 1e-14, true, &Values::isat, true},
        {"n", "N", "", 1.0, false, &Values::n, true},
        {"rs", "Rs", "Ohm", 0.0, false, &Values::rs, true},
        {"rp", "Rp", "Ohm", 1e6, false, &Values::rp, true},
        {"bv", "BV", "V", 0.0, false, &Values::bv, true},
        {"ibv", "IBV", "A", 1e-3, false, &Values::ibv, true},
        {"nbv", "NBV", "", 0.0, false, &Values::nbv, true},
    };

    // `D<name> anode cathode <model>`, `.model <name> D(...)`. RP is the
    // extended law's shunt (Bernardini et al), which SPICE's own D lacks.
    struct Spice {
        static constexpr char letter = 'D';
        static constexpr std::array<std::string_view, 1> modelTypes{"d"};
        using Card = Values;
        static constexpr Param<Card> params[] = {
            {"is", "Is", "A", 1e-14, false, &Card::isat},
            {"n", "N", "", 1.0, false, &Card::n},
            {"rs", "Rs", "Ohm", 0.0, false, &Card::rs},
            {"rp", "Rp", "Ohm", 1e6, false, &Card::rp},
            {"bv", "BV", "V", 0.0, false, &Card::bv},
            {"ibv", "IBV", "A", 1e-3, false, &Card::ibv},
            {"nbv", "NBV", "", 0.0, false, &Card::nbv},
        };
        static constexpr std::array<std::string_view, 0> instanceParams{};
        static Model model(const Card& c, bool) { return c.model(); }
    };

    static inline const auto& cards = kDiodeTable;
    static std::optional<Model> card(std::string_view name) noexcept {
        const DiodeEntry* e = findDiodeByName(name);
        return e ? std::optional<Model>(e->model()) : std::nullopt;
    }
    static Values values(const Model& m) noexcept {
        return {nullptr, m.isat, m.n, m.rs, m.rp, m.bv, m.ibv, m.perveance, m.nbv};
    }
    static Model model(const Values& v, bool) noexcept { return v.model(); }
    static Material material(std::string_view name) noexcept {
        const DiodeEntry* e = findDiodeByName(name);
        return e ? e->material : kSilicon;
    }
    static Model warmed(const Model& m, const Material& material, double warmth) noexcept {
        auto card = values(m);
        card.material = material;
        return card.warmed(warmth).model();
    }
    static bool pType(const Model&) noexcept { return false; }
    template <class Circuit, class Pins>
    static void add(Circuit& c, const Pins& pin, const Model& m, const std::string& name) {
        c.addDiode(pin[0], pin[1], m, name);
    }
};

}  // namespace wdf
