#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "devices/Device.h"
#include "devices/QuadricTriode.h"

namespace wdf {

/// ln(1 + e^u) and 1/(1 + e^-u) with one exponential and matching branches.
/// `u` reaches +-600 at the extremes of the plate swing, so the naive forms
/// overflow where these do not. Shared with the Koren pentode.
inline void softplusSigmoid(double u, double& sp, double& sg) noexcept {
    if (u > 30.0) {
        const double e = std::exp(-u);
        sp = u + e;
        sg = 1.0 / (1.0 + e);
    } else if (u > 16.0) {
        const double e = std::exp(-u);
        sp = u + e * (1.0 - 0.5 * e);
        sg = 1.0 / (1.0 + e);
    } else if (u < -30.0) {
        const double e = std::exp(u);
        sp = e;
        sg = e / (1.0 + e);
    } else if (u < -16.0) {
        const double e = std::exp(u);
        sp = e * (1.0 - 0.5 * e);
        sg = e / (1.0 + e);
    } else {
        const double e = std::exp(u);
        sp = std::log1p(e);
        sg = e / (1.0 + e);
    }
}

/// The triode law used by the engine: the D'Angelo et al. DAFx-23 quadric
/// surface (`devices/QuadricTriode.h`) on the domain the paper states for
/// itself.
///
///     q  = Vpk + cg*Vgk + c0
///     ip = kP2*q^2    if Vpk >= 0 and q > 0
///     Vpk = 0         if the solved Vpk < 0 (plate shorted to cathode)
///
/// `Vpk >= 0` is the paper's own post-solve test: `triode_stage_quadric.m`
/// solves the quadric, reads the solved plate voltage back, and projects
/// when `Vpk < 0` onto `Vpk = 0` (`QuadricTriodeWdf::reflect`'s
/// `Consistent` flavour). The engine makes that test on each sample's solve:
/// with an open-circuit plate voltage `vo > 0` it lands as the short,
/// `ip = vo/Z`, and with `vo <= 0` as cold, `ip = 0`, so it never conducts
/// in reverse and meets the quadric's own root continuously on both sides.
///
/// The internal grid conducts to the cathode piecewise linearly,
///
///     ig = max(0, max over kGridLines of (Vgk - on) / r)
///
/// Inside each line the plate law stays one quadratic in `q`, so the group
/// keeps its closed form; a diode here costs a Newton solve per sample.
/// `gridConducts = false` is the plate-only law.
struct TriodeModel {
    /// The projected short is `kShort*Z`, not zero, because the Newton row is
    /// i(v) and needs a finite conductance; the closed form uses the same one
    /// so both solve one circuit.
    static constexpr double kShort = 1e-9;
    struct GridLine {
        double on, r;
    };
    // Dempwolf RSD-1 12AX7 grid curve fitted over -0.25..1.05 V where amp grids sit on a DI, the last line over 0.25..2.5 V.
    static constexpr GridLine kGridLines[] = {{-0.0745, 3494.0}, {0.0941, 1550.0}, {0.3, 1100.0}};

    QuadricTriodeParams p{};
    double cg = p.kPg / (2.0 * p.kP2);  // kPg/(2*kP2)
    double c0 = p.kP / (2.0 * p.kP2);   // kP/(2*kP2)
    double two_kP2 = 2.0 * p.kP2;
    bool gridConducts = true;
    struct Section {
        double kP2, cg, c0;
    };
    /// Further sections on the same plate, grid and cathode: their plate currents add up, and their grids are alike.
    Section more[3]{};
    int sections = 1;

    bool takeIn(const TriodeModel& other) noexcept {
        if (sections + other.sections > 4)
            return false;
        more[sections++ - 1] = {other.p.kP2, other.cg, other.c0};
        for (int s = 1; s < other.sections; ++s)
            more[sections++ - 1] = other.more[s - 1];
        return true;
    }

    void prepareQuadric() noexcept {
        cg = p.kPg / (2.0 * p.kP2);
        c0 = p.kP / (2.0 * p.kP2);
        two_kP2 = 2.0 * p.kP2;
    }

    /// Currents into the tube and their derivatives w.r.t. the port voltages.
    /// `ip` flows plate->cathode and answers to the INTERNAL grid through that
    /// port's voltage, via `q`.
    struct Currents {
        double ip = 0.0;
        double dvgk = 0.0;  // dIp/dVgk_int
        double dvpk = 0.0;  // dIp/dVpk
    };

    double gridCurrent(double vgk, double& slope) const noexcept {
        double ig = 0.0;
        slope = 0.0;
        if (!gridConducts || vgk <= kGridLines[0].on)
            return 0.0;
        for (const GridLine& l : kGridLines)
            if (gridConducts && vgk - l.on > l.r * ig) {
                ig = (vgk - l.on) / l.r;
                slope = 1.0 / l.r;
            }
        slope *= sections;
        return ig * sections;
    }

    /// Beyond the forward grid conduction threshold `kGridLines[0].on` (-0.0745 V),
    /// the grid conducts with steep piecewise-linear conductance.
    /// The Newton solver taking raw steps from cutoff overshoots the knee by volts,
    /// triggering massive current oscillations between cutoff and forward saturation.
    /// This limiter compresses forward steps logarithmically (like SPICE pnjlim),
    /// ensuring the iterate stays near the conduction knee so subsequent Newton iterations
    /// receive accurate Jacobian slopes without oscillating.
    double limitGrid(double vold, double vnew, bool& limited) const noexcept {
        if (!gridConducts)
            return vnew;
        constexpr double on0 = kGridLines[0].on;
        constexpr double vt = 0.05;
        if (vold <= on0) {
            // Crossing into forward conduction from cutoff:
            // Damp large positive overshoot so Newton enters the conducting knee smoothly.
            if (vnew > on0 && (vnew - on0) > 2.0 * vt) {
                limited = true;
                const double arg = 1.0 + (vnew - on0) / vt;
                return on0 + vt * std::log(arg);
            }
        } else {
            // Already conducting: piecewise-linear region has finite conductance.
            // Only damp large runaway steps (> 0.5 V).
            if (vnew > vold && (vnew - vold) > 0.5) {
                limited = true;
                const double arg = 1.0 + (vnew - vold) / 0.2;
                return vold + 0.2 * std::log(arg);
            }
        }
        return vnew;
    }

    Currents evaluate(double vgk, double vpk) const noexcept {
        if (vpk < 0.0)
            return {};
        return evaluateQuadric(vgk, vpk);
    }

    /// The quadric law proper, no domain test: the domain decision is the
    /// caller's, made on the solved plate voltage the way the paper does;
    /// this is what the joint Newton rows run inside a pinned state. `evaluate`
    /// above is the device-level spelling of the paper's test.
    Currents evaluateQuadric(double vgk, double vpk) const noexcept {
        Currents c;
        const double q = vpk + cg * vgk + c0;
        if (q > 0.0) {
            c.ip = p.kP2 * q * q;
            c.dvgk = p.kPg * q;
            c.dvpk = two_kP2 * q;
        }
        for (int s = 1; s < sections; ++s) {
            const Section& w = more[s - 1];
            const double h = std::max(0.0, vpk + w.cg * vgk + w.c0);
            c.ip += w.kP2 * h * h;
            c.dvpk += 2.0 * w.kP2 * h;
            c.dvgk += 2.0 * w.kP2 * w.cg * h;
        }
        return c;
    }
};

/// Build a triode from a quadric parameter set. The paper's Table 3 12AX7 is
/// the default, so a default-constructed stage is the model the closed form
/// and the benchmarks were validated against.
inline TriodeModel quadricTriode(const QuadricTriodeParams& params = kQuadric12AX7) {
    TriodeModel t;
    t.p = params;
    t.prepareQuadric();
    return t;
}

/// The D'Angelo DAFx-23 12AX7 (paper Table 3), as a drop-in `TriodeModel`.
inline TriodeModel k12ax7Quadric() {
    return quadricTriode(kQuadric12AX7);
}

/// One tube: the nonlinear part of the Tubes.lib subckt.
/// `g`/`k` are the external grid and cathode (the grid diode sits between them),
/// `gi` the internal grid behind rgi + vct, `p` the plate.
struct Tri {
    std::string g, p, k, gi;
    TriodeModel model;
    std::string name;       // device name (from LiveWDFDocument component ID)
};

struct TriodeDevice {
    static constexpr std::string_view type = "triode", cardKey = "model", defaultCard = "12AX7";
    static constexpr std::array<std::string_view, 3> pins{"grid", "plate", "cathode"};
    using Model = TriodeModel;
    using Element = Tri;
    static std::array<PortPins, 3> rootPorts(const Tri& e) { return {{{e.p, e.k}, {e.g, e.k}, {e.gi, e.k}}}; }
    static constexpr std::array swing{Swing::Plate, Swing::Grid, Swing::Grid};
    static constexpr std::string_view prefix = "V";
    static FlowPins flow(const Tri& e, const auto& isRail) { return commonFlow(e.g, {e.p}, e.k, isRail); }
    static std::array<std::string_view, 4> nodes(const Tri& e) { return {e.g, e.p, e.k, e.gi}; }
    // The plate conducts, and the internal grid too when grid current is on;
    // the external grid is passive.
    static constexpr std::array active{0, 2};
    static int activeRows(const TriodeModel& m) { return m.gridConducts ? 2 : 1; }
    using Values = QuadricTriodeParams;
    static constexpr Param<Values> params[] = {
        {"kp2", "kP2", "A/V^2", 0.0, true, &Values::kP2, true},
        {"kpg", "kPg", "A/V^2", 0.0, true, &Values::kPg, true},
        {"kp", "kP", "A/V", 0.0, true, &Values::kP, true},
    };
    static inline const auto& cards = kQuadricTriodeTable;
    static constexpr bool customCard = true;  // the picker offers Custom, whose part carries kp2/kpg/kp
    static std::optional<Model> card(std::string_view name) {
        const QuadricTriodeParams* p = quadricTriodeByName(std::string(name).c_str());
        return p ? std::optional<Model>(quadricTriode(*p)) : std::nullopt;
    }
    static Values values(const Model& m) noexcept { return m.p; }
    static Model model(const Values& v, bool) { return quadricTriode(v); }
    static bool pType(const Model&) noexcept { return false; }
    template <class Circuit, class Pins>
    static void add(Circuit& c, const Pins& pin, const Model& m, const std::string&) {
        c.addTri(pin[0], pin[1], pin[2], pin[0], m);
    }
};

}  // namespace wdf
