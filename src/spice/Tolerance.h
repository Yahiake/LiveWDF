#pragma once

// Deterministic per-unit component tolerance. A seed picks a stable multiplier
// within a per-part-class spread for each component value, so two builds of the
// same device differ slightly like two real units off the line, and left/right
// take different seeds for stereo decorrelation. Save/load/reroll a "unit" by
// keeping or changing `seed`. Off unless `enabled`; a disabled pass leaves every
// value untouched, so the compiled circuit and its output are bit-identical.
// Applied once at the runtime seam, before the netlist is compiled.
//
// Default spreads are the low-impact rated tolerances and a wide hFE/Idss band
// from research/component-tolerance-spread-2026-12-16.md. Per-dielectric caps
// (electrolytic ~20%) and carbon-comp resistors (~10%, aged skew) and the
// correlated JFET Idss/Vp and tube draws want part-type tags on the netlist;
// that classing is the rollout step, not this first instance.

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_set>

#include "spice/Circuit.h"

namespace wdf {

struct ComponentTolerance {
    bool enabled = false;
    std::uint64_t seed = 0;
    double resistor = 0.01;    // metal film 1%
    double capacitor = 0.05;   // film 5%
    double inductor = 0.05;
    double bjtBeta = 0.4;      // hFE spreads wide, ~2x part to part (Ge fuzz)
    double bjtIs = 0.2;
    double jfetIdss = 0.5;     // Idss batch spread is 3-5x
};

namespace tol_detail {
inline std::uint64_t mix(std::uint64_t x) noexcept {
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}
/// A stable multiplier in [1-spread, 1+spread] keyed by (seed, class, index).
inline double factor(std::uint64_t seed, std::uint64_t klass, std::size_t idx,
                     double spread) noexcept {
    const std::uint64_t h = mix(seed ^ mix((klass << 40) ^ idx));
    const double u = static_cast<double>(h >> 11) * (1.0 / 9007199254740992.0);
    return 1.0 + spread * (2.0 * u - 1.0);
}
}  // namespace tol_detail

/// Scale each tolerant component's nominal value by its deterministic
/// multiplier. A no-op when disabled.
inline void applyComponentTolerance(Circuit& c, const ComponentTolerance& t) {
    if (!t.enabled)
        return;
    using tol_detail::factor;
    const std::uint64_t s = t.seed;

    // A pot/rheostat owns derived resistors that a knob move recomputes from the
    // control's total, so scale the total and re-expand rather than the derived
    // resistor, or the tolerance would vanish on the first control change.
    std::unordered_set<std::string> derived;
    const auto setRes = [&](const std::string& name, double value) {
        for (auto& r : c.res)
            if (r.name == name) { r.value = value; derived.insert(name); return; }
    };
    for (std::size_t i = 0; i < c.pots.size(); ++i) {
        auto& p = c.pots[i];
        p.totalResistance *= factor(s, 1, i, t.resistor);
        const auto [r1, r2] = Pot::resistances(p.totalResistance, p.position, p.taper);
        setRes(p.name + "_1", r1);
        setRes(p.name + "_2", r2);
    }
    for (std::size_t i = 0; i < c.varRes.size(); ++i) {
        auto& v = c.varRes[i];
        v.maxResistance *= factor(s, 2, i, t.resistor);
        setRes(v.name, VarRes::resistance(v.maxResistance, v.position, v.taper));
    }
    for (std::size_t i = 0; i < c.res.size(); ++i)
        if (!derived.count(c.res[i].name))
            c.res[i].value *= factor(s, 3, i, t.resistor);
    for (std::size_t i = 0; i < c.cap.size(); ++i)
        c.cap[i].value *= factor(s, 4, i, t.capacitor);
    for (std::size_t i = 0; i < c.ind.size(); ++i)
        c.ind[i].value *= factor(s, 5, i, t.inductor);
    for (std::size_t i = 0; i < c.bjt.size(); ++i) {
        auto& m = c.bjt[i].model;
        m.Bf *= factor(s, 6, i, t.bjtBeta);
        m.Is *= factor(s, 7, i, t.bjtIs);
        m.prepare();
    }
    for (std::size_t i = 0; i < c.jfet.size(); ++i)
        c.jfet[i].model.p.Is0 *= factor(s, 8, i, t.jfetIdss);
}

}  // namespace wdf
