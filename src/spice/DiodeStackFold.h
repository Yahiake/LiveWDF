#pragma once

// Diodes in series through a node that carries nothing else but their own leak resistors fold into one
// two-terminal law. Such a midpoint is held only by megohms, so the root solve sees a nearly floating
// node between two exponentials and spends many Newton steps placing it; the folded law places it
// exactly, once, while its table is built. The loaded-junction Preview's LoadedDiodeString does the
// same for a two-diode string; this is the general netlist form, so every solver gets it.
// A drawing may leak the midpoint to a third node instead, usually the bias. From 100 megohms up that leak
// carries tens of nanoamps, all out of the end the midpoint follows, and the fold leaves it out: a clipper of
// two opposed zeners is then one monotone law (Werner, Nangia, Smith and Abel, DAFx 2015).

#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <set>

#include "spice/Circuit.h"

namespace wdf {
namespace detail {

struct StackLaw {
    enum class Kind { Diode, Res, Mirror, Parallel, Series } kind = Kind::Diode;
    DiodeModel diode;
    double conductance = 0.0;
    std::vector<StackLaw> parts;
    mutable double share = 0.5;

    void eval(double v, double& i, double& di) const {
        switch (kind) {
        case Kind::Diode: diode.eval(v, i, di); return;
        case Kind::Res: i = conductance * v; di = conductance; return;
        case Kind::Mirror: parts[0].eval(-v, i, di); i = -i; return;
        case Kind::Parallel:
            i = di = 0.0;
            for (const auto& part : parts) {
                double pi = 0.0, pd = 0.0;
                part.eval(v, pi, pd);
                i += pi;
                di += pd;
            }
            return;
        case Kind::Series: {
            // Both currents rise with their own voltage, so the midpoint that balances them lies in [0, v].
            // The table walks v in small steps, so the last split starts the next solve.
            double lo = std::min(0.0, v), hi = std::max(0.0, v), u = share * v, ia = 0, ga = 0, ib = 0, gb = 0;
            for (int n = 0; n < 100; ++n) {
                parts[0].eval(u, ia, ga);
                parts[1].eval(v - u, ib, gb);
                (ia > ib ? hi : lo) = u;
                double next = ga + gb > 0.0 ? u - (ia - ib) / (ga + gb) : 0.5 * (lo + hi);
                if (!(next > lo && next < hi)) next = 0.5 * (lo + hi);
                if (std::abs(next - u) <= 1e-14 * (1.0 + std::abs(v))) break;
                u = next;
            }
            if (v != 0.0) share = u / v;
            i = ia;
            di = ga + gb > 0.0 ? ga * gb / (ga + gb) : 0.0;
            return;
        }
        }
    }

    double nvt() const {
        double least = kind == Kind::Diode ? diode.nvt : 1.0;
        for (const auto& part : parts) least = std::min(least, part.nvt());
        return least;
    }
};

inline void describe(const StackLaw& law, std::string& key) {
    char text[200];
    const auto& d = law.diode;
    std::snprintf(text, sizeof text, "%d %a %a %a %a %a %a %a(", static_cast<int>(law.kind), law.conductance, d.isat, d.n,
                  d.rs, d.rp, d.bv, d.ibv);
    key += text;
    for (const auto& part : law.parts) describe(part, key);
    key += ')';
}

inline std::shared_ptr<const DiodeStack> tabulate(const StackLaw& law) {
    // Every engine, live-transfer snapshot and plugin instance of a circuit folds it again, and a table takes
    // millions of diode evaluations, so the process keeps each one. Engines hold their own, so starting over
    // after 256 laws only bounds what an editing session leaves behind.
    static std::mutex lock;
    static std::map<std::string, std::shared_ptr<const DiodeStack>> tables;
    std::string key;
    describe(law, key);
    std::lock_guard guard(lock);
    if (const auto known = tables.find(key); known != tables.end()) return known->second;
    // Up to an ampere each way, past which no circuit plays; the table continues on its end tangents.
    auto extent = [&](double sign) {
        double v = 0.25, i = 0.0, di;
        while (std::abs(i) < 1.0 && v < 64.0) {
            v *= 1.125;
            law.eval(sign * v, i, di);
        }
        return v;
    };
    auto stack = std::make_shared<DiodeStack>();
    stack->nvt = law.nvt();
    stack->step = stack->nvt / 32.0;
    const int below = static_cast<int>(std::ceil(extent(-1.0) / stack->step));
    const int points = below + static_cast<int>(std::ceil(extent(1.0) / stack->step)) + 1;
    stack->lo = -below * stack->step;
    stack->current.resize(points);
    stack->slope.resize(points);
    for (int k = 0; k < points; ++k)
        law.eval(stack->lo + k * stack->step, stack->current[k], stack->slope[k]);
    if (tables.size() >= 256) tables.clear();
    tables[key] = stack;
    return stack;
}

} // namespace detail

inline bool foldsLeakyPairs() {
    static const bool on = [] { const char* set = std::getenv("LIVEWDF_FOLD_LEAKY_PAIRS"); return !set || *set != '0'; }();
    return on;
}

inline Circuit foldDiodeStacks(Circuit c) {
    using detail::StackLaw;
    struct Element {
        std::string a, b;
        StackLaw law;
        bool nonlinear;
        std::vector<int> diodes, resistors;
        std::string name;
        bool alive = true;
    };
    std::vector<Element> elements;
    for (int k = 0; k < static_cast<int>(c.diode.size()); ++k)
        if (const auto& d = c.diode[k]; d.model.perveance == 0.0 && !d.model.stack)
            elements.push_back({d.a, d.b, {StackLaw::Kind::Diode, d.model, 0.0, {}}, true, {k}, {}, d.name});
    std::set<std::string> live;
    for (const auto& pot : c.pots)
        for (int k = 0; k < pot.segmentCount(); ++k) live.insert(pot.segmentName(k));
    for (const auto& vr : c.varRes) live.insert(vr.name);
    // A leak is a megohm or more; a gigaohm is an open switch throw, which the switch can close.
    for (int k = 0; k < static_cast<int>(c.res.size()); ++k)
        if (const auto& r = c.res[k]; r.value >= 1e6 && r.value < kOpenThrowOhms && !live.contains(r.name))
            elements.push_back({r.a, r.b, {StackLaw::Kind::Res, {}, 1.0 / r.value, {}}, false, {}, {k}, r.name});

    std::map<std::string, int> pins;
    c.visitStampedNodes([&](const std::string& n) { ++pins[n]; });
    for (const auto& [alias, node] : c.nodeAliases) pins[alias] = pins[node] = -1;
    pins[kGroundName] = -1;

    auto oriented = [](const Element& e, const std::string& from) {
        return e.a == from ? e.law : StackLaw{StackLaw::Kind::Mirror, {}, 0.0, {e.law}};
    };
    auto side = [&](const std::vector<int>& group, const std::string& from) {
        if (group.size() == 1) return oriented(elements[group[0]], from);
        StackLaw parallel{StackLaw::Kind::Parallel, {}, 0.0, {}};
        for (int e : group) parallel.parts.push_back(oriented(elements[e], from));
        return parallel;
    };
    bool folded = false;
    for (bool changed = true; changed;) {
        changed = false;
        for (auto& [node, count] : pins) {
            std::map<std::string, std::vector<int>> across;
            int touching = 0;
            for (int e = 0; e < static_cast<int>(elements.size()); ++e)
                if (elements[e].alive && (elements[e].a == node) != (elements[e].b == node)) {
                    across[elements[e].a == node ? elements[e].b : elements[e].a].push_back(e);
                    ++touching;
                }
            const auto nonlinear = [&](const auto& group) {
                return std::ranges::any_of(group.second, [&](int e) { return elements[e].nonlinear; });
            };
            std::vector<int> leaks;
            if (across.size() > 2 && foldsLeakyPairs())
                std::erase_if(across, [&](const auto& group) {
                    const bool leak = std::ranges::all_of(group.second, [&](int e) {
                        return !elements[e].nonlinear && elements[e].law.conductance <= 1e-8;
                    });
                    if (leak) leaks.insert(leaks.end(), group.second.begin(), group.second.end());
                    return leak;
                });
            if (count != touching || across.size() != 2 || !std::ranges::all_of(across, nonlinear))
                continue;
            const auto& [p, before] = *across.begin();
            const auto& [q, after] = *across.rbegin();
            Element stack{p, q, {StackLaw::Kind::Series, {}, 0.0, {side(before, p), side(after, node)}}, true, {}, {}, {}};
            for (const auto* group : {&before, &after})
                for (int e : *group) {
                    auto& part = elements[e];
                    part.alive = false;
                    stack.diodes.insert(stack.diodes.end(), part.diodes.begin(), part.diodes.end());
                    stack.resistors.insert(stack.resistors.end(), part.resistors.begin(), part.resistors.end());
                    stack.name += (stack.name.empty() ? "" : "+") + part.name;
                }
            for (int e : leaks) {
                elements[e].alive = false;
                stack.resistors.insert(stack.resistors.end(), elements[e].resistors.begin(), elements[e].resistors.end());
                --pins[elements[e].a == node ? elements[e].b : elements[e].a];
            }
            pins[p] -= static_cast<int>(before.size()) - 1;
            pins[q] -= static_cast<int>(after.size()) - 1;
            count = -1;
            elements.push_back(std::move(stack));
            changed = folded = true;
        }
    }
    if (!folded) return c;

    std::vector<bool> diodeGone(c.diode.size()), resGone(c.res.size());
    std::vector<Diode> diodes, stacks;
    std::vector<Res> res;
    for (const auto& e : elements)
        if (e.alive && e.law.kind == StackLaw::Kind::Series) {
            for (int k : e.diodes) diodeGone[k] = true;
            for (int k : e.resistors) resGone[k] = true;
            stacks.push_back({e.a, e.b, DiodeModel::folded(detail::tabulate(e.law)), e.name});
        }
    for (size_t k = 0; k < c.diode.size(); ++k)
        if (!diodeGone[k]) diodes.push_back(std::move(c.diode[k]));
    for (size_t k = 0; k < c.res.size(); ++k)
        if (!resGone[k]) res.push_back(std::move(c.res[k]));
    diodes.insert(diodes.end(), stacks.begin(), stacks.end());
    c.diode = std::move(diodes);
    c.res = std::move(res);
    return c;
}

} // namespace wdf
