#pragma once

// What a power amp does to the preamp that drives it, for a preamp solved without it.
//
// The power amp's own circuit goes on the preamp's output, with every device replaced by its slope at rest and every
// supply held at zero volts, so it loads the preamp at each frequency as the real one does (the phase inverter's
// bootstrapped grid leak, its Miller capacitance, the feedback around it) without a nonlinear port of its own. The
// controls keep their names, so presence and feedback knobs move the load too.

#include "wdf/Engine.h"

#include <climits>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace wdf {

class RestingEngine : Engine {
public:
    using Engine::Engine;
    struct Slope { std::string a, b, controlA, controlB; double siemens; };

    double volts(const std::string& node) const {
        const int n = nodeIndex(node);
        return n < 0 ? 0.0 : node_[size_t(n)];
    }

    /// The current from `a` to `b` per volt from `controlA` to `controlB`, a port's own slope before its controlled ones.
    std::vector<std::vector<Slope>> slopes(const std::string& ground) {
        std::vector<double> i, J;
        for (int n = 0; n < 64; ++n)
            step(dcValues());
        currents(vv_, i, J);
        const auto name = [&](int node) { return node < 0 ? ground : nodeNames()[size_t(node)]; };
        std::vector<std::vector<Slope>> rows;
        for (int r = 0; r < K_; ++r) {
            const auto add = [&](int c) {
                rows.back().push_back({name(net_.rp[size_t(r)][0]), name(net_.rp[size_t(r)][1]),
                                       name(net_.rp[size_t(c)][0]), name(net_.rp[size_t(c)][1]), J[size_t(r) * K_ + c]});
            };
            rows.emplace_back();
            add(r);
            for (int c = 0; c < K_; ++c)
                if (c != r && std::abs(J[size_t(r) * K_ + c]) > 1e-12)
                    add(c);
        }
        return rows;
    }
};

/// Loads `tap` in `c` with the power amp `power` driven at `input`, in place of the resistors `standIns`. False, leaving
/// `c` alone, for a power amp with parts whose slope at rest is not all they do (op-amps, light-dependent and clocked parts).
inline bool addInputLoad(Circuit& c, const std::string& tap, const Circuit& power, const std::string& input, const std::vector<std::string>& standIns,
                         double fs, bool gridCurrent) {
    const auto source = std::ranges::find(power.src, input, &Src::name);
    if (source == power.src.end() || !power.opamp.empty() || !power.ctrlRes.empty() || !power.bucketBrigades.empty() || !power.rmsDetectors.empty())
        return false;
    const auto ground = source->b;
    std::map<std::string, std::string> joined;
    const auto root = [&](std::string n) {
        while (joined.contains(n))
            n = joined[n];
        return n;
    };
    for (const auto& s : power.src)
        if (&s != &*source)
            if (auto a = root(s.a), b = root(s.b); a != b)
                a == ground || (a == source->a && b != ground) ? joined[b] = a : joined[a] = b;
    // The hand-off's DC block (makePowerAmpDocument) stands for the preamp's own coupling capacitor.
    for (const auto& x : power.cap)
        if (x.value >= 1e-3 && (x.a == source->a || x.b == source->a))
            joined[x.a == source->a ? x.b : x.a] = source->a;
    const auto node = [&](const std::string& n) {
        const auto r = root(n);
        return r == ground ? r : r == source->a ? tap : "$load " + r;
    };

    // The power cut also keeps the preamp parts its supply runs through.
    const auto shared = [](const auto& own, const std::string& name) {
        return !name.empty() && std::ranges::any_of(own, [&](const auto& x) { return x.name == name; });
    };
    Circuit load;
    for (auto r : power.res) if (!shared(c.res, r.name)) load.res.push_back((r.a = node(r.a), r.b = node(r.b), r));
    for (const auto& x : power.cap) if (!shared(c.cap, x.name)) load.addCap(node(x.a), node(x.b), x.value, "$load " + x.name);
    for (const auto& l : power.ind) if (!shared(c.ind, l.name)) load.addInd(node(l.a), node(l.b), l.value, "$load " + l.name);
    for (const auto& e : power.vcvs) load.addVCVS(node(e.outA), node(e.outB), node(e.inA), node(e.inB), e.gain, e.ro, "$load " + e.name);
    RestingEngine resting(power, fs, gridCurrent);
    for (const auto& row : resting.slopes(ground)) {
        const auto a = node(row[0].a), b = node(row[0].b);
        const auto siemens = std::max(row[0].siemens, 1e-9);
        if (row.size() == 1 && row[0].siemens > 1e-9)
            load.addRes(a, b, 1. / siemens);
        for (size_t k = 1; k < row.size(); ++k) {
            const double ohms = double(row.size() - 1) / siemens;
            load.addVCVS(a, b, node(row[k].controlA), node(row[k].controlB), -row[k].siemens * ohms, ohms,
                         "$load slope " + std::to_string(load.vcvs.size()));
        }
    }

    // The tube the tap drives draws grid current once its grid passes its cathode: the port that clips a hard-driven preamp.
    std::map<std::string, int> hops{{tap, 0}};
    for (std::vector<std::string> ring{tap}; !ring.empty();) {
        std::vector<std::string> next;
        const auto walk = [&](const auto& x) {
            for (const auto& [from, to] : {std::pair{x.a, x.b}, std::pair{x.b, x.a}})
                if (to != ground && std::ranges::find(ring, from) != ring.end() && hops.try_emplace(to, hops[from] + 1).second)
                    next.push_back(to);
        };
        std::ranges::for_each(load.res, walk), std::ranges::for_each(load.cap, walk);
        ring = std::move(next);
    }
    const auto away = [&](const Tri& t) { return hops.contains(node(t.g)) ? hops[node(t.g)] : INT_MAX; };
    int nearest = INT_MAX;
    for (const auto& t : power.tri)
        nearest = std::min(nearest, away(t));
    const char* mode = std::getenv("LIVEWDF_KNEE");
    if (mode && *mode)
        for (auto t : power.tri)
            if (nearest < INT_MAX && away(t) == nearest) {
                const double offset = resting.volts(t.k) - resting.volts(t.g);
                const std::string knee = "$load knee " + std::to_string(load.tri.size());
                std::string base = node(t.k);
                double at = offset;
                if (std::atof(mode) > 0.) base = ground, at = offset * std::atof(mode);
                load.addSrc(knee, base, at, 0., {}, knee);
                std::fprintf(stderr, "knee %s offset %.3f at %.3f hops %d\n", t.g.c_str(), offset, at, nearest);
                load.addTri(node(t.g), knee, knee, node(t.gi), t.model);
            }

    // Only what the tap reaches loads it; the supply, all ground now, falls away.
    std::set<std::string> reached{tap};
    const auto spread = [&](const std::vector<std::string>& pins) {
        if (std::ranges::any_of(pins, [&](const auto& n) { return reached.contains(n); }))
            for (const auto& n : pins)
                if (n != ground)
                    reached.insert(n);
    };
    std::vector<std::vector<std::string>> parts;
    for (const auto& r : load.res) parts.push_back({r.a, r.b});
    for (const auto& x : load.cap) parts.push_back({x.a, x.b});
    for (const auto& l : load.ind) parts.push_back({l.a, l.b});
    for (const auto& e : load.vcvs) parts.push_back({e.outA, e.outB, e.inA, e.inB});
    for (const auto& m : power.mutual) {
        auto& pins = parts.emplace_back();
        for (const auto& l : power.ind)
            if (std::ranges::find(m.indNames, l.name) != m.indNames.end())
                pins.insert(pins.end(), {node(l.a), node(l.b)});
    }
    for (size_t before = 0; before != reached.size();) {
        before = reached.size();
        for (const auto& pins : parts)
            spread(pins);
    }
    const auto idle = [&](const auto& x) { return x.a == x.b || (!reached.contains(x.a) && !reached.contains(x.b)); };
    std::erase_if(load.res, idle);
    std::erase_if(load.cap, idle);
    std::set<std::string> coupled;
    for (auto m : power.mutual) {
        for (auto& l : m.indNames)
            l = "$load " + l;
        if (std::ranges::any_of(load.ind, [&](const auto& l) { return std::ranges::find(m.indNames, l.name) != m.indNames.end() && !idle(l); })) {
            coupled.insert(m.indNames.begin(), m.indNames.end());
            m.name = "$load " + m.name;
            c.mutual.push_back(std::move(m));
        }
    }
    std::erase_if(load.ind, [&](const auto& l) { return !coupled.contains(l.name) && idle(l); });
    std::erase_if(load.vcvs, [&](const auto& e) { return e.outA == e.outB || (!reached.contains(e.outA) && !reached.contains(e.outB)); });
    const auto kept = [&](const std::string& name) { return std::ranges::find(load.res, name, &Res::name) != load.res.end(); };
    for (auto p : power.pots)
        if (kept(p.name + "_1") || kept(p.name + "_2"))
            c.pots.push_back((p.n1 = node(p.n1), p.wiper = node(p.wiper), p.n2 = node(p.n2), p.tap = p.tap.empty() ? p.tap : node(p.tap), p));
    for (auto r : power.varRes)
        if (kept(r.name))
            c.varRes.push_back((r.a = node(r.a), r.b = node(r.b), r));
    std::erase_if(c.res, [&](const auto& r) { return std::ranges::find(standIns, r.name) != standIns.end(); });
    const auto append = [](auto& to, auto& from) { to.insert(to.end(), from.begin(), from.end()); };
    append(c.res, load.res), append(c.cap, load.cap), append(c.ind, load.ind), append(c.vcvs, load.vcvs);
    append(c.tri, load.tri), append(c.src, load.src);
    return true;
}

} // namespace wdf
