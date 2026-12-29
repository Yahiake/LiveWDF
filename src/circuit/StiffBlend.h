#pragma once

// Which capacitors and transformer windings ring at half the sample rate, and how much backward Euler stops them.
//
// A trapezoidal element whose local time constant tau is under half a sample flips sign every sample instead of dying
// out: its pole is (2 - x) / (2 + x) with x = T / tau. Blended towards backward Euler (the alpha transform of chowdsp's
// `CapacitorAlphaT` and ngspice's `xmu`) the pole is (1 + a - a x) / (1 + a + x), which never goes negative at
// a = 1 / (x - 1), Germain's monotone choice (DAFx 2020). tau moves when a device conducts, so a capacitor is taken at
// the least resistance it can see: tube plates and op-amp outputs always load the circuit, and of the parts that clip
// (grids, junctions, channels) one device conducts at a time, because push-pull halves never do together.
// A transformer's leakage is the dual, stiffest when the tubes that drive it cut off.
// Knobs count as at half, so a turned pot never changes the choice; a switch or a changed part does.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <vector>

#include "circuit/Network.h"
#include "spice/Circuit.h"

namespace wdf {

/// LIVEWDF_STIFF=alpha blends capacitors, =windings also plays ringing transformers in backward Euler; unset, all trapezoidal.
inline std::string_view stiffMode() {
    static const std::string_view mode = [] { const char* m = std::getenv("LIVEWDF_STIFF"); return m ? m : ""; }();
    return mode;
}

/// Conductance of a root device's ports when it conducts, from its own law, junctions at 1 mA; zero for an idle port.
struct Conducting {
    std::array<double, 3> g{};
    bool always = false;  // the first port loads the circuit whether or not the device clips
};

inline Conducting conducting(const Compiled& comp, const RootDeviceLayout& dev) {
    constexpr double amps = 1e-3;
    const auto i = static_cast<size_t>(dev.compIndex);
    switch (dev.kind) {
    case RootKind::Triode: {
        const auto& m = comp.of<TriodeDevice>()[i].model;
        return {{m.evaluateQuadric(0.0, 100.0).dvpk, 0.0, m.gridConducts ? 1.0 / m.kGridLines[2].r : 0.0}, true};
    }
    case RootKind::Diode: {
        const auto& m = comp.of<DiodeDevice>()[i].model;
        double current = 0.0, slope = 0.0;
        if (m.perveance > 0.0) m.eval(std::pow(amps / m.perveance, 2.0 / 3.0), current, slope);
        else slope = 1.0 / (m.rs + m.nvt / amps);
        return {{slope}};
    }
    case RootKind::ControlledRes: return {{1.0 / comp.of<ControlledResDevice>()[i].model}, true};
    case RootKind::Pentode: {
        const auto& m = comp.of<PentodeDevice>()[i].model;
        const auto c = m.eval(0.0, 250.0, 50.0);
        return {{std::max(c.dip_dvpk, 0.0), amps / (m.useReefman ? m.reefman.grid_vt : m.koren.grid_vt), 0.0}, true};
    }
    case RootKind::Jfet: {
        const auto& m = comp.of<JfetDevice>()[i].model;
        return {{m.evaluate(0.0, 0.0).did_ds}};
    }
    case RootKind::Mosfet: {
        const auto& m = comp.of<MosfetDevice>()[i].model;
        return {{std::sqrt(2.0 * amps * m.p.K)}};
    }
    case RootKind::Bjt: {
        const auto& m = comp.of<BjtDevice>()[i].model;
        return {{amps / m.nfVt, amps / (m.Bf * m.nfVt)}};
    }
    case RootKind::OpAmp: return {{1.0 / std::max(comp.of<OpAmpDevice>()[i].model.outputImpedance, 1.0)}, true};
    }
    return {};
}

/// Sets `n.blend` and the reactive conductances to match. Runs with every rebuild of the transfer, never on its own.
inline void blendStiffElements(Network& n, const Circuit& circuit, const Compiled& comp, const RootLayout& layout, double T) {
    const auto P = n.eG.size();
    const bool fresh = n.blend.size() != P;
    if (fresh) n.blend.assign(P, 1.0);
    // Switch-event circuits rebuild their waves at other step lengths, on the trapezoid only.
    if ((stiffMode() != "alpha" && stiffMode() != "windings") || circuit.timesSwitchEvents) return;

    size_t N = 0;
    for (size_t j = 0; j < P; ++j) N = std::max({N, size_t(n.epA[j] + 1), size_t(n.epB[j] + 1)});
    for (const auto& p : n.rp) N = std::max({N, size_t(p[0] + 1), size_t(p[1] + 1)});
    std::vector<double> Z(N * N, 0.0), u(N);
    for (size_t i = 0; i < N; ++i) Z[i * N + i] = 1e9;
    using Pair = std::array<int, 2>;
    const auto at = [&](int r, int c) { return r < 0 || c < 0 ? 0.0 : Z[size_t(r) * N + size_t(c)]; };
    const auto between = [&](Pair p, Pair q) { return at(p[0], q[0]) - at(p[0], q[1]) - at(p[1], q[0]) + at(p[1], q[1]); };
    const auto connect = [&](Pair p, double g) {
        for (size_t i = 0; i < N; ++i) u[i] = at(int(i), p[0]) - at(int(i), p[1]);
        const double scale = g / (1.0 + g * between(p, p));
        for (size_t i = 0; i < N; ++i)
            for (size_t k = 0; k < N; ++k) Z[i * N + k] -= scale * u[i] * u[k];
    };
    const auto ends = [&](int j) { return Pair{n.epA[size_t(j)], n.epB[size_t(j)]}; };

    std::vector<double> held(n.eG.begin(), n.eG.begin() + std::ptrdiff_t(circuit.res.size()));
    const auto hold = [&](const std::string& name, double ohms) {
        for (size_t r = 0; r < held.size(); ++r)
            if (circuit.res[r].name == name) held[r] = 1.0 / ohms;
    };
    for (Pot pot : circuit.pots) {
        pot.position = 0.5;
        for (int k = 0; k < pot.segmentCount(); ++k) hold(pot.segmentName(k), pot.segments()[size_t(k)]);
    }
    for (const auto& r : circuit.varRes) hold(r.name, 0.5 * r.maxResistance);

    std::vector<int> caps;
    const auto trapezoid = [&](int j) { return 2.0 * comp.cap[size_t(n.capOf[size_t(j)])].second / T; };
    for (int j = 0; j < int(P); ++j) {
        if (n.capOf[size_t(j)] >= 0) caps.push_back(j);
        else if (n.indOf[size_t(j)] < 0) connect(ends(j), size_t(j) < held.size() ? held[size_t(j)] : n.eG[size_t(j)]);
    }
    std::sort(caps.begin(), caps.end(), [&](int a, int b) { return trapezoid(a) > trapezoid(b); });
    const std::vector<double> passive = Z;

    std::vector<Conducting> on;
    for (const auto& dev : layout.devices) {
        on.push_back(conducting(comp, dev));
        if (on.back().always && on.back().g[0] > 0.0) connect(n.rp[size_t(dev.portBase)], on.back().g[0]);
    }
    // In this short a time a larger capacitor holds its voltage, a smaller one has settled, and an inductor is open.
    for (const int j : caps) {
        const Pair c = ends(j);
        const double alone = between(c, c);
        double least = alone;
        for (size_t d = 0; d < on.size(); ++d) {
            // Its clipping ports in turn, the later ones seen through the earlier.
            const int base = layout.devices[d].portBase, first = on[d].always ? 1 : 0;
            double seen = alone, cross = 0.0, before = 0.0;
            Pair last{-1, -1};
            for (int q = first; q < layout.devices[d].numPorts; ++q) {
                if (!(on[d].g[size_t(q)] > 0.0)) continue;
                const Pair p = n.rp[size_t(base + q)];
                double toCap = between(c, p), own = between(p, p);
                if (before > 0.0) {
                    const double shared = between(last, p);
                    toCap -= cross * shared / before;
                    own -= shared * shared / before;
                }
                const double loaded = own + 1.0 / on[d].g[size_t(q)];
                seen -= toCap * toCap / loaded;
                if (before == 0.0) last = p, cross = toCap, before = loaded;
            }
            least = std::min(least, seen);
        }
        const double x = 2.0 / (trapezoid(j) * std::max(least, 1e-6)), a = x > 2.0 ? 1.0 / (x - 1.0) : 1.0;
        n.blend[size_t(j)] = a;
        n.eG[size_t(j)] = trapezoid(j) * 0.5 * (1.0 + a);
        if (a < 1.0 && std::getenv("LIVEWDF_STIFF_LIST"))
            std::fprintf(stderr, "STIFF %s %g x=%.3g a=%.3g\n", circuit.cap[size_t(n.capOf[size_t(j)])].name.c_str(), comp.cap[size_t(n.capOf[size_t(j)])].second, x, a);
        connect(c, trapezoid(j));
    }
    if (stiffMode() != "windings") return;

    Z = passive;
    for (const int j : caps) connect(ends(j), trapezoid(j));
    const size_t firstCoil = circuit.res.size() + circuit.cap.size();
    for (auto& group : n.coupledGroups) {
        const size_t W = group.indIndices.size();
        const auto port = [&](size_t w) { return firstCoil + size_t(group.indIndices[w]); };
        // Wholly backward Euler or wholly trapezoidal, so taking the choice back is exact.
        const auto scale = [&](double g, double r) {
            for (size_t w = 0; w < W; ++w) {
                n.eG[port(w)] *= g;
                n.blend[port(w)] = g > 1.0 ? 0.0 : 1.0;
                for (auto& pair : n.mutualPairs) if (size_t(pair.pi) == port(w)) pair.g *= g;
                for (double& ohms : group.R[w]) ohms *= r;
            }
        };
        if (n.blend[port(0)] == 0.0) scale(0.5, 2.0);
        std::vector<double> G(W * W, 0.0), v(W, 1.0), next(W);
        for (size_t w = 0; w < W; ++w) {
            G[w * W + w] = n.eG[port(w)], v[w] += 0.1 * double(w);
            for (const auto& pair : n.mutualPairs)
                for (size_t k = 0; k < W; ++k)
                    if (size_t(pair.pi) == port(w) && size_t(pair.pj) == port(k)) G[w * W + k] = pair.g;
        }
        double x = 0.0;  // the stiffest T R / L of the group, by power iteration
        for (int pass = 0; pass < 50; ++pass) {
            std::fill(next.begin(), next.end(), 0.0);
            for (size_t r = 0; r < W; ++r)
                for (size_t k = 0; k < W; ++k)
                    for (size_t c = 0; c < W; ++c) next[r] += 2.0 * G[r * W + k] * between(ends(int(port(k))), ends(int(port(c)))) * v[c];
            x = 0.0;
            for (const double value : next) x = std::max(x, std::abs(value));
            if (!(x > 0.0)) break;
            for (size_t w = 0; w < W; ++w) v[w] = next[w] / x;
        }
        if (!(x > 2.0)) continue;
        scale(2.0, 0.5);
        if (std::getenv("LIVEWDF_STIFF_LIST"))
            std::fprintf(stderr, "STIFF %s 0 x=%.3g a=0\n", circuit.ind[size_t(group.indIndices[0])].name.c_str(), x);
    }
}

}  // namespace wdf
