#pragma once

// Which capacitors and inductors ring at half the sample rate, and how much backward Euler stops them.
//
// A trapezoidal element whose local time constant tau is under half a sample flips sign every sample instead of dying
// out: its pole is (2 - x) / (2 + x) with x = T / tau. Blended towards backward Euler (the alpha transform of chowdsp's
// `CapacitorAlphaT` and ngspice's `xmu`) the pole is (1 + a - a x) / (1 + a + x), which never goes negative at
// a = 1 / (x - 1), Germain's monotone choice (DAFx 2020). tau moves when a device conducts, so it is taken at its worst:
// a capacitor against the least resistance it can see, every device on; an inductor against the most, every device
// off. The blend is fixed at load and must not follow the knobs: workers trade states with the playing engine.

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <vector>

#include "circuit/Network.h"

namespace wdf {

/// Conducting resistance of each root port in ohms, zero where none is worth counting.
inline constexpr double kOnOhms[][3] = {
    {10e3, 0, 1.1e3},  // triode: plate, grid pin, grid behind its stopper
    {25},              // diode at 1 mA
    {1e3},             // controlled resistor
    {500, 1.1e3, 10e3},  // pentode: plate, grid, screen
    {200}, {100},      // JFET, MOSFET channel
    {50, 500, 0},      // BJT saturated: collector, base
    {100, 0, 0},       // op-amp at a rail
};

/// LIVEWDF_STIFF=alpha blends the elements above as described, =be plays them in plain backward Euler; unset, all trapezoidal.
inline void blendStiffElements(Network& n, const Circuit& circuit, const RootLayout& layout, double T) {
    static const std::string_view mode = [] { const char* m = std::getenv("LIVEWDF_STIFF"); return m ? m : ""; }();
    n.blend.assign(n.eG.size(), 1.0);
    // Switch-event circuits rebuild their waves at other step lengths, on the trapezoid only.
    if ((mode != "alpha" && mode != "be") || circuit.timesSwitchEvents) return;

    size_t N = 0;
    for (size_t j = 0; j < n.eG.size(); ++j) N = std::max({N, size_t(n.epA[j] + 1), size_t(n.epB[j] + 1)});
    for (const auto& p : n.rp) N = std::max({N, size_t(p[0] + 1), size_t(p[1] + 1)});
    std::vector<double> Z(N * N, 0.0), u(N);
    for (size_t i = 0; i < N; ++i) Z[i * N + i] = 1e9;
    const auto seen = [&](int a, int b) {
        for (size_t i = 0; i < N; ++i) u[i] = (a >= 0 ? Z[i * N + size_t(a)] : 0.0) - (b >= 0 ? Z[i * N + size_t(b)] : 0.0);
        return (a >= 0 ? u[size_t(a)] : 0.0) - (b >= 0 ? u[size_t(b)] : 0.0);
    };
    const auto connect = [&](int a, int b, double g) {
        const double scale = g / (1.0 + g * seen(a, b));
        for (size_t i = 0; i < N; ++i)
            for (size_t k = 0; k < N; ++k) Z[i * N + k] -= scale * u[i] * u[k];
    };
    const auto blend = [&](int j, double x, double value) {
        if (!(x > 2.0)) return;
        const double a = mode == "be" ? 0.0 : 1.0 / (x - 1.0);
        n.blend[size_t(j)] = a;
        n.eG[size_t(j)] *= n.capOf[size_t(j)] >= 0 ? 0.5 * (1.0 + a) : 2.0 / (1.0 + a);
        if (std::getenv("LIVEWDF_STIFF_LIST")) {
            const int c = n.capOf[size_t(j)];
            std::fprintf(stderr, "STIFF %s %g x=%.3g a=%.3g\n", (c >= 0 ? circuit.cap[size_t(c)].name : circuit.ind[size_t(n.indOf[size_t(j)])].name).c_str(), value, x, a);
        }
    };

    std::vector<double> fixed(n.eG.begin(), n.eG.begin() + long(circuit.res.size()));
    const auto hold = [&](const std::string& name, double ohms) {
        for (size_t r = 0; r < fixed.size(); ++r)
            if (circuit.res[r].name == name) fixed[r] = 1.0 / ohms;
    };
    for (Pot pot : circuit.pots) {
        pot.position = 0.5;
        for (int k = 0; k < pot.segmentCount(); ++k) hold(pot.segmentName(k), pot.segments()[size_t(k)]);
    }
    for (const auto& r : circuit.varRes) hold(r.name, 0.5 * r.maxResistance);

    std::vector<int> caps, coils;
    for (int j = 0; j < int(n.eG.size()); ++j) {
        if (n.capOf[size_t(j)] >= 0) caps.push_back(j);
        else if (n.indOf[size_t(j)] >= 0) coils.push_back(j);
        else connect(n.epA[size_t(j)], n.epB[size_t(j)], size_t(j) < fixed.size() ? fixed[size_t(j)] : n.eG[size_t(j)]);
    }
    // In this short a time a larger capacitor holds its voltage, a smaller one has settled, and an inductor is open.
    std::sort(caps.begin(), caps.end(), [&](int a, int b) { return n.eG[size_t(a)] > n.eG[size_t(b)]; });
    const std::vector<double> G = n.eG, passive = Z;
    for (const auto& dev : layout.devices)
        for (int q = 0; q < dev.numPorts; ++q)
            if (const double ohms = kOnOhms[size_t(dev.kind)][q]; ohms > 0.0)
                connect(n.rp[size_t(dev.portBase + q)][0], n.rp[size_t(dev.portBase + q)][1], 1.0 / ohms);
    for (const int j : caps) {
        blend(j, 2.0 / (G[size_t(j)] * seen(n.epA[size_t(j)], n.epB[size_t(j)])), 0.5 * T * G[size_t(j)]);
        connect(n.epA[size_t(j)], n.epB[size_t(j)], G[size_t(j)]);
    }

    Z = passive;
    for (const int j : caps) connect(n.epA[size_t(j)], n.epB[size_t(j)], G[size_t(j)]);
    std::vector<char> coupled(circuit.ind.size(), 0);
    for (const auto& group : n.coupledGroups)
        for (const int k : group.indIndices) coupled[size_t(k)] = 1;
    for (const int j : coils)
        if (!coupled[size_t(n.indOf[size_t(j)])])
            blend(j, 2.0 * G[size_t(j)] * seen(n.epA[size_t(j)], n.epB[size_t(j)]), 0.5 * T / G[size_t(j)]);
}

}  // namespace wdf
