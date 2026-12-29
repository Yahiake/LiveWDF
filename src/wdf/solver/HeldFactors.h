#pragma once

#include "wdf/DenseSolve.h"
#include "wdf/RuntimeKernels.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace wdf::solver {

/// The reduced system's factors, kept while no device's slope moved by more than `keep` (chord steps, Shamanskii 1967).
/// The step then uses the slopes the factors came from, so its currents and voltages still satisfy the network exactly.
struct HeldFactors {
    double keep = -1.;       ///< relative slope change the factors survive; negative: factor every step
    bool plain = false;      ///< no pivot search, checked, with the pivoting factors as the way out
    bool packed = false;     ///< products with Z through the packed vector kernel
    bool held = false, reused = false, pivoted = false;
    std::vector<double> Z, J, lu;
    std::vector<double> columns;  ///< the network's answer to a unit current at a pentode's grid, by component
    unsigned answered = 0;        ///< the components `columns` is right for
    std::vector<int> pivots;
    detail::TransferMap map;
    long long factored = 0, kept = 0, unpivotable = 0;

    void network(const std::vector<double>& z, const std::vector<int>& active, int K) {
        if (z == Z)
            return;
        Z = z, held = false;
        if (!packed)
            return;
        std::vector<double> rows(z.size());
        for (int c : active)
            for (int r = 0; r < K; ++r)
                rows[static_cast<size_t>(r) * K + c] = z[static_cast<size_t>(r) * K + c];
        map = detail::TransferMap(rows, K);
    }
    template<class Devices>
    bool fits(const Devices& devices, std::vector<double>& slopes, int K) noexcept {
        if (!held || keep < 0.)
            return false;
        const auto each = [&](auto&& f) {
            for (const auto& dev : devices)
                for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                    for (int c = dev.portBase; c < dev.portBase + dev.numPorts; ++c)
                        if (!f(static_cast<size_t>(r) * K + c, Z[static_cast<size_t>(r) * K + r]))
                            return false;
            return true;
        };
        return each([&](size_t at, double z) { return std::abs(slopes[at] - J[at]) * z <= keep * (std::abs(J[at]) * z + 1.); }) &&
               each([&](size_t at, double) { return slopes[at] = J[at], true; });
    }
    void solve(double* rhs, int n) const noexcept {
        if (pivoted)
            detail::solveLUData(lu.data(), pivots.data(), rhs, n);
        else
            detail::solvePlainData(lu.data(), rhs, n);
    }
};

} // namespace wdf::solver
