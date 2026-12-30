#pragma once

#include "wdf/DenseSolve.h"
#include "wdf/DenseTopology.h"
#include "wdf/RuntimeKernels.h"

#include <numeric>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <type_traits>
#include <utility>
#include <vector>

namespace wdf::solver {

/// The reduced system's factors, kept while no device's slope moved by more than `keep` (chord steps, Shamanskii 1967).
/// The step then uses the slopes the factors came from, so its currents and voltages still satisfy the network exactly.
struct HeldFactors {
    double keep = -1.;       ///< relative slope change the factors survive; negative: factor every step
    bool plain = false;      ///< no pivot search, checked, with the pivoting factors as the way out
    bool packed = false;     ///< products with Z through the packed vector kernel
    bool held = false, reused = false, pivoted = false;
    std::vector<double> Z, lu, rows;
    std::vector<double> J, limit;  ///< by device, its ports' block row by row
    std::vector<double> own;       ///< by port, `keep` of the unit its own load adds
    std::vector<double> columns;  ///< the network's answer to a unit current at a pentode's grid, by component
    unsigned answered = 0;        ///< the components `columns` is right for
    std::vector<double> answers;  ///< the reduced system's answer to a unit at each row
    std::vector<char> asked;      ///< the rows `answers` is right for
    std::vector<int> pivots;
    static constexpr int kSides = 4;
    int sides = 0;                ///< the changes of side since the matrix was factored
    std::vector<double> updates;  ///< of each, the answer to a unit at its row and the row's change over the pivot
    std::array<long long, 2> known{-1, -1};
    detail::TransferMap map;
    int ports = 0, active = 0, pentodes = 0;  ///< what `reserve` made room for
    long long factored = 0, kept = 0, unpivotable = 0;
    mutable long long solves = 0;  ///< right-hand sides sent through the factors

    HeldFactors() = default;
    /// A copied engine factors anew, in room of its own: a vector's copy drops what it had reserved.
    HeldFactors(const HeldFactors& other) : keep(other.keep), plain(other.plain), packed(other.packed) { reserve(other.ports, other.active, other.pentodes); }
    HeldFactors(HeldFactors&&) = default;
    HeldFactors& operator=(HeldFactors&&) = default;
    HeldFactors& operator=(const HeldFactors& other) { return *this = HeldFactors(other); }

    /// A `stamp` other than -1 names the matrix: the same one again needs no comparison.
    void network(const std::vector<double>& z, const std::vector<int>& active, int K, std::array<long long, 2> stamp) {
        if (std::exchange(known, stamp) == stamp && stamp[0] >= 0)
            return;
        if (z.size() == Z.size() && !std::memcmp(z.data(), Z.data(), z.size() * sizeof(double)))
            return;
        Z = z, held = false;
        J.resize(3 * static_cast<size_t>(K)), limit.resize(J.size()), own.resize(static_cast<size_t>(K));
        for (size_t r = 0; r < own.size(); ++r)
            own[r] = keep / std::abs(z[r * (own.size() + 1)]);
        if (!packed)
            return;
        rows.assign(z.size(), 0.);
        for (int c : active)
            for (int r = 0; r < K; ++r)
                rows[static_cast<size_t>(r) * K + c] = z[static_cast<size_t>(r) * K + c];
        map.assign(rows, K);
    }
    void reserve(int rootPorts, int rows_, int tubes) {
        ports = rootPorts, active = rows_, pentodes = tubes;
        const size_t K = static_cast<size_t>(ports), n = static_cast<size_t>(active);
        Z.reserve(K * K), rows.reserve(K * K), J.reserve(3 * K), limit.reserve(3 * K), own.reserve(K);
        lu.reserve(static_cast<size_t>(detail::plainFactorsSize(active))), pivots.reserve(n), columns.reserve(static_cast<size_t>(pentodes) * K);
        answers.reserve(n * n), asked.reserve(n), updates.reserve(2 * kSides * n);
        map.reserve(ports);
    }
    /// Runs `f` with each device and its port count as a constant.
    static void each(const std::vector<RootDevice>& devices, auto&& f) noexcept {
        for (const auto& dev : devices)
            dev.numPorts == 1 ? f(dev, std::integral_constant<int, 1>{}) : dev.numPorts == 2 ? f(dev, std::integral_constant<int, 2>{}) : f(dev, std::integral_constant<int, 3>{});
    }
    /// The slopes the factors come from, and how far each may move: a share of itself, or of the unit its port's own load adds.
    void remember(const std::vector<RootDevice>& devices, const std::vector<double>& slopes, int K) noexcept {
        size_t at = 0;
        each(devices, [&](const RootDevice& dev, auto N) {
            for (int r = dev.portBase; r < dev.portBase + N; ++r)
                for (int c = dev.portBase; c < dev.portBase + N; ++c, ++at) {
                    J[at] = slopes[static_cast<size_t>(r) * K + c];
                    limit[at] = keep * std::abs(J[at]) + own[static_cast<size_t>(r)];
                }
        });
    }
    /// Whether the factors still serve these slopes, which then become the factors' own.
    bool fits(const std::vector<RootDevice>& devices, std::vector<double>& slopes, int K) noexcept {
        if (!held || keep < 0.)
            return false;
        size_t at = 0;
        bool moved = false;
        each(devices, [&](const RootDevice& dev, auto N) {
            for (int k = 0; k < dev.numActiveRows; ++k) {
                const int r = activePort(dev, k) - dev.portBase;
                const double* now = slopes.data() + static_cast<size_t>(dev.portBase + r) * K + dev.portBase;
                for (int c = 0; c < N; ++c)
                    moved |= !(std::abs(now[c] - J[at + r * N + c]) <= limit[at + r * N + c]);
            }
            at += N * N;
        });
        if (moved)
            return false;
        at = 0;
        each(devices, [&](const RootDevice& dev, auto N) {
            for (int r = dev.portBase; r < dev.portBase + N; ++r, at += N)
                std::copy_n(J.data() + at, static_cast<int>(N), slopes.data() + static_cast<size_t>(r) * K + dev.portBase);
        });
        return true;
    }
    /// Where only op-amps left their slopes, a change of side: one row of the reduced system each, corrected by
    /// Sherman and Morrison's formula, as Katzenelson's method (1965) crosses the boundary of a piecewise-linear network.
    bool changeSides(const std::vector<RootDevice>& devices, const std::vector<double>& slopes, int K, const double* z, const int* colOf, int n) {
        if (!held || keep < 0.)
            return false;
        for (const bool apply : {false, true}) {
            size_t at = 0;
            bool can = true;
            int wanted = sides;
            each(devices, [&](const RootDevice& dev, auto N) {
                const size_t mine = std::exchange(at, at + N * N);
                for (int k = 0; can && k < dev.numActiveRows; ++k) {
                    const int r = activePort(dev, k) - dev.portBase;
                    const double* now = slopes.data() + static_cast<size_t>(dev.portBase + r) * K + dev.portBase;
                    double *was = J.data() + mine + r * N, *slack = limit.data() + mine + r * N, change[N];
                    bool moved = false;
                    for (int c = 0; c < N; ++c)
                        change[c] = now[c] - was[c], moved |= !(std::abs(change[c]) <= slack[c]);
                    if (!moved)
                        continue;
                    can = dev.kind == DeviceKind::OpAmp && ++wanted <= kSides;
                    if (!can || !apply)
                        continue;
                    double* u = updates.data() + static_cast<size_t>(2 * sides) * n;
                    double* d = u + n;
                    std::fill_n(u, n, 0.);
                    u[dev.activeRowBase + k] = 1.;
                    solve(u, n);
                    double rest = 1.;
                    for (int j = 0; j < n; ++j) {
                        d[j] = 0.;
                        for (int c = 0; c < N; ++c)
                            d[j] += change[c] * z[static_cast<size_t>(dev.portBase + c) * (colOf ? K : n) + (colOf ? colOf[j] : j)];
                        rest += d[j] * u[j];
                    }
                    if (!(can = std::abs(rest) > 1e-9))
                        continue;
                    for (int j = 0; j < n; ++j)
                        d[j] /= rest;
                    for (int c = 0; c < N; ++c)
                        was[c] = now[c], slack[c] = keep * std::abs(now[c]) + own[static_cast<size_t>(dev.portBase + r)];
                    ++sides, answered = 0;
                    std::ranges::fill(asked, 0);
                }
            });
            if (!can)
                return false;
        }
        return true;
    }
    /// The answer to a unit at `row`, kept as long as the factors.
    const double* answer(int row, int n) noexcept {
        double* to = answers.data() + static_cast<size_t>(row) * n;
        if (!std::exchange(asked[static_cast<size_t>(row)], 1)) {
            std::fill_n(to, n, 0.);
            to[row] = 1.;
            solve(to, n);
        }
        return to;
    }
    void solve(double* rhs, int n) const noexcept {
        ++solves;
        if (pivoted)
            detail::solveLUData(lu.data(), pivots.data(), rhs, n);
        else
            detail::solvePlainData(lu.data(), rhs, n);
        for (const double* u = updates.data(); u != updates.data() + static_cast<size_t>(2 * sides) * n; u += 2 * n) {
            const double by = std::inner_product(u + n, u + 2 * n, rhs, 0.);
            for (int j = 0; j < n; ++j)
                rhs[j] -= by * u[j];
        }
    }
};

} // namespace wdf::solver
