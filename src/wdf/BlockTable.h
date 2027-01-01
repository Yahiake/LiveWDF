#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <vector>

// A bending one-port and the clamping op-amps of its group, without iteration. With each op-amp free or held on a limit the
// rest is linear, so the part sees one source u behind one resistance R: its voltage v(u, R) is a table computed from its
// own law, and a knob anywhere only moves R. Volts, kilohms, milliamps.
namespace wdf {

struct BlockTable {
    static constexpr double volts = .01;  ///< the width of the first octave of |u|
    static constexpr int octaves = 13, perOctave = 16, columns = octaves * perOctave + 1;
    static constexpr int lowestOctave = -7, rows = 2 * 19 + 1;
    struct Node { float v, du, dr, both; };
    std::vector<Node> nodes;  ///< row by row, each R with its columns below and then above zero

    /// The knot at or under x >= 1, `steps` evenly spaced in each octave.
    template <int steps> static int knot(double x) noexcept {
        constexpr int drop = 52 - std::countr_zero(unsigned(steps));
        return int((std::bit_cast<std::uint64_t>(x) >> drop) - (std::uint64_t{1023} << (52 - drop)));
    }
    template <int steps> static double at(int knot) noexcept {
        constexpr int drop = 52 - std::countr_zero(unsigned(steps));
        return std::bit_cast<double>((std::uint64_t(knot) << drop) + (std::uint64_t{1023} << 52));
    }
    static double ohms(int row) noexcept { return std::ldexp(at<2>(row), lowestOctave); }

    /// R's place between two rows.
    struct Row {
        double R = 0.0;
        int row = -1;
        std::array<double, 4> weight;
    };
    static Row row(double R) noexcept;
    bool volt(const Row& r, double u, double& v) const noexcept;
};

/// Hermite weights at t of two knots `h` apart: the values, then the slopes.
inline std::array<double, 4> hermiteWeights(double t, double h) noexcept {
    const double s = 1.0 - t;
    return {(1.0 + 2.0 * t) * s * s, t * t * (3.0 - 2.0 * t), t * s * s * h, -t * t * s * h};
}

inline BlockTable::Row BlockTable::row(double R) noexcept {
    const double x = std::ldexp(R, -lowestOctave);
    if (!(x >= 1.0 && x < at<2>(rows - 1))) return {};
    const int k = knot<2>(x);
    const double from = ohms(k), h = ohms(k + 1) - from;
    return {R, k, hermiteWeights((R - from) / h, h)};
}

inline bool BlockTable::volt(const Row& r, double u, double& v) const noexcept {
    const double x = 1.0 + std::abs(u) * (1.0 / volts);
    if (!(x < double(1 << octaves))) return false;
    const int k = knot<perOctave>(x);
    const double from = at<perOctave>(k), h = at<perOctave>(k + 1) - from;
    const auto w = hermiteWeights((x - from) / h, u < 0.0 ? -h * volts : h * volts);
    const Node* a = nodes.data() + (2 * r.row + (u >= 0.0)) * columns + k;
    const Node* b = a + 2 * columns;
    const auto along = [&](const Node* n) {
        return std::pair{w[0] * n[0].v + w[1] * n[1].v + w[2] * n[0].du + w[3] * n[1].du,
                         w[0] * n[0].dr + w[1] * n[1].dr + w[2] * n[0].both + w[3] * n[1].both};
    };
    const auto [va, da] = along(a);
    const auto [vb, db] = along(b);
    v = r.weight[0] * va + r.weight[1] * vb + r.weight[2] * da + r.weight[3] * db;
    return true;
}

/// A group the table solves, and its elimination for the op-amps' present sides.
struct TabledBlock {
    static constexpr int maxAmps = 6;
    int law = -1, amps = 0;
    std::array<int, maxAmps> amp{}, side{};  ///< side: -1 or 1 on that limit, 0 free
    std::array<double, maxAmps> perMilliamp{};
    std::array<double, maxAmps * maxAmps> free{};  ///< the free op-amps' outputs by their drives
    BlockTable::Row row;
    bool eliminated = false;
};

} // namespace wdf
