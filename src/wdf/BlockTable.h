#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <vector>
#include "dsp/UniformTable.h"

// A bending one-port and the clamping op-amps of its group, without iteration. With each op-amp free or held on a limit the
// rest is linear, so the part sees one source u behind one resistance R: its voltage v(u, R) is a table computed from its
// own law, and a knob anywhere only moves R. Volts, kilohms, milliamps.
namespace wdf {

struct BlockTable {
    static constexpr double volts = .01;  ///< the width of the first octave of |u|
    static constexpr int octaves = 13, knots = 17, rows = 39, lowestOctave = -7;
    static constexpr size_t curves = size_t(rows) * 2 * octaves;
    /// For each R, sign and octave of |u| the cubic of v over `knots`, then as many of dv/dR.
    std::vector<Hermite<float>> cubics;

    static double ohms(int row) noexcept { return std::ldexp(1.0 + .5 * (row & 1), (row >> 1) + lowestOctave); }

    /// R's place between two rows, which the cubic through both voltages and their dv/dR joins.
    struct Row {
        double R = 0.0;
        int row = -1;
        std::array<double, 4> weight{};
    };
    static Row row(double R) noexcept {
        if (!(R >= ohms(0) && R < ohms(rows - 1))) return {};
        const int octave = std::ilogb(R), k = 2 * (octave - lowestOctave) + (R >= std::ldexp(1.5, octave));
        const double h = ohms(k + 1) - ohms(k), t = (R - ohms(k)) / h, s = 1.0 - t;
        return {R, k, {(1.0 + 2.0 * t) * s * s, t * t * (3.0 - 2.0 * t), t * s * s * h, -t * t * s * h}};
    }

    bool volt(const Row& r, double u, double& v) const noexcept {
        const double x = 1.0 + std::abs(u) * (1.0 / volts);
        if (!(x < double(1 << octaves))) return false;
        static constexpr std::array<float, knots> count{};  // the view reads its size alone
        const int octave = int(std::bit_cast<std::uint64_t>(x) >> 52) - 1023;
        const float from = float(1 << octave);
        const auto read = [&](size_t curve) {
            return double(UniformTableView<float>{from, float(knots - 1) / from, count, std::span(cubics).subspan(curve * knots, knots)}.at(float(x)));
        };
        const size_t a = size_t(2 * r.row + (u >= 0.0)) * octaves + octave, b = a + 2 * octaves;
        v = r.weight[0] * read(a) + r.weight[1] * read(b) + r.weight[2] * read(curves + a) + r.weight[3] * read(curves + b);
        return true;
    }
};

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
