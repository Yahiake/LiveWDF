#pragma once

#include <array>
#include <bit>
#include <cstdint>
#include <vector>
#include "dsp/UniformTable.h"

// A diode law and the clamping op-amps of its group, without iteration. With each op-amp free or held on a limit the rest is
// linear, so the diode sees one source u behind one resistance R, wherever the knobs are. Volts, kilohms, milliamps.
namespace wdf {

/// The diode's voltage v(u, R), straight between its knots: where one Newton step on the law itself starts.
struct BlockTable {
    static constexpr int octaves = 20, perOctave = 16, knots = octaves * perOctave + 1, rows = 78, rowsPerOctave = 4;
    static constexpr double volts = .01, leastOhms = -7.0;  ///< the first octave of |u|; log2 of the lowest R
    std::vector<float> value;  ///< by row, sign of u and knot

    /// log2, straight between the powers of two.
    static double octave(double x) noexcept { return double(std::bit_cast<std::int64_t>(x)) * 0x1p-52 - 1023.0; }
    static double power(double octave) noexcept { return std::bit_cast<double>(std::int64_t((octave + 1023.0) * 0x1p52)); }

    bool volt(double u, double R, double& v) const noexcept {
        const double row = (octave(R) - leastOhms) * rowsPerOctave, column = octave(1.0 + std::abs(u) / volts);
        if (!(R > 0.0 && row >= 0.0 && row < rows - 1 && column < octaves)) return false;
        const auto read = [&](int r) {
            return UniformTableView<float>{0.f, float(perOctave), std::span(value).subspan(size_t(2 * r + (u > 0.0)) * knots, knots), {}}.at(float(column));
        };
        const double low = read(int(row));
        v = low + (row - int(row)) * (read(int(row) + 1) - low);
        return true;
    }
};

/// A group the table solves, eliminated for the op-amps' present sides.
struct TabledBlock {
    static constexpr int maxAmps = 6;
    int law = -1, amps = 0;
    std::array<int, maxAmps> amp{}, side{}, pivot{};  ///< side: -1 or 1 on that limit, 0 free
    std::array<double, maxAmps> perMilliamp{};
    std::array<double, maxAmps * maxAmps> factors{};
    double R = 0.0;
    bool eliminated = false;
};

} // namespace wdf
