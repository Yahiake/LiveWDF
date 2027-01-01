#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

#include "wdf/DenseSolve.h"

namespace wdf {

/// LIVEWDF_KNOB_AHEAD=0: a moving knob leaves the state step until the circuit is planned again.
inline bool knobsAhead() {
    static const bool on = [] { const char* set = std::getenv("LIVEWDF_KNOB_AHEAD"); return !set || *set != '0'; }();
    return on;
}

/// The live resistors of a state map, each a port of it at its compiled value. Moved ones draw the current -M v from the
/// volts v the map gives their ports, M = (I + D T)^-1 D with D their changed conductances and T how the ports act on each
/// other (Holters & Zölzer, DAFx 2011). M goes in a straight line from one knob position to the next.
struct PotPorts {
    static constexpr int most = 32;  ///< ports moved at once

    std::vector<int> resistors, moved;
    std::vector<double> compiled, sense, own, reach;  ///< siemens; ports x inputs, ports x ports, ports x outputs
    std::vector<double> matrix, step, target, volts, current;
    int left = 0;
    long long revision = -1;
    bool follows = false;

    int size() const noexcept { return int(resistors.size()); }

    void prepare(const std::vector<int>& ports, const std::vector<double>& siemens) {
        for (const int r : ports)
            if (!(siemens[r] > 0.0) || !std::isfinite(siemens[r])) return;
        resistors = ports;
        for (const int r : ports) compiled.push_back(siemens[r]);
        const size_t n = ports.size();
        moved.reserve(n);
        for (auto* m : {&own, &matrix, &step, &target}) m->assign(n * n, 0.0);
        volts.assign(n, 0.0), current.assign(n, 0.0);
        lu_.resize(most * most), rhs_.resize(most), pivots_.resize(most);
    }

    bool turn(const std::vector<double>& siemens, int glide) noexcept {
        const int n = size();
        moved.clear();
        for (int k = 0; k < n; ++k)
            if (siemens[resistors[k]] != compiled[k] || matrix[k * n + k] != 0.0) moved.push_back(k);
        const int m = int(moved.size());
        if (m > most) return false;
        const auto change = [&](int i) { return siemens[resistors[moved[i]]] - compiled[moved[i]]; };
        for (int i = 0; i < m; ++i)
            for (int j = 0; j < m; ++j) lu_[i * m + j] = (i == j) + change(i) * own[moved[i] * n + moved[j]];
        if (m && !detail::factorLUData(lu_.data(), pivots_.data(), m)) return false;
        for (int j = 0; j < m; ++j) {
            std::fill_n(rhs_.begin(), m, 0.0);
            rhs_[j] = change(j);
            detail::solveLUData(lu_.data(), pivots_.data(), rhs_.data(), m);
            for (int i = 0; i < m; ++i) {
                if (!std::isfinite(rhs_[i])) return false;
                const int at = moved[i] * n + moved[j];
                target[at] = rhs_[i];
                step[at] = glide ? (rhs_[i] - matrix[at]) / glide : 0.0;
            }
        }
        std::ranges::fill(current, 0.0);
        left = std::max(1, glide);
        return true;
    }

    void advance() noexcept {
        --left;
        for (const int i : moved)
            for (const int j : moved) {
                const int at = i * size() + j;
                matrix[at] = left ? matrix[at] + step[at] : target[at];
            }
    }

    /// The moved ports' volts from inputs [from, to) of x, on top of those before `from`, and the current they draw at them.
    void draw(const double* x, int from, int to) noexcept {
        const size_t width = sense.size() / resistors.size();
        for (const int i : moved)
            volts[i] = (from ? volts[i] : 0.0) + detail::dot(&sense[i * width + from], x + from, to - from);
        for (const int i : moved) {
            current[i] = 0.0;
            for (const int j : moved) current[i] -= matrix[i * size() + j] * volts[j];
        }
    }

    void add(const std::vector<double>& gains, std::vector<double>& out) const noexcept {
        const size_t rows = gains.size() / resistors.size();
        for (const int i : moved)
            for (size_t r = 0; r < rows; ++r) out[r] += gains[i * rows + r] * current[i];
    }

private:
    std::vector<double> lu_, rhs_;
    std::vector<int> pivots_;
};

}  // namespace wdf
