#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace wdf::detail {

inline constexpr int transferPanelWidth = 8;

struct TransferPanel {
    int node;
    int colStart;
    int colCount;
    std::size_t valueStart;
};

struct RuntimeKernels {
    bool (*solve)(double*, double*, int);
    bool (*factorLU)(double*, int*, int);
    void (*solveLU)(const double*, const int*, double*, int);
    bool (*factorPlain)(const double*, double*, int);
    void (*solvePlain)(const double*, double*, int);
    void (*subtractTransferPanels)(const TransferPanel*, std::size_t, const double*, const int*,
                            const double*, double*);
    /// out = values * x, eight nodes at a time, each summed in column order without fused steps: the scalar loop's bits.
    void (*sumTransferPanels)(const TransferPanel*, std::size_t, const double*, const int*,
                              const double*, double*);
};

const RuntimeKernels& runtimeKernels() noexcept;

/// `rows` (row-major, `width` columns) packed for the transfer kernel. `apply` leaves rows * x in `out`.
struct TransferMap {
    std::vector<TransferPanel> panels;
    std::vector<int> columns;
    std::vector<double> values, out;

    TransferMap() = default;
    TransferMap(const std::vector<double>& rows, int width) { assign(rows, width); }
    void assign(const std::vector<double>& rows, int width);
    /// Compressed rows for `sum`; `row(n)` gives the first and last cell of row n, `count` rows in all.
    template <class Row>
    void assignRows(int count, const std::vector<int>& from, const std::vector<double>& cells, Row&& row) {
        constexpr int lanes = transferPanelWidth;
        panels.clear(), columns.clear(), values.clear();
        out.resize(std::size_t(count + lanes - 1) / lanes * lanes);
        for (int r = 0; r < count; r += lanes) {
            std::array<std::pair<int, int>, lanes> at{};
            for (int i = 0; i < std::min(lanes, count - r); ++i) at[i] = row(r + i);
            panels.push_back({r, int(columns.size()), 0, values.size()});
            for (;; ++panels.back().colCount) {
                int col = std::numeric_limits<int>::max();
                for (const auto& [cell, end] : at)
                    if (cell < end) col = std::min(col, from[cell]);
                if (col == std::numeric_limits<int>::max()) break;
                columns.push_back(col);
                for (auto& [cell, end] : at) values.push_back(cell < end && from[cell] == col ? cells[cell++] : 0.0);
            }
        }
    }
    const double* sum(const double* x) noexcept {
        runtimeKernels().sumTransferPanels(panels.data(), panels.size(), values.data(), columns.data(), x, out.data());
        return out.data();
    }
    /// Room for any `width` square map, so `assign` allocates nothing.
    void reserve(int width);
    void apply(const double* x) noexcept;
    void apply(const std::vector<double>& x) noexcept { apply(x.data()); }
};

}  // namespace wdf::detail
