#pragma once

#include <algorithm>
#include <cstddef>
#include <numeric>
#include <vector>

namespace wdf {
/// Exact cuts of the per-sample work around the solve, each off unless the bench names it. Set before the first engine.
enum LeanStep : unsigned { DriveRows = 1, RootRows = 2, RangeCheck = 4, RailStop = 8, ImpedanceStamp = 16, KnobPairs = 32, HoldSide = 64 };
inline unsigned gLeanStep = 0;
}  // namespace wdf

namespace wdf::detail {

inline constexpr int transferPanelWidth = 8;
inline constexpr int smallDrivePanelWidth = transferPanelWidth / 2;

struct TransferPanel {
    int node;
    int colStart;
    int colCount;
    std::size_t valueStart;
};

struct DrivePanel {
    std::size_t rowStart;
    std::size_t valueStart;
    int colStart;
    int colCount;
    int width;
};

void assignDrivePanels(const DrivePanel*, std::size_t, const int*,
                       const double*, const int*, const double*, double*) noexcept;

struct RuntimeKernels {
    bool (*solve)(double*, double*, int);
    bool (*factorLU)(double*, int*, int);
    void (*solveLU)(const double*, const int*, double*, int);
    bool (*factorPlain)(const double*, double*, int);
    void (*solvePlain)(const double*, double*, int);
    void (*subtractTransferPanels)(const TransferPanel*, std::size_t, const double*, const int*,
                            const double*, double*);
    /// nodes[rows] -= values * x, eight rows a panel (`node` is its first entry in `rows`), each row's sum the scalar loop's to the bit.
    void (*subtractRowPanels)(const TransferPanel*, std::size_t, const double*, const int* columns, const int* rows,
                              const double* x, double* nodes);
};

const RuntimeKernels& runtimeKernels() noexcept;

/// Compressed rows packed eight at a time, rows with like inputs together, for `subtractRowPanels`.
struct RowPanels {
    std::vector<TransferPanel> panels;
    std::vector<int> order, at, columns, rows;
    std::vector<double> values;

    /// `list` holds {node, start, end} into `from` and `cells`; `sign` -1 makes `subtract` add.
    void assign(const auto& list, const std::vector<int>& from, const std::vector<double>& cells, double sign) {
        constexpr int lanes = transferPanelWidth;
        const int count = int(list.size());
        if (order.size() != list.size()) {
            order.resize(list.size());
            std::iota(order.begin(), order.end(), 0);
            std::ranges::sort(order, [&](int a, int b) {
                return std::lexicographical_compare(&from[list[a].start], &from[list[a].start] + (list[a].end - list[a].start),
                                                    &from[list[b].start], &from[list[b].start] + (list[b].end - list[b].start));
            });
        }
        panels.clear(), columns.clear(), rows.clear(), values.clear(), at.resize(lanes);
        for (int r = 0; r < count; r += lanes) {
            const int used = std::min(lanes, count - r);
            panels.push_back({int(rows.size()), int(columns.size()), 0, values.size()});
            for (int i = 0; i < lanes; ++i) rows.push_back(list[order[r + (i < used ? i : 0)]].node);  // an empty lane subtracts 0
            for (int i = 0; i < used; ++i) at[i] = list[order[r + i]].start;
            for (;; ++panels.back().colCount) {
                int col = -1;
                for (int i = 0; i < used; ++i)
                    if (at[i] < list[order[r + i]].end && (col < 0 || from[at[i]] < col)) col = from[at[i]];
                if (col < 0) break;
                columns.push_back(col);
                for (int i = 0; i < lanes; ++i)
                    values.push_back(i < used && at[i] < list[order[r + i]].end && from[at[i]] == col ? sign * cells[at[i]++] : 0.0);
            }
        }
    }
    void subtract(const double* x, double* nodes) const {
        runtimeKernels().subtractRowPanels(panels.data(), panels.size(), values.data(), columns.data(), rows.data(), x, nodes);
    }
};

/// `rows` (row-major, `width` columns) packed for the transfer kernel. `apply` leaves rows * x in `out`.
struct TransferMap {
    std::vector<TransferPanel> panels;
    std::vector<int> columns;
    std::vector<double> values, out;

    TransferMap() = default;
    TransferMap(const std::vector<double>& rows, int width) { assign(rows, width); }
    void assign(const std::vector<double>& rows, int width);
    /// Room for any `width` square map, so `assign` allocates nothing.
    void reserve(int width);
    void apply(const double* x) noexcept;
    void apply(const std::vector<double>& x) noexcept { apply(x.data()); }
};

}  // namespace wdf::detail
