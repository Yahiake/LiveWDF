#pragma once

#include <cstddef>
#include <vector>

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
    void (*subtractTransferPanels)(const TransferPanel*, std::size_t, const double*, const int*,
                            const double*, double*);
    /// y[t] = gain * sum taps[k] x[t - k] over n outputs; none where the caller's own loop is the fastest.
    void (*fir)(const float* taps, int size, float gain, const float* x, float* y, int n);
};

const RuntimeKernels& runtimeKernels() noexcept;

/// `rows` (row-major, `width` columns) packed for the transfer kernel. `apply` leaves rows * x in `out`.
struct TransferMap {
    std::vector<TransferPanel> panels;
    std::vector<int> columns;
    std::vector<double> values, out;

    TransferMap() = default;
    TransferMap(const std::vector<double>& rows, int width);
    void apply(const std::vector<double>& x) noexcept;
};

}  // namespace wdf::detail
