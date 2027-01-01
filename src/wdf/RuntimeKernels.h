#pragma once

#include <cstddef>
#include <utility>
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
    bool (*factorPlain)(const double*, double*, int);
    void (*solvePlain)(const double*, double*, int);
    void (*subtractTransferPanels)(const TransferPanel*, std::size_t, const double*, const int*,
                            const double*, double*);
    void (*stepModes)(const double* own, const double* other, const double* drive, const double* x, double* next, int modes, int sources);
    /// y[t] = gain * sum taps[k] x[t - k] over n outputs; none where the caller's own loop is the fastest.
    bool (*factorLUF)(float*, int*, int);
    void (*solveLUF)(const float*, const int*, float*, int);
    void (*stepModesF)(const float*, const float*, const float*, const float*, float*, int, int);
    void (*addPanelsF)(const TransferPanel*, std::size_t, const float*, const int*, const float*, float*);
    void (*movedF)(const double* x, const double* at, float* moved, int n);
    void (*fir)(const float* taps, int size, float gain, const float* x, float* y, int n);
};

const RuntimeKernels& runtimeKernels() noexcept;
/// LIVEWDF_FLOAT_KERNELS=1: the trial of maps and Newton steps in single precision, every state kept in double.
bool floatKernels() noexcept;

/// `rows` (row-major, `width` columns) packed for the transfer kernel. `apply` leaves rows * x in `out`.
struct TransferMap {
    std::vector<TransferPanel> panels;
    std::vector<int> columns;
    std::vector<double> values, out;
    // Single precision: out = rest + (x - at), plus the float map of what moved; `carried` names the column near one of a row.
    std::vector<float> narrow, moved, sum;
    std::vector<double> at, rest;
    std::vector<std::pair<int, int>> carried;
    std::vector<int> wholeColumns;
    std::vector<TransferPanel> wholePanels;
    bool seated = false;

    TransferMap() = default;
    TransferMap(const std::vector<double>& rows, int width) { assign(rows, width); }
    void assign(const std::vector<double>& rows, int width);
    void useFloat(const std::vector<double>& rows, int width);
    /// Room for any `width` square map, so `assign` allocates nothing.
    void reserve(int width);
    void apply(const double* x) noexcept;
    void apply(const std::vector<double>& x) noexcept { apply(x.data()); }
};

}  // namespace wdf::detail
