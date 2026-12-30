#include "wdf/RuntimeKernelsX86.h"
#include "wdf/DenseSolve.h"
#include "wdf/DenseSolveKernels.h"

#include <algorithm>
#include <array>

#if defined(LIVEWDF_HAS_AVX2_KERNELS)
#include <immintrin.h>
#if defined(_MSC_VER)
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#endif

namespace wdf::detail {
namespace {

void accumulatePanel(const double* values, const int* columns, int count,
                     const double* input, double (&sums)[transferPanelWidth]) noexcept {
    for (int j = 0; j < count; ++j) {
        const double value = input[columns[j]];
        for (int lane = 0; lane < transferPanelWidth; ++lane)
            sums[lane] += values[lane] * value;
        values += transferPanelWidth;
    }
}

void subtractTransferPanels(const TransferPanel* panels, std::size_t count, const double* values,
                            const int* columns, const double* input, double* nodes) noexcept {
    for (std::size_t i = 0; i < count; ++i) {
        const auto& panel = panels[i];
        double sums[transferPanelWidth]{};
        accumulatePanel(values + panel.valueStart, columns + panel.colStart, panel.colCount, input, sums);
        for (int lane = 0; lane < transferPanelWidth; ++lane)
            nodes[panel.node + lane] -= sums[lane];
    }
}

void sumTransferPanels(const TransferPanel* panels, std::size_t count, const double* values,
                       const int* columns, const double* input, double* nodes) noexcept {
    for (std::size_t i = 0; i < count; ++i) {
        const auto& panel = panels[i];
        double sums[transferPanelWidth]{};
        accumulatePanel(values + panel.valueStart, columns + panel.colStart, panel.colCount, input, sums);
        std::copy_n(sums, transferPanelWidth, nodes + panel.node);
    }
}

constexpr RuntimeKernels baselineKernels{
    dense::solveData, dense::factorLUData, dense::solveLUData, dense::factorPlainData<>, dense::solvePlainData<>, subtractTransferPanels, sumTransferPanels
};

#if defined(LIVEWDF_HAS_AVX2_KERNELS)
bool supportsAvx2Fma() noexcept {
    constexpr unsigned fma = 1u << 12;
    constexpr unsigned osxsave = 1u << 27;
    constexpr unsigned avx = 1u << 28;
    constexpr unsigned requiredExtensions = fma | osxsave | avx;
    constexpr unsigned xmmAndYmmState = 0x6;
    constexpr unsigned avx2 = 1u << 5;

#if defined(_MSC_VER)
    int registers[4];
    __cpuid(registers, 0);
    if (registers[0] < 7)
        return false;
    __cpuid(registers, 1);
    if ((registers[2] & requiredExtensions) != requiredExtensions ||
        (_xgetbv(0) & xmmAndYmmState) != xmmAndYmmState)
        return false;
    __cpuidex(registers, 7, 0);
    // /arch:AVX2 also permits BMI instructions in MSVC-generated code.
    constexpr unsigned requiredLeaf7 = avx2 | (1u << 3) | (1u << 8);
    return (registers[1] & requiredLeaf7) == requiredLeaf7;
#else
    unsigned eax, ebx, ecx, edx;
    if (!__get_cpuid(1, &eax, &ebx, &ecx, &edx) ||
        (ecx & requiredExtensions) != requiredExtensions)
        return false;
    // Only execute XGETBV after confirming the OS enabled XSAVE.
    __asm__ volatile("xgetbv" : "=a"(eax), "=d"(edx) : "c"(0));
    if ((eax & xmmAndYmmState) != xmmAndYmmState)
        return false;
    return __get_cpuid_count(7, 0, &eax, &ebx, &ecx, &edx) && (ebx & avx2);
#endif
}

// Here and not beside the others: with FMA enabled GCC fuses these steps, and the sums differ in the last bit.
#if !defined(_MSC_VER)
__attribute__((target("avx")))
#endif
void sumTransferPanelsAvx(const TransferPanel* panels, std::size_t count, const double* values,
                          const int* columns, const double* input, double* nodes) {
    for (std::size_t i = 0; i < count; ++i) {
        const auto& panel = panels[i];
        auto lo = _mm256_setzero_pd(), hi = lo;
        const double* coeff = values + panel.valueStart;
        for (int j = 0; j < panel.colCount; ++j, coeff += transferPanelWidth) {
            const auto x = _mm256_broadcast_sd(input + columns[panel.colStart + j]);
            lo = _mm256_add_pd(lo, _mm256_mul_pd(_mm256_loadu_pd(coeff), x));
            hi = _mm256_add_pd(hi, _mm256_mul_pd(_mm256_loadu_pd(coeff + 4), x));
        }
        _mm256_storeu_pd(nodes + panel.node, lo);
        _mm256_storeu_pd(nodes + panel.node + 4, hi);
    }
}
#endif

}  // namespace

const RuntimeKernels& runtimeKernels() noexcept {
#if defined(LIVEWDF_HAS_AVX2_KERNELS)
    static const auto selected = [] {
        auto kernels = supportsAvx2Fma() ? avx2Kernels : baselineKernels;
        if (supportsAvx2Fma()) kernels.sumTransferPanels = sumTransferPanelsAvx;
        return kernels;
    }();
    return selected;
#else
    return baselineKernels;
#endif
}

void TransferMap::reserve(int width) {
    const size_t blocks = size_t(width + transferPanelWidth - 1) / transferPanelWidth, cells = blocks * width;
    panels.reserve(cells), columns.reserve(cells), values.reserve(cells * transferPanelWidth), out.reserve(blocks * transferPanelWidth);
}

void TransferMap::assign(const std::vector<double>& rows, int width) {
    // The kernel subtracts, so the panels hold the negated rows. It adds a panel's columns in one chain; short panels let
    // the next chains overlap it.
    constexpr int chain = 12, lanes = transferPanelWidth;
    const int count = int(rows.size()) / width;
    panels.clear(), columns.clear(), values.clear();
    out.resize((count + lanes - 1) / lanes * lanes);
    for (int r = 0; r < count; r += lanes)
        for (int col = 0; col < width; ++col) {
            std::array<double, lanes> lane{};
            for (int i = 0; i < std::min(lanes, count - r); ++i) lane[i] = -rows[size_t(r + i) * width + col];
            if (std::ranges::count(lane, 0.0) == lanes) continue;
            if (panels.empty() || panels.back().node != r || panels.back().colCount == chain)
                panels.push_back({r, int(columns.size()), 0, values.size()});
            ++panels.back().colCount;
            columns.push_back(col);
            values.insert(values.end(), lane.begin(), lane.end());
        }
}

void TransferMap::apply(const double* x) noexcept {
    std::ranges::fill(out, 0.0);
    runtimeKernels().subtractTransferPanels(panels.data(), panels.size(), values.data(), columns.data(), x, out.data());
}

bool solveData(double* matrix, double* rhs, int size) {
    return runtimeKernels().solve(matrix, rhs, size);
}

bool factorLUData(double* matrix, int* pivots, int size) {
    return runtimeKernels().factorLU(matrix, pivots, size);
}

void solveLUData(const double* matrix, const int* pivots, double* rhs, int size) {
    runtimeKernels().solveLU(matrix, pivots, rhs, size);
}

bool factorPlainData(const double* matrix, double* factors, int size) {
    return runtimeKernels().factorPlain(matrix, factors, size);
}

void solvePlainData(const double* factors, double* rhs, int size) {
    runtimeKernels().solvePlain(factors, rhs, size);
}

}  // namespace wdf::detail
