#include "wdf/RuntimeKernelsX86.h"

#if defined(LIVEWDF_HAS_AVX2_KERNELS)
#include <immintrin.h>

#include "wdf/DenseSolveKernels.h"

namespace wdf::detail {
namespace {

void subtractTransferPanels(const TransferPanel* panels, std::size_t count, const double* values,
                     const int* columns, const double* currents, double* nodes) {
    static_assert(transferPanelWidth == 8);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& panel = panels[i];
        auto lo = _mm256_setzero_pd();
        auto hi = _mm256_setzero_pd();
        const double* coeff = values + panel.valueStart;
        for (int j = 0; j < panel.colCount; ++j) {
            const auto current = _mm256_set1_pd(currents[columns[panel.colStart + j]]);
            lo = _mm256_fmadd_pd(_mm256_loadu_pd(coeff), current, lo);
            hi = _mm256_fmadd_pd(_mm256_loadu_pd(coeff + 4), current, hi);
            coeff += transferPanelWidth;
        }
        double* output = nodes + panel.node;
        _mm256_storeu_pd(output, _mm256_sub_pd(_mm256_loadu_pd(output), lo));
        _mm256_storeu_pd(output + 4, _mm256_sub_pd(_mm256_loadu_pd(output + 4), hi));
    }
}

// By hand: GCC's vectoriser takes the eight sums of `dense::readModes` apart, which costs about eight times as much.
void readModes(const double* rows, const double* x, double* out, int count, int width) {
    constexpr int chains = 8;
    for (int r = 0; r < count; ++r, rows += width)
        for (int t = 0; t < modeSpan; t += chains) {
            __m256d sums[chains];
            for (auto& sum : sums)
                sum = _mm256_setzero_pd();
            for (int c = 0; c < width; c += 4)
                for (int k = 0; k < chains; ++k)
                    sums[k] = _mm256_fmadd_pd(_mm256_loadu_pd(x + (t + k) * width + c), _mm256_loadu_pd(rows + c), sums[k]);
            for (int k = 0; k < chains; k += 4, out += 4) {
                const auto a = _mm256_hadd_pd(sums[k], sums[k + 1]), b = _mm256_hadd_pd(sums[k + 2], sums[k + 3]);
                _mm256_storeu_pd(out, _mm256_add_pd(_mm256_permute2f128_pd(a, b, 0x20), _mm256_permute2f128_pd(a, b, 0x31)));
            }
        }
}

template <int Vectors>
void firRun(const float* taps, int size, float gain, const float* x, float* y) {
    __m256 sums[Vectors];
    for (auto& sum : sums)
        sum = _mm256_setzero_ps();
    for (int k = 0; k < size; ++k)
        for (int v = 0; v < Vectors; ++v)
            sums[v] = _mm256_fmadd_ps(_mm256_broadcast_ss(taps + k), _mm256_loadu_ps(x + 8 * v - k), sums[v]);
    for (int v = 0; v < Vectors; ++v)
        _mm256_storeu_ps(y + 8 * v, _mm256_mul_ps(sums[v], _mm256_set1_ps(gain)));
}

void fir(const float* taps, int size, float gain, const float* x, float* y, int n) {
    int t = 0;
    for (; t + 64 <= n; t += 64)
        firRun<8>(taps, size, gain, x + t, y + t);
    for (; t + 8 <= n; t += 8)
        firRun<1>(taps, size, gain, x + t, y + t);
    for (; t < n; ++t) {
        auto sum = _mm_setzero_ps();
        for (int k = 0; k < size; ++k)
            sum = _mm_fmadd_ss(_mm_load_ss(taps + k), _mm_load_ss(x + t - k), sum);
        y[t] = gain * _mm_cvtss_f32(sum);
    }
}

}  // namespace

constinit const RuntimeKernels avx2Kernels{
    dense::solveData, dense::factorLUData, dense::solveLUData, dense::factorPlainData<>, dense::solvePlainData<>, subtractTransferPanels, dense::stepModes, readModes, fir
};

}  // namespace wdf::detail
#endif
