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

void addPanelsF(const TransferPanel* panels, std::size_t count, const float* values, const int* columns, const float* x, float* out) {
    for (std::size_t i = 0; i < count; ++i) {
        const auto& panel = panels[i];
        auto sum = _mm256_loadu_ps(out + panel.node);
        const float* coeff = values + panel.valueStart;
        for (int j = 0; j < panel.colCount; ++j, coeff += transferPanelWidth)
            sum = _mm256_fmadd_ps(_mm256_loadu_ps(coeff), _mm256_broadcast_ss(x + columns[panel.colStart + j]), sum);
        _mm256_storeu_ps(out + panel.node, sum);
    }
}

void stepModesF(const float* own, const float* other, const float* drive, const float* x, float* next, int modes, int sources) {
    for (int b = 0; b < modes; b += 8) {
        const auto now = _mm256_loadu_ps(x + b);
        auto sum = _mm256_fmadd_ps(_mm256_loadu_ps(own + b), now, _mm256_mul_ps(_mm256_loadu_ps(other + b), _mm256_permute_ps(now, 0xB1)));
        for (int s = 0; s < sources; ++s)
            sum = _mm256_fmadd_ps(_mm256_loadu_ps(drive + s * modes + b), _mm256_broadcast_ss(x + modes + s), sum);
        _mm256_storeu_ps(next + b, sum);
    }
}

void movedF(const double* x, const double* at, float* moved, int n) {
    int i = 0;
    for (; i + 4 <= n; i += 4) _mm_storeu_ps(moved + i, _mm256_cvtpd_ps(_mm256_sub_pd(_mm256_loadu_pd(x + i), _mm256_loadu_pd(at + i))));
    for (; i < n; ++i) moved[i] = float(x[i] - at[i]);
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
    dense::solveData, dense::factorLUData, dense::solveLUData, dense::factorPlainData<>, dense::solvePlainData<>, subtractTransferPanels, dense::stepModes<double, 4>,
    dense::factorLUData<float>, dense::solveLUData<float>, stepModesF, addPanelsF, movedF, fir
};

}  // namespace wdf::detail
#endif
