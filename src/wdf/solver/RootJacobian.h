#pragma once

#include <algorithm>
#include <cstddef>
#include <utility>

#include "wdf/DenseTopology.h"
#include "wdf/DenseSolve.h"

#if defined(_MSC_VER)
#define LIVEWDF_RESTRICT __restrict
#elif defined(__GNUC__) || defined(__clang__)
#define LIVEWDF_RESTRICT __restrict__
#else
#define LIVEWDF_RESTRICT
#endif

namespace wdf::solver {

/// Calls `f` with the reduced size as a compile-time constant for the sizes the engine reaches
/// (0 above them), so the short loops over the reduced columns unroll.
template <class F>
inline void withReducedSize(int n, F&& f) noexcept
{
    [&]<int... Ns>(std::integer_sequence<int, Ns...>) {
        if (!((n == Ns + 1 && (f(std::integral_constant<int, Ns + 1>{}), true)) || ...))
            f(std::integral_constant<int, 0>{});
    }(std::make_integer_sequence<int, 18>{});
}

class RootJacobian {
public:
    /// M = I + J*Z and r = -J*F on the reduced rows. A device enters through its own block of J,
    /// written by RootResidual::currentsForDevice: one row per active port, one column per port it
    /// owns. `colOf` maps reduced columns into the full K x K Z; null means `zData` is already the
    /// K x nN Zred.
    static inline void reducedAssemble(const double* zData, const double* jData, const double* fData,
        const int* colOf, int nN, int K, const RootDevice* devices, size_t devCount, double* M,
        double* r, const int* rowOf = nullptr) noexcept
    {
        if (colOf)
            assemble<true, 0>(zData, jData, fData, colOf, rowOf, nN, K, devices, devCount, M, r);
        else
            withReducedSize(nN, [&](auto N) {
                assemble<false, N>(zData, jData, fData, colOf, rowOf, nN, K, devices, devCount, M, r);
            });
    }

    /// The same system on the `nAct` ports still active; `redToActive` drops the others (-1).
    static inline void reducedAssembleActive(const double* zData, const double* jData,
        const double* fData, const int* colOf, const int* redToActive, int nAct, int K,
        const RootDevice* devices, size_t devCount, double* M, double* r) noexcept
    {
        reducedAssemble(zData, jData, fData, colOf, nAct, K, devices, devCount, M, r, redToActive);
    }

    /// Solve M u = r in place, then expand the Newton step dv = -F - Z*u.
    static inline bool reducedFinish(double* M, double* r, int nN, const double* zData,
        const double* fData, const int* colOf, int K, double* dvData) noexcept
    {
        if (!(nN == 1 ? detail::solve1(M, r) : detail::solveData(M, r, nN)))
            return false;
        expandStep(r, zData, fData, colOf, nN, K, dvData);
        return true;
    }

    static inline void expandStep(const double* r, const double* zData, const double* fData,
        const int* colOf, int nN, int K, double* dvData) noexcept
    {
        if (colOf)
            expand<true, 0>(r, zData, fData, colOf, nN, K, dvData);
        else
            withReducedSize(nN, [&](auto N) { expand<false, N>(r, zData, fData, colOf, nN, K, dvData); });
    }

private:
    template <bool Gather, int N>
    static inline void assemble(const double* LIVEWDF_RESTRICT zData,
        const double* LIVEWDF_RESTRICT jData, const double* LIVEWDF_RESTRICT fData,
        const int* LIVEWDF_RESTRICT colOf, const int* rowOf, int nN, int K,
        const RootDevice* devices, size_t devCount, double* LIVEWDF_RESTRICT M,
        double* LIVEWDF_RESTRICT r) noexcept
    {
        const int n = N ? N : nN;
        const int zStride = Gather ? K : n;
        for (size_t di = 0; di < devCount; ++di) {
            const auto& dev = devices[di];
            for (int k = 0; k < dev.numActiveRows; ++k) {
                const int i = rowOf ? rowOf[dev.activeRowBase + k] : dev.activeRowBase + k;
                if (i < 0)
                    continue;
                // At most three ports; a missing one gets weight zero so each row is a single pass.
                const int o = dev.portBase, m = dev.numPorts;
                const double* jp = jData + activePort(dev, k) * K + o;
                const double c0 = jp[0], c1 = m > 1 ? jp[1] : 0.0, c2 = m > 2 ? jp[2] : 0.0;
                const double* LIVEWDF_RESTRICT z0 = zData + o * zStride;
                const double* LIVEWDF_RESTRICT z1 = m > 1 ? z0 + zStride : z0;
                const double* LIVEWDF_RESTRICT z2 = m > 2 ? z1 + zStride : z0;
                double* LIVEWDF_RESTRICT row = M + i * n;
                for (int j = 0; j < n; ++j) {
                    const int col = Gather ? colOf[j] : j;
                    row[j] = c0 * z0[col] + c1 * z1[col] + c2 * z2[col];
                }
                double jf = 0.0;
                for (int q = 0; q < m; ++q)
                    jf += jp[q] * fData[o + q];
                r[i] = -jf;
                row[i] += 1.0;
            }
        }
    }

    template <bool Gather, int N>
    static inline void expand(const double* LIVEWDF_RESTRICT r, const double* LIVEWDF_RESTRICT zData,
        const double* LIVEWDF_RESTRICT fData, const int* LIVEWDF_RESTRICT colOf, int nN, int K,
        double* LIVEWDF_RESTRICT dvData) noexcept
    {
        const int n = N ? N : nN;
        const int zStride = Gather ? K : n;
        for (int k = 0; k < K; ++k) {
            const double* LIVEWDF_RESTRICT zk = zData + k * zStride;
            double zu = 0.0;
            for (int j = 0; j < n; ++j)
                zu += zk[Gather ? colOf[j] : j] * r[j];
            dvData[k] = -fData[k] - zu;
        }
    }
};

} // namespace wdf::solver
