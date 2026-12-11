#pragma once

#include <algorithm>
#include <cstddef>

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
            assemble<true>(zData, jData, fData, colOf, rowOf, nN, K, devices, devCount, M, r);
        else
            assemble<false>(zData, jData, fData, colOf, rowOf, nN, K, devices, devCount, M, r);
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
            expand<true>(r, zData, fData, colOf, nN, K, dvData);
        else
            expand<false>(r, zData, fData, colOf, nN, K, dvData);
    }

private:
    template <bool Gather>
    static inline void assemble(const double* LIVEWDF_RESTRICT zData,
        const double* LIVEWDF_RESTRICT jData, const double* LIVEWDF_RESTRICT fData,
        const int* LIVEWDF_RESTRICT colOf, const int* rowOf, int nN, int K,
        const RootDevice* devices, size_t devCount, double* LIVEWDF_RESTRICT M,
        double* LIVEWDF_RESTRICT r) noexcept
    {
        const int zStride = Gather ? K : nN;
        for (size_t di = 0; di < devCount; ++di) {
            const auto& dev = devices[di];
            for (int k = 0; k < dev.numActiveRows; ++k) {
                const int i = rowOf ? rowOf[dev.activeRowBase + k] : dev.activeRowBase + k;
                if (i < 0)
                    continue;
                const double* LIVEWDF_RESTRICT jp = jData + activePort(dev, k) * K;
                double* LIVEWDF_RESTRICT row = M + i * nN;
                std::fill(row, row + nN, 0.0);
                double jf = 0.0;
                for (int q = dev.portBase; q < dev.portBase + dev.numPorts; ++q) {
                    const double jpq = jp[q];
                    if (jpq == 0.0)
                        continue;
                    const double* LIVEWDF_RESTRICT zq = zData + q * zStride;
                    for (int j = 0; j < nN; ++j)
                        row[j] += jpq * zq[Gather ? colOf[j] : j];
                    jf += jpq * fData[q];
                }
                row[i] += 1.0;
                r[i] = -jf;
            }
        }
    }

    template <bool Gather>
    static inline void expand(const double* LIVEWDF_RESTRICT r, const double* LIVEWDF_RESTRICT zData,
        const double* LIVEWDF_RESTRICT fData, const int* LIVEWDF_RESTRICT colOf, int nN, int K,
        double* LIVEWDF_RESTRICT dvData) noexcept
    {
        const int zStride = Gather ? K : nN;
        for (int k = 0; k < K; ++k) {
            const double* LIVEWDF_RESTRICT zk = zData + k * zStride;
            double s = -fData[k];
            for (int j = 0; j < nN; ++j)
                s -= zk[Gather ? colOf[j] : j] * r[j];
            dvData[k] = s;
        }
    }
};

} // namespace wdf::solver
