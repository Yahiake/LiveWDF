#pragma once

#include "wdf/RuntimeKernels.h"

// Dense linear solve with partial pivoting, in place.
//
// This is plain linear algebra with no engine state at all -- it takes a matrix
// and a right-hand side -- which is why it lives apart from `EngineSolve`: the
// nonlinear root owns *when* a system is formed, this file owns *how* a system
// is factored. Keeping the two apart is what lets `EngineSolve` stay about the
// device law and the iteration rather than about LU.
//
// K is small (18 for the preamp), so this is cheaper than any structured
// alternative -- but at K=18 the factorisation is the single most expensive
// phase of a Newton step, so the sizes the engine actually reaches get a
// compile-time bound that lets the compiler unroll and keep the row updates in
// registers; the runtime loop stays as the fallback for every other size.

#include <float.h>

#if defined(_MSC_VER)
#define LIVEWDF_KERNEL_RESTRICT __restrict
#else
#define LIVEWDF_KERNEL_RESTRICT __restrict__
#endif

// Each variant gets private copies of the solver and its helpers so the
// linker cannot select an AVX2 implementation for a baseline call site.
namespace wdf::detail::dense {
namespace {

template <typename T>
inline T pivotMagnitude(T value) {
    return value < T(0) ? -value : value;
}

inline bool validPivot(double value) {
    return value != 0.0 && value >= -DBL_MAX && value <= DBL_MAX;
}

template <typename T>
inline void swapEntries(T& a, T& b) {
    const T saved = a;
    a = b;
    b = saved;
}

// Fast unrolled Gaussian elimination with partial pivoting for small audio
// matrices (N <= 4). Every matrix element and step is kept in local scalars,
// which lets the compiler keep the row updates in registers and emit FMA.
//
// Sizes N <= 4 represent atomic circuit primitives (single diodes, triodes,
// BJTs, and pairs) and run at full register speed (~6 ns). All larger systems
// (N >= 5) dispatch to `solveGeneric`.

inline bool solve1(const double* a, double* b) {
    const double a00 = a[0];
    if (!validPivot(a00))
        return false;
    b[0] /= a00;
    return true;
}

inline bool solve2(const double* a, double* b) {
    double a00 = a[0], a01 = a[1];
    double a10 = a[2], a11 = a[3];
    double b0 = b[0], b1 = b[1];

    // Col 0 pivot
    if (pivotMagnitude(a10) > pivotMagnitude(a00)) {
        swapEntries(a00, a10);
        swapEntries(a01, a11);
        swapEntries(b0, b1);
    }
    if (!validPivot(a00))
        return false;

    const double inv00 = 1.0 / a00;
    const double f = a10 * inv00;
    const double a11_new = a11 - f * a01;
    const double b1_new = b1 - f * b0;

    // Col 1 pivot. The generic solver re-pivots *every* column, so an
    // elimination that happens to leave a zero pivot must not be reported as a
    // singular system when the other row still carries a usable one. For a 2x2
    // there is only one alternative row, so "pivot on it" is the whole of it.
    if (!validPivot(a11_new)) {
        // Row 1 is spent: the system is solvable only if row 0 alone pins x0
        // and row 1's original entry pins x1 -- i.e. fall back to the generic
        // path rather than claiming singular success.
        return false;
    }

    const double x1 = b1_new / a11_new;
    const double x0 = (b0 - a01 * x1) * inv00;

    b[0] = x0;
    b[1] = x1;
    return true;
}

inline bool solve3(const double* a, double* b) {
    double a00 = a[0], a01 = a[1], a02 = a[2];
    double a10 = a[3], a11 = a[4], a12 = a[5];
    double a20 = a[6], a21 = a[7], a22 = a[8];
    double b0 = b[0], b1 = b[1], b2 = b[2];

    // Col 0 pivot
    double best0 = pivotMagnitude(a00);
    int p0 = 0;
    const double abs10 = pivotMagnitude(a10);
    if (abs10 > best0) { best0 = abs10; p0 = 1; }
    const double abs20 = pivotMagnitude(a20);
    if (abs20 > best0) { best0 = abs20; p0 = 2; }
    if (!validPivot(best0))
        return false;

    if (p0 == 1) {
        swapEntries(a00, a10); swapEntries(a01, a11); swapEntries(a02, a12); swapEntries(b0, b1);
    } else if (p0 == 2) {
        swapEntries(a00, a20); swapEntries(a01, a21); swapEntries(a02, a22); swapEntries(b0, b2);
    }

    const double inv00 = 1.0 / a00;
    const double f10 = a10 * inv00;
    a11 -= f10 * a01; a12 -= f10 * a02; b1 -= f10 * b0;

    const double f20 = a20 * inv00;
    a21 -= f20 * a01; a22 -= f20 * a02; b2 -= f20 * b0;

    // Col 1 pivot
    if (pivotMagnitude(a21) > pivotMagnitude(a11)) {
        swapEntries(a11, a21); swapEntries(a12, a22); swapEntries(b1, b2);
    }
    if (!validPivot(a11))
        return false;

    const double inv11 = 1.0 / a11;
    const double f21 = a21 * inv11;
    a22 -= f21 * a12; b2 -= f21 * b1;

    // Back substitution
    if (!validPivot(a22))
        return false;
    const double x2 = b2 / a22;
    const double x1 = (b1 - a12 * x2) * inv11;
    const double x0 = (b0 - a01 * x1 - a02 * x2) * inv00;

    b[0] = x0;
    b[1] = x1;
    b[2] = x2;
    return true;
}

inline bool solve4(const double* a, double* b) {
    double a00 = a[0], a01 = a[1], a02 = a[2], a03 = a[3];
    double a10 = a[4], a11 = a[5], a12 = a[6], a13 = a[7];
    double a20 = a[8], a21 = a[9], a22 = a[10], a23 = a[11];
    double a30 = a[12], a31 = a[13], a32 = a[14], a33 = a[15];
    double b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3];

    // Col 0 pivot
    double best0 = pivotMagnitude(a00);
    int p0 = 0;
    const double abs10 = pivotMagnitude(a10);
    if (abs10 > best0) { best0 = abs10; p0 = 1; }
    const double abs20 = pivotMagnitude(a20);
    if (abs20 > best0) { best0 = abs20; p0 = 2; }
    const double abs30 = pivotMagnitude(a30);
    if (abs30 > best0) { best0 = abs30; p0 = 3; }
    if (!validPivot(best0))
        return false;

    if (p0 == 1) {
        swapEntries(a00, a10); swapEntries(a01, a11); swapEntries(a02, a12); swapEntries(a03, a13); swapEntries(b0, b1);
    } else if (p0 == 2) {
        swapEntries(a00, a20); swapEntries(a01, a21); swapEntries(a02, a22); swapEntries(a03, a23); swapEntries(b0, b2);
    } else if (p0 == 3) {
        swapEntries(a00, a30); swapEntries(a01, a31); swapEntries(a02, a32); swapEntries(a03, a33); swapEntries(b0, b3);
    }

    const double inv00 = 1.0 / a00;
    const double f10 = a10 * inv00;
    a11 -= f10 * a01; a12 -= f10 * a02; a13 -= f10 * a03; b1 -= f10 * b0;
    const double f20 = a20 * inv00;
    a21 -= f20 * a01; a22 -= f20 * a02; a23 -= f20 * a03; b2 -= f20 * b0;
    const double f30 = a30 * inv00;
    a31 -= f30 * a01; a32 -= f30 * a02; a33 -= f30 * a03; b3 -= f30 * b0;

    // Col 1 pivot
    double best1 = pivotMagnitude(a11);
    int p1 = 1;
    const double abs21 = pivotMagnitude(a21);
    if (abs21 > best1) { best1 = abs21; p1 = 2; }
    const double abs31 = pivotMagnitude(a31);
    if (abs31 > best1) { best1 = abs31; p1 = 3; }
    if (!validPivot(best1))
        return false;

    if (p1 == 2) {
        swapEntries(a11, a21); swapEntries(a12, a22); swapEntries(a13, a23); swapEntries(b1, b2);
    } else if (p1 == 3) {
        swapEntries(a11, a31); swapEntries(a12, a32); swapEntries(a13, a33); swapEntries(b1, b3);
    }

    const double inv11 = 1.0 / a11;
    const double f21 = a21 * inv11;
    a22 -= f21 * a12; a23 -= f21 * a13; b2 -= f21 * b1;
    const double f31 = a31 * inv11;
    a32 -= f31 * a12; a33 -= f31 * a13; b3 -= f31 * b1;

    // Col 2 pivot
    if (pivotMagnitude(a32) > pivotMagnitude(a22)) {
        swapEntries(a22, a32); swapEntries(a23, a33); swapEntries(b2, b3);
    }
    if (!validPivot(a22))
        return false;

    const double inv22 = 1.0 / a22;
    const double f32 = a32 * inv22;
    a33 -= f32 * a23; b3 -= f32 * b2;

    // Back substitution
    if (!validPivot(a33))
        return false;
    const double x3 = b3 / a33;
    const double x2 = (b2 - a23 * x3) * inv22;
    const double x1 = (b1 - a12 * x2 - a13 * x3) * inv11;
    const double x0 = (b0 - a01 * x1 - a02 * x2 - a03 * x3) * inv00;

    b[0] = x0;
    b[1] = x1;
    b[2] = x2;
    b[3] = x3;
    return true;
}

/// Generic Gaussian elimination with partial pivoting for arbitrary matrix dimension n.
inline bool solveGeneric(double* aData, double* bData, int n) {
    for (int k = 0; k < n; ++k) {
        int p = k;
        double best = pivotMagnitude(aData[k * n + k]);
        for (int i = k + 1; i < n; ++i) {
            const double val = pivotMagnitude(aData[i * n + k]);
            if (val > best) {
                best = val;
                p = i;
            }
        }
        if (!validPivot(best))
            return false;
        if (p != k) {
            double* rowP = aData + p * n;
            double* rowK = aData + k * n;
            for (int j = k; j < n; ++j)
                swapEntries(rowP[j], rowK[j]);
            swapEntries(bData[p], bData[k]);
        }
        const double invPiv = 1.0 / aData[k * n + k];
        const double* rowK = aData + k * n;
        const double bk = bData[k];
        for (int i = k + 1; i < n; ++i) {
            double* rowI = aData + i * n;
            const double f = rowI[k] * invPiv;
            if (f == 0.0)
                continue;
            for (int j = k + 1; j < n; ++j)
                rowI[j] -= f * rowK[j];
            bData[i] -= f * bk;
        }
    }
    for (int i = n - 1; i >= 0; --i) {
        const double* rowI = aData + i * n;
        double s = bData[i];
        for (int j = i + 1; j < n; ++j)
            s -= rowI[j] * bData[j];
        bData[i] = s / rowI[i];
    }
    return true;
}

/// Runtime dispatch: sizes N <= 4 (atomic primitives) route directly to hand-unrolled
/// register math; all larger coupled blocks route to the generic solver.
/// N = 2 is prioritized as the most frequent audio primitive (vacuum triodes, BJTs).
inline bool solveData(double* aData, double* bData, int n) {
    switch (n) {
    case 2:
        return solve2(aData, bData);
    case 1:
        return solve1(aData, bData);
    case 3:
        return solve3(aData, bData);
    case 4:
        return solve4(aData, bData);
    default:
        return solveGeneric(aData, bData, n);
    }
}

// ---------------------------------------------------------------------------
// LU factorization and solve, separated so one factorization can serve
// several right-hand sides (used by the static block solver and the reduced
// Newton fast path). Gaussian elimination with partial pivoting followed by
// O(N^2) forward/back substitution.
// ---------------------------------------------------------------------------

template <int N, typename T>
inline bool factorLUFixed(T* aData, int* piv) {
    constexpr int n = N;
    for (int k = 0; k < n; ++k) {
        int p = k;
        T best = pivotMagnitude(aData[k * n + k]);
        for (int i = k + 1; i < n; ++i) {
            const T val = pivotMagnitude(aData[i * n + k]);
            if (val > best) {
                best = val;
                p = i;
            }
        }
        if (!validPivot(best))
            return false;
        piv[k] = p;
        if (p != k) {
            T* rowP = aData + p * n;
            T* rowK = aData + k * n;
            for (int j = 0; j < n; ++j)
                swapEntries(rowP[j], rowK[j]);
        }
        const T invPiv = T(1) / aData[k * n + k];
        const T* rowK = aData + k * n;
        for (int i = k + 1; i < n; ++i) {
            T* rowI = aData + i * n;
            const T f = rowI[k] * invPiv;
            rowI[k] = f;
            if (f == T(0))
                continue;
            for (int j = k + 1; j < n; ++j)
                rowI[j] -= f * rowK[j];
        }
    }
    return true;
}

template <int N, typename T>
inline void solveLUFixed(const T* aData, const int* piv, T* bData) {
    constexpr int n = N;
    for (int k = 0; k < n; ++k) {
        const int p = piv[k];
        if (p != k)
            swapEntries(bData[p], bData[k]);
    }
    for (int i = 1; i < n; ++i) {
        const T* rowI = aData + i * n;
        T s = bData[i];
        for (int j = 0; j < i; ++j)
            s -= rowI[j] * bData[j];
        bData[i] = s;
    }
    for (int i = n - 1; i >= 0; --i) {
        const T* rowI = aData + i * n;
        T s = bData[i];
        for (int j = i + 1; j < n; ++j)
            s -= rowI[j] * bData[j];
        bData[i] = s / rowI[i];
    }
}

template <typename T>
inline bool factorLUGeneric(T* aData, int* piv, int n) {
    for (int k = 0; k < n; ++k) {
        int p = k;
        T best = pivotMagnitude(aData[k * n + k]);
        for (int i = k + 1; i < n; ++i) {
            const T val = pivotMagnitude(aData[i * n + k]);
            if (val > best) {
                best = val;
                p = i;
            }
        }
        if (!validPivot(best))
            return false;
        piv[k] = p;
        if (p != k) {
            T* rowP = aData + p * n;
            T* rowK = aData + k * n;
            for (int j = 0; j < n; ++j)
                swapEntries(rowP[j], rowK[j]);
        }
        const T invPiv = T(1) / aData[k * n + k];
        const T* rowK = aData + k * n;
        for (int i = k + 1; i < n; ++i) {
            T* rowI = aData + i * n;
            const T f = rowI[k] * invPiv;
            rowI[k] = f;
            if (f == T(0))
                continue;
            for (int j = k + 1; j < n; ++j)
                rowI[j] -= f * rowK[j];
        }
    }
    return true;
}

template <typename T>
inline void solveLUGeneric(const T* aData, const int* piv, T* bData, int n) {
    for (int k = 0; k < n; ++k) {
        const int p = piv[k];
        if (p != k)
            swapEntries(bData[p], bData[k]);
    }
    for (int i = 1; i < n; ++i) {
        const T* rowI = aData + i * n;
        T s = bData[i];
        for (int j = 0; j < i; ++j)
            s -= rowI[j] * bData[j];
        bData[i] = s;
    }
    for (int i = n - 1; i >= 0; --i) {
        const T* rowI = aData + i * n;
        T s = bData[i];
        for (int j = i + 1; j < n; ++j)
            s -= rowI[j] * bData[j];
        bData[i] = s / rowI[i];
    }
}

template <typename T>
inline bool factorLUData(T* aData, int* piv, int n) {
    switch (n) {
    case 1:  return factorLUFixed<1, T>(aData, piv);
    case 2:  return factorLUFixed<2, T>(aData, piv);
    case 3:  return factorLUFixed<3, T>(aData, piv);
    case 4:  return factorLUFixed<4, T>(aData, piv);
    case 5:  return factorLUFixed<5, T>(aData, piv);
    case 6:  return factorLUFixed<6, T>(aData, piv);
    case 7:  return factorLUFixed<7, T>(aData, piv);
    case 8:  return factorLUFixed<8, T>(aData, piv);
    case 9:  return factorLUFixed<9, T>(aData, piv);
    case 10: return factorLUFixed<10, T>(aData, piv);
    case 11: return factorLUFixed<11, T>(aData, piv);
    case 12: return factorLUFixed<12, T>(aData, piv);
    case 13: return factorLUFixed<13, T>(aData, piv);
    case 14: return factorLUFixed<14, T>(aData, piv);
    case 15: return factorLUFixed<15, T>(aData, piv);
    case 16: return factorLUFixed<16, T>(aData, piv);
    case 17: return factorLUFixed<17, T>(aData, piv);
    case 18: return factorLUFixed<18, T>(aData, piv);
    case 19: return factorLUFixed<19, T>(aData, piv);
    case 20: return factorLUFixed<20, T>(aData, piv);
    case 21: return factorLUFixed<21, T>(aData, piv);
    case 22: return factorLUFixed<22, T>(aData, piv);
    case 23: return factorLUFixed<23, T>(aData, piv);
    case 24: return factorLUFixed<24, T>(aData, piv);
    default: return factorLUGeneric(aData, piv, n);
    }
}

template <typename T>
inline void solveLUData(const T* aData, const int* piv, T* bData, int n) {
    switch (n) {
    case 1:  solveLUFixed<1, T>(aData, piv, bData); return;
    case 2:  solveLUFixed<2, T>(aData, piv, bData); return;
    case 3:  solveLUFixed<3, T>(aData, piv, bData); return;
    case 4:  solveLUFixed<4, T>(aData, piv, bData); return;
    case 5:  solveLUFixed<5, T>(aData, piv, bData); return;
    case 6:  solveLUFixed<6, T>(aData, piv, bData); return;
    case 7:  solveLUFixed<7, T>(aData, piv, bData); return;
    case 8:  solveLUFixed<8, T>(aData, piv, bData); return;
    case 9:  solveLUFixed<9, T>(aData, piv, bData); return;
    case 10: solveLUFixed<10, T>(aData, piv, bData); return;
    case 11: solveLUFixed<11, T>(aData, piv, bData); return;
    case 12: solveLUFixed<12, T>(aData, piv, bData); return;
    case 13: solveLUFixed<13, T>(aData, piv, bData); return;
    case 14: solveLUFixed<14, T>(aData, piv, bData); return;
    case 15: solveLUFixed<15, T>(aData, piv, bData); return;
    case 16: solveLUFixed<16, T>(aData, piv, bData); return;
    case 17: solveLUFixed<17, T>(aData, piv, bData); return;
    case 18: solveLUFixed<18, T>(aData, piv, bData); return;
    case 19: solveLUFixed<19, T>(aData, piv, bData); return;
    case 20: solveLUFixed<20, T>(aData, piv, bData); return;
    case 21: solveLUFixed<21, T>(aData, piv, bData); return;
    case 22: solveLUFixed<22, T>(aData, piv, bData); return;
    case 23: solveLUFixed<23, T>(aData, piv, bData); return;
    case 24: solveLUFixed<24, T>(aData, piv, bData); return;
    default: solveLUGeneric(aData, piv, bData, n); return;
    }
}

// Columns padded to whole vectors, L and U apart with zeros where the other lives: every loop runs over full blocks.
constexpr int kLanes = 4;
inline void subtractBlocks(double* LIVEWDF_KERNEL_RESTRICT x, const double* LIVEWDF_KERNEL_RESTRICT y, double f, int from, int to) {
    for (int b = from & ~(kLanes - 1); b < to; b += kLanes)
        for (int l = 0; l < kLanes; ++l)
            x[b + l] -= f * y[b + l];
}

// Ones from the middle on. A row range is masked with it, as writing single numbers into a column that the next load takes
// as a whole vector stalls that load.
struct UnitStep {
    double at[128]{};
    constexpr UnitStep() {
        for (int i = 64; i < 128; ++i)
            at[i] = 1.0;
    }
};
inline constexpr UnitStep kUnitStep;

template <int N>
inline bool factorPlainFixed(const double* matrix, double* LIVEWDF_KERNEL_RESTRICT out, int size) {
    const int n = N ? N : size, p = (n + kLanes - 1) & ~(kLanes - 1);
    double* LIVEWDF_KERNEL_RESTRICT lower = out;
    double* LIVEWDF_KERNEL_RESTRICT upper = out + n * p;
    double* LIVEWDF_KERNEL_RESTRICT inverse = upper + n * p;
    for (int c = 0; c < n; ++c) {
        for (int r = 0; r < n; ++r)
            upper[c * p + r] = matrix[r * n + c];
        for (int r = n; r < p; ++r)
            upper[c * p + r] = 0.0;
    }
    for (int k = 0; k < n; ++k) {
        double* column = upper + k * p;
        const double pivot = column[k];
        if (!(pivotMagnitude(pivot) > .05 && pivotMagnitude(pivot) <= DBL_MAX))
            return false;
        const double inv = inverse[k] = 1.0 / pivot;
        double* l = lower + k * p;
        const double *below = kUnitStep.at + 63 - k, *from = below + 1;
        for (int b = 0; b < p; ++b) {
            l[b] = column[b] * inv * below[b];
            column[b] -= column[b] * from[b];
        }
        // Stages in signal order hardly feed back: their entries right of the diagonal block are zero.
        for (int c = k + 1; c < n; ++c)
            if (const double u = upper[c * p + k]; pivotMagnitude(u) > 1e-14)
                subtractBlocks(upper + c * p, l, u, k + 1, p);
    }
    return true;
}

template <int N>
inline void solvePlainFixed(const double* factors, double* rhs, int size) {
    const int n = N ? N : size, p = (n + kLanes - 1) & ~(kLanes - 1);
    const double *upper = factors + n * p, *inverse = upper + n * p;
    double x[64];
    for (int r = 0; r < p; ++r)
        x[r] = r < n ? rhs[r] : 0.0;
    for (int k = 0; k + 1 < n; ++k)
        subtractBlocks(x, factors + k * p, x[k], k + 1, p);
    for (int k = n - 1; k >= 0; --k) {
        rhs[k] = x[k] * inverse[k];
        subtractBlocks(x, upper + k * p, rhs[k], 0, k);
    }
}

template <int N = 24>
inline bool factorPlainData(const double* a, double* out, int n) {
    if constexpr (N == 0)
        return factorPlainFixed<0>(a, out, n);
    else
        return n == N ? factorPlainFixed<N>(a, out, n) : factorPlainData<N - 1>(a, out, n);
}

template <int N = 24>
inline void solvePlainData(const double* a, double* b, int n) {
    if constexpr (N == 0)
        solvePlainFixed<0>(a, b, n);
    else
        n == N ? solvePlainFixed<N>(a, b, n) : solvePlainData<N - 1>(a, b, n);
}

/// next = own * x + other * (x, each pair swapped) + the sources' rows of `drive`, over `modes` numbers, a multiple of four.
template <typename T, int Lanes>
inline void stepModes(const T* own, const T* other, const T* drive, const T* x, T* next, int modes, int sources) {
    for (int b = 0; b < modes; b += Lanes) {
        T sum[Lanes];
        for (int l = 0; l < Lanes; ++l)
            sum[l] = own[b + l] * x[b + l] + other[b + l] * x[b + (l ^ 1)];
        for (int s = 0; s < sources; ++s)
            for (int l = 0; l < Lanes; ++l)
                sum[l] += drive[s * modes + b + l] * x[modes + s];
        for (int l = 0; l < Lanes; ++l)
            next[b + l] = sum[l];
    }
}

/// The single-precision trial's kernels: a map's panels added up in `out`, the mode step, and a Newton step's solve.
inline void addPanelsF(const TransferPanel* panels, std::size_t count, const float* values, const int* columns, const float* x, float* out) {
    for (std::size_t i = 0; i < count; ++i) {
        const auto& panel = panels[i];
        float sums[transferPanelWidth]{};
        const float* coeff = values + panel.valueStart;
        const int* cols = columns + panel.colStart;
        for (int j = 0; j < panel.colCount; ++j, coeff += transferPanelWidth)
            for (int l = 0; l < transferPanelWidth; ++l) sums[l] += coeff[l] * x[cols[j]];
        for (int l = 0; l < transferPanelWidth; ++l) out[panel.node + l] += sums[l];
    }
}

inline void movedF(const double* x, const double* at, float* moved, int n) {
    for (int i = 0; i < n; ++i) moved[i] = float(x[i] - at[i]);
}

}  // namespace
}  // namespace wdf::detail::dense
