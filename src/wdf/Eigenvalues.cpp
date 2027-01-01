#include "wdf/Eigenvalues.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace wdf {

// Eigenvalues of the row-major n x n matrix: balance, reduce to Hessenberg form, then shifted QR
// (EISPACK balanc, elmhes and hqr, as in Numerical Recipes). Empty when QR does not converge.
std::vector<Complex> eigenvalues(std::vector<double> matrix, int n) {
    const auto a = [&](int i, int j) -> double& { return matrix[static_cast<size_t>(i * n + j)]; };
    for (bool balanced = false; !balanced;) {
        balanced = true;
        for (int i = 0; i < n; ++i) {
            double r = 0., c = 0.;
            for (int j = 0; j < n; ++j)
                if (j != i) {
                    c += std::abs(a(j, i));
                    r += std::abs(a(i, j));
                }
            if (c <= 0. || r <= 0.)
                continue;
            double g = r / 2., f = 1.;
            const double s = c + r;
            for (; c < g; c *= 4.) f *= 2.;
            for (g = r * 2.; c > g; c /= 4.) f /= 2.;
            if ((c + r) / f < .95 * s) {
                balanced = false;
                for (int j = 0; j < n; ++j) a(i, j) /= f;
                for (int j = 0; j < n; ++j) a(j, i) *= f;
            }
        }
    }
    for (int m = 1; m < n - 1; ++m) {
        double x = 0.;
        int pivot = m;
        for (int j = m; j < n; ++j)
            if (std::abs(a(j, m - 1)) > std::abs(x)) {
                x = a(j, m - 1);
                pivot = j;
            }
        if (pivot != m) {
            for (int j = m - 1; j < n; ++j) std::swap(a(pivot, j), a(m, j));
            for (int j = 0; j < n; ++j) std::swap(a(j, pivot), a(j, m));
        }
        if (std::abs(x) <= 0.)
            continue;
        for (int i = m + 1; i < n; ++i) {
            const double y = a(i, m - 1) / x;
            a(i, m - 1) = 0.;
            if (std::abs(y) <= 0.)
                continue;
            for (int j = m; j < n; ++j) a(i, j) -= y * a(m, j);
            for (int j = 0; j < n; ++j) a(j, m) += y * a(j, i);
        }
    }

    std::vector<Complex> roots(static_cast<size_t>(n));
    const auto root = [&](int i) -> Complex& { return roots[static_cast<size_t>(i)]; };
    const auto sign = [](double magnitude, double of) { return of >= 0. ? std::abs(magnitude) : -std::abs(magnitude); };
    constexpr double eps = std::numeric_limits<double>::epsilon();
    double norm = 0., t = 0.;
    for (int i = 0; i < n; ++i)
        for (int j = std::max(i - 1, 0); j < n; ++j)
            norm += std::abs(a(i, j));
    for (int nn = n - 1; nn >= 0;) {
        int its = 0, l = 0;
        do {
            for (l = nn; l > 0; --l) {
                double s = std::abs(a(l - 1, l - 1)) + std::abs(a(l, l));
                if (s <= 0.) s = norm;
                if (std::abs(a(l, l - 1)) <= eps * s) {
                    a(l, l - 1) = 0.;
                    break;
                }
            }
            double x = a(nn, nn);
            if (l == nn) {
                root(nn--) = x + t;
                continue;
            }
            double y = a(nn - 1, nn - 1), w = a(nn, nn - 1) * a(nn - 1, nn);
            if (l == nn - 1) {
                const double p = .5 * (y - x), q = p * p + w;
                double z = std::sqrt(std::abs(q));
                x += t;
                if (q >= 0.) {
                    z = p + sign(z, p);
                    root(nn - 1) = root(nn) = x + z;
                    if (std::abs(z) > 0.) root(nn) = x - w / z;
                } else {
                    root(nn) = Complex(x + p, -z);
                    root(nn - 1) = std::conj(root(nn));
                }
                nn -= 2;
                continue;
            }
            if (its == 300)  // the Massive Passive needs more than the usual 30
                return {};
            if (its > 0 && its % 10 == 0) {
                t += x;
                for (int i = 0; i <= nn; ++i) a(i, i) -= x;
                const double s = std::abs(a(nn, nn - 1)) + std::abs(a(nn - 1, nn - 2));
                y = x = .75 * s;
                w = -.4375 * s * s;
            }
            ++its;
            int m = nn - 2;
            double p = 0., q = 0., r = 0., z = 0.;
            for (; m >= l; --m) {
                z = a(m, m);
                r = x - z;
                double s = y - z;
                p = (r * s - w) / a(m + 1, m) + a(m, m + 1);
                q = a(m + 1, m + 1) - z - r - s;
                r = a(m + 2, m + 1);
                s = std::abs(p) + std::abs(q) + std::abs(r);
                p /= s;
                q /= s;
                r /= s;
                if (m == l)
                    break;
                const double u = std::abs(a(m, m - 1)) * (std::abs(q) + std::abs(r));
                const double v = std::abs(p) * (std::abs(a(m - 1, m - 1)) + std::abs(z) + std::abs(a(m + 1, m + 1)));
                if (u <= eps * v)
                    break;
            }
            for (int i = m; i < nn - 1; ++i) {
                a(i + 2, i) = 0.;
                if (i != m) a(i + 2, i - 1) = 0.;
            }
            for (int k = m; k < nn; ++k) {
                if (k != m) {
                    p = a(k, k - 1);
                    q = a(k + 1, k - 1);
                    r = k + 1 != nn ? a(k + 2, k - 1) : 0.;
                    if ((x = std::abs(p) + std::abs(q) + std::abs(r)) > 0.) {
                        p /= x;
                        q /= x;
                        r /= x;
                    }
                }
                const double s = sign(std::sqrt(p * p + q * q + r * r), p);
                if (std::abs(s) <= 0.)
                    continue;
                if (k == m) {
                    if (l != m) a(k, k - 1) = -a(k, k - 1);
                } else {
                    a(k, k - 1) = -s * x;
                }
                p += s;
                x = p / s;
                y = q / s;
                z = r / s;
                q /= p;
                r /= p;
                for (int j = k; j <= nn; ++j) {
                    p = a(k, j) + q * a(k + 1, j);
                    if (k + 1 != nn) {
                        p += r * a(k + 2, j);
                        a(k + 2, j) -= p * z;
                    }
                    a(k + 1, j) -= p * y;
                    a(k, j) -= p * x;
                }
                for (int i = l; i <= std::min(nn, k + 3); ++i) {
                    p = x * a(i, k) + y * a(i, k + 1);
                    if (k + 1 != nn) {
                        p += z * a(i, k + 2);
                        a(i, k + 2) -= p * r;
                    }
                    a(i, k + 1) -= p * q;
                    a(i, k) -= p;
                }
            }
        } while (l + 1 < nn);
    }
    return roots;
}

// By Gaussian elimination with partial pivoting.
std::vector<Complex> resolvent(const std::vector<double>& a, const std::vector<double>& b, size_t n, Complex z, size_t below) {
    const size_t columns = b.size() / n, width = n + columns;
    std::vector<Complex> m(n * width);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j)
            m[i * width + j] = (i == j ? z : Complex{}) - a[i * n + j];
        for (size_t c = 0; c < columns; ++c) m[i * width + n + c] = b[i * columns + c];
    }
    for (size_t k = 0; k < n; ++k) {
        const size_t end = std::min(n, k + 1 + below);
        size_t pivot = k;
        for (size_t i = k + 1; i < end; ++i)
            if (std::abs(m[i * width + k]) > std::abs(m[pivot * width + k])) pivot = i;
        for (size_t j = k; j < width; ++j) std::swap(m[k * width + j], m[pivot * width + j]);
        for (size_t i = k + 1; i < end; ++i) {
            const Complex f = m[i * width + k] / m[k * width + k];
            for (size_t j = k; j < width; ++j) m[i * width + j] -= f * m[k * width + j];
        }
    }
    std::vector<Complex> x(n * columns);
    for (size_t c = 0; c < columns; ++c)
        for (size_t i = n; i-- > 0;) {
            Complex sum = m[i * width + n + c];
            for (size_t j = i + 1; j < n; ++j) sum -= m[i * width + j] * x[j * columns + c];
            x[i * columns + c] = sum / m[i * width + i];
        }
    return x;
}

}  // namespace wdf
