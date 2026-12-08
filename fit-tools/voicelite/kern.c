// ladder4's per-sample recursion (modules/ladder4.py run_ladder) in C for the finite-difference fit: torch autograd through
// a 4800-sample per-sample loop costs about a minute per gradient. Same arithmetic, same order.
#include <math.h>

void ladder(int n, const double* x, const double* g, const double* k, const double* sat, double* s, double* d, double* y4) {
    for (int t = 0; t < n; ++t) {
        double a[4], b[4];
        for (int i = 0; i < 4; ++i) {
            const double z = sat[i] * d[i];
            const double tn = fabs(z) < 1e-4 ? 1 - z * z / 3 : tanh(z) / z;
            const double den = 1 + g[t] * tn;
            a[i] = g[t] * tn / den;
            b[i] = s[i] / den;
        }
        const double A = a[0] * a[1] * a[2] * a[3];
        const double B = a[3] * a[2] * a[1] * b[0] + a[3] * a[2] * b[1] + a[3] * b[2] + b[3];
        const double y4lin = (A * x[t] + B) / (1 + k[t] * A);
        double prev = x[t] - k[t] * y4lin, p = prev;
        for (int i = 0; i < 4; ++i) {
            p = a[i] * p + b[i];
            const double v = tanh(sat[i] * (prev - p)) / sat[i];
            const double y = g[t] * v + s[i];
            s[i] = s[i] + 2 * g[t] * v;
            d[i] = prev - y;
            prev = y;
        }
        y4[t] = prev;
    }
}
