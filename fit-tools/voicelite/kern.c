// ladder4's per-sample recursion (modules/ladder4.py run_ladder) in C for the finite-difference fits: torch autograd through
// a 4800-sample per-sample loop costs about a minute per gradient. Same arithmetic, same order.
#include <math.h>

void ladder(int n, const double* x, const double* g, const double* c1, const double* k, const double* sat, double* s, double* d,
            double* y4) {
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
            s[i] = y + c1[t] * v;
            d[i] = prev - y;
            prev = y;
        }
        y4[t] = prev;
    }
}

// The lead-lag after the loop: the matched one-pole at fp, then the inverse of the matched one-pole at fz.
void leadlag(int n, const double* u, const double* kp, const double* bp, const double* pp, const double* kz, const double* bz,
             const double* pz, double* st, double* out) {
    double u1 = st[0], v1 = st[1], w1 = st[2];
    for (int t = 0; t < n; ++t) {
        const double v = kp[t] * (u[t] + bp[t] * u1) + pp[t] * v1;
        const double w = (v - pz[t] * v1) / kz[t] - bz[t] * w1;
        u1 = u[t], v1 = v, w1 = w;
        out[t] = w;
    }
    st[0] = u1, st[1] = v1, st[2] = w1;
}
