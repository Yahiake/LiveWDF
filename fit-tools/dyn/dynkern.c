/* Sample loops for fit_dyn.py with their exact adjoints (ctypes; gcc -O2 -shared -fPIC).
 * Batched: B rows of N samples, row-major. */
#include <stddef.h>

/* Gain smoother in dB: g[n] = g[n-1] + a (t[n] - g[n-1]), a = down[b] when the target is below, else up[b]. */
void smooth_fwd(const double* t, double* g, const double* down, const double* up, const double* g0, int B, int N) {
    for (int b = 0; b < B; ++b) {
        const double* tb = t + (size_t)b * N;
        double* gb = g + (size_t)b * N;
        double s = g0[b];
        for (int n = 0; n < N; ++n) {
            const double a = tb[n] < s ? down[b] : up[b];
            s += a * (tb[n] - s);
            gb[n] = s;
        }
    }
}

void smooth_bwd(const double* t, const double* g, const double* down, const double* up, const double* g0,
                const double* lam, double* dt, double* ddown, double* dup, int B, int N) {
    for (int b = 0; b < B; ++b) {
        const double* tb = t + (size_t)b * N;
        const double* gb = g + (size_t)b * N;
        const double* lb = lam + (size_t)b * N;
        double* db = dt + (size_t)b * N;
        double mu = 0.0, sd = 0.0, su = 0.0, anext = 0.0;
        for (int n = N - 1; n >= 0; --n) {
            const double prev = n ? gb[n - 1] : g0[b];
            const int isDown = tb[n] < prev;
            const double a = isDown ? down[b] : up[b];
            mu = lb[n] + (1.0 - anext) * mu;
            db[n] = a * mu;
            if (isDown) sd += mu * (tb[n] - prev); else su += mu * (tb[n] - prev);
            anext = a;
        }
        ddown[b] = sd;
        dup[b] = su;
    }
}

/* Biquad, transposed direct form II: y = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2) x; c = [b0 b1 b2 a1 a2] per row. */
void biquad_fwd(const double* x, double* y, const double* c, int B, int N) {
    for (int b = 0; b < B; ++b) {
        const double* k = c + 5 * b;
        const double* xb = x + (size_t)b * N;
        double* yb = y + (size_t)b * N;
        double z1 = 0, z2 = 0;
        for (int n = 0; n < N; ++n) {
            const double out = k[0] * xb[n] + z1;
            z1 = k[1] * xb[n] - k[3] * out + z2;
            z2 = k[2] * xb[n] - k[4] * out;
            yb[n] = out;
        }
    }
}

/* Adjoint: v = lam run backwards through 1/A; dx = backwards B * v; dc from v against x and y. */
void biquad_bwd(const double* x, const double* y, const double* c, const double* lam, double* dx, double* dc,
                int B, int N) {
    for (int b = 0; b < B; ++b) {
        const double* k = c + 5 * b;
        const double* xb = x + (size_t)b * N;
        const double* yb = y + (size_t)b * N;
        const double* lb = lam + (size_t)b * N;
        double* dxb = dx + (size_t)b * N;
        double v1 = 0, v2 = 0; /* v[n+1], v[n+2] */
        double g0 = 0, g1 = 0, g2 = 0, h1 = 0, h2 = 0;
        for (int n = N - 1; n >= 0; --n) {
            const double v = lb[n] - k[3] * v1 - k[4] * v2;
            dxb[n] = k[0] * v + k[1] * v1 + k[2] * v2;
            g0 += v * xb[n];
            if (n >= 1) { g1 += v * xb[n - 1]; h1 -= v * yb[n - 1]; }
            if (n >= 2) { g2 += v * xb[n - 2]; h2 -= v * yb[n - 2]; }
            v2 = v1;
            v1 = v;
        }
        double* d = dc + 5 * b;
        d[0] = g0; d[1] = g1; d[2] = g2; d[3] = h1; d[4] = h2;
    }
}

/* Leaky peak detector, a capacitor charged through a diode and drained all the time:
 * s[n] = s[n-1] + up[b] max(r[n] - s[n-1], 0) - down[b] s[n-1]. */
void leak_fwd(const double* r, double* s, const double* down, const double* up, int B, int N) {
    for (int b = 0; b < B; ++b) {
        const double* rb = r + (size_t)b * N;
        double* sb = s + (size_t)b * N;
        double v = 0.0;
        for (int n = 0; n < N; ++n) {
            const double d = rb[n] - v;
            v += (d > 0 ? up[b] * d : 0.0) - down[b] * v;
            sb[n] = v;
        }
    }
}

void leak_bwd(const double* r, const double* s, const double* down, const double* up, const double* lam,
              double* dr, double* ddown, double* dup, int B, int N) {
    for (int b = 0; b < B; ++b) {
        const double* rb = r + (size_t)b * N;
        const double* sb = s + (size_t)b * N;
        const double* lb = lam + (size_t)b * N;
        double* drb = dr + (size_t)b * N;
        double mu = 0.0, sd = 0.0, su = 0.0, keep = 1.0;
        for (int n = N - 1; n >= 0; --n) {
            const double prev = n ? sb[n - 1] : 0.0;
            const int on = rb[n] - prev > 0;
            mu = lb[n] + keep * mu;
            drb[n] = on ? up[b] * mu : 0.0;
            if (on) su += mu * (rb[n] - prev);
            sd -= mu * prev;
            keep = 1.0 - down[b] - (on ? up[b] : 0.0);
        }
        ddown[b] = sd;
        dup[b] = su;
    }
}
