/* Sample loops for fit_dyn.py with their exact adjoints (ctypes; gcc -O2 -shared -fPIC).
 * Batched: B rows of N samples, row-major. */
#include <math.h>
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

/* DynamicsLight::processWhole's sample loop with its exact adjoint (truncated BPTT through the closed loop): the control
 * a sample sets keys the next sample's gain cell (photo cells or volts -> table), after = cell * a, then the sense chain
 * (fixed sense high-pass, the detector's high-pass and peak, gain, tanh clip, soft diode), the attack/release level and
 * the knotted map. Python model only: a slow state on the level (L = max(level, share * slow), slow a symmetric one-pole
 * on the level) and a gate hold (samples) with hysteresis (the open curve reads the level shifted by hyst).
 * sc = clip, diode, sharpness, share, hyst. photo per cell: dark, span, reference, gamma, attack mix, release mix. */
enum { T_KEY, T_T, T_I, T_CEL, T_AF, T_S1, T_H, T_P, T_V, T_M, T_OVER, T_R, T_LV, T_LV2, T_LM, T_FL, NT };

static double map_at(int J, const double* kn, const double* sl, double q, double L, double* dL) {
    double c = q, d = 0;
    for (int j = 0; j < J; ++j) {
        const double w = j + 1 < J ? kn[j + 1] - kn[j] : 1e300, u = L - kn[j];
        if (u > 0) { c += sl[j] * (u < w ? u : w); if (u < w) d += sl[j]; }
    }
    if (dL) *dL = d;
    return c;
}

static double bq(const double* k, double x, double* z) {
    const double y = k[0] * x + z[0];
    z[0] = k[1] * x - k[3] * y + z[1];
    z[1] = k[2] * x - k[4] * y;
    return y;
}

void loop_fwd(int B, int N, int K, int P, int J, int hold, const double* sc, const double* a, const double* grid,
              const double* cg, const double* photo, const double* shp, const double* hp, const double* pk,
              const double* gain, const double* att, const double* rel, const double* q, const double* kn,
              const double* sl, const double* mix2, const double* c0, const double* lv0, const double* G0,
              double* after, double* ctl, double* cel, double* tape, double* ptape) {
    const double clip = sc[0], diode = sc[1], sharp = sc[2], share = sc[3], hyst = sc[4];
    const int hi = cg[K - 1] > cg[0];
    for (int b = 0; b < B; ++b) {
        double c = c0[b], lv = lv0[b], lv2 = lv0[b], z0[2] = {0, 0}, z1[2] = {0, 0}, z2[2] = {0, 0}, G[16];
        int hc = 0, open = 0;
        for (int p = 0; p < P; ++p) G[p] = G0[b * P + p];
        for (int n = 0; n < N; ++n) {
            const size_t o = (size_t)b * N + n;
            double tb[NT], *tp = tape ? tape + o * NT : tb;  /* no tape: a forward-only run */
            double key = c;
            if (P) {
                double tot = 0;
                for (int p = 0; p < P; ++p) {
                    const double* ph = photo + 6 * p;
                    double u = c / ph[2]; u = u < 0 ? 0 : u > 1 ? 1 : u;
                    const double tg = ph[0] + ph[1] * pow(u, ph[3]);
                    if (ptape) { ptape[(o * P + p) * 2] = G[p]; ptape[(o * P + p) * 2 + 1] = tg; }
                    G[p] += (tg > G[p] ? ph[4] : ph[5]) * (tg - G[p]);
                    tot += G[p];
                }
                key = log(tot);
            }
            int i = 1;
            while (i < K - 1 && grid[i] <= key) ++i;
            double t = (key - grid[i - 1]) / (grid[i] - grid[i - 1]);
            t = t < 0 ? 0 : t > 1 ? 1 : t;
            const double ce = cg[i - 1] + t * (cg[i] - cg[i - 1]);
            ctl[o] = c; cel[o] = ce;
            const double af = ce * a[o];
            after[o] = af;
            const double s1 = bq(shp, af, z0), h = bq(hp, s1, z1), pp = bq(pk + 5 * b, h, z2);
            const double d = gain[b] * pp, v = clip * tanh(d / clip), m = sqrt(v * v + 1e-8), over = (m - diode) * sharp;
            const double r = (over > 30 ? over : log1p(exp(over))) / sharp;
            int fl = 0;
            if (r > lv) { fl |= 1; hc = hold; } else if (hc > 0) { --hc; fl |= 2; }
            tp[T_LV] = lv; tp[T_LV2] = lv2;
            if (!(fl & 2)) lv += ((fl & 1) ? att[b] : rel[b]) * (r - lv);
            double L = lv;
            if (mix2) {
                lv2 += mix2[b] * (lv - lv2);
                if (share * lv2 > lv) { L = share * lv2; fl |= 8; }
            }
            double Lm = L;
            if (hyst > 0 && !P) {
                const double cO = map_at(J, kn, sl, q[b], L, 0), cS = map_at(J, kn, sl, q[b], L + hyst, 0);
                if (!open && (hi ? cO >= grid[K - 1] : cO <= grid[0])) open = 1;
                else if (open && (hi ? cS <= grid[0] : cS >= grid[K - 1])) open = 0;
                if (open) { Lm = L + hyst; fl |= 4; }
            }
            c = map_at(J, kn, sl, q[b], Lm, 0);
            tp[T_KEY] = key; tp[T_T] = t; tp[T_I] = i; tp[T_CEL] = ce; tp[T_AF] = af; tp[T_S1] = s1; tp[T_H] = h; tp[T_P] = pp;
            tp[T_V] = v; tp[T_M] = m; tp[T_OVER] = over; tp[T_R] = r; tp[T_LM] = Lm; tp[T_FL] = fl;
        }
    }
}

/* One biquad step backwards: ly = adjoint of y at this step, l = adjoints of the state after it (in/out). */
static double bq_bwd(const double* k, double x, double y, double ly, double* l, double* dk) {
    const double lt = ly - k[3] * l[0] - k[4] * l[1];
    const double lx = k[0] * lt + k[1] * l[0] + k[2] * l[1];
    dk[0] += lt * x; dk[1] += l[0] * x; dk[2] += l[1] * x; dk[3] -= l[0] * y; dk[4] -= l[1] * y;
    l[1] = l[0]; l[0] = lt;
    return lx;
}

void loop_bwd(int B, int N, int K, int P, int J, const double* sc, const double* a, const double* grid,
              const double* cg, const double* photo, const double* shp, const double* hp, const double* pk,
              const double* gain, const double* att, const double* rel, const double* q, const double* kn,
              const double* sl, const double* mix2, const double* ctl, const double* tape, const double* ptape,
              const double* gafter, const double* gctl, const double* gcel,
              double* da, double* dcg, double* dhp, double* dpk, double* dgain, double* dsc, double* datt, double* drel,
              double* dq, double* dsl, double* dmix2) {
    const double clip = sc[0], share = sc[3];
    double dshp[5] = {0};
    for (int b = 0; b < B; ++b) {
        double lc = 0, llv = 0, llv2 = 0, l0[2] = {0, 0}, l1[2] = {0, 0}, l2[2] = {0, 0}, lG[16] = {0};
        for (int n = N - 1; n >= 0; --n) {
            const size_t o = (size_t)b * N + n;
            const double* tp = tape + o * NT;
            const int fl = (int)tp[T_FL];
            /* the map: lc is the adjoint of the control this sample set */
            double dLm;
            map_at(J, kn, sl, q[b], tp[T_LM], &dLm);
            dq[b] += lc;
            for (int j = 0; j < J; ++j) {
                const double w = j + 1 < J ? kn[j + 1] - kn[j] : 1e300, u = tp[T_LM] - kn[j];
                if (u > 0) dsl[j] += lc * (u < w ? u : w);
            }
            const double lL = lc * dLm;
            /* level and slow state (after update: lv_new, lv2_new) */
            const double lvp = tp[T_LV], lv2p = tp[T_LV2], r = tp[T_R];
            const double mix = (fl & 1) ? att[b] : rel[b];
            const double lvn = (fl & 2) ? lvp : lvp + mix * (r - lvp);
            double lln = llv, l2n = llv2;
            if (mix2) {
                if (fl & 8) { l2n += lL * share; dsc[3] += lL * (lv2p + mix2[b] * (lvn - lv2p)); } else lln += lL;
                dmix2[b] += l2n * (lvn - lv2p);
                lln += l2n * mix2[b];
                llv2 = l2n * (1 - mix2[b]);
            } else lln += lL;
            double lr = 0;
            if (fl & 2) llv = lln;
            else {
                lr = lln * mix;
                llv = lln * (1 - mix);
                if (fl & 1) datt[b] += lln * (r - lvp); else drel[b] += lln * (r - lvp);
            }
            /* diode, clip, gain */
            const double over = tp[T_OVER], sg = over > 30 ? 1 : 1 / (1 + exp(-over));
            const double lm = lr * sg;
            dsc[1] -= lr * sg;
            const double v = tp[T_V], lv_ = lm * v / tp[T_M];
            const double d = gain[b] * tp[T_P], u = d / clip, th = v / clip, dth = 1 - th * th;
            const double ld = lv_ * dth;
            dsc[0] += lv_ * (th - u * dth);
            dgain[b] += ld * tp[T_P];
            const double lp = ld * gain[b];
            const double lh = bq_bwd(pk + 5 * b, tp[T_H], tp[T_P], lp, l2, dpk + 5 * b);
            const double ls1 = bq_bwd(hp, tp[T_S1], tp[T_H], lh, l1, dhp);
            const double laf = bq_bwd(shp, tp[T_AF], tp[T_S1], ls1, l0, dshp) + gafter[o];
            const double lce = laf * a[o] + gcel[o];
            da[o] = laf * tp[T_CEL];
            const int i = (int)tp[T_I];
            const double t = tp[T_T];
            dcg[i - 1] += lce * (1 - t); dcg[i] += lce * t;
            double lkey = (t > 0 && t < 1) ? lce * (cg[i] - cg[i - 1]) / (grid[i] - grid[i - 1]) : 0;
            double lctl = gctl[o];
            if (P) {
                double tot = exp(tp[T_KEY]);
                for (int p = 0; p < P; ++p) {
                    const double* ph = photo + 6 * p;
                    const double Gp = ptape[(o * P + p) * 2], tg = ptape[(o * P + p) * 2 + 1], am = tg > Gp ? ph[4] : ph[5];
                    const double lGn = lkey / tot + lG[p];
                    lG[p] = lGn * (1 - am);
                    const double uu = ctl[o] / ph[2];
                    if (uu > 0 && uu < 1) lctl += lGn * am * ph[1] * ph[3] * pow(uu, ph[3] - 1) / ph[2];
                }
            } else lctl += lkey;
            lc = lctl;  /* this sample's control came from the previous sample's map */
        }
    }
    (void)dshp;
}
