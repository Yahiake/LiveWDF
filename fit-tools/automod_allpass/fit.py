"""Phaser Lite prototype: fit a small audio model driven by the circuit's own recorded LFO voltage (teacher-forced).
Model per sample, coefficients moving every sample:
  u = in_biquad(x)
  f_i = 2 ** (curve(c) + offset_i)          c = the LFO control normalised; curve = piecewise linear, KNOTS knots
  a_i = (tan(pi f_i / fs) - 1) / (tan(pi f_i / fs) + 1),   all-pass y = a v + s, s' = v - a y   (stages 1..4)
  --loop-hp N: N learned first-order highpasses inside the feedback loop, ahead of the stages (the circuit's input coupling
    sits inside the Color loop); the dry tap follows it
  --cap-state: stages as trapezoidal one-poles whose state is the capacitor voltage, lp = (G v + s) / (1 + G), G = tan(pi f / fs),
    y = k1 lp - k2 v with (k1, k2) per stage (all-pass: 2, 1); --stage-slope: each stage's log-frequency law gets its own slope
  --thump 1: LFO thump = (biquad + biquad)(normalised control) x gain per Color, added before the out biquad (replaces --leak);
    --thump 2 adds a third biquad on the control's square
  --color-gain: input gain per Color (switching the feedback network in loads the input node)
  --stage-gain: each stage first order with gain 1 at DC and a learned h_i at Nyquist (all-pass: h = -1)
  feedback around stages 1..K without a delay: y_K = (D u + S) / (1 - g D), w = u + g y_K, then each stage updated once
  out = out_biquad(dry * w + y_4 + leak_0 c + leak_1 lowpass_0.5Hz(c))   (--dry-raw: dry * x)          (dry, leak: variant switches; g = g[Color])
Loss: per-piece ESR (level balanced, floor 15 dB under the mean piece) + 2048-point log-mel L1, scored after an 8192-sample lead-in.
  fit.py <variant name> [--tap 3|4] [--dry [--dry-raw]] [--leak] [--clip] [--stage-gain] [--loop-hp 1|2] [--thump 1|2] [--cap-state [--stage-slope]] [--color-gain] [--polarity]     writes params/<variant>.json and appends LEDGER.md
  fit.py <variant> <same flags> --validate     validates a saved fit (when val/ was not rendered yet at fit time)
Level-dependence copy (level-dependence-2026-12-03): data from ../modulation-2026-12-03 (DATA), params/LEDGER here (OUT).
  --init <name>: start from params/<name>.pt (here, else the shipped folder), no init sweep; trains only the new parameters
    unless --free (then everything the shipped flags train, plus the new ones)
  --v1 after|before|both [--v1clip sym|asym] [--fir N]: gain -> clip -> gain -> N-tap FIR, after the out biquad / before the in
    biquad; clip slope 1 at 0, so a small gain starts near the shipped model; asym = tanh(g x + b) - tanh(b)
  --v2 k|kq|kabs: per stage the normalised control gets k_i m_i (+ q_i m_i^2 or q_i |m_i|), m_i = the stage's JFET node
    (stage input + output) / 2 one sample late; k = q = 0 reproduces the shipped model
  --score: score a saved fit against the plugin Full renders (verify/), writes params/<name>.score.json and a LEDGER row"""
import sys, os, json, time, ctypes, subprocess, tempfile, numpy as np, scipy.signal, torch, torch.nn.functional as F, torchaudio.functional as AF
from pathlib import Path

# automod copy: data and params in $WORK (one device), control = the cut's own output (CAL_A, CAL_B: Full's node = A cut + B)
# LAG_RISE_S / LAG_FALL_S / LAG_GAMMA: photocells lag their light, the control volts to the gamma (rising / falling, one pole
# each, as ModulationLite plays it);
# --no-loop: loop gain held at 0; --color-dry: the dry blend per Color (a switch only in the audio path); --out-knob <pot>: the output times a curve over that pot
OUT = HERE = Path(os.environ["WORK"])
FS, PIECE, LEAD, KNOTS = 48000.0, 32768, 8192, 12
torch.set_default_dtype(torch.float64)
args = sys.argv[1:]
NAME = args[0]
TAP = int(args[args.index("--tap") + 1]) if "--tap" in args else 4
DRY, LEAK, CLIP, DRY_RAW, STAGE_GAIN, COLOR_GAIN = ("--" + f in args for f in ("dry", "leak", "clip", "dry-raw", "stage-gain", "color-gain"))
LOOP_HP = int(args[args.index("--loop-hp") + 1]) if "--loop-hp" in args else 0
CAP_STATE, STAGE_SLOPE = "--cap-state" in args, "--stage-slope" in args
POLARITY = "--polarity" in args  # the init sweep also tries the input inverted
THUMP = int(args[args.index("--thump") + 1]) if "--thump" in args else 0
opt_arg = lambda f, d=None: args[args.index(f) + 1] if f in args else d
INIT, V1, V1CLIP, FIR, V2, FREE = opt_arg("--init"), opt_arg("--v1", ""), opt_arg("--v1clip", "sym"), int(opt_arg("--fir", 32)), opt_arg("--v2", ""), "--free" in args
COLOR_DRY, OUT_KNOB, OUT_KNOTS, NO_LOOP = "--color-dry" in args, opt_arg("--out-knob"), 9, "--no-loop" in args
LAG = [float(os.environ.get(k, 0)) for k in ("LAG_RISE_S", "LAG_FALL_S")]
LAG_GAMMA = float(os.environ.get("LAG_GAMMA", 1))
LBFGS_ITERS, POOL, ADAM_STEPS, BATCH, LR = (int(os.environ["SMOKE"]), 64, 20, 16, 0.01) if os.environ.get("SMOKE") else (50, 512, 1000, 16, 0.01)

C_SOURCE = r"""
#include <math.h>
#include <string.h>
#define NS 6
static inline double sclip(double v, double k) { return k > 0 ? tanh(k * v) / k : v; }
/* First-order stages in state-space form y = d v + e s, s' = f v + h s; A [B,T,NS,4] = (d, e, f, h) per sample.
   u [B,T], g [B], k soft clip on the loop input (0 = none) -> z [B,T], S [B,T,NS] states before each sample.
   Feedback from stage K's output without a delay: y_K = P w + Q with P, Q from the stages' direct gains and states,
   w = u + g y_K solved as y_K = (P u + Q) / (1 - g P); the clip variant clips w after that linear solve. */
void ap_fwd(const double* u, const double* A, const double* g, double k, int B, int T, int K, double* z, double* S) {
  #pragma omp parallel for
  for (int b = 0; b < B; ++b) {
    double s[NS] = {0};
    for (int n = 0; n < T; ++n) {
      const double* c = A + ((long)b * T + n) * NS * 4; double un = u[(long)b * T + n], gb = g[b];
      memcpy(S + ((long)b * T + n) * NS, s, sizeof s);
      double P = 1, Q = 0;
      for (int i = 0; i < K; ++i) { P *= c[4 * i]; Q = c[4 * i] * Q + c[4 * i + 1] * s[i]; }
      double yK = (P * un + Q) / (1 - gb * P), v = sclip(un + gb * yK, k);
      for (int i = 0; i < NS; ++i) { double y = c[4 * i] * v + c[4 * i + 1] * s[i]; s[i] = c[4 * i + 2] * v + c[4 * i + 3] * s[i]; v = y; }
      z[(long)b * T + n] = v;
    }
  }
}
void ap_bwd(const double* u, const double* A, const double* g, double k, int B, int T, int K, const double* S, const double* zb,
            double* ub, double* Ab, double* gb_out, double* kb_out) {
  #pragma omp parallel for
  for (int b = 0; b < B; ++b) {
    double sbn[NS] = {0}, gacc = 0, kacc = 0;
    for (int n = T - 1; n >= 0; --n) {
      const double* c = A + ((long)b * T + n) * NS * 4; const double* s = S + ((long)b * T + n) * NS;
      double* cb = Ab + ((long)b * T + n) * NS * 4; double un = u[(long)b * T + n], gg = g[b];
      double Pp[NS], Qp[NS], P = 1, Q = 0;
      for (int i = 0; i < K; ++i) { Pp[i] = P; Qp[i] = Q; P *= c[4 * i]; Q = c[4 * i] * Q + c[4 * i + 1] * s[i]; }
      double den = 1 - gg * P, yK = (P * un + Q) / den, pre = un + gg * yK, w = sclip(pre, k);
      double vin[NS], v = w;
      for (int i = 0; i < NS; ++i) { vin[i] = v; v = c[4 * i] * v + c[4 * i + 1] * s[i]; }
      double vb = zb[(long)b * T + n], sbc[NS];
      for (int i = NS - 1; i >= 0; --i) {
        double yb = vb;
        cb[4 * i] = vin[i] * yb; cb[4 * i + 1] = s[i] * yb; cb[4 * i + 2] = vin[i] * sbn[i]; cb[4 * i + 3] = s[i] * sbn[i];
        sbc[i] = c[4 * i + 1] * yb + c[4 * i + 3] * sbn[i]; vb = c[4 * i] * yb + c[4 * i + 2] * sbn[i];
      }
      double wb = vb, preb = wb;
      if (k > 0) { double t = tanh(k * pre); preb = wb * (1 - t * t); kacc += wb * (pre * (1 - t * t) / k - t / (k * k)); }
      double ubn = preb; gacc += preb * yK; double yKb = gg * preb;
      double Pb = yKb * pre / den, Qb = yKb / den; ubn += yKb * P / den; gacc += yKb * yK * P / den;
      for (int i = K - 1; i >= 0; --i) {
        cb[4 * i] += Pb * Pp[i] + Qb * Qp[i]; cb[4 * i + 1] += Qb * s[i]; sbc[i] += Qb * c[4 * i + 1];
        Pb *= c[4 * i]; Qb *= c[4 * i];
      }
      ub[(long)b * T + n] = ubn;
      memcpy(sbn, sbc, sizeof sbn);
    }
    gb_out[b] = gacc; kb_out[b] = kacc;
  }
}
/* --v2: the four all-pass stages' corners follow the control plus their own JFET node m_i = (stage in + out) / 2 of the previous
   sample: cn_i = cn0 + k_i m_i + q_i (m_i^2 | |m_i|), clamp 0..1, the KN-knot curve, + offset_i, clamp 5 Hz..20 kHz, tan.
   Stages 0, 1 are the loop highpasses (constant c01). P = (curve[KN], off[4], hf[4], k[4], q[4]).
   Grad rows per batch, G[B, NG]: curve, off, hf, k, q, c01[8], g. */
#define KN 12
#define NG (KN + 16 + 8 + 1)
static const double FSR = 48000.0;
typedef struct { double a, t, f, fr, cnb_scale, mf, dmf; int i0, lin; } aux_t;
static inline void nl_coef(double cn0, double m, const double* P, int i, int mode, double* c, aux_t* x) {
  const double *curve = P, *off = P + KN, *hf = P + KN + 4, *k = P + KN + 8, *q = P + KN + 12;
  x->mf = mode ? fabs(m) : m * m; x->dmf = mode ? (m > 0 ? 1. : (m < 0 ? -1. : 0.)) : 2 * m;
  double cn = cn0 + k[i] * m + q[i] * x->mf;
  int inr = cn >= 0 && cn <= 1; double cc = cn < 0 ? 0 : (cn > 1 ? 1 : cn);
  double p = cc * (KN - 1); int i0 = (int)floor(p); if (i0 > KN - 2) i0 = KN - 2; double fr = p - i0;
  double lf = curve[i0] * (1 - fr) + curve[i0 + 1] * fr + off[i];
  const double LO = log2(5.0), HI = log2(20000.0);
  x->lin = lf >= LO && lf <= HI; double lc = lf < LO ? LO : (lf > HI ? HI : lf);
  double f = exp2(lc), t = tan(M_PI * f / FSR), a = (t - 1) / (t + 1), h = hf[i];
  double D = (1 + a + h * (1 - a)) / 2, b1 = (1 + a - h * (1 - a)) / 2;
  c[0] = D; c[1] = 1; c[2] = b1 - a * D; c[3] = -a;
  x->a = a; x->t = t; x->f = f; x->fr = fr; x->i0 = i0; x->cnb_scale = inr ? (curve[i0 + 1] - curve[i0]) * (KN - 1) : 0;
}
void nl_fwd(const double* u, const double* cn0, const double* P, const double* c01, const double* g, int mode, int B, int T, int K, double* z, double* S) {
  #pragma omp parallel for
  for (int b = 0; b < B; ++b) {
    double s[6] = {0}, m[4] = {0}, c[24]; aux_t x;
    memcpy(c, c01, 8 * sizeof(double));
    for (int n = 0; n < T; ++n) {
      long bn = (long)b * T + n; double un = u[bn], gb = g[b];
      memcpy(S + bn * 10, s, sizeof s); memcpy(S + bn * 10 + 6, m, sizeof m);
      for (int i = 0; i < 4; ++i) nl_coef(cn0[bn], m[i], P, i, mode, c + 4 * (i + 2), &x);
      double Pp = 1, Q = 0;
      for (int i = 0; i < K; ++i) { Pp *= c[4 * i]; Q = c[4 * i] * Q + c[4 * i + 1] * s[i]; }
      double yK = (Pp * un + Q) / (1 - gb * Pp), v = un + gb * yK;
      for (int i = 0; i < 6; ++i) { double y = c[4 * i] * v + c[4 * i + 1] * s[i]; s[i] = c[4 * i + 2] * v + c[4 * i + 3] * s[i]; if (i >= 2) m[i - 2] = (v + y) / 2; v = y; }
      z[bn] = v;
    }
  }
}
void nl_bwd(const double* u, const double* cn0, const double* P, const double* c01, const double* g, int mode, int B, int T, int K,
            const double* S, const double* zb, double* ub, double* G) {
  #pragma omp parallel for
  for (int b = 0; b < B; ++b) {
    double sbn[6] = {0}, mbn[4] = {0}, c[24], *Gb = G + (long)b * NG; aux_t x[4];
    memset(Gb, 0, NG * sizeof(double)); memcpy(c, c01, 8 * sizeof(double));
    const double *curve = P, *hf = P + KN + 4, *k = P + KN + 8, *q = P + KN + 12;
    for (int n = T - 1; n >= 0; --n) {
      long bn = (long)b * T + n; const double *s = S + bn * 10, *m = s + 6; double un = u[bn], gg = g[b];
      for (int i = 0; i < 4; ++i) nl_coef(cn0[bn], m[i], P, i, mode, c + 4 * (i + 2), x + i);
      double Pp[6], Qp[6], Pr = 1, Q = 0;
      for (int i = 0; i < K; ++i) { Pp[i] = Pr; Qp[i] = Q; Pr *= c[4 * i]; Q = c[4 * i] * Q + c[4 * i + 1] * s[i]; }
      double den = 1 - gg * Pr, yK = (Pr * un + Q) / den, pre = un + gg * yK;
      double vin[6], v = pre, cb[24], sbc[6];
      for (int i = 0; i < 6; ++i) { vin[i] = v; v = c[4 * i] * v + c[4 * i + 1] * s[i]; }
      double vb = zb[bn];
      for (int i = 5; i >= 0; --i) {
        double mb = i >= 2 ? mbn[i - 2] / 2 : 0, yb = vb + mb;
        cb[4 * i] = vin[i] * yb; cb[4 * i + 1] = s[i] * yb; cb[4 * i + 2] = vin[i] * sbn[i]; cb[4 * i + 3] = s[i] * sbn[i];
        sbc[i] = c[4 * i + 1] * yb + c[4 * i + 3] * sbn[i]; vb = c[4 * i] * yb + c[4 * i + 2] * sbn[i] + mb;
      }
      double preb = vb, ubn = preb; Gb[NG - 1] += preb * yK; double yKb = gg * preb;
      double Pb = yKb * pre / den, Qb = yKb / den; ubn += yKb * Pr / den; Gb[NG - 1] += yKb * yK * Pr / den;
      for (int i = K - 1; i >= 0; --i) {
        cb[4 * i] += Pb * Pp[i] + Qb * Qp[i]; cb[4 * i + 1] += Qb * s[i]; sbc[i] += Qb * c[4 * i + 1];
        Pb *= c[4 * i]; Qb *= c[4 * i];
      }
      ub[bn] = ubn;
      for (int j = 0; j < 8; ++j) Gb[KN + 16 + j] += cb[j];
      for (int i = 0; i < 4; ++i) {
        const double *cc = c + 4 * (i + 2), *cbi = cb + 4 * (i + 2); double a = x[i].a, t = x[i].t, h = hf[i], D = cc[0];
        double ab = cbi[0] * (1 - h) / 2 + cbi[2] * ((1 + h) / 2 - D - a * (1 - h) / 2) - cbi[3];
        Gb[KN + 4 + i] += cbi[0] * (1 - a) / 2 - cbi[2] * (1 - a) * (1 + a) / 2;
        double Lb = x[i].lin ? ab * 2 / ((t + 1) * (t + 1)) * (M_PI / FSR) * (1 + t * t) * x[i].f * M_LN2 : 0;
        Gb[x[i].i0] += Lb * (1 - x[i].fr); Gb[x[i].i0 + 1] += Lb * x[i].fr; Gb[KN + i] += Lb;
        double cnb = Lb * x[i].cnb_scale;
        Gb[KN + 8 + i] += cnb * m[i]; Gb[KN + 12 + i] += cnb * x[i].mf;
        mbn[i] = cnb * (k[i] + q[i] * x[i].dmf);
      }
      memcpy(sbn, sbc, sizeof sbn);
    }
  }
}
/* biquad, shared coefficients c = (b0,b1,b2,a1,a2), over rows of [B,T] */
void bq_fwd(const double* x, double* y, int B, int T, const double* c) {
  #pragma omp parallel for
  for (int b = 0; b < B; ++b) {
    double s1 = 0, s2 = 0;
    for (int n = 0; n < T; ++n) {
      double xn = x[(long)b * T + n], yn = c[0] * xn + s1;
      s1 = c[1] * xn - c[3] * yn + s2; s2 = c[2] * xn - c[4] * yn; y[(long)b * T + n] = yn;
    }
  }
}
void bq_bwd(const double* x, const double* y, const double* gy, double* gx, double* gc, int B, int T, const double* c) {
  #pragma omp parallel for
  for (int b = 0; b < B; ++b) {
    const double *xr = x + (long)b * T, *yr = y + (long)b * T, *gr = gy + (long)b * T; double* gxr = gx + (long)b * T;
    double l1 = 0, l2 = 0, acc[5] = {0};
    for (int n = T - 1; n >= 0; --n) {
      double l = gr[n] - c[3] * l1 - c[4] * l2;
      gxr[n] = c[0] * l + c[1] * l1 + c[2] * l2;
      acc[0] += l * xr[n]; if (n >= 1) { acc[1] += l * xr[n - 1]; acc[3] -= l * yr[n - 1]; }
      if (n >= 2) { acc[2] += l * xr[n - 2]; acc[4] -= l * yr[n - 2]; }
      l2 = l1; l1 = l;
    }
    for (int i = 0; i < 5; ++i) gc[b * 5 + i] = acc[i];
  }
}
"""


def load_kernel():
    with tempfile.TemporaryDirectory() as tmp:
        src, lib = Path(tmp) / "k.c", Path(tmp) / "k.so"
        src.write_text(C_SOURCE)
        subprocess.run(["gcc", "-O3", "-march=native", "-fopenmp", "-shared", "-fPIC", str(src), "-o", str(lib), "-lm"], check=True)
        k = ctypes.CDLL(str(lib))
    p, i, d = ctypes.c_void_p, ctypes.c_int, ctypes.c_double
    k.ap_fwd.argtypes = [p, p, p, d, i, i, i, p, p]
    k.ap_bwd.argtypes = [p, p, p, d, i, i, i, p, p, p, p, p, p]
    k.bq_fwd.argtypes = [p, p, i, i, p]
    k.bq_bwd.argtypes = [p, p, p, p, p, i, i, p]
    k.nl_fwd.argtypes = [p, p, p, p, p, i, i, i, i, p, p]
    k.nl_bwd.argtypes = [p, p, p, p, p, i, i, i, i, p, p, p, p]
    return k


KERNEL = load_kernel()


class AllPassLoop(torch.autograd.Function):
    @staticmethod
    def forward(ctx, u, A, g, k):
        u, A, g = u.contiguous(), A.contiguous(), g.contiguous()
        B, T = u.shape
        z, S = torch.empty_like(u), torch.empty(B, T, 6)
        KERNEL.ap_fwd(u.data_ptr(), A.data_ptr(), g.data_ptr(), float(k), B, T, TAP + 2, z.data_ptr(), S.data_ptr())
        ctx.save_for_backward(u, A, g, S)
        ctx.k = float(k)
        return z

    @staticmethod
    def backward(ctx, zb):
        u, A, g, S = ctx.saved_tensors
        B, T = u.shape
        ub, Ab, gb, kb = torch.empty_like(u), torch.empty_like(A), torch.empty(B), torch.empty(B)
        KERNEL.ap_bwd(u.data_ptr(), A.data_ptr(), g.data_ptr(), ctx.k, B, T, TAP + 2, S.data_ptr(), zb.contiguous().data_ptr(),
                      ub.data_ptr(), Ab.data_ptr(), gb.data_ptr(), kb.data_ptr())
        return ub, Ab, gb, (kb.sum() if ctx.k > 0 else None)


class AllPassNL(torch.autograd.Function):
    """--v2 stages; P = cat(curve, offset, hf, k, q), c01 [2,4] loop highpass stages, mode 0: q m^2, 1: q |m|."""
    @staticmethod
    def forward(ctx, u, cn0, P, c01, g, mode):
        u, cn0, P, c01, g = (t.detach().contiguous() for t in (u, cn0, P, c01, g))
        B, T = u.shape
        z, S = torch.empty_like(u), torch.empty(B, T, 10)
        KERNEL.nl_fwd(u.data_ptr(), cn0.data_ptr(), P.data_ptr(), c01.data_ptr(), g.data_ptr(), mode, B, T, TAP + 2, z.data_ptr(), S.data_ptr())
        ctx.save_for_backward(u, cn0, P, c01, g, S)
        ctx.mode = mode
        return z

    @staticmethod
    def backward(ctx, zb):
        u, cn0, P, c01, g, S = ctx.saved_tensors
        B, T = u.shape
        ub, G = torch.empty_like(u), torch.empty(B, 12 + 16 + 8 + 1)
        KERNEL.nl_bwd(u.data_ptr(), cn0.data_ptr(), P.data_ptr(), c01.data_ptr(), g.data_ptr(), ctx.mode, B, T, TAP + 2, S.data_ptr(),
                      zb.contiguous().data_ptr(), ub.data_ptr(), G.data_ptr())
        return ub, None, G[:, :28].sum(0), G[:, 28:36].sum(0).view(2, 4), G[:, 36], None


class ClipFIR(torch.nn.Module):
    """--v1: gain -> clip (slope 1 at 0) -> gain -> FIR. Silence in gives exactly zero out."""
    def __init__(self, asym):
        super().__init__()
        self.asym = asym
        self.lg = torch.nn.Parameter(torch.tensor(np.log(0.2)))
        self.b = torch.nn.Parameter(torch.tensor(0.3 if asym else 0.0), requires_grad=asym)
        self.fir = torch.nn.Parameter(F.one_hot(torch.tensor(0), FIR).double())

    def forward(self, x):
        g = torch.exp(self.lg)
        if self.asym: y = (torch.tanh(g * x + self.b) - torch.tanh(self.b)) / (g * (1 - torch.tanh(self.b).square()))
        else: y = torch.tanh(g * x) / g
        return F.conv1d(F.pad(y[:, None], (FIR - 1, 0)), self.fir.flip(0)[None, None])[:, 0]

    def export(self):
        return dict(gain=torch.exp(self.lg).item(), bias=self.b.item(), fir=self.fir.tolist())


class Biquad(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, c):
        x = x.contiguous()
        y = torch.empty_like(x)
        cd = c.detach().contiguous()
        KERNEL.bq_fwd(x.data_ptr(), y.data_ptr(), x.shape[0], x.shape[1], cd.data_ptr())
        ctx.save_for_backward(x, y, c)
        return y

    @staticmethod
    def backward(ctx, gy):
        x, y, c = ctx.saved_tensors
        gx, gc = torch.empty_like(x), torch.empty(x.shape[0], 5)
        cd = c.detach().contiguous()
        KERNEL.bq_bwd(x.data_ptr(), y.data_ptr(), gy.contiguous().data_ptr(), gx.data_ptr(), gc.data_ptr(), x.shape[0], x.shape[1], cd.data_ptr())
        return gx, gc.sum(0)


def state_space(abb):  # (a, b0, b1) of y = b0 v + s, s' = b1 v - a y  ->  (d, e, f, h) of y = d v + e s, s' = f v + h s
    a, b0, b1 = abb.unbind(-1)
    return torch.stack([b0, torch.ones_like(a), b1 - a * b0, -a], -1)


class Model(torch.nn.Module):
    def __init__(self, c_lo, c_hi):
        super().__init__()
        self.c_lo, self.c_hi = c_lo, c_hi
        self.curve = torch.nn.Parameter(torch.linspace(np.log2(100.0), np.log2(4000.0), KNOTS))  # log2 Hz at the knots
        self.offset = torch.nn.Parameter(torch.tensor([float(o) for o in os.environ.get("STAGE_OFFSETS", "0,0,0,0").split(",")]))
        self.g_raw = torch.nn.Parameter(torch.zeros(2), requires_grad=not NO_LOOP)  # per Color: off, on
        # lowpass/bandpass/highpass mix of one pole pair (see coefs); both start as an AC-coupling highpass (20 Hz in, 5 Hz out):
        # from a flat start L-BFGS parks the poles far from DC, where the 3-40 Hz coupling poles are out of reach
        self.bq_in = torch.nn.Parameter(self.highpass(20.0))
        self.bq_out = torch.nn.Parameter(self.highpass(5.0))
        self.dry = torch.nn.Parameter(torch.full((2,) if COLOR_DRY else (), 1.0 if DRY else 0.0), requires_grad=DRY)
        self.out_knob = torch.nn.Parameter(torch.ones(OUT_KNOTS), requires_grad=bool(OUT_KNOB))
        self.leak = torch.nn.Parameter(torch.zeros(2), requires_grad=LEAK)
        # --thump: the control through learned biquads (and, with 2, its square through a third), gain per Color
        self.thump = torch.nn.Parameter(torch.tensor([[0.0, 0, 0, np.log2(f), np.log(0.7)] for f in (1.0, 8.0, 2.0)]), requires_grad=THUMP > 0)
        self.thump_gain = torch.nn.Parameter(torch.ones(2), requires_grad=THUMP > 0)
        self.clip_k = torch.nn.Parameter(torch.tensor(0.5), requires_grad=CLIP)
        self.hf = torch.nn.Parameter(-torch.ones(4), requires_grad=STAGE_GAIN)
        self.color_gain = torch.nn.Parameter(torch.ones(2), requires_grad=COLOR_GAIN)
        self.capk = torch.nn.Parameter(torch.zeros(4, 2), requires_grad=CAP_STATE)  # per stage (k1 / 2, k2) = 1 + 0.1 tanh(.); all-pass at 0
        self.slope = torch.nn.Parameter(torch.zeros(4), requires_grad=STAGE_SLOPE)
        self.hp = torch.nn.Parameter(torch.tensor([np.log2(30.0), 1.0, np.log2(10.0)]), requires_grad=LOOP_HP > 0)  # log2 Hz, gain, log2 Hz
        self.pre = ClipFIR(V1CLIP == "asym") if V1 in ("before", "both") else None
        self.post = ClipFIR(V1CLIP == "asym") if V1 in ("after", "both") else None
        self.nl_k = torch.nn.Parameter(torch.zeros(4), requires_grad=bool(V2))
        self.nl_q = torch.nn.Parameter(torch.zeros(4), requires_grad=V2 in ("kq", "kabs"))

    def new_parameters(self):
        return [p for mod in (self.pre, self.post) if mod is not None for p in mod.parameters() if p.requires_grad] + \
               [p for p in (self.nl_k, self.nl_q) if p.requires_grad]

    @staticmethod
    def coefs(p):
        """p = (lowpass, bandpass, highpass mix, log2 pole frequency, log Q) -> (b0, b1, b2, a1, a2). Mixing the three
        responses of one pole pair keeps the numerator well conditioned when the poles sit near DC (free b's do not)."""
        w = 2 * torch.pi * torch.exp2(p[3]).clamp(0.5, 20000.0) / FS
        cw, alpha = torch.cos(w), torch.sin(w) / (2 * torch.exp(p[4]))
        a0 = 1 + alpha
        lp = (1 - cw) / 2 * p[0]; hp = (1 + cw) / 2 * p[2]; bp = torch.sin(w) / 2 * p[1]
        return torch.stack([lp + bp + hp, 2 * lp - 2 * hp, lp - bp + hp, -2 * cw, 1 - alpha]) / a0

    @staticmethod
    def highpass(f):
        return torch.tensor([0.0, 0.0, 1.0, np.log2(f), np.log(0.5)])

    def g(self, color):
        return 0.98 * torch.tanh(self.g_raw)[color]

    def coefficients(self, c):  # c [B,T] volts -> A [B,T,4]
        cn = ((c - self.c_lo) / (self.c_hi - self.c_lo)).clamp(0, 1) * (KNOTS - 1)
        i0 = cn.floor().clamp(max=KNOTS - 2).long()
        fr = cn - i0
        lf = self.curve[i0] * (1 - fr) + self.curve[i0 + 1] * fr
        if STAGE_SLOPE: lf = lf.unsqueeze(-1) + self.slope * (cn.unsqueeze(-1) / (KNOTS - 1) - 0.5)  # per-stage law mismatch
        else: lf = lf.unsqueeze(-1)
        f = torch.exp2((lf + self.offset).clamp(np.log2(5.0), np.log2(20000.0)))  # clamp before exp2: inf * 0 in backward gave NaN
        t = torch.tan(torch.pi * f / FS)
        a = (t - 1) / (t + 1)
        # stage gain 1 at DC and h at Nyquist: h = -1 is the all-pass, the circuit's stages fall a little short of it
        if CAP_STATE:  # trapezoidal one-pole per stage, state = capacitor voltage: lp = (G v + s) / (1 + G), y = k1 lp - k2 v
            G = t.unsqueeze(-1); k = 1 + 0.1 * torch.tanh(self.capk)  # mismatch within 10 %, so a line search cannot make the loop unstable
            k1, k2 = 2 * k[:, :1], k[:, 1:]
            stages = torch.cat([k1 * G / (1 + G) - k2, k1 / (1 + G), 2 * G / (1 + G), (1 - G) / (1 + G)], -1)
        else:
            h = self.hf if STAGE_GAIN else -torch.ones(4)
            stages = state_space(torch.stack([a, (1 + a + h * (1 - a)) / 2, (1 + a - h * (1 - a)) / 2], -1))
        return torch.cat([state_space(self.loop_hp_stages()).expand(*stages.shape[:2], 2, 4), stages], -2)

    def loop_hp_stages(self):  # stages 0, 1 (a, b0, b1): in-loop highpasses k (1 - z^-1) / (1 - p z^-1), or plain wires
        out = []
        for i, (f, k) in enumerate([(self.hp[0], self.hp[1]), (self.hp[2], torch.ones(()))]):
            if i >= LOOP_HP: out.append(torch.tensor([0.0, 1.0, 0.0])); continue
            p = torch.exp(-2 * torch.pi * torch.exp2(f) / FS)
            out.append(torch.stack([-p, k, -k]))
        return torch.stack(out)

    def forward(self, x, c, color, base=None):
        if base is None: base = self.base(x, c, color)
        return self.post(base) if self.post is not None else base

    def loop(self, u, c, color):
        if not V2: return AllPassLoop.apply(u, self.coefficients(c), self.g(color), self.clip_k.abs() if CLIP else 0.0)
        assert not (CAP_STATE or STAGE_SLOPE or CLIP)
        h = self.hf if STAGE_GAIN else -torch.ones(4)
        P = torch.cat([self.curve, self.offset, h, self.nl_k, self.nl_q])
        return AllPassNL.apply(u, (c - self.c_lo) / (self.c_hi - self.c_lo), P, state_space(self.loop_hp_stages()), self.g(color), int(V2 == "kabs"))

    def base(self, x, c, color):
        if self.pre is not None: x = self.pre(x)
        u = Biquad.apply(x, self.coefs(self.bq_in))
        if COLOR_GAIN: u = u * self.color_gain[color][:, None]  # Color's feedback network loads the input node
        y = self.loop(u, c, color)
        # the circuit takes its dry signal from the node the feedback sums into (the loop input), not from the raw input
        w = u + self.g(color)[:, None] * y
        if LOOP_HP:  # the dry tap sits after the in-loop highpass, like the circuit's input stage output
            for st in self.loop_hp_stages()[:LOOP_HP]:
                w = Biquad.apply(w, torch.stack([st[1], st[2], torch.zeros(()), st[0], torch.zeros(())]))
        mix = y + (self.dry[color][:, None] if COLOR_DRY else self.dry) * (x if DRY_RAW else w)
        if LEAK:  # the LFO thump at the output: the control and its 0.5 Hz lowpass, so the out biquad shapes it like the audio
            lfo = c - 0.5 * (self.c_lo + self.c_hi)
            mix = mix + self.leak[0] * lfo + self.leak[1] * Biquad.apply(lfo, LEAK_LP)
        if THUMP:
            lfo = (c - 0.5 * (self.c_lo + self.c_hi)) / (self.c_hi - self.c_lo)
            th = Biquad.apply(lfo, self.coefs(self.thump[0])) + Biquad.apply(lfo, self.coefs(self.thump[1]))
            if THUMP == 2: th = th + Biquad.apply(lfo.square(), self.coefs(self.thump[2]))
            mix = mix + self.thump_gain[color][:, None] * th
        return Biquad.apply(mix, self.coefs(self.bq_out))

    def level(self, pos):  # pos [B] knob positions -> [B, 1] output gain
        at = pos.clamp(0, 1) * (OUT_KNOTS - 1)
        j = at.floor().clamp(max=OUT_KNOTS - 2).long()
        return (self.out_knob[j] * (1 - (at - j)) + self.out_knob[j + 1] * (at - j))[:, None]

    def export(self):
        return dict(tap=TAP, dry_mix=DRY, dry_from="input" if DRY_RAW else "loop input", leak_term=LEAK, soft_clip=CLIP, control="R17:a volts (JFET gate net as the LFO part alone has it)", control_lo=self.c_lo, control_hi=self.c_hi,
                    curve_log2_hz=self.curve.tolist(), stage_offset_log2=self.offset.tolist(), g_color_off_on=self.g(torch.tensor([0, 1])).tolist(),
                    in_biquad_b0b1b2a1a2=self.coefs(self.bq_in).tolist(), out_biquad_b0b1b2a1a2=self.coefs(self.bq_out).tolist(),
                    stage_nyquist_gain=self.hf.tolist(), cap_state=CAP_STATE, cap_k1_k2=(torch.tensor([2.0, 1.0]) * (1 + 0.1 * torch.tanh(self.capk))).tolist(), stage_slope_log2=self.slope.tolist() if STAGE_SLOPE else None, input_gain_color_off_on=self.color_gain.tolist(), loop_highpasses=LOOP_HP, loop_highpass_hz_gain_hz=[float(2 ** self.hp[0].item()), self.hp[1].item(), float(2 ** self.hp[2].item())], dry=self.dry.tolist(), out_knob=OUT_KNOB, out_knob_curve=self.out_knob.tolist(), lag_rise_s=LAG[0], lag_fall_s=LAG[1], lag_gamma=LAG_GAMMA, leak_c_and_lp05=self.leak.tolist(), thump=THUMP, thump_biquads=[self.coefs(q).tolist() for q in self.thump[:THUMP + 1]] if THUMP else None, thump_gain_color_off_on=self.thump_gain.tolist(), clip_k=self.clip_k.abs().item() if CLIP else 0.0,
                    v1=V1, v1_pre=self.pre.export() if self.pre is not None else None, v1_post=self.post.export() if self.post is not None else None,
                    v2=V2, v2_k=self.nl_k.tolist(), v2_q=self.nl_q.tolist())


_p = float(np.exp(-2 * np.pi * 0.5 / FS))
LEAK_LP = torch.tensor([1 - _p, 0.0, 0.0, -_p, 0.0])
MEL = AF.melscale_fbanks(1025, 20.0, 20000.0, 128, int(FS))
WIN = torch.hann_window(2048)


def mel(y):
    s = torch.stft(y, 2048, 512, window=WIN, return_complex=True).abs().square()
    return torch.log1p(1e4 * torch.matmul(s.transpose(-1, -2), MEL))


def loss_terms(pred, tgt):
    p, t = pred[:, LEAD:], tgt[:, LEAD:]
    power = t.square().mean(-1)
    # level balanced down to 15 dB under the mean piece: quieter pieces (input gaps, where only the LFO thump is left) weigh by absolute error
    esr = ((p - t).square().mean(-1) / power.clamp(min=0.03 * power.mean())).mean()
    return esr + 0.05 * F.l1_loss(mel(p), mel(t)), esr


def lfo_voltage(nodes):
    """The cut's control from Full's recorded node: the automatic calibration on silence (autolite_mod.calibrate_allpass)."""
    return (nodes[..., 0].astype(np.float64) - float(os.environ.get("CAL_B", 0))) / float(os.environ.get("CAL_A", 1))


def load_train():
    meta = json.load(open(HERE / "train/settings.json"))
    n = len(meta)
    x = np.fromfile(HERE / "train/input.f32", "<f4").reshape(n, -1)
    y = np.fromfile(HERE / "train/target.f32", "<f4").reshape(n, -1)
    c = lfo_voltage(np.fromfile(HERE / "train/control.f32", "<f4").reshape(n, -1, 1))
    if any(LAG):
        keep = [np.exp(-1 / (t * FS)) if t > 0 else 0.0 for t in LAG]
        light = np.maximum(c, 0) ** LAG_GAMMA
        state = np.zeros(len(c))
        for t in range(c.shape[1]):
            state = light[:, t] + np.where(light[:, t] > state, keep[0], keep[1]) * (state - light[:, t])
            c[:, t] = state ** (1 / LAG_GAMMA)
    color = np.array([m["color"] for m in meta])
    pos = np.array([m["knobs"][OUT_KNOB] if OUT_KNOB else 0.5 for m in meta])
    return x, y, c, color, pos


def main():
    torch.manual_seed(0)
    x, y, c, color, pos = load_train()
    rng = np.random.default_rng(11)
    rows = rng.integers(0, len(x), POOL)
    offs = rng.integers(0, x.shape[1] - PIECE, POOL)
    pieces = HERE / "train/pieces.npy"
    if not pieces.exists(): np.save(pieces, np.stack([rows, offs], 1))
    rows, offs = np.load(pieces).T
    take = lambda a: torch.from_numpy(np.stack([a[r, o:o + PIECE] for r, o in zip(rows, offs)]).astype(np.float64))
    X, Y, C, COL, POS = take(x), take(y), take(c), torch.from_numpy(color[rows]), torch.from_numpy(pos[rows])
    model = Model(float(c.min()), float(c.max()))
    if INIT: model.load_state_dict(torch.load(params_path(INIT)), strict=False)
    params = [p for p in model.parameters() if p.requires_grad] if (FREE or not INIT) else model.new_parameters()
    print("training", sum(p.numel() for p in params), "parameters", flush=True)
    BASE = None
    if INIT and not FREE and not V2 and V1 == "after":  # the frozen path's output never changes: train the post stage on it
        with torch.no_grad(): BASE = torch.cat([model.base(X[i:i + 64], C[i:i + 64], COL[i:i + 64]) for i in range(0, POOL, 64)])
    run = lambda idx: model.level(POS[idx]) * model(X[idx], C[idx], COL[idx], None if BASE is None else BASE[idx])

    def full_loss(backward=True, chunk=64):
        total, esr = 0.0, 0.0
        for i in range(0, POOL, chunk):
            s = slice(i, i + chunk)
            l, e = loss_terms(run(s), Y[s])
            w = (min(i + chunk, POOL) - i) / POOL
            if backward: (l * w).backward()
            total += l.item() * w; esr += e.item() * w
        return total, esr

    t0 = time.time()
    # Start from the best straight log-frequency sweep (and polarity of the dry path) on 32 pieces, so L-BFGS does not
    # settle in a notch pattern far from the circuit's.
    probe = torch.from_numpy(rng.choice(POOL, 32, replace=False))
    best = None
    with torch.no_grad():
      if INIT: print("init from", INIT, "loss %.4f esr %.4f" % full_loss(False), flush=True)
      else:
        for lo in np.log2([30, 60, 120, 250, 500]):
            for hi in np.log2([500, 1000, 2000, 4000, 8000, 16000]):
                for sign in ((1.0, -1.0) if DRY else (1.0,)):
                    for polarity in ((1.0, -1.0) if POLARITY else (1.0,)):  # an inverting device (the Phase 90's output stage)
                        model.curve.copy_(torch.linspace(lo, hi, KNOTS)); model.dry.fill_(sign * DRY); model.bq_in[2] = polarity
                        l = float(loss_terms(model(X[probe], C[probe], COL[probe]), Y[probe])[0])
                        if best is None or l < best[0]: best = (l, lo, hi, sign, polarity)
        model.curve.copy_(torch.linspace(best[1], best[2], KNOTS)); model.dry.fill_(best[3] * DRY); model.bq_in[2] = best[4]
        print(f"init sweep {2 ** best[1]:.0f}-{2 ** best[2]:.0f} Hz dry {best[3] * DRY:+.0f} polarity {best[4]:+.0f} loss {best[0]:.4f}", flush=True)
    opt = torch.optim.LBFGS(params, lr=1.0, max_iter=LBFGS_ITERS, history_size=20, line_search_fn="strong_wolfe")

    def closure():
        opt.zero_grad()
        return torch.tensor(full_loss()[0])

    opt.step(closure)
    with torch.no_grad(): after_lbfgs = full_loss(False)
    print(f"L-BFGS done {time.time() - t0:.0f}s loss {after_lbfgs[0]:.4f} esr {after_lbfgs[1]:.4f}", flush=True)
    adam = torch.optim.Adam(params, lr=LR)
    for step in range(ADAM_STEPS):
        idx = torch.from_numpy(rng.integers(0, POOL, BATCH))
        adam.zero_grad()
        l, _ = loss_terms(run(idx), Y[idx])
        l.backward(); adam.step()
        if step % 100 == 0: print(f"adam {step} {l.item():.4f} {time.time() - t0:.0f}s", flush=True)
    with torch.no_grad(): final = full_loss(False)
    print(f"final loss {final[0]:.4f} esr {final[1]:.4f} {time.time() - t0:.0f}s", flush=True)
    out = model.export()
    with torch.no_grad():  # training difference left per Color, pieces pooled
        for col in (0, 1):
            idx = torch.nonzero(COL == col)[:, 0]
            if len(idx) == 0: out[f"train_left_db_color_{col}"] = float("nan"); continue  # a device without the Color switch
            e = sum((run(j) - Y[j])[:, LEAD:].square().sum().item() for j in idx.split(64))
            out[f"train_left_db_color_{col}"] = 10 * np.log10(e / Y[idx][:, LEAD:].square().sum().item())
    out.update(variant=NAME, train_loss=final[0], train_esr=final[1], lbfgs_loss=after_lbfgs[0], fit_seconds=time.time() - t0)
    out.update(init=INIT, free=FREE, flags=" ".join(args[1:]))
    json.dump(out, open(OUT / f"params/{NAME}.json", "w"), indent=1)
    torch.save(model.state_dict(), OUT / f"params/{NAME}.pt")


def params_path(name):
    return OUT / f"params/{name}.pt" if (OUT / f"params/{name}.pt").exists() else HERE / f"params/{name}.pt"


def load_saved(name):
    out = json.load(open(params_path(name).with_suffix(".json")))
    model = Model(out["control_lo"], out["control_hi"])
    model.load_state_dict(torch.load(params_path(name)), strict=False)
    return model, out


BANDS = ((80, 250), (250, 800), (800, 2500), (2500, 6000), (6000, 12000))
CLIPS = ("di-strat-single-notes", "di-pf300-chords", "di-pf300-palm-mutes", "di-pf300-bends", "di-sire-t7-performance", "take-143950", "take-191805", "take-214050")
VERIFY = HERE / "verify"


def score(model, out, predict=None):
    """Against the plugin Full renders in verify/, the model driven by the plugin's own LFO control (probe + 1/2, as verify.py).
    Per clip: level, left, band level errors; frames of 2048 binned by input RMS (10 dB bins): left per bin; silence."""
    f32 = lambda s, c, k: np.fromfile(VERIFY / f"{s}__{c}.{k}.f32", "<f4").astype(np.float64)
    rows, bins = [], {}
    for s in ("default", "speed0", "speed1"):
        for clip in CLIPS:
            x, full = np.fromfile(HERE / f"inputs/{clip}.f32", "<f4").astype(np.float64), f32(s, clip, "full")
            if predict is not None: p = predict(s, clip)
            else:
                with torch.no_grad(): p = model(torch.from_numpy(x)[None], torch.from_numpy(f32(s, clip, "probe") + 0.5)[None], torch.tensor([0]))[0].numpy()
            xs, ps, fs = x[LEAD:], p[LEAD:], full[LEAD:]
            P, Fu = np.abs(np.fft.rfft(ps)) ** 2, np.abs(np.fft.rfft(fs)) ** 2
            fr = np.fft.rfftfreq(len(ps), 1 / FS)
            band = [10 * np.log10(P[(fr >= a) & (fr < b)].sum() / Fu[(fr >= a) & (fr < b)].sum()) for a, b in BANDS]
            rows.append(dict(setting=s, clip=clip, level_db=10 * np.log10(np.mean(ps ** 2) / np.mean(fs ** 2)),
                             left_db=10 * np.log10(np.mean((ps - fs) ** 2) / np.mean(fs ** 2)), band_db=band))
            n = len(xs) // 2048
            r = 20 * np.log10(np.sqrt((xs[:n * 2048].reshape(n, 2048) ** 2).mean(1)) + 1e-12)
            e = ((ps - fs)[:n * 2048].reshape(n, 2048) ** 2).sum(1); t = (fs[:n * 2048].reshape(n, 2048) ** 2).sum(1)
            for lo in range(-80, 10, 10):
                sel = (r >= lo) & (r < lo + 10)
                acc = bins.setdefault(f"{s}/{lo}", [0.0, 0.0, 0]); acc[0] += e[sel].sum(); acc[1] += t[sel].sum(); acc[2] += int(sel.sum())
    with torch.no_grad():
        z = torch.zeros(1, 5 * 48000)
        silent = predict is None and all(float(model(z, torch.from_numpy(f32(s, "take-143950", "probe")[:5 * 48000] + 0.5)[None], torch.tensor([0])).abs().max()) == 0.0
                                         for s in ("default", "speed0", "speed1"))
    by_level = {k: dict(left_db=10 * np.log10(v[0] / v[1]) if v[1] > 0 else None, frames=v[2]) for k, v in bins.items()}
    res = dict(variant=NAME, rows=rows, by_level=by_level, silent_exact_zero=silent if predict is None else None)
    json.dump(res, open(OUT / f"params/{NAME}.score.json", "w"), indent=1)
    d = [r for r in rows if r["setting"] == "default"]
    get = lambda clip: next(r for r in d if r["clip"] == clip)
    lv = {k.split("/")[1]: v["left_db"] for k, v in by_level.items() if k.startswith("default/") and v["frames"]}
    line = (f"| {NAME} | {out.get('flags', '')} | {out.get('train_esr', float('nan')):.4f} | " + " / ".join(
        f"{np.mean([r['left_db'] for r in rows if r['setting'] == s]):.1f} ({max(r['left_db'] for r in rows if r['setting'] == s):.1f})" for s in ("default", "speed0", "speed1"))
        + f" | {max(abs(r['level_db']) for r in rows):.2f} | {get('take-143950')['left_db']:.1f} | {get('take-214050')['left_db']:.1f} | {get('take-191805')['left_db']:.1f} | "
        + " ".join(f"{b:+.1f}" for b in get("di-pf300-chords")["band_db"]) + " | " + " ".join(f"{k}:{v:.1f}" for k, v in sorted(lv.items(), key=lambda kv: int(kv[0])))
        + f" | {res['silent_exact_zero']} | {FIT_HASH} |\n")
    with open(OUT / "LEDGER.md", "a") as f: f.write(line)
    print(line, flush=True)
    return res


def validate_saved():  # fit.py <variant> <same flags> --validate: validate a finished fit once the val renders are in
    out = json.load(open(HERE / f"params/{NAME}.json"))
    model = Model(out["control_lo"], out["control_hi"])
    model.load_state_dict(torch.load(HERE / f"params/{NAME}.pt"), strict=False)
    validate(model, out)


def validate(model, out):
    meta = json.load(open(HERE / "val/settings.json"))
    rows = []
    with torch.no_grad():
        for m in meta:
            x = torch.from_numpy(m_x(m)).unsqueeze(0)
            t = np.fromfile(HERE / f"val/{m['name']}.target.f32", "<f4").astype(np.float64)
            c = torch.from_numpy(lfo_voltage(np.fromfile(HERE / f"val/{m['name']}.control.f32", "<f4").reshape(-1, 2))).unsqueeze(0)
            p = model(x, c, torch.tensor([m["color"]]))[0].numpy()
            p, t = p[LEAD:], t[LEAD:]
            level = 10 * np.log10(np.mean(p ** 2) / np.mean(t ** 2))
            left = 10 * np.log10(np.mean((p - t) ** 2) / np.mean(t ** 2))
            rows.append(dict(setting=m["setting"], clip=m["clip"], level_db=round(level, 2), left_db=round(left, 1)))
            print(rows[-1], flush=True)
    json.dump(rows, open(HERE / f"params/{NAME}.validation.json", "w"), indent=1)
    lines = [f"\n## {NAME}\n", f"tap after stage {out['tap']}, dry {out['dry_mix']}, leak {out['leak_term']}, thump {out.get('thump', 0)}, soft clip {out['soft_clip']}; "
             f"g off/on {out['g_color_off_on'][0]:.3f}/{out['g_color_off_on'][1]:.3f}; train loss {out['train_loss']:.4f} (ESR {out['train_esr']:.4f}), "
             f"after L-BFGS {out['lbfgs_loss']:.4f}; training difference left Color off {out['train_left_db_color_0']:.1f} dB, on {out['train_left_db_color_1']:.1f} dB; {out['fit_seconds']:.0f} s\n",
             "| setting | mean level dB | mean left dB | worst clip (left dB) | worst level clip (dB) |", "|---|---|---|---|---|"]
    for s in dict.fromkeys(r["setting"] for r in rows):
        rs = [r for r in rows if r["setting"] == s]
        worst = max(rs, key=lambda r: r["left_db"]); wl = max(rs, key=lambda r: abs(r["level_db"]))
        lines.append(f"| {s} | {np.mean([r['level_db'] for r in rs]):+.2f} | {np.mean([r['left_db'] for r in rs]):.1f} | {worst['clip']} ({worst['left_db']}) | {wl['clip']} ({wl['level_db']:+.2f}) |")
    lines.append("\nper clip (level dB / left dB): " + "; ".join(f"{r['setting']}/{r['clip']} {r['level_db']:+.2f}/{r['left_db']}" for r in rows) + "\n")
    with open(HERE / "LEDGER.md", "a") as f: f.write("\n".join(lines))


DIFIX = HERE / "inputs"


def m_x(m):
    return np.fromfile(f"{DIFIX}/{m['clip']}.f32", "<f4").astype(np.float64)


import hashlib
FIT_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:10]

if __name__ == "__main__":
    if "--score" in args: score(*load_saved(NAME))
    else: validate_saved() if "--validate" in args else main()
