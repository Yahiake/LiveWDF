#!/usr/bin/env python3
"""The Python Lite model the held-out scorer plays shipped profiles through, and the clip amount. The recursive filters run in
a small OpenMP C kernel, compiled once with gcc into a temp dir and unlinked after load."""
from __future__ import annotations

import ctypes
import functools
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import soundfile as sf
import torch
import torch.nn.functional as F
import torchaudio.functional as AF
from torch import nn

SAMPLE_RATE = 48_000
FUSED_CLIP = True
LAYER_PATTERN = ["biquad", "clip", "biquad", "clip", "fir", "clip"]
KERNEL_SIZE = int(os.environ.get("LITE_TAPS", "32"))  # FIR and knob FIR taps

BIQUAD_SECTION_SPECS = (
    ("low_cut", 20.0, 120.0, 35.0, 0.0, 0.707),
    ("low_shelf", 40.0, 1_200.0, 180.0, 0.0, 0.75),
    ("peak", 150.0, 6_000.0, 250.0, 0.0, 0.9),
    ("peak", 150.0, 20_000.0, 500.0, 0.0, 0.9),
    ("peak", 150.0, 20_000.0, 900.0, 0.0, 0.9),  # full band: one band may move up to the top octaves
)
BIQUAD_SECTION_SPECS = tuple(BIQUAD_SECTION_SPECS[int(i)] for i in os.environ.get("LITE_SPECS", "0,1,2,3,4").split(","))  # a smaller shape keeps these
Q_MIN, Q_MAX, GDB_MIN, GDB_MAX = 0.3, 4.0, -18.0, 18.0
BOUNDS = dict(clip_shape=(0.25, 8.0), clip_gate_threshold=(0.1, 1.5), clip_gate_sharpness=(1.0, 12.0),
              texture_amount=(0.0, 2.0), edge_texture_amount=(-1.0, 1.0), edge_texture_gain=(1.0, 12.0),
              hysteresis_amount=(-1.5, 1.5), post_clip_low_leak=(0.0, 0.35), sag_amount=(-2.0, 2.0), sag_decay=(0.90, float(os.environ.get("SAG_DECAY_MAX", "0.9995"))))
CONTROL_BOUNDS = dict(low_input_gain=(0.25, 4.0), low_alpha=(0.90, 0.9999),
                      fast_env_alpha=(0.20, 0.99), slow_env_alpha=(0.90, 0.99995))
CONTROL_DEFAULTS = dict(low_input_gain=0.3, low_alpha=0.97, fast_env_alpha=0.65, slow_env_alpha=0.985)
LAYER_DEFAULTS = dict(clip_shape=1.0, clip_gate_threshold=0.55, clip_gate_sharpness=6.0, texture_amount=0.0,
                      edge_texture_amount=0.0, edge_texture_gain=4.0, hysteresis_amount=0.0, post_clip_low_leak=0.04,
                      sag_amount=0.0, sag_decay=0.988)
# The original SuperSimple's extra clip features, each a profile switch (FASTFIT_FEATURES=sag,edge,...):
# sag: a per-stage envelope of its rectified drive moves the bias; bias_env: control row 4 moves the bias;
# memory: the slow envelope plus control row 5 hardens the clip; edge: a gated tanh of the drive's slope adds to it;
# knob_pairs: every pair of knob controls is one more control, so knob moves need not add up.
FEATURES = tuple(f for f in os.environ.get("FASTFIT_FEATURES", "").split(",") if f)
CONTROL_ROWS = 6
KFIR_KNOBS = [int(i) for i in os.environ.get("KFIR_KNOBS", "1,2,3").split(",")]
# Knob tone stack ("tstack"): a 3rd-order s-domain section per corner of TS_KNOBS (Treble x Bass), mixed multilinearly
# by learned monotone tapers of the positions, Hurwitz-clamped, bilinear per row. TS_VOLUME: a taper gain for that knob.
TS_KNOBS = [int(i) for i in os.environ.get("TS_KNOBS", "1,2").split(",")]
TS_VOLUME = int(os.environ["TS_VOLUME"]) if os.environ.get("TS_VOLUME") else None
TS_INIT = os.environ.get("TS_INIT")
BIAS_MAX, GAIN_MAX = float(os.environ.get("BIAS_MAX", "1.5")), float(os.environ.get("GAIN_MAX", "64"))  # clip bias and input-gain bounds
KFIR_TIE = os.environ.get("KFIR_TIE") == "1"  # the knob FIR plays one shared tap set (corner 0) until untied
TS_SEG = 8
TS_BILIN = torch.tensor([[1, 3, 3, 1], [1, 1, -1, -1], [1, -1, -1, 1], [1, -3, 3, -1]], dtype=torch.float64)  # (1-z)^k (1+z)^(3-k)

def ts_taper_raw(n):
    g = torch.linspace(0, 1, TS_SEG + 1, dtype=torch.float64); d = torch.diff((81.0 ** g - 1) / 80.0) * TS_SEG
    return torch.log(torch.expm1(d)).float().repeat(n, 1)

def ts_taper(raw, p):  # monotone piecewise linear 0 -> 0, 1 -> 1, [rows, knobs]
    inc = F.softplus(raw); grid = F.pad(torch.cumsum(inc, 1), (1, 0)) / inc.sum(1, keepdim=True)
    sc = p.clamp(0, 1) * TS_SEG; i = sc.floor().clamp(max=TS_SEG - 1).long(); fr = sc - i
    lo = torch.gather(grid.expand(p.shape[0], -1, -1), 2, i.unsqueeze(-1)).squeeze(-1)
    hi = torch.gather(grid.expand(p.shape[0], -1, -1), 2, (i + 1).unsqueeze(-1)).squeeze(-1)
    return lo + (hi - lo) * fr
# Pedal shape experiment rows (SHAPE_ROWS=K,B,B2), each a 17-point curve over the gain-type knob GAIN_KNOB:
# K: clip drive, bias and post-gain per clip layer; B: out = m*layer(x) + (1-m)*x per layer; B2: a 16-tap FIR skip
# from the chain input to the output. All start at today's behaviour. Staged fits (poolfit STAGED) use PASSTHRU
# (biquad sections and knob FIR skipped, their gains kept), NOALIGN (stage 1 loss) and STAGE_TRAIN (clip | filters).
SHAPE_ROWS = set(os.environ.get("SHAPE_ROWS", "").split(",")) - {""}
GAIN_KNOB = int(os.environ.get("GAIN_KNOB", "1"))
GAIN_POINTS = 17
PASSTHRU, NOALIGN, STAGE_TRAIN = False, False, None


def gain_curve(table, positions):
    """table [channels, 17] read piecewise linearly at the gain knob of positions [rows, knobs]: [rows, channels]."""
    s = positions[:, GAIN_KNOB].clamp(0.0, 1.0) * (GAIN_POINTS - 1)
    i = s.floor().clamp(max=GAIN_POINTS - 2).long()
    f = (s - i).unsqueeze(1)
    return table[:, i].T * (1 - f) + table[:, i + 1].T * f


CORNER = [int(i) for i in os.environ["CORNER"].split(",")] if os.environ.get("CORNER") else []
KNOB_GAIN = [int(i) for i in os.environ["KNOB_GAIN"].split(",")] if os.environ.get("KNOB_GAIN") else []  # knobs whose corners carry clip drive/level


def corner_weights(p):
    """Multilinear weights [rows, 2^k] of the corners of the k knobs at positions p [rows, k]."""
    bits = ((torch.arange(2 ** p.shape[1]).unsqueeze(1) >> torch.arange(p.shape[1])) & 1).float()
    return torch.prod(bits * p.unsqueeze(1) + (1 - bits) * (1 - p.unsqueeze(1)), dim=2)

C_SOURCE = r"""
void iir2(const float* x, float* y, int rows, int n, const double* coef, int stride) {
  #pragma omp parallel for schedule(static)
  for (int r = 0; r < rows; r++) {
    const double* c = coef + (long)r * stride; const double b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
    const float* xr = x + (long)r * n; float* yr = y + (long)r * n;
    double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (int i = 0; i < n; i++) {
      double xi = xr[i], yi = b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
      x2 = x1; x1 = xi; y2 = y1; y1 = yi; yr[i] = (float)yi;
    }
  }
}
/* Adjoint of iir2: u = reversed all-pole filter of g, gx = B^T u, gcoef = (db0, db1, db2, da1, da2) partial sums per row. */
void iir2_bwd(const float* x, const float* y, const float* g, float* gx, double* gcoef, int rows, int n,
              const double* coef, int stride) {
  #pragma omp parallel for schedule(static)
  for (int r = 0; r < rows; r++) {
    const double* c = coef + (long)r * stride; const double b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
    const float* xr = x + (long)r * n; const float* yr = y + (long)r * n; const float* gr = g + (long)r * n;
    float* gxr = gx + (long)r * n;
    double u1 = 0, u2 = 0, s0 = 0, s1 = 0, s2 = 0, t1 = 0, t2 = 0;
    for (int i = n - 1; i >= 0; i--) {
      double ui = gr[i] - a1 * u1 - a2 * u2;
      gxr[i] = (float)(b0 * ui + b1 * u1 + b2 * u2);
      s0 += ui * xr[i];
      if (i >= 1) { s1 += ui * xr[i - 1]; t1 += ui * yr[i - 1]; }
      if (i >= 2) { s2 += ui * xr[i - 2]; t2 += ui * yr[i - 2]; }
      u2 = u1; u1 = ui;
    }
    double* gc = gcoef + (long)r * 5;
    gc[0] = s0; gc[1] = s1; gc[2] = s2; gc[3] = -t1; gc[4] = -t2;
  }
}

/* Clip layer, one sample at a time. p = ig, ob, gt, gs, cs, tex, leak, lg, la, og, bias, then the drive, threshold,
   shape, overshoot and bias rows of the control mix, nc entries each. c holds nc control signals per row. */
#include <math.h>
#define EPS 1.0e-6
#define MAXF(a, b) ((a) > (b) ? (a) : (b))
#define NSIG 3
static inline double sigm(double z) { return 1.0 / (1.0 + exp(-z)); }

void clip_fwd(const float* x, const float* c, const float* kn, const double* pall, float* out, float* dstore, float* rstore,
              int rows, int n, int nk, int pstride) {
  const int nc = NSIG + nk;
  #pragma omp parallel for schedule(static)
  for (int row = 0; row < rows; row++) {
    const float* xr = x + (long)row * n; const float* cr = c + (long)row * NSIG * n; const float* kr = kn + (long)row * nk;
    float* o = out + (long)row * n; float* ds = dstore + (long)row * n; float* rs = rstore + (long)row * n;
    const double* p = pall + (long)row * pstride; const double* m = p + 11;
    double base[5] = {0};
    for (int j = 0; j < 5; j++) for (int k = 0; k < nk; k++) base[j] += m[j * nc + NSIG + k] * kr[k];
    double dprev = 0, r = 0;
    for (int t = 0; t < n; t++) {
      double dm = base[0], tm = base[1], sm = base[2], bm = base[3], em = base[4];
      for (int k = 0; k < NSIG; k++) { double ck = cr[(long)k * n + t];
        dm += m[k] * ck; tm += m[nc + k] * ck; sm += m[2 * nc + k] * ck; bm += m[3 * nc + k] * ck; em += m[4 * nc + k] * ck; }
      double d = xr[t] * p[0] * MAXF(1.0 + dm, 0.25);
      double sp = d + p[1] * MAXF(1.0 + bm, 0.0) * (d - dprev);
      double sb = sp + p[10] + em, sa = sqrt(sb * sb + EPS);
      double gate = sigm((sa - p[2] * MAXF(1.0 + tm, 0.25)) * p[3]);
      double sh = p[4] * MAXF(1.0 + sm + p[5] * gate, 0.25);
      double cl = sb / (1.0 + sh * sa) - p[10] / (1.0 + sh * sqrt(p[10] * p[10] + EPS));
      r = p[8] * r + (1.0 - p[8]) * ((sp - cl) * p[7]);
      o[t] = (float)((cl + p[6] * r) * p[9]);
      ds[t] = (float)d; rs[t] = (float)r; dprev = d;
    }
  }
}

void clip_bwd(const float* x, const float* c, const float* kn, const double* pall, const float* g, const float* dstore,
              const float* rstore, float* gx, float* gc, float* gk, double* gp, int rows, int n, int nk, int pstride) {
  const int nc = NSIG + nk;
  #pragma omp parallel for schedule(static)
  for (int row = 0; row < rows; row++) {
    const float* xr = x + (long)row * n; const float* cr = c + (long)row * NSIG * n; const float* kr = kn + (long)row * nk;
    const float* gr = g + (long)row * n; const float* ds = dstore + (long)row * n; const float* rs = rstore + (long)row * n;
    float* gxr = gx + (long)row * n; float* gcr = gc + (long)row * NSIG * n;
    const double* p = pall + (long)row * pstride; const double* m = p + 11;
    double base[5] = {0};
    for (int j = 0; j < 5; j++) for (int k = 0; k < nk; k++) base[j] += m[j * nc + NSIG + k] * kr[k];
    double acc[11] = {0}, sig[5 * NSIG] = {0}, tot[5] = {0};
    double carry_r = 0, carry_d = 0;
    for (int t = n - 1; t >= 0; t--) {
      double cc[NSIG], dm = base[0], tm = base[1], sm = base[2], bm = base[3], em = base[4];
      for (int k = 0; k < NSIG; k++) { cc[k] = cr[(long)k * n + t];
        dm += m[k] * cc[k]; tm += m[nc + k] * cc[k]; sm += m[2 * nc + k] * cc[k]; bm += m[3 * nc + k] * cc[k]; em += m[4 * nc + k] * cc[k]; }
      double d = ds[t], dprev = t > 0 ? ds[t - 1] : 0.0, r = rs[t], rprev = t > 0 ? rs[t - 1] : 0.0;
      double bf = MAXF(1.0 + bm, 0.0), be = p[1] * bf;
      double sp = d + be * (d - dprev);
      double sb = sp + p[10] + em, sa = sqrt(sb * sb + EPS), b0a = sqrt(p[10] * p[10] + EPS);
      double mtt = 1.0 + tm, thr = p[2] * MAXF(mtt, 0.25);
      double gate = sigm((sa - thr) * p[3]);
      double mm = 1.0 + sm + p[5] * gate, sh = p[4] * MAXF(mm, 0.25);
      double den = 1.0 + sh * sa, den0 = 1.0 + sh * b0a, c1 = sb / den, c0 = p[10] / den0, cl = c1 - c0, u = (sp - cl) * p[7];
      double go = gr[t];
      acc[9] += go * (cl + p[6] * r);
      double g_cl = go * p[9];
      double g_r = g_cl * p[6] + carry_r;
      acc[6] += g_cl * r;
      acc[8] += g_r * (rprev - u);
      double g_u = g_r * (1.0 - p[8]);
      carry_r = p[8] * g_r;
      acc[7] += g_u * (sp - cl);
      double g_sp = g_u * p[7];
      g_cl -= g_u * p[7];
      double g_sb = g_cl / den;
      double g_den = -g_cl * c1 / den, g_den0 = g_cl * c0 / den0;
      double g_sh = g_den * sa + g_den0 * b0a, g_sa = g_den * sh;
      acc[10] -= g_cl / den0 - g_den0 * sh * p[10] / b0a;
      double g_mm = 0;
      acc[4] += g_sh * MAXF(mm, 0.25);
      if (mm > 0.25) g_mm = g_sh * p[4];
      acc[5] += g_mm * gate;
      double g_z = g_mm * p[5] * gate * (1.0 - gate);
      g_sa += g_z * p[3];
      acc[3] += g_z * (sa - thr);
      double g_thr = -g_z * p[3];
      acc[2] += g_thr * MAXF(mtt, 0.25);
      double g_tm = mtt > 0.25 ? g_thr * p[2] : 0.0;
      g_sb += g_sa * sb / sa;
      acc[10] += g_sb;
      g_sp += g_sb;
      double g_d = g_sp * (1.0 + be) + carry_d;
      carry_d = -be * g_sp;
      acc[1] += g_sp * (d - dprev) * bf;
      double g_bm = 1.0 + bm > 0.0 ? g_sp * (d - dprev) * p[1] : 0.0;
      double ds_ = MAXF(1.0 + dm, 0.25);
      gxr[t] = (float)(g_d * p[0] * ds_);
      acc[0] += g_d * xr[t] * ds_;
      double g_dm = 1.0 + dm > 0.25 ? g_d * xr[t] * p[0] : 0.0;
      double gj[5] = {g_dm, g_tm, g_mm, g_bm, g_sb};
      for (int j = 0; j < 5; j++) tot[j] += gj[j];
      for (int k = 0; k < NSIG; k++) {
        double gck = 0;
        for (int j = 0; j < 5; j++) { sig[j * NSIG + k] += gj[j] * cc[k]; gck += gj[j] * m[j * nc + k]; }
        gcr[(long)k * n + t] = (float)gck;
      }
    }
    double* gpr = gp + (long)row * (11 + 5 * nc);
    for (int k = 0; k < 11; k++) gpr[k] = acc[k];
    for (int j = 0; j < 5; j++) {
      for (int k = 0; k < NSIG; k++) gpr[11 + j * nc + k] = sig[j * NSIG + k];
      for (int k = 0; k < nk; k++) gpr[11 + j * nc + NSIG + k] = tot[j] * kr[k];
    }
    for (int k = 0; k < nk; k++) { double s = 0; for (int j = 0; j < 5; j++) s += tot[j] * m[j * nc + NSIG + k]; gk[(long)row * nk + k] = (float)s; }
  }
}
"""


def load_kernel() -> ctypes.CDLL:
    with tempfile.TemporaryDirectory() as tmp:
        src, lib = Path(tmp) / "iir.c", Path(tmp) / "iir.so"
        src.write_text(C_SOURCE)
        subprocess.run(["gcc", "-O3", "-march=native", "-fopenmp", "-shared", "-fPIC", str(src), "-o", str(lib)], check=True)
        kernel = ctypes.CDLL(str(lib))
    f, i, d = ctypes.c_void_p, ctypes.c_int, ctypes.c_double
    kernel.iir2.argtypes = [f, f, i, i, f, i]
    kernel.iir2_bwd.argtypes = [f, f, f, f, f, i, i, f, i]
    kernel.clip_fwd.argtypes = [f, f, f, f, f, f, f, i, i, i, i]
    kernel.clip_bwd.argtypes = [f, f, f, f, f, f, f, f, f, f, f, i, i, i, i]
    return kernel


KERNEL = load_kernel()


class IIR2(torch.autograd.Function):
    """y = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2) x along the last axis of [rows, time]; coef = (b0, b1, b2, a1, a2)."""

    @staticmethod
    def forward(ctx, x, coef):
        x = x.contiguous()
        y = torch.empty_like(x)
        c = coef.detach().double().contiguous()  # [5] shared, or [rows, 5] one set per row
        KERNEL.iir2(x.data_ptr(), y.data_ptr(), x.shape[0], x.shape[1], c.data_ptr(), 5 if c.dim() == 2 else 0)
        ctx.save_for_backward(x, y, coef)
        return y

    @staticmethod
    def backward(ctx, g):
        x, y, coef = ctx.saved_tensors
        g = g.contiguous()
        gx = torch.empty_like(g)
        gcoef = torch.empty(g.shape[0], 5, dtype=torch.float64)
        c = coef.detach().double().contiguous()
        KERNEL.iir2_bwd(x.data_ptr(), y.data_ptr(), g.data_ptr(), gx.data_ptr(), gcoef.data_ptr(), g.shape[0], g.shape[1], c.data_ptr(), 5 if c.dim() == 2 else 0)
        return gx, (gcoef if coef.dim() == 2 else gcoef.sum(0)).to(coef.dtype)


class ClipLayer(torch.autograd.Function):
    """Fused clip layer (drive, overshoot, gated shape, bias, soft clip, low restore, leak, output gain).
    signal: the three signal controls [rows, 3, n]; knobs: the constant knob controls [rows, knobs]."""

    @staticmethod
    def forward(ctx, x, signal, knobs, p):
        x, signal, knobs = x.contiguous().float(), signal.contiguous().float(), knobs.contiguous().float()
        pd = p.detach().double().contiguous()
        out, dstore, rstore = torch.empty_like(x), torch.empty_like(x), torch.empty_like(x)
        KERNEL.clip_fwd(x.data_ptr(), signal.data_ptr(), knobs.data_ptr(), pd.data_ptr(), out.data_ptr(), dstore.data_ptr(),
                        rstore.data_ptr(), x.shape[0], x.shape[1], knobs.shape[1], pd.shape[-1] if pd.dim() == 2 else 0)
        ctx.save_for_backward(x, signal, knobs, p, dstore, rstore)
        return out

    @staticmethod
    def backward(ctx, g):
        x, signal, knobs, p, dstore, rstore = ctx.saved_tensors
        g = g.contiguous().float()
        pd = p.detach().double().contiguous()
        gx, gs, gk = torch.empty_like(x), torch.empty_like(signal), torch.empty_like(knobs)
        gp = torch.empty(x.shape[0], p.shape[-1], dtype=torch.float64)
        KERNEL.clip_bwd(x.data_ptr(), signal.data_ptr(), knobs.data_ptr(), pd.data_ptr(), g.data_ptr(), dstore.data_ptr(),
                        rstore.data_ptr(), gx.data_ptr(), gs.data_ptr(), gk.data_ptr(), gp.data_ptr(), x.shape[0], x.shape[1],
                        knobs.shape[1], pd.shape[-1] if pd.dim() == 2 else 0)
        return gx, gs, gk, (gp if p.dim() == 2 else gp.sum(0)).to(p.dtype)


def iir(audio: torch.Tensor, coef: torch.Tensor) -> torch.Tensor:
    shape = audio.shape
    return IIR2.apply(audio.reshape(-1, shape[-1]), coef).reshape(shape)


def one_pole_lowpass(audio: torch.Tensor, alpha: torch.Tensor) -> torch.Tensor:
    alpha = torch.clamp(alpha, min=0.0, max=0.99995)
    zero = torch.zeros_like(alpha)
    return iir(audio, torch.stack([1.0 - alpha, zero, zero, -alpha, zero]))


def logit(p: float) -> float:
    p = min(1.0 - 1.0e-6, max(1.0e-6, p))
    return math.log(p / (1.0 - p))


def bounded(raw, lo, hi):
    return lo + (hi - lo) * torch.sigmoid(raw)


def raw_bounded(value, lo, hi):
    return logit((value - lo) / (hi - lo))


def raw_freq(value, lo, hi):
    value = min(hi, max(lo, value))
    return logit((math.log(value) - math.log(lo)) / (math.log(hi) - math.log(lo)))


def smooth_abs(x, eps=1.0e-6):
    return torch.sqrt(x.square() + eps)


SECTION_KIND = torch.tensor([("low_cut", "low_shelf").index(s[0]) if s[0] != "peak" else 2 for s in BIQUAD_SECTION_SPECS])
SECTION_LO = torch.tensor([s[1] for s in BIQUAD_SECTION_SPECS], dtype=torch.float64)
SECTION_HI = torch.tensor([s[2] for s in BIQUAD_SECTION_SPECS], dtype=torch.float64)


def group_coefficients(layer, k, raw=None):
    """knob_sections + biquad_coefficients for every knob group k [groups, knobs] at once: ([groups, sections, 5], [groups])."""
    lo, hi = SECTION_LO, SECTION_HI
    fr, gr, qr = layer.biquad_freq_raw.double(), layer.biquad_gain_db_raw.double(), layer.biquad_q_raw.double()
    if raw is not None:  # per group moves of the raw values, [groups, sections, 3]
        fr, gr, qr = fr + raw[..., 0].double(), gr + raw[..., 1].double(), qr + raw[..., 2].double()
    f = torch.exp(lo.log() + (hi.log() - lo.log()) * torch.sigmoid(fr))
    g = bounded(gr, GDB_MIN, GDB_MAX)
    q = torch.clamp(bounded(qr, Q_MIN, Q_MAX), min=1.0e-3)
    kd, mix = k.double(), layer.eq_mix.double()
    f = torch.minimum(torch.maximum(f * 2 ** (kd @ mix[:, 1].T), lo), hi)
    g = (g + kd @ mix[:, 0].T * EQ_DB).clamp(-30.0, 30.0)
    w0 = 2.0 * np.pi * f / SAMPLE_RATE
    cw, sw = torch.cos(w0), torch.sin(w0)
    alpha = sw / (2.0 * q)
    A = torch.pow(10.0, g / 40.0)
    s = 2.0 * torch.sqrt(A) * alpha
    cut = torch.stack([(1.0 + cw) * 0.5, -(1.0 + cw), (1.0 + cw) * 0.5, 1.0 + alpha, -2.0 * cw, 1.0 - alpha])
    shelf = torch.stack([A * ((A + 1.0) - (A - 1.0) * cw + s), 2.0 * A * ((A - 1.0) - (A + 1.0) * cw), A * ((A + 1.0) - (A - 1.0) * cw - s),
                         (A + 1.0) + (A - 1.0) * cw + s, -2.0 * ((A - 1.0) + (A + 1.0) * cw), (A + 1.0) + (A - 1.0) * cw - s])
    peak = torch.stack([1.0 + alpha * A, -2.0 * cw, 1.0 - alpha * A, 1.0 + alpha / A, -2.0 * cw, 1.0 - alpha / A])
    c = torch.where(SECTION_KIND == 0, cut, torch.where(SECTION_KIND == 1, shelf, peak))  # [6, groups, sections]
    coefs = torch.stack([c[0], c[1], c[2], c[4], c[5]], -1) / c[3].unsqueeze(-1)
    return coefs, 10 ** ((layer.level_mix * k).sum(-1) * LEVEL_DB / 20)


class Control(nn.Module):
    def __init__(self):
        super().__init__()
        for name, value in CONTROL_DEFAULTS.items():
            setattr(self, f"{name}_raw", nn.Parameter(torch.tensor(raw_bounded(value, *CONTROL_BOUNDS[name]))))

    def value(self, name):
        return bounded(getattr(self, f"{name}_raw"), *CONTROL_BOUNDS[name])

    def forward(self, audio, knobs):
        """The three signal controls [rows, 3, n]; the layers add one constant control per knob."""
        abs_audio = smooth_abs(audio)
        signal = torch.stack([one_pole_lowpass(audio * self.value("low_input_gain"), self.value("low_alpha")),
                              one_pole_lowpass(abs_audio, self.value("fast_env_alpha")),
                              one_pole_lowpass(abs_audio, self.value("slow_env_alpha"))], dim=1)
        return signal


class Layer(nn.Module):
    def __init__(self, mode, knobs=0, features=()):
        super().__init__()
        self.mode, self.features = mode, features
        self.branch_gain = nn.Parameter(torch.ones(1))
        self.branch_bias = nn.Parameter(torch.zeros(1), requires_grad=False)  # a bias only adds DC to the idle floor
        taps = torch.zeros(1, 1, KERNEL_SIZE)
        taps[:, 0, 0] = 0.25
        self.fir_taps = nn.Parameter(taps)
        self.biquad_freq_raw = nn.Parameter(torch.tensor([raw_freq(s[3], s[1], s[2]) for s in BIQUAD_SECTION_SPECS]))
        self.biquad_gain_db_raw = nn.Parameter(torch.tensor([raw_bounded(s[4], GDB_MIN, GDB_MAX) for s in BIQUAD_SECTION_SPECS]))
        self.biquad_q_raw = nn.Parameter(torch.tensor([raw_bounded(s[5], Q_MIN, Q_MAX) for s in BIQUAD_SECTION_SPECS]))
        self.control_mix_raw = nn.Parameter(torch.zeros(CONTROL_ROWS, 3 + knobs))
        self.input_gain_raw = nn.Parameter(torch.tensor(math.log(4.25)))
        self.overshoot_beta_raw = nn.Parameter(torch.tensor(-1.2))
        self.output_gain_raw = nn.Parameter(torch.tensor(0.0))
        # Preamp extras: an asymmetric clip (bias), and per knob a dB and log-frequency move of every biquad
        # section plus a dB level move of the layer, so a tone stack and a volume pot follow their knobs.
        # FASTFIT_SYMMETRIC_CLIP=1 keeps the bias at zero, for runtimes that play no clip bias.
        self.clip_bias_raw = nn.Parameter(torch.tensor(0.0),
                                          requires_grad=os.environ.get("FASTFIT_SYMMETRIC_CLIP") != "1")
        if mode == "tstack":
            c = torch.tensor(np.load(TS_INIT), dtype=torch.float64)
            self.ts_a = nn.Parameter(c[:, :3].log().float())
            self.ts_b = nn.Parameter(c[:, 3:].float())
            self.ts_taper = nn.Parameter(ts_taper_raw(len(TS_KNOBS) + (TS_VOLUME is not None)))
        if mode == "kfir":  # one tap set per corner of the KFIR_KNOBS, mixed multilinearly by their positions
            corner = torch.zeros(2 ** len(KFIR_KNOBS), KERNEL_SIZE)
            corner[:, -1] = 1.0
            self.kfir_taps = nn.Parameter(corner)
        if CORNER:  # every layer parameter = base + a table over the corners of the CORNER knobs
            size = 11 + 5 * (3 + knobs) if mode == "clip" else 3 * len(BIQUAD_SECTION_SPECS) if mode == "biquad" else 0
            if size:
                self.corner = nn.Parameter(torch.zeros(2 ** len(CORNER), size))
        if mode == "clip" and KNOB_GAIN:  # log drive and log level per knob corner
            self.knob_gain = nn.Parameter(torch.zeros(2 ** len(KNOB_GAIN), 2))
        self.eq_mix = nn.Parameter(torch.zeros(len(BIQUAD_SECTION_SPECS), 2, knobs))
        self.level_mix = nn.Parameter(torch.zeros(knobs))
        for name, value in LAYER_DEFAULTS.items():
            setattr(self, f"{name}_raw", nn.Parameter(torch.tensor(raw_bounded(value, *BOUNDS[name]))))
        if "K" in SHAPE_ROWS and mode == "clip":  # log drive, bias, log post-gain
            self.kclip = nn.Parameter(torch.zeros(3, GAIN_POINTS))
        if "B" in SHAPE_ROWS:
            self.bypass = nn.Parameter(torch.ones(1, GAIN_POINTS))
        if mode == "rect":  # gains, thresholds of the + and - branch, log knee width, leak: starts as the identity
            self.rect = nn.Parameter(torch.tensor([0.0, 0.0, 0.0, 0.0, math.log(0.01), 1.0]))

    def forward(self, x, controls, low_gain, low_alpha, knobs):
        y = self.layer_forward(x, controls, low_gain, low_alpha, knobs)
        if getattr(self, "bypass", None) is None:
            return y
        m = gain_curve(self.bypass, self.positions)
        return m * y + (1 - m) * x

    def value(self, name):
        return bounded(getattr(self, f"{name}_raw"), *BOUNDS[name])

    def gains(self):
        return self.input_gain_raw.clamp(math.log(0.1), math.log(GAIN_MAX)).exp(), self.output_gain_raw.clamp(math.log(1e-3), math.log(1e3)).exp()

    def tstack_coefs(self, positions):
        p = ts_taper(self.ts_taper[:len(TS_KNOBS)], positions[:, TS_KNOBS]).double()
        w = corner_weights(p)
        a, b = w @ self.ts_a.double().exp(), w @ self.ts_b.double()
        a = torch.cat([a[:, :2], torch.minimum(a[:, 2:], 0.98 * a[:, :1] * a[:, 1:2])], 1)  # Hurwitz: stable at any knob
        k = (2 * SAMPLE_RATE / (2 * np.pi * 1000.0)) ** torch.arange(4, dtype=torch.float64)
        bz = (b * k) @ TS_BILIN
        az = (torch.cat([torch.ones_like(a[:, :1]), a], 1) * k) @ TS_BILIN
        return az / az[:, :1], bz / az[:, :1]

    def layer_forward(self, x, controls, low_gain, low_alpha, knobs):
        if self.mode == "tstack":
            az, bz = self.tstack_coefs(self.positions)
            x = AF.lfilter(x.double(), az, bz, clamp=False, batching=True).float()
            if TS_VOLUME is not None:
                x = x * ts_taper(self.ts_taper[-1:], self.positions[:, TS_VOLUME:TS_VOLUME + 1])
        if self.mode == "kfir" and not PASSTHRU:
            w = corner_weights(self.positions[:, KFIR_KNOBS])
            taps = self.kfir_taps[:1].expand_as(self.kfir_taps) if KFIR_TIE else self.kfir_taps
            x = F.conv1d(F.pad(x.unsqueeze(0), (KERNEL_SIZE - 1, 0)), (w @ taps).unsqueeze(1), groups=len(x))[0]
        if self.mode == "fir":
            y = F.conv1d(F.pad(x.unsqueeze(1), (KERNEL_SIZE - 1, 0)), self.fir_taps)
            x = ((y + self.branch_bias.view(1, -1, 1)) * self.branch_gain.view(1, -1, 1)).sum(dim=1)
        input_gain, output_gain = self.gains()
        if self.mode == "biquad":
            # A profile without knobs is one group; unique() refuses a zero-width row.
            groups, which = (torch.unique(knobs.detach(), dim=0, return_inverse=True) if knobs.shape[1]
                             else (knobs[:1], torch.zeros(len(knobs), dtype=torch.long)))
            # Coefficients per knob group, gathered per row: one filter pass per section for all rows.
            first = torch.full((len(groups),), len(knobs)).scatter_reduce(0, which, torch.arange(len(knobs)), "amin")
            raw = (corner_weights(self.positions[first][:, CORNER]) @ self.corner).view(len(first), -1, 3) if CORNER else None
            coefs, levels = group_coefficients(self, knobs[first], raw)
            coefs, levels = coefs[which], levels[which]
            for section in range(coefs.shape[1] * (not PASSTHRU)):
                x = IIR2.apply(x.contiguous(), coefs[:, section])
            x = x * levels.unsqueeze(1)
        if self.mode == "rect":  # two diodes after a phase splitter: gp k(x - tp) + gn k(-x - tn) + leak x, k a smooth knee, zero at rest
            mix = 2.0 * torch.tanh(self.control_mix_raw)
            c = (torch.einsum("oc,bct->bot", mix[:, :3], controls) + (knobs @ mix[:, 3:].T).unsqueeze(-1)).unbind(1)
            gp, gn, tp, tn, w = self.rect[0] + c[1], self.rect[1] + c[2], self.rect[2] + c[3], self.rect[3] + c[4], self.rect[4].clamp(-9.0, 2.0).exp()
            k = lambda u: 0.5 * (u + torch.sqrt(u.square() + w * w))
            x = gp * (k(x - tp) - k(-tp)) + gn * (k(-x - tn) - k(-tn)) + (self.rect[5] + c[0]) * x
        if self.mode != "clip":
            return x * output_gain
        knee = getattr(self, "clip_knee", 1.0)  # the in-app fit's knee exponent: x (1 + |x|^n)^(-1/n), scored on the plain path
        if FUSED_CLIP and set(self.features) <= {"bias_env"} and knee == 1.0:
            mix = 2.0 * torch.tanh(self.control_mix_raw[:5])
            if "bias_env" not in self.features:
                mix = torch.cat([mix[:4], torch.zeros_like(mix[4:])])
            p = torch.cat([torch.stack([input_gain, 1.5 * torch.sigmoid(self.overshoot_beta_raw),
                                        self.value("clip_gate_threshold"), self.value("clip_gate_sharpness"), self.value("clip_shape"),
                                        self.value("texture_amount"), self.value("post_clip_low_leak"), low_gain, low_alpha,
                                        output_gain, BIAS_MAX * torch.tanh(self.clip_bias_raw)]),
                           mix.reshape(-1)])
            if CORNER:  # low gain and low alpha (entries 7, 8) belong to the shared control, not the layer
                move = (corner_weights(self.positions[:, CORNER]) @ self.corner).double()
                keep = torch.ones(move.shape[1], dtype=torch.float64)
                keep[7:9] = 0.0
                scale = torch.zeros_like(keep)
                scale[:10] = 1.0  # gains, shapes and rates move by a factor, so they stay positive
                p = p * torch.exp(move * keep * scale) + move * keep * (1 - scale)
            if getattr(self, "kclip", None) is not None:
                g = gain_curve(self.kclip, self.positions)
                p = torch.cat([p[:10].expand(len(x), -1), (p[10] + g[:, 1:2]).to(p.dtype), p[11:].expand(len(x), -1)], 1)
                return ClipLayer.apply(x * g[:, :1].exp(), controls, knobs, p) * g[:, 2:].exp()
            if not KNOB_GAIN:
                return ClipLayer.apply(x, controls, knobs, p)
            g = corner_weights(self.positions[:, KNOB_GAIN]) @ self.knob_gain
            return ClipLayer.apply(x * g[:, :1].exp(), controls, knobs, p) * g[:, 1:].exp()
        controls = torch.cat([controls, knobs.unsqueeze(-1).expand(-1, -1, x.shape[-1])], dim=1)
        drive_mod, threshold_mod, shape_mod, overshoot_mod, bias_mod, memory_mod = torch.einsum(
            "oc,bct->bot", 2.0 * torch.tanh(self.control_mix_raw), controls).unbind(dim=1)
        g = gain_curve(self.kclip, self.positions) if getattr(self, "kclip", None) is not None else torch.zeros(len(x), 3)
        driven = x * g[:, :1].exp() * input_gain * torch.clamp(1.0 + drive_mod, min=0.25)
        slope = driven - F.pad(driven, (1, 0))[:, :-1]
        spiked = driven + 1.5 * torch.sigmoid(self.overshoot_beta_raw) * torch.clamp(1.0 + overshoot_mod, min=0.0) * slope
        bias = rest_bias = BIAS_MAX * torch.tanh(self.clip_bias_raw) + g[:, 1:2]
        if "bias_env" in self.features:
            bias = bias + bias_mod
        if "sag" in self.features:
            bias = bias - self.value("sag_amount") * one_pole_lowpass(torch.relu(spiked), self.value("sag_decay"))
        biased = spiked + bias
        threshold = self.value("clip_gate_threshold") * torch.clamp(1.0 + threshold_mod, min=0.25)
        sharpness = self.value("clip_gate_sharpness")
        gate = torch.sigmoid((smooth_abs(biased) - threshold) * sharpness)
        hardness = 1.0 + shape_mod + self.value("texture_amount") * gate
        if "memory" in self.features:
            hardness = hardness + self.value("hysteresis_amount") * torch.sigmoid((smooth_abs(controls[:, 2] + memory_mod) - threshold) * sharpness)
        shape = self.value("clip_shape") * torch.clamp(hardness, min=0.25)
        if "edge" in self.features:
            biased = biased + self.value("edge_texture_amount") * gate * torch.tanh(self.value("edge_texture_gain") * slope)
        q = lambda u: (1.0 + u.pow(knee)).pow(-1.0 / knee)
        clipped = biased * q(shape * smooth_abs(biased)) - rest_bias * q(shape * smooth_abs(rest_bias))
        restore = one_pole_lowpass((spiked - clipped) * low_gain, low_alpha)
        return (clipped + self.value("post_clip_low_leak") * restore) * output_gain * g[:, 2:].exp()


class Model(nn.Module):
    """State-dict compatible with SuperSimpleAmpModel(branches=1, kernel_size=32)."""

    def __init__(self, pattern=LAYER_PATTERN, knobs=(), features=None):
        super().__init__()
        self.knobs = list(knobs)  # [(name, default)]
        self.features = tuple(FEATURES if features is None else features)
        self.pairs = len(self.knobs) * (len(self.knobs) - 1) // 2 if "knob_pairs" in self.features else 0
        self.control = Control()
        self.layers = nn.ModuleList([Layer(m, len(self.knobs) + self.pairs, self.features) for m in pattern])
        # Per knob, the control value at positions 0, 1/4 ... 1, interpolated linearly: a taper the fit learns.
        self.knob_curve = nn.Parameter(torch.linspace(0.0, 1.0, CURVE_POINTS).repeat(len(self.knobs), 1))
        self.register_buffer("knob_default", torch.tensor([d for _, d in self.knobs], dtype=torch.float32))
        self.polarity = 1.0  # an inverting preamp's sign, set before the fit and exported in gain_scale
        self.knob_warp = os.environ.get("KNOB_WARP") == "1"  # curve points at (i / (points - 1))^2: dense where a log pot moves most
        self.zero_knobs = [int(i) for i in os.environ.get("LEVEL_ZERO", "").split(",") if i]  # level knobs that fade to silence over the first curve segment
        if "B2" in SHAPE_ROWS:  # the clean path: a 16-tap FIR from the input, its gain over the gain knob, starting off
            self.skip_taps = nn.Parameter(F.one_hot(torch.tensor(0), 16).float())
            self.skip_gain = nn.Parameter(torch.zeros(1, GAIN_POINTS))

    def knob_controls(self, positions):  # [rows, knobs] positions -> curve value minus its value at the default
        def curve(pos):
            scaled = (pos.clamp(0.0, 1.0).sqrt() if getattr(self, "knob_warp", False) else pos.clamp(0.0, 1.0)) * (CURVE_POINTS - 1)
            index = scaled.floor().clamp(max=CURVE_POINTS - 2).long()
            frac = scaled - index
            lo = torch.gather(self.knob_curve.expand(pos.shape[0], -1, -1), 2, index.unsqueeze(-1)).squeeze(-1)
            hi = torch.gather(self.knob_curve.expand(pos.shape[0], -1, -1), 2, (index + 1).unsqueeze(-1)).squeeze(-1)
            return lo + (hi - lo) * frac
        k = curve(positions) - curve(self.knob_default.expand_as(positions))
        if self.pairs:
            i, j = torch.triu_indices(k.shape[1], k.shape[1], 1)
            k = torch.cat([k, k[:, i] * k[:, j]], 1)
        return k

    def forward(self, audio, positions=None):  # [rows, time], [rows, knobs] knob positions
        if positions is None:
            positions = self.knob_default.expand(audio.shape[0], -1)
        knobs = self.knob_controls(positions)
        controls = self.control(audio, knobs)
        low_gain, low_alpha = self.control.value("low_input_gain"), self.control.value("low_alpha")
        x = audio
        for layer in self.layers:
            layer.positions = positions
            x = layer(x, controls, low_gain, low_alpha, knobs)
        if getattr(self, "skip_taps", None) is not None:
            clean = F.conv1d(F.pad(audio.unsqueeze(1), (15, 0)), self.skip_taps.flip(0).view(1, 1, 16))[:, 0]
            x = x + gain_curve(self.skip_gain, positions) * clean
        if getattr(self, "zero_knobs", None):
            x = x * (positions[:, self.zero_knobs] * (CURVE_POINTS - 1)).clamp(0.0, 1.0).prod(1, keepdim=True)
        return x * self.polarity


def load_profile_json(model: Model, path: Path) -> float:
    data = json.loads(Path(path).read_text())
    if not set(data.get("features", ())) <= set(model.features):
        raise ValueError(f"{path} plays {data.get('features')}, the model only {model.features}")
    with torch.no_grad():
        for name in CONTROL_DEFAULTS:
            getattr(model.control, f"{name}_raw").fill_(raw_bounded(data["control"][name], *CONTROL_BOUNDS[name]))
        for layer, d in zip(model.layers, data["layers"], strict=True):
            layer.branch_gain.copy_(torch.tensor(d["branch_gain"]))
            layer.fir_taps.copy_(torch.tensor(d["fir_taps"]).view(1, 1, -1))
            if "kfir_taps" in d:
                layer.kfir_taps.copy_(torch.tensor(d["kfir_taps"]))
            for i, s in enumerate(d["biquad_sections"]):
                spec = BIQUAD_SECTION_SPECS[i]
                layer.biquad_freq_raw[i] = raw_freq(s["freq_hz"], spec[1], spec[2])
                layer.biquad_gain_db_raw[i] = raw_bounded(s["gain_db"], GDB_MIN, GDB_MAX)
                layer.biquad_q_raw[i] = raw_bounded(s["q"], Q_MIN, Q_MAX)
            mix = torch.atanh(torch.tensor(d["control_mix"]).clamp(-1.999999, 1.999999) / 2.0)
            layer.control_mix_raw.zero_()
            rows, columns = min(mix.shape[0], CONTROL_ROWS), min(mix.shape[1], layer.control_mix_raw.shape[1])
            layer.control_mix_raw[:rows, :columns] = mix[:rows, :columns]
            layer.input_gain_raw.fill_(math.log(d["input_gain"]))
            layer.clip_bias_raw.fill_(math.atanh(max(-0.999999, min(0.999999, d.get("clip_bias", 0.0) / BIAS_MAX))))
            if "knob_level_db" in d:
                n = min(len(d["knob_level_db"]), len(layer.level_mix))
                layer.level_mix[:n] = torch.tensor(d["knob_level_db"][:n]) / LEVEL_DB
            for i, s in enumerate(d["biquad_sections"]):
                if "knob_gain_db" in s:
                    n = min(len(s["knob_gain_db"]), layer.eq_mix.shape[2])
                    layer.eq_mix[i, 0, :n] = torch.tensor(s["knob_gain_db"][:n]) / EQ_DB
                    layer.eq_mix[i, 1, :n] = torch.tensor(s["knob_octaves"][:n])
            layer.overshoot_beta_raw.fill_(logit(d["overshoot_beta"] / 1.5))
            layer.output_gain_raw.fill_(math.log(d["output_gain"]))
            for name, default in LAYER_DEFAULTS.items():
                getattr(layer, f"{name}_raw").fill_(raw_bounded(d.get(name, default), *BOUNDS[name]))
            if layer.mode == "rect":
                layer.rect.copy_(torch.tensor(d["rect"][:4] + [math.log(d["rect"][4]), d["rect"][5]]))
            if "knob_clip" in d and getattr(layer, "kclip", None) is not None:  # a plain model (scoring) plays the K rows as before
                layer.kclip.copy_(torch.tensor(d["knob_clip"]["curve"]))
            layer.clip_knee = d.get("clip_knee", 1.0)
        if "skip" in data and getattr(model, "skip_taps", None) is not None:
            model.skip_taps.copy_(torch.tensor(data["skip"]["taps"]))
            model.skip_gain[0].copy_(torch.tensor(data["skip"]["gain_curve"]))
        for index, knob in enumerate(data.get("knobs", [])[:len(model.knobs)]):
            if "curve" in knob:
                model.knob_curve[index] = F.interpolate(torch.tensor(knob["curve"])[None, None], CURVE_POINTS, mode="linear", align_corners=True)[0, 0]
    gain = float(data.get("gain_scale", 1.0))
    model.polarity = math.copysign(1.0, gain)
    return abs(gain)


@functools.cache
def hann(n):
    return torch.hann_window(n)


CLIPAMT_BANDS = ((40, 150), (150, 400), (400, 2000), (2000, 8000))


def clip_amount(x, y):
    """How much y clips against its own input x, phase-free so Full and Lite compare without sample alignment: gain per
    1024-sample frame (the compression curve), output level and nonlinear share (1 - input/output coherence) per band, and
    the frame kurtosis (flat-topped waveforms read low). Returns (descriptors, frame weights)."""
    X, Y = (torch.stft(a, 1024, 512, window=hann(1024), return_complex=True) for a in (x, y))
    pxx, pyy = X.abs().square(), Y.abs().square()
    lx = 10 * torch.log10(pxx.sum(1) + 1e-12)
    gain = 10 * torch.log10(pyy.sum(1) + 1e-12) - lx
    sxx, syy = pxx.sum(-1), pyy.sum(-1)
    coh = ((X.conj() * Y).sum(-1).abs().square() / (sxx * syy + 1e-20)).clamp(max=1)
    f = torch.fft.rfftfreq(1024, 1 / SAMPLE_RATE)
    level, share = [], []
    for lo, hi in CLIPAMT_BANDS:
        b = (f >= lo) & (f < hi)
        level.append(10 * torch.log10(syy[:, b].sum(-1) + 1e-12))
        share.append(10 * torch.log10(((1 - coh[:, b]) * syy[:, b]).sum(-1) / (syy[:, b].sum(-1) + 1e-12) + 1e-4))
    fr = y.unfold(-1, 1024, 512)
    kurt = 10 * torch.log10(fr.pow(4).mean(-1) / (fr.square().mean(-1).square() + 1e-20) + 1e-6)
    w = ((lx > lx.amax(-1, keepdim=True) - 50) & (lx > -100)).float()
    return dict(input=lx, gain=gain, level=torch.stack(level, -1), share=torch.stack(share, -1), kurt=kurt), w


def load_mono(path):
    cache = Path(str(path) + ".npy")
    if cache.exists() and cache.stat().st_mtime >= Path(path).stat().st_mtime:
        return torch.from_numpy(np.load(cache))
    audio, sr = sf.read(path, always_2d=True, dtype="float32")
    np.save(cache, audio.mean(axis=1).astype(np.float32))
    assert sr == SAMPLE_RATE, f"expected {SAMPLE_RATE} Hz, got {sr}"
    return torch.from_numpy(audio.mean(axis=1).copy())


CURVE_POINTS = int(os.environ.get("CURVE_POINTS", "5"))  # 5 cannot follow a log pot below a quarter turn
LEVEL_DB, EQ_DB = 20.0, 6.0  # knob moves are fitted in these units, so the optimiser's steps reach real dB


SETTLE_SECONDS = 1.0  # silence the model runs from zero state before a take, as the runtime's reset does


def settled(model, audio, positions=None):
    """The model over [rows, time] from its settled no-input state: a second of silence run first, then dropped."""
    lead = int(SETTLE_SECONDS * SAMPLE_RATE)
    return model(F.pad(audio, (lead, 0)), positions)[:, lead:]
