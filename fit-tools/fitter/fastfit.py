#!/usr/bin/env python3
"""Fast fitter for SuperSimple power-amp profiles (Marshall shape by default).

Same model, parametrisation, loss and JSON export as rpi-pedal-buildroot
training/train_super_simple_amp.py (supersimple-shared-control-cell), but:
  * the recursive filters (biquads, one-poles) run in a small OpenMP C kernel
    with an adjoint backward pass (time-reversed all-pole filter), instead of
    the per-sample autograd loop of torchaudio.lfilter;
  * minibatch Adam on warm-led crops (minibatch_fit), or with --full-batch L-BFGS on a stratified subset of
    8192-sample chunks; the reported loss is the objective over every chunk of every setting's whole take;
  * optional warm start from any profile JSON of the same shape;
  * the 8192-point mel term can be swapped for a multi-resolution STFT whose
    low band runs on a 16x decimated signal (--spectral mrstft).
The C kernel is compiled once with gcc into a temp dir and unlinked after load.

  fastfit.py fit --input in.wav --target tgt.wav --json-out profile.json [--init other.json]
  fastfit.py render --json profile.json --input in.wav --out out.wav
"""
from __future__ import annotations

import argparse
import ctypes
import functools
import json
import math
import os
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
import soundfile as sf
import torch
import torch.nn.functional as F
import torchaudio.functional as AF
from torch import nn
from torch.nn.utils import parameters_to_vector, vector_to_parameters
from torch.optim.lbfgs import _strong_wolfe

SAMPLE_RATE = 48_000
FUSED_CLIP = True
LAYER_PATTERN = ["biquad", "clip", "biquad", "clip", "fir", "clip"]
PREAMP_PATTERN = ["biquad", "clip", "biquad", "clip", "biquad", "clip", "biquad"]
KERNEL_SIZE = int(os.environ.get("LITE_TAPS", "32"))  # FIR and knob FIR taps
CHUNK = 8192
LOSS = dict(mse=0.2, edge=0.04, esr=0.03, mel=0.05, sat_wave=2.0, sat_edge=4.0, sat_thr=1.5, sat_soft=0.25,
            mel_n_fft=8192, mel_hop=2048, mel_bins=256, mel_f_min=10.0, mel_f_max=24_000.0, late_tap=0.005, high_band=0.0, gap=0.0, bands=0.0, short=0.0, level=0.0, corner=0.0, dc=0.0, clipamt=0.0, nam=0.0, nam_gain=1.0, nam_mrstft=5e-4)
for _k, _v in os.environ.items():  # LOSS_EDGE=0.4 etc. override a weight
    if _k.startswith("LOSS_") and _k[5:].lower() in LOSS:
        LOSS[_k[5:].lower()] = float(_v)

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
WAVE_LOG = os.environ.get("WAVE_LOG") == "1"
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


def freq_from_raw(raw, lo, hi):
    return torch.exp(math.log(lo) + (math.log(hi) - math.log(lo)) * torch.sigmoid(raw))


def raw_freq(value, lo, hi):
    value = min(hi, max(lo, value))
    return logit((math.log(value) - math.log(lo)) / (math.log(hi) - math.log(lo)))


def smooth_abs(x, eps=1.0e-6):
    return torch.sqrt(x.square() + eps)


def biquad_coefficients(kind, f, gain_db, q):
    # Double, as the runtime derives them: float32 coefficients misplace a low band's poles.
    f, gain_db, q = f.double(), gain_db.double(), torch.clamp(q.double(), min=1.0e-3)
    w0 = 2.0 * np.pi * f / SAMPLE_RATE
    cw, sw = torch.cos(w0), torch.sin(w0)
    alpha = sw / (2.0 * q)
    A = torch.pow(f.new_tensor(10.0), gain_db / 40.0)
    if kind == "low_cut":
        b0, b1, b2 = (1.0 + cw) * 0.5, -(1.0 + cw), (1.0 + cw) * 0.5
        a0, a1, a2 = 1.0 + alpha, -2.0 * cw, 1.0 - alpha
    elif kind == "low_shelf":
        s = 2.0 * torch.sqrt(A) * alpha
        b0 = A * ((A + 1.0) - (A - 1.0) * cw + s)
        b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cw)
        b2 = A * ((A + 1.0) - (A - 1.0) * cw - s)
        a0, a1, a2 = (A + 1.0) + (A - 1.0) * cw + s, -2.0 * ((A - 1.0) + (A + 1.0) * cw), (A + 1.0) + (A - 1.0) * cw - s
    else:
        b0, b1, b2 = 1.0 + alpha * A, -2.0 * cw, 1.0 - alpha * A
        a0, a1, a2 = 1.0 + alpha / A, -2.0 * cw, 1.0 - alpha / A
    return torch.stack([b0 / a0, b1 / a0, b2 / a0]), torch.stack([torch.ones_like(a0), a1 / a0, a2 / a0])


def knob_sections(layer, k):
    """biquad_sections moved by the knob controls k: dB added, frequency scaled by 2^(octaves), both kept in range."""
    out = []
    for (kind, f, g, q), spec, mix in zip(biquad_sections(layer), BIQUAD_SECTION_SPECS, layer.eq_mix):
        out.append((kind, (f * 2 ** (mix[1] * k).sum()).clamp(spec[1], spec[2]), (g + (mix[0] * k).sum() * EQ_DB).clamp(-30.0, 30.0), q))
    return out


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


def biquad_sections(layer) -> list[tuple[str, torch.Tensor, torch.Tensor, torch.Tensor]]:
    out = []
    for i, (kind, lo, hi, *_rest) in enumerate(BIQUAD_SECTION_SPECS):
        out.append((kind, freq_from_raw(layer.biquad_freq_raw[i], lo, hi),
                    bounded(layer.biquad_gain_db_raw[i], GDB_MIN, GDB_MAX), bounded(layer.biquad_q_raw[i], Q_MIN, Q_MAX)))
    return out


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
        if "K" in SHAPE_ROWS and mode in ("clip", "rect"):  # log drive, bias, log post-gain (a rect's bias row unused)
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
            kc = gain_curve(self.kclip, self.positions).exp().unsqueeze(-1) if getattr(self, "kclip", None) is not None else torch.ones(len(x), 3, 1)
            x = x * kc[:, 0]
            x = (gp * (k(x - tp) - k(-tp)) + gn * (k(-x - tn) - k(-tn)) + (self.rect[5] + c[0]) * x) * kc[:, 2]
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


def export_profile_json(model: Model, gain_scale: float, path: Path) -> None:
    sig = lambda t: float(torch.sigmoid(t).item())
    layers = []
    for layer in model.layers:
        sections = []
        if layer.mode == "biquad":
            for kind, f, g, q in biquad_sections(layer):
                b, a = biquad_coefficients(kind, f.detach(), g.detach(), q.detach())
                sections.append(dict(type=kind, freq_hz=f.item(), gain_db=g.item(), q=q.item(), b0=b[0].item(), b1=b[1].item(),
                                     b2=b[2].item(), a1=a[1].item(), a2=a[2].item()))
                if model.knobs:
                    mix = layer.eq_mix[len(sections) - 1]
                    spec = BIQUAD_SECTION_SPECS[len(sections) - 1]
                    sections[-1].update(knob_gain_db=(mix[0] * EQ_DB).tolist(), knob_octaves=mix[1].tolist(), freq_min=spec[1], freq_max=spec[2])
        layers.append(dict(
            branch_gain=layer.branch_gain.tolist(), branch_bias=layer.branch_bias.tolist(),
            fir_taps=layer.fir_taps.squeeze(1).tolist(),
            input_gain=layer.gains()[0].item(), overshoot_beta=1.5 * sig(layer.overshoot_beta_raw),
            output_gain=layer.gains()[1].item(), clip_bias=BIAS_MAX * math.tanh(layer.clip_bias_raw.item()),
            **(dict(knob_level_db=(layer.level_mix * LEVEL_DB).tolist()) if model.knobs and layer.mode == "biquad" else {}),
            **(dict(kfir_knobs=KFIR_KNOBS, kfir_taps=layer.kfir_taps.tolist()) if layer.mode == "kfir" else {}),
            **(dict(rect=layer.rect[:4].tolist() + [layer.rect[4].clamp(-9.0, 2.0).exp().item(), layer.rect[5].item()]) if layer.mode == "rect" else {}),
            layer_mode=layer.mode, fir_enabled=layer.mode == "fir", clip_enabled=layer.mode == "clip",
            biquad_enabled=layer.mode == "biquad", biquad_sections=sections,
            post_clip_low_leak=layer.value("post_clip_low_leak").item(),
            control_mix=(2.0 * torch.tanh(layer.control_mix_raw)).tolist(),
            **{name: layer.value(name).item() for name in LAYER_DEFAULTS if name != "post_clip_low_leak"}))
    data = dict(branches=1, kernel_size=KERNEL_SIZE, num_layers=len(layers), layer_pattern=[l.mode for l in model.layers],
                **(dict(features=list(model.features)) if model.features else {}),
                gain_scale=gain_scale * model.polarity, control={n: model.control.value(n).item() for n in CONTROL_DEFAULTS}, layers=layers)
    if model.knobs:
        data["knobs"] = [dict(name=name, default=default, curve=curve) for (name, default), curve
                         in zip(model.knobs, model.knob_curve.tolist())]
    Path(path).write_text(json.dumps(data, indent=2) + "\n")


@functools.cache
def mel_filter_bank():
    return AF.melscale_fbanks(n_freqs=LOSS["mel_n_fft"] // 2 + 1, f_min=LOSS["mel_f_min"], f_max=LOSS["mel_f_max"],
                              n_mels=LOSS["mel_bins"], sample_rate=SAMPLE_RATE)


@functools.cache
def hann(n):
    return torch.hann_window(n)


def mel_spectrogram(audio):
    n_fft = LOSS["mel_n_fft"]
    spec = AF.spectrogram(audio, pad=0, window=hann(n_fft), n_fft=n_fft, hop_length=LOSS["mel_hop"],
                          win_length=n_fft, power=2.0, normalized=False, center=True, pad_mode="reflect", onesided=True)
    return torch.log1p(torch.matmul(spec.transpose(-1, -2), mel_filter_bank()).transpose(-1, -2))


def log_power_stft(audio, n_fft):
    spec = torch.stft(audio, n_fft, hop_length=n_fft // 4, window=hann(n_fft), center=True,
                      pad_mode="reflect", return_complex=True)
    return torch.log1p(spec.real.square() + spec.imag.square())


def mrstft_loss(pred, target):
    """Log-power STFT L1 at 256/1024 points, plus a ~6 Hz-bin low band from a 16x decimated 512-point STFT."""
    loss = sum(F.l1_loss(log_power_stft(pred, n), log_power_stft(target, n)) for n in (256, 1024)) / 2.0
    low_p, low_t = (F.avg_pool1d(x.unsqueeze(1), 16).squeeze(1) * 16.0 for x in (pred, target))
    low_bins = 52  # 0..300 Hz at 3 kHz / 512
    loss = loss + F.l1_loss(log_power_stft(low_p, 512)[:, :low_bins], log_power_stft(low_t, 512)[:, :low_bins])
    return loss

RECORD, PARTS, ON_START = False, {}, None  # loss parts of the last objective() call (shares in the loss grid); hook before L-BFGS
NAM_RESOLUTIONS = ((1024, 120, 600), (2048, 240, 1200), (512, 50, 240))  # auraloss MultiResolutionSTFTLoss() defaults: fft, hop, window


def nam_mrstft(pred, target):
    """auraloss MultiResolutionSTFTLoss() as upstream NAM calls it: per resolution spectral convergence plus mean |log magnitude|
    difference (Hann, torch.stft centre/reflect, magnitude floored at sqrt(1e-8)), averaged over the resolutions."""
    total = 0.0
    for n_fft, hop, win in NAM_RESOLUTIONS:
        p, t = ((s.real.square() + s.imag.square()).clamp(min=1e-8).sqrt()
                for s in (torch.stft(a, n_fft, hop, win, hann(win), return_complex=True) for a in (pred, target)))
        total = total + torch.linalg.norm(t - p) / torch.linalg.norm(t) + F.l1_loss(p.log(), t.log())
    return total / len(NAM_RESOLUTIONS)


def nam_objective(pred, tgt):
    """Upstream NAM's loss: MSE + 5e-4 x MRSTFT on signals scaled so the pool's target sits at -18 dBFS (LOSS_NAM_GAIN).
    POOL_BALANCE and LOWVOL_WEIGHT, when set, weigh the MSE per chunk as in the recipe (row namb)."""
    p, t = LOSS["nam_gain"] * pred, LOSS["nam_gain"] * tgt["target"]
    mse = (((p - t).square().mean(-1, keepdim=True) * tgt["scale"]).flatten() * tgt.get("row_w", 1.0)).mean()
    spec = nam_mrstft(p, t)
    if RECORD:
        PARTS.update(mse=mse, mrstft=LOSS["nam_mrstft"] * spec)
    return mse + LOSS["nam_mrstft"] * spec



def prepare_target(target, spectral="mel", inp=None):
    """Target-only parts of the trainer's loss, folded into per-sample weights so each eval is two weighted squares."""
    rms = torch.sqrt(torch.mean(target.square(), dim=-1, keepdim=True) + 1.0e-8)
    gate = torch.sigmoid((smooth_abs(target) - LOSS["sat_thr"] * rms) / torch.clamp(LOSS["sat_soft"] * rms, min=1.0e-3))
    n = target.numel()
    wave_w = (LOSS["mse"] * (1.0 + LOSS["sat_wave"] * gate) + LOSS["esr"] / torch.clamp(target.square().mean(), min=1.0e-4)) / n
    edge_w = LOSS["edge"] * (1.0 + LOSS["sat_edge"] * gate[..., 1:] * gate[..., :-1]) / (n - target.numel() // target.shape[-1])
    scale = 1.0
    if BALANCE:
        # Each chunk weighs by its own level (floored), so quiet settings count as much as loud ones.
        power = target.square().mean(dim=-1, keepdim=True)
        scale = power.mean() / torch.clamp(power, min=float(os.environ.get("BALANCE_FLOOR", "1e-3")) * power.mean())
        wave_w, edge_w = wave_w * scale, edge_w * scale
    spec = mel_spectrogram(target) if spectral == "mel" else None
    # Gaps and decays: frames 10 dB or more under the chunk's loudest weigh fully in a per-band dB error, so the
    # quiet tail between notes keeps its level and colour; the floor sits 70 dB under the loudest frame.
    total = torch.stft(target, 1024, 512, window=hann(1024), return_complex=True).abs().square().sum(1)
    floor = (total.amax(-1, keepdim=True) * 1e-7).clamp(min=torch.finfo(target.dtype).tiny).unsqueeze(-1)  # a silent chunk: log10(0) and a nan gradient
    bands = band_db(target, floor)
    level = 10 * torch.log10(total + floor[..., 0])
    gap_w = (level < level.amax(-1, keepdim=True) - 10).float().unsqueeze(-1)
    short = {f"short{n}": log_power_stft(target, n) for n in (128, 256)} if LOSS["short"] else {}
    return dict(**short, scale=scale, level_db=10 * torch.log10(target.square().mean(-1) + 1e-10), target=target, wave_w=wave_w, edge_w=edge_w, diff=torch.diff(target), spec=spec, spectral=spectral,
                high=high_band_db(target), bands=bands, floor=floor, gap_w=gap_w,
                **(dict(input=inp, clipamt=clip_amount(inp, target)) if inp is not None and LOSS["clipamt"] else {}))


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


def clip_amount_loss(pred, tgt):
    (p, _), (t, w) = clip_amount(tgt["input"], pred), tgt["clipamt"]
    wk = w[:, 1:1 + p["kurt"].shape[-1]]
    on = (w.sum(-1) > 0).float().unsqueeze(-1)
    frame = lambda a, b, ww: (ww * (a - b).square()).sum() / ww.sum().clamp(min=1)
    return (frame(p["gain"], t["gain"], w) + frame(p["kurt"], t["kurt"], wk) + frame(p["level"], t["level"], on.expand_as(t["level"]))
            + frame(p["share"], t["share"], on.expand_as(t["share"])))


def high_band_db(audio):
    """Per chunk, the energy above 5 kHz in dB: the band the mel and waveform terms hardly weigh."""
    spectrum = torch.fft.rfft(audio)
    keep = torch.fft.rfftfreq(audio.shape[-1], 1.0 / SAMPLE_RATE) >= 5000.0
    return 10.0 * torch.log10((spectrum.real.square() + spectrum.imag.square())[..., keep].sum(-1) + 1.0e-12)


def noalign_parts(a):
    """Per chunk [rows, time]: level per 1024-sample block in dB, and the frame-averaged power spectrum in 48 log bands in dB."""
    level = 10 * torch.log10(a.reshape(a.shape[0], -1, 1024).square().mean(-1) + 1e-10)
    spec = torch.stft(a, 2048, 512, window=hann(2048), return_complex=True).abs().square().mean(-1)
    return level, 10 * torch.log10(spec @ noalign_bands() + 1e-12)


@functools.cache
def noalign_bands():
    edges = np.geomspace(40.0, 20000.0, 49)
    f = np.fft.rfftfreq(2048, 1.0 / SAMPLE_RATE)
    return torch.tensor(np.stack([(f >= lo) & (f < hi) for lo, hi in zip(edges[:-1], edges[1:])], 1), dtype=torch.float32)


def noalign_objective(pred, target):
    """Alignment-free loss for a clip-only stage: |level error| per block plus |band error| per chunk, in dB, counted only
    where the target is above 70 dB under the chunk's loudest block / band."""
    (lp, sp), (lt, st) = noalign_parts(pred), noalign_parts(target)
    wl = (lt > lt.amax(-1, keepdim=True) - 70).float() * (lt > -100).float()
    ws = (st > st.amax(-1, keepdim=True) - 70).float() * (lt.amax(-1, keepdim=True) > -100).float()
    return (wl * (lp - lt).abs()).sum() / wl.sum().clamp(min=1) + (ws * (sp - st).abs()).sum() / ws.sum().clamp(min=1)


def objective(pred, tgt, model):
    if LOSS["nam"]:
        return nam_objective(pred, tgt)
    if NOALIGN:
        return noalign_objective(pred, tgt["target"])
    wave = (tgt["wave_w"] * (pred - tgt["target"]).square()).sum(-1)
    if WAVE_LOG:  # per chunk z*log(1 + e/z), z = the chunk's loss at silence: a too loud chunk costs about as much as a too quiet one
        z = (tgt["wave_w"] * tgt["target"].square()).sum(-1).clamp(min=1e-12)
        wave = z * torch.log1p(wave / z)
    rw = tgt.get("row_w", 1.0)  # optional per-row weight (ROW weights set by the pool loop)
    wave = (wave * rw).sum()
    edge = ((tgt["edge_w"] * (torch.diff(pred) - tgt["diff"]).square()).sum(-1) * rw).sum()
    if tgt["spectral"] == "mel":
        spec = F.l1_loss(mel_spectrogram(pred), tgt["spec"])
    else:
        spec = mrstft_loss(pred, tgt["target"])
    high = (high_band_db(pred) - tgt["high"]).square().mean() * LOSS["high_band"]
    # Full band: every band's dB error counts alike on every frame, and more in the gaps.
    weight = LOSS["bands"] + LOSS["gap"] * tgt["gap_w"]
    gap = (weight * (band_db(pred, tgt["floor"]) - tgt["bands"]).square()).sum() / tgt["bands"].numel() if LOSS["gap"] or LOSS["bands"] else 0.0
    # Attacks: 128/256-point log spectra, short enough that a pick attack sits in one frame.
    short = sum(F.l1_loss(log_power_stft(pred, n), tgt[f"short{n}"]) for n in (128, 256)) / 2 if LOSS["short"] else 0.0
    # Level per piece in dB, so a setting that is a few dB off costs as much at any loudness.
    level = ((10 * torch.log10(pred.square().mean(-1) + 1e-10) - tgt["level_db"]).square() * rw).mean() if LOSS["level"] else 0.0
    # Offset per piece against the piece's own level: asymmetric clipping leaves one that the waveform term hardly weighs.
    dc = ((pred.mean(-1) - tgt["target"].mean(-1)).square() / torch.clamp(tgt["target"].square().mean(-1), min=1.0e-4)).mean() if LOSS["dc"] else 0.0
    clipamt = clip_amount_loss(pred, tgt) if "clipamt" in tgt else 0.0
    if RECORD:
        PARTS.update(clipamt=LOSS["clipamt"] * clipamt, wave=wave, edge=edge, spec=LOSS["mel"] * spec, high=high, gap=gap, short=LOSS["short"] * short, level=LOSS["level"] * level,
                     dc=LOSS["dc"] * dc, late_tap=LOSS["late_tap"] * late_tap_penalty(model))
    return LOSS["clipamt"] * clipamt + LOSS["dc"] * dc + wave + edge + LOSS["mel"] * spec + high + gap + LOSS["short"] * short + LOSS["level"] * level + LOSS["late_tap"] * late_tap_penalty(model) + LOSS["corner"] * sum(
        layer.corner.square().sum() for layer in model.layers if hasattr(layer, "corner"))


GAP_BANDS = ((0, 300), (300, 2000), (2000, 6000), (6000, 12000), (12000, 24000))


def band_db(audio, floor):
    """dB per 1024-sample frame (hop 512) and band, above a per-row floor: [rows, frames, bands]."""
    spec = torch.stft(audio, 1024, 512, window=hann(1024), return_complex=True).abs().square()
    f = torch.fft.rfftfreq(1024, 1 / SAMPLE_RATE)
    power = torch.stack([spec[:, (f >= lo) & (f < hi)].sum(1) for lo, hi in GAP_BANDS], -1)
    return 10 * torch.log10(power + floor)


def late_tap_penalty(model):
    weights = torch.linspace(1.0, 0.0, KERNEL_SIZE).pow(4.0)  # conv1d puts the newest sample on the last tap
    terms = [torch.zeros(())]
    for layer in model.layers:
        if layer.mode == "fir":
            energy = layer.fir_taps.squeeze(1).square()
            terms.append(((energy * weights).sum(-1) / energy.sum(-1).clamp(min=1.0e-8)).sum())
    return torch.stack(terms).mean()


def load_mono(path):
    cache = Path(str(path) + ".npy")
    if cache.exists() and cache.stat().st_mtime >= Path(path).stat().st_mtime:
        return torch.from_numpy(np.load(cache))
    audio, sr = sf.read(path, always_2d=True, dtype="float32")
    np.save(cache, audio.mean(axis=1).astype(np.float32))
    assert sr == SAMPLE_RATE, f"expected {SAMPLE_RATE} Hz, got {sr}"
    return torch.from_numpy(audio.mean(axis=1).copy())


def chunk_starts(total):
    starts = list(range(0, total - CHUNK + 1, CHUNK))
    if starts[-1] != total - CHUNK:
        starts.append(total - CHUNK)
    return starts


def informative_chunks(x, count):
    """Stratified over input level: quiet to loud chunks of both settings, evenly spaced in rank."""
    starts = chunk_starts(x.numel())
    if count >= len(starts):
        return starts
    levels = torch.stack([x[s:s + CHUNK].square().mean() for s in starts])
    order = torch.argsort(levels).tolist()
    if count == 1:
        return [starts[order[3 * len(order) // 4]]]
    return sorted(starts[order[round(i * (len(order) - 1) / (count - 1))]] for i in range(count))


def optimal_gain(pred, target):
    pp = float((pred * pred).sum())
    return 1.0 if pp <= 1.0e-12 else max(0.05, min(20.0, float((pred * target).sum()) / pp))


CURVE_POINTS = int(os.environ.get("CURVE_POINTS", "5"))  # 5 cannot follow a log pot below a quarter turn
LEVEL_DB, EQ_DB = 20.0, 6.0  # knob moves are fitted in these units, so the optimiser's steps reach real dB
BALANCE = False
HOT_SHARE = {"plus6": 13 / 80, "plus12": 7 / 80, "take2": float(os.environ.get("TAKE2_SHARE", 20 / 80)), "minus12": 7 / 80, "minus20": 7 / 80, "minus40": 7 / 80}  # of the chunks, against the recorded level


def batch(settings, chunks, spectral, hot=(), seed=None):
    """chunks stratified chunks from every setting, plus its +6/+12 dB pairs at HOT_SHARE:
    (input rows, knob rows, prepared target)."""
    xs, ks, ys = [], [], []
    pairs = [(x, y, k, chunks) for x, y, k in settings]
    pairs += [(x, y, k, max(1, round(chunks * HOT_SHARE[trim]))) for trim, x, y, k in hot]
    for x, y, knobs, count in pairs:
        gen = None if seed is None else torch.Generator().manual_seed(seed * 7919 + len(xs))
        starts = informative_chunks(x, count) if gen is None else sorted(
            chunk_starts(x.numel())[i] for i in torch.randperm(len(chunk_starts(x.numel())), generator=gen)[:count].tolist())
        for start in starts:
            xs.append(x[start:start + CHUNK]); ys.append(y[start:start + CHUNK]); ks.append(knobs)
    return torch.stack(xs), torch.stack(ks), prepare_target(torch.stack(ys), spectral)


@torch.no_grad()
def warmup_samples(model, positions, cap):
    """Eight time constants of the model's slowest recursive state (envelopes, low restore, biquad poles at every
    setting's knobs), at most cap seconds: the lead a crop needs to start from the state the whole take leaves there."""
    radii = [float(model.control.value(n)) for n in ("low_alpha", "fast_env_alpha", "slow_env_alpha")]
    for k in model.knob_controls(torch.unique(positions, dim=0) if positions.shape[1] else positions[:1]):
        for layer in model.layers:
            if layer.mode == "biquad":
                for kind, f, g, q in knob_sections(layer, k):
                    radii.append(float(np.abs(np.roots(biquad_coefficients(kind, f, g, q)[1].numpy())).max()))
            if "sag" in model.features:
                radii.append(float(layer.value("sag_decay")))
    tau = -1.0 / math.log(min(max(radii), 0.99995))
    return int(min(cap * SAMPLE_RATE, 8 * tau))


SKIP_SECONDS = 0.0  # the full circuit's own warm-up (supplies, coupling caps, bias) at the start of every render
SETTLE_SECONDS = 1.0  # silence the model runs from zero state before a take, as the runtime's reset does


def skip_samples(x):
    return min(int(SKIP_SECONDS * SAMPLE_RATE), (x.numel() - CHUNK) // CHUNK * CHUNK)


def settled(model, audio, positions=None):
    """The model over [rows, time] from its settled no-input state: a second of silence run first, then dropped."""
    lead = int(SETTLE_SECONDS * SAMPLE_RATE)
    return model(F.pad(audio, (lead, 0)), positions)[:, lead:]


def crop_rows(picks, chunks, warm, spectral):
    """picks = [(input, target, knob offsets, start)]: per pick chunks*CHUNK samples from start, led by warm input
    samples (silence before the file start, as the render had): (input rows, knob rows, prepared target)."""
    n, xs, ys = chunks * CHUNK, [], []
    for x, y, _, s in picks:
        xs.append(F.pad(x[max(0, s - warm):s + n], (max(0, warm - s), 0)))
        ys.append(y[s:s + n].reshape(chunks, CHUNK))
    return torch.stack(xs), torch.stack([k for _, _, k, _ in picks]), prepare_target(torch.cat(ys), spectral)


def epoch_crops(settings, hot, chunks, gen):
    """Every setting after its first SKIP_SECONDS cut into non-overlapping crops (the last one flush with the end),
    plus each hot pair's crops at its HOT_SHARE, in a fresh random order: one epoch."""
    n, out = chunks * CHUNK, []
    for x, y, k, share in [(x, y, k, 1.0) for x, y, k in settings] + [(x, y, k, HOT_SHARE[t]) for t, x, y, k in hot]:
        starts = list(range(skip_samples(x), x.numel() - n + 1, n))
        starts += [x.numel() - n] if starts[-1] != x.numel() - n else []
        keep = torch.randperm(len(starts), generator=gen)[:max(1, round(share * len(starts)))]
        out += [(x, y, k, starts[i]) for i in keep.tolist()]
    return [out[i] for i in torch.randperm(len(out), generator=gen).tolist()]


def epoch_blocks(settings, hot, chunks, rows, gen):
    """One epoch's crops grouped into steps of `rows` crops from the same setting, so a step's filters run once for
    all its rows with one set of knob coefficients; the steps come in a random order."""
    by_setting = {}
    for c in epoch_crops(settings, hot, chunks, gen):
        by_setting.setdefault(id(c[0]), []).append(c)
    blocks = [g[i:i + rows] for g in by_setting.values() for i in range(0, len(g), rows)]
    return [blocks[i] for i in torch.randperm(len(blocks), generator=gen).tolist()]


def minibatch_fit(model, params, settings, hot, spectral, mb, log):
    """Adam on minibatches of mb.rows warm-led crops of mb.chunks chunks, mb.epochs passes over every setting's
    crops (a fraction is a random share of them), cosine learning rate from mb.lr down to 5 %. Every mb.every steps
    the loss on a fixed validation draw is checked and the best parameters are kept."""
    gen = torch.Generator().manual_seed(mb.seed)
    crops = epoch_crops(settings, hot, mb.chunks, gen)
    steps = max(1, round(mb.epochs * len(crops) / mb.rows))
    val_picks = [crops[i] for i in torch.randperm(len(crops), generator=gen)[:max(mb.rows, len(settings))].tolist()]
    positions = torch.stack([k for _, _, k in settings])
    warm = val_warm = warmup_samples(model, positions, mb.warmup)
    val = crop_rows(val_picks, mb.chunks, val_warm, spectral)

    def val_loss():
        with torch.no_grad():
            return float(objective(model(val[0], val[1])[:, val_warm:].reshape(-1, CHUNK), val[2], model))

    m1, m2 = [torch.zeros_like(p) for p in params], [torch.zeros_like(p) for p in params]
    best, best_state, t0, order = val_loss(), [p.detach().clone() for p in params], time.perf_counter(), []
    steps = max(1, round(mb.epochs * len(crops) / mb.rows))
    for step in range(steps):
        if len(order) < mb.rows:
            order += epoch_crops(settings, hot, mb.chunks, gen)
        picks, order = order[:mb.rows], order[mb.rows:]
        xb, kb, yb = crop_rows(picks, mb.chunks, warm, spectral)
        for p in params:
            p.grad = None
        objective(model(xb, kb)[:, warm:].reshape(-1, CHUNK), yb, model).backward()
        lr = mb.lr * (0.05 + 0.475 * (1.0 + math.cos(math.pi * step / steps)))
        with torch.no_grad():
            for p, a, b in zip(params, m1, m2):  # Adam, by hand: torch.optim imports torch._dynamo (seconds)
                g = torch.zeros_like(p) if p.grad is None else p.grad
                a.mul_(0.9).add_(g, alpha=0.1)
                b.mul_(0.999).addcmul_(g, g, value=0.001)
                p.sub_(lr * (a / (1 - 0.9 ** (step + 1))) / ((b / (1 - 0.999 ** (step + 1))).sqrt() + 1e-8))
        if (step + 1) % mb.every == 0 or step == steps - 1:
            loss = val_loss()
            log(f"[fastfit] curve step={step + 1} val={loss:.6f} seconds={time.perf_counter() - t0:.1f}")
            if loss < best:
                best, best_state = loss, [p.detach().clone() for p in params]
            warm = warmup_samples(model, positions, mb.warmup)
    with torch.no_grad():
        for p, b in zip(params, best_state):
            p.copy_(b)
    log(f"[fastfit] minibatch steps={steps} crops/epoch={len(crops)} warm={warm} val={best:.5f} seconds={time.perf_counter() - t0:.2f}")


SEED_EDGES = np.geomspace(80.0, 16000.0, 25)


def transfer_db(x, y, quiet=0.3):
    """The setting's near-linear response from its own audio: |Syx|/Sxx over the quietest non-silent frames,
    averaged per log band, in dB [bands]."""
    win = torch.hann_window(4096)
    X, Y = (torch.stft(a, 4096, 1024, window=win, return_complex=True) for a in (x, y))
    e = X.abs().square().sum(0)
    keep = (e > e.max() * 1e-6) & (e <= torch.quantile(e[e > e.max() * 1e-6], quiet))
    sxy, sxx = (X.conj() * Y)[:, keep].sum(1), X.abs().square()[:, keep].sum(1)
    f = torch.fft.rfftfreq(4096, 1 / SAMPLE_RATE)
    h = sxy.abs() / sxx.clamp(min=1e-20)
    return torch.stack([10 * torch.log10(h[(f >= lo) & (f < hi)].square().mean()) for lo, hi in zip(SEED_EDGES[:-1], SEED_EDGES[1:])])


def response_db(model, positions):
    """The model's small-signal response [settings, bands] in dB: its biquads and levels at each setting's knobs,
    every clip layer taken as its input gain times output gain."""
    w = torch.tensor(np.sqrt(SEED_EDGES[:-1] * SEED_EDGES[1:]) * 2 * np.pi / SAMPLE_RATE, dtype=torch.float64)
    z1, z2 = torch.exp(-1j * w), torch.exp(-2j * w)
    k = model.knob_controls(positions)
    db = torch.zeros(len(positions), len(w), dtype=torch.float64)
    for layer in model.layers:
        gi, go = layer.gains()
        if layer.mode == "biquad":
            c, lv = group_coefficients(layer, k)  # [settings, sections, 5]
            num = c[..., 0:1] + c[..., 1:2] * z1 + c[..., 2:3] * z2
            den = 1 + c[..., 3:4] * z1 + c[..., 4:5] * z2
            db = db + 20 * torch.log10((num / den).abs()).sum(1) + 20 * torch.log10(lv.double()).unsqueeze(1)
        else:
            db = db + 20 * torch.log10(gi.double()) * (layer.mode == "clip")
        db = db + 20 * torch.log10(go.double())
    return db


def spectral_seed(model, settings, log, iters=200):
    """Filters, knob mappings and overall level fitted to each setting's measured near-linear response."""
    target = torch.stack([transfer_db(x, y) for x, y, _ in settings]).double()
    positions = torch.stack([k for _, _, k in settings])
    params = [p for n, p in model.named_parameters() if any(key in n for key in ("biquad_", "eq_mix", "level_mix", "knob_curve"))]
    params.append(model.layers[-1].output_gain_raw)
    def loss_and_grad(flat):
        vector_to_parameters(flat, params)
        with torch.enable_grad():
            for q in params:
                q.grad = None
            loss = (response_db(model, positions) - target).square().mean()
            loss.backward()
        return float(loss), torch.cat([torch.zeros(q.numel()) if q.grad is None else q.grad.reshape(-1) for q in params])
    with torch.no_grad():
        start = loss_and_grad(parameters_to_vector(params))[0]
        vector_to_parameters(lbfgs(loss_and_grad, parameters_to_vector(params), iters), params)
        log(f"[fastfit] spectral_seed dB^2 {start:.1f} -> {loss_and_grad(parameters_to_vector(params))[0]:.2f}")


def prune(model, eq_layer):
    """Fewer knob mappings: knobs move the filters of one layer only (the tone stack), and reach the clip layers
    only through their drive row. Pruned entries stay zero: their gradient is masked."""
    for i, layer in enumerate(model.layers):
        eq = torch.full_like(layer.eq_mix, float(i == eq_layer))
        mix = torch.zeros_like(layer.control_mix_raw)
        mix[:, :3] = 1.0
        mix[0, 3:] = 1.0
        for param, mask in ((layer.eq_mix, eq), (layer.control_mix_raw, mix)):
            with torch.no_grad():
                param.mul_(mask)
            param.register_hook(lambda g, m=mask: g * m)


@torch.no_grad()
def break_symmetry(model, scale):
    """No exact zeros at the start: a flat peak has no frequency or Q gradient, a zero mix gives its knob curve and
    envelope none, and identical layers learn alike. Small, deterministic, different per layer."""
    gen = torch.Generator().manual_seed(int(os.environ.get("SEED", "0")))
    biquads = [layer for layer in model.layers if layer.mode == "biquad"]
    for i, layer in enumerate(biquads):
        spread = (i + 0.5) / len(biquads) - 0.5  # -0.375 .. 0.375 of each section's raw frequency range
        layer.biquad_freq_raw[2:] += 4.0 * spread
        layer.biquad_gain_db_raw[1:] += scale * 0.3 * torch.randn(len(BIQUAD_SECTION_SPECS) - 1, generator=gen)
    for layer in model.layers:
        layer.control_mix_raw += scale * 0.01 * torch.randn(layer.control_mix_raw.shape, generator=gen)
        layer.eq_mix += scale * 0.01 * torch.randn(layer.eq_mix.shape, generator=gen)
        if layer.mode == "clip":
            layer.texture_amount_raw.fill_(raw_bounded(0.1, *BOUNDS["texture_amount"]))


@torch.no_grad()
def drive_start(pattern, knobs, data, log):
    """A start from the data alone: every clip layer's drive scaled alike over a grid, the output level matched,
    the best-scoring kept."""
    x, k, tgt = data
    best, model = float("inf"), None
    for drive in np.geomspace(*map(float, os.environ.get("DRIVE_GRID", "0.25,16").split(",")), 13):
        candidate = Model(pattern, knobs=knobs)
        for layer in candidate.layers:
            if layer.mode == "clip":
                layer.input_gain_raw += math.log(drive)
        candidate.layers[-1].output_gain_raw += math.log(optimal_gain(candidate(x, k), tgt["target"]))
        loss = objective(candidate(x, k), tgt, candidate).item()
        log(f"[fastfit] drive_start drive={drive:.2f} loss={loss:.5f}")
        if loss < best:
            best, model = loss, candidate
    return model


def stage_trains(model, name):
    """STAGE_TRAIN clip: clip layers, the shared control, the knob curves and the other layers' plain gains (level knob);
    filters: every non-clip layer (filters, knob FIR, gains, bypass mixes) and the skip, clips frozen. None: everything."""
    parts = name.split(".")
    clip = parts[0] in ("control", "knob_curve") or (parts[0] == "layers" and model.layers[int(parts[1])].mode == "clip")
    gain = parts[0] == "layers" and parts[2] in ("output_gain_raw", "level_mix") and not clip
    return STAGE_TRAIN is None or gain or clip == (STAGE_TRAIN == "clip")


def fit(settings, knobs, inits=(), stages=((4, 60), (12, 60)), spectral="mel", log=print, hot=(), pattern=LAYER_PATTERN, mb=None, start=None):
    """settings = [(input, target, knob offsets)]. Warm start from whichever init profile scores best on the first
    stage's chunks, then L-BFGS stages of (chunks per setting, iterations), each on a larger subset; or, with mb,
    minibatch Adam (minibatch_fit)."""
    if os.environ.get("ROTATE"):  # rounds:chunks:iters, each round on a fresh random set of chunks
        rounds, chunks, iters = (int(v) for v in os.environ["ROTATE"].split(":"))
        stages = tuple(stages) + ((chunks, iters),) * rounds
    pick = int(os.environ.get("POOL_PICK", "0"))  # with one short setting per piece: this many pieces per round

    def subset(i):
        return settings if not pick else [settings[j] for j in torch.randperm(len(settings), generator=torch.Generator().manual_seed(i + 1000 * int(os.environ.get("SEED", "0"))))[:pick].tolist()]
    batches = [batch(subset(i), chunks, spectral, hot, seed=None if i < len(stages) - int(os.environ.get("ROTATE", "0:0:0").split(":")[0]) else i)
               for i, (chunks, _) in enumerate(stages[:1 if mb else None])]
    model, best = Model(pattern, knobs=knobs), float("inf")
    raw_target = batches[0][2]["target"]
    for path in inits:
        for reverse in (False, True):  # profiles from before the tap-order fix hold their FIR newest-first
            candidate = Model(pattern, knobs=knobs)
            load_profile_json(candidate, path)
            if os.environ.get("ABLATE"):  # reset these parameter groups to their from-scratch values
                fresh = dict(Model(pattern, knobs=knobs).named_parameters())
                with torch.no_grad():
                    for name, param in candidate.named_parameters():
                        if any(key in name for key in os.environ["ABLATE"].split(",")):
                            param.copy_(fresh[name])
            with torch.no_grad():
                fir = next((layer for layer in candidate.layers if layer.mode == "fir"), None)
                if fir is None and reverse:
                    continue
                if reverse:
                    fir.fir_taps.copy_(fir.fir_taps.flip(-1))
                pred = candidate(batches[0][0], batches[0][1])
                if fir is not None and float((pred[:len(raw_target)] * raw_target).sum()) < 0:  # match the power section's polarity
                    fir.branch_gain.neg_()
                    pred = candidate(batches[0][0], batches[0][1])
                loss = objective(pred, batches[0][2], candidate).item()
            log(f"[fastfit] init {path} reverse={reverse} loss={loss:.5f}")
            if loss < best:
                model, best = candidate, loss
    default = torch.tensor([d for _, d in knobs])
    base = [st for st in settings if bool(((st[2] - default).abs() < 1e-6).all())]
    if start is not None:
        model = start
    elif not inits and os.environ.get("CURRICULUM") and 0 < len(base) < len(settings):
        # Default knobs first, then each knob's own settings (the others at default) added in turn, then all.
        log(f"[fastfit] curriculum on {len(base)} default-knob settings")
        model = fit(base, knobs, stages=((int(os.environ["CURRICULUM"]), int(os.environ.get("CURRICULUM_ITERS", "60"))),), spectral=spectral, log=log, pattern=pattern)
        seen = list(base)
        for i, (name, _) in enumerate(knobs if os.environ.get("CURRICULUM_KNOBS") else ()):
            mine = [st for st in settings if bool(((st[2] - default).abs() < 1e-6)[torch.arange(len(knobs)) != i].all())]
            seen += [st for st in mine if all(st is not b for b in seen)]
            log(f"[fastfit] curriculum + {name}: {len(seen)} settings")
            model = fit(seen, knobs, stages=((2, 40),), spectral=spectral, log=log, pattern=pattern, start=model)
    if not inits and start is None and os.environ.get("SYMBREAK"):
        break_symmetry(model, float(os.environ["SYMBREAK"]))
    if not inits and start is None and os.environ.get("SPECTRAL_SEED"):
        spectral_seed(model, settings, log)
    if not inits and start is None and os.environ.get("DRIVE_START"):
        model = drive_start(pattern, knobs, batches[0], log)
    if not inits and start is None and os.environ.get("CLIP1_INIT"):  # first clip started hot: input gain, bias
        g, b = map(float, os.environ["CLIP1_INIT"].split(","))
        with torch.no_grad():
            first = next(layer for layer in model.layers if layer.mode == "clip")
            first.input_gain_raw.fill_(math.log(g)); first.clip_bias_raw.fill_(math.atanh(b / BIAS_MAX))
            model.layers[-1].output_gain_raw += math.log(optimal_gain(model(batches[0][0], batches[0][1]), batches[0][2]["target"]))
    with torch.no_grad():
        # Polarity from the loudest quarter of the pieces at the lag where model and target line up best: near-silent
        # pieces and the section's own delay made the plain product a coin toss, and a fit cannot cross over later.
        pred = model(batches[0][0], batches[0][1])[:len(raw_target)]
        power = raw_target.square().mean(-1)
        loud = power >= power.quantile(0.75)
        lags = [float((pred[loud][:, 32 + lag:pred.shape[-1] - 32 + lag] * raw_target[loud][:, 32:-32]).sum()) for lag in range(-32, 33)]
        if max(lags, key=abs) < 0:
            model.polarity = -model.polarity
    if os.environ.get("PRUNE") and start is None:
        prune(model, int(os.environ.get("PRUNE_EQ_LAYER", "2")))
    if ON_START:
        ON_START(model)
    params = [p for name, p in model.named_parameters() if p.requires_grad and stage_trains(model, name)]
    if mb:
        minibatch_fit(model, params, settings, hot, spectral, mb, log)
        stages = ()
    for round_index, ((chunks, iters), (xb, kb, yb)) in enumerate(zip(stages, batches)):
        evals = [0]

        def loss_and_grad(flat):
            vector_to_parameters(flat, params)
            with torch.enable_grad():
                for param in params:
                    param.grad = None
                loss = objective(model(xb, kb), yb, model)
                loss.backward()
            evals[0] += 1
            return float(loss), torch.cat([torch.zeros(param.numel()) if param.grad is None else param.grad.reshape(-1) for param in params])

        t0 = time.perf_counter()
        every = int(os.environ.get("LOG_EVERY", "1"))
        with torch.no_grad():
            vector_to_parameters(lbfgs(loss_and_grad, parameters_to_vector(params), iters), params)
            if round_index % every == 0 or round_index == len(stages) - 1:
                log(f"[fastfit] round {round_index} evals={evals[0]} seconds={time.perf_counter() - t0:.2f} round loss "
                    f"{objective(model(xb, kb), yb, model).item():.5f} first-round pieces "
                    f"{objective(model(batches[0][0], batches[0][1]), batches[0][2], model).item():.5f}")
    return model


KEEP_MEMORY = bool(os.environ.get("LBFGS_KEEP"))
LBFGS_MEMORY = ([], [])


def lbfgs(loss_and_grad, x, iters, history=30, max_evals_ratio=1.25):
    """L-BFGS with strong-Wolfe line search, same steps as torch.optim.LBFGS but without torch.optim, whose
    Optimizer constructor imports torch._dynamo (seconds of startup)."""
    loss, g = loss_and_grad(x)
    steps, grads_diff = (list(LBFGS_MEMORY[0]), list(LBFGS_MEMORY[1])) if KEEP_MEMORY else ([], [])
    evals = 1
    for it in range(iters):
        q = -g
        alphas = []
        for s, y in zip(reversed(steps), reversed(grads_diff)):
            alpha = s.dot(q) / y.dot(s)
            q -= alpha * y
            alphas.append(alpha)
        if steps:
            q *= steps[-1].dot(grads_diff[-1]) / grads_diff[-1].dot(grads_diff[-1])
        for (s, y), alpha in zip(zip(steps, grads_diff), reversed(alphas)):
            q += (alpha - y.dot(q) / y.dot(s)) * s
        gtd = g.dot(q)
        if gtd > -1e-9:
            break
        t = 1.0 if it or steps else min(1.0, 1.0 / float(g.abs().sum()))
        loss_new, g_new, t, ls_evals = _strong_wolfe(lambda x0, t0, d0: loss_and_grad(x0 + t0 * d0), x, t, q, loss, g, gtd)
        step = t * q
        x = x + step
        diff = g_new - g
        if diff.dot(step) > 1e-10:
            steps, grads_diff = (steps + [step])[-history:], (grads_diff + [diff])[-history:]
        loss, g = loss_new, g_new
        evals += ls_evals
        if evals >= iters * max_evals_ratio or step.abs().max() <= 1e-12:
            break
    if KEEP_MEMORY:  # curvature pairs carry over to the next round's batch (stochastic L-BFGS)
        LBFGS_MEMORY[0][:], LBFGS_MEMORY[1][:] = steps, grads_diff
    return x


def parse_stages(raw):
    return tuple(tuple(int(v) for v in stage.split(":")) for stage in raw.split(","))


def load_sweep(directory):
    """[(name, manifest, input, target, knob offsets)] for every setting under <amp>/sweep, and [(knob, default)]."""
    controls = json.loads((Path(directory) / "controls.json").read_text())
    knobs = [(c["name"], c["default"]) for c in controls]
    out = []
    for manifest_path in sorted(Path(directory).glob("*/manifest.json")):
        manifest = json.loads(manifest_path.read_text())
        x, y = load_mono(manifest_path.parent / "train-input.wav"), load_mono(manifest_path.parent / "train-target.wav")
        offsets = torch.tensor([float(manifest["controls"][name]["position"]) for name, _ in knobs])
        hot = [(trim, load_mono(manifest_path.parent / f"{trim}-input.wav"), load_mono(manifest_path.parent / f"{trim}-target.wav"))
               for trim in HOT_SHARE if (manifest_path.parent / f"{trim}-input.wav").exists()]
        out.append((manifest_path.parent.name, manifest, x, y, offsets, hot))
    return out, knobs


def rms_db(a):
    return 10.0 * math.log10(float(a.square().mean()) + 1.0e-20)


def evaluate(model, sweep, spectral="mel", gain=None, seconds=0.0):
    """Per setting, one run over the whole take from the settled state, scored after the full circuit's warm-up: the
    fit objective on all its chunks, and the RMS level of profile minus full model in dB. Without a gain, the RMS
    level match over the train settings is the gain. With seconds, each take is scored on one seeded window that
    long after the warm-up instead of whole."""
    rows, power = [], [0.0, 0.0]
    with torch.no_grad():
        for name, manifest, x, y, k, _ in sweep:
            skip, n = skip_samples(x), int(seconds * SAMPLE_RATE) or x.numel()
            if n < x.numel() - skip:
                start = skip + int(torch.randint(x.numel() - skip - n, (1,), generator=torch.Generator().manual_seed(len(rows))))
                x, y, skip = x[start:start + n], y[start:start + n], 0
            pred, y = settled(model, x.view(1, -1), k.view(1, -1))[:, skip:], y[skip:]
            n = y.numel() // CHUNK * CHUNK
            loss = objective(pred[:, :n].reshape(-1, CHUNK), prepare_target(y[:n].reshape(-1, CHUNK), spectral), model).item()
            rows.append(dict(setting=name, role=manifest["role"], loss=loss, level_db=rms_db(pred) - rms_db(y)))
            if manifest["role"] == "train":
                power[0] += float(pred.double().square().sum()); power[1] += float(y.double().square().sum())
    if not gain and os.environ.get("LEVEL_GAIN"):  # the mean dB offset over the training settings, each setting alike
        offsets = [row["level_db"] for row in rows if row["role"] == "train"]
        gain = 10 ** (-sum(offsets) / len(offsets) / 20)
    gain = gain or math.sqrt(power[1] / max(power[0], 1.0e-20))
    for row in rows:
        row["level_db"] += 20.0 * math.log10(gain)
    return gain, rows


def print_rows(rows):
    for row in rows:
        print(json.dumps(row))
    print(f"[fastfit] full_loss={np.mean([r['loss'] for r in rows if r['role'] == 'train']):.6f}")


def main():
    global FEATURES, BALANCE, SKIP_SECONDS
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit")
    f.add_argument("--sweep", required=True, help="<amp>/sweep directory from render_sweeps.py")
    f.add_argument("--json-out", required=True)
    f.add_argument("--init", nargs="*", default=[], help="profile JSONs of the same shape; the best-scoring one is the warm start")
    f.add_argument("--stages", type=parse_stages, default=((4, 60), (12, 60)), help="chunks per setting:iterations[,...]")
    f.add_argument("--spectral", choices=["mel", "mrstft"], default="mel")
    f.add_argument("--balance", action="store_true", help="weigh every chunk by its own level")
    f.add_argument("--high-band", type=float, default=0.0, help="weight of the per-chunk dB error above 5 kHz")
    f.add_argument("--gap", type=float, default=LOSS["gap"], help="extra weight of the per-band dB error in gaps and decays")
    f.add_argument("--bands", type=float, default=LOSS["bands"], help="weight of the per-band dB error on every frame (full band)")
    f.add_argument("--features", default=",".join(FEATURES), help="clip features to fit, comma-separated: bias_env, sag, memory, edge, knob_pairs")
    f.add_argument("--pattern", choices=["power", "preamp"], default="power", help="layer shape: power amp, or preamp (biquad/clip x3 + biquad)")
    f.add_argument("--full-batch", action="store_true", help="L-BFGS on the --stages chunk sets instead of minibatch Adam")
    f.add_argument("--epochs", type=float, default=2.0, help="minibatch: passes over every setting's crops")
    f.add_argument("--chunks", type=int, default=1, help=f"minibatch: crop length in {CHUNK}-sample chunks")
    f.add_argument("--rows", type=int, default=16, help="minibatch: crops per step")
    f.add_argument("--lr", type=float, default=0.01, help="minibatch: peak Adam learning rate, cosine down to 5 %%")
    f.add_argument("--warmup", type=float, default=1.0, help="minibatch: longest warm-up lead per crop, seconds")
    f.add_argument("--every", type=int, default=1000, help="minibatch: steps between validation checks (and always at the end)")
    f.add_argument("--seed", type=int, default=0)
    f.add_argument("--eval-seconds", type=float, default=0.0, help="score and level-match each take on a window this long (0: whole)")
    f.add_argument("--skip", type=float, default=SKIP_SECONDS, help="seconds of every take the minibatch fit and the score leave out (circuit warm-up)")
    e = sub.add_parser("eval")
    e.add_argument("--sweep", required=True)
    e.add_argument("--json", required=True)
    e.add_argument("--balance", action="store_true")
    e.add_argument("--eval-seconds", type=float, default=0.0)
    r = sub.add_parser("render")
    r.add_argument("--json", required=True)
    r.add_argument("--input", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--knobs", type=float, nargs="*", default=[], help="knob positions in the profile's knob order")
    r.add_argument("--subtype", default="PCM_16")
    args = p.parse_args()
    torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", "10")))
    torch.set_flush_denormal(True)  # subnormal tails of quiet chunks slowed the mel matmul several times over
    if args.cmd == "fit":
        BALANCE, SKIP_SECONDS = args.balance, args.skip
        LOSS["high_band"] = args.high_band
        t0 = time.perf_counter()
        sweep, knobs = load_sweep(args.sweep)
        print(f"[fastfit] load_seconds={time.perf_counter() - t0:.2f}")
        train = [(x, y, k) for _, m, x, y, k, _ in sweep if m["role"] == "train"]
        hot = [(trim, hx, hy, k) for _, m, _, _, k, pairs in sweep if m["role"] == "train" for trim, hx, hy in pairs]
        t0 = time.perf_counter()
        LOSS["gap"], LOSS["bands"] = args.gap, args.bands
        FEATURES = tuple(f for f in args.features.split(",") if f)
        torch.manual_seed(args.seed)
        model = fit(train, knobs, args.init, args.stages, args.spectral, hot=hot,
                    pattern=os.environ["PATTERN"].split(",") if os.environ.get("PATTERN") else PREAMP_PATTERN if args.pattern == "preamp" else
                    json.loads(Path(args.init[0]).read_text()).get("layer_pattern", LAYER_PATTERN) if args.init else LAYER_PATTERN,
                    mb=None if args.full_batch else argparse.Namespace(**{k: getattr(args, k) for k in
                                                                           ("epochs", "chunks", "rows", "lr", "warmup", "every", "seed")}))
        print(f"[fastfit] fit_seconds={time.perf_counter() - t0:.2f}")
        gain, rows = evaluate(model, sweep, args.spectral, seconds=args.eval_seconds)
        torch.save((model, gain, model.knobs), args.json_out + ".pt")
        export_profile_json(model, gain, Path(args.json_out))
        print(f"[fastfit] total_seconds={time.perf_counter() - t0:.2f} gain_scale={gain:.4f} -> {args.json_out}")
        print_rows(rows)
    elif args.cmd == "eval":
        sweep, knobs = load_sweep(args.sweep)
        data = json.loads(Path(args.json).read_text())
        model = Model(data.get("layer_pattern", LAYER_PATTERN), knobs=knobs, features=data.get("features", ()))
        BALANCE = args.balance
        print_rows(evaluate(model, sweep, gain=load_profile_json(model, args.json), seconds=args.eval_seconds)[1])
    else:
        data = json.loads(Path(args.json).read_text())
        knobs = [(k["name"], k["default"]) for k in data.get("knobs", [])]
        model = Model(data.get("layer_pattern", LAYER_PATTERN), knobs=knobs, features=data.get("features", ()))
        gain = load_profile_json(model, args.json)
        offsets = torch.tensor([args.knobs[:len(knobs)]]) if knobs else None
        with torch.no_grad():
            out = settled(model, load_mono(args.input).view(1, -1), offsets)[0] * gain
        sf.write(args.out, out.numpy(), SAMPLE_RATE, subtype=args.subtype)


if __name__ == "__main__":
    main()
