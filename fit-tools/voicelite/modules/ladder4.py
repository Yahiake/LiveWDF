"""ladder4: a four-pole transistor ladder lowpass with resonance feedback, as a per-stage-linearised one-step ZDF ladder
(Zavalishin, VA Filter Design 2.1.0 sec. 6.6/6.10, and the mystran cheap method): stages y_n = G*tanh(y_{n-1} - y_n) + s_n
with y_0 = u = x - k*y_4. Each sample: t_n = T(d_n) = tanh(sat_n*d_n)/(sat_n*d_n) at the previous drops d_n; the loop is
solved linearly for y4 = (A*x + B)/(1 + k*A); then the true tanh updates the stages (one fixed-point step).
Full's filter is an analog response sampled without frequency warping, so each stage's linear part is an analog-matched
one-pole (Massberg 2011 / Vicanek: pole matched, DC and Nyquist magnitude matched) instead of a bilinear integrator: as an
open-loop section y = G*w + s, s' = y + C1*w (TPT is G = C1 = g). After the loop a first-order lead-lag (pole fp, zero fz,
both a fixed ratio of the cutoff) shapes the output; out = gain*leadlag(y4) + offset(cutoff, resonance).
Maps (one shared parameter set, fitted to Full's small-signal transfers), each linear in L = log(cut - cut0) with a
slope and intercept that are tables over log(res + res_shift) (the feedback divider's 1/(R + R0) law):
log fc = a(res) + gamma(res)*L, log k = kr(res) + delta(res)*L, log(drive*gain) = c(res) + eps(res)*L. The `cutoff_cv` input adds octaves_per_volt octaves per volt
(keyboard tracking, envelope, velocity). The output offset is a table of Full's DC levels, not fed back: the feedback's DC
shift is already inside the small-signal maps, feeding it back again would count it twice."""
import math

import numpy as np
import torch

from .base import Module, register, table

FS = 48000


def matched(fc):
    """Analog-matched one-pole lowpass K(1 + b z^-1)/(1 - p z^-1) at cutoff fc (array or tensor) -> (K, b, p)."""
    lib = torch if isinstance(fc, torch.Tensor) else np
    wc = 2 * math.pi * fc
    p = lib.exp(-wc / FS)
    an = 1 / lib.sqrt(1 + (math.pi * FS / wc) ** 2)
    k = ((1 - p) + an * (1 + p)) / 2
    return k, ((1 - p) - an * (1 + p)) / (2 * k), p


def stage(fc):
    """The open-loop section of a matched stage: G (instantaneous gain) and C1 (state input gain)."""
    k, b, _ = matched(fc)
    g = k / (1 - k)
    return g, g * b


def response(fc, k, c, f, fp_ratio, fz_ratio):
    """Small-signal transfer of the ladder at frequencies f (Hz): c * leadlag * L^4 / (1 + k L^4)."""
    z1 = np.exp(-2j * np.pi * np.asarray(f) / FS)

    def one(fx):
        kk, b, p = matched(fx)
        return kk * (1 + b * z1) / (1 - p * z1)

    l4 = one(fc) ** 4
    return c * one(fc * fp_ratio) / one(fc * fz_ratio) * l4 / (1 + k * l4)


@torch.jit.script
def run_ladder(x: torch.Tensor, g: torch.Tensor, c1: torch.Tensor, k: torch.Tensor, sat: torch.Tensor, s0: torch.Tensor,
               d0: torch.Tensor):
    """x, g, c1, k: [B, N]; sat: [4]; s0, d0: [B, 4]. Returns y4 [B, N] (same arithmetic as kern.c ladder)."""
    n = x.shape[1]
    s = [s0[:, i] for i in range(4)]
    d = [d0[:, i] for i in range(4)]
    outs = []
    for t in range(n):
        gt, ct, kt, xt = g[:, t], c1[:, t], k[:, t], x[:, t]
        a = []
        b = []
        for i in range(4):
            z = sat[i] * d[i]
            small = z.abs() < 1e-4
            zs = torch.where(small, torch.ones_like(z), z)
            tn = torch.where(small, 1 - z * z / 3, torch.tanh(zs) / zs)
            den = 1 + gt * tn
            a.append(gt * tn / den)
            b.append(s[i] / den)
        A = a[0] * a[1] * a[2] * a[3]
        B = a[3] * a[2] * a[1] * b[0] + a[3] * a[2] * b[1] + a[3] * b[2] + b[3]
        y4lin = (A * xt + B) / (1 + kt * A)
        prev = xt - kt * y4lin
        p = prev
        for i in range(4):
            p = a[i] * p + b[i]
            v = torch.tanh(sat[i] * (prev - p)) / sat[i]
            y = gt * v + s[i]
            s[i] = y + ct * v
            d[i] = prev - y
            prev = y
        outs.append(prev)
    return torch.stack(outs, 1)


@register
class Ladder4(Module):
    type = 'ladder4'
    inputs = ('in', 'cutoff_cv')
    knobs = ('cutoff', 'resonance')
    outputs = ('out',)
    RES = [0.02, 0.05, 0.15, 0.4, 0.9]
    RES_SHIFT = 0.057
    CUT0 = 0.65 / 15  # the cutoff pot's wiper voltage where the tail current starts

    def __init__(self, spec=None):
        super().__init__(spec)
        n = len(self.RES)
        self.p = {'a': [math.log(13000.)] * n, 'gamma': [1.0] * n, 'kr': [math.log(0.5)] * n, 'delta': [1.0] * n,
                  'c': [math.log(0.03)] * n, 'eps': [1.0] * n, 'fp_ratio': 6.1, 'fz_ratio': 1.35, 'drive': 0.19, 'sat': [1.] * 4,
                  'in_tau_s': 1e-6 * 101e3, 'octaves_per_volt': 1.0, 'offset_cut': [0.1, 0.9], 'offset_res': [0.02, 0.9],
                  'offset': [[0.5, 0.5], [0.5, 0.5]]}

    def rk(self):
        return [math.log(r + self.RES_SHIFT) for r in self.RES]

    def maps(self, cut, res, cv=0.0, p=None):
        """Per sample (numpy): fc, k, drive*gain."""
        p = p or self.p
        cut, res = np.asarray(cut, float), np.asarray(res, float)
        lc = np.log(np.maximum(cut - self.CUT0, 1e-3))
        r = np.log(res + self.RES_SHIFT)
        tab = lambda v: np.interp(r, self.rk(), v)
        fc = np.exp(tab(p['a']) + tab(p['gamma']) * lc + math.log(2) * p['octaves_per_volt'] * np.asarray(cv, float))
        k = np.exp(tab(p['kr']) + tab(p['delta']) * lc)
        c = np.exp(tab(p['c']) + tab(p['eps']) * lc)
        return np.minimum(fc, 4 * FS), k, c

    def offset(self, cut, res):
        from scipy.interpolate import RegularGridInterpolator
        f = RegularGridInterpolator((self.p['offset_cut'], self.p['offset_res']), np.asarray(self.p['offset']))
        cut = np.clip(cut, self.p['offset_cut'][0], self.p['offset_cut'][-1])
        res = np.clip(res, self.p['offset_res'][0], self.p['offset_res'][-1])
        return f(np.stack(np.broadcast_arrays(cut, res), -1))

    def fit_linear(self, transfers):
        """transfers: list of {cut, res, f (Hz), H (complex)}; one shared parameter set by least squares on log |H| of every
        point within 60 dB of its peak; the lead-lag ratios stay at their values. Returns per-point (median, max) dB."""
        from scipy.optimize import least_squares
        names = ['a', 'gamma', 'kr', 'delta', 'c', 'eps']
        n = len(self.RES)

        def unpack(v):
            p = dict(self.p)
            p.update({name: list(v[i * n:(i + 1) * n]) for i, name in enumerate(names)})
            return p

        def resid(v):
            p = unpack(v)
            out = []
            for t in transfers:
                fc, k, c = self.maps(t['cut'], t['res'], p=p)
                m = np.abs(t['H'])
                keep = m > m.max() * 1e-3
                h = response(float(fc), float(k), float(c), t['f'][keep], p['fp_ratio'], p['fz_ratio'])
                out.append(np.log(np.abs(h) / m[keep]) / np.sqrt(keep.sum()))
            return np.concatenate(out)

        v0 = np.concatenate([self.p[name] for name in names])
        r = least_squares(resid, v0, x_scale='jac', max_nfev=400)
        self.p = unpack(r.x)
        return self.score_linear(transfers)

    def score_linear(self, transfers):
        rows = []
        for t in transfers:
            fc, k, c = self.maps(t['cut'], t['res'])
            m = np.abs(t['H'])
            keep = m > m.max() * 1e-3
            e = 20 * np.log10(np.abs(response(float(fc), float(k), float(c), t['f'], self.p['fp_ratio'], self.p['fz_ratio'])) / m)[keep]
            h = response(float(fc), float(k), float(c), t['f'], self.p['fp_ratio'], self.p['fz_ratio'])
            peak_full = 20 * np.log10(m.max() / m[0])
            peak_lite = 20 * np.log10(np.abs(h).max() / np.abs(h[0]))
            rows.append({'cut': t['cut'], 'res': t['res'], 'med': float(np.median(np.abs(e))), 'max': float(np.abs(e).max()),
                         'peak_err_db': float(peak_lite - peak_full),
                         'fc_cents': float(1200 * np.log2(t['f'][np.argmax(np.abs(h))] / t['f'][np.argmax(m)])) if peak_full > 0.5 else 0.})
        return rows

    def run_np(self, x, cut, res, lib, cv=0.0, sat=None, drive=None):
        """The whole module through kern.c with per-sample knobs: input highpass is the caller's; returns output volts."""
        n = len(x)
        cut, res, cv = (np.broadcast_to(np.asarray(v, float), (n,)) for v in (cut, res, cv))
        fc, k, c = self.maps(cut, res, cv)
        drive = self.p['drive'] if drive is None else drive
        g, c1 = stage(fc)
        sat = np.ascontiguousarray(self.p['sat'] if sat is None else sat, float)
        s, d, y4 = np.zeros(4), np.zeros(4), np.empty(n)
        lib.ladder(n, np.ascontiguousarray(x * drive), np.ascontiguousarray(g), np.ascontiguousarray(c1), np.ascontiguousarray(k),
                   sat, s, d, y4)
        kp, bp, pp = matched(fc * self.p['fp_ratio'])
        kz, bz, pz = matched(fc * self.p['fz_ratio'])
        ll, st = np.empty(n), np.zeros(4)
        lib.leadlag(n, y4, *(np.ascontiguousarray(v) for v in (kp, bp, pp, kz, bz, pz)), st, ll)
        return c / drive * ll + self.offset(cut, res)

    def fit_large(self, cases, lib, warm=4800, window=4096):
        """Drive and per-stage saturation on large-signal cases {x, cut, res, y, f0} with the maps frozen: dB of every
        harmonic lobe, floored at the case's peak - 60 dB, soft-L1."""
        from scipy.optimize import least_squares
        from scipy.signal.windows import blackmanharris
        bh = blackmanharris(window)
        fr = np.fft.rfftfreq(window, 1 / FS)

        def levels(y, lobes):
            pw = np.abs(np.fft.rfft((y - y.mean()) * bh)) ** 2
            return 10 * np.log10(np.array([pw[i].sum() for i in lobes]) + 1e-30)

        for c in cases:
            c['lobes'] = [np.flatnonzero(np.abs(fr - h * c['f0']) <= 4.5 * FS / window) for h in range(1, int(20000 / c['f0']) + 1)]
            c['ldb'] = levels(c['y'][warm:warm + window], c['lobes'])

        def resid(v):
            out = []
            for c in cases:
                y = self.run_np(c['x'], c['cut'], c['res'], lib, sat=np.exp(v[1:]), drive=math.exp(v[0]))[warm:warm + window]
                floor = c['ldb'].max() - 60
                out.append((np.maximum(levels(y, c['lobes']), floor) - np.maximum(c['ldb'], floor)) / 10 / np.sqrt(len(c['ldb'])))
            return np.concatenate(out)

        r = least_squares(resid, [math.log(self.p['drive'])] + [0.] * 4, loss='soft_l1', f_scale=0.05, x_scale='jac', max_nfev=60,
                          bounds=([-10] + [math.log(1e-2)] * 4, [3] + [math.log(20.)] * 4))
        self.p['drive'], self.p['sat'] = math.exp(r.x[0]), np.exp(r.x[1:]).tolist()
        return r

    def export(self):
        p = {k: (np.asarray(v).tolist() if isinstance(v, (list, np.ndarray)) else float(v)) for k, v in self.p.items()}
        p.update(res_knots_log=self.rk(), cut0=self.CUT0, res_shift=self.RES_SHIFT)
        return {'type': self.type, 'params': p, 'knobs': {'cutoff': 'Cutoff', 'resonance': 'Resonance'}}

    def load(self, block):
        self.p = {k: v for k, v in block['params'].items() if k not in ('res_knots_log', 'cut0', 'res_shift')}
