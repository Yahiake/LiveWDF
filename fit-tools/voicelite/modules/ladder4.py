"""ladder4: a four-pole transistor ladder lowpass (Moog type) on ota4's TPT loop in its transistor form (Huovilainen 2004:
a tanh per node, the input pair tanh(x - k*y4)), in units of 2*Vt at QA's base: x = scale * gin * in, gin the input
divider over 2*Vt. The output is the differential across the last capacitor through U4 (gain 30, gout = 30*2*Vt), the
feedback is AC-coupled (C23, a one-pole highpass at fh in the loop), and one biquad outside the loop corrects the bilinear
stages' loss towards Nyquist (Full is the analog response sampled; the TPT four-pole is 24-36 dB low at 20 kHz from a 4 kHz
cutoff up, which a first-order section cannot follow): its coefficients are a table over log2 fc, unity at DC, fitted once to
the analog / TPT ratio of the four-pole at k = 0, 2, 3.5 (`nyquist_table`).
Maps: log fc = a + gamma*log(cut - cut0) + ln2*octaves_per_volt*cutoff_cv + ln2/1200*cents(res, cut); k(res, cut). Up to
the spec's top Resonance knot k is one row over Resonance, monotonic, 0..4.5 (onset at k = 4), fitted to Full's small-signal
transfers, and cents is 0; the rows above are calibrated on Full's free-running oscillation (level and frequency per Cutoff,
`fit_selfosc`), not through a spectral loss. `scale` is the one saturation scale (1 = the physical 2*Vt), fitted on the level
sweeps with the maps frozen (`fit_scale`); small-signal it cancels."""
import math

import numpy as np
import torch

from .base import Module, register
from .ota4 import tpt4

FS = 48000
VT2 = 2 * 0.025852


def tpt(fc, f):
    """TPT one-pole lowpass at fc (prewarped) evaluated at f (Hz)."""
    g = np.tan(np.pi * fc / FS)
    z1 = np.exp(-2j * np.pi * np.asarray(f) / FS)
    return g * (1 + z1) / ((1 + g) + (g - 1) * z1)


def nyquist_table():
    """Knots (log2 Hz) and biquad coefficients b1, b2, a1, a2 [knots, 4]: zero and pole pairs in polar form, each a quadratic
    in log2 fc (smooth across the cutoff), least squares on the log magnitude ratio within 60 dB of the passband."""
    from scipy.optimize import least_squares
    f = np.geomspace(20, 20000, 300)
    z1 = np.exp(-2j * np.pi * f / FS)
    sig = lambda v: 1 / (1 + np.exp(-v))

    def coef(v, fc):
        x = (np.log2(fc) - np.log2(3000)) / 3
        rz, tz, rp, tp = (w * sig(np.polyval(v[3 * i:3 * i + 3], x)) for i, w in enumerate((0.97, np.pi, 0.97, np.pi)))
        return np.array([-2 * rz * np.cos(tz), rz ** 2, -2 * rp * np.cos(tp), rp ** 2])

    def biquad(c, zz):
        return (1 + c[2] + c[3]) / (1 + c[0] + c[1]) * (1 + c[0] * zz + c[1] * zz ** 2) / (1 + c[2] * zz + c[3] * zz ** 2)

    targets = []
    for fc in np.geomspace(400, 0.45 * FS, 60):
        a, t = 1 / (1 + 1j * f / fc), tpt(fc, f)
        for k in (0., 2., 3.5):
            ha, ht = a ** 4 / (1 + k * a ** 4), t ** 4 / (1 + k * t ** 4)
            keep = np.abs(ha) > np.abs(ha).max() * 1e-3
            targets.append((fc, keep, np.log(np.abs(ha / ht))[keep]))
    v0 = [-0.78, 1.52, -0.75, 2.44, -0.19, -0.58, 54.5, -100.3, 46.5, -0.95, 0.92, 1.73]
    v = least_squares(lambda v: np.concatenate([(np.log(np.abs(biquad(coef(v, fc), z1[kp]))) - t) / np.sqrt(kp.sum())
                                                for fc, kp, t in targets]), v0, max_nfev=200).x
    knots = np.arange(np.log2(400.), np.log2(0.45 * FS) + 0.25, 0.25)
    return knots.tolist(), np.array([coef(v, 2 ** k) for k in knots]).tolist()


def osc_measure(u, settle=0.8):
    """Free-running level (peak V of the sine) and frequency (rising crossings) after `settle` of the run."""
    u = u[int(settle * len(u)):]
    u = u - u.mean()
    a = math.sqrt(2) * u.std()
    m = 0.5 * (u.min() + u.max())
    z = np.flatnonzero((u[:-1] < m) & (u[1:] >= m))
    if a < 1e-3 or len(z) < 3:
        return a, float('nan')
    e = z + (m - u[z]) / (u[z + 1] - u[z])
    return a, FS * (len(e) - 1) / (e[-1] - e[0])


def bilinear(rk, ck, table, r, c):
    """table [len(rk), len(ck)] at (r, c), clamped at the edges (VoiceLite.h table() along each axis)."""
    r, c = np.broadcast_arrays(np.asarray(r, float), np.asarray(c, float))
    T = np.asarray(table, float)
    def at(knots, x):
        x = np.clip(x, knots[0], knots[-1])
        i = np.clip(np.searchsorted(knots, x, side='right'), 1, len(knots) - 1)
        return i, (x - np.take(knots, i - 1)) / (np.take(knots, i) - np.take(knots, i - 1))
    i, w = at(np.asarray(rk, float), r)
    j, v = at(np.asarray(ck, float), c)
    row = lambda ii: T[ii, j - 1] * (1 - v) + T[ii, j] * v
    return row(i - 1) * (1 - w) + row(i) * w


@register
class Ladder4(Module):
    type = 'ladder4'
    inputs = ('in', 'cutoff_cv')
    knobs = ('cutoff', 'resonance')
    outputs = ('out',)
    CUT0 = 0.65 / 15  # the cutoff pot's wiper voltage where the tail current starts

    def __init__(self, spec=None):
        super().__init__(spec)
        self.RES = list(self.spec.get('res_knots', [0., 0.25, 0.5, 0.7, 0.85]))
        self.p = {'a': math.log(13000.), 'gamma': 1.0, 'c': 1.0, 'scale': 1.0, 'gin': 1e3 / 101e3 / VT2, 'gout': 30 * VT2,
                  'fh': 1 / (2 * math.pi * 10e-6 * 6.4e3), 'in_tau_s': 1e-6 * 101e3, 'octaves_per_volt': 1.0, 'passes': 2}
        self.rows([4.4 * r for r in self.RES])

    OSC_RES = [0.875, 0.9, 0.925, 0.95, 1.0]
    CUTS = [0.1, 0.3, 0.5, 0.7, 0.9]

    def rows(self, kr, p=None):
        """The k and cents tables from the small-signal row kr, the rows above the spec's knots copying its top."""
        p = self.p if p is None else p
        p.update(res_knots=self.RES + self.OSC_RES, cut_knots=self.CUTS, k=[[v] * len(self.CUTS) for v in list(kr) + [kr[-1]] * len(self.OSC_RES)],
                 cents=[[0.] * len(self.CUTS) for _ in self.RES + self.OSC_RES])
        return p

    def maps(self, cut, res, cv=0.0, p=None):
        """Per sample (numpy): fc (Hz), k."""
        p = p or self.p
        cut = np.asarray(cut, float)
        lc = np.log(np.maximum(cut - self.CUT0, 1e-3))
        fc = np.exp(p['a'] + p['gamma'] * lc + math.log(2) * (p['octaves_per_volt'] * np.asarray(cv, float) +
                                                               bilinear(p['res_knots'], p['cut_knots'], p['cents'], res, cut) / 1200))
        return np.minimum(fc, 0.45 * FS), bilinear(p['res_knots'], p['cut_knots'], p['k'], res, cut)

    def section(self, fc, p=None):
        """The Nyquist biquad's b1, b2, a1, a2 at cutoff fc (Hz), per sample [..., 4]."""
        p = p or self.p
        c = np.asarray(p['corr'])
        return np.stack([np.interp(np.log2(fc), p['corr_knots'], c[:, i]) for i in range(4)], -1)

    def response(self, cut, res, f, p=None):
        """Small-signal transfer in -> out at frequencies f (Hz), input coupling left out."""
        p = p or self.p
        fc, k = self.maps(cut, res, p=p)
        z1 = np.exp(-2j * np.pi * np.asarray(f) / FS)
        gh = math.tan(math.pi * p['fh'] / FS)
        hp = (1 - z1) / ((1 + gh) + (gh - 1) * z1)
        l4 = tpt(float(fc), f) ** 4
        b1, b2, a1, a2 = self.section(fc, p)
        nyq = (1 + a1 + a2) / (1 + b1 + b2) * (1 + b1 * z1 + b2 * z1 ** 2) / (1 + a1 * z1 + a2 * z1 ** 2)
        return p['c'] * p['gin'] * p['gout'] * nyq * l4 / (1 + k * hp * l4)

    def fit_linear(self, transfers):
        """transfers: list of {cut, res, f (Hz), H (complex)}; least squares on log |H| of every point within 60 dB of its
        peak. k is bounded 0..4.5 and monotonic (non-negative steps). Returns per-point scores."""
        from scipy.optimize import least_squares
        n = len(self.RES)
        self.p['corr_knots'], self.p['corr'] = nyquist_table()

        def unpack(v):
            return self.rows(np.minimum(np.cumsum(v[3:]), 4.5).tolist(), dict(self.p, a=v[0], gamma=v[1], c=v[2]))

        def resid(v):
            p = unpack(v)
            out = []
            for t in transfers:
                m = np.abs(t['H'])
                keep = m > m.max() * 1e-3
                out.append(np.log(np.abs(self.response(t['cut'], t['res'], t['f'][keep], p)) / m[keep]) / np.sqrt(keep.sum()))
            return np.concatenate(out)

        v0 = np.concatenate([[self.p['a'], self.p['gamma'], self.p['c']], np.diff([r[0] for r in self.p['k'][:n]], prepend=0.)])
        lo = [-np.inf, 0.2, 0.1] + [0.] * n
        hi = [np.inf, 3., 10.] + [4.5] * n
        r = least_squares(resid, np.clip(v0, lo, hi), bounds=(lo, hi), x_scale='jac', max_nfev=400)
        self.p = unpack(r.x)
        return self.score_linear(transfers)

    def score_linear(self, transfers):
        rows = []
        for t in transfers:
            m = np.abs(t['H'])
            keep = m > m.max() * 1e-3
            h = self.response(t['cut'], t['res'], t['f'])
            e = 20 * np.log10(np.abs(h) / m)[keep]
            peak_full = 20 * np.log10(m.max() / m[0])
            peak_lite = 20 * np.log10(np.abs(h).max() / np.abs(h[0]))
            rows.append({'cut': t['cut'], 'res': t['res'], 'med': float(np.median(np.abs(e))), 'max': float(np.abs(e).max()),
                         'peak_err_db': float(peak_lite - peak_full),
                         'fc_cents': float(1200 * np.log2(t['f'][np.argmax(np.abs(h))] / t['f'][np.argmax(m)])) if peak_full > 0.5 else 0.})
        return rows

    def run(self, x, cut, res, cv=0.0, scale=None, kick=0.0):
        """The loop and the output section on input volts x [B, N] (numpy, after the input coupling); knobs and cv are
        scalars, [N] or [B, N] (or [B, 1] per case). `kick` starts the last stage off zero (a free-running case)."""
        x = np.atleast_2d(x)
        b, n = x.shape
        fc, k = self.maps(np.broadcast_to(cut, (b, n)), np.broadcast_to(res, (b, n)), np.broadcast_to(cv, (b, n)))
        return self.loop(x, fc, k, scale, kick)

    def loop(self, x, fc, k, scale=None, kick=0.0):
        """run() with fc (Hz) and k given per sample [B, N] or [B, 1]."""
        p = self.p
        scale = p['scale'] if scale is None else np.asarray(scale, float).reshape(-1, 1)
        b, n = x.shape
        fc, k = np.broadcast_to(fc, (b, n)), np.broadcast_to(k, (b, n))
        t = lambda a: torch.from_numpy(np.array(a, float))
        s = torch.zeros(b, 4, dtype=torch.float64)
        s[:, 3] = kick
        with torch.no_grad():
            y4, *_ = tpt4(t(scale * p['gin'] * x), t(np.tan(np.pi * fc / FS)), t(k), torch.tensor(1.), torch.tensor(1.),
                          math.tan(math.pi * p['fh'] / FS), True, int(p['passes']), s, torch.zeros(b, 5, dtype=torch.float64), torch.zeros(b, dtype=torch.float64))
        return self.nyquist(p['c'] * p['gout'] / scale * y4.numpy(), fc)

    def nyquist(self, y, fc):
        """The Nyquist section per sample (direct form II transposed, the player's order), y and fc [B, N]."""
        c = self.section(fc)
        out, z1, z2 = np.empty_like(y), np.zeros(len(y)), np.zeros(len(y))
        for n in range(y.shape[1]):
            b1, b2, a1, a2 = (c[:, n, i] for i in range(4))
            g = (1 + a1 + a2) / (1 + b1 + b2)
            out[:, n] = g * y[:, n] + z1
            z1 = g * b1 * y[:, n] - a1 * out[:, n] + z2
            z2 = g * b2 * y[:, n] - a2 * out[:, n]
        return out

    def run_np(self, x, cut, res, cv=0.0):
        """One case, input already through the coupling highpass (the caller's); returns output volts."""
        return self.run(x, cut, res, cv)[0]

    def fit_scale(self, sines, grid=(0.5, 0.7, 0.85, 1.0, 1.2, 1.4, 1.7, 2.0)):
        """The saturation scale from stepped-sine level sweeps {x (input volts), cut, res, level (dB), f (tones), seg, y (Full
        out)} at -20 / 0 / +6 dB, maps frozen: the resonance peak's height over the lowest tone at every level and each tone's
        gain up to 2.5 fc below +6 dB (above fc at +6 dB Full loses up to 20 dB at low distortion, which no tanh in the loop
        follows), dB error; all scales of a grid in one batched run, then a finer grid around the best (no finite-difference
        step: the scale only acts at large signal)."""
        def proj(x, f):
            t = np.arange(x.shape[-1]); w = np.hanning(x.shape[-1])
            return (w * (x - x.mean(-1, keepdims=True)) * np.exp(-2j * np.pi * f * t / FS)).sum(-1)

        def gains(x, y, c):
            fc, _ = self.maps(c['cut'], c['res'])
            return np.array([20 * np.log10(np.abs(proj(y[..., i * c['seg'] + c['seg'] // 2:(i + 1) * c['seg']], f) /
                                                  proj(x[i * c['seg'] + c['seg'] // 2:(i + 1) * c['seg']], f)))
                             for i, f in enumerate(c['f']) if f <= 2.5 * fc])

        def cost(scales):
            xs = np.concatenate([np.array([c['x'] for c in sines])] * len(scales))
            sc = np.repeat(scales, len(sines))
            ys = self.loop(xs, np.concatenate([[[float(self.maps(c['cut'], c['res'])[0])] for c in sines]] * len(scales)),
                           np.concatenate([[[float(self.maps(c['cut'], c['res'])[1])] for c in sines]] * len(scales)), scale=sc)
            def err(y, c):
                gl, gf = gains(c['x'], y, c), gains(c['x'], c['y'], c)
                peak = (gl.max() - gl[0]) - (gf.max() - gf[0])
                return np.r_[peak] if c['level'] > 0 else np.r_[peak, gl - gf]
            return np.array([np.sqrt(np.mean(np.concatenate([err(ys[j * len(sines) + i], c) for i, c in enumerate(sines)]) ** 2))
                             for j in range(len(scales))])

        grid = np.asarray(grid)
        e = cost(grid)
        best = grid[np.argmin(e)]
        fine = best * np.array([0.84, 0.88, 0.92, 0.96, 1.04, 1.08, 1.12, 1.16])
        e2 = cost(fine)
        self.p['scale'] = float(min(zip(np.r_[e.min(), e2], np.r_[best, fine]))[1])
        return dict(zip(np.r_[grid, fine].round(3).tolist(), np.r_[e, e2].round(3).tolist()))

    def fit_selfosc(self, free, ks=(3.95, 4.05, 4.15, 4.3, 4.5, 4.75, 5.0, 5.5, 6.0), seconds=1.0):
        """The rows above the spec's Resonance knots from Full's free-running oscillation, free {(cut, res): (amplitude V,
        Hz)} at every Cutoff knot x OSC_RES: k where the Lite's free-running level equals Full's (k <= 3.98 where Full does
        not oscillate, k <= 4.5 everywhere: above Resonance ~0.9 the Lite under-oscillates, never louder than Full) and the
        cutoff shift in cents that puts the Lite on Full's frequency; two passes (the shift moves the level). Monotonic."""
        nr = len(self.RES)
        k = np.array(self.p['k'], float)
        cents = np.array(self.p['cents'], float)
        top = np.diff([r[0] for r in self.p['k'][:nr]])[-1] / (self.RES[-1] - self.RES[-2])
        n = int(seconds * FS)
        for _ in range(2):
            cells = [(i, j) for i in range(len(self.OSC_RES)) for j in range(len(self.CUTS))]
            fc = np.array([float(self.maps(self.CUTS[j], 0.)[0] * 2 ** (cents[nr + i, j] / 1200)) for i, j in cells])
            y = self.loop(np.zeros((len(cells) * len(ks), n)), np.repeat(fc, len(ks))[:, None], np.tile(ks, len(cells))[:, None], kick=1e-3)
            for c, (i, j) in enumerate(cells):
                amp, hz = free[(self.CUTS[j], self.OSC_RES[i])]
                lv = [osc_measure(v) for v in y[c * len(ks):(c + 1) * len(ks)]]
                a = np.maximum.accumulate([v[0] for v in lv])
                if amp < 5e-3:
                    k[nr + i, j] = min(k[nr - 1, j] + top * (self.OSC_RES[i] - self.RES[-1]), 3.98)
                    continue
                k[nr + i, j] = min(np.interp(amp, a, ks), 4.5)
                f = np.array([v[1] for v in lv])
                ok = np.isfinite(f)
                cents[nr + i, j] += 1200 * np.log2(hz / np.interp(k[nr + i, j], np.asarray(ks)[ok], f[ok]))
        self.p['k'] = np.maximum.accumulate(k, 0).tolist()
        self.p['cents'] = cents.tolist()

    def export(self):
        p = {k: (np.asarray(v).tolist() if isinstance(v, (list, np.ndarray)) else float(v)) for k, v in self.p.items()}
        p.update(cut0=self.CUT0)
        return {'type': self.type, 'params': p, 'knobs': {'cutoff': 'Cutoff', 'resonance': 'Resonance'}}

    def load(self, block):
        self.p = {k: v for k, v in block['params'].items() if k != 'cut0'}
        self.RES = list(self.p['res_knots'][:len(self.p['res_knots']) - len(self.OSC_RES)])
