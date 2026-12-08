"""`wave-shapers`: a multi-waveform VCO (the Minimoog oscillator board, Fig 9-3) as a phase core with the board's measured
pitch law and, per output, the measured one-period shape split into the jump J and slope change K at the reset (Bernoulli
terms J*(1/2 - p) - K/2*(p^2 - p + 1/6), corrected by minBLEP / minBLAMP at the fractional reset time) and a smooth
periodic table U(p) (the ramp's bow, the triangle's rounded point), all tabled against the pitch CV. The pulse is two
steps, the second at a phase linear in the width voltage. Drift is left out.
Inputs: pitch (volts, 1 V/oct, 0 V = note 36 at 8'), width (volts at the board's width input 22B).
Knobs: range (0..1 over LO, 32', 16', 8', 4', 2'). Outputs: saw, tri, pulse, shark (the saw-tri lug, unloaded),
board node volts with the board's own loads; the panel volume pot and mixer load them (mixer module)."""
import numpy as np
import torch
from .base import Module, register, table
from . import blep

BINS = 512


def _res(tab, v, phase, grid):
    """Residual tables [G, BINS] interpolated over the pitch grid, then periodic-linear over phase."""
    x = table(grid, torch.arange(len(grid), dtype=v.dtype), v)
    gi = x.floor().long().clamp(0, max(len(grid) - 2, 0))
    gw = (x - gi).clamp(0, 1)
    p = phase * BINS - 0.5
    pi = torch.floor(p).long()
    pw = p - pi
    i0, i1 = pi % BINS, (pi + 1) % BINS
    g1 = (gi + 1).clamp(max=len(grid) - 1)
    a = tab[gi, i0] * (1 - pw) + tab[gi, i1] * pw
    b = tab[g1, i0] * (1 - pw) + tab[g1, i1] * pw
    return a * (1 - gw) + b * gw


@register
class WaveShapers(Module):
    type = 'wave-shapers'
    inputs = ('pitch', 'width')
    knobs = ('range',)
    outputs = ('saw', 'tri', 'pulse', 'shark')
    RANGES = (-6.3, -2.0, -1.0, 0.0, 1.0, 2.0)

    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}
        self.fs = 48000.0

    def load(self, block):
        self.p = {k: (np.asarray(v, dtype=float) if isinstance(v, list) else v) for k, v in block['params'].items()}
        return self

    def export(self):
        p = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in self.p.items()}
        p.update(blep_taps=blep.TAPS, blep_over=blep.OVER, blep_delay=blep.DELAY, blep_step=blep.S_TAB.tolist(), blep_ramp=blep.A_TAB.tolist())
        return {'type': self.type, 'params': p, 'lag': int(round(blep.DELAY)),
                'knobs': {'range': 'steps ' + ' '.join(str(r) for r in self.RANGES)}}

    def _t(self, k, x):
        return table(self.p['grid'], torch.as_tensor(self.p[k], dtype=x.dtype), x)

    def reset(self, inputs, knobs):
        B = inputs['pitch'].shape[0]
        return {'phase': torch.zeros(B, dtype=torch.float64)}

    def forward(self, inputs, knobs, state=None):
        v = inputs['pitch'].double()
        B, N = v.shape
        state = state or self.reset(inputs, knobs)
        rng = torch.as_tensor(self.RANGES, dtype=v.dtype)[(knobs['range'].double() * 5).round().long().clamp(0, 5)]
        vt = v + rng
        inc = torch.pow(2.0, table(self.p['law_v'], torch.as_tensor(self.p['law_l2f'], dtype=v.dtype), vt)) / self.fs
        cum = state['phase'][:, None] + inc.cumsum(1)
        cd = cum - blep.DELAY * inc
        ph = cd - torch.floor(cd)
        vs = vt.clamp(self.p['grid'][0], self.p['grid'][-1])
        out = {}
        rb, rn, rd, _ = blep.crossings(cum, 0.0)
        incr = inc[rb, rn]
        for name in ('saw', 'tri'):
            J, K = self._t(f'{name}_j', vs), self._t(f'{name}_k', vs)
            y = J * (0.5 - ph) - K / 2 * (ph * ph - ph + 1 / 6) + _res(torch.as_tensor(self.p[f'{name}_u']), vs, ph, self.p['grid'])
            out[name] = blep.scatter(y, rb, rn, rd, J[rb, rn], (K * inc)[rb, rn])
        # pulse: high from the reset to the width edge, whose phase is linear in the width voltage
        hi, lo = self._t('pul_hi', vs), self._t('pul_lo', vs)
        w = (self._t('pw0', vs) + self._t('pw1', vs) * inputs['width'].double()).clamp(0.02, 0.98)
        y = torch.where(ph < w, hi, lo)
        y = blep.scatter(y, rb, rn, rd, (hi - lo)[rb, rn], torch.zeros_like(rd))
        wb, wn, wd, _ = blep.crossings(cum, w)
        out['pulse'] = blep.scatter(y, wb, wn, wd, (lo - hi)[wb, wn], torch.zeros_like(wd))
        out['shark'] = self.p['shark_tri'] * out['tri'] + self.p['shark_saw'] * out['saw']
        events = {'b': rb, 'n': rn, 'd': rd, 'inc': incr}
        return out, {'phase': cum[:, -1] - torch.floor(cum[:, -1]), 'events': events}

    # ---- measurement from teacher runs (ngspice at 384 kHz: t, saw, tri, rect, ramp) ----
    @staticmethod
    def periods(t, saw):
        mid = 0.5 * (saw.max() + saw.min())
        j = np.where((saw[:-1] < mid) & (saw[1:] >= mid))[0]
        return t[j] + (t[j + 1] - t[j]) * (mid - saw[j]) / (saw[j + 1] - saw[j])

    @classmethod
    def shape(cls, t, saw, tri, rect, skip=2):
        """One note's shape parameters and residual tables from whole periods after `skip` resets."""
        tr = cls.periods(t, saw)[skip:]
        P = np.median(np.diff(tr))
        sel = (t >= tr[0]) & (t < tr[-1])
        k = np.searchsorted(tr, t[sel], side='right') - 1
        ph = (t[sel] - tr[k]) / np.diff(tr)[k]
        s, q, r = saw[sel], tri[sel], rect[sel]
        o = {'f0': 1 / P}
        bins = np.minimum((ph * BINS).astype(int), BINS - 1)
        cnt = np.maximum(np.bincount(bins, minlength=BINS), 1)
        for name, y in (('saw', s), ('tri', q)):
            a, b = (ph > 0.004) & (ph < 0.05), (ph > 0.95) & (ph < 0.996)
            la, lb = np.polyfit(ph[a], y[a], 1), np.polyfit(ph[b], y[b], 1)
            J, K = np.polyval(la, 0.0) - np.polyval(lb, 1.0), la[0] - lb[0]
            o[f'{name}_j'], o[f'{name}_k'] = J, K
            u = np.bincount(bins, y - J * (0.5 - ph) + K / 2 * (ph * ph - ph + 1 / 6), BINS) / cnt
            full = np.bincount(bins, minlength=BINS) > 0
            centres = (np.arange(BINS) + 0.5) / BINS
            o[f'{name}_u'] = np.interp(centres, centres[full], u[full], period=1.0)
        mid = 0.5 * (r.max() + r.min())
        o.update(pul_hi=np.median(r[r > mid]), pul_lo=np.median(r[r < mid]), duty=float(np.mean(r > mid)))
        return o
