"""`sync`: a `wave-shapers` slave hard-synced by a master's reset events. At each master reset (sample, fraction, plus
the measured reset delay `delay_s`) the slave's phase jumps to 0; every output gets a minBLEP of its jump w(0+) - w(p)
and a minBLAMP of its slope change at that time, the naive waveform follows the delayed phase history (blep.DELAY).
Inputs: pitch, width (slave), sync (master reset fraction d in (0,1] at its sample, 0 elsewhere). Knobs: range.
Outputs as `wave-shapers`. Sequential per sample (the slave's reset times depend on its own phase)."""
import math
import numpy as np
import torch
from .base import Module, register
from .wave_shapers import WaveShapers, BINS
from . import blep


def _shape(p, v, ph, name):
    """Value and phase derivative of the saw/tri shape at phase ph for pitch v (tables linearly in v and phase)."""
    grid = p['grid']
    x = np.interp(v, grid, np.arange(len(grid)))
    gi = min(int(math.floor(x)), len(grid) - 2)
    gw = x - gi
    J = np.interp(v, grid, p[f'{name}_j'])
    K = np.interp(v, grid, p[f'{name}_k'])
    U = p[f'{name}_u']
    q = ph * BINS - 0.5
    i0 = int(math.floor(q))
    w = q - i0
    a, b = i0 % BINS, (i0 + 1) % BINS
    u = (U[gi][a] * (1 - w) + U[gi][b] * w) * (1 - gw) + (U[gi + 1][a] * (1 - w) + U[gi + 1][b] * w) * gw
    du = ((U[gi][b] - U[gi][a]) * (1 - gw) + (U[gi + 1][b] - U[gi + 1][a]) * gw) * BINS
    return J * (0.5 - ph) - K / 2 * (ph * ph - ph + 1 / 6) + u, -J - K / 2 * (2 * ph - 1) + du


@register
class Sync(Module):
    type = 'sync'
    inputs = ('pitch', 'width', 'sync')
    knobs = ('range',)
    outputs = ('saw', 'tri', 'pulse')

    def __init__(self, spec=None):
        super().__init__(spec)
        self.osc = WaveShapers()
        self.fs = 48000.0

    def load(self, block):
        self.osc.load({'params': block['params']})
        self.p = self.osc.p
        return self

    def export(self):
        e = self.osc.export()
        e['type'] = self.type
        return e

    def reset(self, inputs, knobs):
        return None

    def forward(self, inputs, knobs, state=None):
        P = {k: (np.asarray(v) if isinstance(v, (list, np.ndarray)) else v) for k, v in self.p.items()}
        delay = P.get('delay_s', 0.0) * self.fs
        outs = []
        for b in range(inputs['pitch'].shape[0]):
            v = inputs['pitch'][b].double().numpy() + WaveShapers.RANGES[int(round(float(knobs['range'][b, 0]) * 5))]
            wv = inputs['width'][b].double().numpy()
            sy = inputs['sync'][b].double().numpy()
            N = len(v)
            y = {k: np.zeros(N + blep.TAPS + 2) for k in self.outputs}
            phase, hist, pend = 0.0, [], []
            for n in range(N):
                vs = min(max(v[n], P['grid'][0]), P['grid'][-1])
                inc = 2 ** np.interp(v[n], P['law_v'], P['law_l2f']) / self.fs
                w = min(max(np.interp(vs, P['grid'], P['pw0']) + np.interp(vs, P['grid'], P['pw1']) * wv[n], 0.02), 0.98)
                hi, lo = np.interp(vs, P['grid'], P['pul_hi']), np.interp(vs, P['grid'], P['pul_lo'])
                if sy[n] > 0:
                    pend.append(n - 1 + sy[n] + delay)
                ev = sorted([t for t in pend if t <= n])
                pend = [t for t in pend if t > n]
                J = {k: np.interp(vs, P['grid'], P[f'{k}_j']) for k in ('saw', 'tri')}
                K = {k: np.interp(vs, P['grid'], P[f'{k}_k']) for k in ('saw', 'tri')}

                def advance(t, ph, end):
                    p_end = ph + inc * (end - t)
                    if ph < w <= p_end:
                        self._ev(y, t + (w - ph) / inc, n, {'pulse': (lo - hi, 0.0)})
                    if p_end < 1.0:
                        return p_end
                    tr = t + (1.0 - ph) / inc
                    self._ev(y, tr, n, {**{k: (J[k], K[k] * inc) for k in J}, 'pulse': (hi - lo, 0.0)})
                    hist.append((tr, 1.0))
                    if p_end - 1.0 >= w:
                        self._ev(y, tr + w / inc, n, {'pulse': (lo - hi, 0.0)})
                    return p_end - 1.0
                t, ph = n - 1.0, phase
                for te in ev:
                    ph = advance(t, ph, te)
                    jumps = {}
                    for k in ('saw', 'tri'):
                        a0, d0 = _shape(P, vs, 0.0, k)
                        a1, d1 = _shape(P, vs, ph, k)
                        jumps[k] = (a0 - a1, (d0 - d1) * inc)
                    jumps['pulse'] = (hi - (hi if ph < w else lo), 0.0)
                    self._ev(y, te, n, jumps)
                    hist.append((te, ph))
                    t, ph = te, 0.0
                ph = advance(t, ph, n)
                phase = ph
                hist = [h for h in hist if h[0] > n - blep.DELAY - 2]
                # naive waveforms at the delayed time, walking back over resets
                td, pd = n - blep.DELAY, phase - blep.DELAY * inc
                for te, pb in reversed(hist):
                    if te > td:
                        pd = pb - (te - td) * inc
                pd %= 1.0
                for k in ('saw', 'tri'):
                    y[k][n] += _shape(P, vs, pd, k)[0]
                y['pulse'][n] += hi if pd < w else lo
            outs.append({k: y[k][:N] for k in self.outputs})
        return {k: torch.as_tensor(np.array([o[k] for o in outs])) for k in self.outputs}, None

    @staticmethod
    def _ev(y, te, n, jumps):
        """minBLEP/BLAMP of an event at time te (n-1 < te <= n) into samples n.."""
        d = te - (n - 1)
        for k, (h, m) in jumps.items():
            for j in range(blep.TAPS):
                tau = j + 1 - d
                x = min(max(tau * blep.OVER, 0), len(blep.S_TAB) - 1.000001)
                i = int(x)
                f = x - i
                s = blep.S_TAB[i] * (1 - f) + blep.S_TAB[i + 1] * f - (1.0 if tau >= blep.DELAY else 0.0)
                a = blep.A_TAB[i] * (1 - f) + blep.A_TAB[i + 1] * f - max(tau - blep.DELAY, 0.0)
                y[k][n + j] += h * s + m * a
