"""`lfo`: integrator + Schmitt LFO as a phase core with the measured period against the RATE knob (log table) and the
measured levels: square hi from the phase-0 edge to `c`, lo after; the (inverting) integrator's triangle falls from `thi` to `tlo` at
`c`, then rises; steps and corners corrected by minBLEP / minBLAMP (blep.py). Knobs: rate (0..1, the document's RATE position).
Outputs: tri, square."""
import numpy as np
import torch
from .base import Module, register, table
from . import blep


@register
class Lfo(Module):
    type = 'lfo'
    inputs = ()
    knobs = ('rate',)
    outputs = ('tri', 'square')

    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}
        self.fs = 48000.0

    def load(self, block):
        self.p = dict(block['params'])
        return self

    def export(self):
        p = dict(self.p, blep_taps=blep.TAPS, blep_over=blep.OVER, blep_delay=blep.DELAY, blep_step=blep.S_TAB.tolist(), blep_ramp=blep.A_TAB.tolist())
        return {'type': self.type, 'params': p, 'knobs': {'rate': 'table rate_k -> log2 period'}, 'lag': int(round(blep.DELAY))}

    def reset(self, inputs, knobs):
        return {'phase': torch.zeros(knobs['rate'].shape[0], dtype=torch.float64)}

    def forward(self, inputs, knobs, state=None):
        k = knobs['rate'].double()
        state = state or self.reset(inputs, knobs)
        inc = torch.pow(2.0, -table(self.p['rate_k'], torch.as_tensor(self.p['log2_period'], dtype=k.dtype), k)) / self.fs
        cum = state['phase'][:, None] + inc.cumsum(1)
        cd = cum - blep.DELAY * inc
        ph = cd - torch.floor(cd)
        c, hi, lo, thi, tlo = (self.p[x] for x in ('c', 'hi', 'lo', 'thi', 'tlo'))
        s1, s2 = (tlo - thi) / c, (thi - tlo) / (1 - c)
        tri = torch.where(ph < c, thi + s1 * ph, tlo + s2 * (ph - c))
        sq = torch.where(ph < c, torch.full_like(ph, hi), torch.full_like(ph, lo))
        rb, rn, rd, _ = blep.crossings(cum, 0.0)
        cb, cn, cdd, _ = blep.crossings(cum, c)
        tri = blep.scatter(tri, rb, rn, rd, torch.zeros_like(rd), ((s1 - s2) * inc)[rb, rn])
        tri = blep.scatter(tri, cb, cn, cdd, torch.zeros_like(cdd), ((s2 - s1) * inc)[cb, cn])
        sq = blep.scatter(sq, rb, rn, rd, torch.full_like(rd, hi - lo), torch.zeros_like(rd))
        sq = blep.scatter(sq, cb, cn, cdd, torch.full_like(cdd, lo - hi), torch.zeros_like(cdd))
        return {'tri': tri, 'square': sq}, {'phase': cum[:, -1] - torch.floor(cum[:, -1])}
