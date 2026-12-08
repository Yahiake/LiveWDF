"""`contour`: the Minimoog contour generator (Fig 9-7 circuit 8) as its timing cap's piecewise RC: a gate rising edge
starts the attack toward `va` until the cap reaches `vth`, then the cap decays toward the sustain level; gate off
releases toward `vrest` with the decay time (DECAY switch on) or the fixed `tau_off` (off). Every segment is the exact
exponential step of its RC. Output = static cubic of the cap voltage (buffer and output divider, measured).
Inputs: gate (volts, high above 2.5 V). Knobs: attack, decay (1M log rheostats), sustain (5K linear), decay_sw (0/1).
Times: tau = c * (R(knob) + r0) per stage, R from the document's log taper."""
import math
import numpy as np
import torch
from .base import Module, register


def log_rheostat(p, maxr=1e6):
    return maxr * min(max((10 ** p - 1) / 9, 1e-4), 1.0)


@register
class Contour(Module):
    type = 'contour'
    inputs = ('gate',)
    knobs = ('attack', 'decay', 'sustain', 'decay_sw')
    outputs = ('out',)

    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}
        self.fs = 48000.0

    def load(self, block):
        self.p = dict(block['params'])
        return self

    def export(self):
        return {'type': self.type, 'params': self.p, 'knobs': {'attack': 'log rheostat 1M', 'decay': 'log rheostat 1M',
                                                               'sustain': 'linear', 'decay_sw': 'switch'}}

    def reset(self, inputs, knobs):
        return {'cap': [self.p['vrest']] * inputs['gate'].shape[0], 'stage': [0] * inputs['gate'].shape[0], 'gate': [0.0] * inputs['gate'].shape[0]}

    def run(self, gate, att, dec, sus, sw, state=None, b=0):
        p, fs = self.p, self.fs
        c = state['cap'][b] if state else p['vrest']
        st = state['stage'][b] if state else 0
        g0 = state['gate'][b] if state else 0.0
        out = np.empty(len(gate))
        k0, k1, k2, k3 = p['map']
        for n in range(len(gate)):
            on = gate[n] > 2.5
            if on and g0 <= 2.5:
                st = 1
            elif not on and g0 > 2.5:
                st = 3
            g0 = gate[n]
            if st == 1:
                tau = p['ca'] * (log_rheostat(att[n]) + p['ra'])
                c = p['va'] + (c - p['va']) * math.exp(-1 / (tau * fs))
                if c >= p['vth']:
                    st = 2
            elif st == 2:
                tau = p['cd'] * (log_rheostat(dec[n]) + p['rd'])
                tgt = p['s0'] + p['s1'] * sus[n] + p['s2'] * sus[n] ** 2
                c = tgt + (c - tgt) * math.exp(-1 / (tau * fs))
            elif st == 3:
                tau = p['cd'] * (log_rheostat(dec[n]) + p['rd']) if sw[n] > 0.5 else p['tau_off']
                c = p['vrest'] + (c - p['vrest']) * math.exp(-1 / (tau * fs))
            out[n] = k0 + c * (k1 + c * (k2 + c * k3))
        return out, c, st, g0

    def forward(self, inputs, knobs, state=None):
        g = inputs['gate'].double().numpy()
        k = {n: knobs[n].double().numpy() for n in self.knobs}
        outs, st = [], {'cap': [], 'stage': [], 'gate': []}
        for b in range(g.shape[0]):
            y, c, s, g0 = self.run(g[b], k['attack'][b], k['decay'][b], k['sustain'][b], k['decay_sw'][b], state, b)
            outs.append(y)
            st['cap'].append(c), st['stage'].append(s), st['gate'].append(g0)
        return {'out': torch.as_tensor(np.array(outs))}, st
