"""`contour`: the Minimoog contour generator (Fig 9-7 circuit 8) as its timing cap's piecewise RC: a gate rising edge
starts the attack toward `va` until the cap reaches `vth`, then the cap decays toward the sustain level; gate off
releases toward `vrest` with the decay rheostat's time (`cr`, `rr`; DECAY switch on) or the fixed `tau_off` (off). The board sees gate edges
late: `on_delay` for a rising edge, `off_delay` for a falling one (the trigger circuit; the attack keeps going meanwhile).
`vrest` is linear in sustain, log10 attack R and log10 decay R (the cap's leakage divider). Every segment is the exact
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
        return None

    def run(self, gate, att, dec, sus, sw, state=None, b=0):
        p, fs = self.p, self.fs
        rest = lambda n: p['vr'][0] + p['vr'][1] * sus[n] + p['vr'][2] * math.log10(log_rheostat(att[n])) + p['vr'][3] * math.log10(log_rheostat(dec[n]))
        c = state['cap'][b] if state else rest(0)
        st = state['stage'][b] if state else 0
        g0 = state['gate'][b] if state else 0.0
        timer, target = (state['timer'][b], state['target'][b]) if state else (-1.0, 0)
        out = np.empty(len(gate))
        k0, k1, k2, k3 = p['map']
        for n in range(len(gate)):
            on = gate[n] > 2.5
            if on != (g0 > 2.5):
                timer, target = (p['on_delay'] if on else p['off_delay']) * fs, (1 if on else 3)
            g0 = gate[n]
            if timer >= 0:
                timer -= 1
                if timer < 0 and (target == 1 or st != 0):
                    st = target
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
                tau = p['cr'] * (log_rheostat(dec[n]) + p['rr']) if sw[n] > 0.5 else p['tau_off']
                c = rest(n) + (c - rest(n)) * math.exp(-1 / (tau * fs))
            elif st == 0:
                c = rest(n)
            out[n] = k0 + c * (k1 + c * (k2 + c * k3))
        return out, c, st, g0, timer, target

    def forward(self, inputs, knobs, state=None):
        g = inputs['gate'].double().numpy()
        k = {n: knobs[n].double().numpy() for n in self.knobs}
        outs, st = [], {'cap': [], 'stage': [], 'gate': [], 'timer': [], 'target': []}
        for b in range(g.shape[0]):
            y, *r = self.run(g[b], k['attack'][b], k['decay'][b], k['sustain'][b], k['decay_sw'][b], state, b)
            outs.append(y)
            for key, v in zip(st, r):
                st[key].append(v)
        return {'out': torch.as_tensor(np.array(outs))}, st
