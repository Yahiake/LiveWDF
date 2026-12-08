"""`glide` and `sample-hold`: the Minimoog keyboard buffer's sample-hold cap C6 (Fig 9-7 circuit 1). While the gate
(clock) is high the cap follows the pitch CV: rising, one RC toward the input, tau = c*(R(GLIDE) + r0) with the switch
on, `tau_off` off; falling, one RC toward the fixed level `vd` (the switch FET's discharge path), tau = cd*(R + r0d) or
`tau_off_d`, stopping at the input; with the gate low it holds, plus a hold step `step` at the hold instant and a droop `droop` V/s. Each sample is
the exact RC step. Output = gain*cap + offset (the buffer).
glide: inputs pitch, gate; knobs glide (5M log rheostat), glide_sw. sample-hold: inputs in, clock; no knobs."""
import math
import numpy as np
import torch
from .base import Module, register


def track(x, gate, tau, taud, p, fs=48000.0, c0=None):
    c = x[0] if c0 is None else c0
    y = np.empty(len(x))
    g0 = gate[0]
    for n in range(len(x)):
        if gate[n] > 0 and x[n] >= c:
            c = x[n] + (c - x[n]) * math.exp(-1 / (tau[n] * fs))
        elif gate[n] > 0:
            c = max(x[n], p['vd'] + (c - p['vd']) * math.exp(-1 / (taud[n] * fs)))
        else:
            if g0 > 0:
                c += p['step']
            c += p['droop'] / fs
        g0 = gate[n]
        y[n] = p['gain'] * c + p['offset']
    return y, c


class _Hold(Module):
    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}

    def load(self, block):
        self.p = dict(block['params'])
        return self

    def export(self):
        return {'type': 'glide-hold', 'params': dict(self.p, mode=self.type), 'knobs': {k: 'see params' for k in self.knobs}}

    def reset(self, inputs, knobs):
        return None


@register
class Glide(_Hold):
    type = 'glide'
    inputs = ('pitch', 'gate')
    knobs = ('glide', 'glide_sw')
    outputs = ('out',)

    def tau(self, pos, sw):
        r = 5e6 * np.clip((10 ** pos - 1) / 9, 1e-4, 1.0)
        return (np.where(sw > 0.5, self.p['c'] * (r + self.p['r0']), self.p['tau_off']),
                np.where(sw > 0.5, self.p['cd'] * (r + self.p['r0d']), self.p['tau_off_d']))

    def forward(self, inputs, knobs, state=None):
        x, g = inputs['pitch'].double().numpy(), inputs['gate'].double().numpy()
        tau, taud = self.tau(knobs['glide'].double().numpy(), knobs['glide_sw'].double().numpy())
        return {'out': torch.as_tensor(np.array([track(x[b], g[b], tau[b], taud[b], self.p)[0] for b in range(len(x))]))}, None


@register
class SampleHold(_Hold):
    type = 'sample-hold'
    inputs = ('in', 'clock')
    knobs = ()
    outputs = ('out',)

    def forward(self, inputs, knobs, state=None):
        x, g = inputs['in'].double().numpy(), inputs['clock'].double().numpy()
        tau, taud = np.full(x.shape[1], self.p['tau_off']), np.full(x.shape[1], self.p['tau_off_d'])
        return {'out': torch.as_tensor(np.array([track(x[b], g[b], tau, taud, self.p)[0] for b in range(len(x))]))}, None
