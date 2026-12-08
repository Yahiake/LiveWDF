"""`mixer`: the Minimoog panel mix (Fig 9-16, spec spot 16): each source's Thevenin voltage through its source resistance
`rs`, the 25K linear VOLUME pot, `rm` (33K) and the on/off rocker into the filter input FAIN, loaded by `rload` (C27 into
the ladder's input); solved exactly (Millman). The overdrive is a static odd curve on FAIN, out = x / (1 + |x/vk|^a)^(1/a)
with `vk` and `a` fitted from a level ramp (vk = 0: linear).
Inputs: in1..in4 (volts, unloaded source nodes). Knobs: vol1..vol4 (0..1), on1..on4 (0/1). Output: out (FAIN volts)."""
import numpy as np
import torch
from .base import Module, register

POT = 25e3


@register
class Mixer(Module):
    type = 'mixer'
    inputs = ('in1', 'in2', 'in3', 'in4')
    knobs = ('vol1', 'vol2', 'vol3', 'vol4', 'on1', 'on2', 'on3', 'on4')
    outputs = ('out',)

    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}

    def load(self, block):
        self.p = dict(block['params'])
        return self

    def export(self):
        return {'type': self.type, 'params': self.p, 'knobs': {k: 'linear' for k in self.knobs}}

    def reset(self, inputs, knobs):
        return None

    def linear(self, inputs, knobs):
        num, den = 0.0, 1.0 / self.p['rload']
        for i in range(4):
            p = knobs[f'vol{i + 1}'].double().clamp(1e-6, 1 - 1e-6)
            ra, rb = self.p['rs'][i] + POT * (1 - p), POT * p
            rth = ra * rb / (ra + rb) + self.p['rm'][i]
            on = knobs[f'on{i + 1}'].double()
            num = num + on * inputs[f'in{i + 1}'].double() * rb / (ra + rb) / rth
            den = den + on / rth
        return num / den

    def forward(self, inputs, knobs, state=None):
        x = self.linear(inputs, knobs)
        vk, a = self.p.get('vk', 0.0), self.p.get('a', 2.0)
        y = x if vk <= 0 else x / (1 + (x / vk).abs() ** a) ** (1 / a)
        return {'out': y}, None
