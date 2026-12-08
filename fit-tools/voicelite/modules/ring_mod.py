"""`ring-mod`: diode ring as Parker's (DAFx 2011) four-path form, out = k [f(sy y + sx x) - f(sy y - sx x)
- f(-sy y + sx x) + f(-sy y - sx x)] with the diode-path shaper f: 0 below vb, a parabola to vl, then slope 1; each
shaper call anti-aliased by first-order ADAA (its antiderivative is piecewise cubic), so the output lags half a sample.
Inputs: x (audio), y (carrier), volts. No knobs. Output: out (volts)."""
import numpy as np
import torch
from .base import Module, register


def shaper(v, vb, vl):
    q = (v - vb).clamp(min=0)
    return torch.where(v <= vl, q * q / (2 * (vl - vb)), v - vl + (vl - vb) / 2)


def shaper_int(v, vb, vl):
    q = (v - vb).clamp(min=0)
    return torch.where(v <= vl, q ** 3 / (6 * (vl - vb)), (vl - vb) ** 2 / 6 + (v - vl) * (vl - vb) / 2 + (v - vl) ** 2 / 2)


def adaa(u, vb, vl):
    """First-order ADAA of the shaper along the last axis: (F(u[n]) - F(u[n-1])) / (u[n] - u[n-1]), f at the midpoint when
    the step is tiny."""
    up = torch.cat([u[:, :1], u[:, :-1]], 1)
    du = u - up
    small = du.abs() < 1e-6
    safe = torch.where(small, torch.ones_like(du), du)
    return torch.where(small, shaper(0.5 * (u + up), vb, vl), (shaper_int(u, vb, vl) - shaper_int(up, vb, vl)) / safe)


@register
class RingMod(Module):
    type = 'ring-mod'
    inputs = ('x', 'y')
    knobs = ()
    outputs = ('out',)

    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}

    def load(self, block):
        self.p = dict(block['params'])
        return self

    def export(self):
        return {'type': self.type, 'params': self.p, 'knobs': {}}

    def reset(self, inputs, knobs):
        return None

    def forward(self, inputs, knobs, state=None, aa=True):
        p = self.p
        x, y = inputs['x'].double(), inputs['y'].double()
        f = (lambda u: adaa(u, p['vb'], p['vl'])) if aa else (lambda u: shaper(u, p['vb'], p['vl']))
        a, b = p['sy'] * y, p['sx'] * x
        return {'out': p['k'] * (f(a + b) - f(a - b) - f(-a + b) + f(-a - b))}, None
