"""`ring-mod`: the diode ring is memoryless at audio rates (its teacher fits a static map to 1 % rms), so the Lite is that
map, out = F(x, y), a bilinear table on a square grid (`grid` volts, `table` [len(grid)^2], x-major) fitted by least
squares to the teacher's samples. Parker's four-path diode form (DAFx 2011) fitted the same data to 40 % rms only: the
op-amp-driven ring here is not his transformer circuit. Inputs: x (audio), y (carrier), volts. Output: out (volts)."""
import numpy as np
import torch
from .base import Module, register


def bilinear(grid, tab, x, y):
    g = torch.as_tensor(grid, dtype=x.dtype)
    n, h = len(grid), float(grid[1] - grid[0])
    ix = ((x - g[0]) / h).clamp(0, n - 1.000001)
    iy = ((y - g[0]) / h).clamp(0, n - 1.000001)
    i, j = ix.floor().long(), iy.floor().long()
    wx, wy = ix - i, iy - j
    t = torch.as_tensor(tab, dtype=x.dtype)
    at = lambda a, b: t[a * n + b]
    return (at(i, j) * (1 - wx) * (1 - wy) + at(i + 1, j) * wx * (1 - wy) + at(i, j + 1) * (1 - wx) * wy + at(i + 1, j + 1) * wx * wy)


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

    def forward(self, inputs, knobs, state=None):
        return {'out': bilinear(self.p['grid'], self.p['table'], inputs['x'].double(), inputs['y'].double())}, None
