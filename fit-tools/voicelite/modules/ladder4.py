"""ladder4: a four-pole transistor ladder lowpass with resonance feedback, as a per-stage-linearised one-step ZDF ladder
(Zavalishin, VA Filter Design 2.1.0 sec. 6.6/6.10, and the mystran cheap method): stages y_n = g*tanh(y_{n-1} - y_n) + s_n
with y_0 = u = x - k*y_4. Each sample: t_n = T(d_n) = tanh(sat_n*d_n)/(sat_n*d_n) at the previous drops d_n; the loop is
solved linearly for y4 = (A*x + B)/(1 + k*A); then the true tanh updates the stages (one fixed-point step).
Input: the module's `in` volts through the input coupling highpass (`in_tau_s`) times `drive`; output volts = gain*y4 + offset.
Knob maps (piecewise-linear tables over the knob positions, fitted to Full): cutoff -> log fc, cutoff -> log of the
feedback scale and of the output gain (a transistor ladder's output swing follows its tail current), resonance -> log of the
feedback gain, cutoff and resonance -> output offset. g = tan(pi*fc/fs)."""
import math

import numpy as np
import torch

from .base import Module, register, table

FS = 48000


@torch.jit.script
def run_ladder(x: torch.Tensor, g: torch.Tensor, k: torch.Tensor, sat: torch.Tensor, s0: torch.Tensor, d0: torch.Tensor):
    """x, g, k: [B, N]; sat: [4]; s0, d0: [B, 4] states and drops. Returns y4 [B, N], final s, d."""
    n = x.shape[1]
    s = [s0[:, i] for i in range(4)]
    d = [d0[:, i] for i in range(4)]
    outs = []
    for t in range(n):
        gt = g[:, t]
        kt = k[:, t]
        xt = x[:, t]
        a = []
        b = []
        for i in range(4):
            z = sat[i] * d[i]
            small = z.abs() < 1e-4
            zs = torch.where(small, torch.ones_like(z), z)
            tn = torch.where(small, 1 - z * z / 3, torch.tanh(zs) / zs)
            den = 1 + gt * tn
            a.append(gt * tn / den)
            b.append(s[i] / den)
        A = a[0] * a[1] * a[2] * a[3]
        B = a[3] * a[2] * a[1] * b[0] + a[3] * a[2] * b[1] + a[3] * b[2] + b[3]
        y4lin = (A * xt + B) / (1 + kt * A)
        prev = xt - kt * y4lin
        # linear predictions of each stage, for the true-tanh update
        ylin = []
        p = prev
        for i in range(4):
            p = a[i] * p + b[i]
            ylin.append(p)
        prev_true = prev
        for i in range(4):
            v = torch.tanh(sat[i] * (prev_true - ylin[i])) / sat[i]
            y = gt * v + s[i]
            s[i] = s[i] + 2 * gt * v
            d[i] = prev_true - y
            prev_true = y
        outs.append(prev_true)
    return torch.stack(outs, 1), torch.stack(s, 1), torch.stack(d, 1)


@register
class Ladder4(Module):
    type = 'ladder4'
    inputs = ('in',)
    knobs = ('cutoff', 'resonance')
    outputs = ('out',)
    CUT = [0.1, 0.3, 0.5, 0.7, 0.9]
    RES = [0.02, 0.05, 0.15, 0.4, 0.9]
    RES_SHIFT = 0.057  # resonance knots are spaced in log(position + shift): the feedback divider's 1/(R + 5.7k) law

    def __init__(self, spec=None):
        super().__init__(spec)
        t = lambda v: torch.nn.Parameter(torch.tensor(v, dtype=torch.float64))
        cur = [(15 * c - 0.65) / 15e3 for c in self.CUT]
        self.log_fc = t([math.log(max(i, 1e-5) / (8 * math.pi * 0.02585 * 1e-7)) for i in cur])
        self.log_kc = t([0.0] * len(self.CUT))
        self.log_kr = t([math.log(3.5 * 5.7 / (5.7 + 100 * r)) for r in self.RES])
        self.log_gain = t([math.log(1.0)] * len(self.CUT))
        self.offset = t([0.8] * len(self.CUT))
        self.offset_r = t([0.0] * len(self.RES))
        self.log_drive = t(math.log(0.19))
        self.log_sat = t([0.0] * 4)
        self.in_tau_s = 1e-6 * 101e3  # C10 1 uF into 100k + 1k

    def maps(self, cut, res):
        rcoord = torch.log(torch.as_tensor(res) + self.RES_SHIFT)
        rk = [math.log(r + self.RES_SHIFT) for r in self.RES]
        fc = torch.exp(table(self.CUT, self.log_fc, cut)).clamp(max=0.49 * FS)
        g = torch.tan(math.pi * fc / FS)
        k = torch.exp(table(self.CUT, self.log_kc, cut) + table(rk, self.log_kr, rcoord))
        gain = torch.exp(table(self.CUT, self.log_gain, cut))
        off = table(self.CUT, self.offset, cut) + table(rk, self.offset_r, rcoord)
        return g, k, gain, off

    def forward(self, inputs, knobs, state=None):
        x = inputs['in'] * torch.exp(self.log_drive)
        g, k, gain, off = self.maps(knobs['cutoff'], knobs['resonance'])
        bsz = x.shape[0]
        if state is None:
            state = (torch.zeros(bsz, 4), torch.zeros(bsz, 4))
        y4, s, d = run_ladder(x, g, k, torch.exp(self.log_sat), state[0], state[1])
        return {'out': gain * y4 + off, 'y4': y4}, (s.detach(), d.detach())

    def export(self):
        rk = [math.log(r + self.RES_SHIFT) for r in self.RES]
        f = lambda p: p.detach().numpy().tolist()
        return {'type': self.type, 'params': {
            'cut_knots': self.CUT, 'res_knots_log': rk, 'res_shift': self.RES_SHIFT, 'log_fc': f(self.log_fc), 'log_kc': f(self.log_kc),
            'log_kr': f(self.log_kr), 'log_gain': f(self.log_gain), 'offset': f(self.offset), 'offset_r': f(self.offset_r), 'drive': math.exp(self.log_drive.item()),
            'sat': f(torch.exp(self.log_sat)), 'in_tau_s': self.in_tau_s}, 'knobs': {'cutoff': 'Cutoff', 'resonance': 'Resonance'}}

    def load(self, block):
        p = block['params']
        with torch.no_grad():
            for name in ('log_fc', 'log_kc', 'log_kr', 'log_gain', 'offset', 'offset_r'):
                getattr(self, name).copy_(torch.tensor(p[name]))
            self.log_drive.fill_(math.log(p['drive']))
            self.log_sat.copy_(torch.log(torch.tensor(p['sat'])))
        self.in_tau_s = p['in_tau_s']
