"""ladder4: a four-pole transistor ladder lowpass with resonance feedback, as a per-stage-linearised one-step ZDF ladder
(Zavalishin, VA Filter Design 2.1.0 sec. 6.6/6.10, and the mystran cheap method): stages y_n = g*tanh(y_{n-1} - y_n) + s_n
with y_0 = u = x - k*y_4. Each sample: t_n = T(d_n) = tanh(sat_n*d_n)/(sat_n*d_n) at the previous drops d_n; the loop is
solved linearly for y4 = (A*x + B)/(1 + k*A); then the true tanh updates the stages (one fixed-point step).
The feedback is DC-coupled from the output volts, as in the circuit: out = gain*y4 + offset and u = x + bias - kf*out,
so k = kf*gain and the input carries bias - kf*offset; a large feedback with the output's DC saturates the input pair.
The `cutoff_cv` input moves the cutoff by `octaves_per_volt` (keyboard tracking, envelope, velocity). Input: the module's `in` volts through the input coupling highpass (`in_tau_s`) times `drive`. Knob maps (piecewise-linear
tables over the knob positions, fitted to Full): cutoff -> log fc and log output gain (a transistor ladder's output swing
follows its tail current), resonance -> log kf over log(position + res_shift) (the feedback divider's 1/(R + R0) law)."""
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
    inputs = ('in', 'cutoff_cv')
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
        self.log_gain = t([math.log(max(i, 1e-5) * 4.7e3 * 0.5) for i in cur])
        self.log_kr = t([math.log(1e3 / (5.7e3 + 1e5 * r) / 0.0517) for r in self.RES])
        self.offset = t(0.0)
        self.bias = t(0.0)
        self.log_drive = t(math.log(0.19))
        self.log_sat = t([0.0] * 4)
        self.in_tau_s = 1e-6 * 101e3  # C10 1 uF into 100k + 1k
        self.octaves_per_volt = 1.0  # cutoff CV law; the Mono Voice has no CV into its filter yet

    def maps(self, cut, res, cv=0.0):
        """Per-sample g, k, input bias, output gain, output offset."""
        rcoord = torch.log(torch.as_tensor(res) + self.RES_SHIFT)
        rk = [math.log(r + self.RES_SHIFT) for r in self.RES]
        fc = torch.exp(table(self.CUT, self.log_fc, cut) + math.log(2) * self.octaves_per_volt * torch.as_tensor(cv)).clamp(max=0.49 * FS)
        g = torch.tan(math.pi * fc / FS)
        kf = torch.exp(table(rk, self.log_kr, rcoord))
        gain = torch.exp(table(self.CUT, self.log_gain, cut))
        return g, kf * gain, self.bias - kf * self.offset, gain, self.offset + 0 * gain

    def forward(self, inputs, knobs, state=None):
        g, k, bias, gain, off = self.maps(knobs['cutoff'], knobs['resonance'], inputs.get('cutoff_cv', 0.0))
        x = inputs['in'] * torch.exp(self.log_drive) + bias
        bsz = x.shape[0]
        if state is None:
            state = (torch.zeros(bsz, 4), torch.zeros(bsz, 4))
        y4, s, d = run_ladder(x, g, k, torch.exp(self.log_sat), state[0], state[1])
        return {'out': gain * y4 + off, 'y4': y4}, (s.detach(), d.detach())

    def fit(self, cases, lib, iterations=40, warm=4800, window=4096):
        """Teacher-forced fit on the Full ladder output: each case is {x: the input volts (the Lite VCO at the Full VCO's
        phase), cut, res: knob positions, y: Full output volts}, constant knobs over warm + window samples. Residuals: dB of
        every harmonic lobe within 60 dB of the case's peak (scaled so each case weighs the same) and the output DC; the
        recursion runs in kern.c (same arithmetic), so the Jacobian is finite differences (least_squares, TRF)."""
        from scipy.optimize import least_squares
        from scipy.signal.windows import blackmanharris
        bh = blackmanharris(window)
        fr = np.fft.rfftfreq(window, 1 / FS)
        for c in cases:
            y = c['y'][warm:warm + window]
            pw = np.abs(np.fft.rfft((y - y.mean()) * bh)) ** 2
            lobes = [np.flatnonzero(np.abs(fr - h * c['f0']) <= 4.5 * FS / window) for h in range(1, int(20000 / c['f0']) + 1)]
            pf = np.array([pw[i].sum() for i in lobes])
            keep = pf > pf.max() * 1e-6
            c['lobes'], c['ldb'], c['mean'] = [i for i, k in zip(lobes, keep) if k], 10 * np.log10(pf[keep]), y.mean()
        names = ['log_fc', 'log_gain', 'log_kr', 'offset', 'bias', 'log_drive', 'log_sat']

        def unpack(v):
            j = 0
            with torch.no_grad():
                for n in names:
                    p = getattr(self, n)
                    p.copy_(torch.tensor(v[j:j + p.numel()]).reshape(p.shape))
                    j += p.numel()

        def residual(v):
            unpack(v)
            out = []
            for c in cases:
                y = self.run_np(c['x'], c['cut'], c['res'], lib)[warm:warm + window]
                pw = np.abs(np.fft.rfft((y - y.mean()) * bh)) ** 2
                lv = 10 * np.log10(np.array([pw[i].sum() for i in c['lobes']]) + 1e-30)
                out.append((lv - c['ldb']) / 10 / np.sqrt(len(lv)))
                out.append([(y.mean() - c['mean']) * 3])
            return np.concatenate(out)

        v0 = np.concatenate([getattr(self, n).detach().numpy().ravel() for n in names])
        r = least_squares(residual, v0, method='trf', x_scale='jac', max_nfev=iterations)
        unpack(r.x)
        return r

    def run_np(self, x, cut, res, lib, cv=0.0):
        """The recursion through kern.c with per-sample knobs (arrays) or constants; returns output volts."""
        n = len(x)
        with torch.no_grad():
            g, k, bias, gain, off = (np.broadcast_to(t.numpy(), (n,)).astype(float) for t in
                                     self.maps(torch.as_tensor(np.atleast_1d(cut), dtype=torch.float64),
                                               torch.as_tensor(np.atleast_1d(res), dtype=torch.float64),
                                               torch.as_tensor(np.atleast_1d(cv), dtype=torch.float64)))
            drive = math.exp(self.log_drive.item())
            sat = np.ascontiguousarray(torch.exp(self.log_sat).numpy())
        s, d, y4 = np.zeros(4), np.zeros(4), np.empty(n)
        lib.ladder(n, np.ascontiguousarray(x * drive + bias), np.ascontiguousarray(g), np.ascontiguousarray(k), sat, s, d, y4)
        return gain * y4 + off

    def export(self):
        rk = [math.log(r + self.RES_SHIFT) for r in self.RES]
        f = lambda p: p.detach().numpy().tolist()
        return {'type': self.type, 'params': {
            'cut_knots': self.CUT, 'res_knots_log': rk, 'res_shift': self.RES_SHIFT, 'log_fc': f(self.log_fc), 'log_gain': f(self.log_gain),
            'log_kr': f(self.log_kr), 'offset': self.offset.item(), 'bias': self.bias.item(), 'drive': math.exp(self.log_drive.item()),
            'sat': f(torch.exp(self.log_sat)), 'in_tau_s': self.in_tau_s,
            'octaves_per_volt': self.octaves_per_volt}, 'knobs': {'cutoff': 'Cutoff', 'resonance': 'Resonance'}}

    def load(self, block):
        p = block['params']
        with torch.no_grad():
            for name in ('log_fc', 'log_gain', 'log_kr'):
                getattr(self, name).copy_(torch.tensor(p[name]))
            self.offset.fill_(p['offset'])
            self.bias.fill_(p['bias'])
            self.log_drive.fill_(math.log(p['drive']))
            self.log_sat.copy_(torch.log(torch.tensor(p['sat'])))
        self.in_tau_s = p['in_tau_s']
        self.octaves_per_volt = p.get('octaves_per_volt', 1.0)
