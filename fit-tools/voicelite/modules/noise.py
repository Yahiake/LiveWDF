"""`noise`: the junction noise source as the same seeded white Gaussian the Full's noise-source part plays (sigma volts per
sample at 48 kHz, seed per render), through one fitted filter per output (white, pink, red): second-order sections fitted
to the board's small-signal transfer magnitude from the source to each output (ngspice AC) up to 20 kHz.
No inputs, no knobs (the WHITE/PINK switch and NOISE VOLUME are the mixer's)."""
import math
import numpy as np
import torch
from scipy.signal import sosfilt, sosfreqz
from .base import Module, register


M64 = (1 << 64) - 1


def gauss(seed, n):
    """The noise source contract's portable generator: splitmix64(seed) state, xorshift64* draws, Box-Muller cosine
    branch on two draws per sample (u = (x >> 11 + 0.5) / 2^53). Same sequence in the Full's source part and the Lite."""
    z = (seed + 0x9E3779B97F4A7C15) & M64
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & M64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & M64
    x = (z ^ (z >> 31)) or 1
    out = np.empty(n)
    for i in range(n):
        u = []
        for _ in range(2):
            x ^= x >> 12
            x ^= (x << 25) & M64
            x ^= x >> 27
            u.append((((x * 0x2545F4914F6CDD1D) & M64) >> 11) + 0.5)
        out[i] = math.sqrt(-2 * math.log(u[0] / 2 ** 53)) * math.cos(2 * math.pi * u[1] / 2 ** 53)
    return out


@register
class Noise(Module):
    type = 'noise'
    inputs = ()
    knobs = ()
    outputs = ('white', 'pink', 'red')

    def __init__(self, spec=None):
        super().__init__(spec)
        self.p = {}

    def load(self, block):
        self.p = dict(block['params'])
        return self

    def export(self):
        return {'type': self.type, 'params': self.p, 'knobs': {}}

    def reset(self, inputs, knobs):
        return {'seed': int(self.p.get('seed', 1))}

    def forward(self, inputs, knobs, state=None, n=48000, batch=1):
        state = state or self.reset(inputs, knobs)
        x = np.array([gauss(state['seed'] + b, n) for b in range(batch)]) * self.p['sigma']
        return {k: torch.as_tensor(sosfilt(np.asarray(self.p[k]), x, axis=1)) for k in self.outputs}, state

    @staticmethod
    def fit_sos(f, mag, fs=48000.0, order=6, fmax=20000.0, iters=2500):
        """Real poles (the board is an RC network) as log corner frequencies, r = exp(-2 pi fc / fs), real zeros anywhere in
        (-1, 1) (tanh, so they can sit near Nyquist), plus a gain, fitted with Adam to the dB magnitude over 5 Hz..fmax;
        returned as second-order sections pairing them."""
        sel = (f >= 5) & (f <= fmax)
        z = torch.exp(-1j * torch.as_tensor(2 * np.pi * f[sel] / fs))
        target = torch.as_tensor(20 * np.log10(mag[sel]))
        lf = torch.log(torch.as_tensor(np.geomspace(5, 30000, 2 * order)))
        prm = torch.cat([lf[1::2], torch.atanh(torch.exp(-2 * np.pi * torch.exp(lf[0::2]) / fs).clamp(max=0.999)), target.mean().reshape(1)]).clone().requires_grad_(True)
        opt = torch.optim.Adam([prm], lr=0.01)

        def resp(prm):
            rp, rz = torch.exp(-2 * np.pi * torch.exp(prm[:order]) / fs), torch.tanh(prm[order:2 * order])
            h = torch.zeros(len(z), dtype=torch.float64) + prm[-1]
            for i in range(order):
                h = h + 20 * torch.log10((1 - rz[i] * z).abs() / (1 - rp[i] * z).abs())
            return h, rp, rz
        for _ in range(iters):
            opt.zero_grad()
            e = ((resp(prm)[0] - target) ** 2).mean()
            e.backward()
            opt.step()
        h, rp, rz = [x.detach().numpy() for x in resp(prm)]
        sos = np.array([[1, -(rz[i] + rz[i + 1]), rz[i] * rz[i + 1], 1, -(rp[i] + rp[i + 1]), rp[i] * rp[i + 1]] for i in range(0, order, 2)])
        sos[0, :3] *= 10 ** (float(prm[-1].detach()) / 20)
        _, hz = sosfreqz(sos, worN=2 * np.pi * f[sel] / fs)
        err = 20 * np.log10(np.abs(hz)) - target.numpy()
        return sos, float(np.median(np.abs(err))), float(np.max(np.abs(err)))
