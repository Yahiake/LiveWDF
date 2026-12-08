"""saw-vco: a sawtooth core (falling ramp, fast reset) from a phase accumulator.

Pitch law, ramp and reset are measured on the Full VCO's own output node, folded over its measured period (equivalent-time
sampling gives the continuous waveform at ~0.1 us). Per period, with phase p in [0, 1) from the reset start:
  v = vb + dl*(1 - p) + ax*exp(-p/c)                              (ramp with its measured curvature)
and during the reset the jump J follows the measured shape H (0 -> 1 over `reset_us`). The rendered sample is the naive
waveform plus J times a residual table scattered at the fractional reset time: the table is the measured reset convolved with
a minimum-phase band-limited step (Brandt) minus the ideal step, shifted by the step's mean delay so the residual has no DC
and the reset lands at its measured time (its integral corrects the ramp's slope change at the reset); the oscillator runs `lead` samples ahead of its output to place that shift.
(The 2-point polyBLEP the prior-art file names rolls the top harmonics off by up to 5 dB at 20 kHz; the table carries the
step's band-limiting too, at the same scatter cost.) Pitch, ramp and reset parameters are smooth functions of the pitch
volts: a cents table on the fitted notes (linear in between) and quadratics."""
import numpy as np
import torch

from .base import Module, register

FS = 48000


def minblep(taps=48, oversample=64, cutoff=0.93, beta=10.0):
    n = taps * oversample
    x = (np.arange(n) - (n - 1) / 2) / oversample
    imp = cutoff * np.sinc(cutoff * x) * np.kaiser(n, beta)
    size = 1 << int(np.ceil(np.log2(n * 8)))
    cep = np.fft.ifft(np.log(np.abs(np.fft.fft(imp, size)) + 1e-300)).real
    w = np.zeros(size)
    w[0], w[1:size // 2], w[size // 2] = 1, 2, 1
    mp = np.fft.ifft(np.exp(np.fft.fft(cep * w))).real[:n]
    step = np.cumsum(mp)
    return step / step[-1]


def fold(v):
    """Period (s) and phase of every sample from the rising mean crossings of a steady oscillator node."""
    x = v - v.mean()
    i = np.where((x[:-1] < 0) & (x[1:] >= 0))[0]
    tc = i + x[i] / (x[i] - x[i + 1])
    slope, icept = np.polyfit(np.arange(len(tc)), tc, 1)
    return slope / FS, ((np.arange(len(v)) - icept) / slope) % 1


@register
class SawVco(Module):
    type = 'saw-vco'
    inputs = ('pitch',)
    outputs = ('saw',)
    TAPS, OS, KNOTS = 48, 64, 24

    def measure(self, teacher):
        """teacher: list of (pitch volts, vco node samples at constant pitch)."""
        torch.set_default_dtype(torch.float64)
        rows = []
        for volts, v in teacher:
            period, phase = fold(v)
            o = np.argsort(phase)
            p, vv = phase[o], v[o]
            jump = np.argmax(vv)  # top of the reset
            tt = ((p - p[jump]) % 1) * period
            keep = (tt < 30e-6) | (tt > period - 30e-6) | (np.arange(len(tt)) % 25 == 0)
            mid = (vv.max() + vv.min()) / 2
            near = (tt > period - 20e-6)
            cross = tt[near][np.argmin(np.abs(vv[near] - mid))] - period
            rows.append(dict(volts=volts, period=period, tau=torch.tensor(((tt + 4.5e-6 - cross) % period)[keep]),
                             v=torch.tensor(vv[keep]), lo=vv.min(), hi=vv.max()))
        n = len(rows)
        prm = {'ts': torch.zeros(n), 'vb': torch.tensor([r['lo'] for r in rows]) - 0.07,
               'dl': torch.tensor([r['hi'] - r['lo'] for r in rows]) - 0.2, 'ax': torch.full((n,), 0.28),
               'lc': torch.full((n,), np.log(0.68))}
        for t in prm.values():
            t.requires_grad_(True)
        hraw = torch.zeros(self.KNOTS, requires_grad=True)
        dur = 9.5e-6

        def shape():
            return torch.cat([torch.zeros(1), torch.cumsum(torch.softmax(hraw, 0), 0)])

        def model(i, r):
            x = (r['tau'] - prm['ts'][i] * 1e-6) % r['period']
            p = x / r['period']
            c = torch.exp(prm['lc'][i])
            naive = prm['vb'][i] + prm['dl'][i] * (1 - p) + prm['ax'][i] * torch.exp(-p / c)
            jump = prm['dl'][i] + prm['ax'][i] * (1 - torch.exp(-1 / c))
            u = torch.clamp(x / dur * self.KNOTS, 0, self.KNOTS - 1e-9)
            k = u.floor().long()
            h = shape()
            h = h[k] * (1 - (u - k)) + h[k + 1] * (u - k)
            return naive + torch.where(x < dur, jump * (h - 1), torch.zeros_like(x))

        opt = torch.optim.Adam(list(prm.values()) + [hraw], lr=2e-2)
        for it in range(1200):
            opt.zero_grad()
            loss = sum(((model(i, r) - r['v']) ** 2).mean() for i, r in enumerate(rows)) / n
            loss.backward()
            opt.step()
        self.residual_rms = [float(((model(i, r) - r['v']) ** 2).mean().sqrt()) for i, r in enumerate(rows)]
        volts = np.array([r['volts'] for r in rows])
        lf = np.log2(1 / np.array([r['period'] for r in rows]))
        self.p = {'volts': volts.tolist()}
        a = np.polyfit(volts, lf, 1)
        self.p['log2_hz'] = a.tolist()
        self.p['cents'] = (1200 * (lf - np.polyval(a, volts))).tolist()
        for name in ('vb', 'dl', 'ax', 'lc'):
            self.p[name] = np.polyfit(volts, prm[name].detach().numpy(), 2).tolist()
        self.p['reset_us'] = dur * 1e6
        self.p['shape'] = shape().detach().numpy().tolist()
        self.p['measured'] = {k: prm[k].detach().numpy().tolist() for k in prm}
        self.build_table()

    def build_table(self):
        """Residual of the band-limited measured reset against the ideal step, TAPS x (OS + 1), from -lead samples."""
        step = minblep(self.TAPS, self.OS)
        delay = np.sum(1 - step) / self.OS
        self.lead = int(np.ceil(delay))
        h = np.diff(np.interp(np.arange(0, self.p['reset_us'] * 1e-6 * FS * self.OS + 1) / (self.p['reset_us'] * 1e-6 * FS * self.OS),
                              np.linspace(0, 1, len(self.p['shape'])), self.p['shape']))
        shaped = np.convolve(step, h)[:len(step)]
        shaped = np.concatenate([shaped, np.ones(len(h))])
        grid = np.arange(-self.lead * self.OS, (self.TAPS - self.lead) * self.OS + 1) / self.OS
        bl = np.interp(grid + delay, np.arange(len(shaped)) / self.OS, shaped, left=0., right=1.)
        # the band-limited step and its integral are smooth, so they interpolate; the ideal step is subtracted exactly
        self.table = bl  # at x = grid, x = sample time - reset time
        self.ramp = (np.cumsum(bl) - bl / 2 - bl[0] / 2) / self.OS  # integral from the table start
        self.p['lead'] = self.lead
        self.p['table'] = bl.tolist()
        self.p['ramp_table'] = self.ramp.tolist()
        self.p['table_os'] = self.OS

    def law(self, volts):
        v = np.asarray(volts, float)
        cents = np.interp(v, self.p['volts'], self.p['cents'])
        hz = 2 ** (np.polyval(self.p['log2_hz'], v) + cents / 1200)
        return hz, {k: np.polyval(self.p[k], v) for k in ('vb', 'dl', 'ax', 'lc')}

    def render(self, pitch, phase0=0.0, reset_volts=None):
        """pitch: [N] volts. Per-sample accumulator semantics of the player: at output sample n the core advances to
        time n + lead with pitch[n]; returns the saw [N]."""
        hz, q = self.law(pitch)
        n, lead, os = len(pitch), self.lead, self.OS
        inc = hz / FS
        c = np.exp(q['lc'])
        acc = phase0 + np.cumsum(inc)                 # phase at time n + lead, unwrapped
        wraps = np.floor(acc).astype(np.int64)
        p = acc - wraps
        naive = q['vb'] + q['dl'] * (1 - p) + q['ax'] * np.exp(-p / c)
        out = np.zeros(n + self.TAPS + lead + 2)
        out[lead:lead + n] = naive                    # naive value for time n + lead lands at output n + lead
        if reset_volts is None:
            out[:lead] = naive[0]
        else:  # the player's reset: the ring holds the first naive value at the reset pitch
            hz0, q0 = self.law(reset_volts)
            p0 = phase0 + hz0 / FS
            out[:lead] = q0['vb'] + q0['dl'] * (1 - p0) + q0['ax'] * np.exp(-p0 / np.exp(q0['lc']))
        steps = np.where(np.diff(np.concatenate([[np.floor(phase0)], wraps])) > 0)[0]
        for s in steps:
            frac = p[s] / inc[s]                      # reset happened frac samples before time s + lead
            te = s + lead - frac
            jump = q['dl'][s] + q['ax'][s] * (1 - np.exp(-1 / c[s]))
            m0 = int(np.ceil(te - lead))
            x = np.arange(m0, m0 + self.TAPS) - te
            grid = np.arange(-lead * os, (self.TAPS - lead) * os + 1) / os
            kink = -q['ax'][s] / c[s] * (1 - np.exp(-1 / c[s])) * inc[s]
            out[m0:m0 + self.TAPS] += (jump * (np.interp(x, grid, self.table) - (x >= 0))
                                       + kink * (np.interp(x, grid, self.ramp) - np.maximum(x, 0)))
        return out[:n]

    def export(self):
        return {'type': self.type, 'params': {k: v for k, v in self.p.items() if k != 'measured'}, 'knobs': {}, 'lag': self.lead}

    def load(self, block):
        self.p = dict(block['params'])
        self.build_table()
