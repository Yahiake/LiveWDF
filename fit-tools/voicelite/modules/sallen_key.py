"""sallen-key: two-pole Sallen-Key low-pass with OTA controlled resistors and diode-limited resonance feedback (Korg MS-20
class), the TPT SKF of Zavalishin 5.8 / 6.3: c1' = wc*vs*tanh((in - v1)/vs) with v1 = c1 + fb, y' = wc*vs*tanh((v1 - y)/vs),
fb = r*y*(kl + kn*tanh(kn*r*y/vd)/(kn*r*y/vd)) (the gain stage whose diodes limit it). Per sample the tanh terms are gains at
the last sample's values (mystran) and the loop is solved in closed form."""
import math
import torch
from .base import Module, register, table
from .svf2 import gain, KNOB, VOLT


@register
class SallenKey(Module):
    type = 'sallen-key'
    inputs = ('in', 'cv')
    knobs = ('cutoff', 'resonance')
    outputs = ('out',)
    trained = ('r', 'kl', 'kn', 'vd', 'vs', 'gin')
    osc_params = ('r', 'vd')

    def __init__(self, spec=None, fs=48000):
        super().__init__(spec)
        self.fs = fs
        p = lambda v: torch.nn.Parameter(torch.tensor(v, dtype=torch.float64))
        self.kv = p([i - 5.0 for i in range(11)])
        self.law = p([10.0 + v for v in VOLT])
        self.r = p([i / 10 for i in range(11)])         # wiper fraction per resonance position
        self.kl = p(1.0)                                # feedback gain once the diodes conduct
        self.kn = p(1.5)                                # extra small-signal gain the diodes take away
        self.vd = p(0.6)
        self.vs = p(6.3)
        self.gin = p(1.0)

    def cutoff_hz(self, cv, cutoff):
        return float(torch.clamp(2.0 ** table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv), 1.0, 0.45 * self.fs))

    def on_grid(self, row):
        return any(abs(row['cut'] - k) < 1e-9 for k in KNOB) and float(row['cv']).is_integer()

    def coeffs(self, cv, cutoff, resonance):
        oct_ = table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv)
        fc = torch.clamp(2.0 ** oct_, 1.0, 0.45 * self.fs)
        return torch.tan(math.pi * fc / self.fs), table(KNOB, self.r, resonance)

    def measure(self, rows, f0):
        import numpy as np
        H = lambda r: np.array([[complex(*z) for z in h] for h in r['H']]).T
        res0 = rows[0]['res']
        law = {r['cv']: np.log2(f0(np.array(r['f']), H(r))) for r in rows if r['cut'] == 0.5 and r['res'] == res0}
        lv = np.array([law[v] for v in VOLT])
        knob = {r['cut']: np.log2(f0(np.array(r['f']), H(r))) for r in rows if r['cv'] == 0 and r['res'] == res0}
        kv = [float(np.interp(knob[min(knob, key=lambda c: abs(c - k))], lv, VOLT)) for k in KNOB]
        rr = sorted((r for r in rows if r['cv'] == 0 and r['cut'] == 0.5 and any(abs(r['res'] - k) < 1e-9 for k in KNOB)), key=lambda r: r['res'])
        fr = torch.tensor(rr[0]['f']); band = (fr > 20) & (fr < 20000)
        tgt = torch.tensor(np.array([np.log(abs(H(r)[:, 0])) for r in rr]))[:, band]
        wc = torch.tensor([f0(np.array(r['f']), H(r)) for r in rr])[:, None]
        K = torch.tensor([0.25 * i for i in range(len(rr))], dtype=torch.float64, requires_grad=True)
        gin = torch.tensor(1.0, dtype=torch.float64, requires_grad=True)
        opt = torch.optim.Adam([K, gin], lr=0.02)
        s = 1j * fr[band][None, :] / wc
        for _ in range(1500):
            h = gin / ((1 + s) ** 2 - K[:, None] * s)      # Sallen-Key with feedback K into the first capacitor
            loss = ((torch.log(h.abs()) - tgt) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        # |H| cannot tell K from 4 - K, and past the onset the AC response is formal: fold to K <= 2 and take the rows
        # below the onset, where K is linear in the wiper, to extend the table
        pk = np.array([abs(H(r)[:, 0]).max() / abs(H(r)[0, 0]) for r in rr]); pos = np.array([r['res'] for r in rr])
        d = np.where(pk > 1.0001, np.sqrt(2 - 2 * np.sqrt(np.clip(1 - 1 / pk ** 2, 0, 1))), 1.6)   # 2-pole peak = 1/(d sqrt(1 - d^2/4))
        Kf = np.where(pk > 1.0001, 2 - d, K.detach().numpy().clip(max=2))
        top = int(np.argmax(pk))   # the last row below the onset has the highest peak
        a, b = np.polyfit(pos[top - 3:top + 1], Kf[top - 3:top + 1], 1)
        Kk = np.where(np.array(KNOB) <= pos[top] + 1e-9, np.interp(KNOB, pos, Kf), a * np.array(KNOB) + b)
        with torch.no_grad():
            self.law.copy_(torch.tensor(lv)); self.kv.copy_(torch.tensor(kv)); self.gin.copy_(gin.detach())
            self.r.copy_(torch.tensor(Kk) / (self.kl + self.kn))
        print('sallen-key measure: K', [round(float(v), 3) for v in Kk], 'gin', float(gin), 'log-mag rms', float(loss) ** 0.5, flush=True)

    def constrain(self):
        self.r.clamp_(min=0.0); self.vd.clamp_(min=0.05); self.vs.clamp_(min=0.5)

    def reset(self, inputs, knobs):
        x = self.gin * inputs['in'][:, 0]
        z = torch.zeros_like(x)
        return {'s': torch.stack([z, x], 1), 'prev': torch.stack([z, z, z], 1)}   # y = x, c1 = 0 (v1 = fb), no differences

    def forward(self, inputs, knobs, state=None):
        x = self.gin * inputs['in']
        state = state or self.reset(inputs, knobs)
        s1, s2 = state['s'][:, 0], state['s'][:, 1]
        d1, d2, yp = state['prev'][:, 0], state['prev'][:, 1], state['prev'][:, 2]
        g, r = self.coeffs(inputs['cv'], knobs['cutoff'], knobs['resonance'])
        out = []
        for n in range(x.shape[1]):
            g1, g2, rn = g[:, n] * gain(d1), g[:, n] * gain(d2), r[:, n]
            kf = rn * (self.kl + self.kn * gain(self.kn * rn * yp / self.vd))
            y = (g2 * (g1 * x[:, n] + s1) + s2 * (1 + g1)) / ((1 + g1) * (1 + g2) - g2 * kf)
            v1 = (g1 * x[:, n] + s1 + kf * y) / (1 + g1)
            c1 = v1 - kf * y
            s1, s2 = 2 * c1 - s1, 2 * y - s2
            d1, d2, yp = (x[:, n] - v1) / self.vs, (v1 - y) / self.vs, y
            out.append(y)
        return {'out': torch.stack(out, 1)}, {'s': torch.stack([s1, s2], 1), 'prev': torch.stack([d1, d2, yp], 1)}

    def export(self):
        f = lambda t: [float(v) for v in t.detach().reshape(-1)]
        return {'type': self.type, 'knobs': {},
                'params': {'cutKnots': KNOB, 'kv': f(self.kv), 'lawKnots': VOLT, 'law': f(self.law), 'resKnots': KNOB, 'r': f(self.r),
                           'kl': float(self.kl), 'kn': float(self.kn), 'vd': float(self.vd), 'vs': float(self.vs), 'gin': float(self.gin)}}

    def load(self, block):
        p = block['params']
        with torch.no_grad():
            for name in ('kv', 'law', 'r', 'kl', 'kn', 'vd', 'vs', 'gin'):
                getattr(self, name).copy_(torch.tensor(p[name], dtype=torch.float64))
