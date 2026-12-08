"""svf2: two-pole state-variable filter (Oberheim SEM class), the TPT SVF of Zavalishin ch. 4 with the OTA tanh at each
integrator input (Lazzarini/Timoney 2021) and the SEM's diode-limited band-pass damping: hp = -(a*in + lp + D(bp)),
D(bp) = d*bp + cd*(bp - vd*tanh(bp/vd)). Per sample the tanh terms and D are gains at the last sample's values (mystran)
and the linear loop is solved in closed form; low-pass, band-pass and high-pass out in volts."""
import math
import torch
from .base import Module, register, table

KNOB = [i / 10 for i in range(11)]
VOLT = [float(v) for v in range(-6, 7)]


def gain(v):
    """tanh(v)/v, 1 at 0"""
    small = v.abs() < 1e-6
    return torch.where(small, torch.ones_like(v), torch.tanh(v) / torch.where(small, torch.ones_like(v), v))


@register
class Svf2(Module):
    type = 'svf2'
    inputs = ('in', 'cv')
    knobs = ('cutoff', 'resonance')
    outputs = ('out', 'bp', 'hp')
    trained = ('d', 'a', 'vs', 'cd', 'vd')

    def __init__(self, spec=None, fs=48000):
        super().__init__(spec)
        self.fs = fs
        p = lambda v: torch.nn.Parameter(torch.tensor(v, dtype=torch.float64))
        self.kv = p([i - 5.0 for i in range(11)])      # cutoff knob as volts added to cv
        self.law = p([10.0 + v for v in VOLT])          # log2 Hz over knob volts + cv
        self.d = p([2.0 - 0.2 * i for i in range(11)])  # linear damping per resonance position (1/Q)
        self.a = p(0.4545)                              # input gain into the summer
        self.vs = p(23.0)                               # integrator (OTA) saturation scale in volts
        self.cd = p(0.3)                                # diode damping path: slope above the knee
        self.vd = p(3.0)                                # and its knee in band-pass volts

    def cutoff_hz(self, cv, cutoff):
        return float(torch.clamp(2.0 ** table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv), 1.0, 0.45 * self.fs))

    def on_grid(self, row):
        return any(abs(row['cut'] - k) < 1e-9 for k in KNOB) and float(row['cv']).is_integer()

    def coeffs(self, cv, cutoff, resonance):
        oct_ = table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv)
        fc = torch.clamp(2.0 ** oct_, 1.0, 0.45 * self.fs)
        return torch.tan(math.pi * fc / self.fs), table(KNOB, self.d, resonance)

    def measure(self, rows, f0):
        """Cutoff law and linear damping from the Full module's AC responses (rows: cv, cut, res, f, H[node][freq])"""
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
        peak = np.array([abs(H(r)[:, 0]).max() / abs(H(r)[0, 0]) for r in rr])
        d0 = np.where(peak > 1.0001, np.sqrt(2 - 2 * np.sqrt(np.clip(1 - 1 / peak ** 2, 0, 1))), 1.6)   # 2-pole LP: peak = 1/(d sqrt(1 - d^2/4))
        ld = torch.tensor(np.log(d0), dtype=torch.float64, requires_grad=True)
        a = torch.tensor(0.45, dtype=torch.float64, requires_grad=True)
        opt = torch.optim.Adam([ld, a], lr=0.02)
        s = 1j * fr[band][None, :] / wc
        for _ in range(1500):
            d = ld.exp()
            h = a / (s * s + d[:, None] * s + 1)
            loss = ((torch.log(h.abs()) - tgt) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        with torch.no_grad():
            self.law.copy_(torch.tensor(lv)); self.kv.copy_(torch.tensor(kv))
            self.d.copy_(torch.tensor(np.interp(KNOB, [r['res'] for r in rr], d.detach().numpy()))); self.a.copy_(a.detach())
        print('svf2 measure: d', [round(float(v), 4) for v in self.d], 'a', float(a), 'log-mag rms', float(loss) ** 0.5)

    def constrain(self):
        self.d.clamp_(min=0.0); self.cd.clamp_(min=0.0); self.vd.clamp_(min=0.05); self.vs.clamp_(min=0.5)

    def reset(self, inputs, knobs):
        lp = -self.a * inputs['in'][:, 0]
        z = torch.zeros_like(lp)
        return {'s': torch.stack([z, lp], 1), 'prev': torch.stack([z, z], 1)}

    def forward(self, inputs, knobs, state=None):
        x = inputs['in']
        state = state or self.reset(inputs, knobs)
        s1, s2 = state['s'][:, 0], state['s'][:, 1]
        hp_, bp_ = state['prev'][:, 0], state['prev'][:, 1]
        g, d = self.coeffs(inputs['cv'], knobs['cutoff'], knobs['resonance'])
        lps, bps, hps = [], [], []
        for n in range(x.shape[1]):
            g1, g2 = g[:, n] * gain(hp_ / self.vs), g[:, n] * gain(bp_ / self.vs)
            D = d[:, n] + self.cd * (1 - gain(bp_ / self.vd))
            hp = -(self.a * x[:, n] + s2 + (g2 + D) * s1) / (1 + g1 * (g2 + D))
            bp = g1 * hp + s1
            lp = g2 * bp + s2
            s1, s2 = 2 * bp - s1, 2 * lp - s2
            hp_, bp_ = hp, bp
            lps.append(lp); bps.append(bp); hps.append(hp)
        st = lambda v: torch.stack(v, 1)
        return {'out': st(lps), 'bp': st(bps), 'hp': st(hps)}, {'s': torch.stack([s1, s2], 1), 'prev': torch.stack([hp_, bp_], 1)}

    def export(self):
        f = lambda t: [float(v) for v in t.detach().reshape(-1)]
        return {'type': self.type, 'knobs': {},
                'params': {'cutKnots': KNOB, 'kv': f(self.kv), 'lawKnots': VOLT, 'law': f(self.law), 'resKnots': KNOB, 'd': f(self.d),
                           'a': float(self.a), 'vs': float(self.vs), 'cd': float(self.cd), 'vd': float(self.vd)}}

    def load(self, block):
        p = block['params']
        with torch.no_grad():
            for name in ('kv', 'law', 'd', 'a', 'vs', 'cd', 'vd'):
                getattr(self, name).copy_(torch.tensor(p[name], dtype=torch.float64))
