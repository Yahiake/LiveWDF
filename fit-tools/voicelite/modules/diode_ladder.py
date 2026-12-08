"""diode-ladder: TB-303 class diode ladder (Zavalishin 5.10: four COUPLED one-poles, the bottom capacitor smaller), as a
nodal network: rung voltages v1..v4 on capacitors c = (c1, 1, 1, 1), diode-pair branches between adjacent rungs and from the
top rung to AC ground, each a conductance wc * tanh(d)/d at the last sample's difference (mystran), and the input pair
injecting tanh(u/vin) into the bottom rung, u = in - k * hp(v4) with a one-pole high-pass in the feedback (the 303's
coupling capacitors). Per sample the rung capacitors are TPT integrators, the tridiagonal system is solved twice (Thomas)
and the feedback loop in closed form; the output is gout * v4 through the output coupling high-pass."""
import math
import torch
from .base import Module, register, table
from .svf2 import gain, KNOB, VOLT


def thomas(lo, di, up, rhs):
    """tridiagonal solve, batched: lo/up [B, 3], di/rhs [B, 4]"""
    c, d = [None] * 4, [None] * 4
    c[0], d[0] = up[:, 0] / di[:, 0], rhs[:, 0] / di[:, 0]
    for i in range(1, 4):
        m = di[:, i] - lo[:, i - 1] * c[i - 1]
        c[i] = up[:, i] / m if i < 3 else None
        d[i] = (rhs[:, i] - lo[:, i - 1] * d[i - 1]) / m
    x = [None] * 4
    x[3] = d[3]
    for i in (2, 1, 0):
        x[i] = d[i] - c[i] * x[i + 1]
    return torch.stack(x, 1)


@register
class DiodeLadder(Module):
    type = 'diode-ladder'
    inputs = ('in', 'cv')
    knobs = ('cutoff', 'resonance')
    outputs = ('out',)
    trained = ('k', 'vin', 'vs', 'gin', 'gout', 'c1', 'fbhp')
    osc_params = ('k', 'vs')

    def __init__(self, spec=None, fs=48000):
        super().__init__(spec)
        self.fs = fs
        p = lambda v: torch.nn.Parameter(torch.tensor(v, dtype=torch.float64))
        self.kv = p([i - 5.0 for i in range(11)])
        self.law = p([10.0 + v for v in VOLT])          # log2 of the branch corner wc / 2 pi in Hz
        self.k = p([1.5 * i for i in range(11)])
        self.c1 = p(0.545)                              # bottom capacitor over the others (.018 / .033)
        self.vin = p(0.05)                              # input pair saturation, volts at the module input over gin
        self.vs = p(0.05)                               # diode branch saturation scale
        self.gin = p(0.01)                              # module input to the input pair (220k / 2.2k divider)
        self.gout = p(50.0)
        self.fbhp = p(16.0)                             # feedback high-pass corner, Hz
        self.outhp = 16.0                               # output coupling high-pass corner, Hz (C27/C25 with R113/R114)

    def cutoff_hz(self, cv, cutoff):
        return float(torch.clamp(2.0 ** table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv), 1.0, 0.45 * self.fs))

    def on_grid(self, row):
        return any(abs(row['cut'] - k) < 1e-9 for k in KNOB) and float(row['cv']).is_integer()

    def coeffs(self, cv, cutoff, resonance):
        oct_ = table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv)
        fc = torch.clamp(2.0 ** oct_, 1.0, 0.45 * self.fs)
        return torch.tan(math.pi * fc / self.fs), table(KNOB, self.k, resonance)

    def response(self, f, fc, k):
        """linear analog response at frequencies f (Hz) for branch corner fc and loop gain k: out / in"""
        s = 1j * 2 * math.pi * f[:, None] / (2 * math.pi * fc[None, :])
        one = torch.ones_like(s)
        c = [self.c1 * one, one, one, one]
        # nodal matrix Y = s*C + G (G: path graph plus the top leak), input current at node 1
        Y = torch.zeros(*s.shape, 4, 4, dtype=torch.complex128)
        for i in range(4):
            Y[..., i, i] = s * c[i] + (1 if i == 0 else 2)
            if i < 3:
                Y[..., i, i + 1] = -1; Y[..., i + 1, i] = -1
        Y[..., 0, 0] = s * c[0] + 1
        b = torch.zeros(*s.shape, 4, dtype=torch.complex128); b[..., 0] = 1
        v4 = torch.linalg.solve(Y, b)[..., 3]
        hp = lambda fh: (1j * f[:, None] / fh) / (1 + 1j * f[:, None] / fh)
        loop = v4 * hp(self.fbhp)
        return self.gin * self.gout * v4 * hp(self.outhp) / (1 + k[None, :] * loop)

    def measure(self, rows, f0):
        """Cutoff law (phase 180 deg past DC, the same measure as the Full module's F0) and loop gain from the AC grid."""
        import numpy as np
        H = lambda r: np.array([[complex(*z) for z in h] for h in r['H']]).T
        res0 = rows[0]['res']
        rr = sorted((r for r in rows if r['cv'] == 0 and r['cut'] == 0.5 and any(abs(r['res'] - k) < 1e-9 for k in KNOB)), key=lambda r: r['res'])
        fr = torch.tensor(rr[0]['f']); band = (fr > 30) & (fr < 20000)
        tgt = torch.tensor(np.array([np.log(abs(H(r)[:, 0])) for r in rr]))[:, band]
        lf = torch.tensor(math.log(1000.0), dtype=torch.float64, requires_grad=True)
        K = torch.tensor([1.0 * i for i in range(len(rr))], dtype=torch.float64, requires_grad=True)
        lg = torch.tensor(math.log(0.5), dtype=torch.float64, requires_grad=True)
        opt = torch.optim.Adam([lf, K, lg, self.c1, self.fbhp], lr=0.02)
        for _ in range(800):
            h = self.response(fr[band], lf.exp().repeat(len(rr)), K).T * lg.exp() / (self.gin * self.gout)
            loss = ((torch.log(h.abs()) - tgt) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        with torch.no_grad():
            ratio = float(lf.exp()) / f0(np.array(rr[[r['res'] for r in rr].index(min((r['res'] for r in rr), key=lambda x: abs(x - res0)))]['f']),
                                         H(rr[[r['res'] for r in rr].index(min((r['res'] for r in rr), key=lambda x: abs(x - res0)))]))
            law = {r['cv']: np.log2(f0(np.array(r['f']), H(r)) * ratio) for r in rows if r['cut'] == 0.5 and r['res'] == res0}
            lv = np.array([law[v] for v in VOLT])
            ok = np.isfinite(lv)   # past Nyquist the resonance is not measurable: continue at the last octave per volt
            lv = np.where(ok, lv, np.interp(VOLT, np.array(VOLT)[ok], lv[ok]) + np.clip(np.array(VOLT) - np.array(VOLT)[ok].max(), 0, None))
            knob = {r['cut']: np.log2(f0(np.array(r['f']), H(r)) * ratio) for r in rows if r['cv'] == 0 and r['res'] == res0}
            knob = {c: v for c, v in knob.items() if np.isfinite(v)}
            kv = [float(np.interp(knob[min(knob, key=lambda c: abs(c - k))], lv, VOLT)) for k in KNOB]
            self.law.copy_(torch.tensor(lv)); self.kv.copy_(torch.tensor(kv))
            self.k.copy_(torch.tensor(np.interp(KNOB, [r['res'] for r in rr], K.detach().numpy())))
            self.gout.copy_(lg.exp() / self.gin)
        print('diode-ladder measure: k', [round(float(v), 3) for v in self.k], 'c1', float(self.c1), 'fbhp', float(self.fbhp),
              'corner/F0', ratio, 'log-mag rms', float(loss) ** 0.5, flush=True)

    def constrain(self):
        self.k.clamp_(min=0.0); self.c1.clamp_(min=0.1); self.vin.clamp_(min=1e-3); self.vs.clamp_(min=1e-3); self.fbhp.clamp_(1.0, 500.0)

    def reset(self, inputs, knobs):
        b = inputs['in'].shape[0]
        z = torch.zeros(b, 4, dtype=torch.float64)
        return {'s': z, 'd': torch.zeros(b, 5, dtype=torch.float64), 'hp': torch.zeros(b, 2, dtype=torch.float64), 'u': torch.zeros(b, dtype=torch.float64)}

    def forward(self, inputs, knobs, state=None):
        x = self.gin * inputs['in']
        state = state or self.reset(inputs, knobs)
        s, d, hps, up = state['s'], state['d'], state['hp'], state['u']
        g, k = self.coeffs(inputs['cv'], knobs['cutoff'], knobs['resonance'])
        gf = math.tan(math.pi * 1.0 / self.fs) * self.fbhp
        go = math.tan(math.pi * self.outhp / self.fs)
        c = torch.stack([self.c1 * torch.ones_like(s[:, 0])] + [torch.ones_like(s[:, 0])] * 3, 1)
        out = []
        for n in range(x.shape[1]):
            t = gain(d)                                   # branches 1-2, 2-3, 3-4, 4-top and the input pair
            w = g[:, n, None] * t[:, :4]                  # branch conductances (TPT-scaled)
            di = c + torch.stack([w[:, 0], w[:, 0] + w[:, 1], w[:, 1] + w[:, 2], w[:, 2] + w[:, 3]], 1)
            lo = -w[:, :3]
            # v = M^-1 (c*s + e*iin), iin = g*t_in*u, u = x - k*(a*v4 + b)  (feedback high-pass in TPT form)
            p = thomas(lo, di, lo, c * s)
            e = torch.zeros_like(s); e[:, 0] = g[:, n] * t[:, 4]
            qv = thomas(lo, di, lo, e)
            a_hp = 1 / (1 + gf)                           # hp = (v4 - lp_state) / (1 + gf)
            b_hp = -hps[:, 0] / (1 + gf)
            v4 = (p[:, 3] + qv[:, 3] * (x[:, n] - k[:, n] * b_hp)) / (1 + qv[:, 3] * k[:, n] * a_hp)
            fb = a_hp * v4 + b_hp
            u = x[:, n] - k[:, n] * fb
            v = p + qv * u[:, None]
            s = 2 * v - s
            lpf = gf * fb + hps[:, 0]; hp0 = 2 * lpf - hps[:, 0]                 # feedback high-pass state update
            yo = (v[:, 3] - hps[:, 1]) / (1 + go); lpo = go * yo + hps[:, 1]; hp1 = 2 * lpo - hps[:, 1]
            hps = torch.stack([hp0, hp1], 1)
            d = torch.stack([(v[:, 0] - v[:, 1]) / self.vs, (v[:, 1] - v[:, 2]) / self.vs, (v[:, 2] - v[:, 3]) / self.vs,
                             v[:, 3] / self.vs, u / self.vin], 1)
            out.append(self.gout * yo)
        return {'out': torch.stack(out, 1)}, {'s': s, 'd': d, 'hp': hps, 'u': u}

    def export(self):
        f = lambda t: [float(v) for v in t.detach().reshape(-1)]
        return {'type': self.type, 'knobs': {},
                'params': {'cutKnots': KNOB, 'kv': f(self.kv), 'lawKnots': VOLT, 'law': f(self.law), 'resKnots': KNOB, 'k': f(self.k),
                           'c1': float(self.c1), 'vin': float(self.vin), 'vs': float(self.vs), 'gin': float(self.gin),
                           'gout': float(self.gout), 'fbhp': float(self.fbhp), 'outhp': self.outhp}}

    def load(self, block):
        p = block['params']
        with torch.no_grad():
            for name in ('kv', 'law', 'k', 'c1', 'vin', 'vs', 'gin', 'gout', 'fbhp'):
                getattr(self, name).copy_(torch.tensor(p[name], dtype=torch.float64))
