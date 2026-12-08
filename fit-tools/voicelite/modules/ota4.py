"""ota4: four-pole OTA cascade low-pass (IR3109 / CEM3320 / SSM2040 class), the Huovilainen / Zavalishin 6.9 form.
Each stage is an OTA integrator fed tanh of its own input difference: dy/dt = wc * vs * tanh((u - c*y) / vs); resonance
feeds the fourth output back into the first stage. Per sample: the tanh of each stage as a gain t = tanh(d)/d at the last
sample's difference (mystran), the four TPT one-poles and the feedback loop solved together (Zavalishin 6.6).
TPT prewarped at the cutoff: the resonance sits at the cutoff, where the bilinear stage has the analog's magnitude and
phase; analog-matched stages move the loop phase (0.9 dB at the peak, -21 vs -38 dB against Full on a held-out saw).
`tpt4` is the loop both four-poles share (ladder4 takes its transistor form)."""
import math
import torch
from .base import Module, register, table

KNOB = [i / 10 for i in range(11)]
VOLT = [float(v) for v in range(-6, 7)]


@torch.jit.script
def tpt4(x: torch.Tensor, g: torch.Tensor, k: torch.Tensor, c1: torch.Tensor, vs: torch.Tensor, gh: float, ladder: bool,
         passes: int, s: torch.Tensor, d: torch.Tensor, sh: torch.Tensor):
    """Four TPT one-poles in a loop, x, g, k [B, N]; state s [B, 4], d [B, 5], sh [B]. Stage i: y_i = g*(a_i*y_{i-1} -
    b_i*y_i) + s_i, y_0 = x - k*hp(y_4), each tanh taken as the gain tanh(d)/d at last sample's argument d (mystran) and
    the loop solved in one step (Zavalishin 6.6). OTA: a_i = b_i/c_i = tanh of the stage's input difference, c = (c1, 1,
    1, 1). Transistor ladder (Huovilainen 2004): a tanh per node, a_i of y_{i-1} (a_1 of the input pair), b_i of y_i.
    hp is the feedback's TPT one-pole highpass (gh = tan(pi fh / fs); 0: DC-coupled). passes > 1 solves again with the gains
    at this sample's estimate (the secant fixed point iterated): a gain one sample late is wrong near Nyquist. Returns y4
    and the state."""
    c = torch.ones(4, dtype=x.dtype)
    if not ladder:
        c[0] = c1
    out = []
    for n in range(x.shape[1]):
        gn, kn, xn = g[:, n:n + 1], k[:, n], x[:, n]
        dn, y, y4 = d, s, xn
        for _ in range(passes):
            t = torch.where(dn.abs() < 1e-6, torch.ones_like(dn), torch.tanh(dn) / torch.where(dn.abs() < 1e-6, torch.ones_like(dn), dn))
            if ladder:
                ga, gb = gn * t[:, :4], gn * t[:, 1:]
            else:
                ga = gn * t[:, :4]
                gb = ga * c
            G, S = ga / (1 + gb), s / (1 + gb)
            A = G[:, 0] * G[:, 1] * G[:, 2] * G[:, 3]
            B = ((S[:, 0] * G[:, 1] + S[:, 1]) * G[:, 2] + S[:, 2]) * G[:, 3] + S[:, 3]
            alpha, beta = 1 / (1 + gh), -sh / (1 + gh)
            y4 = (A * (xn - kn * beta) + B) / (1 + kn * alpha * A)
            u1 = xn - kn * (alpha * y4 + beta)
            y1 = G[:, 0] * u1 + S[:, 0]
            y2 = G[:, 1] * y1 + S[:, 1]
            y3 = G[:, 2] * y2 + S[:, 2]
            y = torch.stack([y1, y2, y3, y4], 1)
            if ladder:
                dn = torch.stack([u1, y1, y2, y3, y4], 1) / vs
            else:
                dn = torch.cat([(torch.stack([u1, y1, y2, y3], 1) - c * y) / vs, d[:, 4:]], 1)
        s = 2 * y - s
        sh = 2 * (gh * y4 + sh) / (1 + gh) - sh
        d = dn
        out.append(y4)
    return torch.stack(out, 1), s, d, sh


@register
class Ota4(Module):
    type = 'ota4'
    inputs = ('in', 'cv')
    knobs = ('cutoff', 'resonance')
    outputs = ('out',)

    def __init__(self, spec=None, fs=48000):
        super().__init__(spec)
        self.fs = fs
        p = lambda v: torch.nn.Parameter(torch.tensor(v, dtype=torch.float64))
        self.kv = p([i - 5.0 for i in range(11)])      # cutoff knob as volts added to cv
        self.law = p([10.0 + v for v in VOLT])          # log2 Hz over knob volts + cv: the expo law with its curvature
        self.k = p([0.45 * i for i in range(11)])       # loop gain per resonance knob position
        self.vs = p(6.3)                                # stage saturation scale in volts
        self.gin = p(1.0)
        self.c1 = p(1.0)                                # first stage's own feedback weight
        self.gout = p(1.0)

    def coeffs(self, cv, cutoff, resonance):
        oct_ = table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv)
        fc = torch.clamp(2.0 ** oct_, 1.0, 0.45 * self.fs)
        return torch.tan(math.pi * fc / self.fs), table(KNOB, self.k, resonance)

    trained = ('k', 'vs', 'gin', 'c1', 'gout')
    osc_params = ('k', 'vs')

    def cutoff_hz(self, cv, cutoff):
        return float(torch.clamp(2.0 ** table(VOLT, self.law, table(KNOB, self.kv, cutoff) + cv), 1.0, 0.45 * self.fs))

    def on_grid(self, row):
        return any(abs(row['cut'] - k) < 1e-9 for k in KNOB) and float(row['cv']).is_integer()

    def measure(self, rows, f0):
        """Cutoff law and loop gain from the Full module's AC responses (rows: cv, cut, res, f, H[node][freq])"""
        import numpy as np
        H = lambda r: np.array([[complex(*z) for z in h] for h in r['H']]).T
        res0 = rows[0]['res']
        law = {r['cv']: np.log2(f0(np.array(r['f']), H(r))) for r in rows if r['cut'] == 0.5 and r['res'] == res0}
        lv = np.array([law[v] for v in VOLT])
        knob = {r['cut']: np.log2(f0(np.array(r['f']), H(r))) for r in rows if r['cv'] == 0 and r['res'] == res0}
        kv = [float(np.interp(knob[min(knob, key=lambda c: abs(c - k))], lv, VOLT)) for k in KNOB]
        with torch.no_grad():
            self.law.copy_(torch.tensor(lv)); self.kv.copy_(torch.tensor(kv))
        # loop gain per resonance position: the linear four-pole fitted to |H| at cv 0
        rr = sorted((r for r in rows if r['cv'] == 0 and r['cut'] == 0.5 and any(abs(r['res'] - k) < 1e-9 for k in KNOB)), key=lambda r: r['res'])
        fr = torch.tensor(rr[0]['f']); band = (fr > 20) & (fr < 20000)
        tgt = torch.tensor(np.array([np.log(abs(H(r)[:, 0])) for r in rr]))[:, band]
        wc = torch.tensor([f0(np.array(r['f']), H(r)) for r in rr])[:, None]
        k = torch.tensor([0.4 * i for i in range(len(rr))], dtype=torch.float64, requires_grad=True)
        gin = torch.tensor(1.0, dtype=torch.float64, requires_grad=True); c1 = torch.tensor(1.0, dtype=torch.float64, requires_grad=True)
        opt = torch.optim.Adam([k, gin, c1], lr=0.02)
        s = 1j * fr[band][None, :] / wc
        for _ in range(1500):
            G = 1 / (1 + s) ** 3 / (c1 + s)
            h = gin * G / (1 + k[:, None] * G)
            loss = ((torch.log(h.abs()) - tgt) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        with torch.no_grad():
            self.k.copy_(torch.tensor(np.interp(KNOB, [r['res'] for r in rr], k.detach().numpy())))
            self.gin.copy_(gin.detach()); self.c1.copy_(c1.detach())
        print('ota4 measure: k', [round(float(v), 3) for v in self.k], 'gin', float(gin), 'c1', float(c1), 'log-mag rms', float(loss) ** 0.5)

    def constrain(self):
        self.k.clamp_(min=0.0)

    def reset(self, inputs, knobs):
        b = inputs['in'].shape[0]
        k = table(KNOB, self.k, knobs['resonance'][:, 0])
        # DC operating point for the first input sample: every stage settled, y = u / c, no difference across the tanh
        x = self.gin * inputs['in'][:, 0]
        y4 = x / (self.c1 + k)
        y1 = (x - k * y4) / self.c1
        s = torch.stack([y1, y4, y4, y4], 1)
        return {'s': s, 'd': torch.zeros(b, 5, dtype=torch.float64), 'sh': torch.zeros(b, dtype=torch.float64)}

    def forward(self, inputs, knobs, state=None):
        state = state or self.reset(inputs, knobs)
        g, k = self.coeffs(inputs['cv'], knobs['cutoff'], knobs['resonance'])
        y4, s, d, sh = tpt4(self.gin * inputs['in'], g, k, self.c1, self.vs.abs() + 1e-3, 0.0, False, 1, state['s'], state['d'], state['sh'])
        return {'out': self.gout * y4}, {'s': s, 'd': d, 'sh': sh}

    def export(self):
        f = lambda t: [float(v) for v in t.detach().reshape(-1)]
        return {'type': self.type, 'knobs': {},
                'params': {'cutKnots': KNOB, 'kv': f(self.kv), 'lawKnots': VOLT, 'law': f(self.law), 'resKnots': KNOB, 'k': f(self.k), 'vs': float(self.vs.abs() + 1e-3),
                           'gin': float(self.gin), 'c1': float(self.c1), 'gout': float(self.gout)}}

    def load(self, block):
        p = block['params']
        with torch.no_grad():
            for name in ('kv', 'law', 'k', 'gin', 'c1', 'gout'):
                getattr(self, name).copy_(torch.tensor(p[name], dtype=torch.float64))
            self.vs.copy_(torch.tensor(p['vs'] - 1e-3, dtype=torch.float64))
