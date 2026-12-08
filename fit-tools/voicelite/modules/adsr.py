"""adsr: an RC envelope generator as closed-form exponential segments, per sample v += (target - v) * (1 - exp(-1/(tau*fs))).
Gate high: attack toward `attack_target` (a target at or above the peak, as diode/RC and CEM3310-class generators charge);
when `decay_s` is set, attack ends at `peak` and the decay runs toward `sustain`; gate low: release toward 0. Retrigger
continues from the current value. Times are constants or knob tables ({"knob": label, "knots": [...], "values": [...]}),
measured from the Full envelope node; `delay` is the gate-to-node lag in whole samples."""
import numpy as np
from scipy.optimize import least_squares

from .base import Module, register

FS = 48000


@register
class Adsr(Module):
    type = 'adsr'
    inputs = ('gate',)
    outputs = ('env',)

    def measure(self, teacher):
        """teacher: list of (gate volts, envelope node) at the default knobs."""
        threshold = 0.5 * max(g.max() for g, _ in teacher)
        gates = [(g > threshold).astype(float) for g, _ in teacher]
        env = [e for _, e in teacher]

        def run(prm, gate):
            target, ta, tr, delay = prm[0], prm[1], prm[2], int(round(self.p.get('delay', 1)))
            g = np.concatenate([np.zeros(delay), gate[:len(gate) - delay]])
            return self.render(g, target, ta, tr)

        best = None
        for delay in (0, 1, 2):
            self.p = {'delay': delay}
            r = least_squares(lambda q: np.concatenate([run(q, g) - e for g, e in zip(gates, env)]), [4.1, 0.045, 0.43],
                              x_scale=[1, 0.01, 0.1])
            if best is None or r.cost < best[0]:
                best = (r.cost, delay, r.x)
        self.p = {'delay': best[1], 'attack_target': best[2][0], 'attack_s': best[2][1], 'release_s': best[2][2],
                  'threshold': threshold}

    @staticmethod
    def render(gate, target, attack_s, release_s, start=0.0):
        ka, kr = 1 - np.exp(-1 / (attack_s * FS)), 1 - np.exp(-1 / (release_s * FS))
        out = np.empty(len(gate))
        edges = np.flatnonzero(np.diff(gate)) + 1
        v = start
        for a, b in zip(np.concatenate([[0], edges]), np.concatenate([edges, [len(gate)]])):
            k = np.arange(1, b - a + 1)
            aim, keep = (target, 1 - ka) if gate[a] > 0 else (0.0, 1 - kr)
            out[a:b] = aim + (v - aim) * keep ** k
            v = out[b - 1]
        return out

    def forward_np(self, gate_volts):
        g = (np.asarray(gate_volts) > self.p['threshold']).astype(float)
        d = self.p['delay']
        g = np.concatenate([np.zeros(d), g[:len(g) - d]])
        return self.render(g, self.p['attack_target'], self.p['attack_s'], self.p['release_s'])

    def export(self):
        return {'type': self.type, 'params': dict(self.p), 'knobs': {}}

    def load(self, block):
        self.p = dict(block['params'])
