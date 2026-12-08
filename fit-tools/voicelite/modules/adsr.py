"""adsr: an RC envelope generator as closed-form exponential segments, per sample v += (target - v) * (1 - exp(-1/(tau*fs))).
Gate high: attack toward `attack_target` (a target at or above the peak, as diode/RC and CEM3310-class generators charge);
when `decay_s` is set, attack ends at `peak` and the decay runs toward `sustain`; gate low: release toward 0. Retrigger
continues from the current value. Times are constants or knob tables ({"knob": label, "knots": [...], "values": [...]}),
measured from the Full envelope node; `delay` is the gate-to-node lag in whole samples. Velocity to level (Mono Voice QV1):
a PNP on the envelope capacitor holds it under its base + `vbe`, the base on the "Vel to level" pot between the velocity
CV (vel_volts * velocity, velocity 0..1) and a vel_volts rail."""
import numpy as np
from scipy.optimize import least_squares

from .base import Module, register

FS = 48000


@register
class Adsr(Module):
    type = 'adsr'
    inputs = ('gate', 'velocity')
    knobs = ('vel_to_level',)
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
    def render(gate, target, attack_s, release_s, start=0.0, clamp=np.inf):
        ka, kr = 1 - np.exp(-1 / (attack_s * FS)), 1 - np.exp(-1 / (release_s * FS))
        out = np.empty(len(gate))
        edges = np.flatnonzero(np.diff(gate)) + 1
        v = start
        for a, b in zip(np.concatenate([[0], edges]), np.concatenate([edges, [len(gate)]])):
            k = np.arange(1, b - a + 1)
            aim, keep = (target, 1 - ka) if gate[a] > 0 else (0.0, 1 - kr)
            out[a:b] = np.minimum(aim + (v - aim) * keep ** k, np.broadcast_to(clamp, out.shape)[a:b])
            v = out[b - 1]
        return out

    def clamp(self, velocity, pos):
        return self.p['vel_volts'] * (1 - pos * (1 - np.asarray(velocity, float))) + self.p['vbe']

    def forward_np(self, gate_volts, velocity=1.0, pos=0.5):
        g = (np.asarray(gate_volts) > self.p['threshold']).astype(float)
        d = self.p['delay']
        g = np.concatenate([np.zeros(d), g[:len(g) - d]])
        return self.render(g, self.p['attack_target'], self.p['attack_s'], self.p['release_s'], clamp=self.clamp(velocity, pos))

    def fit_velocity(self, cases):
        """vbe from renders at lower velocity: cases (gate volts, velocity, pot position, envelope node), least squares."""
        self.p.setdefault('vel_volts', 3.8)
        def resid(v):
            self.p['vbe'] = v[0]
            return np.concatenate([self.forward_np(g, vel, pos) - e for g, vel, pos, e in cases])
        self.p['vbe'] = float(least_squares(resid, [0.6]).x[0])

    def export(self):
        return {'type': self.type, 'params': dict(self.p), 'knobs': {'vel_to_level': 'Vel to level'}}

    def load(self, block):
        self.p = dict(block['params'])
