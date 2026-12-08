"""vca: an OTA/transistor VCA with its coupling network. The signal input passes the input coupling highpass (`in_tau_s`),
then out = rest + gain(cv) * limit * tanh(x / limit) + bleed(cv), and the output coupling highpass (`out_tau_s`) gives the
module output. gain and bleed are tables over the control volts, least-squares fitted on the Full VCA node with the Full
filter and envelope nodes as inputs; both coupling time constants are the circuit's RC products."""
import numpy as np

from .base import Module, register

FS = 48000
KNOTS = [0., .3, .45, .55, .6, .65, .7, .8, 1., 1.3, 1.7, 2.2, 2.8, 3.4, 3.9, 4.2]


def hat(x, knots):
    k = np.asarray(knots)
    x = np.clip(x, k[0], k[-1])
    i = np.clip(np.searchsorted(k, x, side='right'), 1, len(k) - 1)
    w = (x - k[i - 1]) / (k[i] - k[i - 1])
    m = np.zeros((len(x), len(k)))
    m[np.arange(len(x)), i - 1] = 1 - w
    m[np.arange(len(x)), i] += w
    return m


def highpass(x, tau, start):
    """Bilinear one-pole highpass with its capacitor charged to `start` (the input's DC at reset)."""
    a = 1 / (1 + 2 * tau * FS)
    from scipy.signal import lfilter
    b0 = 1 - a
    y, _ = lfilter([b0, -b0], [1, -(1 - 2 * a)], x - start, zi=[0.0])
    return y


@register
class Vca(Module):
    type = 'vca'
    inputs = ('in', 'cv')
    outputs = ('out',)

    def measure(self, teacher, in_tau_s=1.0022, out_tau_s=1.0, limit_grid=(0.5, 1, 2, 4, 8, 1e9)):
        """teacher: list of (in node, cv node, VCA node before the output coupling), sampled from steady windows."""
        best = None
        for limit in limit_grid:
            rows, rhs = [], []
            for x, cv, y in teacher:
                h = highpass(x, in_tau_s, x[:4800].mean())
                s = limit * np.tanh(h / limit) if limit < 1e8 else h
                b = hat(cv, KNOTS)
                rows.append(np.hstack([b * s[:, None], b, np.ones((len(x), 1))]))
                rhs.append(y)
            a, r = np.vstack(rows), np.concatenate(rhs)
            coef = np.linalg.lstsq(a, r, rcond=None)[0]
            err = np.sqrt(np.mean((a @ coef - r) ** 2))
            if best is None or err < best[0]:
                best = (err, limit, coef)
        err, limit, coef = best
        n = len(KNOTS)
        bleed = coef[n:2 * n]
        self.p = {'knots': KNOTS, 'gain': coef[:n].tolist(), 'bleed': (bleed - bleed[0]).tolist(), 'rest': float(coef[-1] + bleed[0]),
                  'limit': float(limit), 'in_tau_s': in_tau_s, 'out_tau_s': out_tau_s}
        self.fit_rms = err

    def forward_np(self, x, cv, in_start=None, out_start=None):
        h = highpass(x, self.p['in_tau_s'], x[:4800].mean() if in_start is None else in_start)
        lim = self.p['limit']
        s = lim * np.tanh(h / lim) if lim < 1e8 else h
        b = hat(cv, self.p['knots'])
        node = self.p['rest'] + (b @ np.asarray(self.p['gain'])) * s + b @ np.asarray(self.p['bleed'])
        return node, highpass(node, self.p['out_tau_s'], self.p['rest'] if out_start is None else out_start)

    def export(self):
        return {'type': self.type, 'params': dict(self.p), 'knobs': {}}

    def load(self, block):
        self.p = dict(block['params'])
