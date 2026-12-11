#!/usr/bin/env python3
"""Make the GP-50's modulation and analog-delay models (embedded/mod_player.h) from the desktop Lites.

  pack_mod.py OUT_DIR [--only profile,...] [--verify]

Per device: the oscillator recorded from the drawn circuit (Preview Full, zero input, 40 s) at the default knobs and at
0, 1/4, 1/2, 3/4, 1 of each knob in it, as a cycle, centre, swing and rate; the Lite's sections moved to 44.1 kHz as
SVF sections; the chips' transfer as a table; the output in the plugin's full-scale units, its level matched to Full on
the chords, single-note and bends DIs at the default knobs (their mean in dB). Writes OUT_DIR/blobs/<profile>.mod and OUT_DIR/manifest.json (pack_models.py
--mods). --verify renders take-143950 (10 s) through Full and the player into OUT_DIR/renders and prints level, rate
and delay time against Full."""
import argparse, json, math, os, re, struct, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
from scipy.signal import resample_poly

TREE = Path(__file__).resolve().parents[3]
FS, FIT = 44100, 48000
RENDER = os.environ.get('MOD_RENDER', str(Path.home() / '.cache/livewdf-builds/306b1d876b28dda5787f3466c74b2a137cc5ff07/livewdf_circuit_render'))
DATA = Path.home() / 'Documents/livewdf-power-profile-data/validation-inputs-2026-12-02'
CORES = (Path('/tmp/claude-1000/s/145588476047/scratchpad/cores').read_text().strip()
         if Path('/tmp/claude-1000/s/145588476047/scratchpad/cores').exists() else '16-21')
KNOBS, SIGNALS, CHIPS, LFO_KNOBS, GRID, SHAPE, CURVE, NL, STAGES, TABLE = 8, 16, 4, 3, 6, 32, 9, 33, 4, 256
BIQUAD, CLIP, GAIN, KNOB, COMPANDER, CONTROL = range(6)
SETTLE = 12                                     # seconds the oscillator settles from the DC start before it is read
CACHE = None                                    # OUT_DIR/lfo-cache: the oscillator recordings, per knob setting
DEVICES = [('CE-2', 'Mod', 'Boss CE-2 Chorus'), ('BF-2', 'Mod', 'Boss BF-2 Flanger'), ('TR-2', 'Mod', 'Boss TR-2 Tremolo'),
           ('E Mistress', 'Mod', 'EHX Electric Mistress 9V'), ('Small Clone', 'Mod', 'EHX Small Clone MN3007'),
           ('Small Stone', 'Mod', 'EHX Small Stone Issue J'), ('M234 Chorus', 'Mod', 'MXR M234 Analog Chorus'),
           ('Phase 90', 'Mod', 'MXR Phase 90 Script'), ('Uni-Vibe', 'Mod', 'Shin-ei Univox Uni-Vibe 915'),
           ('DM-2', 'Delay', 'Boss DM-2 Analog Delay'), ('Memory Man', 'Delay', 'EHX Deluxe Memory Man'),
           ('Carbon Copy', 'Delay', 'MXR Carbon Copy Analog Delay')]
CHIP_KEYS = [('stages', 4096), ('clockHz', 40000.0), ('periodMicrosecondsPerVolt', 0.0), ('inputBias', -8.25),
             ('outputBias', -9.479), ('inputSwing', 2.75), ('gain', 1.052), ('outputOhms', 5200.0), ('transferLoss', 2.8e-5),
             ('kneeWidth', 0.1), ('evenOrder', 0.014), ('slowClockLossDb', 0.5)]


def move_biquad(b0, b1, b2, a1, a2):
    """FittedRate.h moveBiquad: a 48 kHz section at 44.1 kHz, its centre kept"""
    tan2 = lambda p0, p1, p2: (p0 + p1 + p2) / (p0 - p1 + p2) if p0 - p1 + p2 != 0 else math.inf
    poles, zeros = tan2(1, a1, a2), tan2(b0, b1, b2)
    c = FS / FIT
    if poles > 0:
        centre = (poles * zeros if zeros > 0 and math.isfinite(zeros) else poles * poles) ** .25
        hz = min(max(FIT / math.pi * math.atan(centre), 1), .45 * FS)
        c = math.tan(math.pi * hz / FIT) / math.tan(math.pi * hz / FS)
    k = (1 - c) / (1 + c)
    m = lambda p0, p1, p2: (p0 + k * p1 + k * k * p2, 2 * k * (p0 + p2) + (1 + k * k) * p1, k * k * p0 + k * p1 + p2)
    b, a = m(b0, b1, b2), m(1, a1, a2)
    return [b[0] / a[0], b[1] / a[0], b[2] / a[0], a[1] / a[0], a[2] / a[0]]


def svf(b0, b1, b2, a1, a2):
    """device_lite_player.h LiteBiquad<float>::set: b/a as Simper's SVF (g1 g2 g3 n0 n1 n2)"""
    g2 = (1 + a1 + a2) / (1 - a1 + a2)
    if not g2 > 0:
        raise ValueError(f'section {b0, b1, b2, a1, a2} has no SVF form')
    g, d0 = math.sqrt(g2), 4 / (1 - a1 + a2)
    k = (d0 - 1 - g * g) / g
    c0, c1, c2 = (b0 + b1 + b2) * d0 / (4 * g * g), (b0 - b2) * d0 / (2 * g), (b0 - b1 + b2) * d0 / 4
    first = 1 / (1 + g * (g + k))
    return [first, g * first, g * g * first, c2, c1 - c2 * k, c0 - c2]


def rbj_highpass(hz, q):
    w = 2 * math.pi * min(hz, .45 * FS) / FS
    cw, al = math.cos(w), math.sin(w) / (2 * q)
    a0 = 1 + al
    return [(1 + cw) / 2 / a0, -(1 + cw) / a0, (1 + cw) / 2 / a0, -2 * cw / a0, (1 - al) / a0]


def taper(pos, kind, mid, inverse=False):
    """spice/Circuit.h taperFraction / taperPosition"""
    p = min(max(pos, 0), 1)
    def audio(x):
        if inverse:
            if mid <= 0: return math.log10(1 + 9 * x)
            if x <= 0 or x >= 1: return x
            o = (x * (1 - mid) / ((1 - x) * mid)) ** (1 / 1.78)
            return o / (1 + o)
        if mid <= 0: return (10 ** x - 1) / 9
        if x <= 0: return 0
        if x >= 1: return 1
        o = (x / (1 - x)) ** 1.78
        return mid * o / (1 - mid + mid * o)
    return {'Log': lambda: audio(p), 'RevLog': lambda: 1 - audio(1 - p),
            'W': lambda: .5 - .5 * audio(1 - 2 * p) if p < .5 else .5 + .5 * audio(2 * p - 1)}.get(kind, lambda: p)()


def panel_curve(curve, change):
    """a knob layer's curve over the panel position at CURVE points (PotChange::fittedPosition folded in)"""
    out = []
    for p in np.linspace(0, 1, CURVE):
        if change:
            f = taper(p, change.get('taper'), change.get('mid', 0))
            p = taper(1 - f if change.get('reversed') else f, change.get('fitted_taper'), change.get('fitted_mid', 0), True)
        out.append(float(np.interp(p, np.linspace(0, 1, len(curve)), curve)))
    return out


class Device:
    def __init__(self, name, kind, doc_name):
        self.name, self.kind = name, kind
        self.doc = json.loads((TREE / 'schematics/pedals_fx' / f'{doc_name}.livewdf').read_text())
        self.profile_file = self.doc['profileSections'][0]['model']['file']
        self.profile = Path(self.profile_file).stem
        self.lite = json.loads((TREE / 'schematics/power-profiles' / self.profile_file).read_text())
        comp = {c['id']: c for c in self.doc['components']}
        self.comp = comp
        lfo = set(self.lite['lfo']['parts'])
        self.knobs = []                         # (shown name, [part ids], default, in the oscillator, switch)
        for ref in self.doc.get('layout', {}).get('pots', []):
            parts = [c for c in self.doc['components'] if c['type'] == 'pot' and (c['id'] == ref or c.get('properties', {}).get('label') == ref)]
            if not parts or parts[0].get('properties', {}).get('internal') == 'true':
                continue
            label = parts[0].get('properties', {}).get('label') or ref
            self.knobs.append((label, [c['id'] for c in parts], float(parts[0]['values'].get('pos', .5)), parts[0]['id'] in lfo, False))
        color = self.lite['lfo'].get('color')
        for label in self.doc.get('layout', {}).get('switches', []):     # a switch only in the oscillator: recorded at each throw
            parts = [c['id'] for c in self.doc['components'] if c['id'] == label or c.get('properties', {}).get('label') == label]
            if parts and set(parts) <= lfo and color not in parts:
                self.knobs.append((label, parts, float(comp[parts[0]]['properties'].get('select', 0)), True, True))
        if color:
            sw = comp[color]
            self.knobs.append((sw.get('properties', {}).get('label', color), [color], float(sw['properties'].get('select', 0)), False, True))
        assert len(self.knobs) <= KNOBS

    def knob_of(self, part):
        return next(i for i, k in enumerate(self.knobs) if part in k[1])

    def doc_at(self, positions):
        d = json.loads(json.dumps(self.doc))
        for c in d['components']:
            for (label, parts, default, lfo, switch), pos in zip(self.knobs, positions):
                if c['id'] in parts:
                    if switch: c['properties']['select'] = str(int(pos >= .5))
                    else: c['values']['pos'] = float(pos)
        return d

    def render(self, positions, x, record=(), work=None):
        with tempfile.TemporaryDirectory(dir=work) as t:
            t = Path(t)
            (t / 'doc.livewdf').write_text(json.dumps(self.doc_at(positions)))
            x.astype('<f8').tofile(t / 'in.f64')
            (t / 'cfg.json').write_text(json.dumps(dict(circuit=str(t / 'doc.livewdf'), stimulus=str(t / 'in.f64'), switches={},
                                                        positions={}, warmup=0, record=list(record))))
            (t / 'h').mkdir()
            subprocess.run(['env', f'HOME={t / "h"}', 'timeout', '600', 'nice', '-n', '19', 'taskset', '-c', CORES, RENDER,
                            t / 'cfg.json', 'preview', t / 'rc', 'render'], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            y = np.fromfile(t / 'rc.f64', '<f8')
            nodes = np.fromfile(t / 'rc.nodes.f64', '<f8').reshape(len(y), -1) if record else None
        return y, nodes

    def control_nets(self):
        if self.lite['kind'] == 'bbd-lite' and self.lite['chips']:
            c = self.lite['chips'][0]['part']
            return [f'{c}:clock', f'{c}:common']
        return [self.lite['lfo']['output']]

    def control(self, positions, seconds=40):
        """the clock volts the Lite sees, Full's, on zero input (a chip with its common on ground has no common pin)"""
        cache = CACHE / f'{self.profile}-{"-".join(f"{p:.4f}" for p in positions)}.npy' if CACHE else None
        if cache and cache.exists():
            return np.load(cache)
        nets = self.control_nets()
        try:
            _, n = self.render(positions, np.zeros(FIT * seconds), nets)
        except subprocess.CalledProcessError:
            _, n = self.render(positions, np.zeros(FIT * seconds), nets[:1])
            n = np.stack([n[:, 0], np.full(len(n), self.lite['common_volts'])], 1)
        v = n[:, 0] - n[:, 1] if n.shape[1] == 2 else n[:, 0]
        if self.lite['kind'] == 'bbd-lite' and not self.lite['chips']:
            v = (v - self.lite['common_volts']) * self.lite['clock_gain']
        if cache:
            np.save(cache, v[FIT * SETTLE:])
        return v[FIT * SETTLE:]


def cycle(v):
    """centre, swing, log cycles per 44.1 kHz sample and one cycle (SHAPE points, zero-mean, unit peak) of a settled LFO"""
    mean, swing = float(np.mean(v)), float((np.max(v) - np.min(v)) / 2)
    if swing < 1e-4:
        return mean, 0.0, None, np.zeros(SHAPE), 0.0
    u = v - (np.max(v) + np.min(v)) / 2
    up = np.flatnonzero((u[:-1] < 0) & (u[1:] >= 0))
    up = up[np.concatenate([[True], np.diff(up) > 0.2 * np.median(np.diff(up))])] if len(up) > 2 else up
    if len(up) < 3:
        return mean, 0.0, None, np.zeros(SHAPE), 0.0
    at = up + (-u[up]) / (u[up + 1] - u[up])
    period = float(np.mean(np.diff(at)))
    shape = np.zeros(SHAPE)
    for a, b in zip(at[:-1], at[1:]):
        shape += np.interp(a + (b - a) * np.arange(SHAPE) / SHAPE, np.arange(len(u)), u)
    shape /= len(at) - 1
    start = (-(SETTLE * FIT + at[0]) / period) % 1.0     # the phase Full's oscillator had at its first sample
    return float(np.max(v) + np.min(v)) / 2, swing, math.log(FIT / FS / period), shape / swing, start


def lfo_tables(dev):
    """the oscillator's tables; with a switch in it every knob is recorded at both throws (a switch can stop it)"""
    default = [k[2] for k in dev.knobs]
    knobs = [i for i, k in enumerate(dev.knobs) if k[3]][:LFO_KNOBS]
    switch = next((j for j, i in enumerate(knobs) if dev.knobs[i][4]), LFO_KNOBS)
    grids = [[0, .25, .49, .5, .75, 1] if dev.knobs[i][4] else
             sorted({0, .25, .5, .75, 1, round(default[i], 4)} | ({.625} if round(default[i], 4) in (0, .25, .5, .75, 1) else set()))
             for i in knobs]
    at = grids + [[0, .2, .4, .6, .8, 1]] * (LFO_KNOBS - len(knobs))
    sets, records, shapes = [], [], {}
    for throw in ((0.0, 1.0) if switch < LFO_KNOBS else (None,)):
        base = [throw if switch < LFO_KNOBS and j == knobs[switch] else d for j, d in enumerate(default)]
        mean0, swing0, rate0, shape0, start = cycle(dev.control(base))
        rate0 = rate0 if rate0 is not None else math.log(1 / FS)
        record, got = dict(default=dict(mean=mean0, swing=swing0, hz=math.exp(rate0) * FS)), []
        for j, i in enumerate(knobs):
            row = []
            for q in grids[j]:
                if j == switch:
                    row.append((0.0, 0.0, 0.0, shape0))
                    continue
                m, s, r, sh = (mean0, swing0, rate0, shape0) if q == round(base[i], 4) else cycle(dev.control([q if k == i else d for k, d in enumerate(base)]))[:4]
                row.append((m - mean0, s - swing0, (r - rate0) if r is not None and swing0 > 0 else 0.0, sh if s > 0 else shape0))
            got.append(row)
            record[dev.knobs[i][0]] = [dict(at=q, mean=g[0] + mean0, swing=g[1] + swing0, hz=math.exp(g[2] + rate0) * FS) for q, g in zip(grids[j], row)]
        got += [[(0, 0, 0, shape0)] * GRID] * (LFO_KNOBS - len(knobs))
        flat = lambda k: [g[k] for row in got for g in row]
        sets.append(struct.pack(f'<{GRID * LFO_KNOBS * 3}f', *flat(0), *flat(1), *flat(2)) + struct.pack('<3f', mean0, swing0, rate0))
        records.append(record)
        shapes[throw] = (got, shape0, start)
    if len(sets) == 1:
        sets.append(b'\0' * len(sets[0]))
    got, shape0, phase = shapes[None if switch == LFO_KNOBS else float(default[knobs[switch]] >= .5)]
    change = [max(float(np.sqrt(np.mean((g[3] - shape0) ** 2))) for g in row) for row in got[:len(knobs)]]
    if switch < LFO_KNOBS:                          # the switch's throws play their own cycle
        got[switch] = [(0, 0, 0, shapes[float(q >= .5)][1]) for q in grids[switch]]
        change[switch] = float(np.sqrt(np.mean((shapes[0.0][1] - shapes[1.0][1]) ** 2)))
    shape_knob = int(np.argmax(change)) if change and max(change) > .02 else LFO_KNOBS
    words = struct.pack('<6I', *(knobs + [0] * LFO_KNOBS)[:LFO_KNOBS], len(knobs), shape_knob, switch)
    words += struct.pack(f'<{GRID * LFO_KNOBS}f', *[a for row in at for a in row]) + sets[0] + sets[1]
    words += struct.pack(f'<{GRID * SHAPE}f', *np.concatenate([g[3] for g in got[shape_knob]] if shape_knob < LFO_KNOBS else [shape0] * GRID))
    words += struct.pack('<2f', phase, float('nan'))
    record = records[0] if len(records) == 1 else dict(records[int(default[knobs[switch]] >= .5)], other_throw=records[int(default[knobs[switch]] < .5)])
    record['shape_knob'] = dev.knobs[knobs[shape_knob]][0] if shape_knob < LFO_KNOBS else None
    return words, record


def control_range(record):
    """the lowest and highest clock volts any knob setting reaches, each knob's widest swing and furthest centre added"""
    if 'other_throw' in record:
        (a, b), (c, d) = control_range({k: v for k, v in record.items() if k != 'other_throw'}), control_range(record['other_throw'])
        return min(a, c), max(b, d)
    d = record['default']
    knobs = [v for k, v in record.items() if isinstance(v, list)]
    low = d['mean'] + sum(min(p['mean'] for p in v) - d['mean'] for v in knobs)
    high = d['mean'] + sum(max(p['mean'] for p in v) - d['mean'] for v in knobs)
    swing = d['swing'] + sum(max(p['swing'] for p in v) - d['swing'] for v in knobs)
    return low - swing, high + swing


def chip_record(dev, spec, ring, controls):
    v = dev.comp[spec['part']]['values']
    m = {k: float(v.get(k, d)) for k, d in CHIP_KEYS}
    beyond = lambda u: max(u, 0) + (m['kneeWidth'] * math.log1p(math.exp(-abs(u) / m['kneeWidth'])) if m['kneeWidth'] > 0 else 0)
    def out(vin):
        x = min(max((vin - m['inputBias']) / m['inputSwing'], -3), 3)
        u = x + m['evenOrder'] * x * x
        return m['outputBias'] + m['gain'] * m['inputSwing'] * (u - beyond(u - 1) + beyond(-u - 1))
    lo, hi = m['inputBias'] - 3 * m['inputSwing'], m['inputBias'] + 3 * m['inputSwing']
    rest = out(spec['rest_input'])
    dev_v = np.array([out(a) - rest for a in np.linspace(lo, hi, NL)])
    unit = float(np.max(np.abs(dev_v))) / 32000
    taps, t, n, e = [], (1 - m['transferLoss']) ** m['stages'], m['stages'], m['transferLoss']
    for k in range(8):
        taps.append(t)
        t *= (n + k) * e / (k + 1)
    taps = np.array(taps[:3]) / sum(taps[:3])
    cells = int(m['stages']) // 2
    longest = max(max(FS / m['clockHz'] + m['periodMicrosecondsPerVolt'] * 1e-6 * FS * c, 0.09) for c in controls)
    history = int(math.ceil(1.1 * cells * longest)) + 8 if cells * longest <= 1024 else 0   # a chorus or flanger's line
    return struct.pack('<4I', cells, ring, spec['in'], spec['out']) + struct.pack(f'<{NL}f', *(dev_v / unit)) \
        + struct.pack('<2f', lo, (NL - 1) / (hi - lo)) + struct.pack('<3f', *taps) \
        + struct.pack('<3f', FS / m['clockHz'], m['periodMicrosecondsPerVolt'] * 1e-6 * FS, m['slowClockLossDb']) \
        + struct.pack('<8f', unit, 0, 0, 0, 0, 0, 0, 1) + struct.pack('<4I', 0, history, 0, 0), 2 * history or cells


def balanced(sos, order):
    """balanced truncation of a run of sections (Moore 1981, square-root method; as the Lite reduction's reduce.py) to
    `order`, as b/a sections, or None"""
    from scipy import linalg, signal
    A, B, C, D = np.zeros((0, 0)), np.zeros((0, 1)), np.zeros((1, 0)), np.ones((1, 1))
    for b0, b1, b2, a1, a2 in sos:
        Ai, Bi = np.array([[-a1, 1.0], [-a2, 0.0]]), np.array([[b1 - a1 * b0], [b2 - a2 * b0]])
        Ci, Di = np.array([[1.0, 0.0]]), np.array([[b0]])
        A = np.block([[A, np.zeros((A.shape[0], 2))], [Bi @ C, Ai]]); B = np.vstack([B, Bi @ D]); C = np.hstack([Di @ C, Ci]); D = Di @ D
    P, Q = linalg.solve_discrete_lyapunov(A, B @ B.T), linalg.solve_discrete_lyapunov(A.T, C.T @ C)
    sq = lambda M: (lambda w, v: v @ np.diag(np.sqrt(np.clip(w, 0, None))))(*np.linalg.eigh((M + M.T) / 2))
    Lp, Lq = sq(P), sq(Q)
    U, S, Vt = np.linalg.svd(Lq.T @ Lp)
    if order > int((S > 1e-12 * S[0]).sum()):
        return None
    Sr = np.diag(S[:order] ** -0.5)
    T, Ti = Lp @ Vt.T[:, :order] @ Sr, Sr @ U[:, :order].T @ Lq.T
    Ar, Br, Cr, d = Ti @ A @ T, Ti @ B, C @ T, float(D[0, 0])
    z = signal.zpk2sos(np.linalg.eigvals(Ar - Br @ Cr / d), np.linalg.eigvals(Ar), d, pairing='nearest')
    return [[r[0], r[1], r[2], r[4], r[5]] for r in z]


def response(sos, w):
    h = np.ones(len(w), complex)
    z = np.exp(-1j * w)
    for b0, b1, b2, a1, a2 in sos:
        h *= (b0 + b1 * z + b2 * z * z) / (1 + a1 * z + a2 * z * z)
    return h


TOLERANCE = 0.03                                # a reduced run's complex error relative to its peak, 30 Hz to 15 kHz


def shortest(sos):
    """the fewest sections that play the run within TOLERANCE"""
    w = 2 * np.pi * np.geomspace(30, 15000, 300) / FS
    h = response(sos, w)
    for order in range(2, 2 * len(sos), 2):
        r = balanced(sos, order)
        try:
            if r and np.max(np.abs(response(r, w) - h)) <= TOLERANCE * np.max(np.abs(h)) and all(svf(*x) for x in r):
                return r
        except ValueError:
            pass
    return sos


def lean_layers(items):
    """the step's layers with every gain folded into the sections and clips around it (exact), knob gains moved to the
    end of their linear run, and each run of sections balanced-truncated (shortest)"""
    out, a, b, run = [], 1.0, 0.0, []
    def flush(materialize):
        nonlocal a, b, run
        if run:
            out.extend({'biquad44': x} for x in shortest([x['sos'] for x in run if 'sos' in x]))
            out.extend(x for x in run if 'sos' not in x)
            run = []
        if materialize and (a != 1.0 or b != 0.0):
            out.append({'gain': [a, b]})
            a, b = 1.0, 0.0
    for item in items:
        if 'gain' in item:
            a, b = item['gain'][0] * a, item['gain'][0] * b + item['gain'][1]
        elif 'biquad' in item:
            q = move_biquad(*item['biquad'])
            run.append({'sos': [a * q[0], a * q[1], a * q[2], q[3], q[4]]})
            a, b = 1.0, b * (q[0] + q[1] + q[2]) / (1 + q[3] + q[4])
        elif 'knob' in item and b == 0.0:
            run.append(item)
        elif 'clip' in item:
            flush(False)
            d, bias, o = item['clip']
            sat = lambda u: u / (1 + math.sqrt(u * u + 1e-6))
            out.append({'clip4': [d * a, d * b + bias, o / d, sat(bias)]})
            a, b = 1.0, 0.0
        else:
            flush(True)
            out.append(item)
    flush(True)
    return out


def layer_words(dev, item):
    if 'biquad44' in item:
        return struct.pack('<I', BIQUAD | 8 << 16) + struct.pack('<8f', *svf(*item['biquad44']), 0, 0)
    if 'clip4' in item:
        return struct.pack('<I', CLIP | 4 << 16) + struct.pack('<4f', *item['clip4'])
    if 'gain' in item:
        return struct.pack('<I', GAIN | 2 << 16) + struct.pack('<2f', *item['gain'][:2])
    if 'knob' in item:
        return struct.pack('<I', KNOB | dev.knob_of(item['knob']) << 8 | CURVE << 16) + struct.pack(f'<{CURVE}f', *panel_curve(item['curve'], item.get('pot_change')))
    if 'control_gain' in item:
        knots = item['control_gain']
        return struct.pack('<I', CONTROL | (2 + CURVE) << 16) + struct.pack(f'<{2 + CURVE}f', item['lo'], 1 / (item['hi'] - item['lo']),
                                                                         *np.interp(np.linspace(0, 1, CURVE), np.linspace(0, 1, len(knots)), knots))
    if 'compander' in item:
        c = item['compander']
        tau = c['attack']['values'][0]
        hp = svf(*rbj_highpass(c['highpass']['hz'], c['highpass']['q']))
        return struct.pack('<I', COMPANDER | int(bool(item.get('feedback'))) << 8 | 15 << 16) + struct.pack(
            '<15f', *hp, c['gain']['values'][0], -math.expm1(-1 / (FS * tau)), item['k'], item['e0'], item['gamma'], 0, 0, 0, 0)
    raise ValueError(f'layer {list(item)}')


def graph_body(dev, controls):
    lite = dev.lite
    words, chips, ring = b'', b'', 0
    for spec in lite['chips']:
        rec, cells = chip_record(dev, spec, ring, controls)
        chips += rec
        ring += cells
    for step in lite['steps']:
        if step.get('chip', -1) >= 0:
            words += struct.pack('<5I', 0, 0, step['chip'], 0, 0)
            continue
        layers = lean_layers(step['layers'])
        words += struct.pack('<5I', step['in'], step['out'], 0xFFFFFFFF, int(bool(step.get('add'))), len(layers))
        for item in layers:
            words += layer_words(dev, item)
    assert lite['signals'] <= SIGNALS and len(lite['chips']) <= CHIPS
    return lite['signals'], lite['output'], words, chips, len(lite['chips']), 2 * ring


def phaser_body(dev):
    m = dev.lite
    n = len(m['stages']['offset_log2'])
    assert n <= STAGES
    knots = m['control']['knots_log2_hz']
    table = np.zeros((STAGES, TABLE))
    for t in range(TABLE):
        log2hz = np.interp(t / (TABLE - 1) * (len(knots) - 1), np.arange(len(knots)), knots)
        for j, off in enumerate(m['stages']['offset_log2']):
            w = math.tan(math.pi * min(max(2 ** (log2hz + off), 5), 20000) / FS)
            table[j, t] = (w - 1) / (w + 1)
    keep = lambda s: math.exp(-1 / (s * FS)) if s and s > 0 else 0.0
    pair = lambda v: [v[0], v[-1]] if isinstance(v, list) else [v, v]
    loop = m['loop']
    pole = math.exp(-2 * math.pi * loop['highpass_hz_gain'][0] / FS)
    hg = loop['highpass_hz_gain'][1]
    out_knob = m.get('out_knob') or {}
    color = next((i for i, k in enumerate(dev.knobs) if k[4] and not k[3]), KNOBS)
    out_index = dev.knob_of(out_knob['part']) if out_knob.get('part') else KNOBS
    curve = panel_curve(out_knob['curve'], None) if out_knob.get('part') else [1.0] * CURVE
    sec = lambda b: svf(*move_biquad(*b)) + [0, 0]
    padded = lambda key, fill=0.0: list(m['stages'].get(key, [])) + [fill] * (STAGES - len(m['stages'].get(key, [])))
    body = struct.pack('<4I', n, loop['tap'], color, out_index)
    body += struct.pack('<6f', m['control']['lo'], m['control']['hi'], keep(m['control'].get('attack_s', 0)),
                        keep(m['control'].get('release_s', 0)), m['control'].get('lag_gamma', 1.0), 0)
    body += struct.pack('<11f', *pair(loop['g']), *pair(loop['input_gain']), *pair(m['thump']['gain']), *pair(m['dry']),
                        hg, -hg * (1 - pole), pole)
    body += struct.pack(f'<{3 * STAGES + CURVE}f', *padded('nyquist_gain'), *padded('signal_k'), *padded('signal_q'), *curve)
    body += struct.pack('<40f', *sec(m['in_biquad']), *sec(m['out_biquad']), *[v for b in m['thump']['biquads'][:3] for v in sec(b)])
    body += struct.pack(f'<{2 * (STAGES + 1)}f', *[0.0] * 2 * (STAGES + 1)) + struct.pack(f'<{STAGES * TABLE}f', *table.ravel())
    return body


HEAD, VERSION = struct.Struct('<6If'), 2


def blob(dev, lfo, gain, controls):
    defaults = [k[2] for k in dev.knobs] + [0.0] * (KNOBS - len(dev.knobs))
    if dev.lite['kind'] == 'bbd-lite':
        signals, output, words, chips, count, state = graph_body(dev, controls)
        kind = 0
    else:
        words, chips, count, state, signals, output, kind = phaser_body(dev), b'', 0, 0, 1, 0, 1
    chips += b'\0' * ((CHIPS - count) * CHIP_SIZE)
    body = HEAD.pack(kind, signals, output, len(words) // 4, count, len(dev.knobs), gain) + struct.pack(f'<{KNOBS}f', *defaults) + lfo + chips + words
    return struct.pack('<4I', 0x444F4D4C, VERSION, len(body), state) + body


CHIP_SIZE = 4 * (4 + NL + 2 + 3 + 3 + 8 + 4)
LFO_SIZE = 4 * (6 + GRID * LFO_KNOBS + 2 * (3 * GRID * LFO_KNOBS + 3) + GRID * SHAPE + 2)
LESLIE, RING = 'Leslie Rotary Speaker (DSP)', 256


def leslie_blob():
    """plugin/source/Leslie.h's constants at 44.1 kHz (mod_rotary); its knobs are the document's Speed, Drive, Mix"""
    c = {k: (float(a), float(b)) for k, a, b in re.findall(r'(\w+)\{([\d.]+)f, ([\d.]+)f\}', (TREE / 'plugin/source/Leslie.h').read_text())}
    per = lambda f: [f(r) for r in (0, 1)]
    body = [1 - math.exp(-2 * math.pi * 800 / FS), *per(lambda r: c['slowHz'][r] / FS), *per(lambda r: c['fastHz'][r] / FS),
            *per(lambda r: 1 - math.exp(-3 / (FS * c['spinSeconds'][r]))), *per(lambda r: 1 - math.exp(-2 / (FS * c['spinSeconds'][r]))),
            *per(lambda r: c['delayMs'][r] * 1e-3 * FS), *c['depth'], 0, 0, 0, 0, 0, 0]
    doc = json.loads((TREE / 'schematics/pedals_fx' / f'{LESLIE}.livewdf').read_text())
    knobs = [(n, next(x['values']['pos'] for x in doc['components'] if x.get('properties', {}).get('label') == n)) for n in doc['layout']['pots']]
    head = HEAD.pack(2, 0, 0, 0, 0, len(knobs), 1.0) + struct.pack(f'<{KNOBS}f', *[k for _, k in knobs], *[0.0] * (KNOBS - len(knobs)))
    body = head + b'\0' * (LFO_SIZE + CHIPS * CHIP_SIZE) + struct.pack(f'<{len(body)}fI', *body, 0)
    return struct.pack('<4I', 0x444F4D4C, VERSION, len(body), 4 * 2 * RING) + body, knobs


def play(host, data, x, knobs, work):
    with tempfile.TemporaryDirectory(dir=work) as t:
        (Path(t) / 'b').write_bytes(data)
        x[:len(x) // 64 * 64].astype('<f4').tofile(Path(t) / 'x')
        subprocess.run([host, Path(t) / 'b', Path(t) / 'x', Path(t) / 'y', *[f'{k:.6f}' for k in knobs]], check=True)
        return np.fromfile(Path(t) / 'y', '<f4').astype(float)


def out_scale(dev):
    out = next(c for c in dev.doc['components'] if c['type'] == 'out')['values']
    return float(out.get('fullScaleVolts', 1)) * float(out.get('previewTrim', 1))


def rms_db(y):
    return 10 * math.log10(max(float(np.mean(y ** 2)), 1e-30))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--only')
    ap.add_argument('--verify', action='store_true')
    a = ap.parse_args()
    global CACHE
    CACHE = a.out / 'lfo-cache'
    CACHE.mkdir(parents=True, exist_ok=True)
    (a.out / 'blobs').mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='pack-mod-'))
    tempfile.tempdir = str(work)
    host = work / 'mod_host'
    subprocess.run(['cc', '-std=gnu99', '-O2', TREE / 'firmware/gp50/tools/mod_host.c', '-lm', '-o', host], check=True)
    clips = [np.fromfile(DATA / f'{n}.f32', '<f4').astype(float)[:FIT * 8] for n in ('di-pf300-chords', 'di-strat-single-notes', 'di-pf300-bends')]
    take = np.fromfile(DATA / 'take-143950.f32', '<f4').astype(float)[:FIT * 10]
    manifest_path = a.out / 'manifest.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {'models': []}
    models = {m['source']: m for m in manifest['models']}
    for name, kind, doc in DEVICES:
        dev = Device(name, kind, doc)
        if a.only and dev.profile not in a.only.split(','):
            continue
        lfo, record = lfo_tables(dev)
        controls = control_range(record)
        defaults = [k[2] for k in dev.knobs]
        off = [rms_db(dev.render(defaults, x)[0][FIT:] / out_scale(dev))
               - rms_db(play(host, blob(dev, lfo, 1.0, controls), resample_poly(x, 147, 160), defaults, work)[FS:]) for x in clips]
        gain = 10 ** (np.mean(off) / 20)
        data = blob(dev, lfo, gain, controls)
        (a.out / 'blobs' / f'{dev.profile}.mod').write_bytes(data)
        models[dev.profile] = dict(name=name, kind=kind, source=dev.profile, file=f'blobs/{dev.profile}.mod', bytes=len(data),
                                   state=struct.unpack('<4I', data[:16])[3],
                                   knobs=[(k[0], int(round(255 * min(max(k[2], 0), 1)))) for k in dev.knobs], lfo=record)
        print(f'{dev.profile}: {len(data)} B + {models[dev.profile]["state"]} B cells, gain {gain:.4f}, level over the DIs {np.ptp(off):.2f} dB apart', flush=True)
        if a.verify:
            r = a.out / 'renders'
            r.mkdir(exist_ok=True)
            fy, _ = dev.render(defaults, take)
            fy = fy / out_scale(dev)
            py = play(host, data, resample_poly(take, 147, 160), defaults, work)
            write_wav(r / f'{dev.profile}-full.wav', fy, FIT)
            write_wav(r / f'{dev.profile}-pedal.wav', py, FS)
            models[dev.profile]['verify'] = dict(level_db=rms_db(py[FS:]) - rms_db(fy[FIT:]))
            print(f'  take-143950 level pedal - Full {models[dev.profile]["verify"]["level_db"]:+.2f} dB', flush=True)
        manifest['models'] = sorted(models.values(), key=lambda m: m['source'])
        manifest_path.write_text(json.dumps(manifest, indent=1))
    if not a.only or 'leslie' in a.only.split(','):
        data, knobs = leslie_blob()
        (a.out / 'blobs/leslie.mod').write_bytes(data)
        models[LESLIE] = dict(name='Leslie', kind='Mod', source=LESLIE, file='blobs/leslie.mod', bytes=len(data), state=4 * 2 * RING,
                              knobs=[(n, int(round(255 * k))) for n, k in knobs])
        manifest['models'] = sorted(models.values(), key=lambda m: m['source'])
        manifest_path.write_text(json.dumps(manifest, indent=1))
    subprocess.run(['rm', '-rf', work])


def write_wav(path, y, rate):
    from scipy.io import wavfile
    wavfile.write(path, rate, np.clip(y, -1, 1).astype(np.float32))


if __name__ == '__main__':
    main()
