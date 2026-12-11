#!/usr/bin/env python3
"""Make the GP-50's compressors and gates (embedded/mod_player.h, MOD_DYNAMICS) from the shipped desktop dynamics Lites.

  pack_dyn.py OUT_DIR [--only profile,...] [--verify]      (the torch python: fit-tools/autolite_dyn.py renders)

The structure is the feed-forward / feedback compressor of Giannoulis, Massberg and Reiss (JAES 2012) with the gain cell
between fixed linear filters, as the grey-box compressor models of Gerat, Eichas and Zolzer (AES 2017) do: the sidechain is
the shipped Lite's, exact (DynamicsLight::process); the gain cell and the audio path around it are measured on Preview Full
with the Lite's control rail held at fixed volts (the plugin's own cut, open loop): white noise through the cut at
MOD_GAINS control volts gives the cell's gain over the control volts (its projection on the loudest one) and, at the
loudest, the path's response and the sense pin's, each fitted by Steiglitz-McBride and balanced-truncated like the other
pedal Lites. A sense that follows the cell's gain is fed back from the cell's output, else forward from its input. Every
knob's effect on the output and sense levels with the rail held is a level curve. Writes OUT_DIR/blobs/<profile>.mod and
OUT_DIR/manifest.json (pack_models.py --mods). --verify renders Full and the player on the DI fixtures and takes, a level
staircase and a burst, into OUT_DIR/renders and OUT_DIR/compare.json."""
import argparse, json, math, os, struct, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
from scipy import signal
from scipy.signal import resample_poly

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pack_mod as M

REF = os.environ.get('DYN_REF', '732bf1cd')        # the bench build and the documents and Lites it ships
os.environ.setdefault('AUTODYN_REF', REF), os.environ.setdefault('AUTODYN_BENCH', REF)
os.environ.setdefault('AUTODYN_CORES', M.CORES)
sys.path.insert(0, str(M.TREE / 'fit-tools'))
import autolite_dyn as D

FIT, FS, LAW, KNOTS, GAINS, SENSE = 48000, 44100, 17, 10, 33, 4
DYNAMICS = 6
CACHE = None                                    # OUT_DIR/render-cache
TAKES = {'take-191805': Path.home() / 'Music/livewdf-take-191805-di.wav'}
CLIPS = ['di-pf300-bends', 'di-pf300-chords', 'di-pf300-palm-mutes', 'di-sire-t7-performance', 'di-strat-single-notes',
         'take-143950', 'take-214050', 'take-191805']
DEVICES = [('Dyna Comp', 'Comp', 'schematics/pedals_fx/MXR Dyna Comp CA3080.livewdf'),
           ('O Squeezer', 'Comp', 'schematics/pedals_fx/Dan Armstrong Orange Squeezer.livewdf'),
           ('CS-3', 'Comp', 'schematics/pedals_fx/Boss CS-3 Compression Sustainer (August 1986).livewdf'),
           ('Cali76', 'Comp', 'schematics/pedals_fx/Origin Effects Cali76 FET Compressor (Circuit Approximation).livewdf'),
           ('1176LN', 'Comp', 'schematics/studio/dynamics/UREI-1176LN-Rev-D.livewdf'),
           ('LA-2A', 'Comp', 'schematics/studio/dynamics/Teletronix-LA-2A.livewdf'),
           ('dbx 160', 'Comp', 'schematics/studio/dynamics/dbx-160-VU.livewdf'),
           ('API 2500', 'Comp', 'schematics/studio/dynamics/API-2500.livewdf'),
           ('SSL Bus', 'Comp', 'schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf'),
           ('Compex', 'Comp', 'schematics/studio/dynamics/ADR-Compex-F760X-RS.livewdf'),
           ('NS-2', 'Gate', 'schematics/pedals_fx/Boss NS-2 Noise Suppressor.livewdf'),
           ('Decimator', 'Gate', 'schematics/pedals_fx/ISP Decimator II G String (Noise Terminator Reference).livewdf')]


def find_doc(path):
    if D.git('ls-tree', REF, path).strip():
        return path
    name = Path(path).name
    hits = [f for f in D.git('ls-tree', '-r', '--name-only', REF, 'schematics').decode().splitlines() if f.endswith('/' + name)]
    return hits[0]


class Device:
    def __init__(self, name, kind, path):
        self.name, self.kind, self.path = name, kind, find_doc(path)
        self.doc = json.loads(D.git('show', f'{REF}:{self.path}'))
        self.profile = Path(D.shipped_file(self.doc)).stem
        self.lite = json.loads(D.git('show', f'{REF}:schematics/power-profiles/{self.profile}.json'))
        self.cut = dict(removed=self.lite['removed'], sense=(self.lite['sense']['part'], self.lite['sense']['pin']),
                        control=(self.lite['control']['part'], self.lite['control']['pin']))
        self.groups = D.al().sp.groups(self.doc)
        self.knobs = [(label, g['default']) for label, g in self.groups.items()][:M.KNOBS]
        self.cells = [c['values'] for c in self.doc['components'] if c['type'] == 'photores' and c['id'] not in self.cut['removed']]
        assert len(self.cells) <= 2

    def lit(self, volts):
        """log2 of the photocells' summed conductance held at `volts` (EngineCore's photoresistor, settled)"""
        return np.log2(sum(1 / c.get('darkOhms', 1e7) + (1 / c.get('brightOhms', 1e3) - 1 / c.get('darkOhms', 1e7))
                           * np.clip(np.asarray(volts) / c.get('referenceVolts', 1.), 0, 1) ** c.get('gamma', 1.) for c in self.cells))

    def knob(self, label):
        return next((i for i, (k, _) in enumerate(self.knobs) if k == label), M.KNOBS)

    def law(self, key, fallback):
        e = self.lite.get(key)
        if not isinstance(e, dict):
            return M.KNOBS, [fallback] * LAW
        v = list(e['values'])
        k = self.knob(e.get('knob', '')) if e.get('knob') else M.KNOBS
        if len(v) == 1:
            return M.KNOBS, [v[0]] * LAW
        if k == M.KNOBS:                        # a switch or a set-and-forget trim: the law where the drawing has it
            return M.KNOBS, [float(np.interp(self.position(e['knob']), np.linspace(0, 1, len(v)), v))] * LAW
        return k, list(np.interp(np.linspace(0, 1, LAW), np.linspace(0, 1, len(v)), v))   # the fit's own grid: 17 points

    def position(self, label):
        c = next(c for c in self.doc['components'] if (c.get('properties', {}).get('label') or c['id']) == label)
        if c['type'] == 'switch_res':
            return int(c['properties'].get('select', 0)) / max(int(c['properties'].get('throws') or 2) - 1, 1)
        return float(c['values'].get('pos', .5))

    def control_at(self, level, rest):
        c = np.full_like(level, rest)
        knots = self.lite['knots']
        for j, (k, s) in enumerate(zip(knots, self.lite['slopes'])):
            width = knots[j + 1] - k if j + 1 < len(knots) else 1e300
            c += s * np.clip(level - k, 0, width)
        return c

    def control_range(self):
        level = np.linspace(0, self.lite['clip_volts'], 400)
        rests = self.law('quiescent', self.lite['quiescent_volts'])[1]
        c = np.concatenate([self.control_at(level, r) for r in (min(rests), max(rests))])
        lo, hi = float(c.min()), float(c.max())
        pad = .02 * (hi - lo) + 1e-3
        return lo - pad, hi + pad

    def render(self, x, sets, volts=None, sense=False, lite=True):
        """[setting, samples] of x through the plugin (Preview): the cut with the rail at `volts` (or the whole circuit, lite
        False), at the output or the sense pin; kept in CACHE"""
        import hashlib
        key = hashlib.sha1(json.dumps([REF, self.path, '', hashlib.sha1(np.asarray(x, np.float32).tobytes()).hexdigest(),
                                       sets, volts, sense, lite], default=float).encode()).hexdigest()[:16]
        hit = CACHE / f'{self.profile}-{key}.npy' if CACHE else None
        if hit and hit.exists():
            return np.load(hit).astype(float)
        y = self.render_now(x, sets, volts, sense, lite)
        if hit:
            np.save(hit, y.astype(np.float32))
        return y

    def render_now(self, x, sets, volts, sense, lite):
        doc = D.probe(D.plain(self.doc), *self.cut['sense']) if sense else self.doc
        prof = D.constant(self.cut, volts) if volts is not None else None
        return D.render(D.al(), doc, np.asarray(x, np.float32), sets, len(x), lite, prof, 'dyn')


def noise():
    rng = np.random.default_rng(7)
    return np.concatenate([np.zeros(4800), .005 * rng.standard_normal(FIT * 3 // 4)])


def to44(y):
    return resample_poly(y, 147, 160)


def response(x, y):
    """the measured response y / x at 44.1 kHz on a log grid 20 Hz .. 20 kHz (cross spectra over 8192-sample windows)"""
    x, y = drift_free(to44(x)), drift_free(to44(y))
    f, pxy = signal.csd(x, y, FS, nperseg=8192)
    _, pxx = signal.welch(x, FS, nperseg=8192)
    grid = np.geomspace(20, 20000, 240)
    h = np.interp(grid, f, pxy.real / pxx) + 1j * np.interp(grid, f, pxy.imag / pxx)
    return 2 * np.pi * grid / FS, h


def sanathanan_koerner(w, h, order, rounds=20):
    """b, a of the order-`order` IIR whose response is h at w, relative error weighted (Sanathanan and Koerner 1963, the
    frequency-domain form of Steiglitz-McBride), unstable poles reflected"""
    z = np.exp(-1j * np.outer(w, np.arange(order + 1)))
    a = np.r_[1.0, np.zeros(order)]
    for _ in range(rounds):
        weight = 1 / (np.abs(z @ a) * np.maximum(np.abs(h), 1e-9 * np.abs(h).max()))
        m = np.hstack([z, -h[:, None] * z[:, 1:]]) * weight[:, None]
        rhs = h * weight
        theta = np.linalg.lstsq(np.vstack([m.real, m.imag]), np.r_[rhs.real, rhs.imag], rcond=None)[0]
        b, a = theta[:order + 1], np.r_[1.0, theta[order + 1:]]
        p = np.roots(a)
        a = np.real(np.poly(np.where(np.abs(p) > .9995, p / np.abs(p) * np.minimum(1 / np.abs(p), .9995), p)))
    weight = 1 / np.maximum(np.abs(h), 1e-9 * np.abs(h).max())
    m = (z / (z @ a)[:, None]) * weight[:, None]
    b = np.linalg.lstsq(np.vstack([m.real, m.imag]), np.r_[(h * weight).real, (h * weight).imag], rcond=None)[0]
    return b, a


def worst_db(w, h, sos):
    """the largest complex error of the sections against h, 30 Hz .. 15 kHz, relative to |h| there"""
    band = (w >= 2 * np.pi * 30 / FS) & (w <= 2 * np.pi * 15000 / FS)
    return float(np.max(np.abs(M.response(sos, w[band]) - h[band]) / np.abs(h[band])))


def drift_free(v):
    """v through a 3 Hz high-pass, as both sides of a fit see it: the cut's settling from its DC start is no part of the path"""
    return signal.sosfilt(signal.butter(2, 3, 'highpass', fs=FS, output='sos'), v)


def sections(x, y):
    """the path x -> y at 44.1 kHz: of the fits of order 4 .. 12, each as the fewest b/a sections that play it within
    pack_mod.TOLERANCE, the one closest to the measured response"""
    w, h = response(x, y)
    fits = [M.shortest([[r[0], r[1], r[2], r[4], r[5]] for r in signal.tf2sos(*sanathanan_koerner(w, h, n))]) for n in (4, 6, 8, 10, 12)]
    return min(fits, key=lambda sos: (round(worst_db(w, h, sos), 3), len(sos)))


def fit_error(x, y, sos):
    """the sections' worst error against the measured response, 30 Hz .. 15 kHz, relative to it, in dB"""
    w, h = response(x, y)
    return 20 * math.log10(worst_db(w, h, sos) + 1e-12)


def saturation(curve, steps):
    """the drive of x / sqrt(1 + (drive x)^2) whose 1 kHz fundamental falls off with level as `curve` (output minus input dB at
    `steps` dBFS sine levels) does, relative to the softest step"""
    t = np.arange(64) / 64
    drive = np.concatenate([[0], np.geomspace(.01, 100, 400)])
    a = 10 ** (steps / 20) * math.sqrt(2)
    s = np.sin(2 * np.pi * t)
    u = a[None, :, None] * s
    y = u / np.sqrt(1 + (drive[:, None, None] * u) ** 2)
    fall = 20 * np.log10(np.abs(2 * np.mean(y * s, -1)) / a)
    err = ((fall - (curve - curve[0])) ** 2).sum(1)
    return float(drive[int(np.argmin(err))])


def svf_rows(sos):
    return [M.svf(*s) for s in sos]


def peak_svf(hz, q, gain):
    db = 20 * math.log10(max(gain, 1e-9))
    w = 2 * math.pi * min(hz, .45 * FS) / FS
    cw, al, A = math.cos(w), math.sin(w) / (2 * q), 10 ** (db / 40)
    a0 = 1 + al / A
    return M.svf((1 + al * A) / a0, -2 * cw / a0, (1 - al * A) / a0, -2 * cw / a0, (1 - al / A) / a0)


def measure(dev, log):
    x = noise()
    lo, hi = dev.control_range()
    volts = np.linspace(lo, hi, GAINS)
    if dev.cells:                               # the gain is over the cells' light: volts that light them evenly in log2
        c = dev.cells[0]
        keys = np.linspace(dev.lit(0), dev.lit(c.get('referenceVolts', 1.)), GAINS)
        volts = np.array([float(np.interp(k, dev.lit(np.linspace(0, 1, 4001) * c.get('referenceVolts', 1.)), np.linspace(0, 1, 4001) * c.get('referenceVolts', 1.))) for k in keys])
    ys = np.stack([dev.render(x, [('default', {})], v)[0] for v in volts])
    ys -= np.median(ys[:, :4000], 1, keepdims=True)
    ref = int(np.argmax(ys[:, 4800:].std(1)))
    r = ys[ref, 4800:]
    gains = ys[:, 4800:] @ r / (r @ r)
    apart = [10 * math.log10(max(1 - (y @ r) ** 2 / ((y @ y) * (r @ r) + 1e-30), 1e-12)) for y in ys[:, 4800:]]
    loud = [i for i in range(GAINS) if abs(gains[i]) > .1]
    log(f'  control {lo:.3f}..{hi:.3f} V, loudest {volts[ref]:.3f} V, gain {20 * np.log10(np.abs(gains) + 1e-9).min():.1f}..0 dB, '
        f'shape apart from the loudest (worst within 20 dB) {max(apart[i] for i in loud):.1f} dB')
    stair, steps = staircase()
    level = lambda y: np.array([M.rms_db(y[int((i + .6) * FIT // 2):int((i + 1) * FIT // 2)]) for i in range(len(steps))])
    drives = np.array([saturation(level(dev.render(stair, [('default', {})], v)[0]) - steps, steps) for v in volts])
    held = np.abs(gains) > .01
    drives = np.interp(np.arange(GAINS), np.flatnonzero(held), drives[held])
    log(f'  saturation drive over the control volts: {np.round(drives, 2).tolist()}')
    mid = int(np.argmin(np.abs(np.abs(gains) - .3)))
    s = np.stack([dev.render(x, [('default', {})], volts[i], sense=True)[0] for i in (ref, mid)])
    s -= np.median(s[:, :4000], 1, keepdims=True)
    follow = 20 * math.log10(s[1, 4800:].std() / s[0, 4800:].std())
    feedback = abs(follow - 20 * math.log10(abs(gains[mid]))) < abs(follow)
    log(f'  sense at {volts[mid]:.3f} V: {follow:+.1f} dB, cell {20 * math.log10(abs(gains[mid])):+.1f} dB -> {"feedback" if feedback else "feed-forward"}')
    path, sense = sections(x, ys[ref]), sections(x, s[0])
    log(f'  path {len(path)} sections err {fit_error(x, ys[ref], path):.1f} dB, sense {len(sense)} sections err {fit_error(x, s[0], sense):.1f} dB')
    assert len(sense) <= SENSE
    curves, sense_curve = [], None
    at = np.linspace(0, 1, M.CURVE)
    for i, (label, default) in enumerate(dev.knobs):
        sets = [(f'{p}', {label: p}) for p in at]
        out = dev.render(x, sets, volts[ref])[:, 4800:]
        sen = dev.render(x, sets, volts[ref], sense=True)[:, 4800:]
        lv = lambda a: [20 * math.log10(np.std(row - row.mean()) + 1e-12) for row in a]
        o, se = np.array(lv(out)), np.array(lv(sen))
        played = lambda db: 10 ** (db / 20) / np.interp(default, at, 10 ** (db / 20))   # 1 where the player reads the default
        if np.ptp(o) > .1:
            curves.append((i, list(played(o))))
        if np.ptp(se) > .1 and (sense_curve is None or np.ptp(se) > sense_curve[2]):
            sense_curve = (i, list(played(se)), float(np.ptp(se)))
        log(f'  knob {label}: output {np.ptp(o):.1f} dB, sense {np.ptp(se):.1f} dB over its travel')
    return dict(volts=volts, keys=dev.lit(volts) if dev.cells else volts, gains=gains, drives=drives, feedback=bool(feedback), path=path, sense=sense, curves=curves, sense_curve=sense_curve,
                apart=apart, loudest=float(volts[ref]))


def dynamics_words(dev, m):
    lite = dev.lite
    knob_of, laws = [], []
    for key, fallback, derive in (('attack', .01, lambda t: -math.expm1(-1 / (FS * t))), ('release', .1, lambda t: -math.expm1(-1 / (FS * t))),
                                  ('gain', 1.0, float), ('quiescent', lite['quiescent_volts'], float)):
        k, v = dev.law(key, fallback)
        knob_of.append(k), laws.append([derive(u) for u in v])
    k, peak = dev.law('peak_gain', 1.0)
    knob_of.append(k)
    peaks = [peak_svf(lite['peak']['hz'], lite['peak']['q'], g) for g in peak]
    hp = M.svf(*M.rbj_highpass(lite['highpass']['hz'], lite['highpass']['q']))
    assert lite['knots'][0] == 0 and len(lite['knots']) <= KNOTS     # the player's map starts at the rest
    knots = list(lite['knots']) + [lite['knots'][-1] + 1e3] * (KNOTS - len(lite['knots']))
    slopes = list(lite['slopes']) + [0.0] * (KNOTS - len(lite['slopes']))
    base = [float(sum(s * (b - a) for s, a, b in zip(slopes[:j], knots[:j], knots[1:j + 1]))) for j in range(KNOTS)]
    sc = m['sense_curve']
    sense = svf_rows(m['sense']) + [[0, 0, 0, 1, 0, 0]] * (SENSE - len(m['sense']))
    lo, hi = float(m['keys'][0]), float(m['keys'][-1])
    cells = [[-math.expm1(-1 / (FS * c.get('attackSeconds', .01))), -math.expm1(-1 / (FS * c.get('releaseSeconds', .1))), 1 / c.get('darkOhms', 1e7),
              1 / c.get('brightOhms', 1e3) - 1 / c.get('darkOhms', 1e7), 1 / c.get('referenceVolts', 1.), c.get('gamma', 1.)] for c in dev.cells]
    p = [*knob_of, *[v for law in laws for v in law], *[c for r in peaks for c in r], *hp, lite['clip_volts'], lite['diode_volts'],
         lite['diode_sharpness'], sc[0] if sc else M.KNOBS, *(sc[1] if sc else [1.0] * M.CURVE), *knots[:KNOTS], *slopes[:KNOTS], *base,
         lo, 1 / (hi - lo), *np.log2(np.maximum(np.abs(m['gains']), 2 ** -40)), *m['drives'], *[c for r in sense for c in r], len(cells), *[v for r in cells + [[0.0] * 6] * (2 - len(cells)) for v in r],
         *[0.0] * (2 * SENSE + 8)]
    return struct.pack('<I', DYNAMICS | (int(m['feedback']) | len(m['sense']) << 1) << 8 | len(p) << 16) + struct.pack(f'<{len(p)}f', *p)


def blob(dev, m, gain):
    layers = [dynamics_words(dev, m)] + [M.layer_words(dev, {'biquad44': s}) for s in m['path']]
    layers += [struct.pack('<I', M.KNOB | i << 8 | M.CURVE << 16) + struct.pack(f'<{M.CURVE}f', *c) for i, c in m['curves']]
    words = struct.pack('<5I', 0, 1, 0xFFFFFFFF, 0, len(layers)) + b''.join(layers)
    lfo = struct.pack('<6I', 0, 0, 0, 0, M.LFO_KNOBS, M.LFO_KNOBS) + struct.pack(f'<{M.GRID * M.LFO_KNOBS}f', *([0.0] * M.GRID * M.LFO_KNOBS))
    lfo += struct.pack(f'<{M.GRID * M.LFO_KNOBS * 3}f', *([0.0] * M.GRID * M.LFO_KNOBS * 3)) + struct.pack('<3f', 0.0, 0.0, math.log(1 / FS)) + bytes(4 * (3 * M.GRID * M.LFO_KNOBS + 3))
    lfo += struct.pack(f'<{M.GRID * M.SHAPE}f', *([0.0] * M.GRID * M.SHAPE)) + struct.pack('<2f', 0, 0)
    assert len(lfo) == M.LFO_SIZE
    defaults = [k[1] for k in dev.knobs] + [0.0] * (M.KNOBS - len(dev.knobs))
    body = M.HEAD.pack(0, 2, 1, len(words) // 4, 0, len(dev.knobs), gain) + struct.pack(f'<{M.KNOBS}f', *defaults) + lfo \
        + b'\0' * (M.CHIPS * M.CHIP_SIZE) + words
    return struct.pack('<4I', 0x444F4D4C, M.VERSION, len(body), 0) + body


def inputs():
    out = {n: np.fromfile(M.DATA / f'{n}.f32', '<f4').astype(float) for n in CLIPS if (M.DATA / f'{n}.f32').exists()}
    import soundfile
    for n, p in TAKES.items():
        out[n] = soundfile.read(p)[0].astype(float)
    return {n: out[n] for n in CLIPS}


def staircase():
    """1 kHz at -54 .. -6 dBFS in 6 dB steps, 0.5 s each: the gain-reduction curve"""
    t = np.arange(FIT // 2) / FIT
    steps = np.arange(-54, -5, 6)
    return np.concatenate([10 ** (d / 20) * math.sqrt(2) * np.sin(2 * np.pi * 1000 * t) for d in steps]), steps


def burst():
    """1 kHz at -40, -10 for 0.4 s, -40 dBFS again: attack and release"""
    t = np.arange(int(1.6 * FIT)) / FIT
    a = np.where((t >= .4) & (t < .8), 10 ** (-10 / 20), 10 ** (-40 / 20)) * math.sqrt(2)
    return a * np.sin(2 * np.pi * 1000 * t), (int(.4 * FIT), int(.8 * FIT))


def envelope_db(y, rate, at):
    """dB of y over 5 ms from each of `at` seconds"""
    return np.array([M.rms_db(y[int(t * rate):int(t * rate) + rate // 200]) for t in at])


def verify(dev, m, data, host, work, out, log):
    defaults = [k[1] for k in dev.knobs]
    res, shipped = {}, {}
    clips = inputs()
    for n, x in clips.items():
        fy = dev.render(x, [('default', {})], lite=False)[0]
        ly = dev.render(x, [('default', {})])[0]
        py = M.play(host, data, to44(x), defaults, work)
        res[n] = M.rms_db(py[FS:]) - M.rms_db(fy[FIT:FIT + len(py) * FIT // FS - FIT])
        shipped[n] = round(M.rms_db(ly[FIT:]) - M.rms_db(fy[FIT:]), 2)
        if n == 'take-143950':
            M.write_wav(out / f'{dev.profile}-full.wav', fy, FIT), M.write_wav(out / f'{dev.profile}-pedal.wav', py, FS)
    x, steps = staircase()
    fy = dev.render(x, [('default', {})], lite=False)[0]
    py = M.play(host, data, to44(x), defaults, work)
    lvl = lambda y, r: [M.rms_db(y[int((i + .6) * r // 2):int((i + 1) * r // 2)]) for i in range(len(steps))]
    gr = np.array(lvl(py, FS)) - np.array(lvl(fy, FIT))
    lite_gr = np.array(lvl(dev.render(x, [('default', {})])[0], FIT)) - np.array(lvl(fy, FIT))
    xb, (on, off) = burst()
    fb = dev.render(xb, [('default', {})], lite=False)[0]
    pb = M.play(host, data, to44(xb), defaults, work)
    attack, release = np.arange(.41, .795, .01), np.arange(.81, 1.59, .01)          # from 10 ms after each step
    lb = dev.render(xb, [('default', {})])[0]
    gap = lambda at, y=pb, r=FS: round(float(np.max(np.abs(envelope_db(y, r, at) - envelope_db(fb, FIT, at)))), 2)
    curve = dict(zip([int(s) for s in steps], [round(float(v), 2) for v in np.array(lvl(fy, FIT)) - steps]))
    return dict(level_db={k: round(v, 2) for k, v in res.items()}, worst_level_db=round(max(res.values(), key=abs), 2),
                gr_error_db=[round(float(v), 2) for v in gr], shipped_lite_level_db=shipped,
                shipped_lite_gr_db=[round(float(v), 2) for v in lite_gr], worst_gr_db=round(float(np.max(np.abs(gr))), 2),
                full_gain_by_input_db=curve, burst_attack_db=gap(attack), burst_release_db=gap(release),
                shipped_lite_burst_db=[gap(attack, lb, FIT), gap(release, lb, FIT)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--only')
    ap.add_argument('--verify', action='store_true')
    a = ap.parse_args()
    (a.out / 'blobs').mkdir(parents=True, exist_ok=True)
    (a.out / 'renders').mkdir(exist_ok=True)
    global CACHE
    CACHE = a.out / 'render-cache'
    CACHE.mkdir(exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='pack-dyn-', dir=os.environ.get('AUTODYN_SCRATCH')))
    host = work / 'mod_host'
    subprocess.run(['cc', '-std=gnu99', '-O2', M.TREE / 'firmware/gp50/tools/mod_host.c', '-lm', '-o', host], check=True)
    manifest_path = a.out / 'manifest.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {'models': []}
    models = {m['source']: m for m in manifest['models']}
    logf = open(a.out / 'pack.log', 'a')
    def log(s):
        print(s, flush=True), logf.write(s + '\n'), logf.flush()
    for name, kind, path in DEVICES:
        dev = Device(name, kind, path)
        if a.only and dev.profile not in a.only.split(',') and name not in a.only.split(','):
            continue
        log(f'{name} ({dev.profile}, {dev.path} at {REF})')
        m = measure(dev, log)
        data = blob(dev, m, float(np.sign(m['gains'][np.argmax(np.abs(m['gains']))])))
        assert np.all(np.sign(m['gains'][np.abs(m['gains']) > .01]) == np.sign(m['gains'][np.argmax(np.abs(m['gains']))]))
        (a.out / 'blobs' / f'{dev.profile}.mod').write_bytes(data)
        rec = dict(name=name, kind=kind, source=dev.profile, doc=path, file=f'blobs/{dev.profile}.mod', bytes=len(data), state=0,
                   knobs=[(k, int(round(255 * min(max(v, 0), 1)))) for k, v in dev.knobs], feedback=m['feedback'],
                   sections=len(m['path']), sense_sections=len(m['sense']), control=[float(m['volts'][0]), float(m['volts'][-1])])
        if a.verify:
            rec['verify'] = verify(dev, m, data, host, work, a.out / 'renders', log)
            v = rec['verify']
            log(f'  level pedal - Full: worst {v["worst_level_db"]:+.2f} dB {v["level_db"]}')
            log(f'  GR error per input step (-54..-6 dBFS): {v["gr_error_db"]}; Full gain by input {v["full_gain_by_input_db"]}')
            log(f'  the shipped desktop Lite - Full: level {v["shipped_lite_level_db"]}, per step {v["shipped_lite_gr_db"]}')
            log(f'  burst -40/-10/-40 dBFS, envelope pedal - Full worst: attack {v["burst_attack_db"]} dB, release {v["burst_release_db"]} dB; shipped Lite {v["shipped_lite_burst_db"]}')
        models[dev.profile] = rec
        manifest['models'] = sorted(models.values(), key=lambda r: r['source'])
        manifest_path.write_text(json.dumps(manifest, indent=1))
    subprocess.run(['rm', '-rf', work])


if __name__ == '__main__':
    main()
