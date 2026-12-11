#!/usr/bin/env python3
"""Pedal EQ Lites read off Full: each knob plays one state-variable section whose coefficients follow a table of its
positions, the graphic EQ's own form (one section per band, as Zolzer's DAFX peak filter and the RBJ cookbook's peaking
EQ) with the pole and zero damping free, since a slide pot's band narrows as it boosts.

  eq_tables.py BENCH LITE_HOST OUT_DIR SHEET...

Full (PluginBench --live-preview, no power profile, 44.1 kHz) plays an impulse at 17 positions of every knob of the
sheet's Lite file, the others at their defaults. Each position's response over the defaults' is fitted by one Simper
SVF section (Cytomic 2013), starting from its neighbour so the table interpolates. Writes OUT_DIR/json, OUT_DIR/blobs,
manifest.json and cost.jsonl for pack_models.py --lites."""
import json, os, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

FS, SEG, AT, AMP, POINTS, SECTIONS, TAIL = 44100, 32768, 1024, .01, 17, 8, 16384
GRID = np.geomspace(5, 18000, 340)
LO, HI = np.r_[np.log(5), -7, -7, -14, -14], np.r_[np.log(20000), 5, 5, 7, 7]


def render(bench, sheet, ids, rows, work):
    """Full's impulse response at every row of knob positions, in dB on GRID (1/24 octave power means)."""
    x = np.zeros(SEG * len(rows), '<f4')
    x[AT::SEG] = AMP
    x.tofile(work / 'in.f32')
    np.zeros_like(x).tofile(work / 'z.f32')
    (work / 's.csv').write_text(','.join(ids) + '\n' + ''.join(','.join(f'{v:.6f}' for v in r) + '\n' for r in rows))
    out = []
    for name in ('in', 'z'):  # the silent run takes out the DC start
        subprocess.run(['nice', '-n', '19', bench, sheet, '--calibration-render', work / f'{name}.f32', work / f'{name}.out', '--live-preview',
                        '--power-profile', 'off', '--rate', str(FS), '--reset-every', str(SEG), '--knob-schedule', work / 's.csv'],
                       env=dict(os.environ, HOME=str(work)), check=True, capture_output=True)
        out.append(np.fromfile(work / f'{name}.out', '<f4').astype(float))
    ir = (out[0] - out[1]).reshape(len(rows), SEG)[:, AT:AT + TAIL] / AMP
    power, hz = np.abs(np.fft.rfft(ir, axis=1)) ** 2, np.fft.rfftfreq(TAIL, 1 / FS)
    bands = [(hz >= f * 2 ** (-1 / 48)) & (hz <= f * 2 ** (1 / 48)) for f in GRID]
    return np.array([[10 * np.log10(p[b].mean() if b.sum() > 1 else np.interp(f, hz, p)) for b, f in zip(bands, GRID)] for p in power])


def section_db(v):
    """(hz, pole k, zero k, m0, m2): (m0 (s^2 + kz s + 1) + m2) / (s^2 + kp s + 1) through the bilinear transform at FS."""
    s = 1j * np.tan(np.pi * GRID / FS) / np.tan(np.pi * v[0] / FS)
    return 20 * np.log10(np.abs((v[3] * (s * s + v[2] * s + 1) + v[4]) / (s * s + v[1] * s + 1)))


def table(target, start):
    """One section per position, each starting from (and held near) its neighbour's, outward from `start`."""
    values = lambda x: np.r_[np.exp(x[:4]), np.exp(x[3]) * np.expm1(x[4])]  # m0 + m2 > 0: no zero in the right half
    xs = [None] * len(target)
    for order in (range(start, len(target)), range(start - 1, -1, -1)):
        prev = np.r_[np.log(1000.), 0., 0., 0., 0.] if xs[start] is None else xs[start]
        for i in order:
            p0 = np.clip(prev, LO + 1e-6, HI - 1e-6)
            prev = xs[i] = least_squares(lambda x: np.r_[section_db(values(x)) - target[i], .3 * (x - p0)], p0, bounds=(LO, HI)).x
    if 0 < start < len(target) - 1 and np.abs(target[start]).max() < .01:  # plays 1 at any frequency: take its neighbours'
        x = (xs[start - 1] + xs[start + 1]) / 2
        xs[start] = np.r_[x[0], x[1], x[1], 0., 0.]
    return [values(x) for x in xs]


def main():
    bench, host, out, sheets = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), [Path(s) for s in sys.argv[4:]]
    for d in ('json', 'blobs'):
        (out / d).mkdir(parents=True, exist_ok=True)
    manifest = []
    for sheet in sheets:
        doc = json.loads(sheet.read_text())
        section = doc['profileSections'][0]
        root = next(p for p in sheet.parents if p.name == 'schematics')
        lite = json.loads(next(p for d in ('power-profiles-next', 'power-profiles') if (p := root / d / section['model']['file']).exists()).read_text())
        knobs = lite['knobs'][:SECTIONS * 2]
        label = {(c.get('properties', {}).get('label') or c['id']): c['id'] for c in doc['components']}
        defaults = [k['default'] for k in knobs]
        rows = [defaults] + [[i / (POINTS - 1) if j == k else d for j, d in enumerate(defaults)] for k in range(len(knobs)) for i in range(POINTS)]
        with tempfile.TemporaryDirectory(dir=out) as work:
            db = render(bench, sheet, [label[k['name']] for k in knobs], rows, Path(work))
        # The defaults' own response takes a section where the last layer has room, else rides on the first knob's.
        fold = len(knobs) % SECTIONS == 0
        sections = [] if fold else [table(db[:1], 0) * 2]
        for k, knob in enumerate(knobs):
            target = db[1 + k * POINTS:1 + (k + 1) * POINTS] - (0 if fold and k == 0 else db[0])
            sections.append(table(target, round(knob['default'] * (POINTS - 1))))
        sections = [{'type': 'peak', 'b0': 1., 'table_knob': k if fold else max(k - 1, 0), 'table': [[float(v) for v in p] for p in points]}
                    for k, points in enumerate(sections)]
        layers = [{'layer_mode': 'biquad', 'biquad_enabled': True, 'fir_enabled': False, 'clip_enabled': False, 'branch_gain': [1.],
                   'branch_bias': [0.], 'fir_taps': [[0.]], 'output_gain': 1., 'biquad_sections': sections[at:at + SECTIONS]}
                  for at in range(0, len(sections), SECTIONS)]
        stem = Path(section['model']['file']).stem
        (out / 'json' / f'{stem}.json').write_text(json.dumps({'branches': 1, 'kernel_size': 1, 'num_layers': len(layers),
                                                                'layer_pattern': ['biquad'] * len(layers), 'gain_scale': lite.get('gain_scale', 1),
                                                                'knobs': [{'name': k['name'], 'default': k['default'], 'curve': [0., 1.]} for k in knobs],
                                                                'layers': layers}))
        refused = subprocess.run([host, 'export', str(FS), out / 'blobs', out / 'json' / f'{stem}.json'], capture_output=True, text=True, check=True).stdout
        if refused.strip():
            sys.exit(refused)
        manifest.append({'name': stem, 'type': 'EQ', 'doc': str(sheet.relative_to(root.parent)), 'section': section['id'], 'slots': 0})
    (out / 'manifest.json').write_text(json.dumps({'recipe': 'eq_tables.py', 'models': manifest}, indent=1))
    (out / 'cost.jsonl').touch()


if __name__ == '__main__':
    main()
