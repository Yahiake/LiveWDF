#!/usr/bin/env python3
"""Fits and scores the `wave-shapers` Lite against ngspice runs of the Minimoog oscillator board export (teacher until the
engine plays the board). Files in $VOICELITE_OSC (o_<name>.txt: t saw t tri t rect t ramp at 384 kHz; sweep.txt pitch law).
usage: fit_osc.py fit|eval|sync  -> wave-shapers.json, eval-wave-shapers.txt, eval-sync.txt, wav/<case>-{teacher,lite}.wav"""
import json, os, pathlib, sys, wave
import numpy as np
import torch
from scipy.signal import resample_poly
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from modules.wave_shapers import WaveShapers  # noqa: E402

D = pathlib.Path(os.environ.get('VOICELITE_OSC', os.path.expanduser('~/Documents/livewdf-power-profile-data/synth-modules-2026-12-08/osc-util')))
LAW = pathlib.Path(os.path.expanduser('~/Documents/livewdf-power-profile-data/minimoog-2026-12-08/sweep.txt'))
GRID = {'n30w179': 30, 'n48w179': 48, 'n72w179': 72, 'n96w179': 96}
WIDTHS = {'n48w019': 0.19, 'n48w179': 1.79, 'n48w339': 3.39}
HELD = {'n42w019': (42, 0.19, 3), 'n66w019': (66, 0.19, 3), 'n90w019': (90, 0.19, 3), 'n48w100': (48, 1.0, 3), 'n60r4': (60, 0.19, 4)}
FS = 48000


def teacher(name):
    a = np.loadtxt(D / f'o_{name}.txt')
    return a[:, 0], a[:, 1], a[:, 3], a[:, 5]


def fit():
    global GRID
    GRID = {n: v for n, v in GRID.items() if (D / f'o_{n}.txt').exists()}
    law = sorted((int(l.split()[0]), float(l.split()[2])) for l in LAW.read_text().splitlines())
    sh = {n: WaveShapers.shape(*teacher(n)) for n in GRID}
    du = {n: WaveShapers.shape(*teacher(n))['duty'] for n in WIDTHS}
    pw1 = np.polyfit(list(WIDTHS.values()), [du[n] for n in WIDTHS], 1)[0]
    keys = ['saw_j', 'saw_k', 'tri_j', 'tri_k', 'pul_hi', 'pul_lo']
    p = {'law_v': [(n - 36) / 12 for n, _ in law], 'law_l2f': [float(np.log2(f)) for _, f in law],
         'grid': [(GRID[n] - 36) / 12 for n in GRID], 'pw1': [float(pw1)] * len(GRID),
         'pw0': [float(sh[n]['duty'] - pw1 * 1.79) for n in GRID],
         'saw_u': [sh[n]['saw_u'].tolist() for n in GRID], 'tri_u': [sh[n]['tri_u'].tolist() for n in GRID],
         # saw-tri lug: triangle through 750 + 10K, saw through 2245 (R34||R33) + 47K, unloaded (spec spot 14)
         'shark_tri': (1 / 10750) / (1 / 10750 + 1 / 49245), 'shark_saw': (1 / 49245) / (1 / 10750 + 1 / 49245)}
    for k in keys:
        p[k] = [float(sh[n][k]) for n in GRID]
    m = WaveShapers().load({'params': p})
    json.dump(m.export(), open(D / 'wave-shapers.json', 'w'))
    return m


def harmonics(y, fs, f0, periodic=False):
    """Harmonic levels (dB V peak) to 20 kHz by projection at the exact f0 (rectangular over whole periods, else Hann),
    and the power outside harmonics below 20 kHz in dB re the harmonic power (Hann spectrum)."""
    n = np.arange(len(y))
    w = np.ones(len(y)) if periodic else np.hanning(len(y))
    y = y - np.sum(y * w) / w.sum()
    k = np.arange(1, int(20000 / f0) + 1)
    E = np.exp(-2j * np.pi * np.outer(k, n) * f0 / fs)
    H = 2 * np.abs(E @ (y * w)) / w.sum()
    S = np.abs(np.fft.rfft(y * np.hanning(len(y)))) ** 2
    fr = np.fft.rfftfreq(len(y), 1 / fs)
    harm = np.zeros(len(fr), bool)
    for j in range(1, int(fs / 2 / f0) + 1):
        harm |= np.abs(fr - j * f0) < 3 * fs / len(y)
    band = (fr < 20000) & (fr > 20)
    return 20 * np.log10(H + 1e-12), 10 * np.log10(S[~harm & band].sum() / S[harm & band].sum() + 1e-30)


def wav(path, y):
    with wave.open(str(path), 'wb') as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(FS)
        w.writeframes((np.clip(y / 5.0, -1, 1) * 32767).astype('<i2').tobytes())


def evaluate(m):
    rows, lines = [], []
    os.makedirs(D / 'wav', exist_ok=True)
    for name, (note, width, rng) in HELD.items():
        if not (D / f'o_{name}.txt').exists():
            continue
        t, saw, tri, rect = teacher(name)
        tr = WaveShapers.periods(t, saw)[2:]
        f0 = 1 / np.median(np.diff(tr))
        sel = (t >= tr[0]) & (t < tr[0] + (len(tr) - 1) / f0)
        N = int(round(0.5 * FS))
        v = torch.full((1, N), (note - 36) / 12, dtype=torch.float64)
        out, _ = m({'pitch': v, 'width': torch.full_like(v, width)}, {'range': torch.full_like(v, rng / 5)})
        flite = 2 ** np.interp((note - 36) / 12 + (rng - 3), m.p['law_v'], m.p['law_l2f'])
        cents = 1200 * np.log2(flite / f0)
        for wname, ty in (('saw', saw), ('tri', tri), ('pulse', rect)):
            yl = out[wname][0].numpy()
            nper = int(len(yl) * flite / FS)
            yl = yl[int(FS * 0.05):int(FS * 0.05) + int(round((nper - 30) * FS / flite))]
            ht, at = harmonics(ty[sel], 1 / (t[1] - t[0]), f0, True)
            tp = ((t[sel] - tr[0]) * f0) % 1.0
            o = np.argsort(tp)
            naive = np.interp((np.arange(N) * f0 / FS) % 1.0, tp[o], ty[sel][o])
            _, at48 = harmonics(naive[int(FS * 0.05):], FS, f0)
            hl, al = harmonics(yl, FS, flite)
            k = min(len(ht), len(hl))
            err = hl[:k] - ht[:k]
            big = ht[:k] > np.max(ht[:k]) - 40
            lvl = 10 * np.log10(np.var(yl) / np.var(ty[sel]))
            hw = np.hanning(len(yl))
            dc = np.sum(yl * hw) / hw.sum() - ty[sel].mean()
            rows.append((name, wname, cents, np.median(np.abs(err[big])), np.max(np.abs(err[big])), lvl, al, at48, dc))
            if wname in ('saw', 'tri') or name == 'n48w100':
                tw = resample_poly(ty[sel], 1, 8)
                wav(D / 'wav' / f'{name}-{wname}-teacher.wav', tw)
                wav(D / 'wav' / f'{name}-{wname}-lite.wav', out[wname][0].numpy()[int(FS * 0.05):int(FS * 0.05) + len(tw)])
    lines.append('case wave cents |harm err| median/max dB (harmonics within 40 dB of the strongest) level dB alias dBc lite / Full point-sampled at 48 kHz, DC V')
    for r in rows:
        lines.append(f'{r[0]:8s} {r[1]:5s} {r[2]:+6.2f}c  {r[3]:.3f}/{r[4]:.2f} dB  lvl {r[5]:+.3f} dB  alias {r[6]:.1f} / {r[7]:.1f} dBc  dc {r[8]:+.4f} V')
    a = np.array([r[2:6] for r in rows], float)
    lines.append(f'MEDIAN cents {np.median(np.abs(a[:, 0])):.2f}  harm {np.median(a[:, 1]):.3f} dB  level {np.median(np.abs(a[:, 3])):.3f} dB')
    worst = sorted(rows, key=lambda r: -r[4])[:5]
    lines.append('WORST5 harm max: ' + ', '.join(f'{r[0]}/{r[1]} {r[4]:.2f} dB' for r in worst))
    (D / 'eval-wave-shapers.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))




def sync_eval():
    """Hard sync (syncrun.sh: osc 2 reset diode-ORed to osc 1's). Master = the fitted wave-shapers at note 48; the slave's
    free-running pitch from its ramp slope, the reset delay from the master-to-slave reset times; scored at the master
    period (the synced output repeats with it)."""
    from modules.sync import Sync
    blk = json.load(open(D / 'wave-shapers.json'))
    m = WaveShapers().load(blk)
    lines = ['case wave |harm err| median/max dB (within 40 dB) level dB alias dBc lite / Full point-sampled']
    for name in ('p89', 'H_p70e'):
        if not (D / f's_{name}.txt').exists():
            continue
        a = np.loadtxt(D / f's_{name}.txt')
        t, saw1, saw2, tri2, rect2, ramp2 = a[:, 0], a[:, 1], a[:, 3], a[:, 5], a[:, 7], a[:, 11]
        tm = WaveShapers.periods(t, saw1)[2:]
        f0 = 1 / np.median(np.diff(tm))
        jump = np.where(np.diff(saw2) > 0.5)[0]
        ts = t[jump] + (t[1] - t[0]) * 0.5
        delay = np.median([ts[ts >= x][0] - x for x in tm if np.any(ts >= x)])
        slope = np.median(np.diff(ramp2)[np.abs(np.diff(ramp2)) < 0.05]) / (t[1] - t[0])
        lo = np.percentile(ramp2, 0.5)
        free = abs(slope) / 3.95
        vs = float(np.interp(np.log2(free), m.p['law_l2f'], m.p['law_v']))
        blk2 = json.loads(json.dumps(blk))
        blk2['params']['delay_s'] = float(delay)
        s = Sync().load(blk2)
        N = int(0.25 * FS)
        rng = 4 if name.endswith('e') else 3
        vm = float(np.interp(np.log2(f0), m.p['law_l2f'], m.p['law_v']))
        mv = torch.full((1, N), vm, dtype=torch.float64)
        _, st = m({'pitch': mv, 'width': mv * 0 - 1.0}, {'range': mv * 0 + 0.6})
        ev = st['events']
        sync = torch.zeros(1, N, dtype=torch.float64)
        sync[ev['b'], ev['n']] = ev['d']
        vsl = torch.full((1, N), vs - (rng - 3), dtype=torch.float64)
        out, _ = s({'pitch': vsl, 'width': vsl * 0 - 1.0, 'sync': sync}, {'range': vsl * 0 + rng / 5})
        fl = 2 ** np.interp(vm, m.p['law_v'], m.p['law_l2f'])
        sel = (t >= tm[0]) & (t < tm[-1])
        lines.append(f'{name}: master {f0:.2f} Hz (lite {fl:.2f}), slave free {free:.2f} Hz (ratio {free / f0:.3f}), reset delay {delay * 1e6:.2f} us, slave ramp bottom {lo:.3f} V')
        for wname, ty in (('saw', saw2), ('tri', tri2), ('pulse', rect2)):
            yl = out[wname][0].numpy()[int(0.03 * FS):]
            ht, _ = harmonics(ty[sel], 1 / (t[1] - t[0]), f0, True)
            hl, al = harmonics(yl, FS, fl)
            tp = ((t[sel] - tm[0]) * f0) % 1.0
            o = np.argsort(tp)
            _, at = harmonics(np.interp((np.arange(N) * f0 / FS) % 1.0, tp[o], ty[sel][o]), FS, f0)
            k = min(len(ht), len(hl))
            big = ht[:k] > np.max(ht[:k]) - 40
            err = np.abs(hl[:k] - ht[:k])[big]
            lvl = 10 * np.log10(np.var(yl) / np.var(ty[sel]))
            lines.append(f'  {wname:5s} {np.median(err):.3f}/{np.max(err):.2f} dB  lvl {lvl:+.3f} dB  alias {al:.1f} / {at:.1f} dBc')
            if name.startswith('H_'):
                wav(D / 'wav' / f'sync-{name}-{wname}-teacher.wav', resample_poly(ty[sel], 1, 8))
                wav(D / 'wav' / f'sync-{name}-{wname}-lite.wav', yl[:len(resample_poly(ty[sel], 1, 8))])
    (D / 'eval-sync.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    torch.set_num_threads(4)
    if sys.argv[1:] == ['sync']:
        sync_eval()
    else:
        m = fit()
        if sys.argv[1:] == ['eval']:
            evaluate(m)
