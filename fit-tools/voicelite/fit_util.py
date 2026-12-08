#!/usr/bin/env python3
"""Fits and scores the utility module Lites against their teachers in $VOICELITE_OSC (see the data README):
mixer (ngspice m_ac.txt, m_tr.txt), glide and sample-hold (engine renders g_*.npz), noise (ngspice nacd.txt AC + ntr.txt
trnoise transient), lfo (ngspice l_*.txt). H_* cases are held out.
usage: fit_util.py mixer|glide|noise|lfo  -> <type>.json, eval-<type>.txt, wav/<type>-*.wav"""
import json, math, os, pathlib, sys, wave
import numpy as np
import torch
from scipy.optimize import curve_fit, least_squares
from scipy.signal import welch, resample_poly
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from modules.mixer import Mixer, POT  # noqa: E402
from modules.glide import Glide, SampleHold, track  # noqa: E402
from modules.noise import Noise  # noqa: E402
from modules.lfo import Lfo  # noqa: E402

D = pathlib.Path(os.environ.get('VOICELITE_OSC', os.path.expanduser('~/Documents/livewdf-power-profile-data/synth-modules-2026-12-08/osc-util')))
FS = 48000
T = lambda x: torch.as_tensor(np.asarray(x, dtype=float)[None])


def wav(path, y, full=5.0):
    with wave.open(str(path), 'wb') as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(FS)
        w.writeframes((np.clip(np.asarray(y) / full, -1, 1) * 32767).astype('<i2').tobytes())


def done(name, lines):
    (D / f'eval-{name}.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def mixer():
    ac = np.loadtxt(D / 'm_ac.txt')
    RS = [2245.0, 750.0, 2673.0, 2673.0]
    held = lambda p: p in (0.4, 0.9)

    def model(rload, others, p):
        k = {f'vol{i + 1}': T([p if i == 0 else 0.5]) for i in range(4)} | {f'on{i + 1}': T([1.0 if i == 0 or (others and i < 3) else 0.0]) for i in range(4)}
        m = Mixer().load({'params': {'rs': RS, 'rm': [33e3] * 4, 'rload': rload}})
        return float(m.linear({f'in{i + 1}': T([1.0 if i == 0 else 0.0]) for i in range(4)}, k)[0, 0])
    g = np.hypot(ac[:, 2], ac[:, 3])
    fitset = [i for i in range(len(ac)) if not held(ac[i, 1]) and ac[i, 1] > 0]
    r = least_squares(lambda x: [20 * np.log10(model(x[0], ac[i, 0], ac[i, 1]) / g[i]) for i in fitset], [470.0], bounds=([1], [1e5]))
    rload = float(r.x[0])
    lines = [f'mixer: FAIN load fitted {rload:.1f} ohm (AC 1 kHz); gain FAIN/V1 per VOLUME 1 position, others on/off']
    errs = []
    for i in range(len(ac)):
        if ac[i, 1] == 0:
            continue
        e = 20 * np.log10(model(rload, ac[i, 0], ac[i, 1]) / g[i])
        errs.append((held(ac[i, 1]), e))
        lines.append(f'  others {"on " if ac[i, 0] else "off"} vol {ac[i, 1]:.2f}: teacher {20 * np.log10(g[i]):7.2f} dB  lite err {e:+.3f} dB{"  (held out)" if held(ac[i, 1]) else ""}')
    p = {'rs': RS, 'rm': [33e3] * 4, 'rload': rload, 'vk': 0.0, 'a': 2.0}
    tr = np.loadtxt(D / 'm_tr.txt')
    t, fain, s0 = tr[:, 0], tr[:, 1], tr[:, 3]
    m = Mixer().load({'params': p})
    k = {f'vol{i + 1}': T(np.ones(len(t))) for i in range(4)} | {f'on{i + 1}': T(np.full(len(t), 1.0 if i < 3 else 0.0)) for i in range(4)}
    lin = m.linear({f'in{i + 1}': T(s0 if i < 3 else 0 * s0) for i in range(4)}, k)[0].numpy()
    # static curve: per 220 Hz period, peak of FAIN against peak of the linear prediction (C27 settles in the first 50 ms)
    sel = t > 0.06
    per = int(round(1 / 220 / (t[1] - t[0])))
    pk_l = np.array([np.max(np.abs(lin[sel][i:i + per])) for i in range(0, sel.sum() - per, per)])
    pk_t = np.array([np.max(np.abs(fain[sel][i:i + per] - np.mean(fain[sel][i:i + per]))) for i in range(0, sel.sum() - per, per)])
    comp = 20 * np.log10(pk_t / pk_l)
    lines.append(f'level ramp (3 sources in phase, 0..8 V, volumes full): FAIN peak / linear peak at linear peak {pk_l[len(pk_l) // 4]:.3f}/{pk_l[len(pk_l) // 2]:.3f}/{pk_l[-1]:.3f} V: '
                 f'{comp[len(comp) // 4]:+.3f}/{comp[len(comp) // 2]:+.3f}/{comp[-1]:+.3f} dB')
    if comp[-1] < -0.5:
        f = lambda x, vk, a: 20 * np.log10(1 / (1 + (x / vk) ** a) ** (1 / a))
        (vk, a), _ = curve_fit(f, pk_l, comp, p0=(pk_l[-1], 2.0), maxfev=20000)
        p.update(vk=float(vk), a=float(a))
        lines.append(f'overdrive fitted: vk {vk:.4f} V, a {a:.2f}; residual max {np.max(np.abs(f(pk_l, vk, a) - comp)):.3f} dB')
    else:
        lines.append('no overdrive at FAIN up to the ramp top: the mixer is linear (vk = 0); the ladder input pair overdrives (ladder4)')
    held_e = [abs(e) for h, e in errs if h]
    lines.append(f'MEDIAN |level err| {np.median([abs(e) for _, e in errs]):.3f} dB, held-out median {np.median(held_e):.3f} dB worst {max(held_e):.3f} dB')
    json.dump(Mixer().load({'params': p}).export(), open(D / 'mixer.json', 'w'))
    y = Mixer().load({'params': p})({f'in{i + 1}': T(s0 if i < 3 else 0 * s0) for i in range(4)}, k)[0]['out'][0].numpy()
    os.makedirs(D / 'wav', exist_ok=True)
    wav(D / 'wav' / 'mixer-ramp-teacher.wav', resample_poly(fain - np.mean(fain[sel]), 1, 4), 0.2)
    wav(D / 'wav' / 'mixer-ramp-lite.wav', resample_poly(y, 1, 4), 0.2)
    done('mixer', lines)


def glide():
    cases = {f.stem[2:]: np.load(f) for f in sorted(D.glob('g_*.npz'))}
    CASE = {'p30': 0.3, 'p50': 0.5, 'p70': 0.7, 'p90': 0.9, 'H_p40': 0.4, 'H_p80': 0.8, 'H_p15': 0.15}
    t0 = 0.05
    fit, lines = [], []
    for name, pos in CASE.items():
        if name not in cases:
            continue
        y = cases[name]['out']
        t = np.arange(len(y)) / FS
        sec = len(y) / FS
        i = (t > t0 + 1 / FS) & (t < sec / 2)
        f = lambda x, a, b, tau: a + (b - a) * np.exp(-x / tau)
        (a, b, tau), _ = curve_fit(f, t[i] - t0, y[i], p0=(2.0, 0.0, 0.1), maxfev=20000)
        r = 5e6 * min(max((10 ** pos - 1) / 9, 1e-4), 1.0)
        fit.append((name, pos, r, tau, a))
        lines.append(f'{name}: R {r:.0f} ohm tau {tau * 1e3:.2f} ms asymptote {a:.4f} V')
    tr = np.array([(r, tau) for n, _, r, tau, _ in fit if not n.startswith('H_')])
    c, r0c = np.polyfit(tr[:, 0], tr[:, 1], 1)
    off = cases['off']['out'] if 'off' in cases else None
    y0 = cases['p30']['out']
    gain = 1.0
    offset = float(np.median(y0[int(0.04 * FS):int(0.049 * FS)]))
    tau_off = 1e-4
    if off is not None:
        t = np.arange(len(off)) / FS
        j = (t > t0) & (t < t0 + 0.01)
        tau_off = max(float(np.sum(2.0 + offset - off[j]) / FS / 2.0), 1e-5)
    p = {'c': float(c), 'r0': float(r0c / c), 'tau_off': tau_off, 'gain': gain, 'offset': offset, 'step': 0.0, 'droop': 0.0}
    sh = cases.get('sh')
    if sh is not None:
        t = np.arange(len(sh['out'])) / FS
        gate = np.where((t * 40) % 1.0 < 0.1, 1.0, -1.0)
        hold = (gate < 0) & (np.roll(gate, 1) < 0) & (np.roll(gate, 2) < 0)
        ends = np.where((gate[1:] > 0) & (gate[:-1] < 0))[0]
        starts = np.where((gate[1:] < 0) & (gate[:-1] > 0))[0]
        steps, droops = [], []
        for s in starts[1:-1]:
            e = ends[ends > s][0]
            seg = sh['out'][s + 2:e]
            droops.append(np.polyfit(np.arange(len(seg)) / FS, seg, 1)[0])
            steps.append(sh['out'][s + 2] - sh['key'][s] - offset)
        p['droop'], p['step'] = float(np.median(droops)), float(np.median(steps))
        lines.append(f'sample-hold (40 Hz clock): hold step {p["step"] * 1e6:.1f} uV, droop {p["droop"] * 1e3:.4f} mV/s')
    m = Glide().load({'params': p})
    lines.append('params ' + json.dumps({k: round(v, 9) for k, v in p.items()}))
    terr, lerr = [], []
    os.makedirs(D / 'wav', exist_ok=True)
    for name, pos, r, tau, a in fit:
        y = cases[name]['out']
        n = len(y)
        key = cases[name]['key']
        gate = np.where(np.arange(n) / FS >= 0.01, 10.0, -10.0)
        yl = m({'pitch': T(key), 'gate': T(gate)}, {'glide': T(np.full(n, pos)), 'glide_sw': T(np.ones(n))})[0]['out'][0].numpy()
        tl = m.p['c'] * (r + m.p['r0'])
        e = 100 * (tl - tau) / tau
        mx = 1e3 * np.max(np.abs(yl - y))
        lines.append(f'{name}: tau err {e:+.2f}%  max |out err| {mx:.2f} mV')
        if name.startswith('H_'):
            terr.append(abs(e)), lerr.append(mx)
            wav(D / 'wav' / f'glide-{name}-teacher.wav', y), wav(D / 'wav' / f'glide-{name}-lite.wav', yl)
    if 'H_sh' in cases:
        h = cases['H_sh']
        n = len(h['out'])
        t = np.arange(n) / FS
        gate = np.where((t * 27) % 1.0 < 0.1, 10.0, -10.0)
        s = SampleHold().load({'params': p})
        yl = s({'in': T(h['key']), 'clock': T(gate)}, {})[0]['out'][0].numpy()
        mx = 1e3 * np.max(np.abs(yl - h['out']))
        lines.append(f'H_sh (27 Hz clock, 4.5 Hz sine): max |out err| {mx:.3f} mV, held values median err {1e3 * np.median(np.abs(yl - h["out"])):.4f} mV')
        wav(D / 'wav' / 'sample-hold-H_sh-teacher.wav', h['out']), wav(D / 'wav' / 'sample-hold-H_sh-lite.wav', yl)
    lines.append(f'HELD-OUT glide tau err median {np.median(terr):.2f}% worst {np.max(terr):.2f}%; max out err median {np.median(lerr):.2f} mV')
    json.dump(m.export(), open(D / 'glide.json', 'w'))
    json.dump(dict(SampleHold().load({'params': p}).export()), open(D / 'sample-hold.json', 'w'))
    done('glide', lines)


def noise():
    a = np.loadtxt(D / 'nacd.txt')
    f = a[:, 0]
    mags = {k: np.hypot(a[:, 1 + 3 * i], a[:, 2 + 3 * i]) for i, k in enumerate(('white', 'pink', 'red'))}
    # density: trnoise amplitude (V rms per 1/384000 s sample) -> V/sqrt(Hz); the Lite's sigma is the same density at 48 kHz
    na, nt = 37.7e-3, 1 / 384000
    dens = na * math.sqrt(2 * nt)
    p = {'sigma': dens * math.sqrt(FS / 2), 'seed': 1}
    lines = [f'noise source density {dens * 1e6:.2f} uV/sqrt(Hz) -> sigma {p["sigma"] * 1e3:.3f} mV per 48 kHz sample']
    for k, mag in mags.items():
        sos, med, mx = Noise.fit_sos(f, mag)
        p[k] = sos.tolist()
        s = (f > 100) & (f < 10000)
        lines.append(f'{k}: SOS fit to the AC magnitude 5 Hz-20 kHz: median {med:.3f} dB worst {mx:.3f} dB; teacher slope 100 Hz-10 kHz {np.polyfit(np.log2(f[s]), 20 * np.log10(mag[s]), 1)[0]:+.2f} dB/oct')
    m = Noise().load({'params': p})
    out, _ = m({}, {}, n=FS * 4)
    tr = np.loadtxt(D / 'ntr.txt')
    fs_t = 1 / (tr[1, 0] - tr[0, 0])
    bands = np.geomspace(20, 20000, 31)
    errs = []
    for i, k in enumerate(('white', 'pink', 'red')):
        ft, pt = welch(tr[int(0.2 * fs_t):, 1 + 2 * i], fs_t, nperseg=16384)
        fl, pl = welch(out[k][0].numpy(), FS, nperseg=2048)
        e = []
        for lo, hi in zip(bands[:-1], bands[1:]):
            bt = np.trapz(pt[(ft >= lo) & (ft < hi)], ft[(ft >= lo) & (ft < hi)])
            bl = np.trapz(pl[(fl >= lo) & (fl < hi)], fl[(fl >= lo) & (fl < hi)])
            if bt > 0 and bl > 0:
                e.append(10 * np.log10(bl / bt))
        e = np.array(e)
        rms_t = np.sqrt(np.trapz(pt[(ft > 20) & (ft < 20000)], ft[(ft > 20) & (ft < 20000)]))
        rms_l = np.sqrt(np.trapz(pl[(fl > 20) & (fl < 20000)], fl[(fl > 20) & (fl < 20000)]))
        errs += list(np.abs(e))
        lines.append(f'{k}: third-octave band level err vs the trnoise transient median {np.median(np.abs(e)):.2f} dB worst {np.max(np.abs(e)):.2f} dB; '
                     f'rms 20-20k teacher {rms_t * 1e3:.1f} mV lite {rms_l * 1e3:.1f} mV ({20 * np.log10(rms_l / rms_t):+.2f} dB)')
        os.makedirs(D / 'wav', exist_ok=True)
        wav(D / 'wav' / f'noise-{k}-teacher.wav', resample_poly(tr[int(0.2 * fs_t):, 1 + 2 * i], 1, 8), 3.0)
        wav(D / 'wav' / f'noise-{k}-lite.wav', out[k][0].numpy()[:FS], 3.0)
    lines.append(f'MEDIAN band err {np.median(errs):.2f} dB; band estimates carry ~0.5 dB of Welch variance from the 1 s teacher')
    json.dump(m.export(), open(D / 'noise.json', 'w'))
    done('noise', lines)


def lfo():
    CASE = {'p10': 0.1, 'p30': 0.3, 'p50': 0.5, 'p70': 0.7, 'p90': 0.9, 'H_p20': 0.2, 'H_p60': 0.6, 'H_p85': 0.85}
    meas = {}
    for name, pos in CASE.items():
        if not (D / f'l_{name}.txt').exists():
            continue
        a = np.loadtxt(D / f'l_{name}.txt')
        t, tri, sq = a[:, 0], a[:, 1], a[:, 3]
        up = np.where((sq[1:] > 0) & (sq[:-1] <= 0))[0]
        tu = t[up] + (t[up + 1] - t[up]) * (-sq[up]) / (sq[up + 1] - sq[up])
        dn = np.where((sq[1:] < 0) & (sq[:-1] >= 0))[0]
        P = np.median(np.diff(tu[1:]))
        k = (t > tu[1]) & (t < tu[-1])
        hi, lo = np.median(sq[k & (sq > 0)]), np.median(sq[k & (sq < 0)])
        ph = ((t[dn] - tu[1]) / P) % 1.0
        meas[name] = dict(pos=pos, P=P, hi=hi, lo=lo, thi=np.max(tri[k]), tlo=np.min(tri[k]), c=float(np.median(ph[t[dn] > tu[1]])), t=t, tri=tri, sq=sq, t0=tu[1])
    fitn = [n for n in meas if not n.startswith('H_')]
    pos = np.array([meas[n]['pos'] for n in fitn])
    lp = np.array([np.log2(meas[n]['P']) for n in fitn])
    # the period is 4 C R2/R3 (R1 + R(pos)): fit c4 and r1 on the log taper, then table it on a fine knob grid
    r = lambda q: 1e6 * np.clip((10 ** q - 1) / 9, 1e-4, 1.0)
    (c4, r1), _ = curve_fit(lambda q, c4, r1: np.log2(c4 * (r1 + r(q))), pos, lp, p0=(2e-6, 1e4))
    kn = np.linspace(0, 1, 33)
    p = {'rate_k': kn.tolist(), 'log2_period': np.log2(c4 * (r1 + r(kn))).tolist()}
    for key in ('hi', 'lo', 'thi', 'tlo', 'c'):
        p[key] = float(np.median([meas[n][key] for n in fitn]))
    m = Lfo().load({'params': p})
    lines = [f'lfo: period = {c4:.4e} * ({r1:.1f} + R(rate)); levels sq {p["hi"]:.3f}/{p["lo"]:.3f} V, tri {p["thi"]:.3f}/{p["tlo"]:.3f} V, fall edge at phase {p["c"]:.4f}']
    terr, lerr = [], []
    os.makedirs(D / 'wav', exist_ok=True)
    for name, ms in meas.items():
        Pl = 2 ** np.interp(ms['pos'], p['rate_k'], p['log2_period'])
        e = 100 * (Pl - ms['P']) / ms['P']
        lv = 20 * np.log10((p['thi'] - p['tlo']) / (ms['thi'] - ms['tlo']))
        lines.append(f'{name}: period {ms["P"] * 1e3:.2f} ms err {e:+.3f}%  tri p-p err {lv:+.3f} dB  sq p-p err {20 * np.log10((p["hi"] - p["lo"]) / (ms["hi"] - ms["lo"])):+.3f} dB')
        if name.startswith('H_'):
            terr.append(abs(e)), lerr.append(abs(lv))
            n = int(len(ms['t']) / 2)
            tl = np.arange(int((ms['t'][-1] - ms['t0']) * FS)) / FS
            out, _ = m({}, {'rate': T(np.full(len(tl), ms['pos']))})
            sel = ms['t'] >= ms['t0']
            wav(D / 'wav' / f'lfo-{name}-teacher.wav', np.interp(tl, ms['t'][sel] - ms['t0'], ms['tri'][sel]), 10.0)
            wav(D / 'wav' / f'lfo-{name}-lite.wav', out['tri'][0].numpy(), 10.0)
    lines.append(f'HELD-OUT period err median {np.median(terr):.3f}% worst {np.max(terr):.3f}%; tri level err median {np.median(lerr):.3f} dB')
    json.dump(m.export(), open(D / 'lfo.json', 'w'))
    done('lfo', lines)


if __name__ == '__main__':
    torch.set_num_threads(4)
    {'mixer': mixer, 'glide': glide, 'noise': noise, 'lfo': lfo}[sys.argv[1]]()
