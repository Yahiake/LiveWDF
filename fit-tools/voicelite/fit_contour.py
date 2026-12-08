#!/usr/bin/env python3
"""Fits and scores the `contour` Lite (filter and loudness generators) against ngspice runs of the Minimoog contour board
export ($VOICELITE_OSC/c_<case>.txt: t fcout t lcout t fccap t lccap; cases in ctcases.json, H_* held out; the case's switch flag 1 = DECAYSW throw A = panel DECAY off).
Per stage the cap's RC segment is fitted directly (asymptote and tau), tau against R, sustain target against the knob.
usage: fit_contour.py  -> contour-{filter,loudness}.json, eval-contour.txt, wav/contour-*.wav"""
import json, math, os, pathlib, sys, wave
import numpy as np
from scipy.optimize import curve_fit
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from modules.contour import Contour, log_rheostat  # noqa: E402

D = pathlib.Path(os.environ.get('VOICELITE_OSC', os.path.expanduser('~/Documents/livewdf-power-profile-data/synth-modules-2026-12-08/osc-util')))
CASES = json.load(open(D / 'ctcases.json'))
GEN = {'filter': (1, 5), 'loudness': (3, 7)}
FS = 48000


def knob_of(r):
    return math.log10(9 * r / 1e6 + 1)


def segs(t, cap, gates):
    on, off = gates[0]
    pk = np.argmax(np.where((t > on) & (t < off), cap, -1e9))
    return on, off, pk


def expfit(t, y, origin=None):
    """a + (b - a) exp(-(t - origin) / tau): asymptote a, value b at the origin (default the first sample), tau."""
    f = lambda x, a, b, tau: a + (b - a) * np.exp(-x / tau)
    t0 = t[0] if origin is None else origin
    p0 = (y[-1], y[0], max((t[-1] - t[0]) / 3, 1e-4))
    p, _ = curve_fit(f, t - t0, y, p0=p0, maxfev=20000)
    return p


def fit(gen):
    io, ic = GEN[gen]
    att, dec, rel_on, rel_off, sus, mapx, mapy, rest, peaks, ondel, offdel = [], [], [], [], [], [], [], [], [], [], []
    for name, (ra, rd, s, sw, gates, sec) in CASES.items():
        if name.startswith('H_') or not (D / f'c_{name}.txt').exists():
            continue
        a = np.loadtxt(D / f'c_{name}.txt')
        t, out, cap = a[:, 0], a[:, io], a[:, ic]
        mapx.append(cap), mapy.append(out)
        on, off, pk = segs(t, cap, gates)
        r0 = np.median(cap[t < on])
        rest.append((s, math.log10(ra), math.log10(rd), r0))
        peaks.append(cap[pk])
        i = (t > on + 3e-3) & (t <= t[pk])
        if i.sum() > 20:
            va, b0, tau = expfit(t[i], cap[i], on)
            att.append((ra, tau, va))
            ondel.append(tau * math.log((va - b0) / (va - r0)))
        j = (t > t[pk] + 1e-3) & (t < off)
        if j.sum() > 20:
            tgt, _, tau = expfit(t[j], cap[j])
            dec.append((rd, tau)), sus.append((s, tgt))
        v_off = np.interp(off, t, cap)
        drop = t[(t > off) & (cap < v_off - 0.05)]
        if sw and len(drop):
            offdel.append(drop[0] - off)
        k = (t > off + (offdel[-1] if offdel else 0.0) + 2e-4) & (t < off + 0.5 * (sec - off) + 0.3)
        if k.sum() > 20:
            _, _, tau = expfit(t[k], cap[k])
            (rel_off if sw else rel_on).append((rd, tau))
    att, dec, rl = np.array(att), np.array(dec), np.array(rel_on)
    0 and print(gen, 'attack', att.round(4).tolist(), 'decay', np.array(dec).round(4).tolist(), 'rel_on', rel_on, 'rel_off', rel_off, 'sus', sus, 'rest', np.round(rest, 3).tolist())
    ca, ra0 = np.polyfit(att[:, 0], att[:, 1], 1)
    cd, rd0 = np.polyfit(dec[:, 0], dec[:, 1], 1)
    cr, rr0 = np.polyfit(rl[:, 0], rl[:, 1], 1)
    s = np.array(sus)
    sc = np.polyfit(s[:, 0], s[:, 1], 2) if len(s) >= 3 else [0, *np.polyfit(s[:, 0], s[:, 1], 1)]
    k = np.polyfit(np.concatenate(mapx), np.concatenate(mapy), 3)
    p = {'ca': ca, 'ra': ra0 / ca, 'va': float(np.median(att[:, 2])), 'vth': float(np.median(peaks)), 'cd': cd, 'rd': rd0 / cd, 'cr': cr, 'rr': rr0 / cr,
         's0': sc[2], 's1': sc[1], 's2': sc[0],
         'vr': np.linalg.lstsq(np.c_[np.ones(len(rest)), np.array(rest)[:, :3]], np.array(rest)[:, 3], rcond=None)[0].tolist(),
         'on_delay': float(np.median(ondel)), 'off_delay': float(np.median(offdel)),
         'tau_off': float(np.median([x[1] for x in rel_off])) if rel_off else 0.01, 'map': [k[3], k[2], k[1], k[0]]}
    p = {a: (float(b) if not isinstance(b, list) else [float(x) for x in b]) for a, b in p.items()}
    m = Contour().load({'params': p})
    json.dump(m.export(), open(D / f'contour-{gen}.json', 'w'))
    diag = {'attack tau vs R': att[:, :2].tolist(), 'decay+release(on) tau vs R': dec.tolist(), 'release off': rel_off}
    return m, diag


def times(t, y, gates):
    """Attack time to the peak, decay and release time constants (exp fits), sustain level, peak level."""
    on, off = gates[0]
    pk = np.argmax(np.where((t > on) & (t < off), y, -1e9))
    j = (t > t[pk] + 1e-3) & (t < off)
    v_off = np.interp(off, t, y)
    dep = t[(t > off) & (y < v_off - 0.05)]
    k = t > (dep[0] if len(dep) else off + 2e-4)
    d = expfit(t[j], y[j]) if j.sum() > 20 else (np.nan,) * 3
    r = expfit(t[k], y[k]) if k.sum() > 20 else (np.nan,) * 3
    return {'attack': t[pk] - on, 'decay': d[2], 'release': r[2], 'sustain': d[0], 'peak': y[pk]}


def wav(path, y):
    with wave.open(str(path), 'wb') as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(FS)
        w.writeframes((np.clip(y / 10.0, -1, 1) * 32767).astype('<i2').tobytes())


def main():
    lines, rows = ['gen case: attack/decay/release time err %, peak/sustain level err dB, max |out err| mV'], []
    os.makedirs(D / 'wav', exist_ok=True)
    for gen in GEN:
        m, diag = fit(gen)
        lines.append(f'{gen} params ' + json.dumps({k: (round(v, 6) if isinstance(v, float) else v) for k, v in m.p.items()}))
        io = GEN[gen][0]
        for name, (ra, rd, s, sw, gates, sec) in CASES.items():
            if not (D / f'c_{name}.txt').exists():
                continue
            a = np.loadtxt(D / f'c_{name}.txt')
            t, out = a[:, 0], a[:, io]
            tl = np.arange(int(sec * FS)) / FS
            g = np.zeros(len(tl))
            for on, off in gates:
                g[(tl >= on) & (tl < off)] = 10.0
            y, *_ = m.run(g, np.full(len(tl), knob_of(ra)), np.full(len(tl), knob_of(rd)), np.full(len(tl), s), np.full(len(tl), 1.0 - sw))
            T, L = times(t, out, gates), times(tl, y, gates)
            e = {k: 100 * (L[k] - T[k]) / T[k] for k in ('attack', 'decay', 'release')}
            lv = {k: 20 * np.log10(abs(L[k] - out[0]) / abs(T[k] - out[0])) if abs(T[k] - out[0]) > 0.1 * abs(T['peak'] - out[0]) else np.nan
                  for k in ('peak', 'sustain')}
            err = 1e3 * np.max(np.abs(np.interp(t, tl, y) - out))
            rows.append((gen, name, e, lv, err))
            lines.append(f'{gen:8s} {name:18s} att {e["attack"]:+6.1f}% dec {e["decay"]:+6.1f}% rel {e["release"]:+6.1f}%  peak {lv["peak"]:+.2f} dB sus {lv["sustain"]:+.2f} dB  max {err:.0f} mV')
            if name.startswith('H_'):
                wav(D / 'wav' / f'contour-{gen}-{name}-teacher.wav', np.interp(tl, t, out))
                wav(D / 'wav' / f'contour-{gen}-{name}-lite.wav', y)
    held = [r for r in rows if r[1].startswith('H_')]
    tim = np.array([abs(v) for r in held for v in r[2].values() if np.isfinite(v)])
    lev = np.array([abs(v) for r in held for v in r[3].values() if np.isfinite(v)])
    lines.append(f'HELD-OUT MEDIAN time err {np.median(tim):.1f}%  level err {np.median(lev):.2f} dB  WORST time {np.max(tim):.1f}% level {np.max(lev):.2f} dB')
    (D / 'eval-contour.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
