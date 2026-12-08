#!/usr/bin/env python3
"""filterfit.py: fit and score one filter module Lite (ota4, svf2, ...) against its Full module's teacher data, until the
voice driver's `fit` takes module fits. The teacher dir holds ac.json (ngspice AC grid of the exported deck: cutoff law and
damping) and one npz per transient case (engine renders at the module boundary: x, cv, y[outputs]).
  filterfit.py fit <type> <teacher dir> <out.json>     measure the laws, then L1 + MR-STFT on the tr-* cases
  filterfit.py eval <type> <teacher dir> <fit.json> <report.json> [wav dir]   held-out ho-* / osc-* scores
Env: FILTER_EPOCHS (default 40), FILTER_THREADS (default 4), FILTER_F0 (python file with F0(f, H) for the AC rows)."""
import glob, json, os, runpy, sys, wave
import numpy as np
import torch
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from modules.base import REGISTRY  # noqa: E402
import modules.ota4, modules.svf2, modules.sallen_key, modules.diode_ladder  # noqa: E402,F401
torch.set_num_threads(int(os.environ.get('FILTER_THREADS', 4)))
FS = 48000


def cases(d, prefix):
    out = []
    for p in sorted(glob.glob(f'{d}/{prefix}*.npz')):
        z = np.load(p); c = json.loads(str(z['case']))
        out.append((c, z['x'], z['cv'], z['y']))
    return out


def batch(cs):
    n = min(len(c[1]) for c in cs)
    t = lambda a: torch.tensor(np.array(a), dtype=torch.float64)
    inputs = {'in': t([c[1][:n] for c in cs]), 'cv': t([c[2][:n] for c in cs])}
    knobs = {'cutoff': t([[c[0].get('cut', 0.5)] * n for c in cs]), 'resonance': t([[c[0]['res']] * n for c in cs])}
    return inputs, knobs, t([c[3][:, :n] for c in cs]), n


def run(m, inputs, knobs, chunk=None, detach=False):
    n = inputs['in'].shape[1]; chunk = chunk or n; st = None; outs = []
    for a in range(0, n, chunk):
        sl = {k: v[:, a:a + chunk] for k, v in inputs.items()}; kl = {k: v[:, a:a + chunk] for k, v in knobs.items()}
        o, st = m(sl, kl, st)
        outs.append(o)
        if detach: st = {k: v.detach() for k, v in st.items()}
    return {k: torch.cat([o[k] for o in outs], 1) for k in outs[0]}


def stft_loss(a, b):
    l = 0
    for nfft in (256, 1024, 4096):
        w = torch.hann_window(nfft, dtype=a.dtype)
        A = torch.stft(a, nfft, nfft // 4, window=w, return_complex=True).abs()
        B = torch.stft(b, nfft, nfft // 4, window=w, return_complex=True).abs()
        l = l + (A - B).abs().mean() / (B.abs().mean() + 1e-9) + (torch.log(A + 1e-5) - torch.log(B + 1e-5)).abs().mean()
    return l


def fit(typ, d, out):
    m = REGISTRY[typ]()
    rows = json.load(open(f'{d}/ac.json'))
    F0 = runpy.run_path(os.environ['FILTER_F0'])['F0']
    m.measure(rows, F0)
    tr = cases(d, 'tr-')
    inputs, knobs, y, n = batch(tr)
    selfosc = torch.tensor([c[0]['kind'] == 'zero' for c in tr])
    opt = torch.optim.Adam([p for name, p in m.named_parameters() if name in m.trained], lr=float(os.environ.get('FILTER_LR', 3e-3)))
    chunk = 2400
    best = (float('inf'), m.export())
    for ep in range(int(os.environ.get('FILTER_EPOCHS', 40))):
        st, tot = None, 0.0
        for a in range(0, n, chunk):
            sl = {k: v[:, a:a + chunk] for k, v in inputs.items()}; kl = {k: v[:, a:a + chunk] for k, v in knobs.items()}
            o, st = m(sl, kl, st)
            yt = y[:, :, a:a + chunk]; loss = 0
            for i, name in enumerate(m.outputs[:y.shape[1]]):
                p, q = o[name], yt[:, i]
                scale = q.abs().mean(1, keepdim=True) + 1e-3
                l1 = ((p - q).abs() / scale).mean(1)
                loss = loss + torch.where(selfosc, 0 * l1, l1).mean() + stft_loss(p / scale, q / scale)
            opt.zero_grad(); loss.backward(); opt.step(); tot += float(loss)
            st = {k: v.detach() for k, v in st.items()}
            with torch.no_grad(): m.constrain()
        print(f'epoch {ep} loss {tot:.4f}', flush=True)
        if ep == 0 or tot < best[0]: best = (tot, m.export())
    json.dump(best[1], open(out, 'w'), indent=1)


def calibrate(typ, d, fitf):
    """Self-oscillation: the top of the resonance table and the saturation scale, matched to the tr-osc cases' level and
    frequency (the AC fit pins the loop gain only up to the onset, where |H| is ill-conditioned)."""
    from scipy.optimize import minimize
    m = REGISTRY[typ](); m.load(json.load(open(fitf)))
    tab, sat = m.osc_params
    cs = cases(d, 'tr-osc-'); inputs, knobs, y, n = batch(cs)
    base_tab, base_sat = getattr(m, tab).detach().clone(), getattr(m, sat).detach().clone()
    targets = [osc(c[3][0]) for c in cs]
    def cost(p):
        with torch.no_grad():
            getattr(m, tab).copy_(base_tab + p[0] * torch.tensor([0.0] * 9 + [1.0, 1.0], dtype=torch.float64))
            getattr(m, sat).copy_(base_sat * np.exp(p[1]))
            o = run(m, inputs, knobs, 4800)['out'].numpy()
        e = 0
        for (at, ft), ol in zip(targets, o):
            al, fl = osc(ol)
            e += (20 * np.log10((al + 1e-4) / (at + 1e-4))) ** 2 + ((1200 * np.log2(fl / ft)) / 50 if ft and fl else (10 if (ft or fl) else 0)) ** 2
        print('calibrate', p, e, flush=True)
        return e
    r = minimize(cost, [0.0, 0.0], method='Nelder-Mead', options={'maxfev': 40, 'initial_simplex': [[0, 0], [0.15, 0], [0, 0.2]]})
    cost(r.x)
    json.dump(m.export(), open(fitf, 'w'), indent=1)


def harmonics(s, f, keep=60):
    s = s[-min(len(s), 9600):]; tt = np.arange(len(s)) / FS
    ks = np.arange(1, int(20000 / f) + 1)
    h = np.array([2 * abs(np.mean((s - s.mean()) * np.exp(-2j * np.pi * k * f * tt))) for k in ks])
    return h


def outside(s, f):
    s = s[-9600:] - s[-9600:].mean(); w = np.hanning(len(s)); S = np.abs(np.fft.rfft(s * w)) ** 2
    fr = np.fft.rfftfreq(len(s), 1 / FS); near = np.zeros(len(fr), bool)
    for k in range(1, int(24000 / f) + 1): near |= abs(fr - k * f) < 15
    return 10 * np.log10(S[~near].sum() / S.sum() + 1e-30)


def osc(s):
    s = s[len(s) // 2:] - s[len(s) // 2:].mean(); amp = np.abs(s[-4800:]).max()
    z = np.where((s[:-1] < 0) & (s[1:] >= 0))[0]
    if len(z) < 4 or amp < 1e-3: return amp, 0.0
    fr = [i + s[i] / (s[i] - s[i + 1]) for i in z]
    return amp, (len(fr) - 1) * FS / (fr[-1] - fr[0])


def wav(path, a):
    with wave.open(path, 'w') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(FS)
        w.writeframes((np.clip(a / 10, -1, 1) * 32767).astype('<i2').tobytes())


def evaluate(typ, d, fitf, rep, wavdir=None):
    m = REGISTRY[typ](); m.load(json.load(open(fitf)))
    rows = json.load(open(f'{d}/ac.json')); F0 = runpy.run_path(os.environ['FILTER_F0'])['F0']
    r = {'cutoff_cents': [], 'cases': {}}
    with torch.no_grad():
        for row in rows:
            f = np.array(row['f']); H = np.array([[complex(*z) for z in h] for h in row['H']]).T
            g, _ = m.coeffs(torch.tensor(float(row['cv'])), torch.tensor(row['cut']), torch.tensor(row['res']))
            fc = float(torch.atan(g)) * FS / np.pi
            r['cutoff_cents'].append({'cv': row['cv'], 'cut': row['cut'], 'res': row['res'], 'grid': m.on_grid(row),
                                      'cents': 1200 * np.log2(fc / F0(f, H))})
        hs = cases(d, 'ho-') + cases(d, 'osc-')
        for c, x, cv, y in hs:
            inputs, knobs, yt, n = batch([(c, x, cv, y)])
            o = run(m, inputs, knobs, 4800)['out'][0].numpy(); t = y[0]
            e = {'finite': bool(np.isfinite(o).all())}
            if c['kind'] == 'zero':
                (at, ft), (al, fl) = osc(t), osc(o)
                e.update(teacher_osc_V=at, lite_osc_V=al, teacher_hz=ft, lite_hz=fl,
                         level_db=20 * np.log10((al + 1e-9) / (at + 1e-9)) if at > 1e-3 else None,
                         cents=1200 * np.log2(fl / ft) if ft and fl else None)
            else:
                f = c['f']; ht, hl = harmonics(t, f), harmonics(o, f); ok = ht > ht.max() * 1e-3
                err = 20 * np.log10((hl[ok] + 1e-12) / ht[ok])
                e.update(harm_med_db=float(np.median(abs(err))), harm_max_db=float(abs(err).max()), h1_db=float(err[0]),
                         h1_phase_deg=float(np.degrees(np.angle(np.mean(o[-9600:] * np.exp(-2j * np.pi * f * np.arange(9600) / FS)) /
                                                                 np.mean(t[-9600:] * np.exp(-2j * np.pi * f * np.arange(9600) / FS))))),
                         outside_teacher_db=outside(t, f), outside_lite_db=outside(o, f),
                         err_rms_db=float(20 * np.log10(np.std(o[2400:] - t[2400:]) / np.std(t[2400:]))))
            r['cases'][c['name']] = e
            if wavdir and c['name'].startswith('ho-'):
                os.makedirs(wavdir, exist_ok=True); wav(f"{wavdir}/{c['name']}-full.wav", t); wav(f"{wavdir}/{c['name']}-lite.wav", o)
    on = [abs(z['cents']) for z in r['cutoff_cents'] if not z['grid']]
    hm = [v['harm_med_db'] for v in r['cases'].values() if 'harm_med_db' in v]
    r['summary'] = {'cutoff_cents_offgrid_median': float(np.median(on)) if on else None, 'cutoff_cents_offgrid_max': float(max(on)) if on else None,
                    'harm_med_db_median': float(np.median(hm)), 'harm_worst5': sorted(((v['harm_max_db'], k) for k, v in r['cases'].items() if 'harm_max_db' in v), reverse=True)[:5]}
    on_t = [c['res'] for c, *_ in hs if c['name'].startswith('osc-') and r['cases'][c['name']]['teacher_osc_V'] > 0.05]
    on_l = [c['res'] for c, *_ in hs if c['name'].startswith('osc-') and r['cases'][c['name']]['lite_osc_V'] > 0.05]
    r['summary']['osc_onset_teacher'] = min(on_t) if on_t else None
    r['summary']['osc_onset_lite'] = min(on_l) if on_l else None
    json.dump(r, open(rep, 'w'), indent=1, default=float)
    print(json.dumps(r['summary'], default=float))


if __name__ == '__main__':
    if sys.argv[1] == 'fit': fit(*sys.argv[2:5])
    elif sys.argv[1] == 'osc': calibrate(*sys.argv[2:5])
    else: evaluate(*sys.argv[2:])
