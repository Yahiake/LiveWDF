#!/usr/bin/env python3
"""voicelite.py: the Lite of a synth voice, one fitted module per module of the instrument, wired as the instrument is wired
(research/synth-module-lite-contract.md). A voice spec (voices/<slug>.json) names each module's type and the boundary nodes
the Full render taps for it; the wires follow from those nodes: an input on another module's output node is a wire from
that module, an input on a `cv` source is a MIDI wire. Module types live in modules/<type>.py and register themselves.
  voicelite.py render <spec> <cases.json>   Full renders (render_circuit, Accurate) of every case, boundary nodes recorded
  voicelite.py fit <spec>                   module fits against their own boundary nodes, then the wired voice end to end
  voicelite.py eval <spec> <cases.json>     held-out scores per module and per voice
  voicelite.py export <spec>                the profile JSON of kind "voice"
Env: VOICELITE_RENDER (render_circuit binary), VOICELITE_DATA (data dir), VOICELITE_CORES (default 16-21),
VOICELITE_THREADS (torch threads, default 6), LIVEWDF_REPO (checkout the spec's document is read from)."""
import importlib, json, os, pathlib, shutil, subprocess, sys, tempfile, time
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = pathlib.Path(os.environ.get('LIVEWDF_REPO', HERE.parent.parent))
DATA = pathlib.Path(os.environ.get('VOICELITE_DATA', os.path.expanduser('~/Documents/livewdf-power-profile-data/synth-lite-2026-12-08')))
CORES = os.environ.get('VOICELITE_CORES', '16-21')
FS, WARMUP = 48000, 9600
sys.path.insert(0, str(HERE))
from modules.base import REGISTRY  # noqa: E402


def load_modules():
    for f in sorted((HERE / 'modules').glob('*.py')):
        if f.stem != 'base':
            importlib.import_module(f'modules.{f.stem}')


def spec(path):
    s = json.load(open(path))
    s['doc'] = json.load(open(REPO / s['document']))
    return s


def wires(s):
    """Wires from the boundary nodes: module input node == another module's output node, or a `cv` source part."""
    produced = {node: f"{m['id']}.{name}" for m in s['modules'] for name, node in m['outputs'].items()}
    cv = {p['id']: p['properties']['cv'] for p in s['doc']['components'] if p['type'] == 'src' and 'cv' in p.get('properties', {})}
    out = []
    for m in s['modules']:
        for name, node in m.get('inputs', {}).items():
            src = produced.get(node) or (f'midi.{cv[node]}' if node in cv else None)
            if src is None:
                raise SystemExit(f"{m['id']}.{name}: node {node} is neither a module output nor a cv source")
            out.append({'from': src, 'to': f"{m['id']}.{name}"})
    return out


def taps(s):
    """The part:pin nodes a Full render records: every module output that is a part pin (the main output is always there)."""
    return sorted({n for m in s['modules'] for n in m['outputs'].values() if ':' in n})


def render(s, cases, outdir):
    """One render_circuit run per case, one at a time; <outdir>/<name>.npz holds the main output and the tapped nodes (float32 V)."""
    binary = os.environ['VOICELITE_RENDER']
    record = taps(s)
    cv = {v: k for k, v in ((p['id'], p['properties'].get('cv')) for p in s['doc']['components'] if p['type'] == 'src')}
    os.makedirs(outdir, exist_ok=True)
    for case in cases:
        target = os.path.join(outdir, case['name'] + '.npz')
        if os.path.exists(target):
            continue
        work, home, xdg = tempfile.mkdtemp(prefix='voicelite-'), tempfile.mkdtemp(), tempfile.mkdtemp()
        n = int(case['seconds'] * FS)
        t = np.arange(n) / FS
        np.zeros(n).tofile(f'{work}/in.f64')
        np.full(n, (case['note'] - 36) / 12).tofile(f'{work}/pitch.f64')
        np.where((t >= case['gate_on']) & (t < case['gate_off']), 5.0, 0.0).tofile(f'{work}/gate.f64')
        moves = [{'sample': int(round(tm * FS)), 'positions': pos} for tm, pos in case.get('moves', [])]
        json.dump({'circuit': str(REPO / s['document']), 'stimulus': f'{work}/in.f64', 'warmup': WARMUP,
                   'drive': {cv['pitch']: f'{work}/pitch.f64', cv['gate']: f'{work}/gate.f64'}, 'record': record,
                   'positions': case['knobs'], 'moves': moves}, open(f'{work}/cfg.json', 'w'))
        env = {k: v for k, v in os.environ.items() if k != 'DISPLAY'} | {'HOME': home, 'XDG_RUNTIME_DIR': xdg}
        start = time.time()
        subprocess.run(['taskset', '-c', CORES, 'nice', '-n', '19', binary, f'{work}/cfg.json', 'accurate', f'{work}/r', 'render'],
                       env=env, check=True, stdout=subprocess.DEVNULL, cwd=work)
        nodes = np.fromfile(f'{work}/r.nodes.f64').reshape(n, len(record))
        arrays = {node: nodes[:, i].astype(np.float32) for i, node in enumerate(record)}
        np.savez(target, out=np.fromfile(f'{work}/r.f64').astype(np.float32), case=json.dumps(case), **arrays)
        for d in (work, home, xdg):
            shutil.rmtree(d)
        print(f"{case['name']} {time.time() - start:.1f}s", flush=True)


OLD_KEYS = {'vco': 'U3:out', 'filt': 'U4:out', 'env': 'U7:out', 'vca': 'U6:out'}


def load_case(path):
    """A render's nodes by part:pin, its case, per-sample knob positions by control label and the MIDI CV it played."""
    d = np.load(path)
    case = json.loads(str(d['case']))
    nodes = {OLD_KEYS.get(k, k): d[k].astype(float) for k in d.files if k != 'case'}
    n = len(nodes['out'])
    knobs0 = case.get('knobs') or {'Cutoff': case['cutoff'], 'Resonance': case['resonance']}
    knobs = {name: np.full(n, float(v)) for name, v in knobs0.items()}
    for tm, pos in case.get('moves', []):
        for name, v in pos.items():
            knobs[name][int(round(tm * FS)):] = v
    t = np.arange(n) / FS
    midi = {'pitch': np.full(n, (case['note'] - 36) / 12), 'gate': np.where((t >= case['gate_on']) & (t < case['gate_off']), 5.0, 0.0)}
    return case, nodes, knobs, midi


def aligned_vco(vco, full, pitch, window=slice(19200, 67200)):
    """The Lite oscillator's output at the Full node's phase (one constant-pitch case): rising-mean crossings matched."""
    from modules.saw_vco import fold
    base = vco.render(pitch)
    w = slice(window.start, min(window.stop, len(full)))
    period_f, phase_f = fold(full[w])
    _, phase_l = fold(base[w])
    shift = (phase_l[0] - phase_f[0]) % 1
    return vco.render(pitch, phase0=-shift)


def kernel():
    so = HERE / 'kern.so'
    if not so.exists() or so.stat().st_mtime < (HERE / 'kern.c').stat().st_mtime:
        subprocess.run(['gcc', '-O2', '-shared', '-fPIC', '-o', str(so), str(HERE / 'kern.c'), '-lm'], check=True)
    import ctypes
    lib = ctypes.CDLL(str(so))
    p = np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')
    lib.ladder.argtypes = [ctypes.c_int, p, p, p, p, p, p, p]
    return lib


def vco_dc(vco, volts):
    """The saw's mean at `volts`: what the player's reset hands the ladder's input coupling (VoiceLiteSawVco.h reset)."""
    hz, q = vco.law(volts)
    c = np.exp(q['lc'])
    jump = q['dl'] + q['ax'] * (1 - np.exp(-1 / c))
    shape = np.asarray(vco.p['shape'])
    area = (np.mean((shape[:-1] + shape[1:]) / 2) - 1) * vco.p['reset_us'] * 1e-6
    return float(q['vb'] + q['dl'] / 2 + q['ax'] * c * (1 - np.exp(-1 / c)) + jump * area * hz)


def render_voice(mods, midi, knobs):
    """The wired Mono-Voice-shaped Lite in the player's order and arithmetic (VoiceLite.cpp), MIDI CV as float32 like the
    player's buffers; knobs: control label -> per-sample positions. Returns the main output and every module output."""
    import torch
    from modules.vca import highpass
    from modules.ladder4 import run_ladder
    vco, env, vcf, vca = mods['vco'], mods['env'], mods['vcf'], mods['vca']
    pitch = midi['pitch'].astype(np.float32).astype(float)
    gate = midi['gate'].astype(np.float32).astype(float)
    saw = vco.render(pitch, reset_volts=0.0)
    e = env.forward_np(gate)
    cut, res = torch.tensor(knobs['Cutoff']), torch.tensor(knobs['Resonance'])
    with torch.no_grad():
        g, k, gain, off = vcf.maps(cut, res)
        x = torch.tensor(highpass(saw, vcf.in_tau_s, vco_dc(vco, 0.0))) * torch.exp(vcf.log_drive)
        y4, _, _ = run_ladder(x[None], g[None], k[None], torch.exp(vcf.log_sat), torch.zeros(1, 4), torch.zeros(1, 4))
        filt = (gain * y4[0] + off).numpy()
        off0 = float(off[0])
    p = vca.p
    h = highpass(filt, p['in_tau_s'], off0)
    lim = p['limit']
    s = lim * np.tanh(h / lim) if lim < 1e8 else h
    from modules.base import table as ttable
    cv = torch.tensor(e)
    node = p['rest'] + ttable(p['knots'], torch.tensor(p['gain']), cv).numpy() * s + ttable(p['knots'], torch.tensor(p['bleed']), cv).numpy()
    out = highpass(node, p['out_tau_s'], p['rest'])
    return out, {'vco.saw': saw, 'env.env': e, 'vcf.out': filt, 'vca.node': node}


def spectrum(x):
    from scipy.signal.windows import blackmanharris
    n = len(x)
    p = np.abs(np.fft.rfft((x - x.mean()) * blackmanharris(n))) ** 2
    return np.fft.rfftfreq(n, 1 / FS), p


def harmonics(x, f0, top=20000.):
    """Power (dB) of each harmonic to `top` (main lobe of a Blackman-Harris window) and the power outside the harmonics
    below 20 kHz relative to all power below 20 kHz (aliasing and anything else inharmonic)."""
    f, p = spectrum(x)
    df = f[1]
    lobe = lambda h: np.abs(f - h * f0) <= 4.5 * df
    amps = np.array([p[lobe(h)].sum() for h in range(1, int(top / f0) + 1)])
    mask = np.zeros(len(p), bool)
    for h in range(1, int(FS / 2 / f0) + 2):
        mask |= lobe(h)
    band = (f > 20) & (f < 20000)
    return 10 * np.log10(amps + 1e-300), 10 * np.log10(p[band & ~mask].sum() / p[band].sum() + 1e-300)


def env_times(e, on, off):
    """Attack 10/50/90 % and release 50/10 % crossing times (s) of an envelope node, from the gate edges (samples)."""
    peak = e[on:off].max()
    t = []
    for lvl in (0.1, 0.5, 0.9):
        t.append(np.argmax(e[on:off] >= lvl * peak) / FS)
    start = e[off]
    for lvl in (0.5, 0.1):
        t.append(np.argmax(e[off:] <= lvl * start) / FS)
    return np.array(t)


def score(case, nodes, out, lite, vco, window=(0.5, 0.98)):
    """Per-case measures, Lite against Full; steady sustain window for the spectra."""
    w = slice(int(window[0] * FS), int(window[1] * FS))
    from modules.saw_vco import fold
    period, _ = fold(nodes['U3:out'][w])
    f_full = 1 / period
    f_lite, _ = vco.law((case['note'] - 36) / 12)
    hf, of = harmonics(nodes['out'][w], f_full)
    hl, ol = harmonics(out[w], float(f_lite))
    n = min(len(hf), len(hl))
    keep = hf[:n] > hf[:n].max() - 60
    err = (hl[:n] - hf[:n])[keep]
    # resonance: the harmonic with the largest filter gain (output over the oscillator's own harmonic)
    hv, _ = harmonics(nodes['U3:out'][w], f_full)
    hvl, _ = harmonics(lite['vco.saw'][w], float(f_lite))
    m = min(n, len(hv), len(hvl))
    gf, gl = hf[:m] - hv[:m], hl[:m] - hvl[:m]
    pf, pl = int(np.argmax(gf)), int(np.argmax(gl))
    on, off = int(case['gate_on'] * FS), int(case['gate_off'] * FS)
    tf, tl = env_times(nodes['U7:out'], on, off), env_times(lite['env.env'], on, off)
    rms = lambda x: np.sqrt(np.mean((x - x.mean()) ** 2))
    return {'name': case['name'], 'harm_med_db': float(np.median(np.abs(err))), 'harm_max_db': float(np.abs(err).max()),
            'worst_harm': int(np.flatnonzero(keep)[np.argmax(np.abs(err))] + 1), 'outside_full_db': float(of), 'outside_lite_db': float(ol),
            'cents': float(1200 * np.log2(f_lite / f_full)), 'env_err_pct': (100 * (tl - tf) / np.maximum(tf, 1e-9)).round(2).tolist(),
            'level_db': float(20 * np.log10(rms(out[w]) / rms(nodes['out'][w]))),
            'peak_harm_full': pf + 1, 'peak_harm_lite': pl + 1, 'peak_gain_err_db': float(gl[pf] - gf[pf])}


def score_sweep(case, nodes, out, lite, vco, span=4096):
    """Moving knob: harmonic error and outside power in short windows along the sweep."""
    rows = []
    for start in range(int(0.45 * FS), int((case['gate_off'] - 0.05) * FS) - span, span):
        sub = dict(case, gate_on=case['gate_on'], gate_off=case['gate_off'])
        r = score(sub, nodes, out, lite, vco, window=(start / FS, (start + span) / FS))
        rows.append((r['harm_med_db'], r['harm_max_db'], r['outside_full_db'], r['outside_lite_db'], r['level_db']))
    a = np.array(rows)
    return {'name': case['name'], 'harm_med_db': float(np.median(a[:, 0])), 'harm_max_db': float(a[:, 1].max()),
            'outside_full_db': float(a[:, 2].max()), 'outside_lite_db': float(a[:, 3].max()), 'level_db_maxabs': float(np.abs(a[:, 4]).max())}


def main():
    load_modules()
    cmd, s = sys.argv[1], spec(sys.argv[2])
    if cmd == 'render':
        render(s, json.load(open(sys.argv[3])), DATA / 'full')
    elif cmd == 'wires':
        print(json.dumps(wires(s), indent=1))
    else:
        raise SystemExit(f'{cmd}: not yet')


if __name__ == '__main__':
    main()
