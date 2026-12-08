#!/usr/bin/env python3
"""voicelite.py: the Lite of a synth voice, one fitted module per module of the instrument, wired as the instrument is wired
(research/synth-module-lite-contract.md). A voice spec (voices/<slug>.json) names each module's type and the boundary nodes
the Full render taps for it; the wires follow from those nodes: an input on another module's output node is a wire from
that module, an input on a `cv` source is a MIDI wire. Module types live in modules/<type>.py and register themselves.
  voicelite.py all <spec> <git ref>     the document at <ref>: every Full render the fit needs (cached per document hash),
                                        the module fits, the profile, the held-out scores and the WAV pairs
  voicelite.py wires <spec>             the wiring the spec implies
Data go to $VOICELITE_DATA/<document hash>/ (full/, small/, profile.json, scores.json, wav/). Renders are the long part
(about an hour on six cores): run `all` detached. Env: VOICELITE_RENDER (render_circuit binary), VOICELITE_DATA,
VOICELITE_CORES (default 16-21), VOICELITE_THREADS (torch threads, default 6), LIVEWDF_REPO (checkout for git show),
VOICELITE_REUSE=1 (score the run's existing profile.json instead of fitting)."""
import glob, hashlib, importlib, json, os, pathlib, shutil, subprocess, sys, tempfile, time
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


def spec(path, ref=None):
    """The spec with its document: from `git show <ref>:<document>` when a ref is given, else the working tree."""
    s = json.load(open(path))
    text = subprocess.run(['git', '-C', str(REPO), 'show', f"{ref}:{s['document']}"], capture_output=True, check=True,
                          text=True).stdout if ref else open(REPO / s['document']).read()
    s['doc'] = json.loads(text)
    circuit = json.dumps([s['doc']['components'], s['doc']['wires']], sort_keys=True)  # the drawing, not its profile entries
    s['run'] = DATA / hashlib.sha256(circuit.encode()).hexdigest()[:12]
    s['run'].mkdir(parents=True, exist_ok=True)
    (s['run'] / 'document.livewdf').write_text(text)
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


def excluded(s, knobs):
    """True when a case's knobs (constant or a sweep's path) enter one of the spec's excluded boxes (a defect of the drawing
    the Lite must not learn; empty once the drawing is fixed)."""
    for box in s.get('exclude', []):
        inside = np.ones(len(next(iter(knobs.values()))), bool)
        for label, (lo, hi) in box.items():
            inside &= (knobs[label] >= lo) & (knobs[label] <= hi)
        if inside.any():
            return True
    return False


def cases(s):
    """The measurement set from the spec's grid: train (grid, short gates, sweeps), held (between grid points), small
    (small-signal transfers: note 24 at every grid knob pair, the spec's input part raised)."""
    g = s['grid']
    rng = np.random.default_rng(20261208)
    base = dict(seconds=1.5, gate_on=0.1, gate_off=1.0)
    knob = lambda c, r: {'Cutoff': c, 'Resonance': r}
    train = [dict(name=f'g-n{n}-c{c}-r{r}', note=n, knobs=knob(c, r), **base)
             for n in range(*g['notes']) for c in g['cutoff'] for r in g['resonance']]
    train = [train[i] for i in rng.permutation(len(train))]
    for n, on in ((36, 0.02), (60, 0.06), (84, 0.2)):
        train.append(dict(name=f'e-n{n}-g{on}', note=n, knobs=knob(0.7, 0.4), seconds=1.0, gate_on=0.1, gate_off=0.1 + on))

    def sweep(name, note, res, c0, c1, t0, t1, secs=2.5):
        moves = [[t, {'Cutoff': round(c0 + (c1 - c0) * min(max((t - t0) / (t1 - t0), 0), 1), 6)}] for t in np.arange(t0, t1 + 1e-9, 0.001)]
        return dict(name=name, note=note, knobs=knob(c0, res), seconds=secs, gate_on=0.1, gate_off=secs - 0.3, moves=moves)

    train += [sweep(*a) for a in g['sweeps']]
    train += [dict(name=f'v-level-v{v}', note=48, knobs=knob(0.7, 0.4), velocity=v, **base) for v in (0.3, 0.6)]
    held = []
    for n in g['held_notes'] * 2:
        c, r = float(rng.choice(g['held_cutoff'])), float(rng.choice(g['held_resonance']))
        held.append(dict(name=f'h-n{n}-c{c}-r{r}', note=n, knobs=knob(c, r), **base))
    held += [sweep(*a) for a in g['held_sweeps']]
    held += [dict(name=f'hso-n{n}-c{c}-r{r}', note=n, knobs=knob(c, r), **base) for n, c, r in g.get('held_selfosc', [])]
    small = [dict(name=f'{tag}-c{c:.2f}-r{r}', note=24, knobs=knob(c, r), seconds=1.0, gate_on=2.0, gate_off=2.0)
             for tag in ('a', 'b') for c in g['small_cutoff'] for r in g['resonance']]
    small += [dict(name=f'ha-c{c:.2f}-r{r}', note=24, knobs=knob(c, r), seconds=1.0, gate_on=2.0, gate_off=2.0)
              for c, r in g['small_held']]
    free = [dict(name=f'free-c{c}-r{r}', note=36 - 12 * 14, knobs=knob(c, r), seconds=1.2, gate_on=2.0, gate_off=2.0)
            for c in g['free']['cutoff'] for r in g['free']['resonance']]
    return train, held, small, free


def midi_curves(case, n):
    """Pitch volts, gate volts and velocity (0..1) of a case: one held note, or a played phrase `notes` [[t_on, t_off, note
    (, velocity)], ...] (pitch and velocity hold the last note's, as the keyboard's CV does)."""
    t = np.arange(n) / FS
    if 'notes' not in case:
        return (np.full(n, (case['note'] - 36) / 12), np.where((t >= case['gate_on']) & (t < case['gate_off']), 5.0, 0.0),
                np.full(n, case.get('velocity', 1.0)))
    pitch, gate, vel = np.full(n, (case['notes'][0][2] - 36) / 12), np.zeros(n), np.full(n, ([*case['notes'][0], 1.0])[3])
    for on, off, note, *v in case['notes']:
        pitch[t >= on] = (note - 36) / 12
        vel[t >= on] = v[0] if v else 1.0
        gate[(t >= on) & (t < off)] = 5.0
    return pitch, gate, vel


def render(s, cases_, outdir, document):
    """One render_circuit run per case, one at a time; <outdir>/<name>.npz holds the main output and the tapped nodes (float32 V)."""
    binary = os.environ['VOICELITE_RENDER']
    record = taps(s)
    cv = {v: k for k, v in ((p['id'], p['properties'].get('cv')) for p in s['doc']['components'] if p['type'] == 'src')}
    vel = {p['id']: p['values']['volts'] for p in s['doc']['components'] if p['type'] == 'src' and p['properties'].get('cv') == 'velocity'}
    os.makedirs(outdir, exist_ok=True)
    for case in cases_:
        target = os.path.join(outdir, case['name'] + '.npz')
        if os.path.exists(target):
            continue
        work, home, xdg = tempfile.mkdtemp(prefix='voicelite-'), tempfile.mkdtemp(), tempfile.mkdtemp()
        n = int(case['seconds'] * FS)
        np.zeros(n).tofile(f'{work}/in.f64')
        pitch, gate, velocity = midi_curves(case, n)
        pitch.tofile(f'{work}/pitch.f64')
        gate.tofile(f'{work}/gate.f64')
        for part, volts in vel.items():
            (volts * velocity).tofile(f'{work}/{part}.f64')
        moves = [{'sample': int(round(tm * FS)), 'positions': pos} for tm, pos in case.get('moves', [])]
        json.dump({'circuit': str(document), 'stimulus': f'{work}/in.f64', 'warmup': WARMUP,
                   'drive': {cv['pitch']: f'{work}/pitch.f64', cv['gate']: f'{work}/gate.f64', **{p: f'{work}/{p}.f64' for p in vel}}, 'record': record,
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


def small_documents(s):
    """Copies of the document with the spec's small-signal input part raised: level a and the half level b."""
    out = {}
    for tag, value in (('a', s['small_signal']['value']), ('b', s['small_signal']['check_value'])):
        d = json.loads(json.dumps(s['doc']))
        part = next(c for c in d['components'] if c['id'] == s['small_signal']['part'])
        part['values']['value'] = value
        out[tag] = s['run'] / f'small-{tag}.livewdf'
        json.dump(d, open(out[tag], 'w'))
    return out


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
    pitch, gate, velocity = midi_curves(case, n)
    return case, nodes, knobs, {'pitch': pitch, 'gate': gate, 'velocity': velocity}


def aligned_vco(vco, full, pitch, window=slice(19200, 67200)):
    """The Lite oscillator's output at the Full node's phase (one constant-pitch case): rising-mean crossings matched."""
    from modules.saw_vco import fold
    base = vco.render(pitch)
    w = slice(window.start, min(window.stop, len(full)))
    _, phase_f = fold(full[w])
    _, phase_l = fold(base[w])
    return vco.render(pitch, phase0=-((phase_l[0] - phase_f[0]) % 1))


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
    from modules.vca import highpass
    vco, env, vcf, vca = mods['vco'], mods['env'], mods['vcf'], mods['vca']
    pitch = midi['pitch'].astype(np.float32).astype(float)
    gate = midi['gate'].astype(np.float32).astype(float)
    saw = vco.render(pitch, reset_volts=0.0)
    lag = lambda x: np.concatenate([np.full(vco.lead, x[0]), x[:len(x) - vco.lead]])  # the executor's CV alignment
    velocity = lag(midi['velocity'].astype(np.float32).astype(float))
    e = env.forward_np(lag(gate), velocity, knobs.get('Vel to level', 0.5))
    cut, res = knobs['Cutoff'], knobs['Resonance']
    filt = vcf.run_np(highpass(saw, vcf.p['in_tau_s'], vco_dc(vco, 0.0)), cut, res)
    node, out = vca.forward_np(filt, e, in_start=0.0)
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


def complex_harmonics(x, f0, count, window=slice(9600, 48000)):
    """Complex amplitude of harmonics 1..count by projection under a Blackman-Harris window."""
    from scipy.signal.windows import blackmanharris
    x = x[window]
    t = np.arange(len(x))
    xw = blackmanharris(len(x)) * (x - x.mean())
    out = np.empty(count, complex)
    for a in range(0, count, 32):
        h = np.arange(a + 1, min(count, a + 32) + 1)
        out[a:a + len(h)] = np.exp(-2j * np.pi * np.outer(h, t) * f0 / FS) @ xw
    return out


def transfer(vco, path, scale=1.0):
    """Small-signal transfer from the oscillator node (the Lite VCO at Full's phase: Full's own node samples alias) to the
    filter output, at the harmonics of the case's note, times `scale` (undoes the raised input part)."""
    case, nodes, knobs, midi = load_case(path)
    osc = aligned_vco(vco, nodes['U3:out'], midi['pitch'], window=slice(9600, 48000))
    f0 = float(vco.law((case['note'] - 36) / 12)[0])
    count = int(20000 / f0)
    h = complex_harmonics(nodes['U4:out'], f0, count) / complex_harmonics(osc, f0, count)
    return {'name': case['name'], 'cut': knobs['Cutoff'][0], 'res': knobs['Resonance'][0], 'f': f0 * np.arange(1, count + 1), 'H': h * scale}


def env_times(e, on, off):
    """Attack 10/50/90 % and release 50/10 % crossing times (s) of an envelope node, from the gate edges (samples)."""
    peak = e[on:off].max()
    t = [np.argmax(e[on:off] >= lvl * peak) / FS for lvl in (0.1, 0.5, 0.9)]
    return np.array(t + [np.argmax(e[off:] <= lvl * e[off]) / FS for lvl in (0.5, 0.1)])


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
            'outside_full_db': float(of), 'outside_lite_db': float(ol), 'cents': float(1200 * np.log2(f_lite / f_full)),
            'env_err_pct': (100 * (tl - tf) / np.maximum(tf, 1e-9)).round(2).tolist(),
            'level_db': float(20 * np.log10(rms(out[w]) / rms(nodes['out'][w]))),
            'peak_harm_full': pf + 1, 'peak_harm_lite': pl + 1, 'peak_gain_err_db': float(gl[pf] - gf[pf]),
            **self_oscillation(nodes['out'][w], out[w], f_full, float(f_lite))}


def self_oscillation(full, lite, f_full, f_lite):
    """The strongest component off the harmonics (a self-oscillation, scored spectrally only: its phase is free): its
    frequency error in cents and level error in dB, Lite against Full, and Full's level re its total."""
    rows = []
    for x, f0 in ((full, f_full), (lite, f_lite)):
        f, p = spectrum(x)
        off = np.ones(len(p), bool)
        for h in range(1, int(FS / 2 / f0) + 2):
            off &= np.abs(f - h * f0) > 4.5 * f[1]
        i = int(np.argmax(np.where(off & (f > 20), p, 0)))
        lobe = np.abs(f - f[i]) <= 4.5 * f[1]
        rows.append((f[i], 10 * np.log10(p[lobe].sum() + 1e-300), 10 * np.log10(p.sum())))
    (ff, lf, tf), (fl, ll, _) = rows
    return {'osc_hz_full': float(ff), 'osc_cents': float(1200 * np.log2(fl / ff)), 'osc_db': float(ll - lf), 'osc_level_full_db': float(lf - tf)}


def score_sweep(case, nodes, out, lite, vco, span=4096):
    """Moving knob: harmonic error and outside power in short windows along the sweep."""
    rows = []
    for start in range(int(0.45 * FS), int((case['gate_off'] - 0.05) * FS) - span, span):
        r = score(case, nodes, out, lite, vco, window=(start / FS, (start + span) / FS))
        rows.append((r['harm_med_db'], r['harm_max_db'], r['outside_full_db'], r['outside_lite_db'], r['level_db']))
    a = np.array(rows)
    return {'name': case['name'], 'harm_med_db': float(np.median(a[:, 0])), 'harm_max_db': float(a[:, 1].max()),
            'outside_full_db': float(a[:, 2].max()), 'outside_lite_db': float(a[:, 3].max()), 'level_db_maxabs': float(np.abs(a[:, 4]).max())}


def build(s):
    return {m['id']: REGISTRY[m['type']](m) for m in s['modules']}


def fit(s, train, small, free):
    """Module fits against their own Full boundary nodes, in the order the voice needs them (VCO before the filter it
    feeds, so the filter's teacher input is the Lite VCO at the Full VCO's phase). The ladder: its linear maps on the
    small-signal transfers first, then its saturation scale on the level sweeps with the maps frozen, then the
    self-oscillation rows from the free-running renders."""
    import torch
    from modules.vca import highpass
    torch.set_num_threads(int(os.environ.get('VOICELITE_THREADS', '6')))
    torch.set_default_dtype(torch.float64)
    mods = build(s)
    vco, env, vcf, vca = mods['vco'], mods['env'], mods['vcf'], mods['vca']
    loaded = [load_case(f) for f in train]
    grid = [c for c in loaded if c[0]['name'].startswith('g-')]
    by_note = {}
    for c in grid:
        by_note.setdefault(c[0]['note'], c)
    vco.measure([((n - 36) / 12, c[1]['U3:out'][14400:67200]) for n, c in sorted(by_note.items())])
    print('saw-vco: rms mV', np.round(np.array(vco.residual_rms) * 1e3, 2).tolist(), flush=True)
    env.measure([(c[3]['gate'], c[1]['U7:out']) for c in loaded if c[0]['name'].startswith('e-')] + [(grid[0][3]['gate'], grid[0][1]['U7:out'])])
    env.fit_velocity([(c[3]['gate'], c[3]['velocity'], c[2].get('Vel to level', np.full(1, 0.5))[0], c[1]['U7:out'])
                      for c in loaded if c[0]['name'].startswith('v-level')])
    print('adsr:', env.p, flush=True)
    good = [c for c in grid if not excluded(s, c[2])]
    rng = np.random.default_rng(20261208)
    pick = rng.choice(len(good), min(40, len(good)), replace=False)
    vca.measure([tuple(good[i][1][k][::3] for k in ('U4:out', 'U7:out', 'U6:out')) for i in pick])
    print('vca: rms', vca.fit_rms, flush=True)
    transfers = [transfer(vco, f, s['small_signal']['scale']) for f in small]
    rows = vcf.fit_linear(transfers)
    print('ladder4 linear: per-point median dB', np.round([r['med'] for r in rows], 2).tolist(), flush=True)
    sines = []
    for f in sorted(glob.glob(str(DATA / s['level_sweeps'] / 'sine-*.npz'))):
        d = np.load(f)
        qa = d['QA:base']
        sines.append({'x': (qa - qa[:WARMUP].mean()) / s['small_signal']['input_ratio'], 'cut': float(d['cut']), 'res': float(d['res']),
                      'level': float(d['level']), 'f': d['f'], 'seg': int(d['seg']), 'y': d['U4:out']})
    print('ladder4 scale: rms dB per scale', vcf.fit_scale(sines), 'chosen', vcf.p['scale'], flush=True)
    from modules.ladder4 import osc_measure
    vcf.fit_selfosc({(c['knobs']['Cutoff'], c['knobs']['Resonance']): osc_measure(load_case(f)[1]['U4:out'], 2 / 3) for c, f in free})
    print('velocity to level: vbe', env.p['vbe'], flush=True)
    print('ladder4 self-oscillation: k', np.round(vcf.p['k'], 3).tolist(), 'cents', np.round(vcf.p['cents'], 1).tolist(), flush=True)
    return mods, transfers


def export(s, mods):
    doc = json.dumps(s['doc']['components'], sort_keys=True)
    profile = {'kind': 'voice', 'fingerprint': hashlib.sha256(doc.encode()).hexdigest()[:16], 'sampleRate': FS,
               'modules': [dict(mods[m['id']].export(), id=m['id']) for m in s['modules']], 'wires': wires(s), 'tables': {}}
    for block in profile['modules']:  # minBLEP tables once per profile (contract 12-08 evening)
        shared = {k[5:]: block['params'].pop(k) for k in list(block['params']) if k.startswith('blep_')}
        if shared:
            profile['tables']['blep'] = shared
    last = s['modules'][-1]
    profile['out'] = f"{last['id']}.{next(iter(last['outputs']))}"
    return profile


def evaluate(s, mods, files, wavdir=None, wavcases=()):
    """Held-out scores: the wired voice against Full's output, and each module against its own Full boundary node with
    Full's own inputs (the VCO and the envelope have no module inputs; the ladder takes the Lite VCO at Full's phase)."""
    from modules.vca import highpass
    from modules.saw_vco import fold
    voice, module = [], []
    for f in files:
        case, nodes, knobs, midi = load_case(f)
        out, lite = render_voice(mods, midi, knobs)
        sweep = bool(case.get('moves'))
        voice.append(score_sweep(case, nodes, out, lite, mods['vco']) if sweep else score(case, nodes, out, lite, mods['vco']))
        if not sweep:
            w = slice(24000, 47040)
            period, _ = fold(nodes['U3:out'][w])
            osc = aligned_vco(mods['vco'], nodes['U3:out'], midi['pitch'])
            filt = mods['vcf'].run_np(highpass(osc, mods['vcf'].p['in_tau_s'], osc[:48000].mean()), knobs['Cutoff'], knobs['Resonance'])
            _, vout = mods['vca'].forward_np(nodes['U4:out'], nodes['U7:out'])
            row = {'name': case['name']}
            for tag, x, ref in (('vco', osc, 'U3:out'), ('ladder4', filt, 'U4:out'), ('vca', vout, 'out')):
                hf, of = harmonics(nodes[ref][w], 1 / period)
                hl, ol = harmonics(x[w], 1 / period)
                n = min(len(hf), len(hl))
                keep = hf[:n] > hf[:n].max() - 60
                e = np.abs(hl[:n] - hf[:n])[keep]
                row[tag] = (float(np.median(e)), float(e.max()), float(of), float(ol))
            module.append(row)
        if wavdir and case['name'] in wavcases:
            import wave
            for tag, x in (('full', nodes['out']), ('lite', out)):
                pcm = np.clip(np.round(x / 0.5 * 32767), -32768, 32767).astype('<i2')
                with wave.open(f"{wavdir}/{case['name']}-{tag}.wav", 'wb') as wv:
                    wv.setnchannels(1), wv.setsampwidth(2), wv.setframerate(FS), wv.writeframes(pcm.tobytes())
    return voice, module


def summary(rows, keys):
    lines = []
    for k in keys:
        vals = np.array([r[k] for r in rows if k in r], float)
        if len(vals):
            order = np.argsort(-np.abs(vals))[:5]
            lines.append(f"{k}: median {np.median(vals):+.3f} | worst " + ', '.join(f"{rows[i]['name']} {vals[i]:+.2f}" for i in order))
    return lines


def report(voice, module, linear_held):
    selfosc = [r for r in voice if r['name'].startswith('hso-')]
    voice = [r for r in voice if not r['name'].startswith('hso-')]
    flat = [dict(r, **{f'env_{i}': v for i, v in enumerate(r.get('env_err_pct', []))}) for r in voice]
    lines = summary(flat, ['harm_med_db', 'harm_max_db', 'outside_full_db', 'outside_lite_db', 'cents', 'level_db', 'level_db_maxabs',
                           'peak_gain_err_db', 'env_0', 'env_1', 'env_2', 'env_3', 'env_4'])
    for tag in ('vco', 'ladder4', 'vca'):
        rows = [{'name': r['name'], 'med': r[tag][0], 'max': r[tag][1], 'out_full': r[tag][2], 'out_lite': r[tag][3]} for r in module]
        lines.append(f'{tag} | ' + ' ; '.join(summary(rows, ['med', 'max', 'out_full', 'out_lite'])))
    lines.append('self-oscillation (spectral only) | ' + ' ; '.join(summary(selfosc, ['osc_cents', 'osc_db', 'osc_level_full_db'])))
    rows = [dict(r, name=f"c{r['cut']:.2f}-r{r['res']}") for r in linear_held]
    lines.append('ladder4 small-signal held-out | ' + ' ; '.join(summary(rows, ['med', 'max', 'peak_err_db', 'fc_cents'])))
    return '\n'.join(lines)


def main():
    load_modules()
    cmd = sys.argv[1]
    s = spec(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
    if cmd == 'wires':
        print(json.dumps(wires(s), indent=1))
        return
    if cmd != 'all':
        raise SystemExit(f'{cmd}: unknown')
    import torch
    torch.set_default_dtype(torch.float64)
    train, held, small, free = cases(s)
    docs = small_documents(s)
    render(s, train + held + free, s['run'] / 'full', s['run'] / 'document.livewdf')
    for tag in ('a', 'b'):
        render(s, [c for c in small if c['name'].startswith(tag + '-')], s['run'] / 'small', docs[tag])
    render(s, [c for c in small if c['name'].startswith('ha-')], s['run'] / 'small', docs['a'])
    ok = lambda c: not any(excluded(s, {k: np.atleast_1d(v) for k, v in dict(c['knobs'], **m).items()})
                           for m in [{}] + [mv[1] for mv in c.get('moves', [])])
    path = lambda d, c: str(s['run'] / d / f"{c['name']}.npz")
    if os.environ.get('VOICELITE_REUSE') and (s['run'] / 'profile.json').exists():  # re-score a fitted profile
        mods = build(s)
        for block in json.load(open(s['run'] / 'profile.json'))['modules']:
            mods[block['id']].load(block)
    else:
        mods, _ = fit(s, [path('full', c) for c in train], [path('small', c) for c in small if c['name'].startswith('a-') and ok(c)],
                      [(c, path('full', c)) for c in free])
        json.dump(export(s, mods), open(s['run'] / 'profile.json', 'w'))
    level = [abs(20 * np.log10(np.abs(transfer(mods['vco'], path('small', b))['H'][:20]) /
                               np.abs(transfer(mods['vco'], path('small', dict(b, name='a' + b['name'][1:])))['H'][:20]))
                 + 20 * np.log10(s['small_signal']['check_ratio'])).max() for b in small if b['name'].startswith('b-') and ok(b)]
    linear_held = mods['vcf'].score_linear([transfer(mods['vco'], path('small', c), s['small_signal']['scale'])
                                            for c in small if c['name'].startswith('ha-')])
    (s['run'] / 'wav').mkdir(exist_ok=True)
    good = [c for c in held if ok(c)]
    voice, module = evaluate(s, mods, [path('full', c) for c in good], s['run'] / 'wav', [c['name'] for c in good[:10]])
    json.dump({'voice': voice, 'module': module, 'linear_held': linear_held, 'small_level_max_db': level},
              open(s['run'] / 'scores.json', 'w'), indent=0)
    print(f"small-signal level check (first 20 harmonics, half input): max {max(level):.3f} dB")
    print(f"excluded held-out cases: {[c['name'] for c in held if not ok(c)]}")
    print(report(voice, module, linear_held))


if __name__ == '__main__':
    main()
