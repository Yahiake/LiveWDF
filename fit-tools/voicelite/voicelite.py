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
