#!/usr/bin/env python3
"""Pack the GP-50 lean firmware's models and factory patches into the control app (lean_pack.c).

  pack_models.py OUT_DIR --opengp5 OPENGP5_TREE [--costs measured.json]   (rig_emu.py writes it; tools/measured.json is the default)

Lites are exported from schematics/power-profiles with the device player's exporter (lite_host export), cabs are
fitted from plugin/assets/ir/cabinet as a fixed-pole parallel filter of SVF sections (Bank 2008, E23's recommendation),
each Lite's output gain is set from a render of take-143950 through the float player, each cab's level and each factory
patch's level byte from his take 214050 (BS.1770 loudness: cab on = cab off after the curated amps, every patch on one
target, played on the host build of the DSP's rig, test/rig_emu.py). Costs are worst emulated slots
per block: the E23 cost table for Lites, the rig's own measurement (rig_emu.py) for the rest and wherever --costs
has a number. Writes firmware/gp50/opengp5/nds32/lean_pack.c (in git) and lean_pack_data.c (not), OUT_DIR/manifest.json and
OUT_DIR/blobs/. Fails when a factory patch does not
fit the budget rule (lean_models.c)."""
import argparse, csv, functools, json, re, struct, subprocess, sys, zlib
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.io import wavfile
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.special import expit, logit
from scipy.signal import lfilter, resample_poly, welch

TREE = Path(__file__).resolve().parents[3]
FS = 44100
sys.path.insert(0, str(TREE / 'firmware/gp50/test'))
import rig_emu                                      # noqa: E402  (the host build of the DSP's rig)
COST_TABLE = Path.home() / 'Documents/livewdf-power-profile-data/gp50-port-2026-12-08/budget/lite-budget-ff4c8b9e/table.csv'
DI = Path.home() / 'Documents/livewdf-power-profile-data/validation-inputs-2026-12-02/take-143950.f32'
LEAN_KNOBS = rig_emu.KNOBS
NO_MODEL = 0xFFFF
KINDS = ['Gate', 'Wah', 'Comp', 'Drive', 'Dist', 'Amp', 'Mod', 'EQ', 'Power', 'Cab', 'Delay', 'Reverb']
LITE, CAB, GATE, DELAY, HALL, MOD = range(6)
CAB_SECTIONS = 8                                # owner 12-09: the 8-section fit "sounds pretty good"
CAB_STEPS = 11                                  # transparency 0, 10 .. 100 %, the DSP goes between them
CAB_ALLPASS = 1                                 # second-order all-pass sections after the cab for Tightness
TAKE = DI.with_name('take-214050.f32')          # his quiet take at its recorded level: cab and patch levels
TARGET_LUFS = -24                               # every factory patch's loudness on TAKE's first 6 s (stereo), by its level
CYCLES_PER_KSLOT, BLOCK = 2590, 278464
PEDAL = set()                                    # measured.json pedal: devices with a mark on the pedal, the only ones packed

# (shown name, kind, profile) — chosen from the E23 cost table and the E22 float-vs-desktop nulls: the cheapest, best
# nulling and best known of each kind
LITES = [
    ('Champ 5F1', 'Amp', 'fender-tweed-champ-5f1-input-1-preamp'),
    ('DC30 Ch1', 'Amp', 'matchless-dc30-channel-1-preamp'),
    ('AC15', 'Amp', 'vox-ac15-no-3-ef86-normal-preamp'),
    ('Tweed Deluxe', 'Amp', 'fender-tweed-deluxe-5e3-instrument-preamp'),
    ('Princeton', 'Amp', 'fender-princeton-reverb-aa1164-preamp'),
    ('Twin Reverb', 'Amp', 'fender-twin-reverb-ab763-preamp'),
    ('Plexi 1959', 'Amp', 'marshall-1959-super-lead-jumped-preamp'),
    ('JCM800', 'Amp', 'marshall-jcm800-2203-preamp'),
    ('5150 Lead', 'Amp', 'peavey-5150-lead-preamp'),
    ('SLO-100', 'Amp', 'soldano-slo-100-preamp'),
    ('Champ PA', 'Power', 'fender-tweed-champ-5f1-input-1'),
    ('Plexi PA', 'Power', 'marshall-1959-super-lead-jumped'),
    ('SLO PA', 'Power', 'soldano-slo-100'),
    ('5150 PA', 'Power', 'peavey-5150-lead'),
    ('Princeton PA', 'Power', 'fender-princeton-reverb-aa1164'),
    ('Twin PA', 'Power', 'fender-twin-reverb-ab763'),
    ('Tweed Dlx PA', 'Power', 'fender-tweed-deluxe-5e3-instrument'),
    ('JCM800 PA', 'Power', 'marshall-jcm800-2203'),
    ('AC15 PA', 'Power', 'vox-ac15-no-3-ef86-normal'),
    ('Rangemaster', 'Drive', 'dallas-rangemaster-treble-booster'),
    ('DOD 250', 'Drive', 'dod-250-overdrive-preamp-gray'),
    ('Bluesbreaker', 'Drive', 'marshall-bluesbreaker-mk-i'),
    ('SD-1', 'Drive', 'boss-sd-1-super-overdrive'),
    ('Klon', 'Drive', 'klon-centaur'),
    ('RAT', 'Dist', 'pro-co-rat-lm308'),
    ('DS-1', 'Dist', 'boss-ds-1a-distortion'),
    ('Big Muff', 'Dist', 'ehx-big-muff-pi-rams-head-violet'),
    ('Micro Amp', 'Drive', 'mxr-micro-amp'),
    ('Neve 1073', 'Drive', 'neve-1073-line-preamp-eh10023'),
    ('Series 600', 'EQ', 'soundcraft-series-600-mono-input'),
    ('API 312', 'Drive', 'api-312-preamp-vp312-rev-a'),
]
CABS = [('4x12 Green', 'air-marshall-greenback-sm57.wav'), ('1x12 Deluxe', 'air-deluxe-p12q-sm57.wav'),
        ('2x12 V30', 'air-v30-212-sm57.wav'), ('8x10 Bass', 'air-ampeg-810-md421.wav')]
# engine, kind, knobs (name, default 0..255), slots until measured (E23: gate, delay; cab 24 sections; hall 6 lines /4)
# the hall runs on the control CPU (rig/lean_wet.c), the plain Delay in its run (lean_models.c place): no DSP cost
RIG = [('NS-2 (DSP)', 'Gate', GATE, [('Thresh', 0), ('Decay', 197)], 1875),   # the old gate's level and close, near as the NS-2 goes
       ('Delay', 'Delay', DELAY, [('Mix', 70), ('Fdbk', 90), ('Time', 150), ('Mod', 0), ('Rate', 36)], 0),
       ('Hall', 'Reverb', HALL, [('Mix', 60), ('Decay', 70)], 0)]
MOD_SLOTS = 30000                               # until rig_emu.py has measured a modulation model
CAB_SLOTS = 8365                                # rig_emu.py, 8 sections and the Tightness all-pass
# extra amp-in-room cabs and the amps a player plays the pedal through (the cab's "Adjusted for"), mic removed
EXTRA = TREE / 'firmware/gp50/cabs'
ADJUST_POINTS = 48                              # the control CPU refits cab x correction at these (lean_cab_adjust)

FACTORY = [
    ('Champ Clean', ['Champ 5F1', 'Champ PA', '1x12 Deluxe', 'Delay', 'Hall']),
    ('Tweed Crunch', ['Tweed Deluxe', 'Tweed Dlx PA', '1x12 Deluxe', 'Hall']),
    ('AC15 Chime', ['AC15', 'AC15 PA', '2x12 V30', 'Delay', 'Hall']),
    ('Princeton', ['Princeton', 'Princeton PA', '1x12 Deluxe', 'Delay', 'Hall']),
    ('Twin Clean', ['Twin Reverb', 'Twin PA', '1x12 Deluxe', 'Delay', 'Hall']),
    ('Plexi', ['Plexi 1959', 'Plexi PA', '4x12 Green', 'Hall']),
    ('JCM800', ['JCM800', 'JCM800 PA', '4x12 Green', 'Delay', 'Hall']),
    ('5150 Lead', ['NS-2 (DSP)', '5150 Lead', '5150 PA', '4x12 Green', 'Delay']),
    ('SLO Lead', ['SLO-100', 'SLO PA', '2x12 V30', 'Delay', 'Hall']),
    ('RAT Champ', ['RAT', 'Champ 5F1', 'Champ PA', '2x12 V30', 'Delay', 'Hall']),
    ('DOD Champ', ['DOD 250', 'Champ 5F1', 'Champ PA', '1x12 Deluxe', 'Delay', 'Hall']),
    ('Bass DI', ['Neve 1073', '8x10 Bass']),
]
PEDALS = (('wah', 'Wah'), ('compressor', 'Comp'), ('overdrive', 'Drive'), ('distortion', 'Dist'), ('modulation', 'Mod'))
TRIM = ('EQ', 'Delay', 'Gate', 'Comp', 'Mod', 'Wah', 'Drive', 'Dist', 'Power')   # what an artist rig over the budget loses
# first, bypassed ones before; a Lite delay falls back to the lean one
DESKTOP = {'overdrives': 'Drive', 'distortions': 'Dist', 'wahs': 'Wah', 'compressors': 'Comp', 'gates': 'Gate',
           'modulations': 'Mod', 'eqs': 'EQ', 'delays': 'Delay'}


def desktop_kinds():
    """ChainSlots.h's lists: a document's name -> the slot the desktop offers it on"""
    text = (TREE / 'plugin/source/ChainSlots.h').read_text()
    return {name: kind for var, kind in DESKTOP.items()
            for name in re.findall(r'\{"([^"]+)"', re.search(rf'Option {var}\[\] = \{{(.*?)\n\}};', text, re.S).group(1))}


def doc_profiles(doc):
    path = TREE / doc
    return {Path(s['model']['file']).stem for s in json.loads(path.read_text()).get('profileSections', []) if 'model' in s} \
        or {path.stem} if path.exists() else set()


def switch_properties(document):
    return {p['label']: p for c in reversed(document.get('components', [])) if c['type'] == 'switch_res'
            and (p := c.get('properties', {})).get('label')}


def artist_rigs(models, collection):
    """the desktop's factory rigs (schematics/rigs) as patches: each device on the slot the rig puts it in with the rig's
    knobs (a desktop knob's value / 10 is its travel), delay and reverb as the lean ones; (name, slots, order, left out)"""
    lite = {(collection[m['source']]['doc'], collection[m['source']].get('section')): i      # the shortest, not a switch variant
            for i, m in sorted(enumerate(models), key=lambda e: -len(e[1]['source'])) if collection.get(m['source'], {}).get('doc')}
    named = {m['name']: i for i, m in enumerate(models)}
    cab = {Path(m['source']).stem: i for i, m in enumerate(models) if m['kind'] == 'Cab'}
    rigs = []
    for path in sorted((TREE / 'schematics/rigs').glob('*.rig')):
        x = ET.parse(path).getroot()
        param = {p.get('id'): float(p.get('value')) for p in x.iter('PARAM')}
        knobs = lambda slot: {knob_key(k.get('name')): float(k.get('value')) / 10 for k in x.iter('KNOB') if k.get('slot') == slot}
        doc = lambda slot: f'schematics/{x.get(slot + "_file")}'
        switches = {k.get('name'): int(k.get('value')) for k in x.iter('SWITCH') if k.get('slot') == 'amp'}
        slots, order, left = {}, list(range(len(KINDS))), []
        pedal = lambda s: next(iter([i for (d, _), i in lite.items() if d == doc(s)] + [
            i for i, m in enumerate(models) if m['engine'] == MOD and (m['source'] in doc_profiles(doc(s)) or m['kind'] == 'Comp' and m.get('doc') == doc(s))]), None)

        def place(i, travel, on=True, kind=None):
            if models[i]['name'] not in PEDAL:
                left.append(models[i]['name'] + ' (not measured)')
                return
            slots[KINDS.index(kind or models[i]['kind'])] = (i, [round(255 * min(max(travel.get(knob_key(n), v / 255), 0), 1))
                                                                  for n, v in models[i]['knobs']], int(on))
        whole = lite.get((doc('amp'), 'amp'))           # a whole-amp Lite: no power section to add
        amp = [lite.get((doc('amp'), 'preamp'), whole), lite.get((doc('amp'), 'power'))]
        if amp == [None, None]:
            rigs.append((path.stem, None, None, [Path(doc('amp')).stem]))
            continue
        resolved = set()
        for i, s in zip(amp, ('preamp', 'power amp')):
            if i is not None:
                lead = models[i]
                group = lead.get('switch_group')
                if group in switches:
                    throw = lead['switch_fits'].get(switches[group])
                    if throw is not None:
                        if throw['name'] in PEDAL:
                            i = named[throw['name']]
                        else:
                            left.append(throw['name'] + ' (not measured)')
                        resolved.add(group)
                place(i, knobs('amp'))
            elif whole is None:
                left.append(f'{Path(doc("amp")).stem} {s}')
        if switches.keys() - resolved:
            defaults = switch_properties(json.loads((TREE / doc('amp')).read_text()))
            for group, throw in switches.items():
                if group not in resolved and (group not in defaults or throw != int(defaults[group].get('select', 0) or 0)):
                    left.append(f'{group}={throw} (no fitted throw)')
        for s, kind in PEDALS:
            if not x.get(f'{s}_file'):
                continue
            i = pedal(s)
            if i is None:
                left.append(Path(doc(s)).stem)
                continue
            place(i, knobs(s), not param.get(f'{s}_bypass'), kind)
        if x.get('gate_file'):                         # the rig's gate until its Lite has a mark on the pedal
            gate = pedal('gate')
            place(gate, knobs('gate')) if gate is not None and models[gate]['name'] in PEDAL else \
                place(named['NS-2 (DSP)'], {k.replace('threshold', 'thresh'): v for k, v in knobs('gate').items()})
        if x.get('eq_file'):
            place(lite[doc('eq'), 'eq'], knobs('eq')) if (doc('eq'), 'eq') in lite else left.append(Path(doc('eq')).stem)
        if param.get('cab_enabled') and x.get('cabinet_ir_factory') in cab:
            place(cab[x.get('cabinet_ir_factory')], {})
        if x.get('delay_file'):                         # desktop echo: time 1.5 s and feedback 95 % at full travel
            d = knobs('delay')
            echo = {'time': (1500 * d.get('time', 0.3) - 20) / 480, 'fdbk': 0.95 * d.get('feedback', 0.3) / 0.85, 'mix': d.get('mix', 0.3),
                    'mod': d.get('depth', 0.5) * (d.get('chorus', 0) > 0.5), 'rate': d.get('rate', 0.7 / 4.9)}
            place(named['Delay'], echo) if pedal('delay') is None else place(pedal('delay'), d)
        if x.get('reverb_ir_factory'):
            place(named['Hall'], {'mix': param.get('reverb_mix', 0) / 100})
        for kind in sorted((k for k in TRIM if KINDS.index(k) in slots), key=lambda k: slots[KINDS.index(k)][2]):
            if PLACE(slots, order)[1]:
                break
            gone = models[slots.pop(KINDS.index(kind))[0]]
            left.append(gone['name'] + ' (budget)')
            if kind == 'Delay' and gone['engine'] != DELAY:
                place(named['Delay'], echo)
        rigs.append((path.stem[:13], slots, order, left))
    return rigs


class Placer:
    """the firmware's own placement and budget (ui/lean_models.c: rig_split, the one bar of both processors) built for
    the computer over this pack's costs: a patch's bar, whether it fits, the slots its control-CPU run takes"""
    def __init__(self, models, out):
        import ctypes
        rows = ',\n'.join(f'    {{ "", {KINDS.index(m["kind"])}, {m["engine"]}, 0, LEAN_NO_MODEL, {m["slots"]}u, {m["ctl"]}u, {m["ram"]}u, 1.0f, 0, 0u, {{ 0 }}, {{ 0 }} }}'
                          for m in models)
        (out / 'placer.c').write_text(
            '#include "lean_models.h"\nconst lean_model lean_model_table[] = {\n' + rows + '\n};\n'
            'const unsigned lean_model_count = sizeof lean_model_table / sizeof lean_model_table[0];\n'
            'const lean_switch lean_switch_table[1];\nconst unsigned lean_switch_count = 0;\n'
            'const lean_playback lean_playback_table[1];\nconst unsigned lean_playback_count = 0;\n'
            'const float lean_adjust_w[LEAN_ADJUST_POINTS];\n')
        ui = TREE / 'firmware/gp50/ui'
        run('cc', '-shared', '-fPIC', '-O1', f'-DGP5_BLOCK={SAMPLES}u', f'-I{ui}', ui / 'lean_models.c', out / 'placer.c', '-lm', '-o', out / 'placer.so')
        self.lib = ctypes.CDLL(str(out / 'placer.so'))
        self.fits = ctypes.c_int()
        self.limit = self.lib.lean_budget_limit()

    def __call__(self, slots, order):
        """(bar, fits, ctl) of the patch: slots {kind index: (model, knobs, on)}"""
        import ctypes
        body = b''.join(struct.pack(f'<HB{LEAN_KNOBS}Bx', *((slots[s][0], slots[s][2], *(list(slots[s][1]) + [0] * LEAN_KNOBS)[:LEAN_KNOBS]) if s in slots
                                               else (NO_MODEL, 0, *[0] * LEAN_KNOBS))) for s in range(len(KINDS)))
        p = ctypes.create_string_buffer(struct.pack('<14sBBH', b'', 0, 128, 1200) + body + bytes(order) + bytes(14))
        bar = self.lib.lean_budget_try(p, len(KINDS), 0, ctypes.byref(self.fits))
        return bar, bool(self.fits.value), self.lib.lean_patch_place(p) & 0xFFFF


def knob_key(name):
    return short(name.title()).lower()


def run(*cmd, **kw):
    return subprocess.run(list(map(str, cmd)), check=True, text=True, capture_output=True, **kw).stdout


def k_weighted(x):
    """ITU-R BS.1770-4's K-weighting at FS (along axis 0): its shelf and high-pass from their analog prototypes"""
    k, q, vh = np.tan(np.pi * 1681.974450955533 / FS), 0.7071752369554196, 10 ** (3.999843853973347 / 20)
    vb, d = vh ** 0.4996667741545416, 1 + k / q + k * k
    x = lfilter([(vh + vb * k / q + k * k) / d, 2 * (k * k - vh) / d, (vh - vb * k / q + k * k) / d],
                [1, 2 * (k * k - 1) / d, (1 - k / q + k * k) / d], x, axis=0)
    k, q = np.tan(np.pi * 38.13547087602444 / FS), 0.5003270373238773
    d = 1 + k / q + k * k
    return lfilter([1, -2, 1], [1, 2 * (k * k - 1) / d, (1 - k / q + k * k) / d], x, axis=0)


def loudness(x):
    """BS.1770-4 integrated loudness of x (samples, channels): 400 ms blocks, -70 LUFS and -10 LU gates"""
    y, n = k_weighted(x), int(0.4 * FS)
    z = np.array([np.sum(np.mean(y[i:i + n] ** 2, axis=0)) for i in range(0, len(y) - n + 1, n // 4)])
    z = z[z > 10 ** (-69.309 / 10)]
    return -0.691 + 10 * np.log10(np.mean(z[z > np.mean(z) / 10]))


def fit_cab(path, ref):
    """Bank 2008's fixed-pole parallel filter, fitted exactly as E23's cab_cost.py (least squares on the minimum-phase
    response, log grid), then each section b/a mapped to the trapezoidal SVF the Lite player runs (LiteBiquad<float>::set):
    its input weights add up into the cab's direct gain. Its level: K-weighted loudness at Level 5 the same as without
    it on ref, the K-weighted power spectrum of his take through the curated amps. Per step of Tightness (as
    Transparency's), all-pass sections fitted to the group delay of the share of the excess phase the plugin's CabShape
    keeps, so it only moves the phase."""
    rate, x = wavfile.read(path)
    x = x.astype(float) if x.ndim == 1 else x[:, 0].astype(float)
    if rate != FS:
        x = resample_poly(x, FS, rate)
    nf = 1 << 16
    w = 2 * np.pi * np.geomspace(20, FS / 2, 2000) / FS
    z = np.exp(-1j * w)
    response = np.fft.rfft(x, nf)
    magnitude = np.abs(response)
    peak = magnitude.max()
    log_magnitude = np.log(np.maximum(magnitude, peak * 1e-5))
    f = np.arange(len(magnitude)) * FS / nf
    low, high = (f / 200) ** 2, (f / 800) ** 2
    band = low / (1 + low) / (1 + high) ** 2                # the plugin's CabShape: loudness held under a guitar amp
    theta = 2 * np.pi * np.geomspace(20, 20000, CAB_SECTIONS) / FS
    radius = np.exp(-np.gradient(theta) / 2)
    dens = [(-2 * r * np.cos(t), r * r) for r, t in zip(radius, theta)]
    cols = [np.ones_like(z)]
    for a1, a2 in dens:
        den = 1 + a1 * z + a2 * z * z
        cols += [1 / den, z / den]
    m = np.vstack([np.array(cols).T.real, np.array(cols).T.imag])
    svf = []
    for a1, a2 in dens:
        g = np.sqrt((1 + a1 + a2) / (1 - a1 + a2))
        d0 = 4 / (1 - a1 + a2)
        svf.append((g, d0, (d0 - 1 - g * g) / g))
    poles = b''.join(struct.pack('<3f', 1 / (1 + g * (g + k)), g / (1 + g * (g + k)), g * g / (1 + g * (g + k))) for g, _, k in svf)
    weights = b''
    level = np.sqrt(ref.sum() / (ref * magnitude ** 2).sum())
    for t in np.linspace(0, 1, CAB_STEPS):                  # transparency: the log magnitude toward flat, minimum phase
        shaped = (1 - t) * log_magnitude
        shaped += 0.5 * np.log(np.sum(band * magnitude ** 2) / np.sum(band * np.exp(2 * shaped)))
        spectrum = minimum_phase_spectrum(shaped, nf)
        target = spectrum[np.round(w / (2 * np.pi) * nf).astype(int)] * level
        # relative error where the cab is 40 dB down: a plain fit leaves a -20 dB floor up to Nyquist that lets the Lites' aliasing through
        weight = np.tile(np.maximum(1, 0.01 * np.abs(target).max() / np.abs(target)), 2)
        coef, *_ = np.linalg.lstsq(m * weight[:, None], np.concatenate([target.real, target.imag]) * weight, rcond=None)
        direct, mix = coef[0], b''
        for i, (g, d0, k) in enumerate(svf):
            b0, b1 = coef[1 + 2 * i], coef[2 + 2 * i]
            c0, c1, c2 = (b0 + b1) * d0 / (4 * g * g), b0 * d0 / (2 * g), (b0 - b1) * d0 / 4
            direct += c2
            mix += struct.pack('<2f', c1 - c2 * k, c0 - c2)
        weights += struct.pack('<f', direct) + mix
    allpass = response * np.exp(-1j * np.angle(minimum_phase_spectrum(log_magnitude, nf))) * np.sign(x.sum() or 1)
    step = np.angle(allpass[1:] * np.conj(allpass[:-1]))
    step[log_magnitude[1:] <= np.log(peak * 1e-3)] = 0      # CabShape's unwrap: none through the noise
    edges = 2 * np.pi * np.geomspace(60, 8000, 22) / FS                   # the excess group delay over 1/3 octaves
    delay = -np.diff(np.interp(edges, 2 * np.pi * f / FS, np.concatenate([[0], np.cumsum(step)]))) / np.diff(edges)
    grid = np.sqrt(edges[1:] * edges[:-1])
    playing = np.interp(grid, 2 * np.pi * f / FS, log_magnitude) > np.log(peak) - 3.45     # within 30 dB

    def poles_of(u):                                        # radius and angle of each section's pole pair
        return zip(0.995 * expit(u[0::2]), np.pi * expit(u[1::2]))

    def allpass_delay(u):
        return sum((1 - r * r) / (1 - 2 * r * np.cos(grid - s * a) + r * r) for r, a in poles_of(u) for s in (1, -1))
    u, coefs = None, b''
    for t in np.linspace(0, 1, CAB_STEPS):                  # CabShape: (1 - tightness^1.5) of the excess phase stays
        starts = [np.ravel([(3.0, logit(h / (FS / 2))) for h in hz[:CAB_ALLPASS]]) for hz in ((100, 1000), (200, 3000), (80, 500), (400, 2000))]
        starts += [np.full(2 * CAB_ALLPASS, -3.0)] + ([u] if u is not None else [])    # nearly none, the last step's
        u = min((least_squares(lambda v: playing * (allpass_delay(v) - (1 - t ** 1.5) * delay), s) for s in starts), key=lambda q: q.cost).x
        coefs += b''.join(struct.pack('<2f', -2 * r * np.cos(a), r * r) for r, a in poles_of(u))
    data = poles + weights + coefs
    return struct.pack('<4I', 0x4243574C, 3, CAB_SECTIONS, 16 + len(data)) + data


def correction(path, nf=1 << 16):
    """the minimum-phase inverse of a playback amp's 1/3-octave level (FRFR / room EQ practice, research/amp-correction.md),
    at most 12 dB either way and only where it plays: within 12 dB of its 200 Hz - 4 kHz level, up to 8 kHz, fading to
    none half an octave outside; sampled at the refit's points (re, im)"""
    rate, x = wavfile.read(path)
    x = resample_poly(x.astype(float), FS, rate)
    f = np.maximum(np.fft.rfftfreq(nf, 1 / FS), 1)
    db = 20 * np.log10(np.maximum(np.abs(np.fft.rfft(x, nf)), 1e-9))
    grid = np.geomspace(1, f[-1], 4096)
    db = np.interp(f, grid, gaussian_filter1d(np.interp(grid, f, db), 1 / 3 / 2.35482 / np.log2(grid[1] / grid[0]), mode='nearest'))
    mid = (f >= 200) & (f <= 4000)
    db -= np.average(db[mid], weights=1 / f[mid])
    low = f[(f < 200) & (db < -12)].max(initial=20)
    high = min(8000, f[(f > 2000) & (db < -12)].min(initial=FS / 2))
    gate = np.sin(np.pi / 2 * np.clip(2 * np.log2(f / low) + 1, 0, 1) * np.clip(2 * np.log2(high / f) + 1, 0, 1)) ** 2
    c = minimum_phase_spectrum(np.clip(-db, -12, 12) * gate * np.log(10) / 20, nf)
    c = c[np.round(adjust_w() / (2 * np.pi) * nf).astype(int)]
    return np.ravel(np.column_stack([c.real, c.imag]))


def adjust_w():
    return 2 * np.pi * np.geomspace(20, 20000, ADJUST_POINTS) / FS


def minimum_phase_spectrum(log_magnitude, n):
    """the minimum-phase spectrum (rfft bins) of a log magnitude given on n // 2 + 1 bins, by the folded real cepstrum"""
    cep = np.fft.irfft(log_magnitude, n)
    fold = np.zeros(n)
    fold[0], fold[1:n // 2], fold[n // 2] = cep[0], 2 * cep[1:n // 2], cep[n // 2]
    return np.exp(np.fft.rfft(fold))


def short(name):
    """a knob name in about 8 characters, for a third of the 160-pixel screen"""
    words = {'Volume': 'Vol', 'Instrument': 'Inst', 'Microphone': 'Mic', 'Presence': 'Pres', 'Sensitivity': 'Sens',
             'Master': 'Mstr', 'Distortion': 'Dist', 'Sustain': 'Sust', 'Overdrive': 'Drive', 'Preamp': 'Pre',
             'Middle': 'Mid', 'Frequency': 'Freq', 'Transparency': 'Transp', 'Channel': 'Ch', 'Normal': 'Norm', 'Bright': 'Brt', 'Output': 'Out',
             'Version': 'V', 'Professional': 'Pro', 'Tightness': 'Tight'}
    return ' '.join(words.get(w, w) for w in name.split())


KIND_OF = {'drive': 'Drive', 'amp': 'Amp', 'amp preamp': 'Amp', 'power amp': 'Power', 'EQ': 'EQ', 'unreferenced': 'Power', 'dynamics': 'Comp',
           'modulation': 'Mod', 'gate': 'Gate', 'delay': 'Delay'}
MAKERS = ('Fender ', 'Marshall ', 'Mesa Boogie ', 'Vox ', 'Ampeg ', 'Boss ', 'EHX ', 'MXR ', 'Pro Co ', 'Dunlop ')


def display_name(stem, variant=''):
    """a picker name from the document's: no maker for the well-known ones, no board revision codes"""
    stem = stem.replace(' - ', ' ')
    for maker in MAKERS:
        if stem.startswith(maker):
            stem = stem[len(maker):]
    words = [w for w in stem.split() if not re.fullmatch(r'A[AB]\d+|EH\d+|VP\d+|\d+E\d+', w)]
    return short(' '.join(words + [w.upper() if w in ('i', 'ii') else w.title() for w in variant.split('-') if w]))


def current_doc(doc):
    """a fitted document under the name the desktop has now: one document per amp or pedal, its channels and versions
    on a switch ('Peavey 5150 - Lead' is 'Peavey 5150')"""
    return doc if (TREE / doc).exists() else str(Path(doc).with_name(Path(doc).stem.split(' - ', 1)[0] + '.livewdf'))


def collection_lites(collection):
    """every Lite of the collection not in LITES: (name, kind, profile), a switch variant named after its document"""
    curated = {p for _, _, p in LITES}
    desktop = desktop_kinds()
    stem = lambda p, m: re.sub(r'-preamp$', '', p) if m['type'] == 'amp preamp' else p
    docs = {stem(k, m): Path(m['fitted_doc']).stem for k, m in collection.items() if m.get('doc')}
    extra = []
    for p, m in collection.items():
        if p in curated:
            continue
        kind, base = 'Amp' if (m.get('section') or '').startswith('amp') else KIND_OF[m['type']], stem(p, m)
        own = docs.get(base)                    # a variant with its own document is named after that document's base Lite
        root = (min if own else max)((d for d in docs if (base == d or base.startswith(d + '-')) and docs[d] == (own or docs[d])),
                                     key=len, default=None)
        if kind not in ('Amp', 'Power'):
            kind = desktop.get(Path(m.get('doc', '')).stem, None if kind == 'Drive' else kind)
        if kind is None:                        # a drive the desktop offers on none of its slots
            continue
        doc = docs[root] if root else base.replace('-', ' ').title()
        name = m.get('picker_name') or display_name(doc, base[len(root) + 1:] if root else '') + (' PA' if kind == 'Power' else '')
        extra.append((name, kind, p))
    return extra


def collapse_switch_lites(models, collection):
    """one model per device switch, in the shape the desktop's Lite switch uses (a throw's move reloads the Lite at
    that throw): the base Lite's row leads with a stepped knob whose value is the throw, each fitted throw follows as a
    hidden member row playing its own blob, knob table and gain; a throw without a fit rides the nearest fitted row,
    never Full"""
    rows = {}
    for m in models:
        c = collection.get(m.get('source', ''))
        if c and c.get('doc') and c.get('section'):
            rows.setdefault((c['doc'], c['section']), []).append(m)
    leads = []
    for (doc, _), rr in rows.items():
        x = json.loads((TREE / doc).read_text())
        props = switch_properties(x)
        bases, fitted = [], {}
        for s in x.get('profileSections', []):
            f = (s.get('model') or {}).get('file')
            if not f:
                continue
            if s.get('when') and len(s['when']) == 1:
                (lab, pos), = s['when'].items()
                fitted.setdefault(lab, {})[int(pos)] = Path(f).stem
            else:
                bases.append(Path(f).stem)
        bysrc = {m['source']: m for m in rr}
        bases = [b for b in bases if b in bysrc]    # a when-less section of another bucket (the power base) is not this one's
        if len(bases) != 1:
            continue
        for lab, pos_fits in fitted.items():
            if lab not in props:
                continue
            fits = {p: bysrc[m] for p, m in pos_fits.items() if m in bysrc}
            if not fits:
                continue
            lead = bysrc[bases[0]]
            select = int(props[lab].get('select', 0) or 0)
            steps = props[lab]['steps'].split('|') if props[lab].get('steps') else []
            throws = sorted(set(fits) | {select})
            if len(throws) < 2 or len(throws) > 32 or lead.get('throws'):
                continue
            names = [(steps[p] if steps and p < len(steps) else str(p + 1)) for p in throws]
            lead['throws'], lead['throw_names'] = len(throws), names
            lead['switch_group'], lead['switch_fits'] = lab, {p: fits.get(p, lead) for p in throws}
            sn = short(lab)
            at = next((k for k, (n, _) in enumerate(lead['knobs']) if n.lower().startswith(lab.lower())), None)
            if at is None:
                at = len(lead['knobs'])
                lead['knobs'].append((sn, round(throws.index(select) * 255 / (len(throws) - 1))))
            lead['knobs'][at] = (sn, lead['knobs'][at][1])
            lead['step_knob'] = at
            members = [(throws.index(p), m) for p, m in fits.items() if m is not lead]
            for t, m in sorted(members):
                m['throw_of'] = t
                label = lead['knobs'][at][0]
                if all(n != label for n, _ in m['knobs']):
                    m['knobs'].append((label, round(255 * t / (len(throws) - 1))))
            leads.append((lead, [m for _, m in sorted(members)]))
    if not leads:
        return models
    after, hide = {}, set()                  # members ride with their lead even when a plain row sorts first
    for lead, members in leads:
        after[id(lead)] = members
        hide.update(id(m) for m in members)
    out = []
    for m in models:
        if id(m) in hide:
            continue
        out.append(m)
        out.extend(after.get(id(m), []))
    return out


def cab_name(ir):
    words = re.sub(r'^air-', '', Path(ir).stem).rsplit('-', 1)[0].split('-')
    return ' '.join(w.upper() if any(ch.isdigit() for ch in w) else w.title() for w in words)


def cycles(slots):
    return (slots * CYCLES_PER_KSLOT + 999) // 1000


def c_str(s):
    return '"' + s.replace('"', '') + '"'


def patch_levels(opengp5, out, models, patches):
    """each patch's level byte for TARGET_LUFS, from the patch at level 32 (no limiting) on the host build of the DSP's
    rig: the control CPU's delay and hall are not in it"""
    rig_emu.BLOCK = SAMPLES
    probe, rows = rig_emu.host_probe(opengp5, out), [dict(m, file=m.get('file')) for m in models]
    x = np.fromfile(out / 'take-44k1.f32', np.float32)
    x = np.round(x[:len(x) // SAMPLES * SAMPLES] / (1.26 / 0.8706) * 2 ** 31).astype(np.int32)
    levels, short = [], []
    for pname, slots, order, _ in patches:
        ids, on = [s and s[0] for s in slots], [s[2] if s else 0 for s in slots]
        knobs = [list(s[1]) + [0] * (LEAN_KNOBS - len(s[1])) if s else [0] * LEAN_KNOBS for s in slots]
        frames = rig_emu.patch_frames(out, rows, ids, knobs, on, order) + [rig_emu.frame(rig_emu.CMD_SET, struct.pack('<HI', 0x306, 32))]
        level = round(32 * 10 ** ((TARGET_LUFS - loudness(rig_emu.play(probe, frames, rows, ids, knobs, x, move=False, on=on)[1].T)) / 20))
        short += [f'{pname} {20 * np.log10(level / 255):.1f} dB'] if level > 255 else []
        levels.append(min(level, 255))
    if short:
        print('under the loudness target by (the level byte gives +6 dB at most): ' + ', '.join(short), file=sys.stderr)
    return levels


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--opengp5', type=Path, required=True, help='the OpenGP5 tree: its DSP headers for the host build of the rig')
    ap.add_argument('--costs', type=Path, default=Path(__file__).with_name('measured.json'),
                    help='worst slots per model, measured by test/rig_emu.py (default: measured.json here)')
    ap.add_argument('--lites', type=Path, action='append', help='a GP-50 Lite collection (blobs/, manifest.json) to take the Lites from instead of exporting the shipped ones; repeat for more, the first holding a Lite wins')
    ap.add_argument('--all', action='store_true', help='every Lite of --lites and every cab IR, not only the curated set')
    ap.add_argument('--block', type=int, help='samples per DSP block (default firmware.json\'s)')
    ap.add_argument('--mods', type=Path, action='append', help='modulation, delay and dynamics models (pack_mod.py\'s or pack_dyn.py\'s OUT_DIR)')
    a = ap.parse_args()
    out = a.out
    (out / 'blobs').mkdir(parents=True, exist_ok=True)
    measured = json.loads(a.costs.read_text()) if a.costs.exists() else {}
    global SAMPLES, CTL
    SAMPLES = json.loads((TREE / 'firmware/gp50/opengp5/firmware.json').read_text())['audio'].get('block', 64) if a.block is None else a.block
    if measured.get('block', 64) != SAMPLES or measured.get('ctl_block', SAMPLES) != SAMPLES:
        sys.exit(f'{a.costs}: measured at {measured.get("block", 64)}-sample blocks, not {SAMPLES}: test/rig_emu.py --block {SAMPLES} (and --ctl)')
    CTL = measured.get('ctl', {})
    wet = measured['ctl_wet']                     # rig_emu.py --ctl: delay and hall on, the delay only, neither
    PEDAL.update(measured['pedal'])
    per64 = lambda name, d: measured['slots'][name] * 64 // SAMPLES if name in measured.get('slots', {}) else d
    host = out / 'lite_host'
    if not host.exists():
        run('g++', '-std=c++20', '-O1', f'-I{TREE}/plugin/source', f'-I{TREE}/src', f'-I{TREE}/firmware/gp50/embedded',
            TREE / 'firmware/gp50/tools/lite_host.cpp', TREE / 'firmware/gp50/embedded/lite_player.cpp', '-o', host)
    table = {r.split(',')[0]: r.split(',') for r in COST_TABLE.read_text().splitlines()[1:]}
    profiles = TREE / 'schematics/power-profiles'
    refused = run(host, 'export', FS, out / 'blobs', *[profiles / f'{p}.json' for _, _, p in LITES])
    if refused.strip():
        sys.exit(refused)
    collection = {m['name']: dict(m, dir=d, **({'doc': current_doc(m['doc']), 'fitted_doc': m['doc']} if m.get('doc') else {}))
                  for d in reversed(a.lites or []) for m in json.loads((d / 'manifest.json').read_text())['models']}
    # a collection Lite counts its worst block with every knob moving, until rig_emu.py measured that same blob
    worst = {r['profile']: r['all_knobs_block'] for d in reversed(a.lites or []) for r in map(json.loads, (d / 'cost.jsonl').open())}
    lites = LITES + (collection_lites(collection) if a.all else [])
    cabs = CABS + ([(cab_name(ir.name), ir.name) for ir in sorted((TREE / 'plugin/assets/ir/cabinet').glob('*.wav'))
                    if ir.name not in {i for _, i in CABS}] if a.all else [])
    layout = lambda p: struct.unpack_from('<I', (out / 'blobs' / f'{p}.lite').read_bytes(), 8)[0]
    current = layout(LITES[0][2])
    for _, _, p in lites:
        if p in collection:
            (out / 'blobs' / f'{p}.lite').write_bytes((collection[p]['dir'] / 'blobs' / f'{p}.lite').read_bytes())
    if stale := [p for _, _, p in lites if layout(p) != current]:
        sys.exit('exported for another Lite player layout, re-export: ' + ' '.join(stale))
    di = np.fromfile(DI, dtype=np.float32)
    di = resample_poly(di[:48000 * 4], 147, 160).astype(np.float32)
    di = di[:len(di) // 64 * 64]
    di.tofile(out / 'di-44k1.f32')

    models = []
    for name, kind, profile in lites:
        blob = (out / 'blobs' / f'{profile}.lite').read_bytes()
        prof = json.loads(((collection[profile]['dir'] / 'json' if profile in collection else profiles) / f'{profile}.json').read_text())
        knobs = []
        for kn in prof.get('knobs', []):
            d = kn.get('default', 0.5)
            if isinstance(kn.get('pot_change'), dict) and kn['pot_change'].get('reversed'):
                d = 1 - d
            if kn.get('switch_group'):
                knobs.append((kn['name'], kn['default']))
            else:
                knobs.append((short(kn['name']), int(round(255 * min(max(d, 0), 1)))))
        gain = collection.get(profile, {}).get('gain')
        if gain is None:
            run(host, 'play', out / 'blobs' / f'{profile}.lite', out / 'di-44k1.f32', out / 'ref.f32',
                *[f'{v / 255:.6f}' for _, v in knobs])
            y = np.fromfile(out / 'ref.f32', dtype=np.float32)
            gain = 0.1 / float(np.sqrt(np.mean(y.astype(float) ** 2)))
        if name in measured.get('slots', {}) and (profile not in collection or measured.get('blobs', {}).get(name) == zlib.crc32(blob)):
            slots = per64(name, 0)
        else:
            slots = worst.get(profile, collection[profile]['slots']) if profile in collection else int(table[profile][6])
        models.append(dict(name=name, kind=kind, engine=LITE, slots=slots, ram=len(blob) - 16, data=blob, file=f'blobs/{profile}.lite',
                           gain=gain, knobs=knobs, source=profile))
    if a.all:
        switch_rows = collapse_switch_lites([m for m in models if m['engine'] == LITE], collection)
        models = switch_rows + [m for m in models if m['engine'] != LITE]
    take = resample_poly(np.fromfile(TAKE, np.float32)[:48000 * 6], 147, 160).astype(np.float32)
    take[:len(take) // 64 * 64].tofile(out / 'take-44k1.f32')
    lite, ref = {m['name']: m for m in models}, 0
    for amp, power in [(n, w) for n, k, p in LITES if k == 'Amp' for w, _, q in LITES if q + '-preamp' == p]:
        for m, src, dst in ((lite[amp], 'take-44k1.f32', 'amp.f32'), (lite[power], 'amp.f32', 'ref.f32')):
            run(host, 'play', out / m['file'], out / src, out / dst, *[f'{v / 255:.6f}' for _, v in m['knobs']])
        p = welch(k_weighted(np.fromfile(out / 'ref.f32', np.float32)), FS, nperseg=1 << 16)[1]
        ref = ref + p / p.sum()
    extra = list(csv.DictReader((EXTRA / 'SOURCES.csv').open()))
    for name, ir in [(n, TREE / 'plugin/assets/ir/cabinet' / i) for n, i in cabs] + [(r['name'], EXTRA / r['file']) for r in extra if r['kind'] == 'cab']:
        data = fit_cab(ir, ref)
        (out / 'blobs' / f'{Path(ir).stem}.cab').write_bytes(data)
        models.append(dict(name=name, kind='Cab', engine=CAB, slots=per64(name, CAB_SLOTS), ram=0, data=data,
                           file=f'blobs/{Path(ir).stem}.cab',
                           gain=1.0, knobs=[('Level', 128), (short('Transparency'), 0), (short('Tightness'), 128)], source=ir.name))
    for mods, m in [(d, m) for d in a.mods or [] for m in json.loads((d / 'manifest.json').read_text())['models']]:
        data = (mods / m['file']).read_bytes()
        version, = struct.unpack_from('<I', data, 4)
        expected = measured.get('blobs', {}).get(m['name'])
        if expected is not None and expected != zlib.crc32(data):
            sys.exit(f'{m["name"]}: the measured costs refer to a different blob')
        if SAMPLES % 32 and version == 3 and struct.unpack_from('<I', data, 16)[0] == 1:
            sys.exit(f'{m["name"]}: compact phaser data needs a multiple of 32 samples')
        (out / m['file']).write_bytes(data)
        models.append(dict(name=m['name'], kind=m['kind'], engine=MOD, slots=per64(m['name'], MOD_SLOTS),
                           ram=len(data) - 16 + m['state'], data=data, file=m['file'], gain=1.0, doc=m.get('doc'),
                           knobs=[(short(n), v) for n, v in m['knobs']], source=m['source']))
    for name, kind, engine, knobs, slots in RIG:
        models.append(dict(name=name, kind=kind, engine=engine, slots=per64(name, slots), ram=0, data=b'',
                           gain=1.0, knobs=knobs, source='rig'))
    models.sort(key=lambda m: (KINDS.index(m['kind']), m['name'].lower()))
    if len({m['name'] for m in models}) < len(models) or len(models) > NO_MODEL:
        sys.exit(f'model names must be unique and the pack can hold at most {NO_MODEL} models')
    index = {m['name']: i for i, m in enumerate(models)}
    slug = lambda s: re.sub(r'[^a-z0-9]+', '-', s.lower()).strip('-')
    table = (TREE / 'plugin/source/OutputEffects.cpp').read_text().split('cabinetSuggestions[] = {')[1].split('};')[0]
    cab_of = {Path(m['source']).stem: i for i, m in enumerate(models) if m['kind'] == 'Cab'}
    for m in models:                              # the desktop's suggested cabinet for the amp (OutputEffects.cpp)
        m['cab'] = next((cab_of.get(c, NO_MODEL) for p, c in re.findall(r'\{"([^"]+)", "([^"]+)"\}', table)
                         if m['kind'] in ('Amp', 'Power') and (m['source'] + '-').startswith(slug(p) + '-')), NO_MODEL)
        m['ctl'] = max(CTL.get(m['name'], [m['slots'] * SAMPLES // 40] * 2)) if m['engine'] in (LITE, MOD, CAB, GATE) else \
            wet[1] - wet[2] if m['engine'] == DELAY else wet[0] - wet[1]       # the wet's instructions with it on over without
    global PLACE
    PLACE = Placer(models, out)

    rigs = artist_rigs(models, collection)
    for pname, slots, order, left in rigs:
        ctl = PLACE(slots, order)[2] if slots else 0
        on_ctl = ', '.join(models[slots[s][0]]['name'] for s in slots or () if ctl >> s & 1)
        print(f'{pname:14} ' + (f'left out: {", ".join(left)}' if left else 'complete') + (f'; control CPU: {on_ctl}' if ctl else ''),
              file=sys.stderr)
    for pname, _ in FACTORY:
        print(f'{pname:14} complete', file=sys.stderr)
    patches, report = [], []
    for pname, slots, order in [r[:3] for r in rigs if r[1]] + [(p, {KINDS.index(models[index[n]]['kind']): (
            index[n], [v for _, v in models[index[n]]['knobs']], 1) for n in names}, list(range(len(KINDS)))) for p, names in FACTORY]:
        total, fits, ctl = PLACE(slots, order)
        report.append((pname, total, 100.0 * total / PLACE.limit, fits))
        patches.append((pname, [slots.get(k) for k in range(len(KINDS))], order, ctl))
    if len(patches) > 0x7D:
        sys.exit('the rig list holds at most 125 factory patches (lean_ui.c RIG_FACTORY)')

    data, offsets = b'', []
    for m in models:
        offsets.append(len(data))
        data += m['data'] + bytes(-len(m['data']) % 8)
    c = ['/* generated by firmware/gp50/tools/pack_models.py: the lean firmware\'s models and factory patches; the model data',
         ' * itself (lean_pack_data.c) is written by the same run at build time */', '#include "../../ui/lean_models.h"', '',
         f'extern const uint8_t lean_pack_data[{len(data)}];', '',
         'const lean_model lean_model_table[] = {']
    header = (TREE / 'firmware/gp50/ui/lean_models.h').read_text()
    for i, m in enumerate(models):
        names = ', '.join(c_str(n) for n, _ in m['knobs']) or '0'
        defaults = ', '.join(str(v) for _, v in m['knobs']) or '0'
        if 'throw_of' in m:
            defaults += f', {m["throw_of"]}'          # a switch member row: lead's knob table, its own blob and gain
        elif len(m['knobs']) < LEAN_KNOBS:
            defaults += ', 255'                       # not a member: the byte past its knobs reads 0xFF (lean_throw_of)
        where = f'lean_pack_data + {offsets[i]}, {len(m["data"])}u' if m['data'] else '0, 0u'
        cab = 'LEAN_NO_MODEL' if m['cab'] == NO_MODEL else m['cab']
        c.append(f'    {{ {c_str(m["name"])}, {KINDS.index(m["kind"])}, {m["engine"]}, {len(m["knobs"])}, {cab}, {m["slots"]}u, {m["ctl"]}u, '
                 f'{m["ram"]}u, {m["gain"]:.9e}f, {where}, {{ {names} }}, {{ {defaults} }} }},')
    most = max(len(m['knobs']) + ('throw_of' in m) for m in models)
    if most > LEAN_KNOBS:
        sys.exit(f'a model has {most} knobs: raise LEAN_KNOBS in ui/lean_models.h')
    arena, delay = (int(re.search(rf'#define {n} (\d+)u', header).group(1)) for n in ('LEAN_RAM_ARENA', 'LEAN_DELAY_EXTRA'))
    if any(m['ram'] > arena + delay * (m['kind'] == 'Delay') for m in models if m['engine'] in (LITE, MOD)):
        sys.exit('a model is larger than its DSP arena: raise LEAN_RAM_ARENA or LEAN_DELAY_EXTRA in ui/lean_models.h')
    fnv = lambda s: functools.reduce(lambda h, b: (h ^ b) * 16777619 & 0xFFFFFFFF, s.encode(), 2166136261)
    knob_id = lambda h: (h ^ h >> 16) & 0xFFFF
    knob_ids = lambda ks: {knob_id(fnv(n) + [k for k, _ in ks[:i]].count(n) & 0xFFFFFFFF) for i, (n, _) in enumerate(ks)}
    if len({fnv(m['name']) for m in models} - {0}) < len(models) or any(len(knob_ids(m['knobs'])) < len(m['knobs']) for m in models):
        sys.exit('a saved patch names models and knobs by their names\' FNV-1a (lean_firmware.c name_id): rename the clash')
    c += ['};', 'const unsigned lean_model_count = sizeof lean_model_table / sizeof lean_model_table[0];', '']
    old = json.loads(Path(__file__).with_name('saved_packs.json').read_text())     # packs whose saves named models by row
    nth = lambda ks: [(k, ks[:j].count(k)) for j, k in enumerate(ks)]              # a repeated knob name by its turn
    for o in old:                                  # per old row: this pack's row, then each old knob's place here
        c.append(f'static const lean_old_row old_{o["pack"]}[] = {{')
        for name, *knobs in o['models']:
            i = index.get(name)
            new = nth([n for n, _ in models[i]['knobs']]) if i is not None else []
            row = [new.index(k) if k in new else 0xFF for k in nth(knobs)]
            dest = 'LEAN_NO_MODEL' if i is None else i
            c.append(f'    {{ {dest}, {{ {", ".join(map(str, row + [0xFF] * (LEAN_KNOBS - len(row))))} }} }},')
        c.append('};')
    c += ['const lean_old_pack lean_old_packs[] = {', *[f'    {{ 0x{o["pack"]}u, {len(o["models"])}u, old_{o["pack"]} }},' for o in old],
          '};', 'const unsigned lean_old_pack_count = sizeof lean_old_packs / sizeof lean_old_packs[0];', '',
          'const lean_patch lean_factory[] = {']
    levels = patch_levels(a.opengp5, out, models, patches)
    for (pname, slots, order, ctl), level in zip(patches, levels):
        body = []
        for slot in slots:
            if slot is None:
                body.append('{ LEAN_NO_MODEL, 0, { 0 } }')
            else:
                body.append('{ %d, %d, { %s } }' % (slot[0], slot[2], ', '.join(map(str, slot[1])) or '0'))
        c.append(f'    {{ {c_str(pname)}, 0, {level}, 1200, {{ {", ".join(body)} }}, {{ {", ".join(map(str, order))} }}, 0x{ctl:x} }},')
    c += ['};', 'const unsigned lean_factory_count = sizeof lean_factory / sizeof lean_factory[0];', '',
          f'const float lean_adjust_w[{ADJUST_POINTS}] = {{ {", ".join(f"{v:.9e}f" for v in adjust_w())} }};', '',
          'const lean_playback lean_playback_table[] = {']
    c += [f'    {{ {c_str(r["name"])}, {{ {", ".join(f"{v:.6e}f" for v in correction(EXTRA / r["file"]))} }} }},' for r in extra if r['kind'] == 'playback']
    c += ['};', 'const unsigned lean_playback_count = sizeof lean_playback_table / sizeof lean_playback_table[0];', '']
    switches = [(index[m['name']], m) for m in models if 'throws' in m]
    for _, m in switches:
        c.append(f'static const char *const throw_names_{index[m["name"]]}[] = '
                 f'{{ {", ".join(c_str(n) for n in m["throw_names"])} }};')
    c += ['', 'const lean_switch lean_switch_table[] = {']
    for sw_model, m in switches:
        row = ', '.join(str(index[member['name']]) for member in m['switch_fits'].values())
        c.append(f'    {{ {sw_model}, {m["step_knob"]}, {m["throws"]}, throw_names_{index[m["name"]]}, {{ {row} }} }},')
    c += ['};', 'const unsigned lean_switch_count = sizeof lean_switch_table / sizeof lean_switch_table[0];', '']
    fw = TREE / 'firmware/gp50/opengp5/nds32'
    delay_ram = max([arena] + [m['ram'] for m in models if m['kind'] == 'Delay' and m['engine'] in (LITE, MOD)])
    (fw / 'lean_pack_limits.h').write_text(f'#define RIG_DELAY_EXTRA {(delay_ram - arena + 7) // 8 * 8}u\n')
    (fw / 'lean_pack.c').write_text('\n'.join(c))
    (fw / 'lean_pack_data.c').write_text(
        '/* generated by firmware/gp50/tools/pack_models.py (not in git): the model data of lean_pack.c */\n#include <stdint.h>\n'
        f'__attribute__((aligned(8))) const uint8_t lean_pack_data[{len(data)}] = {{\n'
        + ',\n'.join(','.join(str(b) for b in data[i:i + 32]) for i in range(0, len(data), 32)) + '\n};\n')
    manifest = dict(version=1, cycles_per_kslot=CYCLES_PER_KSLOT, limit_cycles=PLACE.limit,
                    models=[dict(name=m['name'], kind=m['kind'], engine=m['engine'], slots=m['slots'], file=m.get('file'),
                                 cycles=cycles(m['slots']), ram=m['ram'], bytes=len(m['data']), gain=m['gain'],
                                 knobs=m['knobs'], source=m['source'], **({'throws': m['throws'], 'throw_names': m['throw_names'],
                                                                           'step_knob': m['step_knob']} if 'throws' in m else {}))
                            for m in models],
                    patches=[dict(name=p, models=[models[i[0]]['name'] for i in s if i is not None], cycles=t, level=lv,
                                  percent_of_limit=round(pc, 1), slots=s, order=o, ctl=ctl)
                             for (p, s, o, ctl), (_, t, pc, _), lv in zip(patches, report, levels)],
                    pack_bytes=sum(len(m['data']) for m in models))
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=1))
    for p, t, pc, _ in report:
        print(f'{p:14} {t:7} cycles {pc:5.1f} % of the limit')
    print(f'{len(models)} models, {manifest["pack_bytes"]} bytes of model data')
    if not all(f for *_, f in report):
        sys.exit('a factory patch does not fit the budget')


if __name__ == '__main__':
    main()
