#!/usr/bin/env python3
"""Reduce the sections of packed GP-50 modulation and dynamics blobs once more, gated by the null.

  reduce_mod.py SRC_DIR OUT_DIR [--gate -40] [--compact] [--only NAME,...]

pack_mod.py's shortest() keeps a run of sections within 3 % of its response; this pass takes each run of a step to the
fewest sections (balanced truncation, pack_mod.balanced) that keep the whole device's output on take-143950 at the
default knobs within GATE dB of SRC's and its 46 ms window levels within 0.1 dB, run by run. It works on the packed
blobs because pack_mod.py needs the Full renders to pack them again. Compact models use extra panel corners and reduce
phaser coefficient tables and LFO thump filters for pedal playback."""
import argparse, json, struct, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
from scipy.signal import resample_poly

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pack_mod as M                                    # noqa: E402


def sos_of(p):
    """pack_mod.svf's inverse: a section's b/a from its SVF words (g1 g2 g3 n0 n1 n2)"""
    g = p[1] / p[0]
    k = (1 / p[0] - 1) / g - g
    d0 = 1 + g * g + g * k
    s, d, a = 4 * g * g * (p[5] + p[3]) / d0, 2 * g * (p[4] + p[3] * k) / d0, 4 * p[3] / d0
    return [((s + a) / 2 + d) / 2, (s - a) / 2, ((s + a) / 2 - d) / 2, 2 * (g * g - 1) / d0, 2 * (1 + g * g) / d0 - 1]


def parse(blob):
    head, body = blob[:16], blob[16:16 + struct.unpack('<4I', blob[:16])[2]]
    words = M.HEAD.unpack(body[:28])[3]
    w, at, steps = body[len(body) - 4 * words:], 0, []
    while at < len(w):
        step, at, items = list(struct.unpack('<5I', w[at:at + 20])), at + 20, []
        for _ in range(step[4]):
            n = struct.unpack('<I', w[at:at + 4])[0] >> 16
            items.append(w[at:at + 4 + 4 * n])
            at += 4 + 4 * n
        steps.append((step, items))
    return head, body[:len(body) - 4 * words], steps


def build(head, front, steps):
    words = b''.join(struct.pack('<5I', *step[:4], len(items)) + b''.join(items) for step, items in steps)
    body = M.HEAD.pack(*M.HEAD.unpack(front[:28])[:3], len(words) // 4, *M.HEAD.unpack(front[:28])[4:]) + front[28:] + words
    return head[:8] + struct.pack('<I', len(body)) + head[12:16] + body


PHASER_POINTS, THUMP_STRIDE, COMPACT_VERSION = 64, 32, 3


def compact_phaser(blob):
    start = 16 + M.HEAD.size + 4 * M.KNOBS + M.LFO_SIZE + M.CHIPS * M.CHIP_SIZE
    stage_flags = struct.unpack_from('<I', blob, start)[0]
    if stage_flags & 0x100:
        return blob
    first_table = len(blob) - 4 * M.STAGES * M.TABLE
    prefix = bytearray(blob[:first_table])
    struct.pack_into('<I', prefix, start, stage_flags | 0x100)
    struct.pack_into('<I', prefix, 4, COMPACT_VERSION)
    # The thump path depends on the LFO only. Substitute the bilinear transform at the lower sample rate.
    k = (THUMP_STRIDE - 1) / (THUMP_STRIDE + 1)
    def move(p0, p1, p2):
        return (p0 + k * p1 + k * k * p2, 2 * k * (p0 + p2) + (1 + k * k) * p1, k * k * p0 + k * p1 + p2)
    thump = start + 4 * (4 + 6 + 11 + 3 * M.STAGES + M.CURVE + 16)
    for i in range(3):
        offset = thump + 32 * i
        original = struct.unpack_from('<8f', prefix, offset)
        if not any(original[3:6]):
            continue
        b0, b1, b2, a1, a2 = sos_of(original)
        b, a = move(b0, b1, b2), move(1.0, a1, a2)
        struct.pack_into('<8f', prefix, offset, *M.svf(*(v / a[0] for v in (*b, *a[1:]))), 0.0, 0.0)
    table = np.frombuffer(blob[first_table:], dtype='<f4').reshape((M.STAGES, M.TABLE))
    reduced = np.array([np.interp(np.linspace(0, M.TABLE - 1, PHASER_POINTS), np.arange(M.TABLE), row)
                        for row in table], dtype='<f4').tobytes()
    size = len(prefix) + len(reduced)
    struct.pack_into('<I', prefix, 8, size - 16)
    struct.pack_into('<I', prefix, 16 + 12, (size - start) // 4)
    return prefix + reduced


def reduce_graph(blob, host, work, cases, gate, window, level=None):
    head, front, steps = parse(blob)
    training = [(x, k, M.play(host, blob, x, k, work)) for x, k in cases]
    before = sum(len(i) for _, i in steps)
    for step, items in steps:
        k = 0
        while k < len(items):
            j = k
            while j < len(items) and items[j][0] == M.BIQUAD:
                j += 1
            sos = [sos_of(struct.unpack('<6f', items[i][4:28])) for i in range(k, j)]
            for order in range(2, 2 * len(sos), 2):
                try:
                    r = M.balanced(sos, order)
                    replacement = [M.layer_words(None, {'biquad44': q}) for q in r] if r else None
                except (ValueError, np.linalg.LinAlgError):
                    continue
                if not replacement:
                    continue
                saved = items[:]
                items[k:j] = replacement
                trial = build(head, front, steps)
                for x, knobs, ref in training:
                    y = M.play(host, trial, x, knobs, work)
                    if not np.all(np.isfinite(y)) or np.mean((y - ref) ** 2) > 10 ** (gate / 10) * np.mean(ref ** 2):
                        break
                    if (level is not None and abs(M.rms_db(y) - M.rms_db(ref)) > level) or window_db(ref, y) > window:
                        break
                else:
                    j = k + len(replacement)
                    break
                items[:] = saved
            k = max(j, k + 1)
    after = sum(len(i) for _, i in steps)
    return build(head, front, steps), before, after
def table_detector(blob):
    if M.HEAD.unpack(blob[16:44])[0] != 0:
        return blob
    head, front, steps = parse(blob)
    for _, items in steps:
        for i, item in enumerate(items):
            word, = struct.unpack_from('<I', item)
            if word & 0xFF != 6 or word & 0xC000:   # MOD_DYNAMICS, MOD_RECTIFIER_TABLE, MOD_BLOCK_VCA
                continue
            # The five knob IDs, four 17-point laws, the peak-filter law and the high-pass precede the rectifier.
            clip, diode, sharp = struct.unpack_from('<3f', item, 4 * (1 + 5 + 4 * 17 + 17 * 6 + 6))
            u = np.linspace(0, 1, 129)
            a = np.r_[0.25 * u[:-1] / (1 - u[:-1]), np.inf]
            envelope = np.hypot(clip * np.tanh(a), 1e-4)
            table = np.logaddexp(0, sharp * (envelope - diode)) / sharp
            items[i] = struct.pack('<I', (word | 0x8000) + (len(table) << 16)) + table.astype('<f4').tobytes() + item[4:]
            head = head[:4] + struct.pack('<I', COMPACT_VERSION) + head[8:]
    return build(head, front, steps)


def to_fitted(b0, b1, b2, a1, a2):
    """FittedRate.h moveBiquad's inverse: a 44.1 kHz section as the 48 kHz one a Lite's export moves back to it"""
    tan2 = lambda p0, p1, p2: (p0 + p1 + p2) / (p0 - p1 + p2)
    poles, zeros = tan2(1, a1, a2), tan2(b0, b1, b2)
    hz = M.FS / np.pi * np.arctan((poles * zeros if zeros > 0 and np.isfinite(zeros) else poles * poles) ** .25)
    c = np.tan(np.pi * hz / M.FS) / np.tan(np.pi * hz / M.FIT)
    k = (1 - c) / (1 + c)
    m = lambda p0, p1, p2: (p0 + k * p1 + k * k * p2, 2 * k * (p0 + p2) + (1 + k * k) * p1, k * k * p0 + k * p1 + p2)
    b, a = m(b0, b1, b2), m(1, a1, a2)
    return dict(type='peak', b0=b[0] / a[0], b1=b[1] / a[0], b2=b[2] / a[0], a1=a[1] / a[0], a2=a[2] / a[0])


def cell_play(x, p, sense, expand=0.):
    """device_lite_player.h's playCell on rows of x (multiples of 8 samples): p its rows with attack and release as mixes
    per 8 samples, each a number or one per row, sense the level's gain per row"""
    attack, release, threshold, ratio, knee, drive, change = (np.broadcast_to(np.asarray(q, float), (len(x),)) for q in p)
    groups = x.reshape(len(x), -1, 8)
    level, gain, saturation = np.zeros(len(x)), np.ones(len(x)), drive.copy()
    out, ramp = np.empty_like(groups), np.arange(8) / 8
    for g in range(groups.shape[1]):
        over = np.maximum((threshold / np.maximum(sense * level, 1e-9)) ** 4 - 1 if expand else sense * level - threshold, 0)
        target = 1 / (1 + ratio * over * (1 + knee * over))
        to = drive * (1 + change * (1 - target))
        u = groups[:, g] * (gain[:, None] + (target - gain)[:, None] * ramp)
        out[:, g] = u = u / np.sqrt(1 + (groups[:, g] * (saturation[:, None] + (to - saturation)[:, None] * ramp)) ** 2)
        diff = np.abs(u + expand * (groups[:, g] - u)).mean(1) - level
        level, gain, saturation = level + np.where(diff > 0, attack, release) * diff, target, to
    return out.reshape(len(x), -1)


def dynamics_lite(m, blob, host, work, takes):
    """a compressor's or gate's single step [dynamics | sections | knob gains] as the Lite [gain cell | sections] with the
    knob gains as knob levels: the cell fitted to the dynamics layer's own output on the takes over its sense knob (the
    others at their defaults), then the cell values each law knob moves (attack, release, or threshold and ratio for the
    gain, rest and peak laws) fitted at its ends and middle, and the level calibrated against it along every knob"""
    from scipy.optimize import least_squares
    head, front, ((step, items),) = parse(blob)
    words = [np.frombuffer(item[4:], '<f4').astype(float) for item in items]
    kinds = [struct.unpack_from('<I', item)[0] & 0xFF for item in items]
    assert kinds[0] == 6 and set(kinds[1:]) <= {M.BIQUAD, M.KNOB}, kinds
    defaults, grid, expand = [v / 255 for _, v in m['knobs']], np.linspace(0, 1, 33), float(m['kind'] == 'Gate')
    alone = build(head, M.HEAD.pack(*M.HEAD.unpack(front[:28])[:6], 1.) + front[28:], [(step, items[:1])])
    rates = lambda a: -np.log2(1 - np.asarray(a)) * M.FS / 8
    if items[0][1] & 0x40:                                         # the O Squeezer's block VCA: the cell already
        w = words[0]
        rows, change = [*rates(1 - (1 - w[:2]) ** (8 / 64)), *w[2:6]], float(w[6])           # mixes per mod_host block
        from scipy.signal import invresz, tf2sos
        b, a = invresz(w[12:16], w[8:12], [w[7]])
        sections, knobs = [list(q[:3] / q[3]) + list(q[4:] / q[3]) for q in tf2sos(b, a)], []
    else:
        law = words[0][129 if items[0][1] & 0x80 else 0:]          # past a tabled rectifier (table_detector)
        sense_knob, sense = int(law[184]), law[185:185 + M.CURVE]   # the sense knob and its curve, after the laws (mod_dynamics)
        if sense_knob >= M.KNOBS and law[2] < M.KNOBS:              # else the gain law's knob (a threshold), the same multiplier
            sense_knob, sense = int(law[2]), law[5 + 2 * 17:5 + 3 * 17]
        sense_at = lambda knobs: float(np.interp(knobs[sense_knob], np.linspace(0, 1, len(sense)), sense)) if sense_knob < M.KNOBS else 1.
        moved = lambda k, q: [q if i == k else d for i, d in enumerate(defaults)]
        def fit(cases, free, start, x0, gain=None):                # at the base's gain, or none: the best (calibrated after)
            xs, ys = np.stack([c[0] for c in cases]), np.stack([c[2] for c in cases])
            senses = np.array([sense_at(c[1]) for c in cases])
            weights = np.stack([relative if x is steps else np.full(len(x), 1 / np.sqrt(np.mean(y ** 2))) for x, _, y in cases])
            scale = lambda y: np.sum(y * ys * weights ** 2) / max(np.sum((y * weights) ** 2), 1e-30) if gain is None else gain
            def unpack(v):
                p = list(start)
                for i, u in zip(free, v):
                    p[i] = 1 / (1 + np.exp(-u)) if i < 2 else np.exp(min(u, 12.)) if i < 6 else np.tanh(u)
                return p
            play = lambda v: cell_play(xs, unpack(v), senses, expand)
            f = least_squares(lambda v: ((lambda y: (y * scale(y) - ys) * weights)(play(v))).ravel(), x0, diff_step=1e-3,
                              max_nfev=200 if len(free) > 2 else 40)
            return unpack(f.x), scale(play(f.x))
        positions = sorted({0, .25, .5, defaults[sense_knob], 1} if sense_knob < M.KNOBS else {0})
        # a 1 kHz sine stepped from -80 to 0 dBFS, its error relative to each step's input: the static curve, a gate's closing
        n = len(takes[0]) // 17 // 8 * 8
        steps = np.resize(np.repeat(10 ** (np.arange(-80, 1, 5) / 20), n), len(takes[0])) * np.sin(2e3 * np.pi * np.arange(len(takes[0])) / M.FS)
        relative = 1 / np.resize(np.repeat(10 ** (np.arange(-80, 1, 5) / 20) / np.sqrt(2), n), len(takes[0]))
        cases = [(x, moved(sense_knob, q), M.play(host, alone, x, moved(sense_knob, q), work)) for q in positions for x in [*takes, steps]]
        cellular = range(5 if expand else 7)                       # a gate has no drive
        base, base_gain = fit(cases, cellular, [0.] * 7, [-9.8, -4., -5. if expand else -9., 3.7, 3., 1.6, -3.5][:len(cellular)])
        rows, change = [*rates(base[:2]), *base[2:6]], float(base[6])
        lead = {}                                                  # knob: cell values at 0, 1/2, the default, 1
        for k in sorted({int(i) for i in law[:5] if i < M.KNOBS} - {sense_knob}):
            free = sorted({j for law_at, js in zip(law[:5], ([0], [1], [2, 3], [2, 3], [2])) if law_at == k for j in js} & set(cellular))
            x0 = [np.log(base[0] / (1 - base[0])) if j == 0 else np.log(base[1] / (1 - base[1])) if j == 1 else np.log(base[j]) for j in free]
            at = {q: fit([(takes[0][:2 * M.FS // 64 * 64], moved(k, q), M.play(host, alone, takes[0][:2 * M.FS // 64 * 64], moved(k, q), work))],
                         free, base, x0, base_gain)[0] for q in (0, .5, 1)}
            at[defaults[k]] = base
            lead[k] = {q: [*rates(v[:2]), *v[2:]] for q, v in sorted(at.items())}
        knobs = [dict(name=n, default=d, curve=[0., 1.]) for (n, _), d in zip(m['knobs'], defaults)]
        mix_rows = [[r, 0., 0.] + [0.] * len(defaults) for r in rows]
        for k, values in lead.items():
            qs, table = list(values), np.array(list(values.values()))[:, :6] - np.array(rows)
            j = int(np.argmax(np.ptp(table, 0) / (np.abs(rows) + 1e-12)))
            knobs[k]['curve'] = list(np.interp(grid, qs, table[:, j]))
            for r in range(6):
                mix_rows[r][3 + k] = float(np.dot(table[:, r], table[:, j]) / max(np.dot(table[:, j], table[:, j]), 1e-30))
        sections = [sos_of(w[:6]) for w, k in zip(words, kinds) if k == M.BIQUAD]
    gains = {(struct.unpack_from('<I', item)[0] >> 8) & 0xFF: w for item, w, k in zip(items, words, kinds) if k == M.KNOB}
    cell = dict(layer_mode='cell', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]], drive_change=change, expand=expand,
                control_mix=mix_rows if knobs else [[r, 0., 0.] for r in rows])
    # a section flat within 0.25 dB from 50 Hz to 16 kHz plays as its gain
    flat = [np.abs(M.response([q], 2 * np.pi * np.geomspace(50, 16e3, 64) / M.FS)) for q in sections]
    gain = np.prod([np.exp(np.mean(np.log(r))) for r in flat if np.ptp(20 * np.log10(r)) < .25])
    sections = [q for q, r in zip(sections, flat) if np.ptp(20 * np.log10(r)) >= .25]
    lite = dict(branches=1, kernel_size=1, num_layers=1 + bool(sections), gain_scale=float(M.HEAD.unpack(front[:28])[6] * gain), knobs=knobs,
                layers=[cell, dict(layer_mode='biquad', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]],
                                   biquad_sections=[to_fitted(*q) for q in sections])][:1 + bool(sections)])
    if not knobs:
        ref, y = M.play(host, blob, takes[0], [], work), lite_play(work, lite, takes[0], [])
        lite['gain_scale'] *= np.dot(y, ref) / np.dot(y, y)
        return lite
    # the level along each knob against the dynamics layer alone: the sense knob's in its knob_clip, the rest as knob levels
    if sense_knob < M.KNOBS:
        cell['knob_clip'] = dict(knob=sense_knob, curve=[list(np.log(np.maximum(np.interp(grid, np.linspace(0, 1, len(sense)), sense), 1e-9))),
                                                          [0., 0.], [0.] * 33])
    alone_lite, points = dict(lite, gain_scale=1., num_layers=1, layers=[cell]), np.linspace(0, 1, 9)
    level_take = np.where(np.arange(len(steps)) >= len(steps) // 2, steps, 0.) if expand else takes[0]   # a gate's open steps
    for k in range(len(knobs)):
        db = [np.clip(10 * np.log10(np.dot(ref, ref) / max(np.dot(y, y), 1e-30)), -24, 24) for q in points   # past it: shape, not level
              for ref, y in [(M.play(host, alone, level_take, moved(k, q), work), lite_play(work, alone_lite, level_take, moved(k, q)))]]
        knob_db = 20 * np.log10(np.maximum(np.interp(grid, np.linspace(0, 1, M.CURVE), gains[k]), 1e-5)) if k in gains else 0
        if k == sense_knob:
            cell['knob_clip']['curve'][2] = list((np.interp(grid, points, db) + knob_db) * np.log(10) / 20)
            continue
        if sense_knob >= M.KNOBS and k == 0:
            lite['gain_scale'] *= 10 ** (np.interp(defaults[k], points, db) / 20)
        db = np.interp(grid, points, db) - np.interp(defaults[k], points, db)
        if k in gains or np.ptp(db) > .05:
            knobs[k]['level_db'] = list(db + knob_db)
    return lite


def lite_play(work, lite, x, knobs):
    """a Lite from its JSON through the lite_host built in work"""
    (work / 'l.json').write_text(json.dumps(lite))
    subprocess.run([work / 'lite_host', 'export', str(M.FS), work, work / 'l.json'], check=True, capture_output=True)
    x.astype(np.float32).tofile(work / 'in.f32')
    subprocess.run([work / 'lite_host', 'play', work / 'l.lite', work / 'in.f32', work / 'out.f32', *[f'{v:.6f}' for v in knobs]],
                   check=True, capture_output=True)
    return np.fromfile(work / 'out.f32', np.float32).astype(float)[:len(x)]


def lfo_and_chips(front):
    """the LFO and chip records after the player head and knobs (pack_mod.lfo_record, chip_record)"""
    o = 28 + 4 * M.KNOBS
    knobs, (count, shape_knob, switch) = struct.unpack_from('<3I', front, o), struct.unpack_from('<3I', front, o + 12)
    floats = lambda n, at: np.frombuffer(front, '<f4', n, at).astype(float)
    at, v, w = (floats(3 * M.GRID, o + 24).reshape(3, M.GRID), *(floats(9 * M.GRID + 3, o + 24 + 12 * M.GRID + s * (36 * M.GRID + 12)) for s in (0, 1)))
    o += 24 + 12 * M.GRID + 8 * (9 * M.GRID + 3)
    lfo = dict(knobs=knobs[:count], at=at, mean=v[:18].reshape(3, 6), swing=v[18:36].reshape(3, 6), rate=v[36:54].reshape(3, 6),
               mean0=v[54], swing0=v[55], rate0=v[56], shape_knob=shape_knob, shape=floats(M.GRID * M.SHAPE, o).reshape(M.GRID, M.SHAPE),
               phase=floats(1, o + 4 * M.GRID * M.SHAPE)[0], switch=switch,      # its second set from the switch knob's half up
               second=dict(mean=w[:18].reshape(3, 6), swing=w[18:36].reshape(3, 6), rate=w[36:54].reshape(3, 6), mean0=w[54], swing0=w[55], rate0=w[56]))
    o += 4 * M.GRID * M.SHAPE + 8
    chips = []
    for c in range(M.HEAD.unpack(front[:28])[4]):
        cells, _, cin, cout = struct.unpack_from('<4I', front, o + c * M.CHIP_SIZE)
        f = floats(M.NL + 9, o + c * M.CHIP_SIZE + 16)
        chips.append(dict(cells=cells, cin=cin, cout=cout, nl=f[:M.NL], lo=f[M.NL], step=f[M.NL + 1], period=f[M.NL + 5],
                          slope=f[M.NL + 6], loss=f[M.NL + 7], unit=f[M.NL + 8]))
    return lfo, chips


def lfo_rows(lfo, m, rows, units):
    """the LFO into rows 0 to 2 of a part's control_mix: its rate in log2 Hz, and its swing and its centre's move in
    `units` of its control volts at the default knobs (the centre's base is the caller's), each knob's moves on that
    knob's curve, 33 points nearest the recorded ones and exact at the default; returns the knobs and the cycle there"""
    defaults = [v / 255 for _, v in m['knobs']]
    at = lambda key: sum(np.interp(defaults[panel], lfo['at'][j], lfo[key][j]) for j, panel in enumerate(lfo['knobs']))
    rows[0][0], rows[1][0], rows[2][0] = (lfo['rate0'] + at('rate') + np.log(M.FS)) / np.log(2), rows[1][0] + units(at('mean')), units(lfo['swing0'] + at('swing'))
    knobs = [dict(name=n, default=d, curve=[0., 1.]) for (n, _), d in zip(m['knobs'], defaults)]
    dense = np.r_[np.linspace(0, 1, 513), [0.] * 200]
    for j, panel in enumerate(lfo['knobs']):
        offsets = np.stack([lfo['rate'][j] / np.log(2), units(lfo['mean'][j]), units(lfo['swing'][j])])
        curve = offsets[0] if np.ptp(offsets[0]) > .1 else offsets[np.argmax(np.ptp(offsets, 1) / np.maximum([1., abs(rows[2][0]), abs(rows[2][0])], 1e-9))]
        dense[513:] = defaults[panel]
        hats = np.array([np.interp(dense, np.linspace(0, 1, 33), e) for e in np.eye(33)]).T
        knobs[panel]['curve'] = list(np.linalg.lstsq(hats, np.interp(dense, lfo['at'][j], curve), rcond=None)[0])
        for r in range(3):
            rows[r][3 + panel] = float(np.dot(offsets[r], curve) / max(np.dot(curve, curve), 1e-30))
    row = lfo['shape_knob'] < len(lfo['knobs'])
    return knobs, [np.interp(defaults[lfo['knobs'][lfo['shape_knob']]], lfo['at'][lfo['shape_knob']], lfo['shape'][:, n]) if row
                   else lfo['shape'][0][n] for n in range(M.SHAPE)]


def lfo_cycle(lfo, knobs):
    """the LFO's control volts over a cycle (SHAPE points) and its cycles a sample at panel knob positions (mod_lfo_step)"""
    on = lfo['second'] if lfo['switch'] < len(lfo['knobs']) and knobs[lfo['knobs'][lfo['switch']]] >= .5 else lfo
    get = lambda key: on[key + '0'] + sum(np.interp(knobs[p], lfo['at'][j], on[key][j]) for j, p in enumerate(lfo['knobs']))
    s = lfo['shape_knob']
    shape = lfo['shape'][0] if s >= len(lfo['knobs']) else np.array([np.interp(knobs[lfo['knobs'][s]], lfo['at'][s], c) for c in lfo['shape'].T])
    return get('mean') + get('swing') * shape, float(np.exp(get('rate')))


def lamped(cycle, cycles, attack, release, gamma):
    """a control cycle through mod_lamp, its light (volts^gamma) lagging per 32 samples, once settled"""
    if attack <= 0 and release <= 0:
        return cycle
    groups = int((M.FS + 2 / cycles) / 32)
    phase = (np.arange(groups) * 32 + 1) * cycles % 1
    light, out = 0., np.empty(groups)
    for i, v in enumerate(np.maximum(np.interp(phase, np.arange(M.SHAPE) / M.SHAPE, cycle, period=1), 1e-9) ** gamma):
        light = v + (attack if v > light else release) ** 32 * (light - v)
        out[i] = max(light, 1e-20) ** (1 / gamma)
    last = slice(groups - int(1 / cycles / 32) - 2, groups)
    return np.interp(np.arange(M.SHAPE) / M.SHAPE, phase[last], out[last], period=1)


def phaser_lite(m, blob, sections=2):
    """a phaser (mod_phaser) as the Lite [in and out sections balanced to `sections` | high-pass and swept all-pass
    stages]: its stage tables at 32 points and signal terms, the loop's gain per colour in knob_clip and the input's as
    a knob level, the LFO's cycle through its lamp in table points, its centre and swing along the knobs (row 3: the
    swing's slope over cycles a sample, the LFO's own low-pass and the lamp's lag); its thump is left out"""
    start = 16 + M.HEAD.size + 4 * M.KNOBS + M.LFO_SIZE + M.CHIPS * M.CHIP_SIZE
    stages, tap, color, out_knob = struct.unpack_from('<4I', blob, start)
    points = PHASER_POINTS if stages & 0x100 else M.TABLE
    f = np.frombuffer(blob, '<f4', 6 + 11 + 3 * M.STAGES + M.CURVE + 16, start + 16).astype(float)
    lo, hi, g, in_gain, dry, out_curve = f[0], f[1], f[6:8], f[8:10], f[12:14], f[29:29 + M.CURVE]
    nyq, sig_k, sig_q = f[17:21], f[21:25], f[25:29]
    assert tap == stages & 0xFF == M.STAGES, (tap, stages)
    table = np.frombuffer(blob, '<f4', M.STAGES * points, len(blob) - 4 * M.STAGES * points).reshape(M.STAGES, points).astype(float)
    units = lambda volts: np.asarray(volts) * 31 / (hi - lo)
    lfo, _ = lfo_and_chips(blob[16:])
    defaults, grid = [v / 255 for _, v in m['knobs']], np.linspace(0, 1, 33)
    on = int(color < M.KNOBS and defaults[color] >= .5)
    rows = [[0., 0., 0.] + [0.] * len(m['knobs']) for _ in range(6)]
    rows[4][0] = dry[on]
    knobs, _ = lfo_rows(lfo, m, rows, units)
    moved = lambda k, q: [q if i == k else d for i, d in enumerate(defaults)]
    def played(knobs_at):
        cycle, cycles = lfo_cycle(lfo, knobs_at)
        p = units(lamped(cycle, cycles, *f[2:5]) - lo)
        return p.mean(), np.ptp(p) / 2, (p - p.mean()) / max(np.ptp(p) / 2, 1e-9), cycles
    centre, swing, shape, cycles = played(defaults)
    rows[1][0] = centre
    offset = lambda k, q: np.interp(q, grid, knobs[k]['curve']) - np.interp(defaults[k], grid, knobs[k]['curve'])
    features, swings, weights, move = [[1., cycles] + [0.] * len(m['knobs'])], [swing], [10.], np.zeros(M.SHAPE)
    for j, k in enumerate(lfo['knobs']):
        at, rated = lfo['at'][j], np.ptp(lfo['rate'][j]) / np.log(2) > .1     # the swing over a rate knob: its slope over cycles
        cases = [played(moved(k, q)) for q in at]
        if not np.any(knobs[k]['curve']):                          # a knob that only reshapes the cycle: its swing's move
            knobs[k]['curve'] = list(np.interp(grid, at, [e[1] / swing - 1 for e in cases]))
        c = np.array([offset(k, q) for q in at])
        rows[1][3 + k] = float(c @ np.array([e[0] - centre for e in cases]) / max(c @ c, 1e-30))
        for q, e in zip(at, cases):
            features.append([1., e[3]] + [offset(k, q) if i == k and not rated else 0. for i in range(len(m['knobs']))])
            swings.append(e[1]), weights.append(1.)
        if j == lfo['shape_knob']:                                 # the cycle along its knob, on that knob's curve
            move, rows[5][3 + k] = (c @ (np.array([e[2] for e in cases]) - shape)) / max(c @ c, 1e-30), 1.
    solved = np.linalg.lstsq(np.array(features) * np.array(weights)[:, None], np.array(swings) * weights, rcond=None)[0]
    rows[2] = [solved[0], 0., 0.] + list(solved[2:])
    rows[3][0] = solved[1]
    if color < M.KNOBS:                                            # a switch: its colour from 1/2 up
        knobs[color]['curve'] = list((grid >= .5).astype(float))
        rows[4][3 + color] = dry[1] - dry[0]
        knobs[color]['level_db'] = list(20 * np.log10(np.where(grid >= .5, in_gain[1], in_gain[0]) / in_gain[on]))
    if out_knob < M.KNOBS:
        out_at = lambda q: np.interp(q, np.linspace(0, 1, M.CURVE), out_curve)
        knobs[out_knob]['level_db'] = list(20 * np.log10(np.maximum(out_curve, 1e-3) / out_at(defaults[out_knob])))
    # the sections in a layer of their own: a knob_clip layer refits its sections from band values these lack
    sections = dict(layer_mode='biquad', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]], biquad_sections=[
        to_fitted(*q) for q in M.balanced([sos_of(f[29 + M.CURVE:35 + M.CURVE]), sos_of(f[37 + M.CURVE:43 + M.CURVE])], 2 * sections)])
    layer = dict(layer_mode='sweep', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]], control_mix=rows, lfo_shape=list(shape),
                 lfo_phase=lfo['phase'], lfo_move=list(move), high_pass=list(f[14:16]) + [-f[16]],
                 stages=[dict(table=list(np.interp(np.linspace(0, points - 1, 32), np.arange(points), table[j])), p=.5 + .5 * nyq[j],
                              r=.5 - .5 * nyq[j], k=sig_k[j] * 31, q=sig_q[j] * 31) for j in range(M.STAGES)])
    by_color = (lambda v: [float(v[on])] * 33) if color >= M.KNOBS else (lambda v: list(np.where(grid >= .5, v[1], v[0])))
    if np.abs(g).max() >= .01:                                     # the loop's gain as clipDrive - 1
        layer['knob_clip'] = dict(knob=color if color < M.KNOBS else 0, curve=[list(np.log1p(by_color(g))), [0., 0.], [0., 0.]])
    gain = M.HEAD.unpack(blob[16:44])[6] * in_gain[on] * (np.interp(defaults[out_knob], np.linspace(0, 1, M.CURVE), out_curve) if out_knob < M.KNOBS else 1.)
    return dict(branches=1, kernel_size=1, num_layers=2, knobs=knobs, gain_scale=float(gain), layers=[sections, layer])


def linear_paths(m, blob):
    """a one-chip step graph linearised at the default knobs into terms (source: 0 the input, 1 the chip's output;
    sections, gain, DC, the knob it passes) of the output and of the chip's input, a compander at unit gain; also the
    LFO, the chip, the knobs' curves and each compander's (aux, words, terms at its input)"""
    defaults = [v / 255 for _, v in m['knobs']]
    head, front, steps = parse(blob)
    lfo, (chip,) = lfo_and_chips(front)
    sig = {0: [(0, [], 1., 0., None)], chip['cout']: [(1, [], 1., 0., None)]}
    for n, (step, items) in enumerate(steps + steps):              # twice: a signal read before it is written is last block's
        curves, companders = ({}, []) if n % len(steps) == 0 else (curves, companders)
        if step[2] < M.CHIPS:
            feed = sig[chip['cin']]
            continue
        terms = sig.get(step[0], [])
        for item in items:
            kind, w = struct.unpack_from('<I', item)[0], np.frombuffer(item[4:], '<f4').astype(float)
            curves.update({(kind >> 8) & 0xFF: w} if kind & 0xFF == M.KNOB else {})
            companders += [((kind >> 8) & 0xFF, w, terms)] if kind & 0xFF == M.COMPANDER else []
            if kind & 0xFF == M.BIQUAD:
                q = sos_of(w[:6])
                terms = [(src, sec + [q], g, dc * sum(q[:3]) / (1 + sum(q[3:])), knob) for src, sec, g, dc, knob in terms]
                continue
            clip = lambda u: w[2] * (u / (1 + np.sqrt(u * u + 1e-6)) - w[3])
            for src, sec, g, dc, _ in terms[:1] if kind & 0xFF == M.CLIP else []:
                slope = (clip(w[0] * dc + w[1] + 1e-4) - clip(w[0] * dc + w[1] - 1e-4)) / 2e-4 * w[0]
            slope, at = {M.CLIP: lambda: (slope, lambda dc: clip(w[0] * dc + w[1])), M.GAIN: lambda: (w[0], lambda dc: w[0] * dc + w[1]),
                         M.KNOB: lambda: (np.interp(defaults[(kind >> 8) & 0xFF], np.linspace(0, 1, M.CURVE), w), None),
                         M.COMPANDER: lambda: (1., lambda dc: dc)}[kind & 0xFF]()
            terms = [(src, sec, g * slope, at(dc) if at else dc * slope, (kind >> 8) & 0xFF if kind & 0xFF == M.KNOB else knob)
                     for src, sec, g, dc, knob in terms]
        sig[step[1]] = (sig.get(step[1], []) if step[3] & 1 else []) + terms
    return head, front, lfo, chip, sig[M.HEAD.unpack(front[:28])[2]], feed, curves, companders


def chorus_lite(m, blob, sections=2):
    """a one-chip chorus as the Lite [delay tap with the chip's LFO | `sections` wet sections]: the step graph linearised at
    the default knobs into dry and wet paths (source, sections, gain, DC), the wet cascade balanced-truncated, the LFO's
    rate, centre and swing per knob as knob curves exact at the defaults"""
    defaults = [v / 255 for _, v in m['knobs']]
    head, front, lfo, chip, out, feed = linear_paths(m, blob)[:6]
    (dry,), (wet,) = ([t for t in out if t[0] == src] for src in (0, 1))
    k = int((sum(t[3] for t in feed) - chip['lo']) * chip['step'])
    period = chip['period'] + chip['slope'] * lfo['mean0']
    retained = 2 ** (-0.1660964 * chip['loss'] * np.sqrt(1e3 * period / M.FS))
    gain = M.HEAD.unpack(front[:28])[6] * retained * (chip['nl'][k + 1] - chip['nl'][k]) * chip['step'] * chip['unit']
    seconds = lambda volts: chip['cells'] * chip['slope'] * np.asarray(volts) / M.FS
    rows = [[b, 0., 0.] + [0.] * len(defaults) for b in (0., (chip['cells'] * period + 1) / M.FS, 0., 0., M.HEAD.unpack(front[:28])[6] * dry[2] *
                                                          abs(M.response(dry[1], np.array([2e3 * np.pi / M.FS]))[0]), gain * feed[0][2] * wet[2])]
    knobs, shape = lfo_rows(lfo, m, rows, seconds)
    cascade = feed[0][1] + wet[1]
    return dict(branches=1, kernel_size=1, num_layers=1, knobs=knobs, layers=[dict(
        layer_mode='tap', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]], control_mix=rows, lfo_shape=shape, lfo_phase=lfo['phase'],
        biquad_sections=[to_fitted(*q) for q in (M.balanced(cascade, 2 * sections) if len(cascade) > sections else cascade)],
        line_seconds=rows[1][0] + 3 * abs(rows[2][0]) + 128 / M.FS, decimation=1, line_scale=16000.)])


def bbd_lite(m, blob, sections=3):
    """a one-chip analog delay as the Lite [delay tap | the loop's sections balanced to `sections`, its compander]: the
    line's Nyquist rate 1.75 times the first repeat's -3 dB bandwidth, the graph linearised at the default knobs, the
    repeats through the loop's sections once a pass and the first repeat's other filtering as a gain (within a dB or
    two for the DM-2), the compressor run on the line's samples and the expander on its output ahead of the sections
    (k, e0, gamma, the detector's time constant and gain), each at the level its detector sees in the device"""
    defaults = [v / 255 for _, v in m['knobs']]
    head, front, lfo, chip, out, feed, curves, companders = linear_paths(m, blob)
    (dry,), (wet,), (into,), (loop,) = ([t for t in terms if t[0] == src] for terms, src in ((out, 0), (out, 1), (feed, 0), (feed, 1)))
    k = int((into[3] - chip['lo']) * chip['step'])
    period = chip['period'] + chip['slope'] * lfo['mean0']
    gain = 2 ** (-0.1660964 * chip['loss'] * np.sqrt(1e3 * period / M.FS)) * (chip['nl'][k + 1] - chip['nl'][k]) * chip['step'] * chip['unit']
    at = lambda sec, g=1.: g * M.response(sec, np.array([2e3 * np.pi / M.FS]))[0] if sec else complex(g)
    looped = M.balanced(loop[1], 2 * sections) if len(loop[1]) > sections else loop[1]
    band = np.geomspace(100, M.FS / 2, 400)
    first = 20 * np.log10(np.abs(M.response(into[1] + wet[1], 2 * np.pi * band / M.FS)))
    decimation = int(M.FS / (3.5 * band[np.argmax(first)::][np.argmax(first[np.argmax(first):] < first.max() - 3)]))
    rows = [[b, 0., 0.] + [0.] * len(defaults) for b in (0., (chip['cells'] * period + 1) / M.FS, 0., gain * loop[2],
                                                          M.HEAD.unpack(front[:28])[6] * at(dry[1], dry[2]).real,
                                                          M.HEAD.unpack(front[:28])[6] * gain * (at(into[1] + wet[1], into[2] * wet[2]) / at(looped)).real)]
    knobs, shape = lfo_rows(lfo, m, rows, lambda volts: chip['cells'] * chip['slope'] * np.asarray(volts) / M.FS)
    for row, term in ((3, loop), (5, wet)):                     # the feedback's and the wet's knob
        knobs[term[4]]['curve'] = list(rows[row][0] * curves[term[4]] / np.interp(defaults[term[4]], np.linspace(0, 1, M.CURVE), curves[term[4]]))
        rows[row][3 + term[4]] = 1.
    longest = max(rows[1][0] + rows[1][3 + j] * (np.array(knobs[j]['curve']) - np.interp(defaults[j], np.linspace(0, 1, len(knobs[j]['curve'])), knobs[j]['curve'])).max()
                  for j in lfo['knobs'])
    compander = []
    for aux, w, terms in sorted(companders, key=lambda c: -c[0]):   # the compressor, on its own output, then the expander
        seen = abs(at(*terms[0][1:3])) if aux & 1 else abs(at(terms[0][1], terms[0][2] * gain) * at(into[1], into[2]))
        compander.append([float(w[8]), float(w[9]), float(w[10]), float(-1 / (M.FS * np.log1p(-w[7]))), float(w[6] * seen)])
    return dict(branches=1, kernel_size=1, num_layers=1, knobs=knobs, layers=[dict(
        layer_mode='tap', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]], control_mix=rows, lfo_shape=shape, lfo_phase=lfo['phase'],
        biquad_sections=[to_fitted(*q) for q in looped], line_seconds=longest + 128 / M.FS, decimation=decimation, line_scale=16000.,
        compander=compander)])


def delay_lite(decimation=5):
    """the rig's Delay (rig/lean_wet.c) as the Lite [delay tap]: Time 20 to 500 ms, Fdbk to 0.85, Mod a triangle sweep of
    up to 1.5 ms at Rate 0.1 to 5 Hz; 0.5 s of int16 line at 1/decimation of the rate, so it fits the Delay slot's arena"""
    grid = np.linspace(0, 1, 33)
    knobs = [dict(name='Mix', default=70 / 255, curve=[0., 1.]), dict(name='Fdbk', default=90 / 255, curve=[0., .85]),
             dict(name='Time', default=150 / 255, curve=[.02, .5]), dict(name='Mod', default=0., curve=[0., .00075]),
             dict(name='Rate', default=36 / 255, curve=list(np.log2(.1 + 4.9 * grid)))]
    use = [[7], [5, 6], [6], [4], [], [3]]                        # rate, centre, swing, feedback, dry, wet: their knob columns
    rows = [[float(r == 4) + sum(np.interp(knobs[c - 3]['default'], np.linspace(0, 1, len(knobs[c - 3]['curve'])), knobs[c - 3]['curve'])
                                 for c in cols), 0., 0.] + [float(c in cols) for c in range(3, 8)] for r, cols in enumerate(use)]
    return dict(branches=1, kernel_size=1, num_layers=1, knobs=knobs, layers=[dict(
        layer_mode='tap', branch_gain=[1.], branch_bias=[0.], fir_taps=[[1.]], control_mix=rows, lfo_phase=0.,
        lfo_shape=list(2 * np.abs(2 * np.arange(M.SHAPE) / M.SHAPE - 1) - 1), line_seconds=.5 + .0015 + 64 / M.FS,
        decimation=decimation, line_scale=16000.)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--gate', type=float)
    ap.add_argument('--compact', action='store_true')
    ap.add_argument('--only', help='comma-separated picker names')
    ap.add_argument('--table-detectors', action='store_true', help='tabulate compressor and gate rectification')
    ap.add_argument('--lite', action='store_true', help='compressors and choruses as fixed-shape Lites: OUT a Lite collection')
    ap.add_argument('--delay', action='store_true', help='with --lite, the rig\'s Delay too')
    a = ap.parse_args()
    (a.out / 'blobs').mkdir(parents=True, exist_ok=True)
    manifest = json.loads((a.src / 'manifest.json').read_text())
    if a.only:
        names = set(a.only.split(','))
        manifest['models'] = [m for m in manifest['models'] if m['name'] in names]
        if names != {m['name'] for m in manifest['models']}:
            ap.error('unknown model in --only')
    with tempfile.TemporaryDirectory(prefix='reduce-mod-') as tmp:
        work = Path(tmp)
        host = work / 'mod_host'
        subprocess.run(['cc', '-std=gnu99', '-O2', M.TREE / 'firmware/gp50/tools/mod_host.c', '-lm', '-o', host], check=True)
        def take(name, samples):
            return resample_poly(np.fromfile(M.DATA / f'{name}.f32', '<f4').astype(float), 147, 160)[:samples]
        if a.lite:
            lite_host = work / 'lite_host'
            subprocess.run(['g++', '-std=c++20', '-O1', f'-I{M.TREE}/plugin/source', f'-I{M.TREE}/src', f'-I{M.TREE}/firmware/gp50/embedded',
                            M.TREE / 'firmware/gp50/tools/lite_host.cpp', M.TREE / 'firmware/gp50/embedded/lite_player.cpp', '-o', lite_host], check=True)
            (a.out / 'json').mkdir(exist_ok=True)
            takes = [take(name, 4 * M.FS // 64 * 64) for name in ('take-143950', 'di-pf300-chords')]
            for m in manifest['models']:
                blob = (a.src / m['file']).read_bytes()
                lite = (dynamics_lite(m, blob, host, work, takes) if m['kind'] in ('Comp', 'Gate') else
                        phaser_lite(m, blob) if struct.unpack_from('<I', blob, 16)[0] == 1 else
                        bbd_lite(m, blob) if m['kind'] == 'Delay' else chorus_lite(m, blob))
                (a.out / 'json' / f'{m["source"]}.json').write_text(json.dumps(lite))
            models = [dict(name=m['source'], picker_name=m['name'], type='dynamics' if m['kind'] in ('Comp', 'Gate') else
                           'delay' if m['kind'] == 'Delay' else 'modulation',
                           doc=m.get('doc', '')) for m in manifest['models']]
            if a.delay:
                (a.out / 'json' / 'delay.json').write_text(json.dumps(delay_lite()))
                models.append(dict(name='delay', picker_name='Delay', type='delay', doc=''))
            subprocess.run([lite_host, 'export', str(M.FS), a.out / 'blobs', *(a.out / 'json').glob('*.json')], check=True)
            (a.out / 'manifest.json').write_text(json.dumps(dict(models=models), indent=1))
            return
        if a.compact:
            x = take('take-143950', 22016)
            chords, bends = (take(name, len(x)) for name in ('di-pf300-chords', 'di-pf300-bends'))
        else:
            x = resample_poly(np.fromfile(M.DATA / 'take-143950.f32', '<f4').astype(float)[:M.FIT * 4], 147, 160)
        for m in manifest['models']:
            blob = (a.src / m['file']).read_bytes()
            kind = M.HEAD.unpack(blob[16:44])[0]
            if a.table_detectors:
                blob = table_detector(blob)
            elif a.compact and kind == 1:
                blob = compact_phaser(blob)
            elif kind == 0 and (not a.compact or m['kind'] == 'Mod'):
                knobs = [v / 255 for _, v in m['knobs']]
                cases = [(x, knobs)]
                if a.compact:
                    cases.append((chords, knobs))
                    for row in (knobs, [0.] * len(knobs), [1.] * len(knobs), [float(i % 2) for i in range(len(knobs))],
                                [float(1 - i % 2) for i in range(len(knobs))]):
                        cases.extend(((x, row), (bends, row)))
                gate = a.gate if a.gate is not None else -15 if a.compact else -40
                blob, before, after = reduce_graph(blob, host, work, cases, gate, 2.0 if a.compact else .1, 1.0 if a.compact else None)
                if after < before:
                    print(f'{m["name"]}: {before} -> {after} layers', flush=True)
            (a.out / m['file']).write_bytes(blob)
            m['bytes'] = len(blob)
    (a.out / 'manifest.json').write_text(json.dumps(manifest, indent=1))


def window_db(a, b, w=2048):
    m = len(a) // w
    pa, pb = (np.sqrt((v[:m * w].reshape(m, w) ** 2).mean(1)) for v in (a, b))
    loud = pa > pa.max() * 0.01
    if not loud.any():
        return 0.0 if not pb.any() else float('inf')
    return float(np.abs(20 * np.log10(np.maximum(pb[loud], 1e-20) / pa[loud])).max())


if __name__ == '__main__':
    main()
