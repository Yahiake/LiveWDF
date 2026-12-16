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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--gate', type=float)
    ap.add_argument('--compact', action='store_true')
    ap.add_argument('--only', help='comma-separated picker names')
    ap.add_argument('--table-detectors', action='store_true', help='tabulate compressor and gate rectification')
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
