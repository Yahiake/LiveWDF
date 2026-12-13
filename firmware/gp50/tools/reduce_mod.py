#!/usr/bin/env python3
"""Reduce the sections of packed GP-50 modulation and dynamics blobs once more, gated by the null.

  reduce_mod.py SRC_DIR OUT_DIR [--gate -40]

pack_mod.py's shortest() keeps a run of sections within 3 % of its response; this pass takes each run of a step to the
fewest sections (balanced truncation, pack_mod.balanced) that keep the whole device's output on take-143950 at the
default knobs within GATE dB of SRC's and its 46 ms window levels within 0.1 dB, run by run. It works on the packed
blobs because pack_mod.py needs the Full renders to pack them again."""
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


def table_detector(blob):
    if M.HEAD.unpack(blob[16:44])[0] != 0:
        return blob
    head, front, steps = parse(blob)
    for _, items in steps:
        for i, item in enumerate(items):
            word, = struct.unpack_from('<I', item)
            if word & 0xFF != 6 or word & 0x8000:   # MOD_DYNAMICS, MOD_RECTIFIER_TABLE
                continue
            # The five knob IDs, four 17-point laws, the peak-filter law and the high-pass precede the rectifier.
            clip, diode, sharp = struct.unpack_from('<3f', item, 4 * (1 + 5 + 4 * 17 + 17 * 6 + 6))
            u = np.linspace(0, 1, 129)
            a = np.r_[0.25 * u[:-1] / (1 - u[:-1]), np.inf]
            envelope = np.hypot(clip * np.tanh(a), 1e-4)
            table = np.logaddexp(0, sharp * (envelope - diode)) / sharp
            items[i] = struct.pack('<I', (word | 0x8000) + (len(table) << 16)) + table.astype('<f4').tobytes() + item[4:]
            head = head[:4] + struct.pack('<I', 3) + head[8:]
    return build(head, front, steps)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--gate', type=float, default=-40.0)
    ap.add_argument('--table-detectors', action='store_true', help='tabulate compressor and gate rectification')
    a = ap.parse_args()
    (a.out / 'blobs').mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='reduce-mod-'))
    host = work / 'mod_host'
    subprocess.run(['cc', '-std=gnu99', '-O2', M.TREE / 'firmware/gp50/tools/mod_host.c', '-lm', '-o', host], check=True)
    take = np.fromfile(M.DATA / 'take-143950.f32', '<f4').astype(float)[:M.FIT * 4]
    x = resample_poly(take, 147, 160)
    manifest = json.loads((a.src / 'manifest.json').read_text())
    for m in manifest['models']:
        blob = (a.src / m['file']).read_bytes()
        if M.HEAD.unpack(blob[16:44])[0] == 0:
            knobs = [v / 255 for _, v in m['knobs']]
            ref = M.play(host, blob, x, knobs, work)
            head, front, steps = parse(blob)
            before = sum(len(i) for _, i in steps)
            for step, items in steps:
                k = 0
                while k < len(items):
                    j = k
                    while j < len(items) and struct.unpack('<I', items[j][:4])[0] & 0xFF == M.BIQUAD:
                        j += 1
                    sos = [sos_of(struct.unpack('<6f', items[i][4:28])) for i in range(k, j)]
                    for order in range(2, 2 * len(sos), 2):
                        r = M.balanced(sos, order)
                        try:
                            if not r or not all(M.svf(*s) for s in r):
                                continue
                        except ValueError:
                            continue
                        trial = items[:k] + [M.layer_words(None, {'biquad44': s}) for s in r] + items[j:]
                        saved, items[:] = items[:], trial
                        y = M.play(host, build(head, front, steps), x, knobs, work)
                        if 10 * np.log10(np.mean((y - ref) ** 2) / np.mean(ref ** 2)) <= a.gate and window_db(ref, y) <= 0.1:
                            j = k + len(r)
                            break
                        items[:] = saved
                    k = max(j, k + 1)
            blob = build(head, front, steps)
            after = sum(len(i) for _, i in steps)
            if after < before:
                print(f'{m["name"]}: {before} -> {after} layers', flush=True)
        if a.table_detectors:
            blob = table_detector(blob)
        (a.out / m['file']).write_bytes(blob)
        m['bytes'] = len(blob)
    (a.out / 'manifest.json').write_text(json.dumps(manifest, indent=1))
    subprocess.run(['rm', '-rf', work])


def window_db(a, b, w=2048):
    m = len(a) // w
    pa, pb = (np.sqrt((v[:m * w].reshape(m, w) ** 2).mean(1)) for v in (a, b))
    loud = pa > pa.max() * 0.01
    return float(np.abs(20 * np.log10(pb[loud] / pa[loud])).max())


if __name__ == '__main__':
    main()
