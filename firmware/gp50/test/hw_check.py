#!/usr/bin/env python3
"""Check every factory patch on a GP-50 running the lean firmware against the computer's build of the same DSP code.

  hw_check.py OPENGP5_TREE EMU_DIR OUT_DIR [--patches 0,3]

EMU_DIR holds rig_emu.py --test-signal's ref-<patch>.f32 and pack/manifest.json. Per patch: load it (7E 10), switch the
DSP's test signal on, record the pedal's USB output (arecord, the card found by name) and, through the debug capture
(gp50_capture.py, tap out), the DSP's own output; then the DSP's per-slot cycles. Both recordings are aligned to the
reference by cross-correlation: level difference (dB rms) and null. Writes OUT_DIR/hw_check.json and the WAVs."""
import argparse, json, math, re, struct, subprocess, sys, time, wave
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import hw                                                   # noqa: E402


def lsusb():
    out = subprocess.run('lsusb', capture_output=True, text=True).stdout
    if '1209:0001' not in out:
        sys.exit('no GP-50 running the open firmware on USB: stopping')
    return [l for l in out.splitlines() if '1209:0001' in l][0]


def card():
    m = re.search(r'card (\d+): \S+ \[GP-50 Open FW\]', subprocess.run(['arecord', '-l'], capture_output=True, text=True).stdout)
    if not m:
        sys.exit('the GP-50 sound card is not there')
    return m.group(1)


def read_wav(path):
    with wave.open(str(path)) as w:
        x = np.frombuffer(w.readframes(w.getnframes()), '<i2').astype(np.float64) / 32768
        return x.reshape(-1, w.getnchannels())


def compare(ref, got):
    """align got (n x 2) to ref (m x 2) on the left channel; rms level difference and null over the overlap"""
    a, b = ref[:, 0], got[:, 0]
    n = 1 << int(math.ceil(math.log2(len(a) + len(b))))
    lag = int(np.argmax(np.fft.irfft(np.fft.rfft(b, n) * np.conj(np.fft.rfft(a, n)), n)))
    lag = lag if lag < n // 2 else lag - n
    if lag >= 0:
        r, g = ref[:len(got) - lag], got[lag:lag + len(ref)]
    else:
        r, g = ref[-lag:-lag + len(got)], got[:len(ref) + lag]
    m = min(len(r), len(g))
    r, g = r[:m], g[:m]
    level = 10 * math.log10(np.mean(g ** 2) / np.mean(r ** 2))
    k = np.sum(g * r) / np.sum(r * r)                     # the null after the best gain: the shape, apart from level
    null = 10 * math.log10(max(np.mean((g - k * r) ** 2), 1e-30) / np.mean((k * r) ** 2))
    return dict(lag=lag, samples=m, level_db=round(level, 2), null_db=round(null, 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('opengp5', type=Path)
    ap.add_argument('emu', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--patches')
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    log = open(a.out / 'commands.log', 'a')
    say = lambda s: (print(s, flush=True), log.write(time.strftime('%H:%M:%S ') + s + '\n'), log.flush())
    manifest = json.loads((a.emu / 'pack/manifest.json').read_text())
    patches = list(range(len(manifest['patches'])))
    if a.patches:
        patches = [int(p) for p in a.patches.split(',')]
    g, link = hw.link(a.opengp5)
    capture = [sys.executable, a.opengp5 / 'tools/gp50_capture.py']
    results = []
    for n in patches:
        name = manifest['patches'][n]['name']
        tag = name.replace(' ', '_')
        say(f'lsusb: {lsusb()}; patch {n} {name}: 7E 10 0x{0x100 + n:x} 1')
        g.ask(link, [0x7E, 0x10, (0x100 + n) & 0xFF, (0x100 + n) >> 8, 1, 0, 0, 0])
        time.sleep(1.5)
        usb = a.out / f'usb-{tag}.wav'
        say(f'lsusb: {lsusb()}; arecord -D hw:{card()},0 7 s; test signal on (7E 10 0x200 1)')
        rec = subprocess.Popen(['arecord', '-q', '-D', f'hw:{card()},0', '-f', 'S16_LE', '-c', '2', '-r', '44100', '-d', '7', usb])
        time.sleep(0.5)
        g.ask(link, [0x7E, 0x10, 0x00, 0x02, 1, 0, 0, 0])
        rec.wait()
        st = hw.status(g, link)
        say(f'status: {st}')
        link.close()
        cap = a.out / f'cap-{tag}.wav'
        say(f'lsusb: {lsusb()}; gp50_capture.py --source adc --tap out --seconds 0.06')
        r = subprocess.run([*capture, '--source', 'adc', '--tap', 'out', '--seconds', '0.06', '--out', cap],
                           capture_output=True, text=True, cwd=a.opengp5 / 'tools')
        say(f'capture: rc {r.returncode} {r.stdout.strip()[-200:]} {r.stderr.strip()[-300:]}')
        g, link = hw.link(a.opengp5)
        g.ask(link, [0x7E, 0x10, 0x00, 0x02, 0, 0, 0, 0])
        ref = np.fromfile(a.emu / f'ref-{tag}.f32', np.float32).astype(np.float64).reshape(-1, 2)
        row = dict(patch=n, name=name, slots_cycles=st['slots'], rig_worst=st['rig_worst'], late=st['late'],
                   usb=compare(ref, read_wav(usb)))
        if cap.exists():
            c = read_wav(cap)
            row['capture'] = compare(ref, np.repeat(c[:, :1], 2, axis=1))
        say(json.dumps(row))
        results.append(row)
    (a.out / 'hw_check.json').write_text(json.dumps(results, indent=1))


if __name__ == '__main__':
    main()
