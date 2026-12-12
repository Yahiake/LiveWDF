#!/usr/bin/env python3
"""Talk to the lean firmware on a GP-50 over USB-MIDI (OpenGP5's gp5_link.py transport, port "GP-50 Open").

  hw.py OPENGP5_TREE status            the rig status words the control side polls (lean_link.h), per slot cycles
  hw.py OPENGP5_TREE patch N           load factory patch N (0-based), as a footswitch would
  hw.py OPENGP5_TREE test 0|1          the DSP's test signal instead of the guitar
  hw.py OPENGP5_TREE looper N          a looper command (lean_looper.h lean_loop_cmd), as a footswitch would
  hw.py OPENGP5_TREE knob SLOT K V     set a slot's knob K to V (0..255), as a turn would
  hw.py OPENGP5_TREE on SLOT 0|1       switch a slot off or on, as its footswitch would
  hw.py OPENGP5_TREE sweep             the SPI-1 clock sweep's words (bench builds with --spi-sweep)
  hw.py OPENGP5_TREE ctl               the control CPU's bench kernels (--bench ctl): cycles, instructions, per instruction
  hw.py OPENGP5_TREE log               the log
  hw.py OPENGP5_TREE latch             the late-block latch's words (build.py --late-latch, OpenGP5 audio.h)
  hw.py OPENGP5_TREE patches MANIFEST OUT [N ...]
                                       a latch build's marks per factory patch (all, or N ...) into OUT/sweep.csv and
                                       OUT/sweep.md: load, 2 s, then 4 s idle and, for the patches named or the manifest's
                                       looper patches, a record and a playback window, each from cleared marks and its
                                       command, the input the latch build's noise (the looper coder's worst case)"""
import csv, json, os, struct, subprocess, sys, time
from pathlib import Path

KINDS = ['Gate', 'Wah', 'Comp', 'Drive', 'Dist', 'Amp', 'Mod', 'EQ', 'Power', 'Cab', 'Delay', 'Reverb']
NAMES = ['loop', 'pos', 'len', 'rec', 'cap', 'tuner', 'in_peak', 'out_peak', 'rig_worst', 'late', 'ready',
         'looper_last', 'looper_worst', 'fw_worst', 'link_lag', 'mix_peak', 'clips', 'ovf_miss',
         'busy_worst', 'ovf_wait_worst', 'gap_worst', 'late_armed']
WORDS = len(NAMES) + 2 * len(KINDS)
POWER = ['charging', 'adc10', 'adc11', 'bars', 'inputs', 'outputs', 'reset_cause']   # read after the status words; -1 (0xFFFFFFFF) before the first sample
LATCH = 20 + 1024 + 48 + 17 + 10            # header, the first and last 16 late blocks with the one before, the firmware's,
                                            # the longest poll gap's command, the last block (0x7F0B [FFFFFFFE]), the
                                            # audio interrupt's (OpenGP5 audio.h IRQ_ST)
CHUNK = 7                                   # one 64-byte USB packet: longer 7E 11 replies come back cut since image 36


def link(tree):
    os.environ.setdefault('GP5_PORT', 'GP-50 Open')
    sys.path.insert(0, str(tree / 'tools'))
    import gp5_link
    return gp5_link, gp5_link.open_link()


def words(g, l, at, n, *, partial=False):
    h = []
    for first in range(at, at + 2 * n, CHUNK):
        count = min(CHUNK, at + 2 * n - first)
        pl = g.ask(l, [0x7E, 0x11, first & 0xFF, first >> 8, count])
        h += struct.unpack_from(f'<{pl[2]}H', bytes(pl), 3)
        if partial and pl[2] < count:
            break
    return [h[2 * i] | h[2 * i + 1] << 16 for i in range(len(h) // 2 if partial else n)]


def status(g, l):
    w = words(g, l, 0x300, WORDS + len(POWER), partial=True)
    pl = g.ask(l, [0x7E, 0x11, 0xFE, 0x03, 2])
    st = dict(zip(NAMES, w))
    st.update(zip(POWER, w[WORDS:]))
    if 'inputs' in st:
        st['usb_power'], st['dc_power'] = st['inputs'] >> 8 & 1, st['inputs'] >> 9 & 1
    st['usb_errors'], st['patch'] = struct.unpack_from('<2H', bytes(pl), 3)
    st['slots'] = {KINDS[s]: (w[len(NAMES) + 2 * s], w[len(NAMES) + 2 * s + 1]) for s in range(len(KINDS)) if st['ready'] >> s & 1}
    return st


def sweep(g, l, patches, out, only):
    put = lambda id_, v: g.ask(l, [0x7E, 0x10, id_ & 0xFF, id_ >> 8, *struct.pack('<I', v)])[2] == 1
    press = lambda c: put(0x203, c) and put(0x203, 7)     # a footswitch's press, then its commit, past the budget check

    def head():                                            # the latch's header (OpenGP5 audio.h lat)
        w = []
        while len(w) < 20:
            pl = g.ask(l, [0x7E, 0x20, *struct.pack('<I', len(w))])
            w += struct.unpack(f'<{(pl[3] - 8) // 4}I', bytes(pl[12:4 + pl[3]]))
        return w

    def load(reset=False):                                 # 7E 14: the control CPU's and the DSP's load
        return struct.unpack_from('<15I', bytes(g.ask(l, [0x7E, 0x14] + [1] * reset)), 3)

    def clear():
        status(g, l)                                       # reading the status starts the DSP's worst values again
        g.ask(l, [0x7E, 0x20, *struct.pack('<I', 0xFFFFFFFF)])
        load(True)

    def marks():
        st, h, v = status(g, l), head(), load()
        cmd = g.ask(l, [0x7E, 0x20, *struct.pack('<I', 1092)])[12:16]
        return dict(whole=h[16], dt=h[1], lag=h[15], late=v[10], ctl_pct=round(100 * v[2] / v[0], 1), rig=st['rig_worst'],
                    looper=st['looper_worst'], busy=st['busy_worst'], gap=st['gap_worst'],
                    **{k: st['slots'].get(k, (0, 0))[1] for k in KINDS}, state=st['loop'] & 15,
                    pump=h[17], pump_cmd=hex(struct.unpack('<I', bytes(cmd))[0]), **worst())

    def worst():                                           # the worst-whole block and the one before (latch extra, 1044)
        w = []
        while len(w) < 32:
            pl = g.ask(l, [0x7E, 0x20, *struct.pack('<I', 1044 + len(w))])
            w += struct.unpack(f'<{(pl[3] - 8) // 4}I', bytes(pl[12:4 + pl[3]]))
        p, r = w[:16], w[16:32]
        return dict(b_dt=r[7], b_lag=r[8], b_gap=r[12], b_pre=r[1], b_rig=r[2] - r[1], b_mid=r[3] - r[2], b_loop=r[4] - r[3],
                    b_post=r[5] - r[4], b_wait=r[6] - r[5], b_tail=r[7] - r[6], b_cmd=hex(r[13]), b_loopbits=hex(r[14]),
                    b_mem=hex(r[15]), p_dt=p[7], p_lag=p[8], p_gap=p[12], p_loop=p[4] - p[3], p_rig=p[2] - p[1])

    out.mkdir(parents=True, exist_ok=True)
    put(0x200, 1)
    rows, f = [], (out / 'sweep.csv').open('a', newline='')
    w = csv.writer(f)
    if not f.tell():
        w.writerow(['patch', 'name', 'ctl', 'window', 'whole', 'dt', 'lag', 'late', 'ctl_pct', 'rig', 'looper_worst',
                    'busy', 'gap', *KINDS, 'state', 'pump', 'pump_cmd', 'b_dt', 'b_lag', 'b_gap', 'b_pre', 'b_rig', 'b_mid',
                    'b_loop', 'b_post', 'b_wait', 'b_tail', 'b_cmd', 'b_loopbits', 'b_mem', 'p_dt', 'p_lag', 'p_gap', 'p_loop', 'p_rig'])
    for n in only or range(len(patches)):
        p = patches[n]
        if status(g, l)['loop'] & 15:
            press(5)
            time.sleep(2)
        if not put(0x100 + n, 1):
            print(f'P{n} {p["name"]}: load refused')
            continue
        time.sleep(2)
        clear(), time.sleep(4)
        got = [('idle', marks())]
        clear(), press(1), time.sleep(2.5)                # each window from its command on, the loop cleared after
        got.append(('record', marks()))
        clear(), press(1), time.sleep(2.5)
        got.append(('play', marks()))
        press(5), time.sleep(2)
        for name, r in got:
            w.writerow([n, p['name'], p['ctl'], name, *r.values()])
            rows.append((n, p['name'], name, r))
        f.flush()
        print(f'P{n} {p["name"]}: ' + ', '.join(f'{k} {r["whole"]} late {r["late"]}' for k, r in got), flush=True)
    put(0x200, 0)
    f.close()
    late = sum(r['late'] for *_, r in rows)
    with (out / 'sweep.md').open('a') as m:
        m.write('| patch | window | whole | dt | lag | late | ctl % |\n|---|---|---|---|---|---|---|\n')
        m.writelines(f'| P{n} {name} | {k} | {r["whole"]} | {r["dt"]} | {r["lag"]} | {r["late"]} | {r["ctl_pct"]} |\n'
                     for n, name, k, r in rows)
    print(f'{len({n for n, *_ in rows})} patches, worst whole {max((r["whole"] for *_, r in rows), default=0)}, late {late}')


def main():
    tree, cmd = Path(sys.argv[1]), sys.argv[2]
    if subprocess.run('lsusb | grep -qE "1209:0001"', shell=True).returncode:
        sys.exit('no GP-50 running the open firmware on USB')
    g, l = link(tree)
    if cmd == 'status':
        print(status(g, l))
    elif cmd in ('patch', 'test', 'looper', 'knob', 'tuner', 'on'):
        id_ = 0x100 + int(sys.argv[3]) if cmd == 'patch' else 0x200 if cmd == 'test' else 0x201 if cmd == 'looper' \
            else 0x202 if cmd == 'knob' else 0x204 if cmd == 'tuner' else 0x205
        v = 1 if cmd == 'patch' else int(sys.argv[3]) << 16 | int(sys.argv[4]) << 8 | int(sys.argv[5]) if cmd == 'knob' \
            else int(sys.argv[3]) << 8 | int(sys.argv[4]) if cmd == 'on' else int(sys.argv[3])
        pl = g.ask(l, [0x7E, 0x10, id_ & 0xFF, id_ >> 8, *struct.pack('<I', v)])
        print('taken' if pl and pl[2] == 1 else f'refused {pl}')
    elif cmd == 'sweep':
        print(' '.join(f'{x:08x}' for x in words(g, l, 0x380, 16)))
    elif cmd == 'ctl':
        w = words(g, l, 0x3A0, 10)
        for c, n in zip(w[::2], w[1::2]):
            print(c, n, f'{c / max(n, 1):.2f}')
    elif cmd == 'irqoff':                   # the DSP's audio interrupt off, back to polling (OpenGP5 0x7F0C)
        print(g.ask(l, [0x7E, 0x21]))
    elif cmd == 'inplace':                  # image 55: link words read in place on/off (toggles)
        print(g.ask(l, [0x7E, 0x20, *struct.pack('<I', 0xFFFFFFFD)]))
    elif cmd == 'reset':                    # the latch's worst marks start again
        print(g.ask(l, [0x7E, 0x20, *struct.pack('<I', 0xFFFFFFFF)]))
    elif cmd == 'snap':                     # the last block's record (OpenGP5 audio.h lat.snap, latch word 1093)
        g.ask(l, [0x7E, 0x20, *struct.pack('<I', 0xFFFFFFFE)])
        w = []
        while len(w) < 16:
            pl = g.ask(l, [0x7E, 0x20, *struct.pack('<I', 1093 + len(w))])
            w += struct.unpack(f'<{(pl[3] - 8) // 4}I', bytes(pl[12:4 + pl[3]]))
        print(w[:16])
    elif cmd == 'latch':
        w = []
        while len(w) < LATCH:
            pl = g.ask(l, [0x7E, 0x20, *struct.pack('<I', len(w))])
            if not pl or pl[2] != 1 or pl[3] < 36:
                sys.exit(f'no latch reply at word {len(w)}: {pl}')
            w += struct.unpack(f'<{(pl[3] - 8) // 4}I', bytes(pl[12:4 + pl[3]]))
        print(w[:LATCH])
    elif cmd == 'patches':
        sweep(g, l, json.loads(Path(sys.argv[3]).read_text())['patches'], Path(sys.argv[4]), [int(n) for n in sys.argv[5:]])
    elif cmd == 'log':
        subprocess.run([sys.executable, tree / 'tools/gp5_link.py', 'log'])


if __name__ == '__main__':
    main()
