#!/usr/bin/env python3
"""Talk to the lean firmware on a GP-50 over USB-MIDI (OpenGP5's gp5_link.py transport, port "GP-50 Open").

  hw.py OPENGP5_TREE status            the rig status words the control side polls (lean_link.h), per slot cycles
  hw.py OPENGP5_TREE patch N           load factory patch N (0-based), as a footswitch would
  hw.py OPENGP5_TREE test 0|1          the DSP's test signal instead of the guitar
  hw.py OPENGP5_TREE looper N          a looper command (lean_looper.h lean_loop_cmd), as a footswitch would
  hw.py OPENGP5_TREE knob SLOT K V     set a slot's knob K to V (0..255), as a turn would
  hw.py OPENGP5_TREE sweep             the SPI-1 clock sweep's words (bench builds with --spi-sweep)
  hw.py OPENGP5_TREE ctl               the control CPU's bench kernels (--bench ctl): cycles, instructions, per instruction
  hw.py OPENGP5_TREE log               the log
  hw.py OPENGP5_TREE latch             the late-block latch's words (build.py --late-latch, OpenGP5 audio.h)"""
import os, struct, subprocess, sys, time
from pathlib import Path

KINDS = ['Gate', 'Wah', 'Comp', 'Drive', 'Dist', 'Amp', 'Mod', 'EQ', 'Power', 'Cab', 'Delay', 'Reverb']
NAMES = ['loop', 'pos', 'len', 'rec', 'cap', 'tuner', 'in_peak', 'out_peak', 'rig_worst', 'late', 'ready',
         'looper_last', 'looper_worst', 'fw_worst', 'link_lag', 'mix_peak', 'clips', 'ovf_miss',
         'busy_worst', 'ovf_wait_worst', 'gap_worst', 'late_armed']
WORDS = len(NAMES) + 2 * len(KINDS)
LATCH = 20 + 1024 + 48                      # header, the first and last 16 late blocks with the one before, the firmware's
CHUNK = 7                                   # one 64-byte USB packet: longer 7E 11 replies come back cut since image 36


def link(tree):
    os.environ.setdefault('GP5_PORT', 'GP-50 Open')
    sys.path.insert(0, str(tree / 'tools'))
    import gp5_link
    return gp5_link, gp5_link.open_link()


def words(g, l, at, n):
    h = []
    for first in range(at, at + 2 * n, CHUNK):
        pl = g.ask(l, [0x7E, 0x11, first & 0xFF, first >> 8, min(CHUNK, at + 2 * n - first)])
        h += struct.unpack_from(f'<{pl[2]}H', bytes(pl), 3)
    return [h[2 * i] | h[2 * i + 1] << 16 for i in range(len(h) // 2)]


def status(g, l):
    w = words(g, l, 0x300, WORDS)
    pl = g.ask(l, [0x7E, 0x11, 0xFE, 0x03, 2])
    named = len(w) - 2 * len(KINDS)
    if named not in (18, 20, len(NAMES)):       # 46b-combined and 48c answer 18 named words, gp50-all images 20
        return {'raw_words': w}
    st = dict(zip(NAMES[:named], w))
    st['usb_errors'], st['patch'] = struct.unpack_from('<2H', bytes(pl), 3)
    st['slots'] = {KINDS[s]: (w[named + 2 * s], w[named + 2 * s + 1]) for s in range(len(KINDS)) if st['ready'] >> s & 1}
    return st


def main():
    tree, cmd = Path(sys.argv[1]), sys.argv[2]
    g, l = link(tree)
    if cmd == 'status':
        print(status(g, l))
    elif cmd in ('patch', 'test', 'looper', 'knob'):
        id_ = 0x100 + int(sys.argv[3]) if cmd == 'patch' else 0x200 if cmd == 'test' else 0x201 if cmd == 'looper' else 0x202
        v = 1 if cmd == 'patch' else int(sys.argv[3]) << 16 | int(sys.argv[4]) << 8 | int(sys.argv[5]) if cmd == 'knob' else int(sys.argv[3])
        pl = g.ask(l, [0x7E, 0x10, id_ & 0xFF, id_ >> 8, *struct.pack('<I', v)])
        print('taken' if pl and pl[2] == 1 else f'refused {pl}')
    elif cmd == 'sweep':
        print(' '.join(f'{x:08x}' for x in words(g, l, 0x380, 16)))
    elif cmd == 'ctl':
        w = words(g, l, 0x3A0, 10)
        for c, n in zip(w[::2], w[1::2]):
            print(c, n, f'{c / max(n, 1):.2f}')
    elif cmd == 'latch':
        w = []
        while len(w) < LATCH:
            pl = g.ask(l, [0x7E, 0x20, *struct.pack('<I', len(w))])
            if not pl or pl[2] != 1 or pl[3] < 36:
                sys.exit(f'no latch reply at word {len(w)}: {pl}')
            w += struct.unpack(f'<{(pl[3] - 8) // 4}I', bytes(pl[12:4 + pl[3]]))
        print(w[:LATCH])
    elif cmd == 'log':
        subprocess.run([sys.executable, tree / 'tools/gp5_link.py', 'log'])


if __name__ == '__main__':
    sys.path.insert(0, str(Path(sys.argv[1]) / 'tools'))
    import gp50_session
    gp50_session.hardware(main)
