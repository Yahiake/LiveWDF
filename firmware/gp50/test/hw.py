#!/usr/bin/env python3
"""Talk to the lean firmware on a GP-50 over USB-MIDI (OpenGP5's gp5_link.py transport, port "GP-50 Open").

  hw.py OPENGP5_TREE status            the rig status words the control side polls (lean_link.h), per slot cycles
  hw.py OPENGP5_TREE patch N           load factory patch N (0-based), as a footswitch would
  hw.py OPENGP5_TREE test 0|1          the DSP's test signal instead of the guitar
  hw.py OPENGP5_TREE log               the log"""
import os, struct, subprocess, sys, time
from pathlib import Path

KINDS = ['Gate', 'Wah', 'Comp', 'Drive', 'Dist', 'Amp', 'Mod', 'EQ', 'Power', 'Cab', 'Delay', 'Reverb']
NAMES = ['loop', 'pos', 'len', 'rec', 'cap', 'tuner', 'in_peak', 'out_peak', 'rig_worst', 'late', 'ready',
         'looper_last', 'looper_worst', 'fw_worst', 'link_lag', 'mix_peak', 'clips']
WORDS = len(NAMES) + 2 * len(KINDS)


def link(tree):
    os.environ.setdefault('GP5_PORT', 'GP-50 Open')
    sys.path.insert(0, str(tree / 'tools'))
    import gp5_link
    return gp5_link, gp5_link.open_link()


def status(g, l):
    words = []
    for first in range(0x300, 0x300 + 2 * WORDS, 40):
        pl = g.ask(l, [0x7E, 0x11, first & 0xFF, first >> 8, min(40, 0x300 + 2 * WORDS - first)])
        n = pl[2]
        words += struct.unpack_from(f'<{n}H', bytes(pl), 3)
    w = [words[2 * i] | words[2 * i + 1] << 16 for i in range(WORDS)]
    pl = g.ask(l, [0x7E, 0x11, 0xFF, 0x03, 1])
    st = dict(zip(NAMES, w))
    st['patch'] = struct.unpack_from('<H', bytes(pl), 3)[0]
    st['slots'] = {KINDS[s]: (w[len(NAMES) + 2 * s], w[len(NAMES) + 2 * s + 1]) for s in range(len(KINDS)) if st['ready'] >> s & 1}
    return st


def main():
    tree, cmd = Path(sys.argv[1]), sys.argv[2]
    if subprocess.run('lsusb | grep -qE "1209:0001"', shell=True).returncode:
        sys.exit('no GP-50 running the open firmware on USB')
    g, l = link(tree)
    if cmd == 'status':
        print(status(g, l))
    elif cmd in ('patch', 'test'):
        id_ = 0x100 + int(sys.argv[3]) if cmd == 'patch' else 0x200
        v = 1 if cmd == 'patch' else int(sys.argv[3])
        pl = g.ask(l, [0x7E, 0x10, id_ & 0xFF, id_ >> 8, *struct.pack('<I', v)])
        print('taken' if pl and pl[2] == 1 else f'refused {pl}')
    elif cmd == 'log':
        subprocess.run([sys.executable, tree / 'tools/gp5_link.py', 'log'])


if __name__ == '__main__':
    main()
