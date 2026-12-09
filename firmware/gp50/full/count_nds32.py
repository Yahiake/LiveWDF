#!/usr/bin/env python3
"""Instructions per 64-sample block of a Full kernel on the GP-50's control CPU, in the Andes simulator.

  count_nds32.py OPENGP5_TREE KERNEL_DIR [--name NAME] [--json OUT] [--define DOD250]

Builds probe.c (the kernel's runtime header and its generated coefficients in KERNEL_DIR) for the control CPU (float,
-O2, as a hot file would be) at 1 and 3 blocks, and finds each run's length by bisection on nds32le-elf-run
--watch-cycles-breakpoint (the simulator counts one per instruction: no FPU latency). Cycles need the pedal's
cycles-per-instruction (test/ctl_bench.c); the estimate uses the docs' ~5 cycles a float op (2.4 a float MAC instruction)."""
import argparse, json, subprocess, tempfile
from pathlib import Path

BLOCK_CYCLES = 288_000_000 * 64 // 44100        # measured: 287.996 MHz against the audio clock
CYCLES_PER_INSN = 2.4


def length(run, elf):
    lo, hi = 1000, 2_000_000_000
    while hi - lo > 1:
        mid = (lo + hi) // 2
        out = subprocess.run([run, '--watch-cycles-breakpoint', str(mid), elf], capture_output=True, text=True)
        lo, hi = (mid, hi) if 'signal 2' in out.stdout + out.stderr else (lo, mid)
    return hi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('opengp5', type=Path)
    ap.add_argument('kernel', type=Path)
    ap.add_argument('--name', default='kernel')
    ap.add_argument('--json', type=Path)
    ap.add_argument('--define', action='append', default=[], help='probe.c switch, e.g. DOD250')
    a = ap.parse_args()
    bin_ = a.opengp5 / 'fw-build/andes/v3s/nds32le-elf-mculib-v3s/bin'
    here = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory(prefix='gp50rig-count-') as tmp:
        n = {}
        for blocks in (1, 3):
            elf = f'{tmp}/p{blocks}.elf'
            subprocess.run([bin_ / 'nds32le-elf-gcc', '-std=gnu99', '-O2', '-mcpu=d1088-spu', '-mext-dsp', '-mcmodel=medium',
                            '-fsingle-precision-constant', f'-DBLOCKS={blocks}', *[f'-D{d}' for d in a.define], f'-I{a.kernel}', f'-I{here}',
                            here / 'probe.c', '-o', elf, '-lm'], check=True)
            n[blocks] = length(bin_ / 'nds32le-elf-run', elf)
    insns = (n[3] - n[1]) // 2
    row = dict(name=a.name, insns_per_block=insns, cycles_est=int(insns * CYCLES_PER_INSN),
               block_share_est=round(insns * CYCLES_PER_INSN / BLOCK_CYCLES, 3))
    print(json.dumps(row))
    if a.json:
        rows = json.loads(a.json.read_text()) if a.json.exists() else []
        a.json.write_text(json.dumps([r for r in rows if r['name'] != a.name] + [row], indent=1) + '\n')


if __name__ == '__main__':
    main()
