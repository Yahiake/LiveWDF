#!/usr/bin/env python3
"""The GP-50 Full cost table: what each exported kernel costs on the control CPU, in the Andes simulator.

  count_nds32.py OPENGP5_TREE EXPORTER DI_WAV SCHEMATIC... [--csv costs.csv]
  count_nds32.py OPENGP5_TREE --microamp KERNEL_DIR

Runs the exporter (livewdf_gp50_full_export) on each schematic, amps as their preamp, then builds probe.c with the
kernel for the control CPU with HOT_FLAGS, which the firmware must build a kernel with too (they unroll its loops
around a circuit's fixed sizes and fold its zeros), at 1 and 2 blocks of its probe, the worst and the
median block of the hot DI pass from the state the host had before them, and finds each run's length by bisection on
nds32le-elf-run --watch-cycles-breakpoint (the simulator counts one per instruction: no FPU latency). The share of the
control block takes ~2.4 cycles an instruction (test/ctl_bench.c); a row the exporter refused keeps its structure and
reason. --microamp counts the Micro Amp's own gain-table kernel instead."""
import argparse, csv, io, subprocess, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

BLOCK_CYCLES = 288_000_000 * 64 // 44100        # measured: 287.996 MHz against the audio clock
CYCLES_PER_INSN = 2.4
HOT_FLAGS = ['-O3', '-ffast-math', '--param', 'max-completely-peel-times=64', '--param', 'max-completely-peeled-insns=4000']
COLUMNS = ['device', 'insns_worst_block', 'insns_median_block', 'block_share_worst', 'null_db', 'null_db_hot',
           'iterations_per_sample', 'worst_block_iterations', 'misses', 'root_ports', 'currents', 'law_ports', 'states',
           'nodes', 'parts', 'not_exported']


def length(run, elf):
    lo, hi = 1000, 2_000_000_000
    while hi - lo > 1:
        mid = (lo + hi) // 2
        out = subprocess.run([run, '--watch-cycles-breakpoint', str(mid), elf], capture_output=True, text=True)
        lo, hi = (mid, hi) if 'signal 2' in out.stdout + out.stderr else (lo, mid)
    return hi


def second_block(bin_, tmp, defines):
    here = Path(__file__).resolve().parent
    n = {}
    for blocks in (1, 2):
        elf = f'{tmp}/p{blocks}.elf'
        subprocess.run([bin_ / 'nds32le-elf-gcc', '-std=gnu99', *HOT_FLAGS, '-mcpu=d1088-spu', '-mext-dsp', '-mcmodel=medium',
                        '-fsingle-precision-constant', f'-DBLOCKS={blocks}', *defines, f'-I{here}', here / 'probe.c',
                        '-o', elf, '-lm'], check=True)
        n[blocks] = length(bin_ / 'nds32le-elf-run', elf)
    return n[2] - n[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('opengp5', type=Path)
    ap.add_argument('exporter', nargs='?')
    ap.add_argument('di', nargs='?')
    ap.add_argument('schematics', nargs='*', type=Path)
    ap.add_argument('--csv', type=Path)
    ap.add_argument('--microamp', type=Path)
    ap.add_argument('--jobs', type=int, default=1)
    a = ap.parse_args()
    bin_ = a.opengp5 / 'fw-build/andes/v3s/nds32le-elf-mculib-v3s/bin'
    if a.microamp:
        with tempfile.TemporaryDirectory(prefix='gp50rig-count-') as tmp:
            print(second_block(bin_, tmp, [f'-I{a.microamp}']))
        return
    rows = {}
    if a.csv and a.csv.exists():
        rows = {r['device']: r for r in csv.DictReader(a.csv.open())}
    def cost(schematic):
        with tempfile.TemporaryDirectory(prefix='gp50rig-count-') as tmp:
            header, probe = f'{tmp}/kernel.h', f'{tmp}/probe.h'
            preamp = ['--preamp'] if schematic.parent.name == 'amps' else []
            out = subprocess.run([a.exporter, schematic, a.di, *preamp, '--header', header, '--probe', probe],
                                 capture_output=True, text=True)
            if out.returncode in (0, 2):
                f = next(csv.reader(io.StringIO(out.stdout.strip().splitlines()[-1])))
                row = dict(zip(['device', 'root_ports', 'currents', 'law_ports', 'states', 'nodes', 'parts',
                                'iterations_per_sample', 'worst_block_iterations', 'misses', 'null_db', 'null_db_hot',
                                'not_exported'], f))
            else:
                device, _, why = out.stderr.strip().splitlines()[-1].partition(': ')
                row = dict(device=device, not_exported=why)
            if out.returncode == 0:
                defines = [f'-DFULL_HEADER="{header}"', f'-DFULL_PROBE="{probe}"']
                row['insns_worst_block'] = second_block(bin_, tmp, defines)
                row['insns_median_block'] = second_block(bin_, tmp, defines + ['-DPROBE_MEDIAN'])
                row['block_share_worst'] = round(row['insns_worst_block'] * CYCLES_PER_INSN / BLOCK_CYCLES, 3)
            print(','.join(str(row.get(c, '')) for c in COLUMNS), flush=True)
            rows[row['device']] = row
    with ThreadPoolExecutor(a.jobs) as pool:
        list(pool.map(cost, a.schematics))
    if a.csv:
        with a.csv.open('w', newline='') as f:
            w = csv.DictWriter(f, COLUMNS)
            w.writeheader()
            for r in sorted(rows.values(), key=lambda r: (r.get('insns_worst_block') in ('', None),
                                                          float(r.get('insns_worst_block') or 0), r['device'])):
                w.writerow({c: r.get(c, '') for c in COLUMNS})


if __name__ == '__main__':
    main()
