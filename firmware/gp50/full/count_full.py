#!/usr/bin/env python3
"""The GP-50 Full cost table: what each exported kernel costs on the DSP (emulated Cortex-M4F) and on the control CPU
(Andes simulator), how it nulls against the desktop Preview Full render, and where it fits.

  count_full.py OPENGP5_TREE EXPORTER DI_WAV SCHEMATIC... [--bench LiveWDF_PluginBench] [--csv costs.csv] [--jobs N]
  count_full.py OPENGP5_TREE --microamp KERNEL_DIR

Runs with test/rig_emu.py's Python (unicorn). Per schematic, amps as their preamp: renders the DI through the desktop
Preview Full with the bench (private display, runtime dir and home), runs the exporter (livewdf_gp50_full_export) on
the plan Preview plays (--plan; the generic kernel when the plan is not exported) and nulls its render against that
one, then builds probe.c with the kernel at HOT_FLAGS, which the firmware must build a kernel
with too (they unroll its loops around a circuit's fixed sizes and fold its zeros), at 1 and 2 blocks of its probe and
counts the second: the worst and the median block of the hot DI pass from the state the host had before them. On the
M4 the count is rig_emu's instruction slots; on the Andes nds32le-elf-run's instructions, found by bisection on
--watch-cycles-breakpoint (one per instruction: no FPU latency).

Where it fits: the worst block a Newton step (a plan's correction) at a time costs slots = a + b * steps (the worst block counted again with
half its steps), so a budget allows (budget - a) / b steps per block. A DSP placement takes the device when that cap is at
least one step a sample and the desktop null with the cap stays under NULL_DB (the 14-bit line Preview keeps against
Accurate); the cap is then the per-block Newton budget the firmware gives it, so a spike keeps the last iterate instead
of running late. Else the control CPU takes it when its worst block fits the rig's share there."""
import argparse, csv, io, math, os, subprocess, sys, tempfile, wave
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'test'))
import rig_emu                                              # noqa: E402  (the emulated M4 and its slot count)

CTL_BLOCK_CYCLES = 288_000_000 * 64 // 44100        # measured: 287.996 MHz against the audio clock
CTL_SHARE = 0.28                                    # of a block the control CPU has for the rig at the stock link speed
CYCLES_PER_INSN = 2.4                               # control CPU, test/ctl_bench.c
CYCLES_PER_SLOT = 2.59                              # DSP, code and state in the 128 KB bank, measured on the pedal
DSP_RIG_CYCLES = 161_000                            # the DSP's rig limit per 64 samples at link block 32
LITE_SLOTS = 49_000                                 # the dearest drive or preamp Lite on the DSP (rig executor, knob move)
NULL_DB = -84.0
HOT_FLAGS = ['-O3', '-ffast-math', '--param', 'max-completely-peel-times=64', '--param', 'max-completely-peeled-insns=4000']
M4_FLAGS = [*rig_emu.build.ARM, '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections,-e,main', '-nostartfiles',
            '-T', HERE.parent / 'test/rig_probe.ld', '--specs=nosys.specs']
PLACES = [('DSP beside a Lite', DSP_RIG_CYCLES / CYCLES_PER_SLOT - LITE_SLOTS),
          ('DSP alone', DSP_RIG_CYCLES / CYCLES_PER_SLOT)]
COLUMNS = ['device', 'fits', 'block_iterations', 'null_db_capped', 'm4_slots_worst', 'm4_slots_median', 'dsp_share_worst',
           'insns_worst_block', 'insns_median_block', 'ctl_share_worst', 'null_db_desktop', 'null_db', 'null_db_hot',
           'iterations_per_sample', 'worst_block_iterations', 'misses', 'root_ports', 'currents', 'law_ports', 'states',
           'nodes', 'parts', 'kernel', 'not_exported']


def length(run, elf):
    lo, hi = 1000, 1 << 27
    while hi - lo > 1:
        mid = (lo + hi) // 2
        out = subprocess.run([run, '--watch-cycles-breakpoint', str(mid), elf], capture_output=True, text=True)
        lo, hi = (mid, hi) if 'signal 2' in out.stdout + out.stderr else (lo, mid)
    return hi


def nds32(bin_, tmp, defines):
    n = {}
    for blocks in (1, 2):
        elf = f'{tmp}/p{blocks}.elf'
        subprocess.run([bin_ / 'nds32le-elf-gcc', '-std=gnu99', *HOT_FLAGS, '-mcpu=d1088-spu', '-mext-dsp', '-mcmodel=medium',
                        '-fsingle-precision-constant', f'-DBLOCKS={blocks}', *defines, f'-I{HERE}', HERE / 'probe.c',
                        '-o', elf, '-lm'], check=True)
        n[blocks] = length(bin_ / 'nds32le-elf-run', elf)
    return n[2] - n[1]


def m4(tmp, defines):
    n = {}
    for blocks in (1, 2):
        elf = f'{tmp}/m{blocks}.elf'
        subprocess.run(['arm-none-eabi-gcc', '-std=gnu99', *HOT_FLAGS, '-fsingle-precision-constant', f'-DBLOCKS={blocks}',
                        *defines, f'-I{HERE}', HERE / 'probe.c', *M4_FLAGS, '-o', elf, '-lm'], check=True, capture_output=True)
        n[blocks] = rig_emu.M4(elf).call('main')
    return n[2] - n[1]


def null_db(kernel, reference):
    n = min(len(kernel), len(reference))
    return round(10 * math.log10(np.sum((kernel[:n] - reference[:n]) ** 2.0) / np.sum(reference[:n] ** 2.0)), 1)


def render(bench, schematic, preamp, di, out):
    """The desktop Preview Full render of the DI, the way the Lite fits take their references."""
    with tempfile.TemporaryDirectory(prefix='gp50full-home-') as home, tempfile.TemporaryDirectory(prefix='gp50full-xdg-') as xdg:
        guard = 'case "$DISPLAY" in :0|:1|"") exit 9;; esac; exec "$@"'
        subprocess.run(['timeout', '120', 'xvfb-run', '-a', 'sh', '-c', guard, 'sh', bench, schematic, '--calibration-render',
                        di, out, '--live-preview', '--power-profile', 'off', '--rate', '44100', '--no-adapt',
                        *(['--preamp-only'] if preamp else [])],
                       env={**os.environ, 'HOME': home, 'XDG_RUNTIME_DIR': xdg}, check=True, capture_output=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('opengp5', type=Path)
    ap.add_argument('exporter', nargs='?')
    ap.add_argument('di', nargs='?')
    ap.add_argument('schematics', nargs='*', type=Path)
    ap.add_argument('--bench')
    ap.add_argument('--csv', type=Path)
    ap.add_argument('--microamp', type=Path)
    ap.add_argument('--jobs', type=int, default=1)
    a = ap.parse_intermixed_args()
    bin_ = a.opengp5 / 'fw-build/andes/v3s/nds32le-elf-mculib-v3s/bin'
    if a.microamp:
        with tempfile.TemporaryDirectory(prefix='gp50rig-count-') as tmp:
            print(nds32(bin_, tmp, [f'-I{a.microamp}']), m4(tmp, [f'-I{a.microamp}']))
        return
    rows = {}
    if a.csv and a.csv.exists():
        rows = {r['device']: r for r in csv.DictReader(a.csv.open())}
    with wave.open(a.di) as w:
        di = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32) / 32768

    def export(schematic, preamp, tmp, *extra):
        out = subprocess.run([a.exporter, schematic, a.di, *(['--preamp'] if preamp else []), *extra],
                             capture_output=True, text=True)
        return out, next(csv.reader(io.StringIO(out.stdout.strip().splitlines()[-1]))) if out.stdout.strip() else []

    def cost(schematic):
        preamp = schematic.parent.name == 'amps'
        with tempfile.TemporaryDirectory(prefix='gp50rig-count-') as tmp:
            header, probe, kernel, reference = f'{tmp}/kernel.h', f'{tmp}/probe.h', f'{tmp}/kernel.f32', None
            if a.bench:
                di.tofile(f'{tmp}/di.f32')
                render(a.bench, schematic, preamp, f'{tmp}/di.f32', f'{tmp}/ref.f32')
                reference = np.fromfile(f'{tmp}/ref.f32', np.float32)

            def run(*extra):
                out, f = export(schematic, preamp, tmp, *mode, '--render', kernel, *extra)
                desktop = null_db(np.fromfile(kernel, np.float32), reference) if reference is not None and out.returncode == 0 else ''
                return out, f, desktop

            mode = ['--plan']
            out, f, desktop = run('--header', header, '--probe', probe)
            if out.returncode == 2:
                mode = []
                out, f, desktop = run('--header', header, '--probe', probe)
            if out.returncode in (0, 2):
                row = dict(zip(['device', 'root_ports', 'currents', 'law_ports', 'states', 'nodes', 'parts',
                                'iterations_per_sample', 'worst_block_iterations', 'misses', 'null_db', 'null_db_hot'], f))
                row['kernel' if out.returncode == 0 else 'not_exported'] = f[12] or 'generic'
                row['null_db_desktop'] = desktop
            else:
                device, _, why = out.stderr.strip().splitlines()[-1].partition(': ')
                row = dict(device=device, not_exported=why)
            if out.returncode == 0:
                defines = [f'-DFULL_HEADER="{header}"', f'-DFULL_PROBE="{probe}"']
                row['insns_worst_block'] = nds32(bin_, tmp, defines)
                row['insns_median_block'] = nds32(bin_, tmp, defines + ['-DPROBE_MEDIAN'])
                row['ctl_share_worst'] = round(row['insns_worst_block'] * CYCLES_PER_INSN / (CTL_SHARE * CTL_BLOCK_CYCLES), 3)
                worst, steps = m4(tmp, defines), int(row['worst_block_iterations'])
                row['m4_slots_worst'], row['m4_slots_median'] = worst, m4(tmp, defines + ['-DPROBE_MEDIAN'])
                row['dsp_share_worst'] = round(worst * CYCLES_PER_SLOT / DSP_RIG_CYCLES, 3)
                half = m4(tmp, defines + [f'-DBLOCK_ITERATIONS={steps // 2}'])
                per_step = max(1.0, (worst - half) / (steps - steps // 2))
                row['fits'] = 'control CPU' if row['ctl_share_worst'] <= 1 else 'no'
                for place, budget in PLACES:
                    cap = math.floor((budget - (worst - per_step * steps)) / per_step)
                    if cap < 64 or reference is None:
                        continue
                    capped = desktop if cap >= steps else run('--block-iterations', str(cap))[2]
                    if float(capped) <= NULL_DB:
                        row.update(fits=place, block_iterations=cap, null_db_capped=capped)
                        break
            print(','.join(str(row.get(c, '')) for c in COLUMNS), flush=True)
            rows[row['device']] = row

    with ThreadPoolExecutor(a.jobs) as pool:
        list(pool.map(cost, a.schematics))
    if a.csv:
        with a.csv.open('w', newline='') as f:
            w = csv.DictWriter(f, COLUMNS)
            w.writeheader()
            for r in sorted(rows.values(), key=lambda r: (r.get('m4_slots_worst') in ('', None),
                                                          float(r.get('m4_slots_worst') or 0), r['device'])):
                w.writerow({c: r.get(c, '') for c in COLUMNS})


if __name__ == '__main__':
    main()
