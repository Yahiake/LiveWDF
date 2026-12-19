#!/usr/bin/env python3
"""Build the lean LiveWDF GP-50 firmware into one flashable image (control app with the model pack + DSP rig).

  firmware/gp50/build.py OPENGP5_TREE OUT.bin [--costs measured.json] [--keep-elf DSP.elf] [--block 16|24|32] [--bench ctl] [--spi-clock N] [--spi-sweep]

Packs the models (tools/pack_models.py), compiles the Lite player for the DSP the way the cycle bench measured it
(image B, E23: -O3, its code and newlib's memcpy copied into the 128 KB bank as GP5_CODE_RAM) and for the simulator,
then runs the fork's platform/build_firmware.sh --gp50-package with USB audio. Env GP5_SIM_DSP_OBJECTS for
tools/simulate.py is printed at the end."""
import argparse, json, os, re, shutil, subprocess, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
TREE = HERE.parents[1]
ARM = ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard']
PLAYER = ['-std=c++20', '-O3', '-fno-exceptions', '-fno-rtti', '-ffunction-sections', '-fdata-sections', '-fno-math-errno', '-DLITE_PLAYER_REACTIVE=0',
          f'-I{TREE}/plugin/source', f'-I{TREE}/src']
# The responder and the player use the same DSP math. Keep a single copy of the trig functions in RAM.
TRIG_LINK = [f'-Wl,--wrap={name},--defsym=__wrap_{name}=lite_{name}' for name in ('sinf', 'cosf', 'tanf')]
# Stay in flash: code RAM is full. Loading, knob moves and the reactive and bass-tap paths, which no pedal Lite has.
# a knob's layer pieces and the player's rest run in code RAM: from flash a piece missed the fetch cache, 42-46k cycles a block
LOAD_TIME = ('lite_player_size', 'lite_player_load', 'lite_player_reset', 'lite_player_set_knob', 'resetEv', 'setKnob', 'knobCurve',
             'mapLevel', 'exp2Approx', 'LiteBiquadIfE4step', 'playReactive', 'clipBass')


def run(*cmd, **kw):
    r = subprocess.run(list(map(str, cmd)), text=True, capture_output=True, **kw)
    if r.returncode:
        sys.exit(f'{cmd[0]} failed:\n{r.stdout[-2000:]}{r.stderr[-2000:]}')
    return r.stdout


def player_object(work, opengp5):
    """the Lite player for the DSP with newlib's memcpy and its own copy of the platform's maths (a knob move calls
    tanf and expf: 1.5x the block from flash on the pedal), all of it GP5_CODE_RAM (the bench's image B)"""
    work.mkdir(parents=True, exist_ok=True)
    lib = Path(run('arm-none-eabi-gcc', *ARM, '-print-file-name=libc.a').strip())
    run('arm-none-eabi-g++', *ARM, *PLAYER, '-c', HERE / 'embedded/lite_player.cpp', '-o', work / 'lp.o')
    cflags = [f for f in __import__('runpy').run_path(str(opengp5 / 'platform/dsp/build.py'), run_name='lib')['CFLAGS']]
    run('arm-none-eabi-gcc', *cflags, '-c', opengp5 / 'platform/dsp/gp5_math.c', '-o', work / 'gm.o')
    run('arm-none-eabi-ar', 'x', lib, 'libc_a-memcpy.o', cwd=work)
    names = ['memcpy'] + [l.split()[-1] for l in run('arm-none-eabi-nm', '-g', '--defined-only', work / 'gm.o').splitlines()]
    for o in ('lp.o', 'libc_a-memcpy.o', 'gm.o'):      # the platform's memcpy is a byte loop, its maths in flash
        run('arm-none-eabi-objcopy', *[f'--redefine-sym={n}=lite_{n}' for n in names], work / o)
    run('arm-none-eabi-ld', '-r', '-o', work / 'lite_all.o', work / 'lp.o', work / 'libc_a-memcpy.o', work / 'gm.o')
    sections = re.findall(r'^\s*\d+\s+(\S+)', run('arm-none-eabi-objdump', '-h', work / 'lite_all.o'), re.M)
    hot = [s for s in sections if s.startswith(('.text', '.rodata')) and not any(name in s for name in LOAD_TIME)]
    run('arm-none-eabi-objcopy', *[f'--rename-section={s}=.code_ram{s}' for s in hot], work / 'lite_all.o', work / 'lite_hot.o')
    return work / 'lite_hot.o'


BENCH_C = '#include "gp5_firmware.h"\n#include "../../ui/lean_models.h"\n#include "../lean_link.h"\n#include "../../test/ctl_bench.c"\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('opengp5', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--costs', type=Path)
    ap.add_argument('--keep-elf', type=Path)
    ap.add_argument('--lites', type=Path, action='append', help='the pedal Lite collections (pack_models.py --lites)')
    ap.add_argument('--all', action='store_true', help='every model of the collection (pack_models.py --all)')
    ap.add_argument('--block', type=int, choices=(16, 24, 32, 64), help='samples per DSP block and link exchange (default '
                    'firmware.json\'s; the packer needs costs measured at it: test/rig_emu.py --block)')
    ap.add_argument('--bench', choices=['ctl'], help='a bench build: the control-CPU kernels timed after start-up '
                    '(test/ctl_bench.c, hw.py ctl)')
    ap.add_argument('--spi-clock', type=lambda v: int(v, 0), help='SPI-1 +0x10 for the audio link (stock 0x3EA)')
    ap.add_argument('--spi-sweep', action='store_true', help='the DSP tries faster SPI-1 clocks first (command 0x7F0F)')
    ap.add_argument('--late-latch', action='store_true', help='the late-block latch (hw.py latch); drops the test signal')
    ap.add_argument('--audio-irq', type=int, choices=(1, 2), help='the audio DMA interrupt: 1 acks only, the poll runs the '
                    'block (image 54a); 2 runs the block in it (OpenGP5 audio.h GP5_AUDIO_IRQ)')
    ap.add_argument('--mods', type=Path, action='append', help='modulation, delay and dynamics models (pack_models.py --mods)')
    a = ap.parse_args()
    work = Path(tempfile.mkdtemp(prefix='gp50rig-build-'))
    try:
        for pedal in ('gp50', 'blackbox', 'nanocore'):
            run(sys.executable, HERE / 'tools/pedal_gen.py', a.opengp5 / f'platform/board/{pedal}.json', HERE / f'ui/maps/{pedal}.json',
                work / 'pedal_map.h', '--hints', work / 'hints.h')
            if pedal == 'gp50' and (work / 'pedal_map.h').read_text() != (HERE / 'ui/pedal_map.h').read_text() \
                    or (work / 'hints.h').read_text() != (HERE / f'ui/hints/{pedal}.h').read_text():
                sys.exit(f'{pedal}: ui/pedal_map.h or ui/hints/{pedal}.h is stale: regenerate and commit them (tools/pedal_gen.py)')
        pack = [sys.executable, HERE / 'tools/pack_models.py', work / 'pack', '--opengp5', a.opengp5] + (['--costs', a.costs] if a.costs else []) \
            + [v for d in a.lites or [] for v in ('--lites', d)] + (['--all'] if a.all else []) \
            + (['--block', str(a.block)] if a.block else []) + [v for d in a.mods or [] for v in ('--mods', d)]
        print(run(*pack), end='')
        hot = player_object(work, a.opengp5)
        sim = HERE / 'opengp5/build'
        sim.mkdir(exist_ok=True)
        run('c++', *PLAYER, '-fPIC', '-O2', '-c', HERE / 'embedded/lite_player.cpp', '-o', sim / 'lite_player_host.o')
        env = dict(os.environ, GP5_DSP_OBJECTS=' '.join([str(hot), *TRIG_LINK]), GP50_USB_AUDIO='1',
                   SOURCE_DATE_EPOCH=os.environ.get('SOURCE_DATE_EPOCH', '1796770000'))
        if a.keep_elf:
            env['GP5_KEEP_ELF'] = str(a.keep_elf.resolve())
        a.out.parent.mkdir(parents=True, exist_ok=True)
        manifest = HERE / 'opengp5/firmware.json'
        shipped = manifest.read_text()
        if a.block or a.spi_clock or a.spi_sweep or a.late_latch or a.audio_irq:
            m = json.loads(shipped)
            b = a.block or m['audio']['block']
            m['audio'].update(block=b, link_words=(2 * b + 9) // 8 * 8, **({'spi_clock': a.spi_clock} if a.spi_clock else {}),
                              **({'spi_sweep': True} if a.spi_sweep else {}), **({'late_latch': True} if a.late_latch else {}),
                              **({'irq': a.audio_irq} if a.audio_irq else {}))
            m['usb_audio'] = {'record_at': b + 1}       # after the feed, ahead of the run's tail (lean_link.h LEAN_OVF_OUT)
            manifest.write_text(json.dumps(m, indent=2))
        bench = HERE / 'opengp5/nds32/lean_bench.c'
        if a.bench == 'ctl':
            bench.write_text(BENCH_C)
        try:
            r = subprocess.run(['bash', 'platform/build_firmware.sh', '--gp50-package', str(HERE / 'opengp5'), str(a.out.resolve())],
                               cwd=a.opengp5, env=env, text=True, capture_output=True)
        finally:
            manifest.write_text(shipped)
            bench.unlink(missing_ok=True)
        print(r.stdout[-3000:], r.stderr[-3000:], sep='\n')
        if r.returncode:
            sys.exit(r.returncode)
        shutil.copy(work / 'pack/manifest.json', a.out.with_suffix('.manifest.json'))
        print(f'simulator: GP5_SIM_DSP_OBJECTS={sim / "lite_player_host.o"}')
    finally:
        shutil.rmtree(work)


if __name__ == '__main__':
    main()
