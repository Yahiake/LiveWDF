#!/usr/bin/env python3
"""Run the lean firmware's DSP rig on an emulated Cortex-M4F (Unicorn) and on the computer, on the packed models.

  rig_emu.py OPENGP5_TREE OUT_DIR [--seconds S]

For every factory patch and for every model alone in its slot: the frames the control side sends (lean_firmware.c's
order: hold, model data, slot states, hold off), then take-143950 (44.1 kHz, plugin samples / RIG_VOLTS) block by block,
a knob move on every slot half-way. Reported: the firmware's own per-slot cycle counters (in the emulator they read
the emulated instruction count, so they are slots), the patch's worst block, the null of the M4 output against the
same source built for the computer, and the DSP RAM. Writes OUT_DIR/rig_emu.json and OUT_DIR/measured.json (worst
slots per model, pack_models.py --costs). Needs unicorn (a venv), numpy, arm-none-eabi-gcc. --ctl instead measures every
Lite on the control CPU in the Andes simulator (test/ctl_bench.c, the fork's fw-build toolchain): its worst instructions
per block and the block of a knob move, into measured.json's "ctl"."""
import argparse, ctypes, json, math, re, struct, subprocess, sys, zlib
from pathlib import Path
import numpy as np
try:                                                        # pack_models.py takes the host probe alone, without them
    import capstone
    from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_BLOCK, UC_HOOK_MEM_READ
    from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP
except ImportError:
    pass

HERE = Path(__file__).resolve().parent
FW = HERE.parent
TREE = FW.parents[1]
KNOBS = int(re.search(r"#define LEAN_KNOBS (\d+)u", (FW / "ui/lean_models.h").read_text()).group(1))
sys.path.insert(0, str(FW))
import build                                                # noqa: E402  (the DSP player objects, as the image has them)

KINDS = ['Gate', 'Wah', 'Comp', 'Drive', 'Dist', 'Amp', 'Mod', 'EQ', 'Power', 'Cab', 'Delay', 'Reverb']
CMD_BEGIN, CMD_DATA, CMD_END, CMD_SLOT, CMD_HOLD, CMD_STATUS, CMD_KNOB, CMD_SET, CMD_ORDER = range(0x7F20, 0x7F29)
NO_TOKEN = 0xFF
ST_TOTAL, ST_LATE, ST_READY, ST_FW, ST_SLOT = 8, 9, 10, 13, 22   # lean_link.h LEAN_ST_*
BLOCK = 64
CHUNK = 384
STOP = 0x20006BF0
REGIONS = {'flash': 0, 'code_ram': 0x10000000, 'vars': 0x20000000}   # rig_probe.ld's FLASH, LARGE, VARS
CLASSES = ('div', 'mem', 'branch', 'fmac')       # beyond one cycle on the M4: divide/root, load/store, branch, fused MAC


def run(*cmd, **kw):
    r = subprocess.run(list(map(str, cmd)), text=True, capture_output=True, **kw)
    if r.returncode:
        sys.exit(f'{cmd[0]} failed:\n{r.stdout[-3000:]}{r.stderr[-3000:]}')
    return r.stdout


def frame(cmd, body):
    return struct.pack('<HH', cmd, 4 + len(body)) + body


def slot_token(i):
    return NO_TOKEN if i is None else i % NO_TOKEN


def patch_frames(pack, models, slots, knobs, on=None, order=None):
    """lean_firmware.c's frames for a patch: slots[kind] = model index or None"""
    out = [frame(CMD_HOLD, b'\1')]
    for s, i in enumerate(slots):
        if i is None or not models[i]['file']:
            continue
        data = (pack / models[i]['file']).read_bytes()
        out.append(frame(CMD_BEGIN, struct.pack('<BBBBI', s, models[i]['engine'], slot_token(i), 0, len(data))))
        out += [frame(CMD_DATA, struct.pack('<BBBBI', s, 0, 0, 0, at) + data[at:at + CHUNK]) for at in range(0, len(data), CHUNK)]
        out.append(frame(CMD_END, bytes([s])))
    for s, i in enumerate(slots):
        out.append(slot_frame(models, s, i, knobs[s], 1 if on is None else on[s]))
    if order:
        out.append(frame(CMD_ORDER, bytes(order) + b'\0\0'))
    return out + [frame(CMD_HOLD, b'\0')]


def slot_frame(models, s, i, knobs, on=1):
    m = models[i] if i is not None else None
    gain = 10 ** ((knobs[0] - 128) * 12 / 128 / 20) if m and m['engine'] == 1 else (m['gain'] if m else 1.0)
    return frame(CMD_SLOT, bytes([s, slot_token(i), on, m['engine'] if m else 0]) + bytes(knobs) + struct.pack('<f', gain))


class M4:
    def __init__(self, elf):
        self.sym = {l.split()[0]: int(l.split()[2], 16) for l in run('arm-none-eabi-nm', '-P', elf).splitlines() if len(l.split()) > 2}
        self.cpu = cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for base, size in ((0x4000, 0x40000), (0x20000000, 0x8000), (0x10000000, 0x20000), (0x29000000, 0xE0000), (0xE0000000, 0x10000)):
            cpu.mem_map(base, size)
        cpu.mem_write(0xE000ED88, struct.pack('<I', 0xF00000))          # the FPU on
        heads = run('arm-none-eabi-objdump', '-h', elf)
        for name, size, vma in __import__('re').findall(r'^\s*\d+\s+(\.\S+)\s+([0-9a-f]+)\s+([0-9a-f]+)', heads, __import__('re').M):
            if name in ('.text', '.data', '.code_ram'):
                tmp = Path(elf).with_name(Path(elf).stem + name.replace('.', '_') + '.bin')
                run('arm-none-eabi-objcopy', '-O', 'binary', '-j', name, elf, tmp)
                cpu.mem_write(int(vma, 16), tmp.read_bytes())
        self.count = 0
        self.sizes = {}
        self.region = [0] * (len(REGIONS) + len(CLASSES))   # instructions run from flash, code RAM (LARGE), VARS; per class
        self.cs = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB | capstone.CS_MODE_MCLASS)
        self.cs.detail = True
        self.cold = 0
        lo = int(next(l.split()[1] for l in run('arm-none-eabi-nm', '-S', elf).splitlines() if l.endswith(' rig_slots')), 16)
        self.rig_slots, self.marks = (self.sym['rig_slots'], self.sym['rig_slots'] + lo), []
        cpu.hook_add(UC_HOOK_BLOCK, self.block)
        cpu.hook_add(UC_HOOK_MEM_READ, self.cyccnt, begin=0x20007F00, end=0x20007F03)

    def block(self, _, address, length, __):
        n = self.sizes.get((address, length))
        if n is None:                                     # instructions, their region and classes (Cortex-M4 TRM timing)
            ins = list(self.cs.disasm(bytes(self.cpu.mem_read(address, length)), address))
            c = [0] * len(CLASSES)
            for i in ins:
                m = i.mnemonic.split('.')[0]
                c[0] += m in ('vdiv', 'vsqrt', 'sdiv', 'udiv')
                c[1] += m.startswith(('ldr', 'str', 'vldr', 'vstr')) + (i.op_str.count(',') + 1 if m.startswith(('push', 'pop', 'ldm', 'stm', 'vldm', 'vstm', 'vpush', 'vpop')) else 0)
                c[2] += any(i.group(g) for g in (capstone.CS_GRP_JUMP, capstone.CS_GRP_CALL, capstone.CS_GRP_RET)) or 'pc' in i.op_str.split(',')[0]
                c[3] += m in ('vmla', 'vmls', 'vnmla', 'vnmls', 'vfma', 'vfms', 'vfnma', 'vfnms')
            n = self.sizes[(address, length)] = (len(ins), sum(address >= b for b in REGIONS.values()) - 1, c)
            self.cold += length if n[1] == 0 else 0       # flash code run for the first time: an execute-in-place fetch
        self.count += n[0]
        self.region[n[1]] += n[0]
        for i, c in enumerate(n[2]):
            self.region[len(REGIONS) + i] += c

    def cyccnt(self, uc, *_):
        uc.mem_write(0x20007F00, struct.pack('<I', self.count & 0xFFFFFFFF))
        if self.rig_slots[0] <= uc.reg_read(UC_ARM_REG_PC) < self.rig_slots[1]:   # a slot's counter in rig_slots
            self.marks.append(list(self.region))

    def call(self, name):
        start = self.count
        self.cpu.reg_write(UC_ARM_REG_SP, STOP)
        self.cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        self.cpu.emu_start(self.sym[name] | 1, STOP, count=100_000_000)
        assert self.cpu.reg_read(UC_ARM_REG_PC) == STOP, name
        return self.count - start

    def command(self, f):
        self.cpu.mem_write(self.sym['probe_frame'], f)
        self.cpu.mem_write(self.sym['probe_frame_len'], struct.pack('<I', len(f)))
        self.call('probe_command')
        n = struct.unpack('<I', self.cpu.mem_read(self.sym['probe_reply_len'], 4))[0]
        return bytes(self.cpu.mem_read(self.sym['probe_reply'], n))

    def block_io(self, x):
        self.cpu.mem_write(self.sym['probe_in'], x.tobytes())
        r0, c0, self.marks = list(self.region), self.cold, []
        slots = self.call('probe_block')
        self.last = dict(block=[b - a for a, b in zip(r0, self.region)], cold=self.cold - c0,   # per region: the block, the slot's work
                         slot=max(([b - a for a, b in zip(p, q)] for p, q in zip(self.marks, self.marks[1:])), key=lambda d: sum(d[:len(REGIONS)]), default=[0] * len(self.region)))
        return slots, [np.frombuffer(self.cpu.mem_read(self.sym[f'probe_{s}'], 4 * BLOCK), np.int32).copy() for s in ('left', 'right')]


class Host:
    def __init__(self, so):
        self.lib = ctypes.CDLL(str(so))
        self.frame = (ctypes.c_uint8 * 512).in_dll(self.lib, 'probe_frame')
        self.frame_len = ctypes.c_uint32.in_dll(self.lib, 'probe_frame_len')
        self.reply = (ctypes.c_uint8 * 256).in_dll(self.lib, 'probe_reply')
        self.io = {s: (ctypes.c_int32 * BLOCK).in_dll(self.lib, f'probe_{s}') for s in ('in', 'left', 'right')}
        self.lib.probe_command.restype = ctypes.c_uint32

    def call(self, name):
        getattr(self.lib, name)()

    def command(self, f):
        ctypes.memmove(self.frame, f, len(f))
        self.frame_len.value = len(f)
        return bytes(self.reply[:self.lib.probe_command()])

    def block_io(self, x):
        ctypes.memmove(self.io['in'], x.tobytes(), 4 * BLOCK)
        self.lib.probe_block()
        return 0, [np.frombuffer(bytes(self.io[s]), np.int32).copy() for s in ('left', 'right')]


def includes(opengp5):
    plat = opengp5 / 'platform/dsp'
    return [f'-I{plat}', f'-I{FW / "opengp5/dsp"}', f'-I{FW / "opengp5"}', '-DGP50_BOARD', '-DGP5_FIRMWARE', '-DAUDIO_SPI1',
            f'-DGP5_BLOCK={BLOCK}u', f'-DGP5_LINK_WORDS={(2 * BLOCK + 9) // 8 * 8}u']


def host_probe(opengp5, out):
    """rig_probe.c built for the computer at BLOCK: the DSP's rig and output stage, no control CPU (its delay and hall)"""
    so = out / 'rig_probe_host.so'
    run('c++', *build.PLAYER, '-fPIC', '-O2', '-c', FW / 'embedded/lite_player.cpp', '-o', out / 'lite_player_host.o')
    run('cc', '-std=gnu99', '-O2', '-fPIC', '-shared', '-DGP5_HOST', *includes(opengp5), HERE / 'rig_probe.c',
        opengp5 / 'platform/dsp/gp5_math.c', out / 'lite_player_host.o', '-o', so)
    return Host(so)


def play(target, frames, models, slots, knobs, signal, test=False, move=True, on=None):
    target.call('probe_init')
    target.worst_regions, target.slot_regions, target.cold = [0] * (len(REGIONS) + len(CLASSES)), [0] * (len(REGIONS) + len(CLASSES)), 0
    for f in frames + ([frame(CMD_SET, struct.pack('<HI', 0x305, 1))] if test else []):
        target.command(f)
    target.command(frame(CMD_STATUS, b'\1'))
    worst, out = 0, []
    half = len(signal) // BLOCK // 2
    for b in range(len(signal) // BLOCK):
        if b == half and move:                            # every slot's first knob moves, as lean_firmware.c sends a turn
            for s, i in enumerate(slots):
                if i is not None:
                    target.command(frame(CMD_KNOB, bytes([s, 0, (knobs[s][0] + 64) % 256])))
        c, lr = target.block_io(signal[b * BLOCK:(b + 1) * BLOCK])
        if c > worst and hasattr(target, 'last'):
            target.worst_regions = target.last['block']
        if hasattr(target, 'last'):
            target.cold = max(target.cold, target.last['cold'])
        if hasattr(target, 'last') and sum(target.last['slot'][:len(REGIONS)]) > sum(target.slot_regions[:len(REGIONS)]):
            target.slot_regions = target.last['slot']
        worst = max(worst, c)
        out.append(np.stack(lr))
    r = target.command(frame(CMD_STATUS, b'\0'))
    w = struct.unpack(f'<{(len(r) - 4) // 4}I', r[4:])
    return worst, np.concatenate(out, axis=1).astype(np.float64) / 2 ** 31, w


def null_db(a, b):
    return 10 * math.log10(max(np.sum((a - b) ** 2), 1e-300) / max(np.sum(a ** 2), 1e-300))


def ctl_costs(opengp5, pack, models, block, measured, only=None):
    """every model's instructions per block on the control CPU in the DSP's own rig code (test/ctl_bench.c), built as the
    firmware builds it (-O2), loaded by the frames the DSP gets: Lites, mods, cab, gate; and the delay + hall's"""
    from concurrent.futures import ThreadPoolExecutor
    bin_ = opengp5 / 'fw-build/andes/v3s/nds32le-elf-mculib-v3s/bin'
    work = pack.parent / 'ctl'
    work.mkdir(exist_ok=True)
    cc = [bin_ / 'nds32le-elf-gcc', '-std=gnu99', '-mcpu=d1088-spu', '-mext-dsp', '-mext-zol', '-mcmodel=medium', '-O2',
          '-fsingle-precision-constant', '-DCTL_BENCH_MAIN', f'-DGP5_BLOCK={block}u', f'-I{opengp5 / "platform/dsp"}',
          f'-I{opengp5 / "platform/nds32"}', '-include', 'gp5_math.h']
    for src in (HERE / 'ctl_bench.c', FW / 'embedded/lite_player.c', opengp5 / 'platform/dsp/gp5_math.c'):
        run(*cc, '-c', src, '-o', work / f'{src.stem}.o')

    def linked(path, name):                               # a file as an object: name .. name_end
        stem = '_binary_' + ''.join(c if c.isalnum() else '_' for c in str(path))
        run(bin_ / 'nds32le-elf-objcopy', '-I', 'binary', '-O', 'elf32-nds32le', '-B', 'nds32', f'--redefine-sym={stem}_start={name}',
            f'--redefine-sym={stem}_end={name}_end', '--rename-section', '.data=.rodata', path, path.with_suffix('.o'))
        return path.with_suffix('.o')
    di = np.fromfile(pack / 'di-44k1.f32', np.float32)[:44100 // block * block]
    (work / 'di.f32').write_bytes(di.tobytes())
    linked(work / 'di.f32', 'ctl_di')

    def one(i):
        m, d = models[i], work / str(i)
        d.mkdir(exist_ok=True)
        slots = [None] * len(KINDS)
        slots[KINDS.index(m['kind'])] = i
        knobs = [[v for _, v in m['knobs']] + [0] * (KNOBS - len(m['knobs'])) if s is not None else [0] * KNOBS for s in slots]
        (d / 'frames').write_bytes(b''.join(patch_frames(pack, models, slots, knobs)))
        (d / 'knobs').write_bytes(b''.join(frame(CMD_KNOB, bytes([KINDS.index(m['kind']), k, (v + 64) % 256]))
                                           for k, (_, v) in enumerate(m['knobs'])) or frame(CMD_STATUS, b''))
        run(bin_ / 'nds32le-elf-gcc', '-mcpu=d1088-spu', '-mcmodel=medium', *[work / f'{s}.o' for s in ('ctl_bench', 'lite_player', 'gp5_math')],
            work / 'di.o', linked(d / 'frames', 'ctl_frames'), linked(d / 'knobs', 'ctl_knobs'), '-ldsp', '-o', d / 'ctl.elf')
        out = run(bin_ / 'nds32le-elf-run', d / 'ctl.elf')
        __import__('shutil').rmtree(d)
        return m['name'], list(map(int, out.split()))
    todo = [i for i, m in enumerate(models) if m['engine'] not in (3, 4) and (not only or m['name'] in only)]
    measured['ctl_block'] = block
    with ThreadPoolExecutor(3) as pool:
        for name, (worst, knob, *wet) in pool.map(one, todo):
            measured.setdefault('ctl', {})[name] = [worst, knob]
            measured['ctl_wet'] = [max(a, b) for a, b in zip(measured.get('ctl_wet', [0] * 3), wet)]
            (pack.parent / 'measured.json').write_text(json.dumps(measured, indent=1))
            print(name, worst, knob, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('opengp5', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--seconds', type=float, default=3.0)
    ap.add_argument('--block', type=int, default=64, choices=(16, 24, 32, 48, 64), help='samples per DSP block (firmware.json audio.block)')
    ap.add_argument('--only', help='comma-separated patch or model names')
    ap.add_argument('--patches', action='store_true', help='the factory patches only')
    ap.add_argument('--all', action='store_true', help='every model of the collection (pack_models.py --all)')
    ap.add_argument('--lites', type=Path, action='append', help='the pedal Lite collections (pack_models.py --lites)')
    ap.add_argument('--steady', action='store_true', help='no knob move: the worst steady block (timeline.py calibrate)')
    ap.add_argument('--ctl', action='store_true', help='every Lite on the control CPU (Andes simulator) only')
    ap.add_argument('--mods', type=Path, action='append', help='modulation, delay and dynamics models (pack_models.py --mods)')
    ap.add_argument('--test-signal', action='store_true', help='the DSP\'s own test signal, no knob moves: writes '
                    'OUT_DIR/ref-<patch>.f32 (stereo, the computer build) for the pedal check (hw_check.py)')
    a = ap.parse_args()
    out = a.out
    out.mkdir(parents=True, exist_ok=True)
    pack = out / 'pack'
    costs = out / 'measured.json'
    run(sys.executable, FW / 'tools/pack_models.py', pack, '--opengp5', a.opengp5, '--block', a.block, '--costs', costs if costs.exists() else FW / 'tools/measured.json',
        *[v for d in a.lites or [] for v in ('--lites', d)], *(['--all'] if a.all else []), *[v for d in a.mods or [] for v in ('--mods', d)])
    manifest = json.loads((pack / 'manifest.json').read_text())
    models = manifest['models']
    index = {m['name']: i for i, m in enumerate(models)}
    if a.ctl:
        measured = json.loads(costs.read_text()) if costs.exists() else {}
        ctl_costs(a.opengp5, pack, models, a.block, measured, a.only and a.only.split(','))
        costs.write_text(json.dumps(measured, indent=1))
        return
    hot = build.player_object(out / 'player', a.opengp5)
    plat = a.opengp5 / 'platform/dsp'
    global BLOCK
    BLOCK = a.block
    inc = includes(a.opengp5)
    elf = out / 'rig_probe.elf'
    run('arm-none-eabi-gcc', *build.ARM, '-O2', '-ffreestanding', '-fno-math-errno', '-nostdlib', '-nostartfiles',
        '-ffunction-sections', '-fdata-sections', *inc, f'-Wl,-T,{HERE / "rig_probe.ld"}', '-Wl,--gc-sections',
        '-Wl,-u,probe_init,-u,probe_command,-u,probe_block', HERE / 'rig_probe.c', plat / 'gp5_math.c', hot, *build.TRIG_LINK, '-lgcc', '-o', elf)
    sizes = dict((n, int(s, 16)) for n, s in __import__('re').findall(r'^\s*\d+\s+(\.\S+)\s+([0-9a-f]+)', run('arm-none-eabi-objdump', '-h', elf), __import__('re').M))
    m4, host = M4(elf), host_probe(a.opengp5, out)
    x = np.fromfile(pack / 'di-44k1.f32', np.float32)[:int(a.seconds * 44100) // BLOCK * BLOCK]
    signal = np.clip(np.round(x.astype(np.float64) / (1.26 / 0.8706) * 2 ** 31), -2 ** 31, 2 ** 31 - 1).astype(np.int32)
    defaults = lambda i: [v for _, v in models[i]['knobs']] + [0] * (KNOBS - len(models[i]['knobs'])) if i is not None else [0] * KNOBS
    result = dict(ram=dict(text=sizes.get('.text'), vars=sizes.get('.data', 0) + sizes.get('.bss', 0),
                           large=sizes.get('.large'), code_ram=sizes.get('.code_ram')), patches=[], models=[])
    measured = json.loads((out / 'measured.json').read_text()) if (out / 'measured.json').exists() else {}
    runs = [('patch', p['name'], p) for p in manifest['patches'] if not a.only or p['name'] in a.only.split(',')]
    level = {p['name']: p['level'] for p in manifest['patches']}
    runs += [('model', m['name'], dict(models=[m['name']])) for m in models if not a.only or m['name'] in a.only.split(',')] if not (a.patches or a.test_signal) else []
    for what, name, run_ in runs:
        names, on, order = run_['models'], None, run_.get('order')
        slots = [None] * len(KINDS)
        for n in names:
            slots[KINDS.index(models[index[n]]['kind'])] = index[n]
        knobs = [defaults(i) for i in slots]
        if run_.get('slots'):                              # the patch's own knobs, on/off and order (artist rigs)
            slots = [s and s[0] for s in run_['slots']]
            knobs = [s[1] + [0] * (KNOBS - len(s[1])) if s else [0] * KNOBS for s in run_['slots']]
            on = [s[2] if s else 0 for s in run_['slots']]
        frames = patch_frames(pack, models, slots, knobs, on, order)
        if what == 'patch' and a.test_signal:             # the level the pedal plays it at (the rms run measures at unity)
            frames.append(frame(CMD_SET, struct.pack('<HI', 0x306, level[name])))
        sig = np.zeros_like(signal) if a.test_signal else signal
        move = not (a.test_signal or a.steady)
        worst, y_m4, w = play(m4, frames, models, slots, knobs, sig, a.test_signal, move, on)
        _, y_host, _ = play(host, frames, models, slots, knobs, sig, a.test_signal, move, on)
        if a.test_signal:
            y_host.T.astype(np.float32).tofile(out / f'ref-{name.replace(" ", "_")}.f32')
        per_slot = {KINDS[s]: w[ST_SLOT + 2 * s + 1] for s in range(len(KINDS)) if slots[s] is not None}
        row = dict(name=name, models=names, block_worst_slots=worst, slots_worst=per_slot, ready=w[ST_READY],
                   rig_worst_slots=w[ST_TOTAL], null_db=round(null_db(y_host, y_m4), 1),
                   peak_dbfs=round(20 * math.log10(max(np.max(np.abs(y_m4)), 1e-9)), 1),
                   rms_dbfs=round(10 * math.log10(max(np.mean(y_m4 ** 2), 1e-18)), 1), fw_worst_slots=w[ST_FW],
                   block_regions=dict(zip(list(REGIONS) + list(CLASSES), m4.worst_regions)),
                   slot_regions=dict(zip(list(REGIONS) + list(CLASSES), m4.slot_regions)), cold_flash_bytes=m4.cold)
        if what == 'model':
            measured.setdefault('slots', {})[name] = max(per_slot.values())
            measured['block'] = BLOCK
            if models[index[name]].get('file'):
                measured.setdefault('blobs', {})[name] = zlib.crc32((pack / models[index[name]]['file']).read_bytes())
            result['models'].append(row)
        else:
            result['patches'].append(row)
        print(json.dumps(row), flush=True)
    (out / ('rig_emu_test.json' if a.test_signal else 'rig_emu.json')).write_text(json.dumps(result, indent=1))
    if measured:
        (out / 'measured.json').write_text(json.dumps(measured, indent=1))


if __name__ == '__main__':
    main()
