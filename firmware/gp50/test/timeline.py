#!/usr/bin/env python3
"""The GP-50 block timeline of both processors and the link: does a patch play with 0 late blocks with this split?

  timeline.py calibrate EMU_DIR       cycles per instruction per processor and code region, fitted to the pedal's own
                                      marks on disk (e8e, session 32) against the emulators' instructions; residuals
  timeline.py fit EMU_DIR PATCH [--ctl KIND,..] [--block B]   one patch and split: deadlines, slack, worst block
  timeline.py sweep EMU_DIR [--block B]                       every pack patch's best single control-CPU run

EMU_DIR is a rig_emu.py OUT_DIR: measured.json (DSP slots per model, rig_emu.py; "ctl" per model, rig_emu.py --ctl),
pack/manifest.json, and for calibrate dsp/rig_emu.json (rig_emu.py on the recorded patches and their models alone).
Timing from an instruction-set simulator by per-region cycles per instruction fitted against hardware counters (as
cycle-approximate ISS calibration, Franke 2008, and source-level timing annotation with memory costs, Schnerr 2008).

One block, DSP cycles from its start (lean firmware.h): the platform part and fw_link_early, the slots before the run
(pre), then the exchange starts and takes the wire time W; fw_process waits for the run's answer to the block before
(its words arrive W_ans into the exchange), plays the slots after the run (post) and its own part, then waits for the
exchange's end. Late when that end passes the block. The control CPU's link interrupt (on_block) runs the run's
devices and the delay + hall between an exchange's end and the next one's start, beside its worst interrupt hold."""
import argparse, json, sys
from pathlib import Path
import numpy as np
from scipy.optimize import nnls

KINDS = ['Gate', 'Wah', 'Comp', 'Drive', 'Dist', 'Amp', 'Mod', 'EQ', 'Power', 'Cab', 'Delay', 'Reverb']
DELAY, HALL = 3, 4
DSP_HZ, CTL_HZ, FS = 191.9e6, 288e6, 44100     # main.c's 7E 14 load words
LINK_BYTE = 111                                 # DSP cycles a link byte at SPI-1 divider 7 (pack_models.py)
CTL_HOLD = 60e-6 * CTL_HZ
EVENT_HOLD = 26600                              # DSP: a command frame's hold of the audio poll (session 16's poll gap)
PER_BLOCK = 8300                                # DSP fixed cycles a block whatever its size (session 28's 48/32 fit)                       # ctl-bench-2: "an interrupt waited at most 60 us"
PEDAL = Path.home() / 'Documents/livewdf-power-profile-data/gp50-rig-2026-12-08/session-32-raw'


def wire(block, words=None):
    """DSP cycles of an exchange (pack_models.py overflow()), or of its first `words` words"""
    return (36 + 4 * ((2 * block + 9) // 8 * 8 + block if words is None else words)) * LINK_BYTE


EXTRA = ('div', 'mem', 'branch', 'fmac', 'flash')


def mix(row):
    """a model's slot work as shares of its instructions: 1, then per EXTRA (rig_emu.py's model-alone slot_regions)"""
    r = row['slot_regions']
    tot = sum(r[k] for k in ('flash', 'code_ram', 'vars')) or 1
    return [1.0] + [r.get(k, 0) / tot for k in EXTRA]


def pedal_rows():
    """per patch: the e8e marks of its first load (per-slot worst, rig/busy/fw worst, control handler and DSP block last)"""
    rows = {}
    for f in sorted(PEDAL.glob('e8e-*.json')):
        for r in json.loads(f.read_text())['rows']:
            if r['step'][0] == 'p' and r['patch'] not in rows:
                rows[r['patch']] = dict(slots={k: v[1] for k, v in r['slots'].items() if v[1] > 100}, rig=r['rig'], busy=r['busy'],
                                        fw=r['fw'], ctl_last=r['load'][1], dsp_last=r['load'][8])
    return rows


def calibrate(emu):
    m = json.loads((emu / 'measured.json').read_text())
    man = json.loads((emu / 'pack/manifest.json').read_text())
    res = json.loads((emu / 'dsp/rig_emu.json').read_text())
    alone = {r['models'][0]: r for r in res['models']}
    runs = {r['name']: r for r in res['patches']}
    pts, fixed, ctl = [], [], []
    for p, ped in pedal_rows().items():
        patch, er = man['patches'][p], runs[man['patches'][p]['name']]
        on_ctl = {KINDS[s] for s in range(12) if patch['ctl'] >> s & 1}
        names = {KINDS[s]: man['models'][x[0]]['name'] for s, x in enumerate(patch['slots']) if x}
        for kind, cyc in ped['slots'].items():
            if kind in er['slots_worst'] and kind not in on_ctl:
                pts.append((p, kind, names[kind], er['slots_worst'][kind], mix(alone[names[kind]]), cyc))
        rig = sum(v for k, v in er['slots_worst'].items() if k not in on_ctl)
        run = [names[k] for k in KINDS if k in on_ctl and k in names and patch['slots'][KINDS.index(k)][2]]
        fixed.append((p, patch['name'], rig, er, ped, bool(on_ctl)))
        ctl.append((p, patch['name'], sum(m['ctl'][n][0] for n in run), ped['ctl_last'], run))
    # DSP slots: cycles = instructions + extra cycles per divide/root, load/store, branch, fused MAC and flash instruction,
    # non-negative least squares (one cycle an instruction otherwise, the M4's)
    a = np.array([[i * f for f in fr[1:]] for _, _, _, i, fr, _ in pts])
    y = np.array([c - i for _, _, _, i, _, c in pts], float)
    extra = nnls(a, y)[0]
    slot_cpi = float(sum(c for *_, c in pts) / sum(i for _, _, _, i, _, _ in pts))
    group = lambda kind: kind if kind in ('Power', 'Cab') else 'Mod' if kind in ('Comp', 'Mod') else 'Lite'
    kind_cpi = {g: round(sum(c for _, k, _, _, _, c in pts if group(k) == g) / sum(i for _, k, _, i, _, _ in pts if group(k) == g), 4)
                for g in {group(k) for _, k, *_ in pts}}
    # DSP fixed part: fw_process outside the slots and the platform outside fw_process, from the patches without a run
    plain = [(n, rig, er, ped) for _, n, rig, er, ped, r in fixed if not r]
    f_fw = float(np.mean([ped['fw'] - sum(v * kind_cpi.get(group(k), slot_cpi) for k, v in er['slots_worst'].items()) for _, _, er, ped in plain]))
    f_out = float(np.mean([ped['busy'] - ped['fw'] for *_, ped in plain]))
    fixed_insns = float(np.mean([er['fw_worst_slots'] - er['rig_worst_slots'] for _, _, er, _ in plain]))
    # control CPU: on_block = the delay + hall and copies (patches without a run) + cpi x the run's instructions
    base = float(np.mean([c for _, _, i, c, _ in ctl if not i]))
    xs = np.array([i for _, _, i, c, _ in ctl if i], float)
    ctl_cpi = float(np.dot(xs, [c - base for _, _, i, c, _ in ctl if i]) / np.dot(xs, xs)) if len(xs) else 2.4
    cal = dict(dsp_slot_cpi=round(slot_cpi, 4), dsp_extra=dict(zip(EXTRA, np.round(extra, 3).tolist())), dsp_kind_cpi=kind_cpi, dsp_fw_fixed=round(f_fw), dsp_platform=round(f_out),
               dsp_fixed_cpi=round(f_fw / fixed_insns, 3), ctl_cpi=round(ctl_cpi, 4), ctl_base=round(base),
               ctl_wet_cpi=round(base / m['ctl_wet'][0], 3) if m.get('ctl_wet') else None)
    if (emu / 'dsp16/rig_emu.json').exists():           # a slot's instructions at 16 over its 32's (per-block work)
        r16 = {r['models'][0]: max(r['slots_worst'].values()) for r in json.loads((emu / 'dsp16/rig_emu.json').read_text())['models']}
        same = emu / 'dsp/rig_emu_knob.json'           # both with the knob move, as rig_emu.py --block 16 ran
        base = {r['models'][0]: r for r in json.loads(same.read_text())['models']} if same.exists() else alone
        cal['ratio16'] = {n: round(r16[n] / max(r['slots_worst'].values()), 4) for n, r in base.items() if n in r16 and max(r['slots_worst'].values())}
        cal['ratio16_median'] = float(np.median(list(cal['ratio16'].values())))
    cal['dsp_model_cpi'] = {n: round(float(1 + np.dot(mix(r)[1:], extra)), 4) for n, r in alone.items()}
    m['calibration'] = cal
    (emu / 'measured.json').write_text(json.dumps(m, indent=1))
    print(json.dumps(cal))
    print('DSP slot, worst per 32: emulator instructions, predicted vs pedal cycles')
    for p, kind, name, i, fr, c in pts:
        q, g = i * (1 + np.dot(fr[1:], extra)), i * kind_cpi[group(kind)]
        print(f'  P{p:<3} {kind:6} {name[:20]:20} {i:6} one {100 * (slot_cpi * i / c - 1):+5.1f} %  classes {100 * (q / c - 1):+5.1f} %  '
              f'kind {g:6.0f} {100 * (g / c - 1):+5.1f} %  pedal {c}')
    print('DSP whole block (no run): fw and busy predicted vs pedal; block last vs predicted end')
    for p, n, rig, er, ped, r in fixed:
        if not r:
            fw = sum(v * kind_cpi.get(group(k), slot_cpi) for k, v in er['slots_worst'].items()) + f_fw
            print(f'  P{p:<3} {n[:16]:16} fw {fw:7.0f} {ped["fw"]:6}  busy {fw + f_out:7.0f} {ped["busy"]:6}  last {ped["dsp_last"]:6}')
    print('control CPU on_block last: run instructions, predicted vs pedal cycles')
    for p, n, i, c, run in ctl:
        print(f'  P{p:<3} {n[:16]:16} {i:6} {base + ctl_cpi * i:8.0f} {c:7}  {", ".join(run)}')
    for p, n, rig, er, ped, r in fixed:
        if r:
            t = timeline(m, man, man['patches'][p], man['patches'][p]['ctl'], 32)
            print(f'  P{p:<3} {n[:16]:16} timeline block end {t["dsp_end"]:7.0f} vs pedal last {ped["dsp_last"]}, fw {t["fw"]:7.0f} vs {ped["fw"]}')


def cost(m, name, where):
    """worst and knob-move instructions per 32-sample block of a model on 'dsp' or 'ctl'"""
    if where == 'ctl':
        return m['ctl'].get(name, [m['slots'].get(name, 0)] * 2)
    return [m['slots'].get(name, 0)] * 2


def timeline(m, man, patch, ctl, block):
    """the block of a patch with the slots in mask ctl on the control CPU: times and slack per deadline"""
    cal = m['calibration']
    def k(n):                                       # instructions at this block over 32's: a + b x block through 16 and 32
        r = cal.get('ratio16', {}).get(n, cal.get('ratio16_median', 0.5))
        return r + (1 - r) * (block - 16) / 16
    share = PER_BLOCK / (cal['dsp_platform'] + cal['dsp_fw_fixed'])
    fixed = lambda f: f * (share + (1 - share) * block / 32)
    t_dsp, t_ctl = DSP_HZ * block / FS, CTL_HZ * block / FS
    order = patch['order']
    live = [s for s in order if patch['slots'][s] and patch['slots'][s][2] and man['models'][patch['slots'][s][0]]['engine'] not in (DELAY, HALL)]
    name = lambda s: man['models'][patch['slots'][s][0]]['name']
    kind = lambda s: man['models'][patch['slots'][s][0]]['kind']
    grp = lambda s: kind(s) if kind(s) in ('Power', 'Cab') else 'Mod' if kind(s) in ('Comp', 'Mod') else 'Lite'
    dsp = lambda s: cal['dsp_kind_cpi'].get(grp(s), cal['dsp_slot_cpi']) * cost(m, name(s), 'dsp')[0] * k(name(s))
    run = [s for s in live if ctl >> s & 1]
    at = order.index(run[0]) if run else -1
    pre = sum(dsp(s) for s in live if s not in run and order.index(s) < at)
    post = sum(dsp(s) for s in live if s not in run and order.index(s) > at)
    w = wire(block)
    t_x = fixed(cal['dsp_platform']) + pre          # the exchange starts after the platform part and the slots before
    fw_end = t_x + (wire(block, block + 1) if run else 0) + post + fixed(cal['dsp_fw_fixed'])
    end = max(fw_end, t_x + w)
    c = [[x * k(name(s)) for x in cost(m, name(s), 'ctl')] for s in run]
    work = cal['ctl_base'] * block / 32 + cal['ctl_cpi'] * (sum(x for x, _ in c) + max([kk - x for x, kk in c], default=0))
    window = t_ctl - w * CTL_HZ / DSP_HZ
    return dict(dsp_end=end, dsp_slack=t_dsp - end - EVENT_HOLD, exchange_end=t_x + w, exchange_slack=t_dsp - t_x - w, fw=fw_end - t_x,
                ctl_work=work + CTL_HOLD, ctl_slack=window - work - CTL_HOLD, fits=end + EVENT_HOLD <= t_dsp and work + CTL_HOLD <= window)


def best_split(m, man, patch, block):
    """no run if it fits, else the single run in signal order (any kinds) with the most slack left on both processors"""
    order, best = patch['order'], None
    for i in range(len(order)):
        for j in range(i, len(order)):
            mask = sum(1 << s for s in order[i:j + 1] if patch['slots'][s])
            if not mask:
                continue
            t = timeline(m, man, patch, mask, block)
            if t['fits'] and (best is None or min(t['dsp_slack'], t['ctl_slack'] * DSP_HZ / CTL_HZ) > best[0]):
                best = (min(t['dsp_slack'], t['ctl_slack'] * DSP_HZ / CTL_HZ), mask, t)
    plain = timeline(m, man, patch, 0, block)
    return (0, plain) if plain['fits'] else (best[1], best[2]) if best else (None, plain)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=('calibrate', 'fit', 'sweep'))
    ap.add_argument('emu', type=Path)
    ap.add_argument('patch', nargs='?')
    ap.add_argument('--ctl', help='kinds on the control CPU, comma-separated (fit)')
    ap.add_argument('--block', type=int, default=32)
    a = ap.parse_args()
    if a.what == 'calibrate':
        return calibrate(a.emu)
    m = json.loads((a.emu / 'measured.json').read_text())
    man = json.loads((a.emu / 'pack/manifest.json').read_text())
    if a.what == 'fit':
        patch = next(p for p in man['patches'] if p['name'] == a.patch)
        mask = sum(1 << KINDS.index(k) for k in a.ctl.split(',')) if a.ctl else patch['ctl']
        print(json.dumps({k: round(v) if isinstance(v, float) else v for k, v in timeline(m, man, patch, mask, a.block).items()}))
        return
    fit = 0
    for p in man['patches']:
        mask, t = best_split(m, man, p, a.block)
        fit += mask is not None
        on = ','.join(KINDS[s] for s in range(12) if mask and mask >> s & 1)
        print(f'{p["name"][:16]:16} {"fits" if mask is not None else "LATE":4} ctl [{on}] dsp slack {t["dsp_slack"]:7.0f} '
              f'ctl slack {t["ctl_slack"]:7.0f} end {t["dsp_end"]:7.0f}')
    print(f'{fit} of {len(man["patches"])} patches fit at block {a.block}')


if __name__ == '__main__':
    sys.exit(main())
