#!/usr/bin/env python3
"""Pack the Mu-Tron III into the GP-50's input-envelope filter player."""
import argparse
import json
import math
from pathlib import Path
import struct

from pack_mod import CHIP_SIZE, CHIPS, FIT, FS, HEAD, KNOBS, LFO_SIZE, TREE, taper

PROFILE = 'musitronics-mu-tron-iii'
DOC = TREE / 'schematics/pedals_fx/Musitronics Mu-Tron III.livewdf'
# The precision rectifier's positive/negative gains, offset, maximum, attack, release and secondary mix.
# Identified from the Full C9 trace at 48 kHz on a stepped multitone over Gain in both Drive modes.
RECTIFIER = ((47.1506851, 51.9586241, .406592814, 6.34671236, .00553162414, .000637599073, .209541159),
             (67.2060442, 136.515803, .347973659, 6.29509201, .0111892676, .000504279838, .320957491))
LAW = 17


def pack(document):
    parts = {p['id']: p for p in document['components']}
    def val(part, key='value'):
        return parts[part]['values'][key]
    def pos(part, position):
        return taper(position, parts[part]['properties']['taper'], val(part, 'taperMid'))
    in_scale = val('IN1', 'referenceMillivoltsRms') / 89.01946957
    front, source = val('R4'), val('R1') + val('IN1', 'externalDefaultOhms')
    grid = [i / (LAW - 1) for i in range(LAW)]
    gain = [in_scale * front / (source + val('VR1', 'totalR') * (1 - pos('VR1', x))) for x in grid]
    peak = [2 * val('R5') / (val('R9') + val('R5') + val('VR2', 'maxR') * pos('VR2', x)) for x in grid]
    caps = (val('C5'), val('C5') + val('C4'))
    ranges = [1 / (2 * FS * c) for c in caps]
    ldr = parts['LDR1']['values']
    dark = 1 / ldr['darkOhms'] + 1 / val('R10')
    span = (1 / ldr['brightOhms'] - 1 / ldr['darkOhms']) / ldr['referenceVolts']
    mix = [-math.expm1(-1 / (FS * ldr[k])) for k in ('attackSeconds', 'releaseSeconds')]
    detector = [x for row in RECTIFIER for x in (*row[:4], *(1 - (1 - a) ** (FIT / FS) for a in row[4:]))]
    # Full's LED driver caps the light at 5.19 V. Down inverts the detector about 7.2 V before this cap.
    panel = [0., 7.2, 1., -1., 5.192, 1 / (front * val('C1') * FS * in_scale), 6.95, .99944 / val('OUT1', 'fullScaleVolts')]
    values = gain + peak + ranges + [dark, span, *mix] + detector + panel + [0.] * 6
    knobs = [('Gain', val('VR1', 'pos')), ('Peak', val('VR2', 'pos')), ('Low Range', 1.),
             ('Mode', .5), ('Filter On', 1.), ('Down Drive', 0.)]
    body = HEAD.pack(3, 0, 0, len(values), 0, len(knobs), 1.)
    body += struct.pack(f'<{KNOBS}f', *[p for _, p in knobs], *[0.] * (KNOBS - len(knobs)))
    body += bytes(LFO_SIZE + CHIPS * CHIP_SIZE) + struct.pack(f'<{len(values)}f', *values)
    return struct.pack('<4I', 0x444F4D4C, 4, len(body), 0) + body, knobs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    a = ap.parse_args()
    blob, knobs = pack(json.loads(DOC.read_text()))
    (a.out / 'blobs').mkdir(parents=True, exist_ok=True)
    file = f'blobs/{PROFILE}.mod'
    (a.out / file).write_bytes(blob)
    model = dict(name='Mu-Tron III', kind='Wah', source=PROFILE, file=file,
                 bytes=len(blob), state=0, knobs=[(n, round(255 * p)) for n, p in knobs])
    (a.out / 'manifest.json').write_text(json.dumps({'models': [model]}, indent=2) + '\n')


if __name__ == '__main__':
    main()
