#!/usr/bin/env python3
"""Replace a GP-50 modulation collection's analog delays with reduced-rate BBD lines."""

import argparse
import json
import math
from pathlib import Path
import re
import shutil
import struct

import numpy as np

from pack_mod import (BIQUAD, CHIP_SIZE, COMPANDER, FS, GRID, HEAD, KNOBS, LFO_KNOBS, LFO_SIZE, SHAPE, VERSION,
                      balanced, layer_words, response)
from pack_serial_bbd import CHIP_ROUTE, CLOCK, HEADER, compact
from reduce_mod import build, parse, sos_of

COMPACT_VERSION = 3


def reduce_sections(data):
    header, front, steps = parse(data)
    freq = 2 * np.pi * np.geomspace(30, 12000, 256) / FS
    for _, items in steps:
        reduced = []
        at = 0
        while at < len(items):
            if items[at][0] != BIQUAD:
                layer = items[at]
                if layer[0] == COMPANDER:
                    layer = layer[:1] + bytes([layer[1] | 2]) + layer[2:]
                reduced.append(layer)
                at += 1
                continue
            end = at + 1
            while end < len(items) and items[end][0] == BIQUAD:
                end += 1
            sections = items[at:end]
            if len(sections) > 1:
                sos = [sos_of(struct.unpack_from('<6f', layer, 4)) for layer in sections]
                expected = response(sos, freq)
                for count in range(1, len(sections)):
                    trial = balanced(sos, 2 * count)
                    if trial and np.max(np.abs(response(trial, freq) - expected)) <= 0.18 * np.max(np.abs(expected)):
                        sections = [layer_words(None, {'biquad44': section}) for section in trial]
                        break
            reduced.extend(sections)
            at = end
        items[:] = reduced
    return build(header, front, steps)


def max_clock_volts(lfo):
    count, _, switch = struct.unpack_from('<3I', lfo, 4 * LFO_KNOBS)
    sets_at = 4 * (LFO_KNOBS + 3 + GRID * LFO_KNOBS)
    words = 3 * GRID * LFO_KNOBS + 3
    sets = np.frombuffer(lfo, '<f4', 2 * words, sets_at).reshape(2, words)
    shape = np.frombuffer(lfo, '<f4', GRID * SHAPE, sets_at + 8 * words)
    shape_peak = np.max(np.abs(shape))
    limits = []
    for row in sets[:2 if switch < count else 1]:
        mean, swing, _ = row[:-3].reshape(3, LFO_KNOBS, GRID)[:, :count]
        centres = row[-3] + np.array([mean.min(axis=1).sum(), mean.max(axis=1).sum()])
        excursion = shape_peak * np.max(np.abs(row[-2] + np.array([swing.min(axis=1).sum(), swing.max(axis=1).sum()])))
        limits.extend((centres[0] - excursion, centres[1] + excursion))
    return min(limits), max(limits)


def reduced_line(data, room):
    magic, version, body_size, _ = HEADER.unpack_from(data)
    if (magic, version, body_size) != (0x444F4D4C, VERSION, len(data) - HEADER.size):
        raise ValueError('expected a clocked GP-50 BBD delay')
    if HEAD.unpack_from(data, HEADER.size)[4] > 1:
        data = compact(data)
    blob = bytearray(reduce_sections(data))
    _, _, _, _, chips, _, _ = HEAD.unpack_from(blob, HEADER.size)
    lfo_at = HEADER.size + HEAD.size + 4 * KNOBS
    chip_at = lfo_at + LFO_SIZE
    cells, ring, _, _ = CHIP_ROUTE.unpack_from(blob, chip_at)
    if chips != 1 or ring != 0 or struct.unpack_from('<I', blob, chip_at + CHIP_SIZE - 12)[0]:
        raise ValueError('expected a single clocked line')

    period, slope = struct.unpack_from('<2f', blob, chip_at + CLOCK)
    longest = cells * max(0.09, *(period + slope * volts for volts in max_clock_volts(blob[lfo_at:chip_at])))
    decimation = 1
    while 2 * (history := math.ceil(longest / decimation) + 8) > room - (len(blob) - HEADER.size):
        decimation *= 2
        if decimation > 16:
            raise ValueError('delay exceeds its arena at the slowest supported sample rate')
    struct.pack_into('<3I', blob, chip_at + CHIP_SIZE - 12, history, 0, decimation)
    HEADER.pack_into(blob, 0, magic, COMPACT_VERSION, len(blob) - HEADER.size, 2 * history)
    return blob


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source_pack', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    if args.source_pack.resolve() == args.out.resolve():
        parser.error('write to a separate modulation collection')
    models = json.loads((args.source_pack / 'manifest.json').read_text())['models']
    config = (Path(__file__).resolve().parents[1] / 'ui/lean_models.h').read_text()
    room = sum(int(re.search(rf'#define {name} (\d+)u', config)[1]) for name in ('LEAN_RAM_ARENA', 'LEAN_DELAY_EXTRA'))
    for row in models:
        source, target = args.source_pack / row['file'], args.out / row['file']
        target.parent.mkdir(parents=True, exist_ok=True)
        if row['kind'] == 'Delay':
            encoded = reduced_line(source.read_bytes(), room)
            row.update(bytes=len(encoded), state=HEADER.unpack_from(encoded)[3])
            target.write_bytes(encoded)
        else:
            shutil.copyfile(source, target)
    (args.out / 'manifest.json').write_text(json.dumps({'models': models}, indent=2) + '\n')


if __name__ == '__main__':
    main()
