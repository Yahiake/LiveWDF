#!/usr/bin/env python3
"""Export a smaller GP-50 candidate from an already packed serial BBD delay."""

import argparse
import json
from pathlib import Path
import struct
from typing import NamedTuple

import numpy as np

from pack_mod import BIQUAD, CHIP_SIZE, CHIPS, GAIN, GRID, HEAD, KNOBS, LFO_KNOBS, LFO_SIZE, NL, VERSION

HEADER = struct.Struct('<4I')
STEP = struct.Struct('<5I')
CHIP_ROUTE = struct.Struct('<4I')
TABLE = CHIP_ROUTE.size
TABLE_END = TABLE + 4 * NL
TAPS = TABLE_END + 8
CLOCK = TAPS + 12
LOSS = CLOCK + 8
UNIT = LOSS + 4


class Step(NamedTuple):
    source: int
    target: int
    chip: int
    add: int
    layers: list


def read_steps(data):
    at, steps = 0, []
    while at < len(data):
        source, target, chip, add, count = STEP.unpack_from(data, at)
        at += STEP.size
        layers = []
        for _ in range(count):
            words = struct.unpack_from('<I', data, at)[0] >> 16
            end = at + 4 * (1 + words)
            layers.append(data[at:end])
            at = end
        steps.append(Step(source, target, chip, add, layers))
    if at != len(data):
        raise ValueError('incomplete BBD step')
    return steps


def transfer(chip, v):
    lo, scale = struct.unpack_from('<2f', chip, TABLE_END)
    unit = struct.unpack_from('<f', chip, UNIT)[0]
    table = np.frombuffer(chip, '<f4', NL, TABLE)
    return np.interp((v - lo) * scale, np.arange(NL), table) * unit


def compact(data):
    magic, version, body_bytes, state = HEADER.unpack_from(data)
    if (magic, version, body_bytes) != (0x444F4D4C, VERSION, len(data) - HEADER.size):
        raise ValueError('expected a GP-50 modulation blob')
    body = data[HEADER.size:]
    kind, signals, graph_output, words, count, knobs, gain_out = HEAD.unpack_from(body)
    chip_at = HEAD.size + 4 * KNOBS + LFO_SIZE
    step_at = chip_at + CHIPS * CHIP_SIZE
    if kind != 0 or not 2 <= count <= CHIPS or len(body) != step_at + 4 * words:
        raise ValueError('expected a BBD graph with at least two chips')
    chips = [body[chip_at + i * CHIP_SIZE:chip_at + (i + 1) * CHIP_SIZE] for i in range(count)]
    routes = [CHIP_ROUTE.unpack_from(chip) for chip in chips]
    cells = sum(route[0] for route in routes)
    if (state != 2 * cells
            or any(route[1] != sum(earlier[0] for earlier in routes[:i]) for i, route in enumerate(routes))
            or any(c[CLOCK:LOSS] != chips[0][CLOCK:LOSS] or struct.unpack_from('<I', c, UNIT + 36)[0] for c in chips)):
        raise ValueError('expected clocked chips sharing a clock in one contiguous arena')
    steps = read_steps(body[step_at:])
    chip_steps = [i for i, step in enumerate(steps) if step.chip < CHIPS]
    if len(chip_steps) != count or [steps[i].chip for i in chip_steps] != list(range(count)) or chip_steps[-1] != len(steps) - 1:
        raise ValueError('expected a serial chip chain at the end of the graph')

    lo, scale = struct.unpack_from('<2f', chips[0], TABLE_END)
    curve = transfer(chips[0], lo + np.arange(NL) / scale)
    filters = []
    for i, (start, end) in enumerate(zip(chip_steps, chip_steps[1:]), 1):
        link = steps[start + 1:end]
        if (len(link) != 2 or any(s.add for s in link) or
                (link[0].source, link[0].target) != (routes[i - 1][3], link[1].source) or link[1].target != routes[i][2] or
                [[b[0] for b in s.layers] for s in link] != [[BIQUAD, GAIN], [GAIN]]):
            raise ValueError('expected a serial interstage filter and fixed bias')
        gain, offset = struct.unpack_from('<2f', link[0].layers[1], 4)
        scale_next, bias = struct.unpack_from('<2f', link[1].layers[0], 4)
        if scale_next != 1.0 or any(s.source == link[0].source for s in steps[:chip_steps[0]]):
            raise ValueError('expected a series path with no interstage taps')
        curve = transfer(chips[i], gain * curve + (offset + bias))
        filters.append(link[0].layers[0])

    # Match the cascade's DC gain and first two moments with the player's three transfer taps.
    taps = np.ones(1)
    for chip in chips:
        taps = np.convolve(taps, struct.unpack_from('<3f', chip, TAPS))
    taps /= taps.sum()
    position = np.arange(len(taps))
    mean, second = float(taps @ position), float(taps @ (position ** 2))
    t2 = (second - mean) / 2
    t1 = mean - 2 * t2

    merged = bytearray(chips[0])
    output = routes[-1][3]
    CHIP_ROUTE.pack_into(merged, 0, cells, 0, routes[0][2], output)
    unit = np.max(np.abs(curve)) / 32000
    if not np.isfinite(unit) or unit <= 0:
        raise ValueError('invalid combined chip transfer')
    struct.pack_into(f'<{NL}f', merged, TABLE, *(curve / unit))
    struct.pack_into('<3f', merged, TAPS, 1 - t1 - t2, t1, t2)
    struct.pack_into('<f', merged, LOSS, sum(struct.unpack_from('<f', c, LOSS)[0] for c in chips))
    struct.pack_into('<f', merged, UNIT, unit)

    # Move the linear interstage filters together to the wet side.
    steps = steps[:chip_steps[0] + 1]
    consumer = next((i for i, s in enumerate(steps) if s.source == output), None)
    if consumer is None:
        raise ValueError('the chain output must feed the wet path')
    steps.insert(consumer, Step(output, output, 0xFFFFFFFF, 0, filters))
    packed = b''.join(STEP.pack(*s[:4], len(s.layers)) + b''.join(s.layers) for s in steps)
    prefix = bytearray(body[:chip_at])
    HEAD.pack_into(prefix, 0, kind, signals, graph_output, len(packed) // 4, 1, knobs, gain_out)
    encoded = prefix + merged + bytes((CHIPS - 1) * CHIP_SIZE) + packed
    return HEADER.pack(magic, version, len(encoded), state) + encoded


def limit_delay_start(data, knob, minimum):
    """Below the first fitted clock point, hold the new minimum clock setting."""
    blob = bytearray(data)
    lfo = HEADER.size + HEAD.size + 4 * KNOBS
    indices = struct.unpack_from(f'<{LFO_KNOBS}I', blob, lfo)
    count, shape = struct.unpack_from('<2I', blob, lfo + 4 * LFO_KNOBS)
    if knob not in indices[:count] or indices.index(knob) == shape:
        raise ValueError('the delay knob must control the clock and have a fixed waveform')
    column = indices.index(knob) * GRID
    grid = lfo + 4 * (LFO_KNOBS + 3)
    at = grid + 4 * column
    lo, hi = struct.unpack_from('<2f', blob, at)
    if not lo < minimum < hi:
        raise ValueError('the delay minimum must be in the first clock grid interval')
    fraction = (minimum - lo) / (hi - lo)
    width = LFO_KNOBS * GRID
    sets = grid + 4 * width
    for setting in range(2):
        for control in range(3):
            offset = sets + 4 * (setting * (3 * width + 3) + control * width + column)
            a, b = struct.unpack_from('<2f', blob, offset)
            struct.pack_into('<f', blob, offset, a + fraction * (b - a))
    struct.pack_into('<f', blob, at, minimum)
    return bytes(blob)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source_pack', type=Path)
    parser.add_argument('model', help='model source id in the pack manifest')
    parser.add_argument('out', type=Path)
    parser.add_argument('--minimum-delay-byte', type=int, default=0,
                        help='hold the delay clock at this control byte below the tested range')
    args = parser.parse_args()
    if args.source_pack.resolve() == args.out.resolve():
        parser.error('write the candidate to a separate pack')
    entries = json.loads((args.source_pack / 'manifest.json').read_text())['models']
    model = next((row for row in entries if row['source'] == args.model), None)
    if model is None or model['kind'] != 'Delay':
        parser.error('choose an analog delay from the source pack')
    try:
        blob = compact((args.source_pack / model['file']).read_bytes())
        if args.minimum_delay_byte:
            knob = next((i for i, (name, _) in enumerate(model['knobs']) if name.casefold() == 'delay'), None)
            blob = limit_delay_start(blob, knob, args.minimum_delay_byte / 255.0)
    except (ValueError, struct.error) as error:
        parser.error(str(error))
    row = {key: model[key] for key in ('name', 'kind', 'source', 'file', 'knobs')}
    row.update(bytes=len(blob), state=HEADER.unpack_from(blob)[3])
    dest = args.out / row['file']
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(blob)
    (args.out / 'manifest.json').write_text(json.dumps({'models': [row]}, indent=2) + '\n')


if __name__ == '__main__':
    main()
