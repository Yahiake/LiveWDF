#!/usr/bin/env python3
"""Turns LTspice standard.bjt / standard.jft / standard.dio cards into rows for the hand tables
in src/devices/Bjt.h, Jfet.h and Diode.h. Rows go to stdout; what each card loses and which names
already have a hand row go to stderr. Hand rows stay authoritative: a name already in a table is
reported and skipped. The card files are data only, so run it with `python3 -I`.
A row only replaces a part once it is checked against the maker's datasheet points through our laws
(~/Documents/livewdf-datasheets/bordodynov-ltspice/VERIFICATION.md): cards can be far off at the knee.

usage: import_spice_parts.py LIBDIR [NAME ...]   (no names: every card, for the report)
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCALE = {'t': 1e12, 'g': 1e9, 'meg': 1e6, 'k': 1e3, 'mil': 25.4e-6, 'm': 1e-3, 'u': 1e-6,
         'n': 1e-9, 'p': 1e-12, 'f': 1e-15}
META = {'mfg', 'type', 'vceo', 'icrating', 'vpk', 'iave', 'level'}
ALIAS = {'ik': 'ikf', 'va': 'vaf', 'vb': 'var'}
# SPICE defaults for every parameter a row carries.
KINDS = {
    'npn': ('standard.bjt', 'Bjt.h', {'is': 1e-16, 'bf': 100.0, 'br': 1.0, 'nf': 1.0, 'nr': 1.0,
                                      'vaf': 0.0, 'var': 0.0, 'ise': 0.0, 'ne': 1.5, 'ikf': 0.0}),
    'njf': ('standard.jft', 'Jfet.h', {'beta': 1e-4, 'vto': -2.0, 'lambda': 0.0, 'rd': 0.0,
                                       'rs': 0.0, 'cgs': 0.0, 'cgd': 0.0}),
    'd': ('standard.dio', 'Diode.h', {'is': 1e-14, 'n': 1.0, 'rs': 0.0, 'bv': 0.0, 'ibv': 1e-3}),
}
KINDS['pnp'], KINDS['pjf'] = KINDS['npn'], KINDS['njf']
SERIES_R = {'rb', 'rbm', 'rc', 're'}


def number(text):
    m = re.fullmatch(r'([-+]?(?:\d+\.?\d*|\.\d+)(?:e[-+]?\d+)?)(meg|mil|[tgkmunpf])?(\d*)[a-z]*', text.lower())
    if not m:
        raise ValueError(text)
    mantissa = m.group(1) + ('.' + m.group(3) if m.group(3) and '.' not in m.group(1) else m.group(3))
    return float(mantissa) * SCALE.get(m.group(2), 1.0)


def cards(path):
    text = re.sub(r'\n\s*\+', ' ', path.read_text(encoding='latin-1'))
    for line in text.splitlines():
        m = re.match(r'\s*\.model\s+(\S+)\s+(npn|pnp|njf|pjf|d)\b\s*\(?(.*?)\)?\s*(?:;.*)?$', line, re.I)
        if m:
            pairs = re.findall(r'(\w+)\s*=\s*(\{[^}]*\}|[^\s,()]+)', m.group(3))
            yield m.group(1), m.group(2).lower(), {ALIAS.get(k.lower(), k.lower()): v for k, v in pairs}


def hand_names(header):
    return {n.upper() for n in re.findall(r'^\s*\{"([^"]+)",', (ROOT / 'src/devices' / header).read_text(), re.M)}


def fmt(v):
    return repr(float(f'{v:.10g}'))


def row(name, kind, p):
    if kind in ('npn', 'pnp'):
        if not (0 < p['is'] and 0 < p['bf'] and 0 < p['br'] and (p['ikf'] == 0 or p['ikf'] > 4 * p['is'])):
            raise ValueError('core outside the law')
        out = f"makeEM({fmt(p['is'])}, {fmt(p['bf'])}, {fmt(p['br'])}, {fmt(p['nf'])}, {fmt(p['nr'])}" \
              + (', true)' if kind == 'pnp' else ')')
        if p['vaf'] or p['var'] or p['ise']:
            var = f", {fmt(p['var'])}" if p['var'] else ''
            out = f"withLowCurrentCorrections({out}, {fmt(p['vaf'])}, {fmt(p['ise'])}, {fmt(p['ne'])}{var})"
        if p['ikf']:
            out = f"withForwardRolloff({out}, {fmt(p['ikf'])})"
        return f'    {{"{name}", {out}}},'
    if kind in ('njf', 'pjf'):
        if not (p['beta'] > 0 and p['vto'] < 0):
            raise ValueError('needs Beta > 0 and Vto < 0')
        args = ', '.join(fmt(p[k]) for k in ('beta', 'vto', 'lambda', 'rd', 'rs', 'cgs', 'cgd'))
        return f'    {{"{name}", JfetModel::fromSpice({args}' + (', 0.0, 1.0e9, true)},' if kind == 'pjf' else ')},')
    if not p['is'] > 0:
        raise ValueError('needs Is > 0')
    # No card carries a shunt, so Rp 0 keeps the plain law the card describes.
    return f'    {{"{name}", {fmt(p["is"])}, {fmt(p["n"])}, {fmt(p["rs"])}, 0.0, {fmt(p["bv"])}, {fmt(p["ibv"])}}},'


def main():
    lib, wanted = Path(sys.argv[1]), [n.upper() for n in sys.argv[2:]]
    rows, found = {}, set()
    for file, header in sorted({(f, h) for f, h, _ in KINDS.values()}):
        taken = hand_names(header)
        for name, kind, given in cards(lib / file):
            if wanted and name.upper() not in wanted:
                continue
            found.add(name.upper())
            if name.upper() in taken:
                print(f'{name}: already a hand row in {header}, skipped', file=sys.stderr)
                continue
            defaults = KINDS[kind][2]
            try:
                p = {k: number(given[k]) if k in given else v for k, v in defaults.items()}
                rows.setdefault(header, []).append(row(name, kind, p))
            except ValueError as e:
                print(f'{name}: not imported ({e})', file=sys.stderr)
                continue
            dropped = sorted(k for k in given if k not in defaults and k not in META)
            series = [f'{k}={number(given[k]):g}' for k in dropped if k in SERIES_R and number(given[k]) > 0]
            if dropped:
                print(f'{name}: drops {" ".join(dropped)}' + (f'; series R {" ".join(series)}' if series else ''),
                      file=sys.stderr)
    for name in sorted(set(wanted) - found):
        print(f'{name}: no card in the library', file=sys.stderr)
    for header, lines in rows.items():
        print(f'// {header}: generated by tools/import_spice_parts.py from LTspice standard.* (Bordodynov set, 2023)')
        print('\n'.join(lines))


if __name__ == '__main__':
    main()
