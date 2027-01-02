#!/usr/bin/env python3
"""Writes docs/presets.json, the website's device table, from the app's cost table in plugin/source/ChainSlots.h.

Run it after changing a cost or adding a device; CI fails when the two differ. The types and descriptions are
words, edited in presets.json itself and kept by device name; a new device starts with its slot and its sheet's first sentence.
"""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TABLE = ROOT / "docs/presets.json"
COLLECTIONS = {"amps": "Amps", "pedals_fx": "Pedals", "studio": "Studio"}
ROW = re.compile(r'^    \{(?:"([^"]+)"|(\w+)), (\d+)(?:, (\d+))?(?:, (\d+))?(?:, \d+)?(?:, Start::\w+)?\},', re.M)

header = (ROOT / "plugin/source/ChainSlots.h").read_text()
constants = dict(re.findall(r'(\w+) = "([^"]+)"', header))
lists = dict(re.findall(r"Option (\w+)\[\] = \{\n(.*?)\n\};", header, re.S))
slots = re.findall(r'^    \{"(\w+)", "\w+", \d+, (\w+)\},', header, re.M)
files = {path.stem: path.relative_to(ROOT / "schematics")
         for folder in COLLECTIONS for path in (ROOT / "schematics" / folder).rglob("*.livewdf")}
words = {row["name"]: row for row in json.loads(TABLE.read_text())}


def first_sentence(file):
    text = json.loads((ROOT / "schematics" / file).read_text()).get("description", "")
    return re.split(r"[.:](?: |$)", text)[0] + "." if text else ""


if {name for _, name in slots} != lists.keys():
    raise SystemExit("ChainSlots.h: the slots and the device lists do not match")
devices = {}
for slot, name in slots:
    rows = ROW.findall(lists[name])
    if len(rows) != len(re.findall(r"^\s*\{", lists[name], re.M)):
        raise SystemExit(f"ChainSlots.h: a row in {name} does not read as {{name, full, power, lite, full p99.9, start}}")
    for literal, constant, full, power, lite in rows:
        device = literal or constants[constant]
        file = files[device]
        # A capture several slots offer is one device, of the first slot's kind, as in the app.
        devices.setdefault(device, {
            "file": file.as_posix(), "name": device, "collection": COLLECTIONS[file.parts[0]],
            "type": words.get(device, {}).get("type") or ("EQ" if slot == "eq" else slot.title()),
            "description": words.get(device, {}).get("description") or first_sentence(file),
            "full_us": int(full) + int(power or 0), "lite_us": int(lite or 0) or None})

rows = ",\n".join("  " + json.dumps(row, ensure_ascii=False) for row in devices.values())
TABLE.write_text(f"[\n{rows}\n]\n")
