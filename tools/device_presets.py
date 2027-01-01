#!/usr/bin/env python3
"""Write a host's presets of one device into its sheet: device_presets.py <sheet.livewdf> [catalogue.json] <bank.json>

The catalogue says what each host parameter is on the device: pot number, switch label, and its scale in the host's
units. The bank's `presets` each have a `name` and a `plugin.state`, the values by host parameter id. A control the
bank leaves out is written as the sheet draws it, so a preset always sounds the same. A bank without a catalogue has
the `knobs`, 0 to 10, and `switches` by label already.
"""
import json, re, sys

sheet_path, *catalogue_path, bank_path = sys.argv[1:]
text = open(sheet_path, encoding="utf-8").read()
sheet = json.loads(text)


def drawn(types, order):
    """Label to first part, in the order the plugin numbers them."""
    parts = {}
    for part in sheet["components"]:
        if part["type"] in types and part["properties"].get("internal") != "true":
            parts.setdefault(part["properties"].get("label") or part["id"], part)
    first = [label for label in sheet.get("layout", {}).get(order, []) if label in parts]
    return {label: parts[label] for label in first + [label for label in parts if label not in first]}


def position(part):
    at, stops = part["values"].get("pos", 0.5), [float(s) for s in part["properties"].get("stops", "").split("|") if s]
    return at if len(stops) < 2 else min(range(len(stops)), key=lambda i: abs(stops[i] - at)) / (len(stops) - 1)


def travel(parameter, value):
    """The plugin's 0 to 1 for a value in the host's units."""
    if "plugin_values" in parameter:
        return parameter["plugin_values"][parameter["marks"].index(value)]
    points = sorted((units, at) for at, units in parameter.get(
        "points", [[parameter["plugin_min"], parameter["min"]], [parameter["plugin_max"], parameter["max"]]]))
    (x0, y0), (x1, y1) = next((pair for pair in zip(points, points[1:]) if value <= pair[1][0]), points[-2:])
    return min(1, max(0, y0 + (y1 - y0) * (value - x0) / (x1 - x0)))


pots, switches = drawn(("pot", "varres"), "pots"), drawn(("switch_res",), "switches")
characters = {f"{kind['id']}:{c['id']}": c["parameters"] for path in catalogue_path for kind in json.load(open(path, encoding="utf-8"))["kinds"] for c in kind["characters"]}
lines = []
for preset in json.load(open(bank_path, encoding="utf-8"))["presets"]:
    knobs = {label: round(10 * position(part), 2) for label, part in pots.items()}
    throws = {label: int(part["properties"].get("select", 0)) for label, part in switches.items()}
    for own, given in ((knobs, preset.get("knobs", {})), (throws, preset.get("switches", {}))):
        if unknown := given.keys() - own.keys():
            sys.exit(f"{preset['name']}: no {unknown} on this sheet")
        own.update({label: min(10, max(0, round(value, 2))) if own is knobs else value for label, value in given.items()})
    plugin = preset.get("plugin")
    parameters = {p["id"]: p for p in characters[":".join(plugin["uri"].split(":")[2:])]} if plugin else {}
    for key, value in json.loads(plugin["state"]).items() if plugin else ():
        parameter = parameters.get(key, {})
        if parameter.get("switch") in throws:
            throws[parameter["switch"]] = round(15 * travel(parameter, value))
        elif pot := re.fullmatch(r"(?:Slot \d+ )?Pot (\d+)", parameter.get("symbol", "")):
            knobs[list(pots)[int(pot[1]) - 1]] = round(10 * travel(parameter, value), 2)
        else:
            print(f"{preset['name']}: {key} is no knob or switch of this sheet, left out", file=sys.stderr)
    lines.append("  " + json.dumps({"name": preset["name"], "knobs": knobs, "switches": throws}, ensure_ascii=False))
text = re.sub(r',\n "presets": \[\n.*?\n \]', "", text, flags=re.S)
open(sheet_path, "w", encoding="utf-8").write(text.rstrip()[:-1].rstrip() + ',\n "presets": [\n' + ",\n".join(lines) + "\n ]\n}\n")
