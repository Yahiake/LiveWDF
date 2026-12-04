"""Per device: the Light document cut (removed parts, control pin + resting volts, sense pin) and the fitter's law."""
import json
from pathlib import Path

SCH = Path(__file__).resolve().parent.parent / "sch"
DEV = {}


def knob_groups(doc):
    """Pot label -> member ids and drawn position (members sharing a label move together)."""
    groups = {}
    for p in doc["components"]:
        if p["type"] in ("pot", "varres") and p.get("properties", {}).get("internal") != "true":
            name = p.get("properties", {}).get("label") or p["id"]
            g = groups.setdefault(name, dict(members=[], default=float(p["values"].get("pos", .5))))
            g["members"].append(p["id"])
    return groups


def load(slug):
    d = DEV[slug]
    return json.loads((SCH / d["file"]).read_text())


def add(slug, file, removed, control, sense, quiescent, sidechain, **fit):
    """sidechain: knob name -> (law, fraction fn) for knobs whose circuit is removed."""
    assert sense[0] not in removed, f"{slug}: sense part {sense[0]} is removed"
    fit.setdefault("clip", 4.), fit.setdefault("diode", .6)
    fit["quiescent"] = quiescent
    fit["knobs"] = sidechain
    DEV[slug] = dict(file=file, removed=removed, control=(*control, quiescent), sense=sense, fit=fit)


def cut(slug, file, seeds, control, sense, stop_nets=(), extra=(), keep=()):
    """Removed parts: the sidechain region from the seeds, not crossing the control and sense nets, supplies,
    ground, busy bias nets (8+ pins) or the named stop nets (given as (part, pin))."""
    from region import netlist, region
    d = json.loads((SCH / file).read_text())
    pn, nets = netlist(d)
    stops = {pn[control], pn[sense], *(pn[s] for s in stop_nets)}
    stops |= {n for n, m in nets.items() if len(m) >= 8}
    r = region(d, seeds, stop_parts=set(keep), stop_nets=stops) | set(extra)
    return sorted(r)
