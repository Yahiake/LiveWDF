"""Drawing edits for dynamics Light: probe documents (OUT moved onto an internal pin) and Light documents
(heavy sidechain parts removed, a DC rail placed on the gain element's control pin).

Pins join by position, so a new part joins a net by putting its pin on an existing pin's grid point.
"""
import json
import re
from pathlib import Path

LIBRARY = Path("/home/jopdorp/development/LiveWDF-wt-profiles-dyn/src/format/PartLibrary.cpp")


def _frames():
    text = LIBRARY.read_text()
    frames = {}
    for m in re.finditer(r'\{"(\w+)",\s*"[^"]*",\s*"[^"]*",\s*\{[^}]*\},\s*\{[^}]*\},\s*\{((?:\{-?\d+,\s*-?\d+\},?\s*)*)\}', text):
        frames[m[1]] = [(int(a), int(b)) for a, b in re.findall(r"\{(-?\d+),\s*(-?\d+)\}", m[2])]
    return frames


FRAMES = _frames()


def pin_at(part, index):
    ox, oy = FRAMES[part["type"]][index]
    v = part.get("visual", {})
    px, py = (-ox if v.get("flipped") else ox), oy
    for _ in range((int(v.get("rotation", 0)) // 90) & 3):
        px, py = -py, px
    return round(v["x"]) + px, round(v["y"]) + py


def _part(doc, pid):
    return next(p for p in doc["components"] if p["id"] == pid)


def _place(type_, pin_xy, pid, values=None, properties=None):
    ox, oy = FRAMES[type_][0]
    return {"id": pid, "type": type_, "properties": properties or {}, "values": values or {},
            "visual": {"x": pin_xy[0] - ox, "y": pin_xy[1] - oy, "rotation": 0, "flipped": False}}


def probe_doc(doc, pid, pin):
    """OUT moved onto (pid, pin) at 1 V full scale; the load resistor named by the old OUT stays where it is drawn."""
    result = json.loads(json.dumps(doc))
    out = next(p for p in result["components"] if p["type"] == "out")
    target = pin_at(_part(result, pid), pin)
    ox, oy = FRAMES["out"][0]
    out["visual"].update(x=target[0] - ox, y=target[1] - oy, rotation=0, flipped=False)
    out["values"], out["properties"] = {"fullScaleVolts": 1.0}, {}
    return result


def light_doc(doc, removed, rails):
    """Removes the heavy parts and puts a DC rail on each control pin: rails = [(rail id, part id, pin, volts)]."""
    result = json.loads(json.dumps(doc))
    result["components"] = [p for p in result["components"] if p["id"] not in set(removed)]
    for rid, pid, pin, volts in rails:
        result["components"].append(_place("rail", pin_at(_part(result, pid), pin), rid, {"dc": float(volts)},
                                           {"label": rid}))
    return result


# Per device: heavy sidechain parts the Light document drops, the control pin its rail drives (with the
# circuit's quiescent volts there) and the sense pin the fitted sidechain reads.
LIGHT = {
    "teletronix-la-2a": dict(file="studio/dynamics/Teletronix-LA-2A.livewdf",
                             removed=["V3A", "V3B", "V4", "EL+", "EL-", "D1", "D2"],
                             control=("RE", 0, 0.0), sense=("SENS", 1)),
    "urei-la-3a": dict(file="studio/dynamics/UREI-LA-3A.livewdf",
                       removed=["Q7", "Q8", "Q9", "Q10", "Q11", "T4", "EPL", "ENL", "DL1", "DL2"],
                       control=("RD", 0, 0.0), sense=("SENS", 1)),
    "boss-cs-3-compression-sustainer-august-1986": dict(
        file="pedals_fx/Boss CS-3 Compression Sustainer (August 1986).livewdf",
        removed=["IC4A", "D4", "D5", "Q6", "Q8", "Q7", "IC4B", "D6"], control=("R8", 0, 4.6629020), sense=("C6", 0)),
    "urei-1176ln-rev-d": dict(file="studio/dynamics/UREI-1176LN-Rev-D.livewdf",
                              removed=["Q7", "Q8", "Q9", "Q10", "CR2", "CR3"],
                              control=("C22", 0, -1.4594588), sense=("RATIO", 1)),
    "boss-ns-2-noise-suppressor": dict(file="pedals_fx/Boss NS-2 Noise Suppressor.livewdf",
                                       removed=["Threshold_Clip_A", "Threshold_Clip_B", "Rectifier_Invert",
                                                "D_rect_Pos", "D_rect_Neg", "D_control_Max"],
                                       control=("C19", 0, 4.266676), sense=("C12", 0)),
}

# Our own parts with no stated frame take the side rule (PartLibrary frameForRow): half extents 3 x 3.5.
FRAMES["vcvs"] = FRAMES.get("vcvs") or [(-3, 0), (3, 0)]
FRAMES["scope"] = FRAMES.get("scope") or [(3, 0), (0, 4)]
