"""(autolite_mod copy of bbd-lite-tools-2026-12-03/export.py: + the control-gain layer.)
export.py <graph.json> <lfo.json> <out profile.json>: a composite graph and its sections as a shipped "bbd-lite" profile.
lfo.json: {"parts": [...], "output": "part:pin", "common_volts": v, "clock_gain": g} (the clock sub-engine, the chips'
common, and Full's clock over the cut's: the chips' clock inputs load the node in Full only).
Signal 0 is x; the graph's signals follow, then one scratch signal for summing a section's paths. A compander's detector
is written in DynamicsLight's format (highpass, gain, attack = release, identity map to control); its gain is
k (control + e0)^gamma."""
import json, math, sys

graphp, lfop, outp = sys.argv[1:4]
graph, lfo = json.load(open(graphp)), json.load(open(lfop))
secs = {k: json.load(open(v)) for k, v in graph["sections"].items()}
sig = list(graph["signals"])
tmp = len(sig)


def detector(hp, pole):
    b0, b1, b2, a1, a2 = hp
    al = (1 - a2) / (1 + a2); cw = -a1 * (1 + al) / 2; w = math.acos(cw)
    gain = (b0 + b2) / 2 / ((1 + cw) / 2 / (1 + al))  # the fitted numerator is this times the RBJ highpass of the same poles
    tau = -1 / (48000 * math.log(pole))
    return {"format": "livewdf-dynamics-light", "removed": ["-"], "control": {"part": "-", "pin": 0}, "sense": {"part": "-", "pin": 0},
            "highpass": {"hz": w * 48000 / (2 * math.pi), "q": math.sin(w) / (2 * al)}, "peak": {"hz": 1000, "q": 0.7},
            "clip_volts": 1e6, "diode_volts": 0, "diode_sharpness": 1e5, "quiescent_volts": 0, "knots": [0], "slopes": [1],
            "attack": {"values": [tau]}, "release": {"values": [tau]}, "gain": {"values": [gain]}, "peak_gain": {"values": [1]}}


def layer(l):
    k = l["kind"]
    if k == "biquad": return {"biquad": l["coef"]}
    if k == "clip": return {"clip": [l["d"], l["b"], l["o"]]}
    if k == "gain": return {"gain": [l["g"], l["c"]]}
    if k == "knob_gain": return {"knob": l["knob"], "curve": l["curve"]}
    if k == "control_gain": return {"control_gain": l["curve"], "lo": l["lo"], "hi": l["hi"]}
    if k == "compander":
        return {"compander": detector(l["hp"], l["pole"]), "k": l["k"], "e0": l["e0"], "gamma": l["gamma"], "feedback": l["feedback"]}
    raise ValueError(k)


steps, chips = [], []
for st in graph["steps"]:
    if st[0] == "section":
        sec = secs[st[1]]
        for k, (p, i) in enumerate(zip(sec["paths"], st[2])):
            steps.append({"in": sig.index(i), "out": tmp, "add": k > 0, "layers": [layer(l) for l in p["layers"]]})
        steps.append({"in": tmp, "out": sig.index(st[3]), "add": False, "layers": [layer(l) for l in sec["post"]] + [{"gain": [1.0, sec["const"]]}]})
    else:
        c = st[2]
        steps.append({"chip": c})
        chips.append(None)
for st in graph["steps"]:
    if st[0] == "chip":
        c = st[2]
        chips[c] = {"part": lfo["chips"][c], "in": sig.index(st[1]), "out": sig.index(st[3]),
                    "rest_input": secs[graph["chip_fed_by"][c]]["const"]}
profile = {"kind": "bbd-lite", "lfo": {"parts": lfo["parts"], "output": lfo["output"]}, "common_volts": lfo["common_volts"], "clock_gain": lfo["clock_gain"],
           "chips": chips, "signals": tmp + 1, "output": sig.index("y"), "steps": steps}
if "precision" in lfo: profile["precision"] = lfo["precision"]
json.dump(profile, open(outp, "w"), indent=1)
