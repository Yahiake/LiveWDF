#!/usr/bin/env python3
"""autolite_mod.py: the automatic Lite for modulation and delay devices (chorus, flanger, vibrato, delay: bucket-brigade chips;
phaser, vibe: an oscillator sweeping several all-pass stages; tremolo: an oscillator on one gain element). One command per
document, no per-device file: the cut is derived from the drawing by rule (modgraph.py: the product's own net graph and oscillator
rule), then pool, section fits, export, plugin scoring Lite vs Full (Preview) for the new and the shipped Lite, the pick by
autolite's joint rule, lites.sqlite3 rows, and the record autolite.py writes. README.md in automatic-modulation-2026-12-04.
  autolite_mod.py '<document path in the repo>' [--cut-only]      (torch python)
  run(path, ref) -> record or None (None: not a modulation/delay device)"""
import collections, fcntl, glob, hashlib, json, os, re, shutil, sqlite3, subprocess, sys, time
import numpy as np

H = os.path.expanduser("~")
DATA = os.environ.get("LIVEWDF_FIT_DATA", f"{H}/Documents/livewdf-power-profile-data")
OUT = os.environ.get("AUTOMOD_OUT", f"{DATA}/automatic-modulation-2026-12-04")
BBD = f"{DATA}/bbd-lite-tools-2026-12-03"          # the other agent's tools: called, never edited
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = os.environ.get("AUTOLITE_PY", f"{H}/development/rpi-pedal-buildroot/.venv/bin/python")
CORES = os.environ.get("AUTOMOD_CORES", "16-21")
LEVEL_TRUE_DB = 3.0  # a device's first Lite: worst level miss at any scored setting and input (my bar, not the owner's)
SCR = os.environ.get("AUTOMOD_SCRATCH", f"{DATA}/automatic-modulation-2026-12-04/data/run")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import modgraph  # noqa: E402

STRETCHES = 32                                   # continuous 10 s stretches of T3K-sweep-v3 (POOL-SPEC rule 14 exception, as shipped)
RECIPE = "50 L-BFGS on 256 pieces, then 1000 Adam steps, batch 16, lr 0.01 (the shipped BBD Lites' schedule)"


def git(*a):
    return subprocess.run(["git", "-C", REPO, *a], capture_output=True, check=True).stdout


def slugify(s):
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")


# ---------------------------------------------------------------- 1. the cut, by rule
INPUTS = {"bjt": ("base", "emitter"), "opamp": ("pos", "neg"), "idealopamp": ("pos", "neg"), "vcvs": ("pos", "neg", "in", "inp", "inn"),
          "jfet": ("gate", "source"), "mosfet": ("gate", "source"), "triode": ("grid", "cathode"), "pentode": ("grid", "cathode"),
          "vca": ("in", "control"), "ca3080": ("pos", "neg", "bias"), "bbd": ("in", "clock")}
OUTPUTS = {"bjt": ("collector", "emitter"), "opamp": ("out",), "idealopamp": ("out",), "vcvs": ("out", "outp"), "jfet": ("drain", "source"),
           "mosfet": ("drain", "source"), "triode": ("plate", "cathode"), "pentode": ("plate", "cathode"), "vca": ("out",), "ca3080": ("out",),
           "bbd": ("out",)}
CONTROLLED = {"jfet", "mosfet", "ca3080", "photores", "vca", "that2180", "dbx200"}


def flow(g, start, avoid_parts=(), avoid_nets=()):
    """Nets the signal reaches from `start` with each net's distance: an active part only from an input pin to an output pin, a
    passive both ways but never into a net a voltage output drives (op-amp or buffer out, emitter, source, cathode: what arrives
    there through a resistor does not move it) and never into a held net (1 uF or more to ground or supply); never through the
    parts or nets given."""
    if not hasattr(g, "driven"):
        g.driven = {m for i in range(len(g.ids)) for p, m in g.pins[i]
                    if (g.typ(i) in ("opamp", "idealopamp", "vcvs") and p in ("out", "outp")) or (g.typ(i), p) in
                    (("bjt", "emitter"), ("jfet", "source"), ("mosfet", "source"), ("triode", "cathode"), ("pentode", "cathode"))}
        # an input-only pin's net (op-amp input, base, gate, grid, VCA input): the signal arriving there goes on through that
        # part only, never back out through the other passives on it (a summing node mixes, it does not feed its sources)
        outs = {m for i in range(len(g.ids)) for p, m in g.pins[i] if g.typ(i) in OUTPUTS and p in OUTPUTS[g.typ(i)]
                and g.typ(i) not in ("vca", "ca3080")}  # a VCA or OTA current output feeds a summing node, it drives nothing
        g.sink = {m for i in range(len(g.ids)) for p, m in g.pins[i]
                  if g.typ(i) in INPUTS and p in INPUTS[g.typ(i)] and p not in OUTPUTS.get(g.typ(i), ())} - outs
    dist, todo = {start: 0}, collections.deque([start])
    while todo:
        n = todo.popleft()
        for i in g.partsOn[n]:
            pid, t = g.ids[i], g.typ(i)
            if pid in avoid_parts:
                continue
            pins = dict((p, m) for p, m in g.pins[i] if m in g.links[i])
            here = [p for p, m in pins.items() if m == n]
            if t in OUTPUTS:
                if not any(p in INPUTS.get(t, ()) for p in here):
                    continue
                nxt = [m for p, m in pins.items() if p in OUTPUTS[t]]
            elif n in g.sink:
                continue
            else:
                nxt = list(pins.values())
            for m in nxt:
                if t not in OUTPUTS and m in g.driven:
                    continue
                if m not in dist and m not in avoid_nets and not g.held[m]:
                    dist[m] = dist[n] + 1
                    todo.append(m)
    return dist


def user_controls(doc, g):
    """Pot groups (label -> member ids) and user switches the player exposes: not internal, not the bypass throw at the jacks."""
    pots, switches = {}, []
    for c in doc["components"]:
        p = c.get("properties", {})
        if p.get("internal") == "true":
            continue
        if c["type"] in ("pot", "varres"):
            pots.setdefault(p.get("label") or c["id"], []).append(c["id"])
        if c["type"] == "switch_res" and not ({g.pin_net(c["id"], pin) for pin in g.allpins.get(c["id"], {})} & {g.inn, g.out}):
            switches.append(c["id"])
    return pots, switches


def stage_loop(g, elements):
    """Whether the last swept stage's output reaches the first stage back, the stages themselves avoided (at the drawn throws)."""
    E, reach = set(elements), flow(g, g.inn)
    nets = {e: [m for p, m in g.pins[g.ids.index(e)] if not modgraph.is_control_pin(g.typ(g.ids.index(e)), p)] for e in E}
    order = sorted(E, key=lambda e: min(reach.get(n, 1e9) for n in nets[e]))
    back = flow(g, max(nets[order[-1]], key=lambda n: reach.get(n, -1)), avoid_parts=E)
    return any(n in back for n in nets[order[0]])


def stage_caps(g, elements):
    """Each swept element's stage capacitor: the nearest cap under 1 uF (bigger ones couple, they set no corner) on its own nets or one
    resistor away; None where there is none. A vibe's stages are staggered by them (15 nF, 220 nF, 470 pF, 4.7 nF)."""
    out = []
    for e in elements:
        i = g.ids.index(e)
        nets, found = [m for p, m in g.pins[i] if not modgraph.is_control_pin(g.typ(i), p)], None
        for hop in range(2):
            caps = [float(g.part[g.ids[j]]["values"]["value"]) for n in nets for j in g.partsOn[n]
                    if g.typ(j) == "cap" and float(g.part[g.ids[j]]["values"].get("value", 1)) < 1e-6]
            if caps:
                found = caps[0]; break
            nets = [m for n in nets for j in g.partsOn[n] if g.typ(j) == "res" and g.ids[j] != e for m in g.links[j] if m not in nets]
        out.append(found)
    return out


def cut_parts(g, start_nets, stop_types=("bbd",)):
    """The oscillator side of the drawing from the given control nets: every part on an unheard net whose own nets are all unheard
    (a part touching the audio is the controlled element and stays), the supply network those parts hang on (parts with every
    pin on supply nets or ground), every ground symbol, and the input jack (the cut needs an input terminal, as the product's)."""
    keep, seen, todo = set(), set(), list(start_nets)
    while todo:
        n = todo.pop()
        if n in seen or g.heard[n]:
            continue
        seen.add(n)
        for i in g.partsOn[n]:
            if g.typ(i) in stop_types or any(g.heard[m] for m in g.links[i]):
                continue
            keep.add(i)
            todo.extend(m for m in g.links[i] if m not in seen)
    supply, todo = set(), [m for i in keep for _, m in g.pins[i] if g.supply[m]]
    while todo:
        n = todo.pop()
        if n in supply:
            continue
        supply.add(n)
        for i in g.on[n]:
            if all(g.supply[m] for _, m in g.pins[i]) and g.typ(i) not in stop_types:
                keep.add(i)
                todo.extend(m for _, m in g.pins[i])
    ids = [g.ids[i] for i in sorted(keep)]
    ids += [c["id"] for c in g.doc["components"] if c["type"] == "gnd" and c["id"] not in ids]
    return ids, sorted(seen)


def net_pin(g, n, among):
    """A 'part:pin' on net n, from the given parts (the cut), preferring a two-pin passive."""
    best = None
    for pid in among:
        for pin, name in g.allpins.get(pid, {}).items():
            if g.net(name) == n:
                if g.part[pid]["type"] in ("res", "cap"):
                    return f"{pid}:{pin}"
                best = best or f"{pid}:{pin}"
    return best


def describe(doc, g):
    """The device's kind and cut. None when it is not a modulation or delay device (no chip, no oscillator on a control pin)."""
    if any("preampTap" in c.get("properties", {}) for c in doc["components"]):
        return None
    pots, switches = user_controls(doc, g)
    chips = [c["id"] for c in doc["components"] if c["type"] == "bbd"]
    if chips:
        return describe_bbd(doc, g, chips, pots, switches)
    swept = {}
    for grp in g.oscillators:
        # fed from the audio (a part on the group with its other side in the signal, other than the swept element: an envelope
        # follower's rectifier or resistor): not an oscillator, a dynamics control (the Mu-Tron III)
        if any(g.heard[m] for n in grp for i in g.partsOn[n] if not any(mm == n and modgraph.is_control_pin(g.typ(i), p) for p, mm in g.pins[i])
               for m in g.links[i]):
            continue
        for pid, pin in g.controls_on(grp):
            if g.part[pid]["type"] in CONTROLLED:
                swept.setdefault(g.netName[next(m for p, m in g.pins[g.ids.index(pid)] if p == pin)], []).append(pid)
    if not swept:
        return None
    elements = sorted({p for v in swept.values() for p in v})
    ctl = [g.net(n) for n in swept]
    parts, nets = cut_parts(g, ctl, stop_types=("bbd",))
    kind = "all-pass" if len(elements) >= 2 else "gain"
    # where a control pin draws current (OTA bias) the cut ends at the driving stage's input, whose voltage does not depend on the
    # load; a gate, a grid, a photocell's lamp sense or a VCA's control port (the engine senses their voltage) draws none, so the
    # control net is the output
    loaded = any(g.part[p]["type"] == "ca3080" for p in elements)
    out = net_pin(g, ctl[0], parts)
    if loaded:
        drivers = [i for i in range(len(g.ids)) if g.ids[i] in parts and g.typ(i) in ("opamp", "idealopamp", "vcvs", "bjt")]
        reach = {}
        for i in drivers:
            outs = [m for p, m in g.pins[i] if p in OUTPUTS[g.typ(i)] and m in g.links[i]]
            for m in outs:
                d = flow(g, m).get(ctl[0])
                if d is not None and (not reach or d < reach["d"]):
                    ins = [p for p, mm in g.pins[i] if p in ("pos", "in", "inp", "base") and mm in g.links[i]]
                    if ins:
                        reach = dict(d=d, part=g.ids[i], pin=ins[0], drop=[g.ids[j] for j in g.partsOn[m] if g.ids[j] in parts and j != i
                                                                          and g.typ(j) in ("res", "varres") and ctl[0] in g.links[j]])
        if reach:
            out = f"{reach['part']}:{reach['pin']}"
            parts = [p for p in parts if p not in reach["drop"]]
    # a Color moves the sweep and the audio together (the Small Stone's ganged SW2A/B); a switch only in the cut (the Uni-Vibe's
    # Cancel Sweep) the cut engine plays exactly; a switch only in the audio path (its Vibrato) is a Color with one sweep
    color = [s for s in switches if s in parts and any(m not in parts for m in color_members(g.doc, s))]
    ganged = set(color_members(g.doc, color[0])) if color else set()
    audio_switches = [s for s in switches if s not in parts and s not in ganged]
    color = color or audio_switches[:1]
    lag = [p for p in elements if g.part[p]["type"] == "photores" and (float(g.part[p]["values"].get("attackSeconds", 0)) > 0
                                                                     or float(g.part[p]["values"].get("releaseSeconds", 0)) > 0)]
    audio_pots = {lab: m for lab, m in pots.items() if not set(m) & set(parts)}
    d = dict(kind=kind, lag=lag, audio_switches=audio_switches, audio_pots=audio_pots, elements=elements, stage_caps=stage_caps(g, elements),
             loop=stage_loop(g, elements),
             control_nets=list(swept),
             lfo=dict(parts=parts, output=out, color=color[0] if color else ""), knobs=pots, switches=switches, stages=len(elements))
    if kind == "gain":  # a tremolo plays on the section player: one path, its gain a curve over the cut's output (cg@)
        d.update(chips=[], record=[out], feedback=False, common_const={}, switches=[s for s in switches if s in parts], lfo=dict(d["lfo"], color=""),
                 sections=[("trem", ["x"], "x|hp5,id2000,clip", f"cg@net:{out},lp7000,hp5", "y", 48000)])
        return knob_paths(g, d, audio_pots)
    return d


def describe_bbd(doc, g, chips, pots, switches):
    P = lambda c, pin: g.pin_net(c, pin)
    order = flow(g, g.inn, avoid_parts=set(chips))
    chain, todo = [], [c for c in chips if P(c, "in") in order]
    while todo:  # chip order along the signal: the next chip is fed by the previous one's output
        c = min(todo, key=lambda c: order.get(P(c, "in"), 1e9)) if not chain else \
            min(todo, key=lambda c: flow(g, P(chain[-1], "out"), avoid_parts=set(chips)).get(P(c, "in"), 1e9))
        chain.append(c); todo.remove(c)
    chain += [c for c in chips if c not in chain]
    clock = sorted({P(c, "clock") for c in chain})
    parts, nets = cut_parts(g, clock)
    common = {c: P(c, "common") for c in chain}
    first_in, last_out = P(chain[0], "in"), P(chain[-1], "out")
    fwd = flow(g, last_out, avoid_parts=set(chips))
    feedback = first_in in fwd
    rail = lambda n: next((float(g.part[g.ids[i]]["values"].get("dc", 0)) for i in g.on[n] if g.typ(i) == "rail"), None) if n >= 0 else None
    common_const = {c: rail(common[c]) for c in chain if rail(common[c]) is not None}  # a common on a rail is a constant, not a node
    record = [f"{c}:{pin}" for c in chain for pin in ("in", "out", "clock")] + [f"{c}:common" for c in chain if common[c] >= 0 and c not in common_const]
    audio_pots = {lab: m for lab, m in pots.items() if any(g.heard[n] for pid in m for _, n in g.pins[g.ids.index(pid)])}
    # the player follows only the switches in the clock cut; any other stays at the document's throw in the pool (POOL-SPEC rule 10)
    d = dict(kind="bbd", chips=chain, clock_nets=[g.netName[n] for n in clock], lfo=dict(parts=parts, output=net_pin(g, clock[0], parts)),
             knobs=pots, switches=[s for s in switches if s in parts], feedback=feedback, record=record, common_const=common_const, sections=[])
    dry = g.out in flow(g, g.inn, avoid_parts=set(chips))
    if not feedback:
        d["sections"] = [("before", ["x"], "x|hp5,id2000,clip,lp7000,lp10000q1.3", "", "in0", 0)]
        d["sections"] += [(f"b{k}", [f"u{k-1}"], f"out{k-1}|hp5", "", f"in{k}", 0) for k in range(1, len(chain))]
        n = len(chain) - 1
        d["sections"].append(("after", [f"u{n}"] + (["x"] if dry else []), f"out{n}|hp2,lp7000,lp10000q1.3" + ("; x|hp5,id2000" if dry else ""),
                              "id2000,hp2", "y", 192000))
        return knob_paths(g, d, audio_pots)
    # A feedback delay: the loop is every net the first chip's input reaches and that reaches it back. The wet node w is where the loop
    # hands the signal on to the output (a loop net with a step out of the loop toward y); the regen knob sits in the loop between w
    # and the first chip, the mix knob between w and y. A VCA in the loop before the first chip is the compander's compressor: it is
    # fitted to its own output s (the net its detector senses), then s -> first chip; a VCA between the last chip and w is the expander.
    X = set(chips)
    after_chip = flow(g, last_out, avoid_parts=X)
    # w: the farthest net after the last chip that every path to the output and every path back to the first chip passes
    dominates = lambda n: n == last_out or not ({g.out, first_in} & set(flow(g, last_out, avoid_parts=X, avoid_nets={n})))
    w = max((n for n in after_chip if dominates(n)), key=after_chip.get)
    pre_region = {n for n in flow(g, w, avoid_parts=X) if n != w and first_in in flow(g, n, avoid_parts=X, avoid_nets={w})}
    post_region = {n for n in after_chip if w in flow(g, n, avoid_parts=X)}
    vcas = [g.ids[i] for i in range(len(g.ids)) if g.typ(i) in ("vca", "ne570", "that2180", "dbx200")]
    comp = [v for v in vcas if P(v, "out") in pre_region | {first_in} and P(v, "in") in pre_region | {w}]
    exp = [v for v in vcas if P(v, "out") in post_region | {w} and P(v, "in") in post_region]
    sense = None
    if comp:  # the compressor's output: the first voltage-driven net after its VCA (the op-amp it sits around)
        after_vca = flow(g, P(comp[0], "out"), avoid_parts=set(chips))
        driven = sorted((dd, n) for n, dd in after_vca.items() if n in g.driven and n in pre_region)
        sense = driven[0][1] if driven else None
    loop_pots = [lab for lab, m in audio_pots.items() if any(n in pre_region for pid in m for _, n in g.pins[g.ids.index(pid)])]
    to_out = {n for n in flow(g, w, avoid_parts=X) if n != w and g.out in flow(g, n, avoid_parts=X, avoid_nets={w})}
    mix_pots = [lab for lab, m in audio_pots.items() if lab not in loop_pots and any(n in to_out for pid in m for _, n in g.pins[g.ids.index(pid)])]
    wn = "net:" + net_pin(g, w, [pid for m in (pots[l] for l in loop_pots + mix_pots) for pid in m] + list(g.part))
    d["record"] += [wn[4:]]
    regen = f"*{pots[loop_pots[0]][0]}" if loop_pots else ""
    mix = f"*{pots[mix_pots[0]][0]}" if mix_pots else ""
    n = len(chain) - 1
    if sense is not None:
        sn = "net:" + net_pin(g, sense, list(g.part))
        d["record"] += [sn[4:]]
        d["sections"] = [("pre1", ["x", "w"], f"x|hp5,id2000;{wn}{regen}|hp2", f"cmp@{sn}", sn, 0),
                         ("pre2", ["o"], f"{sn}|hp2,lp4000,lp6000q1.3,lp9000", "", "in0", 0)]
    else:
        d["sections"] = [("pre", ["x", "w"], f"x|hp5,id2000;{wn}{regen}|hp2", "clip,lp7000,lp10000q1.3", "in0", 0)]
    d["sections"] += [(f"b{k}", [f"u{k-1}"], f"out{k-1}|hp5", "", f"in{k}", 0) for k in range(1, len(chain))]
    d["sections"] += [("after", [f"u{n}"], f"out{n}|hp5,lp6000,lp9000q1.3,lp12000", ("exp," if exp else "") + "hp2", wn, 0),
                      ("out", ["w", "x"], f"{wn}{mix}|hp2;x|hp5,id2000", "hp2", "y", 0)]
    d.update(wet_net=wn, sense_net=sn if sense is not None else None, regen=loop_pots, mix=mix_pots, compressor=comp, expander=exp)
    return knob_paths(g, d, {k: v for k, v in audio_pots.items() if k not in loop_pots + mix_pots})


def knob_paths(g, d, pots):
    """An audio-path pot (tone, level, low/high cut) not on a feedback or mix path acts in series with the rest, so a section whose
    stretch of circuit holds pots is split at them: the section's paths that pass the pots run up to the first pot's far net (Full's
    voltage there is the stage's target, recorded with the pool), each further pot is one more stage from that net to its own far net,
    and the paths that never pass a pot join at the last stage. Every stage crossfades two fitted responses by the pot's curve
    (`net` and `net*pot`, a level pot being the equal-shape case). Pots order by signal flow; pots sharing a far net share a stage."""
    X = set(d["chips"])
    def net_of(st):
        if st == "x": return g.inn
        if st == "y": return g.out
        if st.startswith("out"): return g.pin_net(d["chips"][int(st[3:])], "out")
        if st.startswith("in"): return g.pin_net(d["chips"][int(st[2:])], "in")
        return g.net(g.allpins[st[4:].split(":")[0]][st[4:].split(":")[1]])
    used, secs = {}, []
    for name, ins, paths, post, target, skip in d["sections"]:
        t = net_of(target)
        through, past, region = [], [], set()
        for path, sig_in in zip([p.strip() for p in paths.split(";")], ins):
            src = path.split("|")[0].split("*")[0]
            reg = {n for n in flow(g, net_of(src), avoid_parts=X) if t in flow(g, n, avoid_parts=X) or n == t}
            hit = "*" not in path and any(n in reg for m in pots.values() for pid in m for _, n in g.pins[g.ids.index(pid)])
            (through if hit else past).append((path, sig_in))
            region |= reg if hit else set()
        if not through:
            secs.append((name, ins, paths, post, target, skip)); continue
        far = {}  # pot label -> the net of its pins nearest the target (fewest region nets downstream)
        for lab, members in pots.items():
            nets = {n for pid in members for _, n in g.pins[g.ids.index(pid)] if n in region and n != t}
            if nets:
                far[lab] = min(nets, key=lambda n: (len(region.intersection(flow(g, n, avoid_parts=X))), flow(g, n, avoid_parts=X).get(t, 1e9)))
        stages = {}
        for lab, n in sorted(far.items(), key=lambda kv: -len(region.intersection(flow(g, kv[1], avoid_parts=X)))):
            stages.setdefault(n, []).append(lab)
        cur, cur_sig, layers0 = through, None, None
        for k, (n, labs) in enumerate(stages.items()):
            tgt = "net:" + net_pin(g, n, [pid for l in labs for pid in pots[l]] + list(g.part))
            paths_k = [(p, si) for p, si in cur] + [(f"{p.split('|')[0]}*{pots[l][0]}|{p.split('|')[1]}", si) for p, si in cur for l in labs]
            if not any(x[2] == ";".join(p for p, _ in paths_k) and x[4] == tgt for x in secs):  # one stage serves every section it feeds
                secs.append((f"{name}{k + 1}", [si for _, si in paths_k], ";".join(p for p, _ in paths_k), "", tgt, skip))
            d["record"] += [tgt[4:]] if tgt[4:] not in d["record"] else []
            cur = [(f"{tgt}|hp5,lp7000", tgt)]
            for l in labs: used.setdefault(l, []).append(f"{name}{k + 1}")
        last = cur + past
        secs.append((name, [si for _, si in last], ";".join(p for p, _ in last), post, target, skip))
    d["sections"] = secs
    d["audio_knobs"] = used
    return d


def path_signal(path, ins, paths):
    """The graph signal feeding a path: the one its input stream had in the section's first listing."""
    src = path.split("|")[0].split("*")[0]
    heads = [p.strip().split("|")[0].split("*")[0] for p in paths.split(";")]
    return ins[heads.index(src)]



# ---------------------------------------------------------------- 2. machines
def rm_dir(d):
    shutil.rmtree(os.path.realpath(d))
    if os.path.islink(d):
        os.unlink(d)


def gate_laptop():
    """Laptop: six E-cores (the owner works on the rest), nice 19, 2 threads, started only at a 1-min load of 22 or less."""
    while float(open("/proc/loadavg").read().split()[0]) > 22:
        time.sleep(20)
    return ["nice", "-n", "19", "taskset", "-c", CORES, "env", "OMP_NUM_THREADS=2"]


def one_fit(d, args, log):
    rc, machine, dt = fit_on_pod_or_laptop(d, ["python", "-u", "bbdfit.py", *args], [PY, "-u", "bbdfit.py", *args], log)
    if rc != 0:
        raise RuntimeError(f"fit failed in {d}: {open(d + '/fit.log').read()[-400:]}")
    return machine, dt


def fit_on_pod_or_laptop(d, pod_cmd, laptop_cmd, log, done=lambda: True):
    """One fit at a time across every autolite_mod process. The pod first; while it is busy (exit 75) and the laptop is above the
    load bar, the pod is asked again every minute; whichever frees first takes the fit."""
    pod_only = bool(os.environ.get("AUTOMOD_POD_ONLY"))  # the laptop is the owner's: these runs queue on the pod alone
    os.makedirs(f"{SCR}/locks", exist_ok=True)
    with open(f"{SCR}/locks/{'pod' if pod_only else 'fit'}", "w") as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)
        t0, failures = time.monotonic(), 0
        while True:
            with open(f"{d}/fit.log", "w") as f:
                rc = subprocess.run(["livewdf-kfit", d, "--", *pod_cmd], stdout=f, stderr=subprocess.STDOUT).returncode
            if rc == 0 and done():
                return rc, "pod (livewdf-kfit)", time.monotonic() - t0
            if rc == 75 and (pod_only or float(open("/proc/loadavg").read().split()[0]) > 22):
                time.sleep(60)
                continue
            if pod_only and failures < 5:  # a dropped connection or VPN: ask again
                failures += 1
                log(f"    pod failed ({rc}), retry {failures}/5")
                time.sleep(120)
                continue
            if pod_only:
                return rc or 1, "pod (livewdf-kfit)", time.monotonic() - t0
            break
        log(f"    pod {'busy' if rc == 75 else f'failed ({rc})'}: laptop")
        with open(f"{d}/fit.log", "a") as f:
            rc = subprocess.run(gate_laptop() + laptop_cmd, cwd=d, stdout=f, stderr=subprocess.STDOUT).returncode
        return rc, f"laptop cores {CORES} nice 19, 2 threads", time.monotonic() - t0


# ---------------------------------------------------------------- 3. the BBD path
def render_cut(doc, g, parts, record, settings, render, out):
    """Full (records all but the last entry) and the cut (the document with only these parts and the input jack, wires kept, as the
    player builds it; records the last entry) on 6 s of silence per setting, Preview."""
    os.makedirs(out, exist_ok=True)
    n = 48000 * 6
    np.zeros(n).tofile(f"{out}/z.f64")
    # the render tool needs an output: the cut's output node is named the document's output (the player's cut has none)
    cut = dict(doc, components=[c for c in doc["components"] if c["id"] in set(parts) or c["type"] == "in"])
    pid, pin = record[-1].split(":")
    node = modgraph.resolve(cut)[0][pid][pin]
    cut["io"] = dict(cut.get("io") or {}, outputNode=node)

    def one(job):
        (tag, positions, switches), which, d, rec = job
        w = f"{out}/{which}-{tag}"
        d = json.loads(json.dumps(d))
        for c in d["components"]:
            if c["id"] in positions:
                c["values"]["pos"] = positions[c["id"]]
            if c["id"] in switches:
                c["properties"]["select"] = str(switches[c["id"]])
        json.dump(d, open(f"{w}.livewdf", "w"))
        json.dump(dict(circuit=f"{w}.livewdf", stimulus=f"{out}/z.f64", switches={}, positions={}, warmup=0, record=rec),
                  open(f"{w}.json", "w"))
        r = subprocess.run(gate_laptop() + ["env", f"HOME={out}/home", render, f"{w}.json", "preview", w, "render"], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"{which} render: {r.stderr[-300:]}")
        return np.fromfile(f"{w}.nodes.f64").reshape(n, len(rec))
    jobs = [(s, which, d, rec) for s in settings for which, d, rec in (("full", doc, record[:-1]), ("cut", cut, record[-1:]))]
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(int(os.environ.get("AUTOMOD_JOBS", 2))) as ex:
        got = list(ex.map(one, jobs))
    return [(s[0], got[2 * k], got[2 * k + 1][:, 0]) for k, s in enumerate(settings)]


def calibrate(doc, g, desc, render, out):
    """common_volts and clock_gain: Full's chip control (clock pin minus common) against the cut's clock, both on silence, at default
    and every user knob at 0 and 1: gain = the median ratio of their sweeps (or of their means across settings when the clock is DC),
    common = the offset left. The chips' clock inputs load the node and the audio draws on the supply in Full only."""
    c0 = desc["chips"][0]
    pots = [m[0] for m in desc["knobs"].values()]
    sets = [("default", {}, {})] + [(f"{m[0]}-{e}", {p: float(e) for p in m}, {}) for m in desc["knobs"].values() for e in (0, 1)] + \
           [(f"sw-{s}-{e}", {}, {s: e}) for s in desc["switches"] if s in desc["lfo"]["parts"] for e in (0, 1)]
    has_common = f"{c0}:common" in desc["record"]
    rec = [f"{c0}:clock"] + ([f"{c0}:common"] if has_common else []) + [desc["lfo"]["output"]]
    rows = render_cut(doc, g, desc["lfo"]["parts"], rec, sets, render, out)
    stats = []
    for tag, full, cut in rows:
        f = full[:, 0] - (full[:, 1] if has_common else desc.get("common_const", {}).get(c0, 0.0))
        f, c = f[48000:], cut[48000:]
        stats.append(dict(setting=tag, full_mean=float(f.mean()), full_pp=float(np.ptp(f)), cut_mean=float(c.mean()), cut_pp=float(np.ptp(c)),
                          left_db=float(10 * np.log10(np.mean((c - c.mean() - (f - f.mean())) ** 2) / max(np.var(f), 1e-30)))))
    ac = [s for s in stats if s["full_pp"] > 1e-3 and s["cut_pp"] > 1e-3]
    if ac:
        gain = float(np.median([s["full_pp"] / s["cut_pp"] for s in ac]))
    else:
        fm, cm = np.array([s["full_mean"] for s in stats]), np.array([s["cut_mean"] for s in stats])
        gain = float(np.polyfit(cm, fm, 1)[0]) if np.ptp(cm) > 1e-2 else 1.0
    common = float(np.median([s["cut_mean"] - s["full_mean"] / gain for s in stats]))
    return common, gain, stats


def bbd_tool(desc, name):
    """The BBD tools, or for a chipless section device (tremolo) the automod copies that add the control-gain layer."""
    return f"{BBD}/{name}" if desc.get("chips", True) else f"{HERE}/automod_{name}"


def bbd_lite(path, ref, doc, g, desc, slug, log, timing):
    work = f"{OUT}/{slug}"
    os.makedirs(f"{work}/fits", exist_ok=True)
    sha = git("rev-parse", ref).decode().strip()
    build = f"{H}/.cache/livewdf-builds/{sha}"
    docp = f"{work}/doc.livewdf"
    json.dump(doc, open(docp, "w"))
    knobs = [m[0] for m in desc["knobs"].values()]
    dev = dict(doc=docp, record=desc["record"], knobs=knobs, switches=desc["switches"],
               fullScale=next(c["values"].get("fullScaleVolts", 1.0) for c in doc["components"] if c["type"] == "out"),
               seed=int(hashlib.sha1(slug.encode()).hexdigest()[:6], 16) % 1000, chips=desc["chips"], cache=f"{SCR}/cache-{slug}",
               echo=desc["feedback"], common_const=desc.get("common_const", {}), gang={m[0]: m[1:] for m in desc["knobs"].values() if len(m) > 1})
    json.dump(dev, open(f"{work}/device.json", "w"), indent=1)
    # the clock: the cut runs in the player as its own engine; calibrate it against Full once
    t = time.monotonic()
    if desc["chips"]:
        common, gain, stats = calibrate(doc, g, desc, f"{build}/livewdf_circuit_render", f"{SCR}/cal-{slug}")
    else:  # a tremolo: Full's control net = A x the cut's + B, so the player's (cut - common) x gain is Full's volts
        a, b, stats = calibrate_allpass(doc, g, desc, f"{build}/livewdf_circuit_render", f"{SCR}/cal-{slug}")
        common, gain = -b / a, a
    shutil.rmtree(f"{SCR}/cal-{slug}", ignore_errors=True)
    lfo = dict(chips=desc["chips"], output=desc["lfo"]["output"], common_volts=common, clock_gain=gain, parts=desc["lfo"]["parts"])
    json.dump(lfo, open(f"{work}/lfo.json", "w"), indent=1)
    json.dump(stats, open(f"{work}/clock-check.json", "w"), indent=1)
    timing["calibrate_s"] = round(time.monotonic() - t)
    log(f"  clock cut vs Full: common {common:.4f} V, gain {gain:.5f}; " + ", ".join(f"{s['setting']} {s['left_db']:.0f} dB" for s in stats if "left_db" in s))
    # pool: continuous stretches with every knob and switch drawn per stretch (render.py, the shipped BBD Lites' renderer)
    t = time.monotonic()
    r = subprocess.run([PY, "-I", f"{HERE}/automod_render.py", f"{work}/device.json", "train", f"{work}/train", str(STRETCHES)],
                       env=dict(os.environ, BUILD=sha), capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"render.py: {r.stderr[-400:]}")
    timing["pool_s"] = round(time.monotonic() - t)
    log(f"  pool: {STRETCHES} x 10 s in {timing['pool_s']} s")
    # section fits, one at a time
    fits, fit_s, machines = {}, {}, {}
    for name, ins, paths, post, target, skip in desc["sections"]:
        out = f"{work}/fits/{name}.json"
        if os.path.exists(out):
            fits[name] = out; continue
        streams = set()
        for p in paths.split(";"):
            head = p.strip().split("|")[0]
            streams.add(head.split("*")[0])
            if "*" in head:
                streams.add("k:" + head.split("*")[1])
        streams |= {l.split("@", 1)[1] for l in post.split(",") if l.startswith(("cmp@", "cg@"))} | {target}
        d = f"{SCR}/fit-{slug}-{name}"
        os.makedirs(d, exist_ok=True)
        shutil.copy(bbd_tool(desc, "bbdfit.py"), f"{d}/bbdfit.py")
        subprocess.run(gate_laptop() + [PY, "-I", f"{HERE}/automod_snapshot.py", f"{work}/device.json", f"{work}/train", f"{d}/streams.npz", *sorted(streams)], check=True)
        args = ["--train", "streams.npz", "--paths", paths.replace(" ", ""), "--target", target, "--out", f"{name}.json"] + \
               (["--post", post] if post else []) + (["--skip", str(skip)] if skip else [])
        machine, dt = one_fit(d, args, log)
        shutil.copy(f"{d}/{name}.json", out); shutil.copy(f"{d}/fit.log", f"{work}/fits/fit-{name}.log")
        shutil.copy(f"{d}/bbdfit.py", f"{work}/fits/bbdfit.py")
        rm_dir(d)
        fits[name], fit_s[name], machines[name] = out, round(dt), machine
        log(f"  fit {name}: {json.load(open(out))['train_left_db']:.1f} dB train, {round(dt)} s on {machine}")
    timing["fit_s"], timing["fit_machine"] = fit_s, machines
    # composite graph -> shipped profile format (export.py)
    sig = lambda n: {"x": "x", "y": "y", "o": "o", "w": "w"}.get(n, n)
    stream_sig = lambda st: "y" if st == "y" else f"c{st[2:]}" if st.startswith("in") else "w" if st == desc.get("wet_net") else \
        "o" if st == desc.get("sense_net") else st
    steps, chip_fed = [], [None] * len(desc["chips"])
    order = [s for s in desc["sections"] if s[4] != "in0" and not s[4].startswith("in")] if desc["feedback"] else []
    pre = [s for s in desc["sections"] if s not in order]
    for name, ins, paths, post, target, skip in order + pre:
        steps.append(["section", name, [sig(i) for i in ins], stream_sig(target)])
        if target.startswith("in"):
            k = int(target[2:]); chip_fed[k] = name
            steps.append(["chip", f"c{k}", k, f"u{k}"])
    if not desc["feedback"]:  # the after section reads the last chip's output, so it runs after it
        steps = [s for s in steps if not (s[0] == "section" and s[3] == "y")] + [s for s in steps if s[0] == "section" and s[3] == "y"]
    signals = ["x", "y"] + (["w"] if desc["feedback"] else []) + (["o"] if desc.get("sense_net") else []) + \
              [n for k in range(len(desc["chips"])) for n in (f"c{k}", f"u{k}")] + \
              [s[4] for s in desc["sections"] if s[4].startswith("net:") and stream_sig(s[4]) == s[4]]
    graph = dict(signals=signals, sections=fits, steps=steps, chip_fed_by=chip_fed, echo=desc["feedback"])
    json.dump(graph, open(f"{work}/fits/graph.json", "w"), indent=1)
    prof = f"{work}/{slug}.json"
    subprocess.run([PY, "-I", bbd_tool(desc, "export.py"), f"{work}/fits/graph.json", f"{work}/lfo.json", prof], check=True)
    return prof, fits


# ---------------------------------------------------------------- 4. plugin scoring, pick, rows
def score_and_pick(path, ref, doc, slug, kind, candidates, shipped_file, log, timing):
    sys.argv = sys.argv[:1]
    import autolite as al  # the uniform scorer, the joint rule and the bench render (read-only use)
    al.SCR, al.CORES, al.THREADS = f"{SCR}/al", CORES, "2"
    os.makedirs(al.SCR, exist_ok=True)
    bnch = al.bench(ref)
    g = al.sp.groups(doc)
    _, sets = al.settings("modulation", doc, list(g))
    x_in = {n: np.fromfile(p, "<f4") for n, p in al.sp.INPUTS.items()}
    rdir, sdir = f"{OUT}/{slug}/refs", f"{OUT}/{slug}/scores"
    os.makedirs(rdir, exist_ok=True); os.makedirs(sdir, exist_ok=True)
    flags = lambda lite: ["--set", "lite_modulation", "2" if lite else "0"]
    t = time.monotonic()
    refs = {}
    for name, x in x_in.items():
        p = f"{rdir}/{name}.f32"
        meta = dict(settings=[s[0] for s in sets], bench=bnch, circuit=al.circuit(doc))
        if os.path.exists(p) and os.path.exists(p + ".json") and json.load(open(p + ".json")) == meta:
            refs[name] = np.fromfile(p, "<f4"); continue
        refs[name] = al.render(bnch, doc, x, g, sets, len(x), flags(False), p)[0]
        json.dump(meta, open(p + ".json", "w"))
    timing["full_render_s"] = round(time.monotonic() - t)
    models = dict(candidates)
    if shipped_file:
        models["shipped"] = git("show", f"{os.environ.get('SHIPPED_REF', ref)}:schematics/power-profiles/{shipped_file}").decode()
    scored, t = {}, time.monotonic()
    for mname, text in models.items():
        if os.path.exists(f"{sdir}/{mname}.csv") and os.path.exists(f"{sdir}/{mname}.sha") and open(f"{sdir}/{mname}.sha").read() == \
                hashlib.sha1((text + json.dumps(sets)).encode()).hexdigest():
            import csv
            scored[mname] = al.summarize(list(csv.DictReader(open(f"{sdir}/{mname}.csv"))))
            continue
        rows = []
        fname = f"automod-{slug}-{mname}-{hashlib.sha1(text.encode()).hexdigest()[:8]}.json"
        for inp, x in x_in.items():
            p = f"{al.SCR}/lite-{slug}-{mname}-{inp}.f32"
            y, _ = al.render(bnch, al.with_model(doc, "modulation", "modulation", fname), x, g, sets, len(x), flags(True), p, {fname: text})
            os.remove(p)
            n = len(x)
            for i, (sn, _) in enumerate(sets):
                rows.append(dict(candidate=mname, setting=sn, input=inp, **al.sp.segments_metrics(refs[inp][i * n:(i + 1) * n], y[i * n:(i + 1) * n])))
        import csv
        with open(f"{sdir}/{mname}.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, list(rows[0])); w.writeheader(); w.writerows(rows)
        scored[mname] = al.summarize(rows)
        open(f"{sdir}/{mname}.sha", "w").write(hashlib.sha1((text + json.dumps(sets)).encode()).hexdigest())
    timing["lite_render_s"] = round(time.monotonic() - t)
    best = al.pick(scored)
    if best and "shipped" not in scored and scored[best]["worst"] > LEVEL_TRUE_DB:
        log(f"  {best}: worst level miss {scored[best]['worst']:.1f} dB over {LEVEL_TRUE_DB} dB, not level-true: no first Lite from it")
        best = None
    for n, v in scored.items():
        log(f"  {'*' if n == best else ' '} {n:8s} mel {v['mel']:5.1f} (default {v['mel_default']:5.1f})  worst level {v['worst']:5.2f} ({v['worst_at']})  "
            f"left {v['left']:6.1f}" + (f"  joint vs shipped {al.joint(v, scored['shipped']):+.2f}" if "shipped" in scored else "")
            + ("" if v["finite"] and v["engaged"] and not v["silent"] else "  OUT"))
    return scored, best, al


def db_rows(slug, desc, fits, scored, best, shipped_file, machine, sha, al):
    device = (shipped_file or f"{slug}.json")[:-5]
    common = dict(device=device, kind="modulation", status="experiment", date=time.strftime("%Y-%m-%d"), commit_sha=f"{sha[:8]} (documents and bench)",
                  data_folder=f"{OUT}/{slug}/train", data_kind=f"Preview capture with chip-pin records, T3K-sweep-v3 unmodified, {STRETCHES} continuous 10 s stretches, every knob and switch per stretch (rule 8; rule 14 exception)",
                  rendered_in="Preview (livewdf_circuit_render preview; matches --live-preview)", optimizer=RECIPE,
                  started_from="least-squares path gains on the started filters", loss_settings="per-piece ESR, floor 15 dB under the mean piece, 8192 lead-in",
                  fitter_file=bbd_tool(desc, "bbdfit.py"), ledger=f"{OUT}/RESULTS.md")
    ids = {}

    def results(fid, s, src):
        for metric, setting, v, unit in (("mel_pct", "all (default + extremes)", s["mel"], "%"), ("mel_pct", "default", s["mel_default"], "%"),
                                         ("level_db", "worst over settings", s["worst"], "dB"), ("level_db", "default", s["level_default"], "dB"),
                                         ("difference_left_db", "all (default + extremes)", s["left"], "dB")):
            al.litesdb("add-result", fid, "measured_by=autolite_mod plugin scoring (uniform scorer)", "input=8 inputs median",
                       f"setting={setting}", f"metric={metric}", f"value={v:.3f}", f"unit={unit}", f"source={src}")
    if desc["kind"] == "all-pass":
        common.update(data_kind=f"bench --live-preview target + circuit-render control record, T3K-sweep-v3 unmodified, {AP_STRETCHES} continuous 10 s stretches, knobs by rule 8, Color 50/50 (rule 14 exception)",
                      optimizer="init sweep on 32 pieces, 50 L-BFGS on 512 pieces, then 1000 Adam steps, batch 16, lr 0.01 (the shipped phaser schedule)",
                      fitter_file=f"{AP_TOOLS}/fit.py", started_from="init sweep (straight log-frequency curve, dry sign, polarity)",
                      loss_settings="per-piece ESR (level balanced, floor 15 dB under the mean piece) + 2048-point log-mel L1, 8192 lead-in")
        for name, fpath in fits.items():
            p = json.load(open(fpath))
            common["fitter_sha1"] = hashlib.sha1(open(os.path.dirname(fpath) + "/fit.py", "rb").read()).hexdigest()[:10]
            ids[name] = al.litesdb("add-fit", *[f"{k}={v}" for k, v in common.items()], "section=modulation (automatic all-pass Lite on the exact LFO cut)",
                                   f"shape=fit.py {p.get('flags')}", f"command_or_log={os.path.dirname(fpath)}/fit-{name}.log",
                                   f"machine={machine.get(name, 'laptop')}",
                                   f"note=autolite_mod candidate {name}; " + ("PICK" if best == name else f"not picked (pick: {best})"))
            results(ids[name], scored[name], f"{OUT}/{slug}/scores/{name}.csv")
        subprocess.run(["python3", f"{HERE}/litesdb.py", "render"], capture_output=True)
        return ids
    for name, fpath in fits.items():
        fit = json.load(open(fpath))
        common["fitter_sha1"] = hashlib.sha1(open(os.path.dirname(fpath) + "/bbdfit.py", "rb").read()).hexdigest()[:10]
        ids[name] = al.litesdb("add-fit", *[f"{k}={v}" for k, v in common.items()], f"section=modulation (automatic BBD {name} section)",
                               f"shape={fit.get('paths_arg')} -> {fit.get('post_arg')}", f"command_or_log={fpath}", f"machine={machine.get(name, 'laptop')}",
                               f"note=autolite_mod automatic cut; train ESR {fit['train_left_db']:.1f} dB")
    ids["composite"] = al.litesdb("add-fit", *[f"{k}={v}" for k, v in common.items()], "section=modulation (automatic BBD composite around the exact chips and clock)",
                                  "shape=" + ", ".join(fits), f"command_or_log={OUT}/{slug}/autolite_mod.log", "machine=laptop (scoring)",
                                  "note=autolite_mod automatic composite; " + ("PICK" if best == "new" else f"not picked (pick: {best})"))
    results(ids["composite"], scored["new"], f"{OUT}/{slug}/scores/new.csv")
    subprocess.run(["python3", f"{HERE}/litesdb.py", "render"], capture_output=True)
    return ids


# ---------------------------------------------------------------- 5. one device
HAND = {"boss-ce-2-chorus": ("ce2.json", "ce2.lfo.json"), "mxr-carbon-copy-analog-delay": ("cc.json", "cc.lfo.json"),
        "ehx-small-clone-mn3007": ("sc.json", "sc.lfo.json"), "boss-bf-2-flanger": ("bf2.json", "bf2.lfo.json"),
        "ehx-electric-mistress-9v": ("em.json", "em.lfo.json"), "ehx-deluxe-memory-man": ("dmm.json", "dmm.lfo.json"), "boss-dm-2-analog-delay": ("dm2.json", None)}


def run(path, ref):
    doc = json.loads(git("show", f"{ref}:{path}"))
    stem = os.path.basename(path)[:-8]
    slug = slugify(stem)
    t0 = time.monotonic()
    g = modgraph.Graph(doc)
    desc = describe(doc, g)
    if desc is None:
        return None
    if desc["kind"] != "bbd" and not sweeps_on_silence(doc, desc, ref):
        print(f"{path}: the control of {', '.join(desc['elements'])} stands still on silence: an envelope follower (dynamics), not a modulation device")
        return None
    os.makedirs(f"{OUT}/{slug}", exist_ok=True); os.makedirs(SCR, exist_ok=True)
    logf = open(f"{OUT}/{slug}/autolite_mod.log", "a")

    def log(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    timing = dict(cut_s=round(time.monotonic() - t0, 1))
    json.dump(desc, open(f"{OUT}/{slug}/cut.json", "w"), indent=1)
    log(f"== {path} ({ref[:8]}): {desc['kind']} cut in {timing['cut_s']} s -> {OUT}/{slug}/cut.json")
    shipped = os.environ.get("SHIPPED_FILE") or next(((s.get("model") or {}).get("file") for s in doc.get("profileSections") or []
                                                      if s.get("type") == "modulation"), None)
    rec = dict(slug=slug, doc=path, parts_from="automatic cut (autolite_mod)", whole_rule=[desc["kind"], "chip/oscillator from the drawing"])
    if desc["kind"] in ("bbd", "gain"):
        prof, fits = bbd_lite(path, ref, doc, g, desc, slug, log, timing)
        cands = {"new": open(prof).read()}
    else:
        cands, fits = allpass_lite(path, ref, doc, g, desc, slug, log, timing)
    t = time.monotonic()
    os.makedirs(f"{SCR}/locks", exist_ok=True)
    with open(f"{SCR}/locks/local", "w") as lk:  # one device's plugin scoring at a time on the laptop
        fcntl.flock(lk, fcntl.LOCK_EX)
        scored, best, al = score_and_pick(path, ref, doc, slug, "modulation", cands, shipped, log, timing)
    if best and best != "shipped":
        open(f"{OUT}/{slug}/{shipped or slug + '.json'}", "w").write(cands[best])  # the picked profile under its shipped file name
    t = time.monotonic()
    ids = db_rows(slug, desc, fits, scored, best, shipped, timing.get("fit_machine", {}), git("rev-parse", ref).decode().strip(), al)
    timing["db_s"] = round(time.monotonic() - t)
    timing["total_s"] = round(time.monotonic() - t0)
    log(f"  pick: {best}; fit ids {ids}; time {json.dumps(timing)}")
    rec["sections"] = [dict(section="modulation", kind="modulation", pool=f"{STRETCHES} continuous 10 s stretches (rule 14 exception)", pick=best,
                            scored=scored, parity={}, timing=timing, fit_ids=ids)]
    rec["timing"] = dict(total_s=timing["total_s"], sections={"modulation": timing})
    json.dump(rec, open(f"{OUT}/{slug}/RESULT.json", "w"), indent=1)
    return rec


def sweeps_on_silence(doc, desc, ref):
    """The graph cannot always tell an oscillator from an envelope follower (the Mu-Tron III's envelope cap reads as a supply filter
    node, so its control looks unheard): Full on 4 s of silence at default decides; an oscillator moves its control by over 1 mV."""
    sha = git("rev-parse", ref).decode().strip()
    w = f"{SCR}/silence-{slugify(doc.get('name', 'doc'))}"
    os.makedirs(f"{w}/h", exist_ok=True)
    json.dump(doc, open(f"{w}/doc.livewdf", "w"))
    np.zeros(48000 * 4).tofile(f"{w}/z.f64")
    json.dump(dict(circuit=f"{w}/doc.livewdf", stimulus=f"{w}/z.f64", switches={}, positions={}, warmup=0, record=[desc["lfo"]["output"]]),
              open(f"{w}/cfg.json", "w"))
    subprocess.run(gate_laptop() + ["env", f"HOME={w}/h", f"{H}/.cache/livewdf-builds/{sha}/livewdf_circuit_render", f"{w}/cfg.json", "preview",
                                    f"{w}/r", "render"], check=True, capture_output=True)
    v = np.fromfile(f"{w}/r.nodes.f64")[48000:]
    rm_dir(w)
    return float(np.ptp(v)) > 1e-3


AP_TOOLS = f"{HERE}/automod_allpass"   # fit.py: the shipped phaser fitter (Phase 90 level-dependence copy), data and control by parameter
AP_STRETCHES = 40                      # as the shipped Small Stone and Phase 90 fits
AP_CANDIDATES = [("base", "--dry --color-gain --loop-hp 1 --stage-gain --polarity"),           # the Phase 90's v2-polarity-nothump flags
                 ("thump", "--dry --color-gain --loop-hp 1 --stage-gain --polarity --thump 2"),  # + the Small Stone's LFO thump
                 ("v2", "--dry --color-gain --loop-hp 1 --stage-gain --polarity --init base --v2 kq --free")]  # + the Phase 90's stage signal


def calibrate_allpass(doc, g, desc, render, out):
    """Full's control node = A x the cut's + B (silence, default, every knob at 0 and 1, the Color switch both ways): the fit trains on
    the cut's own voltage, which is what the player feeds it (the controlled elements load the node in Full only)."""
    pots = [m[0] for m in desc["knobs"].values()]
    sets = [("default", {}, {})] + [(f"{m[0]}-{e}", {p: float(e) for p in m}, {}) for m in desc["knobs"].values() for e in (0, 1)] + \
           [(f"sw-{s}-{e}", {}, {t: e for t in color_members(doc, s)}) for s in [desc["lfo"]["color"]] if s for e in (0, 1)]
    o = desc["lfo"]["output"]
    rows = render_cut(doc, g, desc["lfo"]["parts"], [o, o], sets, render, out)
    stats = [dict(setting=t, full_mean=float(f[48000:, 0].mean()), full_pp=float(np.ptp(f[48000:, 0])), cut_mean=float(c[48000:].mean()),
                  cut_pp=float(np.ptp(c[48000:]))) for t, f, c in rows]
    ac = [s for s in stats if s["cut_pp"] > 1e-3]
    a = float(np.median([s["full_pp"] / s["cut_pp"] for s in ac])) if ac else 1.0
    b = float(np.median([s["full_mean"] - a * s["cut_mean"] for s in stats]))
    return a, b, stats


def color_members(doc, sw):
    """A switch and the switches ganged with it (same label): the Small Stone's Color moves SW2A and SW2B together."""
    lab = next(c for c in doc["components"] if c["id"] == sw).get("properties", {}).get("label")
    return [c["id"] for c in doc["components"] if c["type"] == "switch_res" and (c["id"] == sw or (lab and c.get("properties", {}).get("label") == lab))]


def ap_pool(doc, desc, sha, work, seed, log):
    """Continuous 10 s stretches of T3K-sweep-v3 as is, every knob drawn per stretch by rule 8 and the Color switch 50/50: the target is
    the bench (--live-preview), the control the circuit render's record of the cut's output node (warm-up 188 lines its LFO up)."""
    import soundfile as sf
    from concurrent.futures import ThreadPoolExecutor
    tr = f"{work}/train"
    if os.path.exists(f"{tr}/settings.json"):
        return
    os.makedirs(tr, exist_ok=True)
    build = f"{H}/.cache/livewdf-builds/{sha}"
    rng = np.random.default_rng(seed)
    sig = sf.read(f"{DATA}/training-signals/T3K-sweep-v3.wav", dtype="float32", always_2d=True)[0][:, 0]
    L = 480000
    pots = [m[0] for m in desc["knobs"].values()]
    default = {c["id"]: c["values"]["pos"] for c in doc["components"] if c["id"] in pots}
    jobs = []
    for i in range(AP_STRETCHES):
        u = rng.random()
        kn = {k: float(np.clip(rng.integers(0, 2) + rng.normal(0, 0.08), 0, 1)) for k in pots} if u < 0.5 else \
             {k: float(np.clip(default[k] + rng.normal(0, 0.12), 0, 1)) for k in pots} if u < 0.7 else {k: float(rng.random()) for k in pots}
        color = int(rng.integers(0, 2)) if desc["lfo"]["color"] else 0
        st = int(rng.integers(0, len(sig) - L))
        jobs.append(dict(name=f"s{i:02d}", knobs=kn, color=color, start=st))
    color_ids = color_members(doc, desc["lfo"]["color"]) if desc["lfo"]["color"] else []

    def one(j):
        w = f"{SCR}/ap-{j['name']}-{seed}"
        os.makedirs(f"{w}/h", exist_ok=True)
        d = json.loads(json.dumps(doc))
        for c in d["components"]:
            for m in desc["knobs"].values():
                if c["id"] in m and m[0] in j["knobs"]:
                    c["values"]["pos"] = j["knobs"][m[0]]
            if c["id"] in color_ids:
                c["properties"]["select"] = str(j["color"])
        json.dump(d, open(f"{w}/doc.livewdf", "w"))
        x = sig[j["start"]:j["start"] + L]
        x.astype("<f4").tofile(f"{w}/in.f32"); x.astype("<f8").tofile(f"{w}/in.f64")
        json.dump(dict(circuit=f"{w}/doc.livewdf", stimulus=f"{w}/in.f64", switches={}, positions={}, warmup=188, record=[desc["lfo"]["output"]]),
                  open(f"{w}/cfg.json", "w"))
        for cmd in ([f"{build}/LiveWDF_PluginBench", f"{w}/doc.livewdf", "--calibration-render", f"{w}/in.f32", f"{w}/bench.f32", "--live-preview",
                     "--power-profile", "off"], [f"{build}/livewdf_circuit_render", f"{w}/cfg.json", "preview", f"{w}/rc", "render"]):
            subprocess.run(["livewdf-slot", "render"] + gate_laptop() + ["env", f"HOME={w}/h", *cmd], check=True, capture_output=True)
        y = np.fromfile(f"{w}/bench.f32", "<f4"); c = np.fromfile(f"{w}/rc.nodes.f64", "<f8").astype("<f4")
        rm_dir(w)
        return x, y, c
    with ThreadPoolExecutor(int(os.environ.get("AUTOMOD_JOBS", 2))) as ex:
        got = list(ex.map(one, jobs))
    np.stack([g[0] for g in got]).astype("<f4").tofile(f"{tr}/input.f32")
    np.stack([g[1] for g in got]).astype("<f4").tofile(f"{tr}/target.f32")
    np.stack([g[2] for g in got]).astype("<f4").tofile(f"{tr}/control.f32")
    json.dump([dict(j, rate=j["knobs"]) for j in jobs], open(f"{tr}/settings.json", "w"), indent=1)


def ap_fit(work, name, flags, cal, log, lag=(0.0, 0.0, 1.0), offsets=(0.0, 0.0, 0.0, 0.0)):
    """One phaser fit (automod_allpass/fit.py) in a scratch dir with the pool: the pod first, then the laptop (one_fit's rule)."""
    d = f"{SCR}/apfit-{os.path.basename(work)}-{name}"
    os.makedirs(f"{d}/params", exist_ok=True)
    shutil.copy(f"{AP_TOOLS}/fit.py", d)
    if not os.path.exists(f"{d}/train"):
        shutil.copytree(f"{work}/train", f"{d}/train")
    for f in glob.glob(f"{work}/params/*"):
        shutil.copy(f, f"{d}/params/")
    env = ["env", "WORK=.", f"CAL_A={cal[0]!r}", f"CAL_B={cal[1]!r}", f"LAG_RISE_S={lag[0]!r}", f"LAG_FALL_S={lag[1]!r}", f"LAG_GAMMA={lag[2]!r}",
           f"STAGE_OFFSETS={','.join(f'{o:.4f}' for o in offsets)}"]
    rc, machine, dt = fit_on_pod_or_laptop(d, [*env, "python", "-u", "fit.py", name, *flags.split()],
                                           [*env, PY, "-u", "fit.py", name, *flags.split()], log,
                                           done=lambda: os.path.exists(f"{d}/params/{name}.json"))
    if rc != 0:
        raise RuntimeError(f"fit {name}: {open(d + '/fit.log').read()[-400:]}")
    os.makedirs(f"{work}/params", exist_ok=True)
    for f in glob.glob(f"{d}/params/{name}.*"):
        shutil.copy(f, f"{work}/params/")
    shutil.copy(f"{d}/fit.log", f"{work}/params/fit-{name}.log")
    shutil.copy(f"{d}/fit.py", f"{work}/params/fit.py")
    rm_dir(d)
    return machine, dt


def ap_lag(desc):
    """The photocells' attack, release and gamma from the document: the cut's output is their lamp sense net (a sense draws no
    current), so the light is that voltage to the gamma, rising with attack."""
    if not desc.get("lag"):
        return 0.0, 0.0, 1.0
    v = next(c for c in desc["doc_parts"] if c["id"] == desc["lag"][0])["values"]
    return float(v.get("attackSeconds", 0)), float(v.get("releaseSeconds", 0)), float(v.get("gamma", 1))


def ap_candidates(desc):
    """The shipped phasers' flag sets, plus a dry gain per throw for a switch only in the audio path and an output curve for one audio
    pot; no thump with a lagged control (the player's thump reads the control unlagged); no loop gain where the drawing has no loop
    and no Color in the cut that could close one, for staggered stages (a free loop gain went unstable there; equal stages kept it)."""
    extra = (" --color-dry" if desc["lfo"]["color"] and desc["lfo"]["color"] in desc["audio_switches"] else "") + \
            "".join(f" --out-knob {m[0]}" for m in desc["audio_pots"].values()) + \
            (" --no-loop" if not desc["loop"] and desc["lfo"]["color"] not in desc["lfo"]["parts"] and len(set(desc["stage_caps"])) > 1 else "")
    return [(n, f + extra) for n, f in AP_CANDIDATES if not (desc.get("lag") and "--thump" in f)]


def ap_export(p, desc, cal):
    """The shipped modulation-lite profile from a fit (the Phase 90 exporter's layout; per-Color pairs kept when the cut has a Color
    switch). The fit's control range is in the cut's volts already."""
    two = 2 if desc["lfo"]["color"] else 1
    lfo = dict(parts=desc["lfo"]["parts"], output=desc["lfo"]["output"])
    if desc["lfo"]["color"]:
        lfo["color"] = desc["lfo"]["color"]
    out = {"kind": "modulation-lite", "lfo": lfo,
           "control": {"lo": p["control_lo"], "hi": p["control_hi"], "knots_log2_hz": p["curve_log2_hz"]} |
                      ({"attack_s": p["lag_rise_s"], "release_s": p["lag_fall_s"], "lag_gamma": p["lag_gamma"]} if p.get("lag_rise_s") or p.get("lag_fall_s") else {}),
           "stages": {"offset_log2": p["stage_offset_log2"], "nyquist_gain": p["stage_nyquist_gain"]},
           "loop": {"tap": p["tap"], "g": p["g_color_off_on"][:two], "input_gain": p["input_gain_color_off_on"][:two],
                    "highpass_hz_gain": p["loop_highpass_hz_gain_hz"][:2]},
           "in_biquad": p["in_biquad_b0b1b2a1a2"], "out_biquad": p["out_biquad_b0b1b2a1a2"],
           "dry": p["dry"][:two] if isinstance(p["dry"], list) else p["dry"],
           "thump": {"biquads": p["thump_biquads"] or [[0.0] * 5] * 3, "gain": p["thump_gain_color_off_on"][:two] if p["thump"] else [0.0] * two}}
    if p.get("v2"):
        out["stages"].update(signal_k=p["v2_k"], signal_q=p["v2_q"])
    if p.get("out_knob"):
        out["out_knob"] = dict(part=p["out_knob"], curve=p["out_knob_curve"],
                              default=next(c for c in desc["doc_parts"] if c["id"] == p["out_knob"])["values"]["pos"])
    return json.dumps(out, indent=1) + "\n"


def allpass_lite(path, ref, doc, g, desc, slug, log, timing):
    if desc["stages"] != 4:
        raise RuntimeError(f"{desc['stages']} swept stages: the all-pass fitter and the shipped profiles have four")
    if len(desc["audio_pots"]) > 1 or len(desc["audio_switches"]) > 1:
        raise RuntimeError(f"audio pots {list(desc['audio_pots'])}, audio switches {desc['audio_switches']}: the player follows one of each")
    desc["doc_parts"] = doc["components"]
    work = f"{OUT}/{slug}"
    sha = git("rev-parse", ref).decode().strip()
    build = f"{H}/.cache/livewdf-builds/{sha}"
    t = time.monotonic()
    a, b, stats = calibrate_allpass(doc, g, desc, f"{build}/livewdf_circuit_render", f"{SCR}/cal-{slug}")
    shutil.rmtree(f"{SCR}/cal-{slug}", ignore_errors=True)
    json.dump(dict(a=a, b=b, stats=stats), open(f"{work}/control-check.json", "w"), indent=1)
    timing["calibrate_s"] = round(time.monotonic() - t)
    lag = ap_lag(desc)
    # the stages start a stage capacitor's octaves apart (the fitter's stages are interchangeable, so equal starts stay equal)
    caps = desc["stage_caps"]
    offsets = [float(np.mean(np.log2(caps)) - np.log2(c)) for c in caps] if all(caps) else [0.0] * len(caps)
    log(f"  control: Full's node = {a:.5f} x cut + {b:+.5f} V" + (f"; photocell light lag: attack {lag[0]} s, release {lag[1]} s, gamma {lag[2]}" if desc.get("lag") else ""))
    t = time.monotonic()
    ap_pool(doc, desc, sha, work, int(hashlib.sha1(slug.encode()).hexdigest()[:6], 16) % 1000, log)
    timing["pool_s"] = round(time.monotonic() - t)
    log(f"  pool: {AP_STRETCHES} x 10 s in {timing['pool_s']} s")
    fits, fit_s, machines, profiles = {}, {}, {}, {}
    for name, flags in ap_candidates(desc):
        pj = f"{work}/params/{name}.json"
        if not os.path.exists(pj):
            machines[name], dt = ap_fit(work, name, flags, (a, b), log, lag, offsets)
            fit_s[name] = round(dt)
        p = json.load(open(pj))
        log(f"  fit {name}: train ESR {p['train_esr']:.4f}, left {p['train_left_db_color_0']:.1f} / {p['train_left_db_color_1']:.1f} dB (Color off / on)")
        fits[name] = pj
        profiles[name] = ap_export(p, desc, (a, b))
        open(f"{work}/{slug}-{name}.json", "w").write(profiles[name])
    timing["fit_s"], timing["fit_machine"] = fit_s, machines
    return profiles, fits


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[2] == "--cut-only":
        doc = json.loads(git("show", f"origin/main:{sys.argv[1]}"))
        print(json.dumps(describe(doc, modgraph.Graph(doc)), indent=1))
    else:
        ref = os.environ.get("AUTOMOD_REF") or git("rev-parse", "origin/main").decode().strip()
        rec = run(sys.argv[1], ref)
        print("not a modulation or delay device" if rec is None else json.dumps(rec.get("timing")))
