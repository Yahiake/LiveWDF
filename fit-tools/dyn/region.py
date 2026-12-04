"""Netlist helpers: pin nets of a .livewdf and the sidechain region between a control and a sense net."""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from docgeom import FRAMES, pin_at


def netlist(d):
    par = {}
    def f(a):
        while par.setdefault(a, a) != a:
            a = par[a]
        return a
    def u(a, b): par[f(a)] = f(b)
    segs = []
    for w in d["wires"]:
        p = [(round(q["x"]), round(q["y"])) for q in w["points"]]
        for a, b in zip(p, p[1:]):
            u(a, b); segs.append((a, b))
    pins = {}
    for c in d["components"]:
        for i in range(len(FRAMES.get(c["type"], []))):
            pins[(c["id"], i)] = pin_at(c, i); f(pins[(c["id"], i)])
    on = lambda p, a, b: (a[0] == b[0] == p[0] and min(a[1], b[1]) <= p[1] <= max(a[1], b[1])) or \
        (a[1] == b[1] == p[1] and min(a[0], b[0]) <= p[0] <= max(a[0], b[0]))
    for p in set(pins.values()) | {a for s in segs for a in s}:
        for a, b in segs:
            if on(p, a, b):
                u(p, a)
    gnd = {f(pins[(c["id"], 0)]) for c in d["components"] if c["type"] == "gnd"}
    pn = {k: ("GND" if f(v) in gnd else f(v)) for k, v in pins.items()}
    nets = {}
    for (pid, i), n in pn.items():
        nets.setdefault(n, []).append((pid, i))
    return pn, nets


def region(d, seeds, stop_parts=(), stop_nets=()):
    """Parts reachable from the seed parts across nets, not crossing GND, supply rails, the stop nets or stop parts."""
    pn, nets = netlist(d)
    types = {c["id"]: c["type"] for c in d["components"]}
    supply = {n for n, m in nets.items() if any(types[p] in ("rail",) for p, _ in m)}
    stop = set(stop_nets) | supply | {"GND"}
    seen, todo = set(), list(seeds)
    while todo:
        p = todo.pop()
        if p in seen or p in stop_parts:
            continue
        seen.add(p)
        for (q, i), n in pn.items():
            if q == p and n not in stop:
                todo += [r for r, _ in nets[n] if r not in seen]
    return seen


def net_of(d, part, pin):
    return netlist(d)[0][(part, pin)]


def dangling(d, removed):
    """Parts left with a pin on a net no other kept part touches (rails count), pruned until none remain."""
    pn, nets = netlist(d)
    removed = set(removed)
    types = {c["id"]: c["type"] for c in d["components"]}
    while True:
        extra = set()
        for (p, i), n in pn.items():
            if p in removed or types[p] == "gnd" or n == "GND":
                continue
            if not [q for q, _ in nets[n] if q != p and q not in removed]:
                extra.add(p)
        # A supply rail alone on its net after its op-amp went.
        if not extra:
            return sorted(removed)
        removed |= extra
