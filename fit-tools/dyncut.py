"""dyncut.py: the product's dynamics section rule (src/format/SectionDetect.cpp detectDynamics and its Graph) in Python,
on the nets the product resolves from the drawing (modgraph.resolve), so the automatic Lite cuts where the app would.
  detect(doc) -> [dict(parts, sense nets, control net, rectifiers, gain elements)]"""
import collections, os, re, subprocess, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import modgraph  # noqa: E402  (resolve: the render tool's nets action)

PASSIVE = {"res", "cap", "ind", "diode", "varres", "ctrlres", "pot"}
ACTIVE = {"triode", "pentode", "jfet", "mosfet", "bjt", "opamp", "idealopamp", "ca3080", "vcvs", "vca", "that2180", "dbx200", "dbx209",
          "rmsdet", "bbd", "ne570"}
GAIN = {"photores", "vca", "that2180", "dbx200", "ca3080", "jfet", "mosfet", "triode", "pentode"}
OUTS = {"plate", "cathode", "screen", "collector", "emitter", "drain", "source", "out"}
INS = {"grid", "base", "gate", "pos", "neg", "in", "cathode", "emitter", "source"}


def tube(t): return t in ("triode", "pentode")


def control_pin(t, pin):
    return ((t == "photores" and pin.startswith("sense")) or (t == "vca" and pin == "control") or (t == "that2180" and pin.startswith("ec"))
            or (t == "ca3080" and pin == "bias") or (t == "dbx200" and pin in ("pi", "ni")) or (t == "bbd" and pin == "clock")
            or (t in ("jfet", "mosfet") and pin == "gate") or (tube(t) and pin == "grid"))


def out_pin(t, pin): return t in ACTIVE and pin in OUTS


def detector(t): return t in ("rmsdet", "dbx209")


def pin_names():
    """Part type -> pin names in library order (a profile addresses pins by this index)."""
    src = subprocess.run(["git", "-C", os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "show", os.environ.get("AUTODYN_REF", "origin/main") + ":src/format/PartLibrary.cpp"],
                         capture_output=True, text=True, check=True).stdout
    names = {m[1]: re.findall(r'"([^"]*)"', m[2]) for m in re.finditer(r'\{"(\w+)",\s*"[^"]*",\s*"[^"]*",\s*\{([^}]*)\}', src)}
    names["switch_res"] = ["in"] + [f"out{chr(65 + i)}" for i in range(26)]  # a stepped switch has a pin per throw (PartLibrary pinNames)
    return names


class Graph:
    def __init__(self, doc):
        self.parts = P = doc["components"]
        self.raw, inp, outp = modgraph.resolve(doc)
        self.ground = ground = doc.get("groundNode") or "0"
        self.netOf, self.pins = {}, []
        for c in P:
            self.pins.append([(pin, self.netOf.setdefault(name, len(self.netOf))) for pin, name in self.raw.get(c["id"], {}).items()
                              if name and name != ground])
        self.name = {v: k for k, v in self.netOf.items()}
        N = len(self.netOf)
        self.inn, self.out = self.netOf.get(inp, -1), self.netOf.get(outp, -1)
        typ = lambda i: P[i]["type"]
        props = lambda i: P[i].get("properties", {})
        val = lambda i, k, d=0.: float(P[i].get("values", {}).get(k, d) or 0)
        self.typ, self.props = typ, props
        on = [[] for _ in range(N)]
        for i in range(len(P)):
            for _, n in self.pins[i]:
                on[n].append(i)
        in_circuit = lambda i: typ(i) not in ("gnd", "net_label", "scope", "in", "out") and "preampOnly" not in props(i)
        ac = lambda i: props(i).get("mode") == "AC"

        def supply_part(i):
            f = P[i].get("values", {}).get("freq")
            return typ(i) == "rail" or (typ(i) in ("src", "isrc") and ((not ac(i) and len(self.pins[i]) < len(self.raw.get(P[i]["id"], {})))
                                                                       or (f is not None and 45 <= float(f) <= 65)))
        self.supply = [False] * N
        passive_net = lambda n: n not in (self.inn, self.out) and all(not in_circuit(i) or (typ(i) in PASSIVE and typ(i) != "diode") for i in on[n])

        def filter_node(n):
            passive, held = True, False
            for i in on[n]:
                if not in_circuit(i):
                    continue
                to_supply = all(m == n or self.supply[m] for _, m in self.pins[i])
                passive = passive and typ(i) in PASSIVE and typ(i) != "diode" and (
                    typ(i) != "cap" or to_supply or (self.farads(i) >= 1e-5 and all(passive_net(m) for _, m in self.pins[i])))
                held = held or (self.farads(i) >= 1e-6 and to_supply)
                for pin, m in self.pins[i]:
                    if m == n and (control_pin(typ(i), pin) or (typ(i) in ACTIVE and pin not in ("plate", "screen", "collector", "drain", "pos", "vcc", "vee"))):
                        return False
            return passive or held
        grow = collections.deque()

        def join(n):
            if n >= 0 and n not in (self.inn, self.out) and not self.supply[n]:
                self.supply[n] = True
                grow.append(n)
        for i in range(len(P)):
            if supply_part(i):
                for _, n in self.pins[i]:
                    join(n)
        while grow:
            g0 = grow.popleft()
            for i in on[g0]:
                cp = self.raw.get(P[i]["id"], {})
                if typ(i) in ("opamp", "idealopamp") and "out" in cp and "neg" in cp and cp["out"] == cp["neg"] and self.netOf.get(cp.get("pos")) == g0:
                    join(self.netOf.get(cp["out"], -1))
                if typ(i) == "ind" or (typ(i) in ("res", "varres") and self.ohms(i) <= 47e3):
                    for _, m in self.pins[i]:
                        if filter_node(m):
                            join(m)
        self.links, self.on = [[] for _ in P], [[] for _ in range(N)]
        self.varying = [False] * len(P)
        for i in range(len(P)):
            if not in_circuit(i):
                continue
            cp = self.raw.get(P[i]["id"], {})
            common = self.netOf.get(cp.get("in"), -1) if typ(i) == "switch_res" else -1
            for pin, n in self.pins[i]:
                if self.supply[n] or pin in ("vcc", "vee") or (pin != "in" and ((common == self.inn and n == self.out) or (common == self.out and n == self.inn))) \
                        or n in self.links[i]:
                    continue
                self.links[i].append(n)
                self.on[n].append(i)
            self.varying[i] = typ(i) == "bbd" or (typ(i) in ("src", "isrc") and ac(i) and not supply_part(i))
        heard, stack = [False] * N, [self.inn, self.out]
        while stack:
            n = stack.pop()
            if n < 0 or heard[n]:
                continue
            heard[n] = True
            stack += [m for i in self.on[n] for pin, m in self.pins[i] if not control_pin(typ(i), pin) and m in self.links[i]]
        grouped = [False] * N
        for s in range(N):
            if heard[s] or grouped[s]:
                continue
            group, todo, drives = [], [s], False
            grouped[s] = True
            while todo:
                n = todo.pop()
                group.append(n)
                for i in self.on[n]:
                    driven = all(m != n or control_pin(typ(i), pin) for pin, m in self.pins[i])
                    drives = drives or (not driven and (typ(i) in ACTIVE or self.varying[i]))
                    for m in self.links[i]:
                        if not heard[m] and not grouped[m]:
                            grouped[m] = True
                            todo.append(m)
            for n in group:
                for i in self.on[n]:
                    self.varying[i] = self.varying[i] or drives

    def ohms(self, i):
        t, v = self.parts[i]["type"], self.parts[i].get("values", {})
        return float(v.get("totalR" if t == "pot" else "maxR" if t == "varres" else "value", 0) or 0)

    def farads(self, i):
        return float(self.parts[i].get("values", {}).get("value", 0) or 0) if self.parts[i]["type"] == "cap" else 0.

    def rectifier(self, i):
        t, cp = self.typ(i), self.raw.get(self.parts[i]["id"], {})
        return t == "diode" or detector(t) or (tube(t) and cp.get("grid") is not None and cp.get("grid") in (cp.get("cathode"), cp.get("plate")))

    def reach(self, start, blocked, skip=None):
        seen, got, stack = set(), set(), [start]
        while stack:
            n = stack.pop()
            if n < 0 or n in seen or n in blocked:
                continue
            seen.add(n)
            for i in self.on[n]:
                if (skip is None or i not in skip) and i not in got:
                    got.add(i)
                    stack += self.links[i]
        return got

    def reaches_out(self, blocked, skip=None):
        a = self.reach(self.inn, blocked, skip)
        return any(i in a for i in self.on[self.out])


def detect(doc):
    g = Graph(doc)
    P, typ, N, C = g.parts, g.typ, len(g.netOf), len(g.parts)
    ahead = [[] for _ in range(N)]
    behind = [[] for _ in range(N)]
    adj = [[] for _ in range(N + C + 1)]
    passes = [[] for _ in range(C)]
    for i in range(C):
        if g.rectifier(i):
            continue
        for fp, a in g.pins[i]:
            for tp, b in g.pins[i]:
                if a != b and a in g.links[i] and b in g.links[i] and (typ(i) not in ACTIVE or (fp in INS and out_pin(typ(i), tp))):
                    ahead[a].append(b); behind[b].append(a); passes[i].append((a, b))
        for n in g.links[i]:
            adj[N + i].append(n); adj[n].append(N + i)
    J = N + C
    adj[J] = [g.inn, g.out]; adj[g.inn].append(J); adj[g.out].append(J)

    def flood(s, nxt):
        seen, st = set(), [s]
        while st:
            n = st.pop()
            if n not in seen:
                seen.add(n); st += nxt[n]
        return seen
    fin, tout = flood(g.inn, ahead), flood(g.out, behind)
    core = [False] * C
    disc, low, edges, clock = [0] * len(adj), [0] * len(adj), [], [0]
    sys.setrecursionlimit(100000)

    def block(u, parent):
        clock[0] += 1
        disc[u] = low[u] = clock[0]
        for v in adj[u]:
            if disc[v] == 0:
                edges.append((u, v))
                block(v, u)
                low[u] = min(low[u], low[v])
                if low[v] < disc[u]:
                    continue
                members = []
                while True:
                    e = edges.pop(); members += e
                    if e == (u, v):
                        break
                if J in members:
                    for m in members:
                        if N <= m < J:
                            core[m - N] = True
            elif v != parent and disc[v] < disc[u]:
                edges.append((u, v))
                low[u] = min(low[u], disc[v])
    block(J, -1)
    core = [core[i] and typ(i) in ACTIVE and any(a in fin and b in tout for a, b in passes[i]) for i in range(C)]
    held = lambda n: any(typ(j) == "cap" and len(g.links[j]) == 1 for j in g.on[n])
    rect_of, gain_of = collections.OrderedDict(), {}
    for r in range(C):
        if not g.rectifier(r) or not g.links[r] or g.varying[r]:
            continue
        prev, q = {}, collections.deque()
        for n in g.links[r]:
            if n not in (g.inn, g.out):
                prev[n] = -1; q.append(n)
        while q:
            f = q.popleft()
            for i in g.on[f]:
                forward = typ(i) not in ACTIVE and typ(i) != "photores"
                for pin, n in g.pins[i]:
                    if n != f:
                        continue
                    if typ(i) in GAIN and control_pin(typ(i), pin) and not g.varying[i]:
                        ctl, m = (n if detector(typ(r)) else -1), n
                        while m >= 0 and ctl < 0:
                            if held(m) or any(typ(j) == "switch_res" and any(held(k) for k in g.links[j]) for j in g.on[m]):
                                ctl = m
                            m = prev[m]
                        if ctl >= 0 and r not in rect_of.setdefault(ctl, []):
                            rect_of[ctl].append(r)
                        if ctl >= 0:
                            gain_of.setdefault(ctl, set()).add(P[i]["id"])
                    forward = forward or (typ(i) in ACTIVE and typ(i) not in GAIN and pin in INS)
                if forward:
                    for pin, m in g.pins[i]:
                        if m in g.links[i] and (typ(i) not in ACTIVE or out_pin(typ(i), pin)) and m not in (g.inn, g.out) and m not in prev:
                            prev[m] = f; q.append(m)
    found = []
    for ctl, rects in rect_of.items():
        # each rectifier's growth must keep the audio path together with what the others took: a sidechain fed from a passive
        # stretch of the audio path (the 33609 taps the T1 secondary) is otherwise eaten from both ends
        side, blocked = set(), {ctl}
        for r in rects:
            grown, tried = {r}, set()
            if not g.reaches_out(blocked, grown | side):
                continue
            fr = collections.deque(g.links[r])
            while fr:
                n = fr.popleft()
                if n in tried or n in (ctl, g.inn, g.out):
                    continue
                tried.add(n)
                trial = grown | set(g.on[n])
                if any(core[i] for i in g.on[n]) or not g.reaches_out(blocked, trial | side):
                    continue
                grown = trial
                for i in g.on[n]:
                    fr.extend(g.links[i])
            if typ(r) in ACTIVE or not any(n != ctl and any(i not in grown for i in g.on[n]) for n in g.links[r]):
                side |= grown
        side |= {i for i in range(C) if g.links[i] and all(n == ctl for n in g.links[i])}
        rectifies = any(g.rectifier(i) for i in side)
        det = any(detector(typ(i)) for i in side)
        slow = det
        for i in side:
            r = max([g.ohms(j) for n in g.links[i] for j in g.on[n] if typ(j) != "cap"] or [0.])
            slow = slow or g.farads(i) * r > 1e-3 or (len(g.links[i]) == 1 and g.farads(i) >= 1e-7)
        sense = [n for n in range(N) if n != ctl and any(i in side for i in g.on[n]) and any(i not in side for i in g.on[n])]
        parts = [i for i in sorted(side) if typ(i) not in ("in", "out") and "enabledBy" not in g.props(i)]
        if any(g.varying[i] for i in parts) or not sense or not rectifies or not slow or not g.reaches_out(blocked, side) or not parts \
                or any(set(parts) & set(f["idx"]) for f in found):
            continue
        found.append(dict(idx=parts, parts=[P[i]["id"] for i in parts], sense=[g.name[n] for n in sense], control=g.name[ctl],
                          rectifiers=[P[i]["id"] for i in rects], detector=det, gains=sorted(gain_of[ctl])))
    return g, found


LINEAR = {"res", "cap", "ind", "pot", "varres", "ctrlres", "switch_res"}
SENSING = {"vcvs": ("in",), "opamp": ("pos", "neg"), "idealopamp": ("pos", "neg"), "ca3080": ("pos", "neg", "bias"), "vca": ("control",),
           "that2180": ("ecPlus", "ecMinus"), "dbx200": ("pi", "ni")}
DRIVES = {"rail": "pos", "in": "sig", "vcvs": "out", "opamp": "out", "idealopamp": "out", "ca3080": "out", "vca": "out", "that2180": "out"}


def floating(g, kept, gone, control):
    """The kept parts that the cut leaves on an island with no ground, rail or source in it: the engine skips a part only when
    every pin is on a net of its own, so a stretch of passives the removed parts held up (Manley RDET1, FATSO R050/R051) makes
    its linear network singular. They go with the removed parts; they reach nothing, so the audio path does not change."""
    root = {}

    def find(n):
        while root.setdefault(n, n) != n:
            root[n] = root[root[n]]; n = root[n]
        return n
    ref = find(g.ground)
    find(control)
    root[find(control)] = ref
    for i, c in enumerate(g.parts):
        if i in gone or c["type"] in ("net_label", "scope"):
            continue
        pins = {pin: n for pin, n in g.raw.get(c["id"], {}).items() if n and pin not in SENSING.get(c["type"], ())}
        nets = list(pins.values())
        for n in nets[1:]:
            root[find(n)] = find(nets[0])
        if DRIVES.get(c["type"]) in pins:
            root[find(pins[DRIVES[c["type"]]])] = find(g.ground)
    return {i for i in kept if g.raw.get(g.parts[i]["id"]) and all(find(n) != find(g.ground) for n in g.raw[g.parts[i]["id"]].values() if n)}


def undriven(g, gone):
    """Gain control nets the kept parts only sense, with nothing left to set their volts."""
    sensed, driven = set(), {g.ground}
    for i, c in enumerate(g.parts):
        if i not in gone:
            for pin, n in g.raw.get(c["id"], {}).items():
                if pin not in SENSING.get(c["type"], ()):
                    driven.add(n)
                elif c["type"] in GAIN and control_pin(c["type"], pin):
                    sensed.add(n)
    return sensed - driven - {""}


def cut(doc):
    """The sidechain Lite's cut from the product's section: its nonlinear parts go (the passives stay, so the audio path sees the same
    load and the sidechain's own pots keep acting on the sense), the rail goes on the held control net, and the sense is the first
    net from the section's edge, through the kept parts, that a removed part listens on. None when the product finds no section."""
    g, found = detect(doc)
    if not found:
        return None
    d, typ = found[0], g.typ
    side = set(d["idx"])
    gone, ctl_net = {i for i in side if typ(i) not in LINEAR}, d["control"]
    # a gain element whose control the cut leaves undriven (the dbx 902's M1 behind the removed GateIToV) takes the rail itself
    sensed = undriven(g, gone | floating(g, side - gone, gone, ctl_net)) - {ctl_net}
    ctl_net = sensed.pop() if len(sensed) == 1 else ctl_net
    gone |= floating(g, side - gone, gone, ctl_net)
    listens = {n for i in gone for pin, n in g.pins[i] if pin in INS or typ(i) == "diode" or g.rectifier(i)}
    start = [g.netOf[s] for s in d["sense"]]
    seen, q = set(start), collections.deque(start)
    sense = None
    while q:
        n = q.popleft()
        if n in listens:
            sense = n
            break
        for i in g.on[n]:
            if i in side and i not in gone:
                for m in g.links[i]:
                    if m not in seen and m != g.netOf[ctl_net]:
                        seen.add(m); q.append(m)
    names = pin_names()
    kept = lambda n, prefer=(): sorted(((g.parts[i]["id"], names[typ(i)].index(pin)) for i in range(len(g.parts)) if i not in gone
                                        for pin, m in g.pins[i] if m == n and typ(i) not in ("gnd", "net_label", "in", "out", "scope")),
                                       key=lambda p: (p[0] not in prefer, p))[0]
    ctl = g.netOf[ctl_net]
    return dict(d, control=ctl_net, idx=None, removed=[g.parts[i]["id"] for i in sorted(gone)], sense_net=g.name[sense if sense is not None else start[0]],
                sense_pin=kept(sense if sense is not None else start[0]), control_pin=kept(ctl, d["gains"]),
                knobs=sorted({g.props(i).get("label") or g.parts[i]["id"] for i in side
                              if "pos" in g.parts[i].get("values", {}) and g.props(i).get("internal") != "true"}))
