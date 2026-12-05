"""modgraph.py: the product's net graph (src/format/SectionDetect.cpp Graph, integration/rig 89a1232c) written out in Python, on the
nets the product resolves from the drawing (the circuit render tool's `nets` action, throwaway build NETS_BUILD), plus the
modulation cut rule autolite_mod.py uses. Supply, links, 'heard' nets (reached from the jacks, never leaving a part by a control
pin) and the oscillator groups (unheard nets whose parts drive a control pin) are the product's own rule, line for line."""
import json, os, subprocess, tempfile

NETS_BUILD = os.environ.get("NETS_BUILD", "c905914217a942816d0199dec31e578a33a6d918")
ACTIVE = {"triode", "pentode", "jfet", "mosfet", "bjt", "opamp", "idealopamp", "ca3080", "vcvs", "vca", "that2180", "dbx200",
          "dbx209", "rmsdet", "bbd", "ne570"}


def is_passive(t): return t in ("res", "cap", "ind", "diode", "varres", "ctrlres", "pot")


def is_control_pin(t, pin):
    return ((t == "photores" and pin.startswith("sense")) or (t == "vca" and pin == "control") or (t == "that2180" and pin.startswith("ec"))
            or (t == "ca3080" and pin == "bias") or (t == "dbx200" and pin in ("pi", "ni")) or (t == "bbd" and pin == "clock")
            or (t in ("jfet", "mosfet") and pin == "gate") or (t in ("triode", "pentode") and pin == "grid"))


def resolve(doc):
    """{part id: {pin: net}} and (input net, output net) as the product resolves the drawing."""
    with tempfile.TemporaryDirectory() as w:
        json.dump(doc, open(f"{w}/doc.livewdf", "w"))
        json.dump(dict(circuit=f"{w}/doc.livewdf"), open(f"{w}/cfg.json", "w"))
        r = subprocess.run([os.path.expanduser(f"~/.cache/livewdf-builds/{NETS_BUILD}/livewdf_circuit_render"), f"{w}/cfg.json", "preview",
                            f"{w}/x", "nets"], capture_output=True, text=True, env=dict(os.environ, HOME=w), check=True)
    pins, io = {}, None
    for line in r.stdout.splitlines():
        f = line.split("\t")
        if line.startswith("io "):
            io = line.split()[1:]
            continue
        pins[f[0]] = dict(kv.split("=", 1) for kv in f[2:])
    inp = next((n for n in pins.get(io[0], {}).values() if n != (doc.get("groundNode") or "0")), None)
    return pins, inp, io[1]


class Graph:
    def __init__(self, doc):
        self.doc = doc
        comps = doc["components"]
        self.ids = [c["id"] for c in comps]
        self.part = {c["id"]: c for c in comps}
        allpins, inp, outp = resolve(doc)
        self.allpins = allpins
        ground = doc.get("groundNode") or "0"
        self.ground = ground
        self.netOf = {}
        self.pins = []
        for c in comps:
            ps = []
            for pin, name in allpins.get(c["id"], {}).items():
                if name and name != ground:
                    ps.append((pin, self.netOf.setdefault(name, len(self.netOf))))
            self.pins.append(ps)
        self.netName = {v: k for k, v in self.netOf.items()}
        self.inn, self.out = self.netOf.get(inp, -1), self.netOf.get(outp, -1)
        N, P = len(self.netOf), len(comps)
        self.supply = [False] * N
        self.links = [[] for _ in range(P)]
        self.partsOn = [[] for _ in range(N)]
        self.timeVarying = [False] * P
        on = [[] for _ in range(N)]
        for i in range(P):
            for _, n in self.pins[i]:
                on[n].append(i)
        self.on = on
        typ = lambda i: comps[i]["type"]
        props = lambda i: comps[i].get("properties", {})
        vals = lambda i: comps[i].get("values", {})
        ohms = lambda i: float(vals(i).get("totalR" if typ(i) == "pot" else "maxR" if typ(i) == "varres" else "value", 0) or 0)
        farads = lambda i: float(vals(i).get("value", 0)) if typ(i) == "cap" else 0.0
        ac = lambda i: props(i).get("mode") == "AC"
        in_circuit = lambda i: typ(i) not in ("gnd", "net_label", "scope", "in", "out") and "preampOnly" not in props(i)
        cpins = lambda i: allpins.get(comps[i]["id"], {})

        def is_supply(i):
            f = vals(i).get("freq")
            return typ(i) == "rail" or (typ(i) in ("src", "isrc") and ((not ac(i) and len(self.pins[i]) < len(cpins(i)))
                                                                         or (f is not None and 45 <= float(f) <= 65)))
        self.is_supply_part = is_supply

        def passive_net(n):
            return n != self.inn and n != self.out and all(not in_circuit(i) or (is_passive(typ(i)) and typ(i) != "diode") for i in on[n])

        def filter_node(n):
            passive, held = True, False
            for i in on[n]:
                if not in_circuit(i):
                    continue
                to_supply = all(m == n or self.supply[m] for _, m in self.pins[i])
                passive = passive and is_passive(typ(i)) and typ(i) != "diode" and (
                    typ(i) != "cap" or to_supply or (farads(i) >= 1e-5 and all(passive_net(m) for _, m in self.pins[i])))
                held = held or (farads(i) >= 1e-6 and to_supply)
                for pin, m in self.pins[i]:
                    if m == n and (is_control_pin(typ(i), pin) or (typ(i) in ACTIVE and pin not in ("plate", "screen", "collector", "drain", "pos", "vcc", "vee"))):
                        return False
            return passive or held

        grow = []

        def join(n):
            if n >= 0 and n != self.inn and n != self.out and not self.supply[n]:
                self.supply[n] = True
                grow.append(n)
        for i in range(P):
            if is_supply(i):
                for _, n in self.pins[i]:
                    join(n)
        # Beyond the product's rule: a net on an active part's vcc or vee pin is a supply, even behind a small resistor and a
        # decoupling cap the filter-node rule does not accept (the Small Clone's n6 behind R32 47 ohm).
        for i in range(P):
            for pin, n in self.pins[i]:
                if pin in ("vcc", "vee"):
                    join(n)
        while grow:
            g0 = grow.pop(0)
            for i in on[g0]:
                cp = cpins(i)
                if typ(i) in ("opamp", "idealopamp") and "out" in cp and "neg" in cp and cp["out"] == cp["neg"] and "pos" in cp \
                        and self.netOf.get(cp["pos"], -1) == g0:
                    join(self.netOf.get(cp["out"], -1))
                if typ(i) == "ind" or (typ(i) in ("res", "varres") and ohms(i) <= 47e3):
                    for _, m in self.pins[i]:
                        if filter_node(m):
                            join(m)
        for i in range(P):
            if not in_circuit(i):
                continue
            cp = cpins(i)
            for pin, n in self.pins[i]:
                common = self.netOf.get(cp["in"], -1) if typ(i) == "switch_res" and pin != "in" and "in" in cp else -1
                if self.supply[n] or pin in ("vcc", "vee") or (common == self.inn and n == self.out) or (common == self.out and n == self.inn) \
                        or n in self.links[i]:
                    continue
                self.links[i].append(n)
                self.partsOn[n].append(i)
            self.timeVarying[i] = typ(i) == "bbd" or (typ(i) in ("src", "isrc") and ac(i) and not is_supply(i))
        heard = [False] * N
        stack = [self.inn, self.out]
        while stack:
            n = stack.pop()
            if n < 0 or heard[n]:
                continue
            heard[n] = True
            for i in self.partsOn[n]:
                for pin, m in self.pins[i]:
                    if not is_control_pin(typ(i), pin) and m in self.links[i]:
                        stack.append(m)
        self.product_heard = heard
        # Beyond the product's rule: a held net (a cap of 1 uF or more to ground or supply: a bias or reference node, an emitter
        # bypass) carries no signal on, so the audio is not followed through it; shared bias dividers then no longer join the
        # oscillator to the audio.
        self.held = [any(typ(i) == "cap" and farads(i) >= 1e-6 and all(m == n or self.supply[m] for _, m in self.pins[i]) for i in on[n])
                     for n in range(N)]
        heard = [False] * N
        stack = [self.inn, self.out]
        while stack:
            n = stack.pop()
            if n < 0 or heard[n]:
                continue
            heard[n] = True
            if self.held[n] and n not in (self.inn, self.out):
                continue
            for i in self.partsOn[n]:
                for pin, m in self.pins[i]:
                    if not is_control_pin(typ(i), pin) and m in self.links[i]:
                        stack.append(m)
        self.heard = heard
        grouped = [False] * N
        self.oscillators = []  # (nets, parts) of each driving group
        for start in range(N):
            if heard[start] or grouped[start]:
                continue
            group, todo, drives = [], [start], False
            grouped[start] = True
            while todo:
                n = todo.pop()
                group.append(n)
                for i in self.partsOn[n]:
                    driven = all(m != n or is_control_pin(typ(i), pin) for pin, m in self.pins[i])
                    drives = drives or (not driven and (typ(i) in ACTIVE or self.timeVarying[i]))
                    for m in self.links[i]:
                        if not heard[m] and not grouped[m]:
                            grouped[m] = True
                            todo.append(m)
            if drives:
                self.oscillators.append(group)
            for n in group:
                for i in self.partsOn[n]:
                    self.timeVarying[i] = self.timeVarying[i] or drives
        self.typ = typ

    # ---- helpers for the modulation cut ----
    def net(self, name): return self.netOf.get(name, -1)

    def pin_net(self, pid, pin):
        name = self.allpins.get(pid, {}).get(pin)
        return self.netOf.get(name, -1) if name else -1

    def controls_on(self, nets):
        """(part id, pin) of every control pin on these nets."""
        s = set(nets)
        return [(self.ids[i], pin) for i in range(len(self.ids)) for pin, n in self.pins[i] if n in s and is_control_pin(self.typ(i), pin)]
