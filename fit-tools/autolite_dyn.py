#!/usr/bin/env python3
"""autolite_dyn.py: the automatic Lite for dynamics devices (compressors, limiters, gates, de-essers), no per-device setting.
The cut is the product's own dynamics section (dyncut.py = SectionDetect.cpp): its nonlinear parts go, its passives stay, a rail
holds the control net and the fitted sidechain reads the deepest sense net whose voltage the removal leaves alone (measured).
Which knob sets which law is measured too (rest, steady, rise and fall of the control at each knob's ends). Pool: the repo
generator's all-knobs pieces, or POOL-SPEC rule 14's continuous stretches when the measured release outlasts a piece. Fit:
the plugin's own sidechain (DynamicsLight::process) in torch against the exact control, the loss in dB of the gain element's
measured static law. Then every shape is scored with autolite's uniform scorer through the plugin (Preview) against the shipped
Lite, picked by autolite's joint rule, costed with --slot-costs, and recorded in lites.sqlite3.
  autolite_dyn.py <slug | document path> [--classify] [--shape sidechain|whole]      (torch python)
  classify(slug) -> the derived cut;  fit(slug) -> record;  run(path, ref) -> record (autolite.py's router)"""
import collections, ctypes, glob, hashlib, json, math, os, re, shutil, subprocess, sys, time
import numpy as np

H = os.path.expanduser("~")
DATA = f"{H}/Documents/livewdf-power-profile-data"
OUT = f"{DATA}/automatic-dynamics-2026-12-04"
REPO = f"{H}/development/LiveWDF"
PY = f"{H}/development/rpi-pedal-buildroot/.venv/bin/python"
HERE = os.path.dirname(os.path.abspath(__file__))
SCR = os.environ.get("AUTODYN_SCRATCH", "/tmp/claude-1000/-home-jopdorp-development-LiveWDF/a6a902b2-1f41-4c92-ae41-1c29c02dcdef/scratchpad/autodyn/run")
sys.path[:0] = [HERE, f"{DATA}/fit-tools"]
import dyncut  # noqa: E402

RATE, PIECE, LEAD = 48000, 32768, 8192
STRETCH, STRETCHES = 480000, 40      # rule 14 exception as the modulation Lites use it: continuous 10 s stretches, knobs per stretch by rule 8
LAWS = ("attack", "release", "gain", "peak_gain", "quiescent")
KNOTS = [0., .02, .05, .1, .2, .4, .8, 1.6, 3.2, 6.4]
RECIPE = "50 L-BFGS iterations on 256 pieces (or every stretch), then 1000 Adam steps, batch 16, lr 0.01"


def git(*a):
    return subprocess.run(["git", "-C", REPO, *a], capture_output=True, check=True).stdout


def bench_sha():
    return git("rev-parse", os.environ.get("AUTODYN_BENCH", "dc66c8fd")).decode().strip()


def ref_sha():
    return git("rev-parse", os.environ.get("AUTODYN_REF", "origin/integration/rig")).decode().strip()


def slugify(s):
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")


def doc_path(slug_or_path, ref):
    if slug_or_path.endswith(".livewdf"):
        return slug_or_path
    files = [f for f in git("ls-tree", "-r", "--name-only", ref, "schematics").decode().splitlines() if f.endswith(".livewdf")]
    return next(f for f in files if slugify(os.path.basename(f)[:-8]) == slug_or_path or slugify(json.loads(git("show", f"{ref}:{f}"))["name"]) == slug_or_path)


def shipped_file(doc):
    return doc.get("powerAmpProfile") or next(((s.get("model") or {}).get("file") for s in doc.get("profileSections") or []
                                               if s.get("type") == "dynamics"), None)


# ---------------------------------------------------------------- 1. the cut
def classify(slug, ref=None):
    """What the hand setups (cfg.py) wrote per device, derived from the drawing: cut, sense and control pins, detector, gain element,
    the knobs the cut takes over, and the control net's RC start times."""
    ref = ref or ref_sha()
    path = doc_path(slug, ref)
    doc = json.loads(git("show", f"{ref}:{path}"))
    c = dyncut.cut(doc)
    if c is None:
        return None
    g, _ = dyncut.detect(doc)
    ctl = g.netOf[c["control"]]
    caps = [g.farads(i) for i in g.on[ctl] if g.typ(i) == "cap"]
    res = [g.ohms(i) for i in g.on[ctl] if g.typ(i) in ("res", "pot", "varres")]
    rc = sum(caps) * max(res) if caps and res else None
    kinds = collections.Counter(g.typ(i) for i in range(len(g.parts)) if g.parts[i]["id"] in c["rectifiers"])
    gain_types = sorted({g.typ(g.parts.index(next(p for p in g.parts if p["id"] == x))) for x in c["gains"]})
    return dict(path=path, slug=slugify(os.path.basename(path)[:-8]), removed=c["removed"], sense=list(c["sense_pin"]), control=list(c["control_pin"]),
                sense_net=c["sense_net"], edge=c["sense"], control_net=c["control"], members=len(c["parts"]),
                detector="closed-form" if c["detector"] else "+".join(sorted(kinds)), gain=gain_types, knobs=c["knobs"],
                control_rc_s=rc, senses=len(c["sense"]), gains=len(c["gains"]))


# ---------------------------------------------------------------- 2. renders
def al():
    """autolite (read-only): the bench render, the uniform scorer, the joint rule, litesdb."""
    argv, sys.argv = sys.argv, sys.argv[:1]
    import autolite
    sys.argv = argv
    autolite.SCR = f"{SCR}/al"
    os.makedirs(autolite.SCR, exist_ok=True)
    return autolite


FRAMES = None


def pin_xy(part, index):
    global FRAMES
    if FRAMES is None:
        src = git("show", "origin/integration/rig:src/format/PartLibrary.cpp").decode()
        FRAMES = {m[1]: [(int(a), int(b)) for a, b in re.findall(r"\{(-?\d+),\s*(-?\d+)\}", m[2])] for m in re.finditer(
            r'\{"(\w+)",\s*"[^"]*",\s*"[^"]*",\s*\{[^}]*\},\s*\{[^}]*\},\s*\{((?:\{-?\d+,\s*-?\d+\},?\s*)*)\}', src)}
    ox, oy = FRAMES[part["type"]][index]
    v = part.get("visual", {})
    px, py = (-ox if v.get("flipped") else ox), oy
    for _ in range((int(v.get("rotation", 0)) // 90) & 3):
        px, py = -py, px
    return round(v["x"]) + px, round(v["y"]) + py


def probe(doc, pid, pin):
    """The document with OUT moved onto (part, pin index) at 1 V full scale: the bench output is that net's volts."""
    d = json.loads(json.dumps(doc))
    out = next(p for p in d["components"] if p["type"] == "out")
    x, y = pin_xy(next(p for p in d["components"] if p["id"] == pid), pin)
    ox, oy = FRAMES["out"][0]
    out["visual"].update(x=x - ox, y=y - oy, rotation=0, flipped=False)
    out["values"], out["properties"] = {"fullScaleVolts": 1.0}, {}
    return d


def plain(doc):
    d = json.loads(json.dumps(doc))
    d.pop("powerAmpProfile", None); d.pop("profileSections", None)
    return d


def constant(c, volts):
    """A sidechain profile that holds the rail at fixed volts: the cut as the plugin plays it, open loop."""
    return json.dumps(dict(format="livewdf-dynamics-light", version=1, sample_rate=RATE, removed=c["removed"],
                           sense=dict(part=c["sense"][0], pin=c["sense"][1]), control=dict(part=c["control"][0], pin=c["control"][1]),
                           quiescent_volts=float(volts), knots=[0.], slopes=[0.], clip_volts=1., diode_volts=.6))


def render(A, doc, x, sets, reset, lite=False, profile=None, tag="r"):
    """[setting, samples] bench Preview renders of x per knob setting, each from its settled state."""
    g = A.sp.groups(doc)
    flags = ["--set", "lite_dynamics", "2" if lite else "0"]
    profs = None
    if profile is not None:
        fname = f"autodyn-{hashlib.sha1(profile.encode()).hexdigest()[:10]}.json"
        doc, profs = A.with_model(plain(doc), "dynamics", "dynamics", fname), {fname: profile}
    out = f"{A.SCR}/{tag}-{os.getpid()}-{time.monotonic_ns()}.f32"
    y, _ = A.render(A.bench(bench_sha()), doc, x, g, sets, reset, flags, out, profs)
    os.remove(out)
    return y.reshape(len(sets), -1).astype(np.float64)


def stimulus():
    """Role probe: silence, a soft and a loud 1 kHz burst, a loud 150 Hz burst, each followed by 2 s of silence."""
    t = np.arange(int(.6 * RATE)) / RATE
    burst = lambda a, f: a * np.sin(2 * np.pi * f * t) * np.minimum(1, np.minimum(t, t[::-1]) / .002)
    z = lambda s: np.zeros(int(s * RATE))
    parts = [z(.5), burst(.03, 1000), z(2.), burst(.5, 1000), z(2.), burst(.5, 150), z(2.)]
    marks = np.cumsum([0] + [len(p) for p in parts])
    return np.concatenate(parts).astype(np.float32), marks


def measure(c, marks):
    """rest, steady (loud 1 kHz), steady at 150 Hz, rise and fall seconds of a control trace."""
    rest = np.median(c[marks[0] + 4800:marks[1]])
    on, off = marks[3], marks[4]
    steady = np.median(c[off - 4800:off])
    low = np.median(c[marks[6] - 4800:marks[6]])
    span = steady - rest
    if abs(span) < 1e-6:
        return dict(rest=rest, steady=steady, low=low, rise=0., fall=0.)
    frac = (c - rest) / span
    rise = (np.argmax(frac[on:off] > .63) or 1) / RATE
    after = frac[off:marks[5]]
    fall = (np.argmax(after < .37) if (after < .37).any() else len(after)) / RATE
    return dict(rest=rest, steady=steady, low=low, rise=rise, fall=fall)


def roles(A, doc, c, rest, work):
    """Per knob the law it sets, measured on the exact control at the knob's ends (others at default); a knob that still moves the
    sense in the cut with the rail held at rest acts through the kept circuit and needs no law. Also the measured times."""
    x, marks = stimulus()
    knobs = list(A.sp.groups(doc))
    sets = [("default", {})] + [(f"{k}-{v}", {k: v}) for k in knobs for v in (0., 1.)]
    ctl = render(A, probe(plain(doc), *c["control"]), x, sets, len(x), tag="ctl")
    sen = render(A, probe(plain(doc), *c["sense"]), x, sets, len(x), True, constant(c, rest), "sen")
    np.save(f"{work}/roles-control.npy", ctl.astype(np.float32)); np.save(f"{work}/roles-sense.npy", sen.astype(np.float32))
    m = [measure(r, marks) for r in ctl]
    swing = max(abs(v["steady"] - v["rest"]) for v in m) or 1.
    db = lambda r: 10 * np.log10((r[marks[3]:marks[4]] ** 2).mean() + 1e-20)
    out, taken = {}, set()
    scores = []
    for j, k in enumerate(knobs):
        a, b = m[1 + 2 * j], m[2 + 2 * j]
        carried = abs(db(sen[1 + 2 * j]) - db(sen[2 + 2 * j])) > 1.
        lg = lambda u, v: abs(math.log(max(u, 2e-5) / max(v, 2e-5)))
        s = dict(quiescent=abs(a["rest"] - b["rest"]) / swing * 4, gain=abs(a["steady"] - b["steady"]) / swing * 2,
                 attack=lg(a["rise"], b["rise"]), release=lg(a["fall"], b["fall"]),
                 peak_gain=abs((a["low"] - a["rest"]) - (b["low"] - b["rest"]) - (a["steady"] - b["steady"])) / swing * 2)
        scores.append((k, carried, s))
    for k, carried, s in sorted(scores, key=lambda r: -max(r[2].values())):
        if carried:
            out[k] = "sense"
            continue
        law = next((l for l, v in sorted(s.items(), key=lambda kv: -kv[1]) if l not in taken and v > .1), None)
        out[k] = law or "none"
        taken.add(law)
    return out, m, scores


def gain_law(A, doc, c, lo, hi, n=16):
    """The gain element's static law: output dB of a soft 1 kHz tone through the cut with the rail held at each of n volts."""
    t = np.arange(int(.5 * RATE)) / RATE
    x = (.02 * np.sin(2 * np.pi * 1000 * t)).astype(np.float32)
    volts = np.linspace(lo, hi, n)
    db = [10 * np.log10((render(A, doc, x, [("default", {})], len(x), True, constant(c, v), "law")[0, -RATE // 8:] ** 2).mean() + 1e-20)
          for v in volts]
    return volts, np.array(db)


def sense_choice(A, doc, cl, work):
    """The deepest candidate net (from the section edge, through kept parts) whose voltage in the cut, rail at rest, stays within
    1 dB of Full's at a soft level: what the fitted sidechain reads must be what Full's sidechain saw."""
    g, found = dyncut.detect(doc)
    d = found[0]
    side, gone = set(d["idx"]), {i for i in d["idx"] if g.typ(i) not in dyncut.LINEAR}
    ctl = g.netOf[d["control"]]
    order, seen, q = [], set(), collections.deque(g.netOf[s] for s in d["sense"])
    seen |= set(q)
    while q:
        n = q.popleft()
        order.append(n)
        for i in g.on[n]:
            if i in side and i not in gone:
                for m in g.links[i]:
                    if m not in seen and m != ctl:
                        seen.add(m); q.append(m)
    names = dyncut.pin_names()
    pin = lambda n: sorted((g.parts[i]["id"], names[g.typ(i)].index(p)) for i in range(len(g.parts)) if i not in gone
                           for p, m in g.pins[i] if m == n and g.typ(i) not in ("gnd", "net_label", "in", "out", "scope"))[0]
    t = np.arange(RATE) / RATE
    x = (.01 * (np.sin(2 * np.pi * 150 * t) + np.sin(2 * np.pi * 1000 * t) + np.sin(2 * np.pi * 4000 * t))).astype(np.float32)
    rest = float(np.median(render(A, probe(plain(doc), *cl["control"]), x, [("default", {})], len(x), tag="rest")[0, RATE // 2:]))
    best, rows = None, []
    for n in order[:8]:
        p = pin(n)
        full = render(A, probe(plain(doc), *p), x, [("default", {})], len(x), tag="sf")[0, RATE // 2:]
        lite = render(A, probe(plain(doc), *p), x, [("default", {})], len(x), True, constant(dict(cl, sense=list(p)), rest), "sl")[0, RATE // 2:]
        ac = lambda y: y - y.mean()
        miss = 10 * np.log10(((ac(lite) - ac(full)) ** 2).mean() / ((ac(full) ** 2).mean() + 1e-30) + 1e-12)
        rows.append((g.name[n], p, round(float(miss), 1)))
        if miss < -20 and (ac(full) ** 2).mean() > 1e-12:
            best = p
    json.dump(dict(rest=rest, candidates=rows), open(f"{work}/sense.json", "w"), indent=1)
    return (list(best) if best else cl["sense"]), rest, rows


# ---------------------------------------------------------------- 3. pool
def gen_pool():
    A = al()
    d = A.tools()
    sys.path.insert(0, d)
    import gen_pool as gp, verify_pool as vp
    return gp, vp


def split_render(gp, bench, docpath, ctl, x, pos, L, work):
    """gen_pool's render in two halves at once (its own two-job split)."""
    from concurrent.futures import ThreadPoolExecutor
    rows = np.array_split(np.arange(len(pos)), 2)
    X = x.reshape(len(pos), L)
    with ThreadPoolExecutor(2) as ex:
        ys = list(ex.map(lambda k: gp.render(bench, docpath, ctl, X[rows[k]].ravel(), pos[rows[k]], [()], f"{work}{k}", L)[0], range(2)))
    return np.concatenate(ys)


def pool(A, path, doc, c, work, stretches, log):
    """The training set: the repo generator's all-knobs device pool (or rule 14's stretches) plus the exact sense and control volts
    of the same pieces at the same knobs."""
    gp, vp = gen_pool()
    kind = "stretches" if stretches else "pieces"
    p = f"{OUT}/pools/{slugify(os.path.basename(path)[:-8])}-{kind}"
    if os.path.exists(f"{p}/control.f32"):
        return p
    bench = A.bench(bench_sha())
    if not stretches:
        if not os.path.exists(f"{p}/README.txt"):
            r = subprocess.run([PY, f"{os.path.dirname(gp.__file__)}/gen_pool.py", "device", path, bench, p], capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(r.stderr[-400:])
        L = PIECE
    else:
        L = STRETCH
        os.makedirs(p, exist_ok=True)
        pd = plain(doc)
        json.dump(pd, open(f"{p}/doc.livewdf", "w"))
        _, ctl = gp.controls(pd, "device")
        sig = gp.signal()
        dead = gp.probe(bench, f"{p}/doc.livewdf", ctl, (), sig, f"{p}/probe")
        ctl = [k for k in ctl if k["name"] not in dead]
        pos = gp.sample(ctl, STRETCHES)
        starts = np.random.default_rng(gp.START_SEED).integers(0, len(sig) - L, STRETCHES)
        x = np.concatenate([sig[s:s + L] for s in starts])
        y = split_render(gp, bench, f"{p}/doc.livewdf", ctl, x, pos, L, f"{p}/work")
        os.remove(f"{p}/doc.livewdf")
        gp.write(p, x, y, starts, f"device pool of {path}, {STRETCHES} continuous stretches of {L} samples: POOL-SPEC rule 14 exception (the measured "
                 f"release outlasts a piece), every other rule as gen_pool.py (rule 8 knob draws, rule 9 level knobs, seeds {gp.KNOB_SEED}/{gp.LEVEL_SEED}/{gp.START_SEED}).\n"
                 f"Document {ref_sha()}; bench {bench}\nNo effect: {', '.join(dead) or 'none'}\n", ("", pos, ctl))
        vp.PIECE = L
        if (bad := vp.problem(p)):
            raise RuntimeError(f"stretch pool fails verify_pool: {bad}")
    ctl = json.load(open(f"{p}/controls.json"))
    pos = np.load(f"{p}/positions.npy")
    x = np.fromfile(f"{p}/input.f32", "<f4")
    for name, pin in (("sense", c["sense"]), ("control", c["control"])):
        dst = f"{p}/{name}.f32"
        if os.path.exists(dst):
            continue
        json.dump(probe(plain(doc), *pin), open(f"{work}/probe-{name}.livewdf", "w"))
        y = split_render(gp, bench, f"{work}/probe-{name}.livewdf", ctl, x, pos, L, f"{work}/w-{name}")
        y.astype("<f4").tofile(dst + ".tmp"); os.replace(dst + ".tmp", dst)
    log(f"  pool {p} ({kind})")
    return p


# ---------------------------------------------------------------- 4. the fit
def kernels():
    so = f"{SCR}/dynkern.so"
    if not os.path.exists(so):
        os.makedirs(SCR, exist_ok=True)
        subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-o", so, f"{HERE}/dyn/dynkern.c"], check=True)
    return ctypes.CDLL(so)


def model(torch, K, laws, start, pol):
    """DynamicsLight::process in torch: high-pass, peak, gain into a tanh clip, soft diode, attack/release detector, monotone map.
    laws: {law: knob column or None}; a knob law is a 17-point table between which the plugin moves geometrically."""
    P = ctypes.POINTER(ctypes.c_double)
    ptr = lambda a: ctypes.cast(a.data_ptr(), P)

    class Biquad(torch.autograd.Function):
        @staticmethod
        def forward(ctx, x, c):
            x, c = x.contiguous(), c.contiguous()
            y = torch.empty_like(x)
            K.biquad_fwd(ptr(x), ptr(y), ptr(c), *x.shape)
            ctx.save_for_backward(x, y, c)
            return y

        @staticmethod
        def backward(ctx, lam):
            x, y, c = ctx.saved_tensors
            dx, dc = torch.empty_like(x), torch.empty_like(c)
            K.biquad_bwd(ptr(x), ptr(y), ptr(c), ptr(lam.contiguous()), ptr(dx), ptr(dc), *x.shape)
            return dx, dc

    class Smooth(torch.autograd.Function):
        @staticmethod
        def forward(ctx, t, down, up, g0):
            t = t.contiguous()
            g = torch.empty_like(t)
            K.smooth_fwd(ptr(t), ptr(g), ptr(down.contiguous()), ptr(up.contiguous()), ptr(g0.contiguous()), *t.shape)
            ctx.save_for_backward(t, g, down, up, g0)
            return g

        @staticmethod
        def backward(ctx, lam):
            t, g, down, up, g0 = ctx.saved_tensors
            dt, dd, du = torch.empty_like(t), torch.empty_like(down), torch.empty_like(up)
            K.smooth_bwd(ptr(t), ptr(g), ptr(down.contiguous()), ptr(up.contiguous()), ptr(g0.contiguous()), ptr(lam.contiguous()),
                         ptr(dt), ptr(dd), ptr(du), *t.shape)
            return dt, dd, du, None

    def rbj(high, f, q, db):
        w = 2 * math.pi * torch.clamp(f, max=.45 * RATE) / RATE
        cw, alpha, A = torch.cos(w), torch.sin(w) / (2 * q), 10 ** (db / 40)
        b = [(1 + cw) / 2, -(1 + cw), (1 + cw) / 2] if high else [1 + alpha * A, -2 * cw, 1 - alpha * A]
        a = [1 + alpha, -2 * cw, 1 - alpha] if high else [1 + alpha / A, -2 * cw, 1 - alpha / A]
        return torch.stack([b[0] / a[0], b[1] / a[0], b[2] / a[0], a[1] / a[0], a[2] / a[0]], -1)

    class Side(torch.nn.Module):
        def __init__(self):
            super().__init__()
            d = lambda v: torch.nn.Parameter(torch.tensor(float(v), dtype=torch.float64))
            self.hp_f, self.hp_q, self.pk_f, self.pk_q = d(math.log(30.)), d(math.log(.707)), d(math.log(1000.)), d(math.log(.7))
            self.clip, self.diode = d(math.log(start["clip"])), d(start["diode"])
            self.slopes = torch.nn.Parameter(torch.full((len(KNOTS),), math.log(math.expm1(start["slope"])), dtype=torch.float64))
            self.q0 = d(start["quiescent"])
            self.tab = torch.nn.ParameterDict({l: torch.nn.Parameter(torch.full((17 if laws.get(l) is not None else 1,), math.log(start[l]),
                                                                                dtype=torch.float64)) for l in LAWS if l != "quiescent" or l in laws})

        def law(self, l, pos):
            t = self.tab[l]
            if len(t) == 1:
                return torch.exp(t[0]).expand(pos.shape[0])
            s = pos[:, laws[l]].clamp(0, 1) * 16
            i = torch.clamp(s.floor().long(), max=15)
            return torch.exp(t[i] + (t[i + 1] - t[i]) * (s - i))

        def forward(self, u, pos):
            B = u.shape[0]
            u = torch.cat([u[:, :1], u[:, :-1]], 1)
            u = u - u[:, :1]
            hp = rbj(True, torch.exp(self.hp_f), torch.exp(self.hp_q), torch.tensor(0.)).expand(B, 5)
            pk = rbj(False, torch.exp(self.pk_f).expand(B), torch.exp(self.pk_q).expand(B), 20 * torch.log10(self.law("peak_gain", pos)))
            x = Biquad.apply(Biquad.apply(u, hp), pk)
            clip = torch.exp(self.clip)
            v = clip * torch.tanh(self.law("gain", pos)[:, None] * x / clip)
            r = torch.nn.functional.softplus(torch.sqrt(v * v + 1e-8) - self.diode.clamp(min=0.), beta=20.)
            mix = lambda s: -torch.expm1(-1 / (RATE * s))
            lvl = Smooth.apply(r, mix(self.law("release", pos)), mix(self.law("attack", pos)), torch.zeros(B, dtype=torch.float64))
            q = self.law("quiescent", pos)[:, None] if "quiescent" in self.tab else self.q0
            c = q + torch.zeros_like(lvl)
            sl = pol * torch.nn.functional.softplus(self.slopes)
            for j, k in enumerate(KNOTS):
                c = c + sl[j] * torch.clamp(lvl - k, min=0, max=(KNOTS[j + 1] - k) if j + 1 < len(KNOTS) else 1e300)
            return c

        def export(self, names):
            f = lambda t: float(t.detach())
            out = dict(highpass=dict(hz=math.exp(f(self.hp_f)), q=math.exp(f(self.hp_q))), peak=dict(hz=math.exp(f(self.pk_f)), q=math.exp(f(self.pk_q))),
                       clip_volts=math.exp(f(self.clip)), diode_volts=max(f(self.diode), 0.), diode_sharpness=20.0, quiescent_volts=f(self.q0),
                       knots=KNOTS, slopes=[float(x) for x in pol * torch.nn.functional.softplus(self.slopes).detach()])
            for l, t in self.tab.items():
                out[l] = dict(knob=names[laws[l]] if len(t) > 1 else "", values=[math.exp(float(v)) for v in t.detach()])
            if "quiescent" in self.tab:
                out["quiescent_volts"] = out["quiescent"]["values"][len(out["quiescent"]["values"]) // 2]
            return out
    return Side()


def fit_sidechain(p, laws, start, pol, law_v, law_db, work, log):
    import torch
    torch.set_num_threads(int(os.environ.get("AUTODYN_THREADS", "4")))
    K = kernels()
    ctl = json.load(open(f"{p}/controls.json"))
    pos = torch.from_numpy(np.load(f"{p}/positions.npy").astype(np.float64))
    n = pos.shape[0]
    u = torch.from_numpy(np.fromfile(f"{p}/sense.f32", "<f4").astype(np.float64)).reshape(n, -1)
    c = torch.from_numpy(np.fromfile(f"{p}/control.f32", "<f4").astype(np.float64)).reshape(n, -1)
    L = u.shape[1]
    lv, ld = torch.from_numpy(law_v), torch.from_numpy(np.maximum(law_db, law_db.max() - 60))
    edge = ((ld[1] - ld[0]) / (lv[1] - lv[0]), (ld[-1] - ld[-2]) / (lv[-1] - lv[-2]))

    def h(v):
        i = torch.clamp(torch.searchsorted(lv, v.contiguous()), 1, len(lv) - 1)
        t = (v - lv[i - 1]) / (lv[i] - lv[i - 1])
        y = ld[i - 1] + t * (ld[i] - ld[i - 1])
        return torch.where(v < lv[0], ld[0] + .1 * edge[0] * (v - lv[0]), torch.where(v > lv[-1], ld[-1] + .1 * edge[1] * (v - lv[-1]), y))
    hc = h(c)
    m = model(torch, K, laws, start, pol)
    warm, span = (LEAD, L - LEAD) if L == PIECE else (2 * RATE, RATE)
    gen = torch.Generator().manual_seed(3)

    def batch(rows, starts):
        ui = torch.stack([u[r, s:s + warm + span] for r, s in zip(rows, starts)])
        out = h(m(ui, pos[rows]))[:, warm:]
        tgt = torch.stack([hc[r, s + warm:s + warm + span] for r, s in zip(rows, starts)])
        return ((out - tgt) ** 2).mean()

    def draw(k):
        rows = torch.randint(0, n, (k,), generator=gen).tolist()
        starts = [0] * k if L == PIECE else torch.randint(0, L - warm - span, (k,), generator=gen).tolist()
        return rows, starts
    t0 = time.monotonic()
    fixed = draw(256 if L == PIECE else 64)
    opt = torch.optim.LBFGS(m.parameters(), lr=.5, max_iter=50, line_search_fn="strong_wolfe")

    def closure():
        opt.zero_grad()
        loss = batch(*fixed)
        loss.backward()
        return loss
    l0 = float(closure())
    opt.step(closure)
    l1 = float(batch(*fixed))
    adam = torch.optim.Adam(m.parameters(), lr=.01)
    for step in range(1000):
        adam.zero_grad()
        loss = batch(*draw(16))
        loss.backward()
        adam.step()
        if step % 200 == 0:
            log(f"    adam {step} loss {float(loss):.3f} dB^2")
    with torch.no_grad():
        l2 = float(batch(*fixed))
    log(f"    fit: L-BFGS {l0:.2f} -> {l1:.2f}, Adam -> {l2:.2f} dB^2 (gain-law dB, scored part), {time.monotonic() - t0:.0f} s")
    return m.export([k["name"] for k in ctl]), dict(loss_start=l0, loss_lbfgs=l1, loss=l2, seconds=time.monotonic() - t0)


# ---------------------------------------------------------------- 5. scoring, cost, records
def score(A, doc, slug, models, log):
    """Every model through the plugin (Preview) against Full on the 8 validation inputs, at default and every knob's ends:
    autolite's uniform scorer and its summary; the pick by its joint rule (the shipped Lite holds unless beaten)."""
    import csv
    g = A.sp.groups(doc)
    _, sets = A.settings("dynamics", doc, list(g))
    sdir = f"{OUT}/fits/{slug}/scores"
    os.makedirs(sdir, exist_ok=True)
    x_in = {k: np.fromfile(v, "<f4") for k, v in A.sp.INPUTS.items()}
    refs = {}
    for name, x in x_in.items():
        p = f"{OUT}/data/{slug}/ref-{name}.f32"
        meta = dict(sets=[s[0] for s in sets], bench=A.bench(bench_sha()), circuit=A.circuit(doc))
        if os.path.exists(p + ".json") and json.load(open(p + ".json")) == meta:
            refs[name] = np.fromfile(p, "<f4").reshape(len(sets), -1); continue
        os.makedirs(os.path.dirname(p), exist_ok=True)
        refs[name] = render(A, plain(doc), x, sets, len(x), tag="ref").astype(np.float32)
        refs[name].tofile(p); json.dump(meta, open(p + ".json", "w"))
    scored = {}
    for mname, text in models.items():
        key = hashlib.sha1((text + json.dumps(sets)).encode()).hexdigest()
        f = f"{sdir}/{mname}.csv"
        if os.path.exists(f + ".sha") and open(f + ".sha").read() == key:
            scored[mname] = A.summarize(list(csv.DictReader(open(f)))); continue
        rows = []
        for inp, x in x_in.items():
            y = render(A, doc, x, sets, len(x), True, text, "lite")
            for i, (sn, _) in enumerate(sets):
                rows.append(dict(candidate=mname, setting=sn, input=inp, **A.sp.segments_metrics(refs[inp][i], y[i].astype(np.float32))))
        with open(f, "w", newline="") as fh:
            w = csv.DictWriter(fh, list(rows[0])); w.writeheader(); w.writerows(rows)
        open(f + ".sha", "w").write(key)
        scored[mname] = A.summarize(rows)
    best = A.pick(scored)
    for n, v in scored.items():
        log(f"  {'*' if n == best else ' '} {n:10s} mel {v['mel']:5.1f}  worst level {v['worst']:5.2f} ({v['worst_at']})  left {v['left']:6.1f}"
            + (f"  joint vs shipped {A.joint(v, scored['shipped']):+.2f}" if "shipped" in scored and n != "shipped" else ""))
    return scored, best


def cost(A, doc, text, slug):
    """Laptop bench, block 128, Preview, take 143950: this device's slot cost per block (p50, p99.9 in us) on Full and on the Lite."""
    import soundfile as sf
    wav = f"{SCR}/take-143950.wav"
    if not os.path.exists(wav):
        sf.write(wav, np.fromfile(A.sp.INPUTS["take-143950"], "<f4"), RATE, subtype="FLOAT")
    out = {}
    for mode, lite in (("full", False), ("lite", True)):
        d = A.with_model(plain(doc), "dynamics", "dynamics", f"autodyn-cost-{slug}.json") if lite else plain(doc)
        home = f"{SCR}/cost-home"
        os.makedirs(home, exist_ok=True)
        fac = glob.glob(f"{home}/**/Factory/power-profiles", recursive=True)
        json.dump(d, open(f"{SCR}/cost-{slug}.livewdf", "w"))
        if lite and fac:
            open(f"{fac[0]}/autodyn-cost-{slug}.json", "w").write(text)
        r = subprocess.run(["livewdf-slot", "render", "env", f"HOME={home}", "taskset", "-c", A.CORES, "nice", "-n", "19", A.bench(bench_sha()),
                            f"{SCR}/cost-{slug}.livewdf", "--wav", wav, "--block", "128", "--live-preview", "--slot-costs",
                            "--set", "lite_dynamics", "2" if lite else "0"], capture_output=True, text=True)
        if lite and not fac:  # the first run unpacked the factory folder: run again with the profile in it
            return cost(A, doc, text, slug)
        out[mode] = r.stdout[-1500:]
    return out


def litesdb(A, *a):
    return A.litesdb(*a)


def fit(slug, ref=None, log=print):
    """One device end to end: cut, measured sense and laws, pool, the sidechain fit, plugin scores against the shipped Lite, cost,
    DB rows. Returns the record autolite.py writes."""
    ref = ref or ref_sha()
    A = al()
    t0 = time.monotonic()
    c = classify(slug, ref)
    if c is None:
        return None
    slug = c["slug"]
    doc = json.loads(git("show", f"{ref}:{c['path']}"))
    work = f"{OUT}/fits/{slug}"
    os.makedirs(work, exist_ok=True)
    timing = {}
    t = time.monotonic()
    c["sense"], rest, cands = sense_choice(A, doc, c, work)
    c["roles"], m, _ = roles(A, doc, c, rest, work)
    fall = max(v["fall"] for v in m)
    stretches = fall > (PIECE - LEAD) / RATE / 3
    timing["measure_s"] = round(time.monotonic() - t)
    log(f"== {slug}: cut {c['members']} parts, {len(c['removed'])} removed, sense {c['sense']} (of {[r[0] for r in cands]}), control {c['control']}; "
        f"roles {c['roles']}; release up to {fall:.2f} s -> {'stretches (rule 14)' if stretches else 'pieces'}")
    t = time.monotonic()
    p = pool(A, c["path"], doc, c, work, stretches, log)
    timing["pool_s"] = round(time.monotonic() - t)
    ctl = [k["name"] for k in json.load(open(f"{p}/controls.json"))]
    laws = {l: ctl.index(k) for k, l in c["roles"].items() if l in LAWS and k in ctl}
    cc = np.fromfile(f"{p}/control.f32", "<f4")
    lo, hi = np.percentile(cc, [.1, 99.9])
    span = hi - lo or 1.
    t = time.monotonic()
    lv, ld = gain_law(A, doc, c, lo - .1 * span, hi + .1 * span)
    np.save(f"{work}/gain-law.npy", np.stack([lv, ld]))
    timing["law_s"] = round(time.monotonic() - t)
    d0 = m[0]
    sense = np.fromfile(f"{p}/sense.f32", "<f4")
    ac = np.abs(sense - np.median(sense))
    start = dict(attack=max(d0["rise"] / 3, 5e-5), release=max(d0["fall"], 5e-3), gain=2. / max(np.percentile(ac, 99), 1e-6), peak_gain=1.,
                 clip=4., diode=.6, quiescent=d0["rest"], slope=max(abs(d0["steady"] - d0["rest"]) / 1.4, .01))
    if min(v["rest"] for v in m) <= 0:  # the plugin keeps law values positive: a knob on negative resting volts gets no law
        laws.pop("quiescent", None)
    pol = 1. if d0["steady"] >= d0["rest"] else -1.
    prof, fitrec = fit_sidechain(p, laws, start, pol, lv, ld, work, log)
    timing["fit_s"] = round(fitrec["seconds"])
    profile = dict(format="livewdf-dynamics-light", version=1, device=doc.get("name"), sample_rate=RATE, removed=c["removed"],
                   sense=dict(part=c["sense"][0], pin=c["sense"][1]), control=dict(part=c["control"][0], pin=c["control"][1]), **prof)
    text = json.dumps(profile, indent=1) + "\n"
    open(f"{work}/sidechain.json", "w").write(text)
    models = {"sidechain": text}
    sf_ = shipped_file(doc)
    if sf_:
        models["shipped"] = git("show", f"{ref}:schematics/power-profiles/{sf_}").decode()
    t = time.monotonic()
    scored, best = score(A, doc, slug, models, log)
    timing["score_s"] = round(time.monotonic() - t)
    costs = {n: cost(A, doc, txt, slug) for n, txt in models.items()}
    json.dump(costs, open(f"{work}/costs.json", "w"), indent=1)
    timing["total_s"] = round(time.monotonic() - t0)
    rec = dict(slug=slug, doc=c["path"], cut=c, stretches=stretches, release_s=fall, laws=laws, fit=fitrec, scored=scored, pick=best,
               timing=timing, pool=p, shipped=sf_)
    json.dump(rec, open(f"{work}/RESULT.json", "w"), indent=1, default=float)
    return rec

