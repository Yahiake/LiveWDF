#!/usr/bin/env python3
"""autolite.py: the automatic Lite pipeline, offline, the reference for the app's Prepare Lite. One command per circuit document and
no per-device setting: the document's parts and the type of each, a fixed short list of candidates per type fitted on a verified
all-knobs pool, every candidate and the shipped Lite scored by the uniform scorer through the plugin (Preview, held-out DI fixtures
and takes, default and knob extremes), the pick by one rule, the exported profile, a plugin check, one lites.sqlite3 row per fit and
the time each step took. Results under $LIVEWDF_FIT_DATA/autolite-2026-12-03/<device>/, the running table in
RESULTS.md there. Run with the torch python; scratch goes to $AUTOLITE_SCRATCH, data (pools, results, lites.sqlite3) to $LIVEWDF_FIT_DATA.
  autolite.py '<document path in the repo, e.g. schematics/pedals_fx/Ibanez TS_808.livewdf>'
  autolite.py --classify-all        the type rule over every factory document, and how often it falls back to ChainSlots.h"""
import sqlite3, importlib.util, os, re, sys, shlex, json, csv, time, glob, fcntl, shutil, hashlib, subprocess, threading, collections, itertools
from concurrent.futures import ThreadPoolExecutor
import numpy as np

H = os.path.expanduser("~")
HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get("LIVEWDF_FIT_DATA", f"{H}/Documents/livewdf-power-profile-data")
OUT = f"{DATA}/autolite-2026-12-03"
REPO = os.path.dirname(HERE)
REF = os.environ.get("AUTOLITE_REF") or subprocess.run(["git", "-C", REPO, "rev-parse", "origin/main"], capture_output=True, text=True).stdout.strip()
PY = os.environ.get("AUTOLITE_PY", f"{H}/development/rpi-pedal-buildroot/.venv/bin/python")
FITTER = f"{HERE}/fitter"  # poolfit.py, finetune.py + fastfit.py: every candidate's fitter
HOLDOUT = f"{FITTER}/holdout.py"
LITESDB = f"{HERE}/litesdb.py"
SCR = os.environ.get("AUTOLITE_SCRATCH", "/tmp/autolite")
RUNNER = shlex.split(os.environ.get("AUTOLITE_RUNNER", "livewdf-kfit"))  # a remote fit runner: <runner> <dir> -- <command>, exit 75 = box taken back
CORES, LOAD_MAX, THREADS = "16-21", 24, "2"  # the owner works on the laptop: six E-cores, one local job at a time
os.environ.setdefault("SCHEM", SCR); os.environ.setdefault("WORK", SCR)
sys.path.insert(0, HERE)
import scorepass as sp, scoreamp as sa  # noqa: E402

# One recipe per type (lites.sqlite3 shipped rows), and the fixed candidates the chooser tries on top of it.
BASE = dict(PIECE="32768", SKIP="8192", LOSS_LEVEL="0.002", LOSS_DC="1.0", SYMBREAK="1", POOL_FLATTEN="200", DRIVE_START="1",
            POOL_BALANCE="1", BALANCE_FLOOR="1e-6", LOSS_ESR="1.0", WAVE_LOG="1", LOWVOL_WEIGHT="0.05", PRUNE="1", KFIR_TIE="1",
            ADAM_STEPS="1000", ADAM_BATCH="16", ADAM_LR="0.01")
RECIPE = {"preamp": dict(BASE, PRUNE_EQ_LAYER="2", POOL_PICK="512", POOL_ITERS="100", CURVE_POINTS="17"),
          "drive": dict(BASE, PRUNE_EQ_LAYER="5", POOL_PICK="256", POOL_ITERS="50"),
          "power": dict(PIECE="32768", SKIP="8192", LOSS_LEVEL="0.002", LOSS_DC="1.0", SYMBREAK="1", POOL_FLATTEN="200", ADAM_LR="0.003",
                        ADAM_STEPS="1000", ADAM_BATCH="16", POOL_BALANCE="1", BALANCE_FLOOR="0.003", LOSS_BANDS="0.0001")}
# The chooser: a candidate may be this much worse on played material when the average with the hot pool pieces wins. The
# divergence guard's gradient-norm clip.
RECIPE.update(chooser=dict(PLAYED_MAX="2.0"), guard=dict(GRAD_CLIP="1.0"))
OPTIMIZER = {"preamp": "100 L-BFGS iterations on 512 pieces, then Adam 1000 steps, batch 16, lr 0.01",
             "drive": "50 L-BFGS iterations on 256 pieces, then 1000 Adam steps, batch 16, lr 0.01",
             "power": "no L-BFGS; Adam 1000 steps, batch 16, lr 0.003", "power-scratch": "50 L-BFGS iterations on 256 pieces, then Adam 1000 steps, batch 16, lr 0.003"}
SHAPES = {"pre": "biquad,clip,biquad,kfir,clip,biquad", "pre-notone": "biquad,clip,biquad,clip,biquad", "power": "biquad,clip,biquad,clip,fir,clip"}
NOT_AUTOMATIC = {"dynamics": "control-type Lite needs the sidechain cut (removed parts, control pin) chosen per device; fitter fit_dyn.py takes it by hand",
                 "modulation": "LFO engine + ModulationLite: no pool rule yet (POOL-SPEC rule 14: LFO effects need continuous stretches)",
                 "bucket-brigade": "BBD Lite (bbd-lite-tools) is fitted per clock range; no pool rule for clocked delay lines yet",
                 "delay": "digital or tape delay: no Lite route"}
SLOT_KIND = {"compressor": "dynamics", "gate": "dynamics", "overdrive": "drive", "distortion": "drive", "wah": "drive", "eq": "eq",
             "modulation": "modulation", "delay": "delay", "amp": "amp"}
TONE = (("treble", "high"), ("bass", "low"), ("mid",), ("contour", "tone"))
GAINWORD = re.compile(r"gain|drive|dist|fuzz|sustain|attack|boost", re.I)
SWITCH = {"drive": ["lite_drives"], "preamp": ["lite_preamp", "lite_power_amp"], "power": ["lite_preamp", "lite_power_amp"]}
SETTLE, NOISE = 4800, dict(joint=1.0, worst=0.5)
# Preamp and drive starts are picked on the pool pieces no start trained on (NAM and Wright et al. pick by a validation slice).
# A start passes when it is within GATE of the shipped Lite on sel, held-out level, clip amount and hot p95 (clip amount and p95
# within the device's own seed spread, GATE's at least) and its silent-input output is below SILENT. Without a shipped Lite the best start always ships and
# BAR only labels it. Starts come in three sizes: SMALL (low cut kept so silence stays exact), shipped, LARGE.
GATED, SMALL, LARGE, SILENT = ("preamp", "drive"), dict(LITE_SPECS="0,1,2,4", LITE_TAPS="16"), dict(LITE_TAPS="64"), 1e-12
GATE, BAR = dict(sel=0.5, lev=0.1, clip=0.5, clip_worst=1.5, hot_p95=1.0), dict(sel=34.0, lev=2.6, clip=3.0, clip_worst=10.0, hot_p95=400.0)
SEEDS = dict(zip(GATED, map(int, os.environ.get("AUTOLITE_SEEDS", "2,2").split(","))))  # preamp, drive seeds per row and size; above two, pruned() keeps two per size
MUCH = 1.5  # a larger passing refit with sel this much lower is listed for a hand install, not installed
TIE_DB = 40  # the pool generator's level bar (gen_pool LEVEL_DB): a tone knob this far below the strongest one is not playing
MEL_UNIT, LEFT_UNIT = 1.0, 1.0  # the joint figure: one mel point trades against one dB of difference left
# An EQ is also scored with every boost knob up on the hot take, where Full clips: a Lite louder than Full there by more than HOT_BAR dB loses.
NOT_BOOST, HOT, HOT_BAR = re.compile(r"freq|width|bandwidth|\bq$|cut|trim|volume|level|output", re.I), "take-143950", 1.0


def git(*a):
    return subprocess.run(["git", "-C", REPO, *a], capture_output=True, check=True).stdout


def bench(ref):
    return f"{H}/.cache/livewdf-builds/{git('rev-parse', ref).decode().strip()}/LiveWDF_PluginBench"


def slugify(s):
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-")


def circuit(doc):
    """What a render depends on: the parts and where they are drawn, without the Lite bookkeeping (section marks)."""
    parts = []
    for c in doc["components"]:
        c = json.loads(json.dumps(c)); c.get("properties", {}).pop("section", None); parts.append(c)
    return hashlib.sha1(json.dumps(sorted(parts, key=lambda c: c["id"]), sort_keys=True).encode()).hexdigest()


class Slots:
    """At most n jobs of a kind across every autolite process (flock), each started only while the load is below LOAD_MAX."""
    def __init__(self, kind, n):
        self.paths = [f"{SCR}/locks/{kind}.{i}" for i in range(n)]

    def __enter__(self):
        if getattr(self, "held", False):  # taken already with take()
            return self
        os.makedirs(f"{SCR}/locks", exist_ok=True)
        while True:
            for p in self.paths:
                self.f = open(p, "w")
                try:
                    fcntl.flock(self.f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    self.f.close(); continue
                while os.getloadavg()[0] > LOAD_MAX:
                    time.sleep(20)
                return self
            time.sleep(5)

    def __exit__(self, *a):
        self.f.close()

    def take(self):
        """The slot now, if one is free and the load allows it, else None (the caller holds it with `with`)."""
        os.makedirs(f"{SCR}/locks", exist_ok=True)
        for p in self.paths:
            self.f = open(p, "w")
            try:
                fcntl.flock(self.f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                self.f.close(); continue
            if os.getloadavg()[0] <= LOAD_MAX:
                self.held = True
                return self
            self.f.close()
        return None


# ---------- 1. parts and types ----------
CONTROLLED = {"vca", "that2180", "dbx200", "ne570", "ca3080", "photores"}
VALVE_FET = ("triode", "pentode", "jfet", "mosfet", "bjt")


def classify(doc):
    """A whole device's type from the parts the document draws (the file has no netlist: wiring is drawn geometry only the app
    resolves, so 'in the signal path' cannot be checked here). (type, reason), type None when the parts do not decide it."""
    t = collections.Counter(c["type"] for c in doc["components"])
    lfo = any(c["type"] in ("src", "isrc") and c.get("properties", {}).get("mode") == "AC" and c.get("properties", {}).get("powerAmp") != "1"
              and not 45 <= c.get("values", {}).get("freq", 0) <= 65 for c in doc["components"])
    if t["bbd"]:
        return "bucket-brigade", "clocked delay line"
    if t["rmsdet"] or t["dbx209"]:
        return "dynamics", "level detector"
    if lfo:
        return "modulation", "low-frequency source"
    if any(t[k] for k in CONTROLLED):
        return None, "gain element with a control input: sidechain or LFO is in the wiring"
    if any(t[k] for k in VALVE_FET):
        return None, "transistor or valve: clipper, follower or controlled gain element is in the wiring"
    if t["diode"]:
        return "drive", "diodes between linear stages"
    return "eq", "linear parts only"


def slot_kinds():
    src = git("show", f"{REF}:plugin/source/ChainSlots.h").decode()
    tables = {m[1]: re.findall(r'\{"([^"]+)"', m[2]) for m in re.finditer(r"inline constexpr Option (\w+)\[\] = \{(.*?)\n\};", src, re.S)}
    return {n: SLOT_KIND[sid] for sid, tab in re.findall(r'\{"(\w+)", "\w+", \d+, (\w+)\}', src) for n in tables.get(tab, [])}


def device_type(doc, stem):
    kind, why = classify(doc)
    if kind:
        return kind, f"rule: {why}", False
    fall = slot_kinds().get(stem)
    return fall, f"rule undecided ({why}); ChainSlots.h: {fall}", True


def parts(doc, stem):
    """[(section id, type, shipped model file)]: the document's declared sections, which is what the app detects and keeps (the bench
    prints no SectionDetect result); else a drawn preamp tap = power + preamp; else the whole device, typed by device_type."""
    TYPE = {"power-amp": "power"}
    declared = [s for s in doc.get("profileSections") or [] if not s.get("detected")]
    tap = any("preampTap" in c.get("properties", {}) for c in doc["components"])
    whole = None if tap else device_type(doc, stem)
    if declared:
        return [(s["id"], TYPE.get(s["type"], s["type"]), (s.get("model") or {}).get("file")) for s in declared], "declared", whole
    if tap:
        return [("power", "power", None), ("preamp", "preamp", None)], "preamp tap", whole
    return [("device", whole[0], None)], "whole device", whole


ROUTES = {"modulation": "autolite_mod", "delay": "autolite_mod", "bucket-brigade": "autolite_mod", "dynamics": "autolite_dyn"}


def module_for(kind):
    """The kind module that fits this kind (fit-tools/<name>.py, entry run(doc path, ref sha) -> record or None), when it has landed."""
    name = ROUTES.get(kind)
    if not name or not os.path.exists(f"{os.path.dirname(os.path.abspath(__file__))}/{name}.py"):
        return None
    try:
        return importlib.import_module(name)
    except Exception as e:  # a module that does not import yet must not stop the pipeline
        print(f"  {name}: import failed ({e})", flush=True)
        return None


def route(kind):
    if kind in ("preamp", "drive", "power", "eq"):
        return "autolite"
    name = ROUTES.get(kind)
    return (name if os.path.exists(f"{os.path.dirname(os.path.abspath(__file__))}/{name}.py") else f"{name} (not landed)") if name else "none"


def classify_all():
    """Every bank document: its parts, kinds and the path that makes their Lites; then the type rule against ChainSlots.h."""
    files = git("ls-tree", "-r", "--name-only", REF, "schematics").decode().splitlines()
    kinds, tally, per, gap = slot_kinds(), collections.Counter(), collections.Counter(), []
    for f in sorted(x for x in files if x.endswith(".livewdf")):
        doc, stem = json.loads(git("show", f"{REF}:{f}")), os.path.basename(f)[:-8]
        P, source, whole = parts(doc, stem)
        paths = [(sid, k, route(k)) for sid, k, _ in P]
        print(f"{stem}: " + ", ".join(f"{sid} {k} -> {r}" for sid, k, r in paths))
        for sid, k, r in paths:
            per[k] += 1
            if r.endswith("(not landed)") or r == "none":
                gap.append(f"{stem}/{sid} ({k})")
        if whole and source == "whole device":
            kind, why = classify(doc)
            slot = kinds.get(stem)
            tally["fallback" if kind is None else "no slot kind" if slot is None else "agrees" if slot == kind or (kind == "bucket-brigade" and slot in ("modulation", "delay")) else "differs"] += 1
    print(f"sections per kind: {dict(per)}; type rule vs ChainSlots.h on whole devices: {dict(tally)}")
    print(f"not automatic ({len(gap)}): {', '.join(gap)}")


# ---------- 2. pools ----------
def tools():
    """The repo's pool generator and verifier (git show): the generator kept to cores 6-21, 2 renders and the load bar."""
    d = f"{SCR}/lite_pool"
    if not os.path.exists(f"{d}/verify_pool.py"):
        os.makedirs(d, exist_ok=True)
        src = git("show", f"{REF}:tools/lite_pool/gen_pool.py").decode()
        src = (src.replace("REPO = Path(__file__).resolve().parents[2]", f"REPO = Path({REPO!r})").replace("JOBS = 5", "JOBS = 1")
               .replace('return "16-21" if', f'return "{CORES}" if').replace('else "0-11"', f'else "{CORES}"')
               .replace("os.getloadavg()[0] > 20", f"os.getloadavg()[0] > {LOAD_MAX}"))
        open(f"{d}/gen_pool.py", "w").write(src)
        open(f"{d}/verify_pool.py", "wb").write(git("show", f"{REF}:tools/lite_pool/verify_pool.py"))
    return d


def pool_ok(p, doc):
    """verify_pool.py passes and the pool's document draws the same circuit as today's."""
    r = subprocess.run(["nice", "-n", "19", PY, f"{tools()}/verify_pool.py", p], capture_output=True, text=True)
    if r.returncode:
        return False, r.stdout.strip()[-120:]
    m = re.search(r"(?:integration/rig|Document \S+) ([0-9a-f]{7,40})", open(f"{p}/README.txt").read())  # or gen_pool's Document <POOL_REF sha> <sha>
    if not m:
        return False, "README names no document commit"
    try:
        same = circuit(json.loads(git("show", f"{m[1]}:{DOCPATH}"))) == circuit(doc)
    except subprocess.CalledProcessError:
        return False, f"document missing at {m[1]}"
    return same, "ok" if same else f"circuit changed since {m[1][:8]}"


def pool_for(slug, section, doc, log):
    """A verified, current pool of the section, else one rendered by the repo generator. (dir, seconds rendering, note)."""
    want = {"preamp": lambda n: "preamp" in n and "power" not in n, "power": lambda n: "power" in n and n.endswith("-nonsilent"),
            "device": lambda n: "preamp" not in n and "power" not in n}[section]
    found = [p for p in glob.glob(f"{DATA}/{slug}/pool-*") + glob.glob(f"{OUT}/{slug}/pool-*")
             if want(os.path.basename(p)) and "=" not in os.path.basename(p) and os.path.exists(f"{p}/README.txt") and not os.path.exists(f"{p}/OUTDATED.md")
             and not open(f"{p}/README.txt").readline().startswith("OUTDATED")]  # turned-down 12-02 pools (pool-level-audit-2026-12-05)
    for p in sorted(found, key=lambda p: os.path.getmtime(f"{p}/README.txt"), reverse=True):
        ok, why = pool_ok(p, doc)
        log(f"  pool {os.path.relpath(p, DATA)}: {why}")
        if ok:
            return p, 0.0, f"reused {os.path.relpath(p, DATA)}"
    out = f"{OUT}/{slug}/pool-{section}"
    t = time.monotonic()
    with Slots("local", 1):  # the generator is the one local job
        r = subprocess.run([PY, f"{tools()}/gen_pool.py", section, DOCPATH, bench(REF), out], capture_output=True, text=True, env=dict(os.environ, POOL_REF=REF))
    open(f"{OUT}/{slug}/pool-{section}.log", "w").write(r.stdout + r.stderr)
    if r.returncode:
        raise RuntimeError(f"gen_pool {section}: {r.stderr[-300:]}")
    return out + ("-nonsilent" if section == "power" else ""), time.monotonic() - t, f"rendered {os.path.relpath(out, DATA)}"


# ---------- 3. candidates and fits ----------
def view(pool, kind, work):
    """The pool as the fitter reads it: a device pool with its level knob first (column 0 carries the level weighting), as the
    shipped drive fits saw it; amp pools come in the generator's order already."""
    ctl = json.load(open(f"{pool}/controls.json")); pos = np.load(f"{pool}/positions.npy")
    level = [j for j, c in enumerate(ctl) if c.get("level")][:1] if kind in ("drive", "eq") else []
    order = level + [j for j in range(len(ctl)) if j not in level]
    if kind == "eq":  # a switch the pool holds still carries nothing, and the player takes at most 12 knobs
        order = [j for j in order if not ctl[j].get("switch") or pos[:, j].min() < pos[:, j].max()]
    os.makedirs(f"{work}/pool", exist_ok=True)
    json.dump([ctl[j] for j in order], open(f"{work}/pool/controls.json", "w"), indent=1)
    np.save(f"{work}/pool/positions.npy", pos[:, order])
    for f in ("input.f32", "target.f32"):
        os.symlink(f"{pool}/{f}", f"{work}/pool/{f}")
    return [ctl[j] for j in order]


def candidates(kind, ctl, start):
    """[(name, env, fitter dir, script, shape)]: the type's recipe and the fixed variants, knob columns found by rule."""
    knobs = [j for j, c in enumerate(ctl) if not c.get("switch")]
    level = [j for j in knobs if ctl[j].get("level")]
    if kind == "preamp":
        rank = lambda c: next((i for i, g in enumerate(TONE) if any(w in c["name"].lower() for w in g)), None)
        tone = [j for j in knobs if rank(ctl[j]) is not None and j not in level]
        top = max((ctl[j].get("effect", 0.0) for j in tone), default=0.0)
        tone = sorted(tone, key=lambda j: ctl[j].get("effect", 0.0) < top - TIE_DB)[:int(os.environ.get("AUTOLITE_KFIR_TONE", "2"))]
        env = dict(RECIPE["preamp"], KFIR_KNOBS=",".join(map(str, tone)) or "0")
        # A default inside the first step of the 17-point curve cannot be placed by it: warp the curve, let level knobs fade out.
        if any(0 < ctl[j]["default"] < 1 / (int(env["CURVE_POINTS"]) - 1) for j in knobs):
            env.update(KNOB_WARP="1", **({"LEVEL_ZERO": ",".join(map(str, level))} if level else {}))
        return starts(env, [("recipe", {}), ("K", dict(SHAPE_ROWS="K", GAIN_KNOB="0"))], SHAPES["pre" if tone else "pre-notone"], SEEDS[kind])
    if kind == "drive":
        rest = [j for j in knobs if j not in level]
        gain = next((j for j in knobs if GAINWORD.search(ctl[j]["name"])), rest[0] if len(rest) == 1 else None)  # pools flag a Dist knob as level too
        tone = [j for j in rest if j != gain]
        kfir = tone[:3] if len(tone) >= 2 else tone + ([gain] if gain is not None else [])
        env = dict(RECIPE["drive"], KFIR_KNOBS=",".join(map(str, kfir or [0])))
        return starts(env, [("recipe", {})] + ([("K", dict(SHAPE_ROWS="K", GAIN_KNOB=str(gain)))] if gain is not None else []), SHAPES["pre"], SEEDS[kind])
    if kind == "eq":  # the drive recipe; the app's derived EqLight is the other candidate
        return [("recipe", *c[1:]) for c in candidates("drive", ctl, start) if c[0] == "full-recipe"]
    if kind == "power":
        if start:
            return [("finetune", dict(RECIPE["power"], START="start.json"), FITTER, "finetune.py", "from the existing profile")]
        return [("scratch", dict(RECIPE["power"], POOL_PICK="256", POOL_ITERS="50"), FITTER, "poolfit.py", SHAPES["power"])]
    return []


def starts(env, rows, shape, seeds):
    """The rows x seeds at each size."""
    return [(f"{p}{n}{f'-s{s}' if s else ''}", dict(env, **e, **lite, **({"SEED": str(s)} if s else {})), FITTER, "poolfit.py", shape)
            for p, lite in (("small-", SMALL), ("full-", {}), ("large-", LARGE)) for n, e in rows for s in range(seeds)]


def pruned(fit, cands, log, seeds):
    """Random restarts with early pruning (successive halving, Jamieson & Talwalkar 2016): with more than two seeds every start stops one
    Adam step after its L-BFGS stage, and only the two per size with the lowest loss on the fixed pieces get the whole Adam stage."""
    if seeds <= 2:
        return list(ThreadPoolExecutor(len(cands)).map(fit, cands))
    short = list(ThreadPoolExecutor(len(cands)).map(fit, [(n + "-short", dict(e, ADAM_STEPS="1"), *c) for n, e, *c in cands]))
    loss = {c[0]: next(float(l.split()[7]) for l in open(r["log"]) if l.startswith("adam step 0 ")) for c, r in zip(cands, short)}
    keep = [c for c in cands if sorted(loss[d[0]] for d in cands if d[0].split("-")[0] == c[0].split("-")[0]).index(loss[c[0]]) < 2]
    log("  pruned starts: " + ", ".join(f"{n} {v:.5f}" for n, v in sorted(loss.items(), key=lambda kv: kv[1])) + "; kept " + ", ".join(c[0] for c in keep))
    return list(ThreadPoolExecutor(len(keep)).map(fit, [(n, dict(e, START="start.pt", START_FROM=r["pt"]), *c) for (n, e, *c), r in zip(cands, short) if (n, e, *c) in keep]))


def effects(doc, ctl, bnch):
    """Each knob's effect in ctl["effect"], the pool generator's probe measure: dB of the change at 0 or 1 against the default,
    relative to the default, on the signal's loudest second, at the document's switch positions."""
    spec = importlib.util.spec_from_file_location("gen_pool", f"{tools()}/gen_pool.py"); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
    d = {k: v for k, v in doc.items() if k not in ("powerAmpProfile", "profileSections")}
    w = f"{SCR}/effect-{hashlib.sha1(json.dumps(d, sort_keys=True).encode()).hexdigest()[:12]}"
    os.makedirs(w, exist_ok=True); json.dump(d, open(f"{w}/doc.livewdf", "w"))
    sig = G.signal(); e = np.concatenate([[0], np.cumsum(sig.astype(np.float64) ** 2)]); s = int(np.argmax(e[G.PROBE:] - e[:-G.PROBE]))
    default, knobs = np.array([c["default"] for c in ctl]), [j for j, c in enumerate(ctl) if not c.get("switch")]
    rows = [default] + [np.where(np.arange(len(ctl)) == j, v, default) for j in knobs for v in (0.0, 1.0)]
    with Slots("local", 1):
        y, = G.render(bnch, f"{w}/doc.livewdf", ctl, np.tile(sig[s:s + G.PROBE], len(rows)), rows, [("--preamp-only",)], f"{w}/r", G.PROBE)
    shutil.rmtree(w)
    y, db = y.reshape(len(rows), G.PROBE)[:, G.LEAD_IN:].astype(np.float64), lambda v: 10 * np.log10((v ** 2).mean() + 1e-30)
    for k, j in enumerate(knobs):
        ctl[j]["effect"] = max(db(y[1 + 2 * k + v] - y[0]) for v in (0, 1)) - db(y[0])


def awake(t0, t1):
    """Wall seconds between two epoch times minus the time the laptop slept (systemd-sleep pairs in the journal)."""
    out = subprocess.run(["journalctl", "-t", "systemd-sleep", "-o", "short-unix", "--since", f"@{int(t0)}", "--until", f"@{int(t1) + 1}"],
                         capture_output=True, text=True).stdout.splitlines()
    went = [float(l.split()[0]) for l in out if "Performing sleep operation" in l]
    back = [float(l.split()[0]) for l in out if "System returned from sleep" in l]
    return t1 - t0 - sum(b - a for a, b in zip(went, back))


BOX = threading.Lock()  # either fit box takes one fit at a time: starts queue here, so a 75 only ever means another job took the box


class Yielded(Exception):
    """The fit runner exited 75: the device is neither done nor failed, autolite exits 75 so the lane runs it again later."""


def run_fit(slug, section, cand, pool, kind, start, log):
    """A fit whose loss goes non-finite or ends above its step-0 loss is fitted again with gradient-norm clipping at a third of
    the learning rate, then at a ninth."""
    name, env = cand[:2]
    for k in range(3):
        guard = dict(GRAD_CLIP=RECIPE["guard"]["GRAD_CLIP"], ADAM_LR=f"{float(env['ADAM_LR']) / 3 ** k:g}") if k else {}
        rec = fit_once(slug, section, (name + (f"-guard{k}" if k else ""), dict(env, **guard), *cand[2:]), pool, kind, start, log)
        loss = [(float(l.split()[5]), float(l.split()[7])) for l in open(rec["log"]) if l.startswith("adam step ")]
        if not loss or (np.isfinite(loss).all() and loss[-1][1] <= loss[0][1]):
            break
        log(f"  {section} {rec['name']}: diverged (fixed loss {loss[0][1]:.5f} -> {loss[-1][1]:.5f})")
    return dict(rec, attempt=k + 1)


# The fitters have no clip option: Adam's step is wrapped from outside.
CLIP = ("import os, sys, runpy, torch; s = torch.optim.Adam.step; torch.optim.Adam.step = lambda self, *a, **k: (torch.nn.utils.clip_grad_norm_("
        "[p for g in self.param_groups for p in g['params']], float(os.environ['GRAD_CLIP'])), s(self, *a, **k))[1]; sys.argv.pop(0); "
        "runpy.run_path(sys.argv[0], run_name='__main__')")


def fit_once(slug, section, cand, pool, kind, start, log):
    name, env, fdir, script, shape = cand
    base = f"{OUT}/{slug}/fits/{section}-{name}"
    if os.path.exists(base + ".json"):
        return json.load(open(base + ".json"))
    work = f"{SCR}/fit/{slug}-{section}-{name}"
    if live(work):  # a fit an earlier run of this command left going: wait for it (in a fit slot) and keep it
        with Slots("local", 1):
            while live(work):
                time.sleep(20)
    if os.path.exists(f"{work}/out.pt"):
        return keep(base, work, dict(name=name, env=env, fitter=fdir, script=script, shape=shape, machine=f"laptop cores {CORES}, nice 19, {THREADS} threads",
                                     seconds=round(awake(os.path.getmtime(f"{work}/pool"), os.path.getmtime(f"{work}/out.pt")))), log)
    shutil.rmtree(work, ignore_errors=True)
    sub = "autofit/iir/" if script == "finetune.py" else ""
    os.makedirs(f"{work}/{sub}")
    for f in (script, "fastfit.py"):
        os.symlink(f"{fdir}/{f}", f"{work}/{sub}{f}")
    if "START_FROM" in env:
        shutil.copy(env["START_FROM"], f"{work}/start.pt"); os.symlink(HOLDOUT, f"{work}/holdout.py")
    if sub:
        os.symlink(HOLDOUT, f"{work}/holdout.py")
        open(f"{work}/start.json", "w").write(start)
    view(pool, kind, work)
    args = ["-u", "-I", *(["-c", CLIP] if "GRAD_CLIP" in env else []), sub + script, "pool", "out.pt"] + ([shape] if "," in shape else [])
    envs = [f"{k}={v}" for k, v in env.items()]
    machine = None
    while machine is None:  # the pod first, the laptop's one local job when it is free, else ask the pod again in a minute
        t = time.monotonic()
        with open(f"{work}/out.log", "w") as lf:
            with BOX:
                rc = subprocess.run([*RUNNER, work, "--", "env", *envs, "python", *args], stdout=lf, stderr=subprocess.STDOUT).returncode
            if rc == 75:
                raise Yielded(f"{RUNNER[0]} gave the box back during {slug} {section} {name}")
            if rc == 0 and os.path.exists(f"{work}/out.pt"):
                machine = "kfit cluster pod (livewdf-kfit)" if RUNNER == ["livewdf-kfit"] else " ".join(RUNNER)
                break
        lk = None if os.environ.get("AUTOLITE_POD_ONLY") else Slots("local", 1).take()
        if lk is None:
            time.sleep(60)
            continue
        log(f"  {section} {name}: kfit busy, local")
        t = time.monotonic()
        with lk, open(f"{work}/out.log", "a") as lf:
            r = subprocess.run(["livewdf-slot", "fit", "taskset", "-c", CORES, "nice", "-n", "19", "env", *envs, f"OMP_NUM_THREADS={THREADS}",
                                f"MKL_NUM_THREADS={THREADS}", PY, *args], cwd=work, stdout=lf, stderr=subprocess.STDOUT)
        machine = f"laptop cores {CORES}, nice 19, {THREADS} threads"
        if r.returncode or not os.path.exists(f"{work}/out.pt"):
            raise RuntimeError(f"fit {slug} {section} {name}: {open(work + '/out.log').read()[-400:]}")
    return keep(base, work, dict(name=name, env=env, fitter=fdir, script=script, shape=shape, machine=machine, seconds=round(time.monotonic() - t)), log)


def live(work):
    return any(os.path.realpath(f"/proc/{p}/cwd") == work for p in os.listdir("/proc") if p.isdigit() and os.access(f"/proc/{p}/cwd", os.R_OK))


def keep(base, work, rec, log):
    fdir, script = rec["fitter"], rec["script"]
    rec.update(log=base + ".log", pt=base + ".pt", sha1=hashlib.sha1(open(f"{fdir}/fastfit.py", "rb").read() + open(f"{fdir}/{script}", "rb").read()).hexdigest())
    os.makedirs(os.path.dirname(base), exist_ok=True)
    shutil.copy(f"{work}/out.pt", base + ".pt"); shutil.copy(f"{work}/out.log", base + ".log")
    json.dump(rec, open(base + ".json", "w"), indent=1)
    shutil.rmtree(work)
    log(f"  {base.split('/')[-1]}: fitted in {rec['seconds']} s on {rec['machine']}")
    return rec


def torch_mode(fdir, envfile, pt, out, xin, posfile, yout):
    """Subprocess: export a fit as the player reads it (+ knob_clip, skip, knob_warp, zero_knobs) and the torch model's output."""
    env = json.load(open(envfile))
    os.environ.update({k: v for k, v in env.items() if k not in ("KFIR_TIE", "START")})
    sys.path.insert(0, fdir)
    import torch, fastfit as F, __main__
    from pathlib import Path
    for n in ("Model", "Layer", "Control"):
        setattr(__main__, n, getattr(F, n))
    torch.set_num_threads(2); F.KFIR_TIE = False
    m, gain, knobs = torch.load(pt, weights_only=False)
    F.export_profile_json(m, float(gain), Path(out))
    d = json.load(open(out))
    for layer, entry in zip(m.layers, d["layers"]):
        if getattr(layer, "kclip", None) is not None:
            entry["knob_clip"] = dict(knob=F.GAIN_KNOB, curve=layer.kclip.detach().tolist())
    if getattr(m, "skip_taps", None) is not None:
        d["skip"] = dict(knob=F.GAIN_KNOB, taps=m.skip_taps.detach().tolist(), gain_curve=m.skip_gain[0].detach().tolist())
    if getattr(m, "knob_warp", False):
        d["knob_warp"] = True
    if getattr(m, "zero_knobs", None):
        d["zero_knobs"] = list(m.zero_knobs)
    json.dump(d, open(out, "w"), indent=1)
    at = json.load(open(posfile))
    pos = torch.tensor([[at[n] for n, _ in knobs]]) if knobs else None
    with torch.no_grad():
        y = F.settled(m, torch.from_numpy(np.fromfile(xin, "<f4").copy()).view(1, -1), pos)[0] * gain
    y.numpy().astype("<f4").tofile(yout)


def _audio(x, mid):  # src/spice/Circuit.h makerAudioTaper, or the plain 10^x law without a mid
    if mid <= 0:
        return (10.0 ** x - 1.0) / 9.0
    odds = (np.clip(x, 1e-12, 1 - 1e-12) / (1 - np.clip(x, 1e-12, 1 - 1e-12))) ** 1.78
    return np.where(x <= 0, 0.0, np.where(x >= 1, 1.0, mid * odds / (1 - mid + mid * odds)))


def _audio_inv(y, mid):
    if mid <= 0:
        return np.log10(1.0 + 9.0 * y)
    yc = np.clip(y, 1e-12, 1 - 1e-12); odds = (yc * (1 - mid) / ((1 - yc) * mid)) ** (1 / 1.78)
    return np.where((y <= 0) | (y >= 1), y, odds / (1 + odds))


def _taper(p, kind, mid, a):
    p = np.clip(p, 0.0, 1.0)
    return {"Log": lambda: a(p, mid), "RevLog": lambda: 1 - a(1 - p, mid),
            "W": lambda: np.where(p < 0.5, 0.5 - 0.5 * a(1 - 2 * p, mid), 0.5 + 0.5 * a(2 * p - 1, mid))}.get(kind, lambda: p)()


taper_fraction, taper_position = (lambda p, k, m: _taper(p, k, m, _audio)), (lambda r, k, m: _taper(r, k, m, _audio_inv))


def held_mode(kind, pool, envfile, path):
    """Subprocess: a Lite (fit .pt or profile JSON) in torch on the held-out pool pieces against the pool's Preview Full target.
    Medians over all pieces (held), the loudest quarter by input peak (hot) and pieces with a gain-type knob at 0.95 or more (gain);
    sel averages held and hot. clip and clip_worst: mean and worst miss in dB of the Lite's clip amount against Full's, each
    against its own input (fastfit.clip_amount), over 6 dB input-level bins: gain reduction per frame (offset of the quietest
    bin removed, that is lev) and nonlinear share per band per piece. p95: 95th percentile of mel + left. silence: output RMS,
    last of 4 s of zeros."""
    env = json.load(open(envfile))
    if path.endswith(".json"):  # a profile: the model its rows need, or the loader drops its knob clip curves, skip path and knob warp
        d = json.load(open(path)); clip = [l["knob_clip"]["knob"] for l in d["layers"] if "knob_clip" in l]
        env.update({"KFIR_KNOBS": ",".join(map(str, l["kfir_knobs"])) for l in d["layers"] if l.get("kfir_knobs")})
        env.update(SHAPE_ROWS=",".join(["K"] * bool(clip) + ["B2"] * ("skip" in d)), GAIN_KNOB=str((clip or [d.get("skip", {}).get("knob", 1)])[0]),
                   KNOB_WARP="1" if d.get("knob_warp") else "", CURVE_POINTS=str(len(d["knobs"][0]["curve"]) if d.get("knobs") else 5), LEVEL_ZERO=",".join(map(str, d.get("zero_knobs", []))),
                   LITE_SPECS=",".join(map(str, range(max(len(l["biquad_sections"]) for l in d["layers"])))))  # specs 3 and 4 share bounds, so the first n load any shape
        env.update({"LITE_TAPS": str(d["kernel_size"])} if "kernel_size" in d else {})
    os.environ.update({k: v for k, v in env.items() if k not in ("KFIR_TIE", "START")})
    sys.path.insert(0, FITTER)
    import torch, fastfit as F
    from holdout import load
    torch.set_num_threads(1)
    xin, _, held, peak, piece, skip = heldout(pool, kind)
    x, y = torch.from_numpy(xin).view(len(held), piece), np.memmap(f"{pool}/target.f32", "<f4", "r").reshape(-1, piece)
    model, gain, knobs = load(path)
    names = [c["name"] for c in json.load(open(f"{pool}/controls.json"))]
    P = np.load(f"{pool}/positions.npy")[held]
    col = lambda k, v: P[:, names.index(k)] if k in names else np.full(len(held), v)  # a knob the pool holds still plays its default
    pos = torch.from_numpy(np.stack([col(k if k in names else {"Orange Gain": "GAIN"}.get(k, k), v) for k, v in knobs], 1) if knobs else np.zeros((len(held), 0))).float()  # the shipped Dual Rec names its gain knob apart
    word = sa.DRIVE if kind == "preamp" else GAINWORD
    gk = [j for j, (k, _) in enumerate(knobs) if word.search(k)]
    hot, hi = set(np.argsort(-peak)[:len(held) // 4]), set(np.nonzero((pos[:, gk] >= 0.95).any(1).numpy())[0]) if gk else set()
    for j, c in enumerate(json.load(open(path)).get("knobs", []) if path.endswith(".json") else []):  # a retapered or turned pot plays the law the Lite was fitted on (PotChange)
        if "pot_change" in c:
            pc = c["pot_change"]; f = taper_fraction(pos[:, j].double().numpy(), pc["taper"], pc["mid"])
            pos[:, j] = torch.from_numpy(taper_position(1.0 - f if pc["reversed"] else f, pc["fitted_taper"], pc["fitted_mid"])).float()
    rows, frames, shares = [], [], []
    with torch.no_grad():
        for k in range(0, len(held), 32):
            out = (model(x[k:k + 32], pos[k:k + 32]) * gain).reshape(len(x[k:k + 32]), -1)[:, -(piece - skip):]
            t = torch.from_numpy(np.array(y[held[k:k + 32], skip:]))
            rms = t.square().mean(-1, keepdim=True).add(1e-8).sqrt()
            xi = x[k:k + 32, skip:]
            (ct, w), (co, _) = F.clip_amount(xi, t), F.clip_amount(xi, out)
            for j in range(len(t)):
                if t[j].std() > 1e-7:
                    m = sp.segments_metrics(t[j].numpy(), out[j].numpy())
                    rows.append((k + j, m["mel_pct"] + m["difference_left_db"], m["mel_pct"], m["difference_left_db"], abs(m["level_db"])))
                    on = w[j] > 0
                    frames.append(np.stack([ct["input"][j][on], (co["gain"] - ct["gain"])[j][on]], 1))
                    shares.append([20 * np.log10(float(xi[j].std()) + 1e-9), *(co["share"] - ct["share"])[j].tolist()])
        z = model(torch.zeros(1, 4 * 48000), torch.tensor([[v for _, v in knobs]]).float()) * gain
    a, fr, sh = np.array(rows), np.concatenate(frames), np.array(shares)
    bins = lambda lv, v, n: [np.median(v[(lv >= b) & (lv < b + 6)], 0) for b in range(-120, 0, 6) if ((lv >= b) & (lv < b + 6)).sum() >= n]
    gr = np.array(bins(fr[:, 0], fr[:, 1], 20)); gr = np.abs(gr - gr[0]); ds = np.abs(np.array(bins(sh[:, 0], sh[:, 1:], 4)))
    s = {n: dict(n=int(m.sum()), mel=float(np.median(a[m, 2])), left=float(np.median(a[m, 3])), lev=float(np.median(a[m, 4])),
                 p95=float(np.percentile(a[m, 1], 95))) if m.any() else None
         for n, m in (("held", a[:, 0] >= 0), ("hot", np.isin(a[:, 0], list(hot))), ("gain", np.isin(a[:, 0], list(hi))))}
    print(json.dumps(dict(s, sel=(s["held"]["mel"] + s["held"]["left"] + s["hot"]["mel"] + s["hot"]["left"]) / 2, lev=s["held"]["lev"],
                          clip=float((gr.mean() + ds.mean()) / 2), clip_worst=float(max(gr.max(), ds.max())), hot_p95=s["hot"]["p95"], gain_p95=s["gain"] and s["gain"]["p95"],
                          silence=float(z[..., -48000:].square().mean().sqrt()))))


def heldscore(kind, pool, env, path):
    envf = f"{SCR}/env-held-{hashlib.sha1(path.encode()).hexdigest()[:12]}.json"
    json.dump(env, open(envf, "w"))
    r = subprocess.run(["taskset", "-c", CORES, "nice", "-n", "19", PY, __file__, "_held", kind, pool, envf, path], capture_output=True, text=True,
                       env=dict(os.environ, OMP_NUM_THREADS="1"))
    os.remove(envf)
    if r.returncode:
        raise RuntimeError(f"held-out score {path}: {r.stderr[-400:]}")
    return json.loads(r.stdout.splitlines()[-1])


def lite_size(text):
    """The player's work per sample: enabled biquad sections, FIR and knob FIR taps, clips; per-block knob tables left out."""
    return sum(len(l["biquad_sections"]) * l["biquad_enabled"] + len(l["fir_taps"]) * l["fir_enabled"] + len((l.get("kfir_taps") or [[]])[0]) + l["clip_enabled"]
               for l in json.loads(text)["layers"])


def gate(held):
    """(kept start, Lite to ship, verdict) from the held-out scores with size. The kept start is the smallest passing one, then the
    lowest sel (none passing: the lowest sel); it replaces the shipped Lite when smaller, or as large with a lower sel. A larger passing
    start with sel lower by MUCH is named for a hand install. Without a shipped Lite the kept start ships, labelled good when it meets
    BAR and rough when not: every device ships a Lite. The verdict also names the best passing start per size."""
    sh = held.get("shipped")
    row = lambda n: re.sub(r"-s\d+$", "", n)
    pairs = [(a, b) for a, b in itertools.combinations([n for n in held if n != "shipped"], 2) if row(a) == row(b)]
    spread = lambda k: max(GATE[k], float(np.median([abs(held[a][k] - held[b][k]) for a, b in pairs])) if pairs else GATE[k])
    ref, tol = (sh, dict(GATE, **{k: spread(k) for k in ("clip", "clip_worst", "hot_p95")})) if sh else (BAR, dict.fromkeys(GATE, 0.0))
    fails = {n: [k for k in GATE if h[k] > ref[k] + tol[k]] + (["silence"] if h["silence"] >= SILENT else []) for n, h in held.items() if n != "shipped"}
    ok = sorted((held[n]["size"], held[n]["sel"], n) for n in fails if not fails[n])
    per = {z: n for z, e, n in reversed(ok)}
    sizes = "; best per size: " + ", ".join(f"{per[z]} size {z} sel {held[per[z]]['sel']:.2f} clip {held[per[z]]['clip']:.2f}" for z in sorted(per)) if ok else ""
    if not ok:
        kept = min(fails, key=lambda n: held[n]["sel"])
        return kept, "shipped" if sh else kept, f"{'no start passes' if sh else 'rough, below the bar'} ({kept}: {', '.join(fails[kept])})"
    kept, h = ok[0][2], held[ok[0][2]]
    if not sh:
        return kept, kept, "good, meets the bar" + sizes
    if h["size"] < sh["size"] or h["size"] == sh["size"] and h["sel"] < sh["sel"]:
        return kept, kept, f"replaces shipped (size {sh['size']} -> {h['size']}, sel {sh['sel']:.2f} -> {h['sel']:.2f})" + sizes
    big = min((n for z, e, n in ok if z > sh["size"] and e < sh["sel"] - MUCH), key=lambda n: held[n]["sel"], default=None)
    return kept, "shipped", ("bigger but much better: " + big if big else "keeps shipped") + f" (shipped size {sh['size']} sel {sh['sel']:.2f})" + sizes


# ---------- 4. the uniform scorer through the plugin ----------
def settings(kind, doc, names):
    """scorepass/scoreamp settings at default and the knob extremes only: pot groups at 0/1, level and gain-type amp knobs 0.1/1."""
    g = sp.groups(doc)
    if kind in ("drive", "eq"):
        boost = {l: 1.0 for l in g if not NOT_BOOST.search(l)} if kind == "eq" else {}
        return g, [s for s in sp.settings_for(kind, g) if not s[0].endswith("-0.3")] + ([("max-boost", boost)] if boost else [])
    labels = [l for l in g if l in names or (kind == "power" and sa.DRIVE.search(l))]
    return g, [("default", {})] + [(f"{sp.slugname(l)}-{sp.fmt(p)}", {l: p}) for l in labels for p in ([0.1, 1.0] if sa.DRIVE.search(l) else [0.0, 1.0])]


def grid(g, sets):
    """The knob table of x tiled once per setting."""
    return [m for lab in g for m in g[lab]["members"]], [[s[1].get(lab, g[lab]["default"]) for lab in g for _ in g[lab]["members"]] for s in sets]


def heldout(pool, kind):
    """The pool pieces no candidate trained on (the fitters' POOL_FLATTEN draw, same seed, leaves them out): the input to render,
    its knob table and each piece's input peak dBFS. A power pool holds the preamp output: the whole amp renders the signal at
    the pieces' starts, and the peak is the one at the power section."""
    import torch
    env = RECIPE["drive" if kind == "eq" else kind]
    piece, skip = int(env["PIECE"]), int(env["SKIP"])
    x = np.fromfile(f"{pool}/input.f32", "<f4").reshape(-1, piece)
    lv = 20 * torch.log10(torch.from_numpy(x)[:, skip:].std(1) + 1e-9)
    bins = torch.clamp(((lv + 66) / 6).floor(), 0, 10).long()
    keep = torch.cat([idx[torch.randperm(len(idx), generator=torch.Generator().manual_seed(5))[:int(env["POOL_FLATTEN"])]]
                      for b in bins.unique() for idx in [(bins == b).nonzero().flatten()]])
    held = np.setdiff1d(np.arange(len(x)), keep.numpy())
    if not len(held):
        raise RuntimeError(f"{pool}: no held-out pieces, POOL_FLATTEN={env['POOL_FLATTEN']} keeps all {len(x)} (no level bin holds more)")
    tabs = [(json.load(open(f"{pool}/{t}controls.json")), np.load(f"{pool}/{t}positions.npy")) for t in ("pre_", "") if os.path.exists(f"{pool}/{t}controls.json")]
    ids = [m for ctl, _ in tabs for c in ctl if not c.get("switch") for m in c["members"]]
    rows = [[pos[i, j] for ctl, pos in tabs for j, c in enumerate(ctl) if not c.get("switch") for _ in c["members"]] for i in held]
    if kind == "power":
        spec = importlib.util.spec_from_file_location("gen_pool", f"{tools()}/gen_pool.py"); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
        sig, starts = G.signal(), np.load(f"{pool}/starts.npy")
        xin = np.concatenate([sig[starts[i]:starts[i] + piece] for i in held])
    else:
        xin = x[held].ravel()
    return xin, (ids, rows), held, 20 * np.log10(np.abs(x[held, skip:]).max(1) + 1e-9), piece, skip


def render(bnch, doc, x, table, reset, flags, out, profiles=None):
    """One bench render of x, the knob table's row i from sample i * reset on (Preview, calibration render, settled per row): scorepass's command."""
    w = f"{SCR}/r/{hashlib.sha1(out.encode()).hexdigest()[:12]}"
    os.makedirs(w, exist_ok=True)
    json.dump(doc, open(f"{w}/doc.livewdf", "w"))
    np.asarray(x, "<f4").tofile(f"{w}/in.f32")
    with open(f"{w}/s.csv", "w") as f:
        f.write(",".join(table[0]) + "\n")
        f.writelines(",".join(f"{v:.6f}" for v in r) + "\n" for r in table[1])
    home = f"{SCR}/home-{hashlib.sha1(bnch.encode()).hexdigest()[:8]}"
    os.makedirs(home, exist_ok=True)
    with open(home + ".lock", "w") as lk:  # the first render unpacks the factory folder into HOME: once, not racing
        fcntl.flock(lk, fcntl.LOCK_EX)
        if not os.path.exists(f"{home}/.warm"):
            np.zeros(9600, "<f4").tofile(f"{w}/z.f32")
            subprocess.run(["nice", "-n", "19", bnch, f"{w}/doc.livewdf", "--calibration-render", f"{w}/z.f32", f"{w}/z.out", "--live-preview"],
                           env=dict(os.environ, HOME=home), capture_output=True)
            open(f"{home}/.warm", "w").close()
    for name, text in (profiles or {}).items():  # a candidate under its own factory file name (inline models stop at 16 kB)
        fac = glob.glob(f"{home}/**/Factory/power-profiles", recursive=True)[0]
        if not os.path.exists(f"{fac}/{name}"):
            open(f"{fac}/{name}.tmp", "w").write(text); os.replace(f"{fac}/{name}.tmp", f"{fac}/{name}")
    for _ in range(2):  # one retry: the bench has exited 1 without a message on a render that then passed
        with Slots("local", 1):
            t = time.monotonic()
            r = subprocess.run(["livewdf-slot", "render", "env", f"HOME={home}", "taskset", "-c", CORES, "nice", "-n", "19", bnch, f"{w}/doc.livewdf",
                                "--calibration-render", f"{w}/in.f32", out, *([] if "--accurate" in flags else ["--live-preview"]), "--power-profile", "off",
                                "--reset-every", str(reset), *(["--knob-schedule", f"{w}/s.csv"] if table[0] else []),
                                *[f for f in flags if f != "--accurate"]], capture_output=True, text=True)  # no schedule without knobs: the bench exits 1 on an empty one
        if r.returncode == 0:
            break
    shutil.rmtree(w)
    y = np.fromfile(out, "<f4") if os.path.exists(out) else np.zeros(0, "<f4")
    if r.returncode or len(y) != len(x):
        raise RuntimeError(f"bench {r.returncode} {out}: " + "\n".join(l for l in (r.stdout + r.stderr).splitlines() if "Compiled Preview" not in l or "did not install" in l)[-600:])
    return y, time.monotonic() - t


def flags(kind, lite):
    on = "2" if lite else "0"
    if kind in ("drive", "eq"):
        return ["--set", {"drive": "lite_drives", "eq": "lite_eqs"}[kind], on]
    if kind == "preamp":
        return ["--preamp-only", "--set", "lite_preamp", on, "--set", "lite_power_amp", "0"]
    return ["--set", "lite_preamp", "0", "--set", "lite_power_amp", on]


def playing(doc, sid):
    """The section of this id the player picks at the document's switch throws: a section declared per throw shares the plain one's id."""
    throws = {(c.get("properties", {}).get("label") or c["id"]): int(c.get("properties", {}).get("select", 0)) for c in doc["components"] if c["type"] == "switch_res"}
    plays = [s for s in doc.get("profileSections") or [] if s["id"] == sid and all(throws.get(k) == int(v) for k, v in (s.get("when") or {}).items())]
    return max(plays, key=lambda s: len(s.get("when") or {}), default=None)


def with_model(doc, sid, kind, fname):
    """The document with the section's Lite under a factory file name of its own (a shipped name would be unpacked over it)."""
    d = json.loads(json.dumps(doc))
    secs = d.setdefault("profileSections", [])
    sec = playing(d, sid)
    if sec is None:
        sec = {"id": sid, "type": {"power": "power-amp"}.get(kind, kind)}; secs.append(sec)
    sec["model"] = {"file": fname}
    if kind == "preamp":  # switch-gated parts the drawn throws enable belong to the preamp, or the player keeps the preamp on Full
        for c in d["components"]:
            pr, gate = c.setdefault("properties", {}), c.get("properties", {}).get("enabledBy")
            sw = gate and next((x for x in d["components"] if x["id"] == gate.lstrip("!")), None)
            select = str(sw.get("properties", {}).get("select", "0")) if sw else ""
            if sw and "powerAmp" not in pr and "section" not in pr and (
                    select in pr["enabledAt"].split("|") if "enabledAt" in pr else (select == "1") != gate.startswith("!")):
                pr["section"] = "preamp"
    return d


def summarize(rows):
    f = lambda k, rs=rows: np.array([float(r[k]) for r in rs])
    d = [r for r in rows if r["setting"] == "default"]
    lv = f("level_db"); worst = int(np.argmax(np.abs(lv)))
    hot = [float(r["level_db"]) for r in rows if r["setting"] == "max-boost" and r["input"] == HOT]
    return dict(**({"hot": hot[0]} if hot else {}),finite=bool(np.isfinite(np.concatenate([f(k) for k in ("level_db", "mel_pct", "difference_left_db")])).all()),
                engaged=not all(float(r["identical"]) == 1.0 for r in rows), silent=bool(np.median(f("level_db", d)) < -30),
                mel=float(np.median(f("mel_pct"))), mel_default=float(np.median(f("mel_pct", d))), stft=float(np.median(f("stft_logmag_db"))),
                worst=float(abs(lv[worst])), worst_at=f"{rows[worst]['setting']}/{rows[worst]['input']} {lv[worst]:+.1f}",
                level_default=float(np.median(f("level_db", d))), left=float(np.median(f("difference_left_db"))))


def played(a, b):
    """Mel and the waveform measure together: below 0 means a is better."""
    return (a["mel"] - b["mel"]) / MEL_UNIT + (a["left"] - b["left"]) / LEFT_UNIT


def joint(a, b):
    """The average of the played material's figure (DI fixtures and takes) and the hot held-out pool pieces' where both were scored."""
    return (played(a, b) + played(a["held_hot"], b["held_hot"])) / 2 if "held_hot" in a and "held_hot" in b else played(a, b)


def better(a, b):
    """The pick rule: the joint figure outside its noise decides, else the worst level miss over settings if it differs by more
    than 0.5 dB, else the lower joint figure."""
    j = joint(a, b)
    if abs(j) > NOISE["joint"]:
        return j < 0
    if abs(a["worst"] - b["worst"]) > NOISE["worst"]:
        return a["worst"] < b["worst"]
    return j < 0


def beats(a, b):
    """A candidate replaces the incumbent only by more than the noise: the joint figure, or inside it the worst level miss."""
    j = joint(a, b)
    return (j < -NOISE["joint"] and played(a, b) <= float(RECIPE["chooser"]["PLAYED_MAX"])) or (abs(j) <= NOISE["joint"] and a["worst"] < b["worst"] - NOISE["worst"])


def plays(v):
    """Finite, not silent, and a Lite really playing: the player falls back to Full on a profile it refuses (NaN), which then
    matches Full far below any Lite's difference left."""
    return v["finite"] and v["engaged"] and not v["silent"] and v["left"] > -60


def pick(scored):
    """Not finite, silent or not playing (Lite == Full bit for bit) is out, so is one louder than Full at max boost on the hot take
    unless all are (then the least loud stays); the incumbent (shipped, else the derived EqLight) holds unless a candidate beats it."""
    ok = [n for n, s in scored.items() if plays(s)]
    loud = {n: max(scored[n].get("hot", 0.0) - HOT_BAR, 0.0) for n in ok}
    ok = [n for n in ok if loud[n] == min(loud.values())]
    inc = next((n for n in ("shipped", "derived") if n in ok), None)
    rivals = [n for n in ok if n != inc and (inc is None or beats(scored[n], scored[inc]))]
    best = None
    for n in rivals:
        if best is None or better(scored[n], scored[best]):
            best = n
    return best or inc


# ---------- 5. one section, end to end ----------
def section(slug, stem, doc, sid, kind, shipped_file, log, timing):
    t0 = time.monotonic()
    if kind not in ("preamp", "drive", "power", "eq"):
        log(f"[{sid}] {kind}: not automatic yet: {NOT_AUTOMATIC.get(kind, 'no Lite route')}")
        return dict(section=sid, kind=kind, pick=None, note=NOT_AUTOMATIC.get(kind, "no Lite route"))
    pool, pool_s, pool_note = pool_for(slug, "device" if kind in ("drive", "eq") else kind, doc, log)
    shipped = git("show", f"{REF}:schematics/power-profiles/{shipped_file}").decode() if shipped_file else None
    work = f"{SCR}/fit/view-{slug}-{sid}"
    shutil.rmtree(work, ignore_errors=True)
    ctl = view(pool, kind, work); shutil.rmtree(work)
    if kind == "preamp":
        effects(doc, ctl, bench(REF))
    cands = candidates(kind, ctl, shipped if kind == "power" else None)
    log(f"[{sid}] {kind}: pool {pool_note}; candidates " + ", ".join(c[0] for c in cands) + (" + shipped" if shipped else ""))
    names = [c["name"] for c in ctl if not c.get("switch")]
    g, sets = settings(kind, doc, names)
    bnch = bench(REF)
    rdir, sdir, pdir = (f"{OUT}/{slug}/{x}-{sid}" for x in ("refs", "scores", "profiles"))
    for d in (rdir, sdir, pdir):
        os.makedirs(d, exist_ok=True)
    x_in = {n: np.fromfile(p, "<f4") for n, p in sp.INPUTS.items()}
    hx, htab, held, peak, piece, skip = heldout(pool, kind)
    hot = set(held[np.argsort(-peak)[:len(held) // 4]])
    full_s = [0.0]

    def full(name):  # Preview Full of the exact circuit, once per input; kept as the section's reference renders
        p = f"{rdir}/{name}.f32"
        meta = dict(settings=[s[0] for s in sets], bench=bnch, circuit=circuit(doc))
        if os.path.exists(p) and os.path.exists(p + ".json") and json.load(open(p + ".json")) == meta:
            full_s[0] += float(open(p + ".s").read()) if os.path.exists(p + ".s") else float("nan")  # nan: rendered before times were kept
            return np.fromfile(p, "<f4")
        y, dt = render(bnch, doc, np.tile(x_in[name], len(sets)), grid(g, sets), len(x_in[name]), flags(kind, False), p)
        json.dump(meta, open(p + ".json", "w")); open(p + ".s", "w").write(f"{dt:.0f}"); full_s[0] += dt
        return y

    with ThreadPoolExecutor(len(cands) + len(x_in)) as ex:
        fits = [ex.submit(pruned, lambda c: run_fit(slug, sid, c, pool, kind, shipped, log), cands, log, SEEDS[kind])] if kind in GATED else [ex.submit(run_fit, slug, sid, c, pool, kind, shipped, log) for c in cands]
        refs = {n: ex.submit(full, n) for n in x_in}
        href = ex.submit(render, bnch, doc, hx, htab, piece, flags(kind, False), f"{rdir}/pool-heldout.f32")
        fits = fits[0].result() if kind in GATED else [f.result() for f in fits]
        refs = {n: f.result() for n, f in refs.items()}
        href = href.result()[0]
    timing.update(pool_s=round(pool_s), fit_s={f["name"]: f["seconds"] for f in fits}, fit_machine={f["name"]: f["machine"] for f in fits},
                  full_render_s=round(full_s[0]) if np.isfinite(full_s[0]) else "cached, time not kept")
    # the torch model's output at default on take 191805: a power Lite hears the exact preamp at the cut
    x191 = x_in["take-191805"]
    if kind == "power":
        gp = {k: v for k, v in g.items()}
        p = f"{rdir}/preamp-out-take-191805.f32"
        x191 = np.fromfile(p, "<f4") if os.path.exists(p) else render(bnch, doc, x191, grid(gp, sets[:1]), len(x191), flags("preamp", False), p)[0]
    np.asarray(x191, "<f4").tofile(f"{SCR}/x191-{slug}-{sid}.f32")
    json.dump({c["name"]: c["default"] for c in ctl}, open(f"{SCR}/pos-{slug}-{sid}.json", "w"))
    models = {}

    def export(f):
        envf = f"{SCR}/env-{slug}-{sid}-{f['name']}.json"; json.dump(f["env"], open(envf, "w"))
        prof, yt = f"{pdir}/{f['name']}.json", f"{SCR}/torch-{slug}-{sid}-{f['name']}.f32"
        r = subprocess.run(["nice", "-n", "19", PY, __file__, "_torch", f["fitter"], envf, f["pt"], prof, f"{SCR}/x191-{slug}-{sid}.f32",
                            f"{SCR}/pos-{slug}-{sid}.json", yt], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"export {f['name']}: {r.stderr[-400:]}")
        models[f["name"]] = (open(prof).read(), np.fromfile(yt, "<f4")); os.remove(yt); os.remove(envf)
    for f in fits:
        export(f)
    if shipped:
        models["shipped"] = (shipped, None)
    hs, verdict, best = {}, None, None
    if kind in GATED:
        if shipped:
            open(f"{pdir}/shipped.json", "w").write(shipped)
            hs["shipped"] = dict(heldscore(kind, pool, RECIPE[kind], f"{pdir}/shipped.json"), size=lite_size(shipped))
        hs.update({f["name"]: dict(heldscore(kind, pool, f["env"], f["pt"]), size=lite_size(models[f["name"]][0])) for f in fits})
        kept, best, verdict = gate(hs)
        log(f"[{sid}] held-out gate: {verdict}; " + "; ".join(f"{n} sel {h['sel']:.2f} lev {h['lev']:.2f} clip {h['clip']:.2f} hot p95 {h['hot_p95']:.1f} size {h['size']}" for n, h in hs.items()))
        models = {n: models[n] for n in {kept, "shipped"} & models.keys()}
    if kind == "eq":
        models["derived"] = (None, None)
    lite_s, scored, parity = [0.0], {}, {}

    def score(name):
        rows = []
        for inp, x in x_in.items():
            p = f"{SCR}/lite-{slug}-{sid}-{name}-{inp}.f32"
            text = models[name][0]
            fname = text and f"autolite-{slug}-{sid}-{name}-{hashlib.sha1(text.encode()).hexdigest()[:8]}.json"
            y, dt = render(bnch, with_model(doc, sid, kind, fname) if text else doc, np.tile(x, len(sets)), grid(g, sets), len(x), flags(kind, True), p, text and {fname: text})
            os.remove(p); lite_s[0] += dt
            n = len(x)
            for i, (sn, _) in enumerate(sets):
                rows.append(dict(candidate=name, setting=sn, input=inp, **sp.segments_metrics(refs[inp][i * n:(i + 1) * n], y[i * n:(i + 1) * n])))
                if inp == "take-191805" and sn == "default" and models[name][1] is not None:
                    a, b = y[:n].astype(np.float64)[SETTLE:], models[name][1].astype(np.float64)[SETTLE:n]
                    parity[name] = float(10 * np.log10(np.sum((a - b) ** 2) / np.sum(b ** 2) + 1e-30))
        p = f"{SCR}/lite-{slug}-{sid}-{name}-pool.f32"
        y, dt = render(bnch, with_model(doc, sid, kind, fname) if text else doc, hx, htab, piece, flags(kind, True), p, text and {fname: text})
        os.remove(p); lite_s[0] += dt
        prows = [dict(candidate=name, setting="default", input=f"pool piece {j}", **sp.segments_metrics(href[i * piece + skip:(i + 1) * piece], y[i * piece + skip:(i + 1) * piece]))
                 for i, j in enumerate(held)]
        with open(f"{sdir}/{name}.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, list(rows[0])); w.writeheader(); w.writerows(rows + prows)
        scored[name] = dict(summarize(rows), held=summarize(prows), held_hot=summarize([r for r, j in zip(prows, held) if j in hot]))

    with ThreadPoolExecutor(3) as ex:
        list(ex.map(score, models))

    def more(new):  # fit, export and score extra candidates
        with ThreadPoolExecutor(len(new)) as ex:
            got = list(ex.map(lambda c: run_fit(slug, sid, c, pool, kind, shipped, log), new))
        fits.extend(got); cands.extend(new)
        timing["fit_s"].update({f["name"]: f["seconds"] for f in got}); timing["fit_machine"].update({f["name"]: f["machine"] for f in got})
        for f in got:
            export(f)
        with ThreadPoolExecutor(3) as ex:
            list(ex.map(score, [f["name"] for f in got]))

    best = best if kind in GATED else pick(scored)
    first, runner = best, None
    for n in (n for n, v in scored.items() if n not in (best, "shipped", "derived") and plays(v)):
        runner = n if runner is None or better(scored[n], scored[runner]) else runner
    near = [n for n in {runner, "shipped"} if n in scored and n != best and best and abs(joint(scored[n], scored[best])) <= NOISE["joint"]]
    again = [c for c in cands if near and kind not in GATED and os.environ.get("AUTOLITE_SEED2", "1") == "1" and c[0] in {best, *near} and c[3] == "poolfit.py"]  # finetune.py seeds itself: no second draw
    if again:
        log(f"[{sid}] {best} is within the noise bar of {', '.join(near)}: second seed of " + ", ".join(c[0] for c in again))
        more([(f"{n}-s1", dict(e, SEED="1"), d, sc, sh) for n, e, d, sc, sh in again])
        best = pick(scored)
        log(f"[{sid}] second seed: pick {first} -> {best}")
    timing.update(lite_render_s=round(lite_s[0]), section_s=round(time.monotonic() - t0))
    log(f"[{sid}] {kind}: candidate table (mel % median over settings x {len(x_in)} inputs; worst |level| dB; difference left dB median; plugin vs torch dB)")
    for n, s in scored.items():
        log(f"    {'*' if n == best else ' '} {n:16s} mel {s['mel']:5.1f} (default {s['mel_default']:5.1f})  worst {s['worst']:5.1f} ({s['worst_at']})  "
            f"left {s['left']:6.1f}  hot mel {s['held_hot']['mel']:5.1f} left {s['held_hot']['left']:6.1f} worst {s['held_hot']['worst']:4.1f}  joint vs shipped {joint(s, scored['shipped']) if 'shipped' in scored else float('nan'):+6.1f}  stft {s['stft']:4.1f}  default level {s['level_default']:+5.2f}  plugin-torch {parity.get(n, float('nan')):6.1f}"
            f"  {'' if s['finite'] and s['engaged'] and not s['silent'] else 'OUT'}  fit {timing['fit_s'].get(n, '-')} s")
    log(f"[{sid}] pick: {'keep shipped' if best == 'shipped' else best}")
    joints = {n: dict(played=played(v, scored["shipped"]), hot=played(v["held_hot"], scored["shipped"]["held_hot"]), average=joint(v, scored["shipped"]),
                      rule="beats shipped" if beats(v, scored["shipped"]) else "played bar" if joint(v, scored["shipped"]) < -NOISE["joint"] else "within noise or worse")
              for n, v in scored.items() if n != "shipped"} if "shipped" in scored else {}
    if best not in (None, "shipped", "derived"):
        shutil.copy(f"{pdir}/{best}.json", f"{OUT}/{slug}/{(shipped_file or stem + ('-preamp' if kind == 'preamp' else '') + '.json')}")
    dbrows(slug, stem, sid, kind, shipped_file, pool, fits, scored, parity, best, sdir, len(x_in), hs, verdict)
    results_md()
    return dict(section=sid, kind=kind, pool=pool_note, pick=best, scored=scored, joints=joints, parity=parity, timing=timing,
                seed2=None if not again else first != best, held=hs, verdict=verdict)


def litesdb(*a):
    for _ in range(30):
        r = subprocess.run(["python3", LITESDB, *a], capture_output=True, text=True)
        if "locked" not in r.stderr:
            if r.returncode:
                raise RuntimeError(f"litesdb {a[0]}: {r.stderr[-300:]}")
            return (re.findall(r"\d+", r.stdout) or [""])[-1]
        time.sleep(10)
    raise RuntimeError(r.stderr)


def dbrows(slug, stem, sid, kind, shipped_file, pool, fits, scored, parity, best, sdir, n_in, hs, verdict):
    device = (shipped_file or f"{stem}{'-preamp' if kind == 'preamp' else ''}.json")[:-5]
    derived = dict(name="derived", shape="n/a (derived EqLight, no training)", script="", env={}, fitter="none (the app derives it)", sha1="",
                   log=f"{OUT}/{slug}/autolite.log", machine="none")
    for f in fits + ([derived] if "derived" in scored else []):
        with sqlite3.connect(f"{DATA}/lites.sqlite3", timeout=60) as c:  # a re-run supersedes this candidate's earlier row
            c.execute("update fit set status='superseded' where device=? and kind=? and status='experiment' and note like ?",
                      (device, kind, f"autolite candidate {f['name']};%"))
            old = c.execute("select max(id) from fit where device=? and kind=? and status='shipped'", (device, kind)).fetchone()[0]
        fid = litesdb("add-fit", f"device={device}", f"section={ {'power': 'power amp'}.get(kind, kind) }", f"kind={kind}", "status=experiment",
                      f"date={time.strftime('%Y-%m-%d')}", f"data_folder={pool}", "data_kind=all-knobs pool (POOL-SPEC, verify_pool.py ok)", "rendered_in=Preview (--live-preview)",
                      f"optimizer={'none' if not f['script'] else OPTIMIZER['power' if f['script'] == 'finetune.py' else 'power-scratch' if kind == 'power' else 'drive' if kind == 'eq' else kind]}",
                      f"shape={f['shape']}" + ("; K knob_clip" if f['env'].get('SHAPE_ROWS') else ""),
                      f"started_from={'previous profile ' + shipped_file if f['script'] == 'finetune.py' else 'scratch' if f['script'] else 'derived from the drawn circuit'}",
                      "loss_settings=" + " ".join(f"{k}={v}" for k, v in f["env"].items()), f"fitter_file={f['fitter'] + '/' + f['script'] + ' + fastfit.py' if f['script'] else f['fitter']}",
                      f"fitter_sha1={f['sha1']}", f"command_or_log={f['log']}", f"machine={f['machine']}", f"ledger={OUT}/RESULTS.md",
                      f"note=autolite candidate {f['name']}; " + ("PICK" if best == f["name"] else f"not picked (pick: {best})")
                      + (f"; replaces shipped fit {old} at merge" if old else "") + (f"; attempt {f['attempt']}" if f.get("attempt", 1) > 1 else "")
                      + (f"; held-out gate: {verdict}" if verdict else ""))
        for k, v in hs.get(f["name"], {}).items():
            if k in ("sel", "lev", "clip", "clip_worst", "hot_p95", "gain_p95", "silence", "size") and v is not None:
                litesdb("add-result", fid, "measured_by=autolite held-out gate (torch)", "input=held-out pool pieces", "setting=pool knobs", f"metric={k}",
                        f"value={v:.6g}", f"unit={dict(lev='dB', clip='dB', clip_worst='dB', silence='rms', size='values').get(k, 'mel % + dB')}", f"source={OUT}/{slug}/RESULT.json")
        s = scored.get(f["name"])
        if not s:
            continue
        for metric, setting, v, unit in (("mel_pct", "all (default + extremes)", s["mel"], "%"), ("mel_pct", "default", s["mel_default"], "%"),
                                         ("level_db", "worst over settings", s["worst"], "dB"), ("level_db", "default", s["level_default"], "dB"),
                                         ("difference_left_db", "all (default + extremes)", s["left"], "dB")):
            litesdb("add-result", fid, "measured_by=autolite 2026-12-03 uniform scorer", f"input={n_in} inputs median", f"setting={setting}",
                    f"metric={metric}", f"value={v:.3f}", f"unit={unit}", f"source={sdir}/{f['name']}.csv")
        for band, h in (("held-out pool pieces", s["held"]), ("held-out pool pieces, loudest quarter by input peak", s["held_hot"])):
            for metric, v, unit in (("mel_pct", h["mel"], "%"), ("difference_left_db", h["left"], "dB"), ("level_db", h["worst"], "dB")):
                litesdb("add-result", fid, "measured_by=autolite hot-level score", f"input={band}, median", "setting=pool knobs (worst for level_db)",
                        f"metric={metric}", f"value={v:.3f}", f"unit={unit}", f"source={sdir}/{f['name']}.csv")
        if f["name"] in parity:
            litesdb("add-result", fid, "measured_by=autolite plugin check", "input=take-191805", "setting=default", "metric=plugin_vs_torch_db",
                    f"value={parity[f['name']]:.1f}", "unit=dB", f"source={sdir}/{f['name']}.csv")


def section_line(slug, s):
    sc, pk = s.get("scored") or {}, s.get("pick")
    if not sc:
        return f"| {slug} | {s['section']} | {s['kind']} | not automatic yet: {s.get('note')} | | | |"
    sh, p = sc.get("shipped"), sc.get(pk) if pk else None
    vs = "no shipped Lite" if not sh else "keeps shipped" if pk == "shipped" else (
        f"joint {joint(p, sh):+.1f}: mel {p['mel']:.1f} vs {sh['mel']:.1f}, worst level {p['worst']:.1f} vs {sh['worst']:.1f} dB, left {p['left']:.1f} vs {sh['left']:.1f} dB" if p else "nothing passes")
    return (f"| {slug} | {s['section']} | {s['kind']} | {', '.join(n for n in sc if n != 'shipped')} | {pk or '-'} | {vs} | "
            f"plugin vs torch {s['parity'].get(pk, float('nan')):.1f} dB |" if pk and pk != "shipped" else
            f"| {slug} | {s['section']} | {s['kind']} | {', '.join(n for n in sc if n != 'shipped')} | {pk or '-'} | {vs} | done for every candidate |")


def results_md():
    """RESULTS.md: per device the sections and picks (against the shipped Lite), devices still running from their log, then every candidate."""
    top = open(f"{OUT}/TOP.md").read().splitlines() if os.path.exists(f"{OUT}/TOP.md") else []  # merge notes, kept at the top
    head = top + ["# autolite 2026-12-03: running results (rewritten after every section)", "",
            "## Picks", "", "| device | section | type | candidates | pick | pick vs shipped (joint vs shipped, mel %, worst level, difference left) | plugin check |", "|" + "---|" * 7]
    for d in sorted(glob.glob(f"{OUT}/*/autolite.log")):
        slug, rp = d.split("/")[-2], os.path.dirname(d) + "/RESULT.json"
        if os.path.exists(rp):
            r = json.load(open(rp))
            head += [section_line(slug, s) for s in r["sections"]]
            t = r["timing"]
            head.append(f"| {slug} | time | | total {t['total_s']} s | | " + "; ".join(f"{k}: pool {v.get('pool_s')} s, fits {v.get('fit_s')}, Full {v.get('full_render_s')} s, Lite {v.get('lite_render_s')} s"
                                                                          for k, v in t["sections"].items()) + " | |")
        else:
            lines = open(d).read().splitlines()
            parts = next((l for l in reversed(lines) if l.startswith("== ")), "").split(": ", 1)[-1]
            done = sorted({l.split(":")[0].strip() for l in lines if "fitted in" in l})
            picks = [l for l in lines if "] pick:" in l]
            head.append(f"| {slug} | running | {parts[:150]} | fitted so far: {', '.join(done) or 'none'} | {'; '.join(picks) or '-'} | | |")
    head += ["", "## Every candidate", ""]
    open(f"{OUT}/RESULTS.md", "w").write("\n".join(head) + "\n")
    results_table()
    if os.path.exists(f"{OUT}/NOTES.md"):
        open(f"{OUT}/RESULTS.md", "a").write("\n" + open(f"{OUT}/NOTES.md").read())


def results_table():
    lines = ["| device | section | type | pool | candidate | mel % | mel % default | worst level dB | left dB | joint vs shipped | plugin-torch dB | fit s | pick |", "|" + "---|" * 13]
    for p in sorted(glob.glob(f"{OUT}/*/RESULT.json")):
        r = json.load(open(p))
        for s in r["sections"]:
            for n, v in (s.get("scored") or {}).items():
                lines.append(f"| {r['slug']} | {s['section']} | {s['kind']} | {s['pool']} | {n} | {v['mel']:.1f} | {v['mel_default']:.1f} | {v['worst']:.1f} ({v['worst_at']}) "
                             f"| {v['left']:.1f} | {joint(v, s['scored']['shipped']) if 'shipped' in s['scored'] else float('nan'):+.1f} | {s['parity'].get(n, float('nan')):.1f} | {s['timing']['fit_s'].get(n, '-')} | {'**PICK**' if s['pick'] == n else ''} |")
            if not s.get("scored"):
                lines.append(f"| {r['slug']} | {s['section']} | {s['kind']} | | not automatic yet: {s.get('note')} | | | | | | | | |")
        lines.append(f"| {r['slug']} | time | | | {json.dumps(r['timing'])} | | | | | | | | |")
    open(f"{OUT}/RESULTS.md", "a").write("\n".join(lines) + "\n")


def repick():
    """The pick step again over every finished device (after a rule change): RESULT.json and the pick file follow, fits stay."""
    for p in sorted(glob.glob(f"{OUT}/*/RESULT.json")):
        r = json.load(open(p))
        for s in r["sections"]:
            if s.get("scored") and not s.get("verdict"):
                new = pick(s["scored"])
                if new != s["pick"]:
                    print(f"{r['slug']} {s['section']}: pick {s['pick']} -> {new}")
                s["pick_before_joint_rule"], s["pick"] = s.get("pick_before_joint_rule", s["pick"]), new
        json.dump(r, open(p, "w"), indent=1)
    results_md()


def main(path):
    global DOCPATH
    DOCPATH = path
    doc, stem = json.loads(git("show", f"{REF}:{path}")), os.path.basename(path)[:-8]
    slug = slugify(stem)
    os.makedirs(f"{OUT}/{slug}", exist_ok=True); os.makedirs(SCR, exist_ok=True)
    logf = open(f"{OUT}/{slug}/autolite.log", "a")
    lock = threading.Lock()

    def log(s):
        with lock:
            print(s, flush=True); logf.write(s + "\n"); logf.flush()
    t0 = time.monotonic()
    P, source, whole = parts(doc, stem)
    if source == "declared":  # an id declared per switch throw: the drawn throws' row here (switchlite.py fits the rest), as they share work dirs
        ids = [p[0] for p in P]
        P = [p for p, sec in zip(P, [s for s in doc["profileSections"] if not s.get("detected")]) if ids.count(p[0]) == 1 or sec is playing(doc, p[0])]
    log(f"== {path} ({git('rev-parse', '--short', REF).decode().strip()}): parts from {source}: " + ", ".join(f"{s} -> {k}" for s, k, _ in P)
        + (f"; whole-device rule: {whole[0]} ({whole[1]})" if whole else ""))
    P = [p for p in P if p[1] in os.environ.get("AUTOLITE_KINDS", p[1]).split(",")]  # a run that refits some types only
    if not P:
        return
    mod = module_for(P[0][1]) if len(P) == 1 else None
    rec = mod.run(path, REF) if mod else None
    if rec:  # a kind module fitted the device end to end and returns the record this file writes
        json.dump(rec, open(f"{OUT}/{slug}/RESULT.json", "w"), indent=1)
        results_md()
        return
    timings = {s: {} for s, _, _ in P}
    with ThreadPoolExecutor(len(P)) as ex:
        res = list(ex.map(lambda p: section(slug, stem, doc, p[0], p[1], p[2], log, timings[p[0]]), P))
    timing = dict(total_s=round(time.monotonic() - t0), sections=timings)
    log(f"== time: total {timing['total_s']} s; " + "; ".join(f"{s}: pool {t.get('pool_s')} s, fits {t.get('fit_s')}, Full renders {t.get('full_render_s')} s, "
                                                             f"Lite renders {t.get('lite_render_s')} s" for s, t in timings.items()))
    json.dump(dict(slug=slug, doc=path, parts_from=source, whole_rule=whole, sections=res, timing=timing), open(f"{OUT}/{slug}/RESULT.json", "w"), indent=1)
    results_md()


if __name__ == "__main__":
    if sys.argv[1] == "_torch":
        torch_mode(*sys.argv[2:9])
    elif sys.argv[1] == "_held":
        held_mode(*sys.argv[2:6])
    elif sys.argv[1] == "--classify-all":
        classify_all()
    elif sys.argv[1] == "--repick":
        repick()
    else:
        try:
            main(sys.argv[1])
        except Yielded as e:
            print(f"== yielded: {e}", flush=True)
            sys.exit(75)
