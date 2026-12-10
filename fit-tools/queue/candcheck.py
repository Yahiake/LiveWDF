#!/usr/bin/env python3
"""candcheck.py (umi-buzz-refit-2026-12-07) for any section type and multi-key `when`, on two inputs.
Plays the position's section (the one the player picks at the doc's throws) as shipped and with every candidate profile,
Preview, Lite vs Full level and difference-left. usage: candcheck.py <bench> <doc.livewdf> <section id> <when json> <profiles dir>... > JSON lines"""
import copy, glob, hashlib, itertools, json, os, shutil, subprocess, sys, tempfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import scorepass as sp  # noqa: E402

bench, path, sid, when, *pdirs = sys.argv[1:]
when = json.loads(when)
C = os.path.expanduser("~/.cache/lwdf-rescore-switch"); os.makedirs(C, exist_ok=True)
home = tempfile.mkdtemp(prefix="home-", dir=C)
IN = ("di-pf300-chords", "take-143950")
FL = {"drive": lambda on: ["--set", "lite_drives", on], "eq": lambda on: ["--set", "lite_eqs", on],
      "preamp": lambda on: ["--preamp-only", "--set", "lite_preamp", on, "--set", "lite_power_amp", "0"],
      "power-amp": lambda on: ["--set", "lite_preamp", "0", "--set", "lite_power_amp", on]}


def render(doc, x, flags):
    with tempfile.TemporaryDirectory(dir=C) as w:
        json.dump(doc, open(f"{w}/d.livewdf", "w")); np.asarray(x, "<f4").tofile(f"{w}/in.f32")
        subprocess.run(["livewdf-slot", "render", "env", f"HOME={home}", "OMP_NUM_THREADS=2", "taskset", "-c", "0-15", "nice", "-n", "19", bench,
                        f"{w}/d.livewdf", "--calibration-render", f"{w}/in.f32", f"{w}/o.f32", "--live-preview", "--power-profile", "off", "--reset-every", str(len(x)), *flags],
                       check=True, capture_output=True)
        return np.fromfile(f"{w}/o.f32", "<f4")


d = json.load(open(path))
label = lambda c: c["properties"].get("label") or c["id"]
sw = {}
for c in d["components"]:
    if c["type"] == "switch_res": sw.setdefault(label(c), []).append(c)
secs = d["profileSections"]
cur = {k: int(cs[0]["properties"].get("select", 0)) for k, cs in sw.items()}
pick = lambda t: max((s for s in secs if s["id"] == sid and all(t.get(k) == int(v) for k, v in (s.get("when") or {}).items())), key=lambda s: len(s.get("when") or {}), default=None)
target = next(s for s in secs if s["id"] == sid and (s.get("when") or {}) == when)
labs = sorted({k for s in secs for k in (s.get("when") or {})})
vals = {k: sorted({int(s["when"][k]) for s in secs if k in (s.get("when") or {})} | {0, cur[k]}) for k in labs}
tries = sorted(itertools.product(*[vals[k] for k in labs]), key=lambda v: sum(a != cur[k] for k, a in zip(labs, v)))
for v in tries:
    t = {**cur, **dict(zip(labs, v))}
    if all(t[k] == int(w) for k, w in when.items()) and pick(t) is target: break
else: sys.exit("no throws make the section play")
for k, v in t.items():
    for c in sw[k]: c["properties"]["select"] = str(v)
sys.stderr.write(f"throws {json.dumps(t)}\n")
x_in = {n: np.fromfile(sp.INPUTS[n], "<f4") for n in IN}
fl = FL[target["type"]]
full = {n: render(d, x, fl("0")) for n, x in x_in.items()}
prof = glob.glob(f"{home}/**/Factory/power-profiles", recursive=True)[0]
H = lambda f: hashlib.sha1(open(f, "rb").read()).hexdigest()
cands, seen = {"shipped": None}, {}
for pd in pdirs:
    tag = os.path.basename(os.path.dirname(pd.rstrip("/"))) if "switch-coverage" in pd or "controls-refit" in pd or "umi-buzz" in pd else os.path.basename(os.path.dirname(os.path.dirname(pd.rstrip("/"))))
    tag = {"switch-coverage-2026-12-04": "sc", "controls-refit-2026-12-06": "cr", "umi-buzz-refit-2026-12-07": "ub"}.get(next((p for p in pd.split("/") if p in ("switch-coverage-2026-12-04", "controls-refit-2026-12-06", "umi-buzz-refit-2026-12-07")), ""), "x")
    for f in sorted(glob.glob(f"{pd}/*.json")):
        h = H(f)
        if h in seen: seen[h].append(f"{tag}:{os.path.basename(f)[:-5]}"); continue
        seen[h] = [f"{tag}:{os.path.basename(f)[:-5]}"]; cands[f"{tag}:{os.path.basename(f)[:-5]}"] = f
for name, f in cands.items():
    dc = copy.deepcopy(d)
    if f:
        fn = ("cand-" + sid + "-" + name + ".json").replace(" ", "_").replace(":", "-"); shutil.copy(f, f"{prof}/{fn}")
        next(s for s in dc["profileSections"] if s["id"] == sid and (s.get("when") or {}) == when)["model"] = {"file": fn}
    res = {}
    for n, x in x_in.items():
        lite = render(dc, x, fl("2"))
        m = sp.segments_metrics(full[n], lite)
        res[n] = {"level": round(float(m["level_db"]), 2), "left": round(float(m["difference_left_db"]), 1), "same": bool(np.array_equal(full[n], lite))}
    print(json.dumps({"cand": name, "file": f, "also": [a for h, v in seen.items() if v[0] == name for a in v[1:]], "res": res}), flush=True)
shutil.rmtree(home, ignore_errors=True)
