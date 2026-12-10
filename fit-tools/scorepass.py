#!/usr/bin/env python3
"""scorepass.py <kind> <slug> [--only-default] [--inputs a,b] [--jobs 2]: Lite vs Full of one shipped device through the plugin bench
(Preview, calibration render, every other Lite switch Full, the kind's own switch Full=0 / Lite=2), one render per input with the
settings played back to back (--reset-every = clip length, --knob-schedule one row per setting). Writes results/<kind>/<slug>.csv.
Method (bench flags, knob schedule, 4800-sample settle, level and difference-left) is the one of eqrun.py, ev.py and plugincheck.py."""
import os, re, sys, json, csv, shutil, subprocess, time, glob
import numpy as np
from concurrent.futures import ThreadPoolExecutor, ProcessPoolExecutor

DATA = os.environ.get("LIVEWDF_FIT_DATA", os.path.expanduser("~/Documents/livewdf-power-profile-data"))
R = f"{DATA}/score-pass-2026-12-03"
BENCH = os.environ.get("BENCH") or os.path.expanduser("~/.cache/livewdf-builds/8fb315c70696ed6ed4f29d7730068caa42440f64/LiveWDF_PluginBench")
RES = os.environ.get("RESDIR", "results")
SCHEM = os.environ["SCHEM"]
WORK = os.environ["WORK"]
VAL = f"{DATA}/validation-inputs-2026-12-02"
INPUTS = {n: f"{VAL}/{n}.f32" for n in ["di-pf300-bends", "di-pf300-chords", "di-pf300-palm-mutes", "di-sire-t7-performance", "di-strat-single-notes", "take-143950", "take-214050"]}
INPUTS["take-191805"] = f"{DATA}/klon-centaur/refs-2026-12-02/di.f32"
SWITCH = {"drive": "lite_drives", "eq": "lite_eqs", "dynamics": "lite_dynamics", "modulation": "lite_modulation", "preamp": "lite_preamp", "power": "lite_power_amp"}
BANDS = [("band_lt200_db", 0, 200), ("band_200-800_db", 200, 800), ("band_800-3k_db", 800, 3000), ("band_3-8k_db", 3000, 8000)]
SETTLE = 4800
LEVEL = re.compile(r"^(level|volume|output|out|master|channel fader|fader|input trim|trim)$", re.I)
GAIN = re.compile(r"gain|drive|dist|fuzz|sustain|attack|sensitiv|compress|peak reduction|^in$|^input$|threshold|ratio", re.I)
db = lambda a: 10 * np.log10(np.mean(np.asarray(a, np.float64) ** 2) + 1e-30)


def cores_jobs():
    """Owner rule 2026-12-03: no standalone running -> 5 renders on cores 6-21, else 2 on 12-21."""
    if os.environ.get("JOBS"): return int(os.environ["JOBS"]), os.environ.get("CORES", "6-21")
    busy = subprocess.run(["pgrep", "-x", "LiveWDF-[a-z0-9]+"], capture_output=True).returncode == 0
    return (2, "12-21") if busy else (5, "6-21")


def groups(d):
    g = {}
    for c in d["components"]:
        p = c.get("properties", {})
        if c["type"] in ("pot", "varres") and p.get("internal") != "true":
            g.setdefault(p.get("label") or c["id"], {"members": [], "default": c["values"]["pos"]})["members"].append(c["id"])
    return g


def slugname(label):
    s = re.sub(r"(\d) (hz|khz)", r"\1\2", label.lower())
    return re.sub(r"[^a-z0-9.]+", "-", s).strip("-")


def fmt(v):
    return f"{v:g}"


def settings_for(kind, g, gain_override=None, level_override=None):
    out = [("default", {})]
    for lab in g:
        n = slugname(lab)
        lv = LEVEL.match(lab) if level_override is None else lab in level_override
        gn = (GAIN.search(lab) and not lv and not (kind == "dynamics" and re.search("attack|release|hold|decay", lab, re.I))) if gain_override is None else lab in gain_override
        if kind == "eq":
            gn = bool(re.fullmatch(r"gain", lab, re.I))
        lo = 0.1 if lv else 0.0
        pts = [lo] + ([0.3] if gn else []) + [1.0]
        out += [(f"{n}-{fmt(p)}", {lab: p}) for p in pts]
    return out


EDGES = np.logspace(np.log10(40.0), np.log10(18000.0), 41)
WIN = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(2048) / 2048)
FREQ = np.fft.rfftfreq(2048, 1 / 48000)
BAND_IDX = [np.where((FREQ >= lo) & (FREQ < hi))[0] for lo, hi in zip(EDGES[:-1], EDGES[1:])]


def stft_mag(a):
    """|STFT| window 2048 hop 512 Hann periodic, centred with reflect padding (torch.stft defaults): [frames, 1025]."""
    p = np.pad(a, 1024, mode="reflect"); n = 1 + (len(p) - 2048) // 512
    out = np.empty((n, 1025), np.float32)
    for i in range(0, n, 512):
        idx = np.arange(i, min(i + 512, n))[:, None] * 512 + np.arange(2048)[None, :]
        out[i:i + 512] = np.abs(np.fft.rfft(p[idx] * WIN, axis=1))
    return out


def spectral(f, l):
    """mel_pct: holdout.py's mel p50 (40 log bands 40 Hz-18 kHz of the STFT magnitude, per frame sum|L-F|/sum F, median, frames above
    1e-3 of the loudest); stft_logmag_db: mean |20log10|L| - 20log10|F|| over bins and frames where F is above -60 dB re its peak."""
    P, T = stft_mag(l.astype(np.float32)), stft_mag(f.astype(np.float32))
    Pb = np.stack([P[:, b].sum(1) for b in BAND_IDX]); Tb = np.stack([T[:, b].sum(1) for b in BAND_IDX])
    e = Tb.sum(0); keep = e > e.max() * 1e-3
    rel = (np.abs(Pb - Tb).sum(0) / np.maximum(e, 1e-30))[keep]
    mask = T > T.max() * 1e-3
    d = np.abs(20 * np.log10(P[mask] + 1e-12) - 20 * np.log10(T[mask] + 1e-12))
    return 100 * float(np.median(rel)), float(d.mean())


def segments_metrics(f, l):
    f = f[SETTLE:].astype(np.float64); l = l[SETTLE:].astype(np.float64)
    r = {"level_db": db(l) - db(f), "difference_left_db": db(l - f) - db(f)}
    F = np.abs(np.fft.rfft(f)) ** 2; L = np.abs(np.fft.rfft(l)) ** 2
    fr = np.fft.rfftfreq(len(f), 1 / 48000)
    for name, lo, hi in BANDS:
        m = (fr >= lo) & (fr < hi)
        r[name] = 10 * np.log10(L[m].sum() + 1e-30) - 10 * np.log10(F[m].sum() + 1e-30)
    r["mel_pct"], r["stft_logmag_db"] = spectral(f, l)
    r["identical"] = float(np.array_equal(f, l))
    r["full_rms_dbfs"], r["lite_rms_dbfs"] = db(f), db(l)
    return r


def render(w, doc, x, sched_ids, rows, reset, lite_switch, lite, home, core=None):
    core = core or cores_jobs()[1]
    os.makedirs(w, exist_ok=True)
    json.dump(doc, open(f"{w}/doc.livewdf", "w"))
    x.astype("<f4").tofile(f"{w}/in.f32")
    args = []
    if sched_ids:
        with open(f"{w}/s.csv", "w") as f:
            f.write(",".join(sched_ids) + "\n")
            for r in rows:
                f.write(",".join(f"{v:.6f}" for v in r) + "\n")
        args = ["--knob-schedule", f"{w}/s.csv"]
    cmd = ["livewdf-slot", "render", "env", f"HOME={home}", "taskset", "-c", core, "nice", "-n", "19", BENCH, f"{w}/doc.livewdf",
           "--calibration-render", f"{w}/in.f32", f"{w}/out.f32", "--live-preview", "--power-profile", "off", "--reset-every", str(reset), *args,
           "--set", lite_switch, "2" if lite else "0"]
    while os.path.exists(os.path.expanduser("~/.cache/livewdf-slots/pause")): time.sleep(10)
    t = time.time()
    r = subprocess.run(cmd, capture_output=True, text=True)
    return r.returncode, (r.stdout + r.stderr), time.time() - t


def run_device(kind, slug, docpath, inputs=None, only_default=False, jobs=None, gain_override=None, level_override=None, extra_sets=None):
    jobs = jobs or cores_jobs()[0]
    doc = json.load(open(docpath))
    g = groups(doc)
    sets = settings_for(kind, g, gain_override, level_override)
    if only_default: sets = sets[:1]
    if os.environ.get("SETFILTER"): sets = [s for s in sets if s[0] in os.environ["SETFILTER"].split(",")]
    ids = [m for lab in g for m in g[lab]["members"]]
    rows = [[(s[1].get(lab, g[lab]["default"])) for lab in g for _ in g[lab]["members"]] for s in sets]
    switch = SWITCH[kind]
    home = f"{WORK}/home"; os.makedirs(home, exist_ok=True)
    names = inputs or list(INPUTS)
    out = f"{R}/{RES}/{kind}"; os.makedirs(out, exist_ok=True)
    res = {}
    def one(job):
        name, lite = job
        x = np.fromfile(INPUTS[name], "<f4"); n = len(x)
        w = f"{WORK}/{kind}-{slug}-{name}-{'lite' if lite else 'full'}"
        code, msg, dt = render(w, doc, np.tile(x, len(sets)), ids, rows, n, switch, lite, home)
        y = np.fromfile(f"{w}/out.f32", "<f4") if code == 0 and os.path.exists(f"{w}/out.f32") else None
        shutil.rmtree(w, ignore_errors=True)
        return job, code, msg, dt, y, n
    todo = [(n, l) for n in names for l in (0, 1)]
    outs = {}
    with ThreadPoolExecutor(jobs) as ex:
        for job, code, msg, dt, y, n in ex.map(one, todo):
            outs[job] = (code, msg, dt, y, n)
            print(f"{slug} {job[0]} {'lite' if job[1] else 'full'} rc={code} {dt:.0f}s", flush=True)
    rowsout, errors, notes = [], [], set()
    pend = []
    with ProcessPoolExecutor(4) as pp:
        for name in names:
            cf, mf, tf, yf, n = outs[(name, 0)]; cl, ml, tl, yl, _ = outs[(name, 1)]
            if cf or cl or yf is None or yl is None:
                errors.append(f"{name}: full rc={cf} {mf.strip()[-200:]} | lite rc={cl} {ml.strip()[-200:]}"); continue
            for line in (ml + mf).splitlines():
                if "plays Full" in line or "falls back" in line.lower(): notes.add(line.strip()[:200])
            for i, (sn, _) in enumerate(sets):
                pend.append((dict(device=slug, kind=kind, setting=sn, input=name, full_s=round(tf, 1), lite_s=round(tl, 1)),
                             pp.submit(segments_metrics, yf[i * n:(i + 1) * n], yl[i * n:(i + 1) * n])))
        rowsout = [dict(**h, **fu.result()) for h, fu in pend]
    path = f"{out}/{slug}.csv"
    if rowsout:
        with open(path, "w", newline="") as fh:
            w_ = csv.DictWriter(fh, list(rowsout[0])); w_.writeheader(); w_.writerows(rowsout)
    json.dump(dict(slug=slug, doc=docpath, settings=[s[0] for s in sets], errors=errors, notes=sorted(notes)), open(f"{out}/{slug}.meta.json", "w"), indent=1)
    return rowsout, errors, notes
