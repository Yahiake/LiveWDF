#!/usr/bin/env python3
"""scoreamp.py: Lite vs Full of an amp section through the plugin bench, same method as scorepass.py.
preamp: --preamp-only, lite_preamp 2 (Lite) / 0 (Full), power Lite off; knobs = the preamp profile's own knobs.
power: whole amp, lite_preamp 0, lite_power_amp 2 (Lite) / 0 (Full); knobs = the power profile's own knobs plus every gain/level-type amp knob
(they drive the power stage), as the existing power rows did."""
import os, re, json, csv, shutil, sys, numpy as np
from concurrent.futures import ThreadPoolExecutor, ProcessPoolExecutor
import scorepass as sp

PROFILES = lambda: f"{sp.SCHEM}/power-profiles"
DRIVE = re.compile(r"volume|master|gain|drive|loudness|level|boost|overdrive|input|line|normal|brilliant|lead|post|pre ", re.I)


def amp_settings(kind, doc, stem, label_ok=lambda l: True, extremes_only=False):
    g = sp.groups(doc)
    prof = [k["name"] for k in json.load(open(f"{PROFILES()}/{stem}.json")).get("knobs", [])]
    labels = [l for l in g if l in prof] if kind == "preamp" else [l for l in g if l in prof or DRIVE.search(l)]
    labels = [l for l in labels if label_ok(l)]
    sets = [("default", {})]
    for lab in labels:
        n = sp.slugname(lab)
        pts = ([0.1, 1.0] if extremes_only else [0.1, 0.3, 1.0]) if DRIVE.search(lab) else [0.0, 1.0]
        sets += [(f"{n}-{sp.fmt(p)}", {lab: p}) for p in pts]
    return g, sets, labels


def run_amp(kind, stem, docpath, inputs=None, jobs=None, only_default=False, extra_flags=(), doc_edit=None, label_ok=lambda l: True, extremes_only=False, write=True, profile_stem=None):
    jobs = jobs or sp.cores_jobs()[0]
    doc = json.load(open(docpath))
    if doc_edit: doc_edit(doc)
    g, sets, labels = amp_settings(kind, doc, profile_stem or stem, label_ok, extremes_only)
    if only_default: sets = sets[:1]
    if os.environ.get("SETFILTER"): sets = [s for s in sets if s[0] in os.environ["SETFILTER"].split(",")]
    ids = [m for lab in g for m in g[lab]["members"]]
    rows = [[s[1].get(lab, g[lab]["default"]) for lab in g for _ in g[lab]["members"]] for s in sets]
    home = f"{sp.WORK}/home"; os.makedirs(home, exist_ok=True)
    names = inputs or list(sp.INPUTS)
    slug = stem
    out = f"{sp.R}/{sp.RES}/{kind}"; os.makedirs(out, exist_ok=True)

    def one(job):
        name, lite = job
        x = np.fromfile(sp.INPUTS[name], "<f4"); n = len(x)
        w = f"{sp.WORK}/{kind}-{slug}-{name}-{'lite' if lite else 'full'}"
        os.makedirs(w, exist_ok=True)
        json.dump(doc, open(f"{w}/doc.livewdf", "w"))
        np.tile(x, len(sets)).astype("<f4").tofile(f"{w}/in.f32")
        with open(f"{w}/s.csv", "w") as f:
            f.write(",".join(ids) + "\n")
            for r in rows: f.write(",".join(f"{v:.6f}" for v in r) + "\n")
        pre = kind == "preamp"
        sw = ["--set", "lite_preamp", "2" if (pre and lite) else "0", "--set", "lite_power_amp", "2" if (not pre and lite) else "0"]
        cmd = ["livewdf-slot", "render", "env", f"HOME={home}", "taskset", "-c", sp.cores_jobs()[1], "nice", "-n", "19", sp.BENCH, f"{w}/doc.livewdf",
               "--calibration-render", f"{w}/in.f32", f"{w}/out.f32", "--live-preview", "--power-profile", "off", *(["--preamp-only"] if pre else []),
               "--reset-every", str(n), "--knob-schedule", f"{w}/s.csv", *sw, *extra_flags]
        import subprocess, time
        while os.path.exists(os.path.expanduser("~/.cache/livewdf-slots/pause")): time.sleep(10)
        t = time.time(); r = subprocess.run(cmd, capture_output=True, text=True); dt = time.time() - t
        y = np.fromfile(f"{w}/out.f32", "<f4") if r.returncode == 0 and os.path.exists(f"{w}/out.f32") else None
        shutil.rmtree(w, ignore_errors=True)
        return job, r.returncode, r.stdout + r.stderr, dt, y, n

    outs = {}
    with ThreadPoolExecutor(jobs) as ex:
        for job, code, msg, dt, y, n in ex.map(one, [(n, l) for n in names for l in (0, 1)]):
            outs[job] = (code, msg, dt, y, n)
            print(f"{slug} {kind} {job[0]} {'lite' if job[1] else 'full'} rc={code} {dt:.0f}s", flush=True)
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
                             pp.submit(sp.segments_metrics, yf[i * n:(i + 1) * n], yl[i * n:(i + 1) * n])))
        rowsout = [dict(**h, **fu.result()) for h, fu in pend]
    if rowsout and write:
        with open(f"{out}/{slug}.csv", "w", newline="") as fh:
            w_ = csv.DictWriter(fh, list(rowsout[0])); w_.writeheader(); w_.writerows(rowsout)
    json.dump(dict(slug=slug, doc=docpath, settings=[s[0] for s in sets], errors=errors, notes=sorted(notes)), open(f"{out}/{slug}.meta.json", "w"), indent=1)
    return rowsout, errors, notes
