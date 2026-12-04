#!/usr/bin/env python3
"""Lite against Full through the plugin bench in Preview on the validation clips.

  ev.py <slug> <profile.json> [--doc <livewdf>] [--scale DB] [--set Knob=pos ...]... [--settings default,extremes]
Per setting and clip: level error dB (Lite re Full), difference left dB (rms(L-F)/rms(F)), GR tracking dB
(rms over 10 ms frames of the Lite-minus-Full short-time level, frames within 50 dB of the clip's loudest).
"""
import json, os, subprocess, sys, queue
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
SLOT = "/home/jopdorp/.local/bin/livewdf-slot"
sys.path.insert(0, str(Path(__file__).resolve().parent))
from devices import DEV, knob_groups, load
import cfg  # noqa
from rd import variant, BENCH

RATE = 48000
S = Path(__file__).resolve().parents[2]
CLIPS = json.loads((S / "difix/valset.json").read_text())


def val8(scale_db):
    x = np.fromfile(S / "difix/valset.f32", dtype="<f4")
    sag = np.fromfile(S / "iicpower/sag/in.f32", dtype="<f4")
    clips = [(c["name"], c["start"], c["length"]) for c in CLIPS["segments"]]
    start = len(x) + RATE
    x = np.concatenate([x, np.zeros(RATE, np.float32), sag]).astype(np.float32)
    clips.append(("take-191805-sag", start, len(sag)))
    return x * np.float32(10 ** (scale_db / 20)), clips


def metrics(full, lite, clips):
    out = {}
    for name, s, n in clips:
        f, l = full[s:s + n].astype(np.float64), lite[s:s + n].astype(np.float64)
        rf, rl = np.sqrt((f ** 2).mean()) + 1e-12, np.sqrt((l ** 2).mean()) + 1e-12
        m = n // 480 * 480
        ef = 10 * np.log10((f[:m].reshape(-1, 480) ** 2).mean(1) + 1e-20)
        el = 10 * np.log10((l[:m].reshape(-1, 480) ** 2).mean(1) + 1e-20)
        act = ef > ef.max() - 50
        out[name] = dict(level=round(20 * np.log10(rl / rf), 2), left=round(20 * np.log10(np.sqrt(((l - f) ** 2).mean()) / rf + 1e-12), 1),
                         track=round(float(np.sqrt(((el - ef)[act] ** 2).mean())), 2))
    return out


def main():
    slug, prof = sys.argv[1], Path(sys.argv[2])
    a = sys.argv
    scale = float(a[a.index("--scale") + 1]) if "--scale" in a else 0.
    doc = json.loads(Path(a[a.index("--doc") + 1]).read_text()) if "--doc" in a else load(slug)
    g = knob_groups(doc)
    name = prof.name
    doc["powerAmpProfile"] = name
    base = {k: v["default"] for k, v in g.items()}
    settings = [("default", base)]
    import re
    auto_ext = [k for k in g if re.search("thresh|sustain|sensitiv|ratio|compression", k, re.I)][:2] or list(DEV[slug]["fit"]["knobs"])[:2]
    for k in [x.replace("~", " ") for x in a[a.index("--ext") + 1].split(",") if x] if "--ext" in a else auto_ext:
        settings += [(f"{k}=0", {**base, k: 0.}), (f"{k}=1", {**base, k: 1.})]
    if "--only-default" in a:
        settings = settings[:1]
    work = Path(os.environ["WORK"]) / f"ev-{slug}"
    home = work / "home"
    (home / "Documents/LiveWDF/Factory/power-profiles").mkdir(parents=True, exist_ok=True)
    (home / "Documents/LiveWDF/Factory/power-profiles" / name).write_text(prof.read_text())
    x, clips = val8(scale)
    raw = work / f"in{scale:+.0f}.f32"
    x.tofile(raw)
    cores = queue.Queue()
    for c in os.environ.get("CORES", "16,17").split(","):
        cores.put(c)

    def render(item, retry=False):
        tag, pos, lite = item
        path = work / f"{tag}.livewdf"
        path.write_text(json.dumps(variant(doc, g, pos)))
        out = work / f"{tag}-{lite}{scale:+.0f}.f32"
        core = cores.get()
        try:
            r = subprocess.run([SLOT, "render", "env", "HOME=" + str(home), "taskset", "-c", core, "nice", "-n", "19", str(BENCH), str(path), "--calibration-render", str(raw),
                                str(out), "--live-preview", "--set", "lite_dynamics", str(lite)], capture_output=True, text=True,
                               env=os.environ)
        finally:
            cores.put(core)
        if r.returncode and not retry:
            print("retry", tag, lite, r.returncode, r.stderr[-200:], flush=True)
            return render(item, True)
        if r.returncode:
            print("FAIL", tag, lite, r.returncode, r.stderr[-300:], flush=True)
            return None
        y = np.fromfile(out, dtype="<f4")
        out.unlink()
        return y

    items = [(t, p, l) for t, p in settings for l in (0, 2)]
    with ThreadPoolExecutor(cores.qsize()) as pool:
        ys = list(pool.map(render, items))
    report = {}
    for i, (t, p) in enumerate(settings):
        full, lite = ys[2 * i], ys[2 * i + 1]
        if full is None or lite is None:
            continue
        report[t] = metrics(full, lite, clips)
        report[t]["_identical"] = bool(np.array_equal(full, lite))
        worst = max((v for k, v in report[t].items() if not k.startswith("_")), key=lambda v: abs(v["level"]))
        wt = max(v["track"] for k, v in report[t].items() if not k.startswith("_"))
        print(f"{t:22s} worst level {worst['level']:+.2f}  worst track {wt:.2f}  " + " ".join(
            f"{k[:10]}:{v['level']:+.1f}/{v['track']:.1f}/{v['left']:.0f}" for k, v in report[t].items() if not k.startswith("_")), flush=True)
    outp = Path(os.environ.get("EVOUT", work / "report.json"))
    outp.write_text(json.dumps(dict(slug=slug, profile=str(prof), scale_db=scale, report=report), indent=1))


if __name__ == "__main__":
    main()
