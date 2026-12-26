#!/usr/bin/env python3
"""fitbench.py --bin <LiveWDF_PluginBench> --tag <name> [--setting pieces,iterations,adam|config] [--devices a,b]
The in-app C++ Lite fit (--prepare-lite, LIVEWDF_LITE_DIRECT=<setting>) on the devices of fitbench.json, one per type, against the
shipped Lites: held-out mel-band error and ESR from lite_score.sh (preamp, drive, power), and take 214050 at default knobs and with the
device's amount knob at maximum (loud quarter of 50 ms frames, attack peak in the first 30 ms after onsets, 2.5-5 kHz band, all
Lite minus Full in dB, and the clip amount). Fit pools, Full renders and shipped scores are cached per document hash under
fitbench/cache/<device>/, so a repeat round pays the fits and their scoring only. Writes fitbench/<tag>/table.md, appends LEDGER.md,
adds a lites.sqlite3 row per fit. Run with the torch venv python (rpi-pedal-buildroot/.venv)."""
import argparse, functools, hashlib, json, os, pathlib, re, shutil, subprocess, tempfile, threading, time
from concurrent.futures import ThreadPoolExecutor
import numpy as np, soundfile as sf, torch
os.environ["XDG_RUNTIME_DIR"] = SCR = tempfile.mkdtemp(prefix="fitbench-")
for k in ("DISPLAY", "WAYLAND_DISPLAY"):  # every bench start: no window, no sound server
    os.environ.pop(k, None)

H, HERE = os.path.expanduser("~"), os.path.dirname(os.path.abspath(__file__))
REF = subprocess.run(["git", "-C", HERE, "rev-parse", "origin/main"], capture_output=True, text=True).stdout.strip()
CORES, LOAD_MAX = "12-19", 24  # E-cores: the P-cores play the owner's audio while a standalone runs
FAST, THREADS, AT_ONCE, PREFIX = "128,160,0", 4, 4, ["nice", "-n", "10"]  # Prepare Lite's thread count
OUT, TAKE = f"{os.environ.get('LIVEWDF_FIT_DATA', f'{H}/Documents/livewdf-power-profile-data')}/fitbench", f"{H}/Music/livewdf-take-214050-di.wav"
HELD = ("mel_band_db", "esr", "aligned_esr")
DI = tuple(f"{s}_{m}" for s in ("def", "max") for m in ("loud", "attack", "top", "clip"))
FITS, RENDERS, WORK, LOCK = threading.Semaphore(AT_ONCE), threading.Semaphore(3), threading.Semaphore(4), threading.Lock()
RHOME = f"{SCR}/home"  # the bench renders' HOME: candidates go into its factory power-profiles folder
sha = lambda b: hashlib.sha1(b if isinstance(b, bytes) else b.encode()).hexdigest()[:10]
show = lambda path: subprocess.run(["git", "-C", HERE, "show", f"{REF}:{path}"], capture_output=True, check=True).stdout


def flags(kind, lite):
    on = "2" if lite else "0"
    if kind == "preamp":
        return ["--preamp-only", "--set", "lite_preamp", on, "--set", "lite_power_amp", "0"]
    if kind == "power":
        return ["--set", "lite_preamp", "0", "--set", "lite_power_amp", on]
    return ["--set", {"drive": "lite_drives", "eq": "lite_eqs", "dynamics": "lite_dynamics", "modulation": "lite_modulation"}[kind], on]


def fit(dev, docfile, bench, setting, out, pool):
    """(wall s, in-run pool s, None or why no Lite): one headless --prepare-lite in a fresh HOME, no display, no sound device; its
    pool rendered into the file pool on the first run and read back on later ones."""
    home = tempfile.mkdtemp(prefix="fitbench-home-")
    env = dict(os.environ, HOME=home, XDG_RUNTIME_DIR=home, LIVEWDF_LITE_DIRECT=setting, LIVEWDF_LITE_POOL=pool, OMP_NUM_THREADS=str(THREADS))
    with FITS:
        while os.getloadavg()[0] > LOAD_MAX:
            time.sleep(20)
        t = time.monotonic()
        r = subprocess.run([*PREFIX, bench, docfile, "--prepare-lite", out, *(["--section", dev["section"]] if dev["section"] else []), "--threads", str(THREADS)], env=env, cwd=home, capture_output=True, text=True)
        dt = time.monotonic() - t
    shutil.rmtree(home)
    open(out[:-5] + ".log", "w").write(r.stdout + r.stderr)
    pool, why = re.search(r"pool: \d+ pieces in ([\d.]+) s", r.stdout), re.search(r"not fitted: (.*), held-out", r.stdout)
    return dt, pool and float(pool[1]), None if r.returncode == 0 and os.path.exists(out) else why[1] if why else f"bench exit {r.returncode}: {r.stderr[-200:]}"


def clip_amount(x, y):
    """How much y clips against its own input x, phase-free: input level and gain per 1024-sample frame (the compression curve),
    nonlinear share (1 - input/output coherence) per band, and the frames that count."""
    X, Y = (torch.stft(a, 1024, 512, window=torch.hann_window(1024), return_complex=True) for a in (x, y))
    pxx, pyy = X.abs().square(), Y.abs().square()
    lx, syy = 10 * torch.log10(pxx.sum(1) + 1e-12), pyy.sum(-1)
    coh, f = ((X.conj() * Y).sum(-1).abs().square() / (pxx.sum(-1) * syy + 1e-20)).clamp(max=1), torch.fft.rfftfreq(1024, 1 / 48000)
    share = [10 * torch.log10(((1 - coh[:, b]) * syy[:, b]).sum(-1) / (syy[:, b].sum(-1) + 1e-12) + 1e-4)
             for lo, hi in ((40, 150), (150, 400), (400, 2000), (2000, 8000)) for b in [(f >= lo) & (f < hi)]]
    return dict(input=lx, gain=10 * torch.log10(pyy.sum(1) + 1e-12) - lx, share=torch.stack(share, -1)), ((lx > lx.amax(-1, keepdim=True) - 50) & (lx > -100)).float()


def measure(x, y, full):
    """attack.py's figures without the cab, Lite y minus Full in dB, plus the clip amount: compression curve and nonlinear share
    against the input, as the gate's clip figure."""
    if not full.any():
        return dict.fromkeys(("loud", "attack", "top", "clip"), float("nan"))
    hop, db = 240, lambda v: 10 * np.log10(v + 1e-20)
    e = lambda v: np.square(v[:len(v) // hop * hop]).reshape(-1, hop).mean(1)
    ef, ey = e(full), e(y)
    f50, y50 = ef[:len(ef) // 10 * 10].reshape(-1, 10).mean(1), ey[:len(ey) // 10 * 10].reshape(-1, 10).mean(1)
    loud = f50 >= np.quantile(f50[f50 > f50.max() * 1e-5], .75)
    sp = lambda v: np.abs(np.fft.rfft(v)) ** 2
    fq = np.fft.rfftfreq(len(full), 1 / 48000); b = (fq >= 2500) & (fq < 5000)
    on, last = [], -10 ** 9
    for i in range(6, len(ef)):
        if ef[i] > 8 * ef[i - 6:i].max() and ef[i] > ef.max() * 1e-4 and i - last > 30:
            on.append(i); last = i
    pk = [db(np.abs(y[i * hop:i * hop + 1440]).max() ** 2) - db(np.abs(full[i * hop:i * hop + 1440]).max() ** 2) for i in on]
    X, Y, Fu = (torch.from_numpy(np.asarray(v, np.float32))[None] for v in (x, y, full))
    (cf, w), (cl, _) = clip_amount(X, Fu), clip_amount(X, Y)
    m = w[0] > 0
    lv, gr = cf["input"][0][m].numpy(), (cl["gain"] - cf["gain"])[0][m].numpy()
    bins = np.array([np.median(gr[(lv >= b) & (lv < b + 6)]) for b in range(-120, 0, 6) if ((lv >= b) & (lv < b + 6)).sum() >= 20])
    ds = np.abs((cl["share"] - cf["share"])[0].numpy())
    return dict(loud=float(np.median(db(y50[loud]) - db(f50[loud]))), attack=float(np.median(pk)) if pk else float("nan"),
                top=float(db(sp(y)[b].sum()) - db(sp(full)[b].sum())), clip=float((np.abs(bins - bins[0]).mean() + ds.mean()) / 2) if len(bins) else float("nan"))


@functools.cache
def profile_folder(bench):
    """The power-profiles folder this bench reads: its factory folder's version marker is the hash compiled into it."""
    binary = open(bench, "rb").read()
    found = [m.parent for m in pathlib.Path(RHOME).rglob(".factory-version") if m.read_bytes().strip() in binary]
    if len(found) != 1:
        raise RuntimeError(f"cannot tell which factory folder {bench} reads: {[str(f) for f in found]}")
    return f"{found[0]}/power-profiles"


def render(bench, doc, x, table, reset, flags, out, profiles):
    """One bench render of x in Preview, the knob table's row i from sample i * reset on, the profiles under their factory file names."""
    w = f"{SCR}/r-{sha(out)}"
    os.makedirs(w)
    json.dump(doc, open(f"{w}/doc.livewdf", "w"))
    np.asarray(x, "<f4").tofile(f"{w}/in.f32")
    with open(f"{w}/s.csv", "w") as f:
        f.write(",".join(table[0]) + "\n")
        f.writelines(",".join(f"{v:.6f}" for v in r) + "\n" for r in table[1])
    with LOCK:  # the first render unpacks the factory folder into HOME
        if not os.path.exists(f"{RHOME}/.warm"):
            np.zeros(9600, "<f4").tofile(f"{w}/z.f32")
            subprocess.run([bench, f"{w}/doc.livewdf", "--calibration-render", f"{w}/z.f32", f"{w}/z.out", "--live-preview"], env=dict(os.environ, HOME=RHOME), capture_output=True)
            open(f"{RHOME}/.warm", "w").close()
    for name, text in profiles.items():  # inline models stop at 16 kB
        fac = profile_folder(bench)
        if not os.path.exists(f"{fac}/{name}"):
            open(f"{fac}/{name}.tmp", "w").write(text); os.replace(f"{fac}/{name}.tmp", f"{fac}/{name}")
    for _ in range(2):  # one retry: the bench has exited 1 without a message on a render that then passed
        with RENDERS:
            t = time.monotonic()
            r = subprocess.run(["livewdf-slot", "render", "env", f"HOME={RHOME}", bench, f"{w}/doc.livewdf", "--calibration-render", f"{w}/in.f32", out,
                                "--live-preview", "--power-profile", "off", "--reset-every", str(reset), *(["--knob-schedule", f"{w}/s.csv"] if table[0] else []),
                                *flags], capture_output=True, text=True)  # no schedule without knobs: the bench exits 1 on an empty one
        if r.returncode == 0:
            break
    shutil.rmtree(w)
    y = np.fromfile(out, "<f4") if os.path.exists(out) else np.zeros(0, "<f4")
    if r.returncode or len(y) != len(x):
        raise RuntimeError(f"bench {r.returncode} {out}: " + "\n".join(l for l in (r.stdout + r.stderr).splitlines() if "Compiled Preview" not in l or "did not install" in l)[-600:])
    return y, time.monotonic() - t


def playing(doc, sid):
    """The section of this id the player picks at the document's switch throws: a section declared per throw shares the plain one's id."""
    throws = {(c.get("properties", {}).get("label") or c["id"]): int(c.get("properties", {}).get("select", 0)) for c in doc["components"] if c["type"] == "switch_res"}
    plays = [s for s in doc.get("profileSections") or [] if s["id"] == sid and all(int(v) < 0 or throws.get(k) == int(v) for k, v in (s.get("when") or {}).items())]
    return max(plays, key=lambda s: len(s.get("when") or {}), default=None)


def with_model(doc, sid, kind, fname):
    """The document with the section's Lite under a factory file name of its own (a shipped name would be unpacked over it)."""
    d = json.loads(json.dumps(doc))
    sec = playing(d, sid)
    if sec is None:
        sec = {"id": sid, "type": {"power": "power-amp"}.get(kind, kind)}; d.setdefault("profileSections", []).append(sec)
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


def di(bench, doc, dev, x, text, out):
    """Take 214050 at default and at the amount knob's maximum in one render: Full (text None), the shipped switch (text ""), or a profile."""
    knobs, kind = {}, dev["kind"]
    for c in doc["components"]:  # a label's pots move together
        p = c.get("properties", {})
        if c["type"] in ("pot", "varres") and p.get("internal") != "true":
            knobs.setdefault(p.get("label") or c["id"], (c["values"]["pos"], []))[1].append(c["id"])
    table = [i for _, ids in knobs.values() for i in ids], [[s.get(k, d) for k, (d, ids) in knobs.items() for _ in ids] for s in ({}, dev["amount"])]
    name = f"fitbench-{sha(text)}.json" if text else None
    d = with_model(doc, dev["section"] or "device", kind, name) if name else doc
    y, dt = render(bench, d, np.tile(x, 2), table, len(x), flags(kind, text is not None), out, {name: text} if name else {})
    os.remove(out)
    return y.reshape(2, -1), dt


def scores(dev, bench, doc, docfile, x, full, text, path, out):
    """(figures, held-out seconds, take seconds): lite_score.sh, the Lite on the plugin's player, while the take renders."""
    def held():
        if not path:
            return {}, 0.0
        t = time.monotonic()
        with WORK:
            r = subprocess.run(["livewdf-slot", "render", "env", "OMP_NUM_THREADS=8", f"{HERE}/lite_score.sh", os.path.dirname(bench), docfile, dev["section"], path],
                               capture_output=True, text=True)
        m = re.search(r"mel-band error (\S+) dB, median ESR (\S+), aligned ESR (\S+) ", r.stdout)
        if not m or r.returncode not in (0, 2):  # 2: scored, but dirtier than Full on a tone
            raise RuntimeError(f"lite_score.sh {path}: {(r.stdout + r.stderr)[-400:]}")
        return dict(zip(HELD, map(float, m.groups())), tone_misses=r.stdout.count(", MISS")), time.monotonic() - t
    with ThreadPoolExecutor(1) as ex:
        fh, t = ex.submit(held), time.monotonic()
        y, _ = di(bench, doc, dev, x, text, out)
        s = {} if text == "" and np.array_equal(y, full) else {f"{tag}_{k}": v for tag, a, f in zip(("def", "max"), y, full)
                                                             for k, v in measure(x, a.astype(np.float64), f.astype(np.float64)).items()}
        di_s = time.monotonic() - t
        h, held_s = fh.result()
    return dict(h, **s) if s or text != "" else dict(h, note="the Lite switch plays Full"), held_s, di_s


def device(dev, bench, setting, tag, x):
    t0, kind = time.monotonic(), dev["kind"]
    text = show(dev["doc"])
    doc, dh, cdir, tdir = json.loads(text), sha(text), f"{OUT}/cache/{dev['name']}", f"{OUT}/{tag}"
    os.makedirs(cdir, exist_ok=True)
    docfile = f"{SCR}/{dev['name']}.livewdf"; open(docfile, "wb").write(text)
    newp = f"{tdir}/{dev['name']}.json"
    with ThreadPoolExecutor(1) as ex:
        fut = ex.submit(fit, dev, docfile, bench, setting, newp, f"{cdir}/fitpool-{dh}.bin")
        render_s, held = 0.0, kind in ("preamp", "drive", "power")
        fp = f"{cdir}/full-{dh}.npy"
        if not os.path.exists(fp):
            full, dt = di(bench, doc, dev, x, None, f"{SCR}/{dev['name']}-full.f32"); np.save(fp, full); render_s += dt
        full = np.load(fp)
        fit_s, pool_s, why = fut.result()
        stext = show(f"schematics/power-profiles/{dev['shipped']}").decode() if dev["shipped"] and held else ""
        sp = f"{cdir}/shipped-{dh}-{sha(stext or 'switch')}-{sha(bench)}.json"  # the bench's player scores it
        if not os.path.exists(sp):
            spath = f"{SCR}/{dev['name']}-shipped.json"; open(spath, "w").write(stext)
            json.dump(scores(dev, bench, doc, docfile, x, full, stext, spath if stext else None, f"{SCR}/{dev['name']}-sh.f32")[0], open(sp, "w"))
        shipped = json.load(open(sp))
    t = time.monotonic()
    new, held_s, di_s = ({}, 0.0, 0.0) if why else scores(dev, bench, doc, docfile, x, full, open(newp).read(), newp if held else None, f"{SCR}/{dev['name']}-new.f32")
    row = dict(type=dev["type"], fit_s=fit_s, fit_pool_s=pool_s, render_s=render_s, score_s=time.monotonic() - t, held_s=held_s, di_s=di_s,
               wall_s=time.monotonic() - t0, why=why, new=new, shipped=shipped)
    if not why:
        with LOCK:
            fid = litesdb("add-fit", f"device={dev['shipped'][:-5] if dev['shipped'] else dev['name']}", f"section={dev['section'] or 'device'}",
                            f"kind={kind}", f"date={time.strftime('%F')}", "status=experiment", f"commit_sha={os.path.basename(os.path.dirname(bench))[:8]}",
                            f"data_folder={tdir}", "data_kind=v3 pool rendered in process by --prepare-lite", "rendered_in=Preview Full",
                            f"optimizer=in-app C++ fit (LiteFit.cpp), LIVEWDF_LITE_DIRECT={setting}", f"shape={','.join(json.load(open(newp)).get('layer_pattern', ['sidechain']))}",
                            "started_from=scratch" if kind != "power" else "started_from=shipped", f"loss_settings=LiteFit.cpp recipe for {kind}, direct {setting}",
                            "fitter_file=plugin/source/LiteFit.cpp (in-app C++ fitter)", f"fitter_sha1={os.path.basename(os.path.dirname(bench))[:8]}",
                            f"command_or_log={newp[:-5]}.log", f"machine=laptop, {AT_ONCE} fits at once, {THREADS} threads, {' '.join(PREFIX)}", f"note=fitbench {tag}, in-app C++")
            for k, v in new.items():
                if k in HELD + DI and np.isfinite(v):
                    litesdb("add-result", fid, "measured_by=agent ledger", "input=held-out pool (lite_score.sh)" if k in HELD else "input=take-214050",
                            f"setting={'held-out' if k in HELD else 'default' if k.startswith('def') else 'amount knob max'}", f"metric={k}", f"value={v}",
                            f"unit={'ratio' if k.endswith('esr') else 'dB'}", f"source={tdir}/results.json")
    print(f"{dev['name']}: fit {fit_s:.1f} s (pool {pool_s or 0:.1f}), score {row['score_s']:.1f} s (held-out {held_s:.1f}, take {di_s:.1f}), "
          f"Full renders {render_s:.0f} s, {why or 'fitted'}", flush=True)
    return row


def litesdb(*a):
    for _ in range(30):
        r = subprocess.run(["python3", f"{HERE}/litesdb.py", *a], capture_output=True, text=True)
        if "locked" not in r.stderr:
            if r.returncode:
                raise RuntimeError(f"litesdb {a[0]}: {r.stderr[-300:]}")
            return (re.findall(r"\d+", r.stdout) or [""])[-1]
        time.sleep(10)
    raise RuntimeError(r.stderr)


def better(k, a, b):
    return (a <= b) if k in HELD or k.endswith("clip") else abs(a) <= abs(b)


def table(res, prev, tag, setting, bench, wall, conc):
    f = lambda v: "" if v is None or not np.isfinite(v) else f"{v:.0f}" if abs(v) >= 100 else f"{v:.2f}"
    L = [f"# fitbench {tag}", "", f"bench {bench}, LIVEWDF_LITE_DIRECT {setting}, {conc}. Cells: new / shipped / previous tag "
         f"({prev[0] if prev else 'none'}). Held-out figures (lite_score.sh) lower is better; take 214050 figures are Lite minus Full in dB (closest to 0 is better), "
         "clip lower is better; def = default knobs, max = amount knob at maximum.", "",
         "| device | type | fit s | score s | Full renders s | " + " | ".join(HELD + DI) + " |", "|" + "---|" * (5 + len(HELD + DI))]
    wins = {k: [0, 0] for k in HELD + DI}
    for n, r in res.items():
        p = prev[1].get(n, {}).get("new", {}) if prev else {}
        cells = []
        for k in HELD + DI:
            a, b = r["new"].get(k), r["shipped"].get(k)
            cells.append(" / ".join(f(v) for v in (a, b, p.get(k))).strip(" /"))
            if a is not None and b is not None and np.isfinite(a) and np.isfinite(b):
                wins[k][1] += 1; wins[k][0] += better(k, a, b)
        lead = f"no Lite: {r['why']}" if r["why"] else f"{r['fit_s']:.1f} (pool {f(r['fit_pool_s'])})" + (f", DIRTY on {r['new']['tone_misses']} tones" if r["new"].get("tone_misses") else "")
        L.append(f"| {n} | {r['type']}{'; shipped: ' + r['shipped']['note'] if 'note' in r['shipped'] else ''} | {lead} | {r['score_s']:.1f} | {r['render_s']:.0f} | " + " | ".join(cells) + " |")
    L += ["", "at or better than shipped: " + ", ".join(f"{k} {a}/{b}" for k, (a, b) in wins.items()) + f"; round wall {wall:.0f} s"]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True); ap.add_argument("--tag", required=True); ap.add_argument("--setting"); ap.add_argument("--devices")
    a = ap.parse_args()
    devs = [d for d in json.load(open(f"{os.path.dirname(os.path.abspath(__file__))}/fitbench.json")) if not a.devices or d["name"] in a.devices.split(",")]
    global PREFIX
    print(subprocess.run(["uptime"], capture_output=True, text=True).stdout.strip(), flush=True)
    if subprocess.run("pgrep -l LiveWDF | grep -v PluginB", shell=True, capture_output=True).stdout:  # process names: agents' command lines mention LiveWDF too
        PREFIX = ["taskset", "-c", CORES, "nice", "-n", "19"]
    os.makedirs(f"{OUT}/{a.tag}", exist_ok=True)
    x = sf.read(TAKE, always_2d=True, dtype="float32")[0][:, 0]
    torch.set_num_threads(1)
    t0 = time.monotonic()
    try:
        with ThreadPoolExecutor(len(devs)) as ex:  # fits queue on FITS, renders on RENDERS
            futs = {d["name"]: ex.submit(device, d, a.bin, d["setting"] if a.setting == "config" else a.setting or FAST, a.tag, x) for d in devs}
            res = {n: f.result() for n, f in futs.items()}
    finally:
        shutil.rmtree(SCR, ignore_errors=True)
    wall = time.monotonic() - t0
    json.dump(dict(bin=a.bin, setting=a.setting, wall_s=wall, devices=res), open(f"{OUT}/{a.tag}/results.json", "w"), indent=1)
    olds = sorted((os.path.getmtime(p), p) for p in (f"{OUT}/{t}/results.json" for t in os.listdir(OUT))  # the last round at the same setting
                  if os.path.exists(p) and f"/{a.tag}/" not in p and json.load(open(p))["setting"] == a.setting)
    prev = olds and (os.path.basename(os.path.dirname(olds[-1][1])), json.load(open(olds[-1][1]))["devices"])
    md = table(res, prev, a.tag, a.setting or FAST, a.bin, wall, f"{AT_ONCE} fits at once, {THREADS} threads each, {' '.join(PREFIX)}")
    open(f"{OUT}/{a.tag}/table.md", "w").write(md)
    open(f"{OUT}/LEDGER.md", "a").write(f"\n## {a.tag} ({time.strftime('%F %H:%M')})\n\n" + md.split("\n", 2)[2])
    print(md)
    print(f"round wall {wall:.0f} s", flush=True)
    raise SystemExit(2 if any(r["new"].get("tone_misses") for r in res.values()) else 0)


if __name__ == "__main__":
    main()
