#!/usr/bin/env python3
"""fitbench.py --bin <LiveWDF_PluginBench> --tag <name> [--setting pieces,iterations,adam] [--devices a,b]
The in-app C++ Lite fit (--prepare-lite, LIVEWDF_LITE_DIRECT=<setting>) on the devices of fitbench.json, one per type, against the
shipped Lites: the held-out gate on a Preview Full pool (preamp, drive, power), and take 214050 at default knobs and with the
device's amount knob at maximum (loud quarter of 50 ms frames, attack peak in the first 30 ms after onsets, 2.5-5 kHz band, all
Lite minus Full in dB, and the clip amount). Pools, Full renders and shipped scores are cached per document hash under
fitbench/cache/<device>/, so a repeat round pays the fits and their scoring only. Writes fitbench/<tag>/table.md, appends LEDGER.md,
adds a lites.sqlite3 row per fit. Run with the torch venv python (rpi-pedal-buildroot/.venv)."""
import argparse, hashlib, json, os, re, shutil, subprocess, sys, tempfile, threading, time
from concurrent.futures import ThreadPoolExecutor
import numpy as np, soundfile as sf
os.environ["AUTOLITE_SCRATCH"] = os.environ["XDG_RUNTIME_DIR"] = SCR = tempfile.mkdtemp(prefix="fitbench-")
for k in ("DISPLAY", "WAYLAND_DISPLAY"):  # every bench start: no window, no sound server
    os.environ.pop(k, None)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import autolite as A  # noqa: E402
sys.path.insert(0, A.FITTER)
import torch, fastfit as F  # noqa: E402

A.CORES, A.LOAD_MAX = "12-19", 16  # the P-cores play the owner's audio
OUT, TAKE = f"{A.DATA}/fitbench", f"{A.H}/Music/livewdf-take-214050-di.wav"
GATE = ("sel", "lev", "clip", "clip_worst", "hot_p95")
DI = tuple(f"{s}_{m}" for s in ("def", "max") for m in ("loud", "attack", "top", "clip"))
SWITCH = {"dynamics": "lite_dynamics", "modulation": "lite_modulation"}
FITS, WORK, LOCK = threading.Semaphore(2), threading.Semaphore(2), threading.Lock()  # fits; pool renders and held-out scoring
sha = lambda b: hashlib.sha1(b if isinstance(b, bytes) else b.encode()).hexdigest()[:10]


def flags(kind, lite):
    return ["--set", SWITCH[kind], "2" if lite else "0"] if kind in SWITCH else A.flags(kind, lite)


def fit(dev, docfile, bench, setting, out, pool):
    """(wall s, in-run pool s, None or why no Lite): one headless --prepare-lite in a fresh HOME, no display, no sound device; its
    pool rendered into the file pool on the first run and read back on later ones."""
    home = tempfile.mkdtemp(prefix="fitbench-home-")
    env = dict(os.environ, HOME=home, XDG_RUNTIME_DIR=home, LIVEWDF_LITE_DIRECT=setting, LIVEWDF_LITE_POOL=pool, OMP_NUM_THREADS="3")
    with FITS:
        t = time.monotonic()
        r = subprocess.run(["livewdf-slot", "fit", "taskset", "-c", A.CORES, "nice", "-n", "19", bench, docfile, "--prepare-lite", out,
                            *(["--section", dev["section"]] if dev["section"] else []), "--threads", "3"], env=env, cwd=home, capture_output=True, text=True)
        dt = time.monotonic() - t
    shutil.rmtree(home)
    open(out[:-5] + ".log", "w").write(r.stdout + r.stderr)
    pool, why = re.search(r"pool: \d+ pieces in ([\d.]+) s", r.stdout), re.search(r"not fitted: (.*), held-out", r.stdout)
    return dt, pool and float(pool[1]), None if r.returncode == 0 and os.path.exists(out) else why[1] if why else f"bench exit {r.returncode}: {r.stderr[-200:]}"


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
    (cf, w), (cl, _) = F.clip_amount(X, Fu), F.clip_amount(X, Y)
    m = w[0] > 0
    lv, gr = cf["input"][0][m].numpy(), (cl["gain"] - cf["gain"])[0][m].numpy()
    bins = np.array([np.median(gr[(lv >= b) & (lv < b + 6)]) for b in range(-120, 0, 6) if ((lv >= b) & (lv < b + 6)).sum() >= 20])
    ds = np.abs((cl["share"] - cf["share"])[0].numpy())
    return dict(loud=float(np.median(db(y50[loud]) - db(f50[loud]))), attack=float(np.median(pk)) if pk else float("nan"),
                top=float(db(sp(y)[b].sum()) - db(sp(full)[b].sum())), clip=float((np.abs(bins - bins[0]).mean() + ds.mean()) / 2) if len(bins) else float("nan"))


def di(bench, doc, dev, x, text, out):
    """Take 214050 at default and at the amount knob's maximum in one render: Full (text None), the shipped switch (text ""), or a profile."""
    g, kind = A.sp.groups(doc), dev["kind"]
    sets = [("default", {}), ("max", dev["amount"])]
    name = f"fitbench-{sha(text)}.json" if text else None
    d = A.with_model(doc, dev["section"] or "device", kind, name) if name else doc
    y, dt = A.render(bench, d, np.tile(x, 2), A.grid(g, sets), len(x), flags(kind, text is not None), out, {name: text} if name else None)
    os.remove(out)
    return y.reshape(2, -1), dt


def scores(dev, bench, doc, x, full, pool, text, path, out):
    with WORK:
        s = A.heldscore(dev["kind"], pool, A.RECIPE[dev["kind"]], path) if pool and path else {}
    s = {k: s[k] for k in GATE if k in s}
    y, _ = di(bench, doc, dev, x, text, out)
    if text == "" and np.array_equal(y, full):
        return dict(s, note="the Lite switch plays Full")
    for tag, a, f in zip(("def", "max"), y, full):
        s.update({f"{tag}_{k}": v for k, v in measure(x, a.astype(np.float64), f.astype(np.float64)).items()})
    return s


def device(dev, bench, setting, tag, x):
    t0, kind = time.monotonic(), dev["kind"]
    text = A.git("show", f"{A.REF}:{dev['doc']}")
    doc, dh, cdir, tdir = json.loads(text), sha(text), f"{OUT}/cache/{dev['name']}", f"{OUT}/{tag}"
    os.makedirs(cdir, exist_ok=True)
    docfile = f"{SCR}/{dev['name']}.livewdf"; open(docfile, "wb").write(text)
    newp = f"{tdir}/{dev['name']}.json"
    with ThreadPoolExecutor(1) as ex:
        fut = ex.submit(fit, dev, docfile, bench, setting, newp, f"{cdir}/fitpool-{dh}.bin")
        render_s, pool = 0.0, None
        if kind in ("preamp", "drive", "power"):  # the repo generator's pool, the gate's reference
            p = f"{cdir}/pool-{dh}"; pool = p + "-nonsilent" * (kind == "power")
            if not os.path.exists(p + ".ok"):  # written once gen_pool's own verify passed
                with WORK:
                    t = time.monotonic()
                    r = subprocess.run([A.PY, f"{A.tools()}/gen_pool.py", {"drive": "device"}.get(kind, kind), dev["doc"], bench, p],
                                       capture_output=True, text=True, env=dict(os.environ, POOL_REF=A.REF, OMP_NUM_THREADS="1"))
                if r.returncode:
                    raise RuntimeError(f"{dev['name']} gen_pool: {r.stderr[-300:]}")
                render_s += time.monotonic() - t
                open(p + ".ok", "w").write(f"{time.monotonic() - t:.0f} s\n")
        fp = f"{cdir}/full-{dh}.npy"
        if not os.path.exists(fp):
            full, dt = di(bench, doc, dev, x, None, f"{SCR}/{dev['name']}-full.f32"); np.save(fp, full); render_s += dt
        full = np.load(fp)
        stext = A.git("show", f"{A.REF}:schematics/power-profiles/{dev['shipped']}").decode() if dev["shipped"] and pool else ""
        sp = f"{cdir}/shipped-{dh}-{sha(stext or 'switch')}.json"
        if not os.path.exists(sp):
            spath = f"{SCR}/{dev['name']}-shipped.json"; open(spath, "w").write(stext)
            json.dump(scores(dev, bench, doc, x, full, pool, stext, spath if stext else None, f"{SCR}/{dev['name']}-sh.f32"), open(sp, "w"))
        shipped = json.load(open(sp))
        fit_s, pool_s, why = fut.result()
    new = {} if why else scores(dev, bench, doc, x, full, pool, open(newp).read(), newp if pool else None, f"{SCR}/{dev['name']}-new.f32")
    row = dict(type=dev["type"], fit_s=fit_s, fit_pool_s=pool_s, render_s=render_s, wall_s=time.monotonic() - t0, why=why, new=new, shipped=shipped)
    if not why:
        with LOCK:
            fid = A.litesdb("add-fit", f"device={dev['shipped'][:-5] if dev['shipped'] else dev['name']}", f"section={dev['section'] or 'device'}",
                            f"kind={kind}", f"date={time.strftime('%F')}", "status=experiment", f"commit_sha={os.path.basename(os.path.dirname(bench))[:8]}",
                            f"data_folder={tdir}", "data_kind=v3 pool rendered in process by --prepare-lite", "rendered_in=Preview Full",
                            f"optimizer=in-app C++ fit (LiteFit.cpp), LIVEWDF_LITE_DIRECT={setting}", f"shape={','.join(json.load(open(newp))['layer_pattern'])}",
                            "started_from=scratch" if kind != "power" else "started_from=shipped", f"loss_settings=RECIPE[{kind}] direct {setting}",
                            "fitter_file=plugin/source/LiteFit.cpp (in-app C++ fitter)", f"fitter_sha1={os.path.basename(os.path.dirname(bench))[:8]}",
                            f"command_or_log={newp[:-5]}.log", "machine=laptop, livewdf-slot, 3 threads", f"note=fitbench {tag}, in-app C++")
            for k, v in new.items():
                if isinstance(v, float) and np.isfinite(v):
                    A.litesdb("add-result", fid, "measured_by=agent ledger", "input=pool" if k in GATE else "input=take-214050",
                              f"setting={'held-out' if k in GATE else 'default' if k.startswith('def') else 'amount knob max'}", f"metric={k}", f"value={v}",
                              "unit=gate" if k in GATE else "unit=dB", f"source={tdir}/results.json")
    print(f"{dev['name']}: fit {fit_s:.0f} s, renders {render_s:.0f} s, {why or 'fitted'}", flush=True)
    return row


def better(k, a, b):
    return (a <= b) if k in GATE or k.endswith("clip") else abs(a) <= abs(b)


def table(res, prev, tag, setting, bench, wall):
    f = lambda v: "" if v is None or not np.isfinite(v) else f"{v:.0f}" if abs(v) >= 100 else f"{v:.2f}"
    L = [f"# fitbench {tag}", "", f"bench {bench}, LIVEWDF_LITE_DIRECT {setting or 'per device (fitbench.json)'}. Cells: new / shipped / previous tag "
         f"({prev[0] if prev else 'none'}). Gate figures lower is better; take 214050 figures are Lite minus Full in dB (closest to 0 is better), "
         "clip lower is better; def = default knobs, max = amount knob at maximum.", "",
         "| device | type | fit s | renders s | " + " | ".join(GATE + DI) + " |", "|" + "---|" * (4 + len(GATE + DI))]
    wins = {k: [0, 0] for k in GATE + DI}
    for n, r in res.items():
        p = prev[1].get(n, {}).get("new", {}) if prev else {}
        cells = []
        for k in GATE + DI:
            a, b = r["new"].get(k), r["shipped"].get(k)
            cells.append(" / ".join(f(v) for v in (a, b, p.get(k))).strip(" /"))
            if a is not None and b is not None and np.isfinite(a) and np.isfinite(b):
                wins[k][1] += 1; wins[k][0] += better(k, a, b)
        lead = f"no Lite: {r['why']}" if r["why"] else f"{r['fit_s']:.0f} (pool {f(r['fit_pool_s'])})"
        L.append(f"| {n} | {r['type']}{'; shipped: ' + r['shipped']['note'] if 'note' in r['shipped'] else ''} | {lead} | {r['render_s']:.0f} | " + " | ".join(cells) + " |")
    L += ["", "at or better than shipped: " + ", ".join(f"{k} {a}/{b}" for k, (a, b) in wins.items()) + f"; round wall {wall:.0f} s"]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True); ap.add_argument("--tag", required=True); ap.add_argument("--setting"); ap.add_argument("--devices")
    a = ap.parse_args()
    devs = [d for d in json.load(open(f"{os.path.dirname(os.path.abspath(__file__))}/fitbench.json")) if not a.devices or d["name"] in a.devices.split(",")]
    print(subprocess.run(["uptime"], capture_output=True, text=True).stdout.strip(), flush=True)
    os.makedirs(f"{OUT}/{a.tag}", exist_ok=True)
    x = sf.read(TAKE, always_2d=True, dtype="float32")[0][:, 0]
    A.tools()
    torch.set_num_threads(1)
    t0 = time.monotonic()
    try:
        with ThreadPoolExecutor(len(devs)) as ex:  # fits queue on FITS, renders on autolite's one local slot
            futs = {d["name"]: ex.submit(device, d, a.bin, a.setting or d["setting"], a.tag, x) for d in devs}
            res = {n: f.result() for n, f in futs.items()}
    finally:
        shutil.rmtree(SCR, ignore_errors=True)
    wall = time.monotonic() - t0
    json.dump(dict(bin=a.bin, setting=a.setting, wall_s=wall, devices=res), open(f"{OUT}/{a.tag}/results.json", "w"), indent=1)
    olds = sorted((os.path.getmtime(p), p) for p in (f"{OUT}/{t}/results.json" for t in os.listdir(OUT)) if os.path.exists(p) and f"/{a.tag}/" not in p)
    prev = olds and (os.path.basename(os.path.dirname(olds[-1][1])), json.load(open(olds[-1][1]))["devices"])
    md = table(res, prev, a.tag, a.setting, a.bin, wall)
    open(f"{OUT}/{a.tag}/table.md", "w").write(md)
    open(f"{OUT}/LEDGER.md", "a").write(f"\n## {a.tag} ({time.strftime('%F %H:%M')})\n\n" + md.split("\n", 2)[2])
    print(md)


if __name__ == "__main__":
    main()
