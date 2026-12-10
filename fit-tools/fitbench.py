#!/usr/bin/env python3
"""fitbench.py --bin <LiveWDF_PluginBench> --tag <name> [--setting pieces,iterations,adam|config] [--devices a,b]
The in-app C++ Lite fit (--prepare-lite, LIVEWDF_LITE_DIRECT=<setting>) on the devices of fitbench.json, one per type, against the
shipped Lites: the held-out gate on a Preview Full pool (preamp, drive, power), and take 214050 at default knobs and with the
device's amount knob at maximum (loud quarter of 50 ms frames, attack peak in the first 30 ms after onsets, 2.5-5 kHz band, all
Lite minus Full in dB, and the clip amount). Pools, Full renders and shipped scores are cached per document hash under
fitbench/cache/<device>/, so a repeat round pays the fits and their scoring only. Writes fitbench/<tag>/table.md, appends LEDGER.md,
adds a lites.sqlite3 row per fit. Run with the torch venv python (rpi-pedal-buildroot/.venv)."""
import argparse, hashlib, json, os, re, shutil, struct, subprocess, sys, tempfile, threading, time
from concurrent.futures import ThreadPoolExecutor
import numpy as np, soundfile as sf
os.environ["AUTOLITE_SCRATCH"] = os.environ["XDG_RUNTIME_DIR"] = SCR = tempfile.mkdtemp(prefix="fitbench-")
for k in ("DISPLAY", "WAYLAND_DISPLAY"):  # every bench start: no window, no sound server
    os.environ.pop(k, None)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import autolite as A  # noqa: E402
sys.path.insert(0, A.FITTER)
import torch, fastfit as F  # noqa: E402

A.CORES, A.LOAD_MAX = "12-19", 24  # E-cores: the P-cores play the owner's audio while a standalone runs
FAST, THREADS, AT_ONCE, PREFIX = "128,160,0", 4, 4, ["nice", "-n", "10"]  # Prepare Lite's thread count
OUT, TAKE = f"{A.DATA}/fitbench", f"{A.H}/Music/livewdf-take-214050-di.wav"
GATE = ("sel", "lev", "clip", "clip_worst", "hot_p95")
DI = tuple(f"{s}_{m}" for s in ("def", "max") for m in ("loud", "attack", "top", "clip"))
SWITCH = {"dynamics": "lite_dynamics", "modulation": "lite_modulation"}
WORK, LOCK = threading.Semaphore(4), threading.Lock()  # pool renders and held-out scoring, one thread each
_slots = A.Slots
A.Slots = lambda kind, n: _slots(kind, 3 if kind == "local" else n)  # three bench renders at a time, not autolite's one
sha = lambda b: hashlib.sha1(b if isinstance(b, bytes) else b.encode()).hexdigest()[:10]


def flags(kind, lite):
    return ["--set", SWITCH[kind], "2" if lite else "0"] if kind in SWITCH else A.flags(kind, lite)


def fit(dev, docfile, bench, setting, out, pool):
    """(wall s, in-run pool s, None or why no Lite): one headless --prepare-lite in a fresh HOME, no display, no sound device; its
    pool rendered into the file pool on the first run and read back on later ones."""
    home = tempfile.mkdtemp(prefix="fitbench-home-")
    env = dict(os.environ, HOME=home, XDG_RUNTIME_DIR=home, LIVEWDF_LITE_DIRECT=setting, LIVEWDF_LITE_POOL=pool, OMP_NUM_THREADS=str(THREADS))
    with A.Slots("fit", AT_ONCE):  # waits while the load is above LOAD_MAX
        t = time.monotonic()
        r = subprocess.run([*PREFIX, bench, docfile, "--prepare-lite", out, *(["--section", dev["section"]] if dev["section"] else []), "--threads", str(THREADS)], env=env, cwd=home, capture_output=True, text=True)
        dt = time.monotonic() - t
    shutil.rmtree(home)
    open(out[:-5] + ".log", "w").write(r.stdout + r.stderr)
    pool, why = re.search(r"pool: \d+ pieces in ([\d.]+) s", r.stdout), re.search(r"not fitted: (.*), held-out", r.stdout)
    return dt, pool and float(pool[1]), None if r.returncode == 0 and os.path.exists(out) else why[1] if why else f"bench exit {r.returncode}: {r.stderr[-200:]}"


def unpack(binfile, out):
    """The in-app fit's pool file (LIVEWDF_LITE_POOL) as a gen_pool pool dir: the same pieces, knobs and Full target bit for bit."""
    b = open(binfile, "rb").read(); (nk, n, pieces), o, ctl = struct.unpack_from("3i", b), 12, []
    for _ in range(nk):
        m, = struct.unpack_from("i", b, o); name = b[o + 4:o + 4 + m].decode(); o += 4 + m
        (d, _), (lev, sw) = struct.unpack_from("2d", b, o), struct.unpack_from("2?", b, o + 16); o += 18
        ctl.append(dict(name=name, members=[name], default=d, level=lev, **({"switch": True} if sw else {})))
    o += 8
    os.makedirs(out, exist_ok=True)
    np.save(f"{out}/positions.npy", np.frombuffer(b, "<f4", pieces * nk, o).reshape(pieces, nk)); o += pieces * nk * 4
    for f in ("input", "target"):
        open(f"{out}/{f}.f32", "wb").write(b[o:o + pieces * n * 4]); o += pieces * n * 4
    json.dump(ctl, open(f"{out}/controls.json", "w"), indent=1)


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
    """(figures, held-out seconds, take seconds): the gate in its own process while the take renders."""
    def held():
        t = time.monotonic()
        with WORK:
            h = A.heldscore(dev["kind"], pool, A.RECIPE[dev["kind"]], path) if pool and path else {}
        return {k: h[k] for k in GATE if k in h}, time.monotonic() - t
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
    text = A.git("show", f"{A.REF}:{dev['doc']}")
    doc, dh, cdir, tdir = json.loads(text), sha(text), f"{OUT}/cache/{dev['name']}", f"{OUT}/{tag}"
    os.makedirs(cdir, exist_ok=True)
    docfile = f"{SCR}/{dev['name']}.livewdf"; open(docfile, "wb").write(text)
    newp = f"{tdir}/{dev['name']}.json"
    with ThreadPoolExecutor(1) as ex:
        fut = ex.submit(fit, dev, docfile, bench, setting, newp, f"{cdir}/fitpool-{dh}.bin")
        render_s, p = 0.0, f"{cdir}/pool-{dh}"
        pool = p + "-nonsilent" if kind == "power" else p if kind in ("preamp", "drive") else None
        if kind == "power":  # the repo generator's pool, the gate's reference; it also keeps the pieces' starts the gate renders from
            if not os.path.exists(p + ".ok"):  # written once gen_pool's own verify passed
                with WORK:
                    t = time.monotonic()
                    r = subprocess.run([A.PY, f"{A.tools()}/gen_pool.py", "power", dev["doc"], bench, p],
                                       capture_output=True, text=True, env=dict(os.environ, POOL_REF=A.REF, OMP_NUM_THREADS="1"))
                if r.returncode:
                    raise RuntimeError(f"{dev['name']} gen_pool: {r.stderr[-300:]}")
                render_s += time.monotonic() - t
                open(p + ".ok", "w").write(f"{time.monotonic() - t:.0f} s\n")
        fp = f"{cdir}/full-{dh}.npy"
        if not os.path.exists(fp):
            full, dt = di(bench, doc, dev, x, None, f"{SCR}/{dev['name']}-full.f32"); np.save(fp, full); render_s += dt
        full = np.load(fp)
        fit_s, pool_s, why = fut.result()
        if pool and not os.path.exists(p + ".ok") and os.path.exists(f"{cdir}/fitpool-{dh}.bin"):
            unpack(f"{cdir}/fitpool-{dh}.bin", p); open(p + ".ok", "w").write("the in-app fit's pool\n")
        stext = A.git("show", f"{A.REF}:schematics/power-profiles/{dev['shipped']}").decode() if dev["shipped"] and pool else ""
        sp = f"{cdir}/shipped-{dh}-{sha(stext or 'switch')}.json"
        if not os.path.exists(sp):
            spath = f"{SCR}/{dev['name']}-shipped.json"; open(spath, "w").write(stext)
            json.dump(scores(dev, bench, doc, x, full, pool, stext, spath if stext else None, f"{SCR}/{dev['name']}-sh.f32")[0], open(sp, "w"))
        shipped = json.load(open(sp))
    t = time.monotonic()
    new, held_s, di_s = ({}, 0.0, 0.0) if why else scores(dev, bench, doc, x, full, pool, open(newp).read(), newp if pool else None, f"{SCR}/{dev['name']}-new.f32")
    row = dict(type=dev["type"], fit_s=fit_s, fit_pool_s=pool_s, render_s=render_s, score_s=time.monotonic() - t, held_s=held_s, di_s=di_s,
               wall_s=time.monotonic() - t0, why=why, new=new, shipped=shipped)
    if not why:
        with LOCK:
            fid = A.litesdb("add-fit", f"device={dev['shipped'][:-5] if dev['shipped'] else dev['name']}", f"section={dev['section'] or 'device'}",
                            f"kind={kind}", f"date={time.strftime('%F')}", "status=experiment", f"commit_sha={os.path.basename(os.path.dirname(bench))[:8]}",
                            f"data_folder={tdir}", "data_kind=v3 pool rendered in process by --prepare-lite", "rendered_in=Preview Full",
                            f"optimizer=in-app C++ fit (LiteFit.cpp), LIVEWDF_LITE_DIRECT={setting}", f"shape={','.join(json.load(open(newp)).get('layer_pattern', ['sidechain']))}",
                            "started_from=scratch" if kind != "power" else "started_from=shipped", f"loss_settings=RECIPE[{kind}] direct {setting}",
                            "fitter_file=plugin/source/LiteFit.cpp (in-app C++ fitter)", f"fitter_sha1={os.path.basename(os.path.dirname(bench))[:8]}",
                            f"command_or_log={newp[:-5]}.log", f"machine=laptop, {AT_ONCE} fits at once, {THREADS} threads, {' '.join(PREFIX)}", f"note=fitbench {tag}, in-app C++")
            for k, v in new.items():
                if np.isfinite(v):
                    A.litesdb("add-result", fid, "measured_by=agent ledger", "input=pool" if k in GATE else "input=take-214050",
                              f"setting={'held-out' if k in GATE else 'default' if k.startswith('def') else 'amount knob max'}", f"metric={k}", f"value={v}",
                              "unit=gate" if k in GATE else "unit=dB", f"source={tdir}/results.json")
    print(f"{dev['name']}: fit {fit_s:.1f} s (pool {pool_s or 0:.1f}), score {row['score_s']:.1f} s (held-out {held_s:.1f}, take {di_s:.1f}), "
          f"Full renders {render_s:.0f} s, {why or 'fitted'}", flush=True)
    return row


def better(k, a, b):
    return (a <= b) if k in GATE or k.endswith("clip") else abs(a) <= abs(b)


def table(res, prev, tag, setting, bench, wall, conc):
    f = lambda v: "" if v is None or not np.isfinite(v) else f"{v:.0f}" if abs(v) >= 100 else f"{v:.2f}"
    L = [f"# fitbench {tag}", "", f"bench {bench}, LIVEWDF_LITE_DIRECT {setting}, {conc}. Cells: new / shipped / previous tag "
         f"({prev[0] if prev else 'none'}). Gate figures lower is better; take 214050 figures are Lite minus Full in dB (closest to 0 is better), "
         "clip lower is better; def = default knobs, max = amount knob at maximum.", "",
         "| device | type | fit s | score s | Full renders s | " + " | ".join(GATE + DI) + " |", "|" + "---|" * (5 + len(GATE + DI))]
    wins = {k: [0, 0] for k in GATE + DI}
    for n, r in res.items():
        p = prev[1].get(n, {}).get("new", {}) if prev else {}
        cells = []
        for k in GATE + DI:
            a, b = r["new"].get(k), r["shipped"].get(k)
            cells.append(" / ".join(f(v) for v in (a, b, p.get(k))).strip(" /"))
            if a is not None and b is not None and np.isfinite(a) and np.isfinite(b):
                wins[k][1] += 1; wins[k][0] += better(k, a, b)
        lead = f"no Lite: {r['why']}" if r["why"] else f"{r['fit_s']:.1f} (pool {f(r['fit_pool_s'])})"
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
        PREFIX = ["taskset", "-c", A.CORES, "nice", "-n", "19"]
    else:
        A.CORES = f"0-{os.cpu_count() - 1}"
    os.makedirs(f"{OUT}/{a.tag}", exist_ok=True)
    x = sf.read(TAKE, always_2d=True, dtype="float32")[0][:, 0]
    A.tools()
    torch.set_num_threads(1)
    t0 = time.monotonic()
    try:
        with ThreadPoolExecutor(len(devs)) as ex:  # fits queue on Slots("fit"), renders on Slots("local")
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


if __name__ == "__main__":
    main()
