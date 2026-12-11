#!/usr/bin/env python3
"""autolite.py: what fitbench.py keeps from the dropped Python fitter: bench renders, load slots and the held-out scorer."""
import importlib.util, os, re, sys, json, time, glob, fcntl, shutil, hashlib, subprocess
import numpy as np

H = os.path.expanduser("~")
HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get("LIVEWDF_FIT_DATA", f"{H}/Documents/livewdf-power-profile-data")
REPO = os.path.dirname(HERE)
REF = os.environ.get("AUTOLITE_REF") or subprocess.run(["git", "-C", REPO, "rev-parse", "origin/main"], capture_output=True, text=True).stdout.strip()
PY = os.environ.get("AUTOLITE_PY", f"{H}/development/rpi-pedal-buildroot/.venv/bin/python")
FITTER = f"{HERE}/fitter"
LITESDB = f"{HERE}/litesdb.py"
SCR = os.environ.get("AUTOLITE_SCRATCH", "/tmp/autolite")
CORES, LOAD_MAX = "16-21", 24  # the owner works on the laptop: six E-cores, one local job at a time
os.environ.setdefault("SCHEM", SCR); os.environ.setdefault("WORK", SCR)
sys.path.insert(0, HERE)
import scorepass as sp, scoreamp as sa  # noqa: E402

# One recipe per type (lites.sqlite3 shipped rows).
BASE = dict(PIECE="32768", SKIP="8192", LOSS_LEVEL="0.002", LOSS_DC="1.0", SYMBREAK="1", POOL_FLATTEN="200", DRIVE_START="1",
            POOL_BALANCE="1", BALANCE_FLOOR="1e-6", LOSS_ESR="1.0", WAVE_LOG="1", LOWVOL_WEIGHT="0.05", PRUNE="1", KFIR_TIE="1",
            ADAM_STEPS="1000", ADAM_BATCH="16", ADAM_LR="0.01")
RECIPE = {"preamp": dict(BASE, PRUNE_EQ_LAYER="2", POOL_PICK="512", POOL_ITERS="100", CURVE_POINTS="17"),
          "drive": dict(BASE, PRUNE_EQ_LAYER="5", POOL_PICK="256", POOL_ITERS="50"),
          "power": dict(PIECE="32768", SKIP="8192", LOSS_LEVEL="0.002", LOSS_DC="1.0", SYMBREAK="1", POOL_FLATTEN="200", ADAM_LR="0.003",
                        ADAM_STEPS="1000", ADAM_BATCH="16", POOL_BALANCE="1", BALANCE_FLOOR="0.003", LOSS_BANDS="0.0001")}
GAINWORD = re.compile(r"gain|drive|dist|fuzz|sustain|attack|boost", re.I)


def git(*a):
    return subprocess.run(["git", "-C", REPO, *a], capture_output=True, check=True).stdout


class Slots:
    """At most n jobs of a kind across every autolite process (flock), each started only while the load is below LOAD_MAX."""
    def __init__(self, kind, n):
        self.paths = [f"{SCR}/locks/{kind}.{i}" for i in range(n)]

    def __enter__(self):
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


def litesdb(*a):
    for _ in range(30):
        r = subprocess.run(["python3", LITESDB, *a], capture_output=True, text=True)
        if "locked" not in r.stderr:
            if r.returncode:
                raise RuntimeError(f"litesdb {a[0]}: {r.stderr[-300:]}")
            return (re.findall(r"\d+", r.stdout) or [""])[-1]
        time.sleep(10)
    raise RuntimeError(r.stderr)


if __name__ == "__main__" and sys.argv[1] == "_held":
    held_mode(*sys.argv[2:6])
