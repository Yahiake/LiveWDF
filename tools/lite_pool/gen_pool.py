#!/usr/bin/env python3
"""Render a Lite training pool the one way POOL-SPEC.md allows, then verify it.
  gen_pool.py <preamp|power|device> <schematic path in the repo> <bench> <out dir> [pieces]
preamp: signal -> preamp output (--preamp-only). device: signal -> output, switch groups as constant columns.
power: preamp output -> amp output; the preamp knobs vary per piece too (pre_positions.npy, pre_controls.json),
and <out>-nonsilent drops the pieces whose preamp output is silent, for stage 1 of the power recipe."""
import json, os, shlex, shutil, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
import soundfile as sf

SIGNAL = Path.home() / "Documents/livewdf-power-profile-data/training-signals/T3K-sweep-v3.wav"
REF = os.environ.get("POOL_REF", "origin/main")  # a branch whose documents are not on main yet
PIECE, LEAD_IN, PIECES = 32768, 8192, 1600
SHARES = (0.5, 0.2, 0.3)  # corners, around the default, anywhere
CORNER_SPREAD, DEFAULT_SPREAD = 0.08, 0.12
LEVEL_LOW = (0.02, 0.15)  # at most one level knob below 0.15 per piece, log-uniform in this range
PROBE, LEVEL_DB, NO_EFFECT_DB = LEAD_IN + 48000, -40, -100  # each knob at 0 and 1 on the signal's loudest second
KNOB_SEED, LEVEL_SEED, START_SEED, BOOST_SEED = 1, 2, 3, 4
BOOST_SHARE, BOOST_DB = 0.1, (6, 18)  # amp pools: this share of pieces comes in hotter, as from a boost pedal in front
ORDER_WORDS = ("gain", "volume", "drive", "master", "level", "loudness", "preamp")
TONE_GROUPS = (("treble", "high"), ("bass", "low"), ("mid",), ("contour", "tone"))
SILENT_DB = -100
JOBS = 5
REPO = Path(__file__).resolve().parents[2]


def signal():
    return sf.read(SIGNAL, dtype="float32", always_2d=True)[0][:, 0]


def git(*args):
    return subprocess.run(["git", "-C", str(REPO), *args], capture_output=True, check=True).stdout


def controls(doc, section):
    """(preamp knobs varied alongside, the pool's controls): every player knob grouped by label, trimmers skipped."""
    groups = {}
    for c in doc["components"]:
        p = c.get("properties", {})
        name = p.get("label") or c["id"]
        if "pos" in c.get("values", {}) and p.get("internal") != "true":
            g = groups.setdefault(name, {"name": name, "members": [], "default": float(c["values"]["pos"]), "power": p.get("powerAmp") == "1"})
        elif section == "device" and c["type"] == "switch_res":
            g = groups.setdefault(name, {"name": name, "members": [], "default": float(p.get("select", "0")), "switch": True})
        else:
            continue
        g["members"].append(c["id"])
    ctl = list(groups.values())
    if section == "device":
        return [], ctl
    pre = [c for c in ctl if not c["power"]]
    return (pre, [c for c in ctl if c["power"]]) if section == "power" else ([], pre)


def probe(bench, doc, ctl, flags, sig, work):
    """Flags the level knobs (output more than 40 dB down at 0) and returns the names of the knobs without effect."""
    e = np.concatenate([[0], np.cumsum(sig.astype(np.float64) ** 2)])
    s = int(np.argmax(e[PROBE:] - e[:-PROBE]))
    default = np.array([c["default"] for c in ctl])
    knobs = [j for j, c in enumerate(ctl) if not c.get("switch")]
    rows = [default] + [np.where(np.arange(len(ctl)) == j, v, default) for j in knobs for v in (0.0, 1.0)]
    y, = render(bench, doc, ctl, np.tile(sig[s:s + PROBE], len(rows)), rows, [flags], work, PROBE)
    y = y.reshape(len(rows), PROBE)[:, LEAD_IN:].astype(np.float64)
    db = lambda v: 10 * np.log10((v ** 2).mean() + 1e-30)
    dead = []
    for k, j in enumerate(knobs):
        ctl[j]["level"] = bool(db(y[1 + 2 * k]) < db(y[0]) + LEVEL_DB)
        if max(db(y[1 + 2 * k + v] - y[0]) for v in (0, 1)) < db(y[0]) + NO_EFFECT_DB:
            dead.append(ctl[j]["name"])
    return dead


# The fitter addresses knobs by column (column 0 = gain/volume, KFIR_KNOBS=1,2 = first two tone knobs), so amp columns keep
# amp.py's name-based order whatever the probe measures: level-named knobs first-one-then-tone, the measured flag only drives rule 9.
def amp_order(pre):
    lv = [c for c in pre if any(w in c["name"].lower() for w in ORDER_WORDS)]
    rank = lambda c: next((i for i, g in enumerate(TONE_GROUPS) if any(w in c["name"].lower() for w in g)), None)
    tone = sorted([c for c in pre if c not in lv and rank(c) is not None], key=rank)
    return lv[:1] + tone + lv[1:] + [c for c in pre if c not in lv and c not in tone]


def sample(ctl, n):
    rng, lrng = np.random.default_rng(KNOB_SEED), np.random.default_rng(LEVEL_SEED)
    default = np.array([c["default"] for c in ctl])
    kind = rng.choice(3, n, p=SHARES)
    corner = rng.integers(0, 2, (n, len(ctl))) + rng.normal(0, CORNER_SPREAD, (n, len(ctl)))
    pos = np.where((kind == 0)[:, None], corner, np.where((kind == 1)[:, None], default + rng.normal(0, DEFAULT_SPREAD, (n, len(ctl))),
                                                          rng.uniform(0, 1, (n, len(ctl)))))
    pos = np.clip(pos, 0.0, 1.0)
    level = [j for j, c in enumerate(ctl) if c.get("level")]
    for i in range(n):
        low = [j for j in level if pos[i, j] < LEVEL_LOW[1]]
        keep = lrng.choice(low) if low else None
        for j in low:
            pos[i, j] = (np.exp(lrng.uniform(*np.log(LEVEL_LOW))) if j == keep else
                         1 - abs(lrng.normal(0, CORNER_SPREAD)) if kind[i] == 0 else lrng.uniform(LEVEL_LOW[1], 1))
    switch = [j for j, c in enumerate(ctl) if c.get("switch")]
    pos[:, switch] = default[switch]
    return pos


def cores():
    return "16-21" if subprocess.run(["pgrep", "-x", "LiveWDF-[a-z0-9]+"], capture_output=True).returncode == 0 else "0-11"


def render(bench, doc, ctl, x, pos, flag_sets, work, piece=PIECE):
    """x [pieces*PIECE] with row i's knobs on piece i, each piece from its settled state, once per flag set."""
    os.makedirs(work, exist_ok=True)
    x.tofile(f"{work}/in.f32")
    knobs = [j for j, c in enumerate(ctl) if not c.get("switch")]
    with open(f"{work}/schedule.csv", "w") as f:
        f.write(",".join(m for j in knobs for m in ctl[j]["members"]) + "\n")
        f.writelines(",".join(f"{r[j]:.6f}" for j in knobs for _ in ctl[j]["members"]) + "\n" for r in pos)
    sched = ["--knob-schedule", f"{work}/schedule.csv"] if knobs else []
    out = []
    for k, flags in enumerate(flag_sets):
        while os.getloadavg()[0] > 20:
            time.sleep(30)
        dst = f"{work}/out{k}.f32"
        r = subprocess.run(["livewdf-slot", "render", "env", f"HOME={work}", "taskset", "-c", cores(), "nice", "-n", "19", bench, doc,
                            "--calibration-render", f"{work}/in.f32", dst, "--live-preview", "--power-profile", "off", "--reset-every", str(piece),
                            *sched, *flags], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        y = np.fromfile(dst, "<f4") if os.path.exists(dst) else np.zeros(0, "<f4")
        if r.returncode or len(y) != len(x) or not np.isfinite(y).all():
            raise RuntimeError(f"bench {r.returncode} on {dst}: {len(y)} of {len(x)} samples, finite {np.isfinite(y).all()}: {r.stderr.decode()[-300:]}")
        out.append(y)
    shutil.rmtree(work)
    return out


def boost(n):
    """dB per piece of an amp pool: BOOST_SHARE of the pieces get a gain uniform in BOOST_DB, the rest 0."""
    rng = np.random.default_rng(BOOST_SEED)
    return np.where(rng.random(n) < BOOST_SHARE, rng.uniform(*BOOST_DB, n), 0.0)


def gain(db):
    return (10 ** (db / 20)).astype(np.float32)


def write(d, x, y, starts, readme, db, *tables):
    os.makedirs(d, exist_ok=True)
    x.tofile(f"{d}/input.f32"); y.tofile(f"{d}/target.f32"); np.save(f"{d}/starts.npy", starts)
    if db is not None:
        np.save(f"{d}/boost.npy", db)
    keys = ("name", "members", "default", "level", "switch")
    for f, p, c in tables:
        np.save(f"{d}/{f}positions.npy", p.astype(np.float32))
        json.dump([{k: v[k] for k in keys if k in v} for v in c], open(f"{d}/{f}controls.json", "w"), indent=1)
    open(f"{d}/README.txt", "w").write(readme)


def main():
    section, path, bench, out = sys.argv[1:5]
    n = int(sys.argv[5]) if len(sys.argv) > 5 else PIECES
    sha = git("rev-parse", REF).decode().strip()
    doc = json.loads(git("show", f"{sha}:{path}"))
    doc.pop("powerAmpProfile", None); doc.pop("profileSections", None)
    pre, ctl = controls(doc, section)
    sig = signal()
    os.makedirs(out, exist_ok=True)
    json.dump(doc, open(f"{out}/doc.livewdf", "w"))
    flags = {"preamp": [("--preamp-only",)], "power": [("--preamp-only",), ()], "device": [()]}[section]
    dead = probe(bench, f"{out}/doc.livewdf", pre + ctl, flags[-1], sig, f"{out}/probe")
    pre, ctl = [c for c in pre if c["name"] not in dead], [c for c in ctl if c["name"] not in dead]
    pre, ctl = (amp_order(pre), ctl) if section == "power" else ([], amp_order(ctl)) if section == "preamp" else (pre, ctl)
    pos = sample(pre + ctl, n)
    starts = np.random.default_rng(START_SEED).integers(0, len(sig) - PIECE, n)
    db = boost(n) if section != "device" else None
    x = np.concatenate([sig[s:s + PIECE] * (gain(db[i]) if db is not None else np.float32(1)) for i, s in enumerate(starts)])
    parts = np.array_split(np.arange(n), min(n, 2 * JOBS))
    with ThreadPoolExecutor(JOBS) as ex:
        res = list(ex.map(lambda k: render(bench, f"{out}/doc.livewdf", pre + ctl, x.reshape(n, PIECE)[parts[k]].ravel(), pos[parts[k]],
                                           flags, f"{out}/work{k}"), range(len(parts))))
    os.remove(f"{out}/doc.livewdf")
    y = [np.concatenate([r[k] for r in res]) for k in range(len(flags))]
    if section == "power":
        x, y = y
    else:
        y = y[0]
    tool = git("rev-parse", "HEAD").decode().strip()
    readme = (f"{section} pool of {path}, {n} x {PIECE} samples. Rules: tools/lite_pool/POOL-SPEC.md.\n"
              f"Document {REF} {sha}; bench {bench}; tool {tool}\nCommand: {shlex.join(sys.argv)}\n"
              f"No effect in this section: {', '.join(dead) or 'none'}\n")
    tables = [("", pos[:, len(pre):], ctl)] + ([("pre_", pos[:, :len(pre)], pre)] if section == "power" else [])
    write(out, x, y, starts, readme, db, *tables)
    dirs = [out]
    if section == "power":
        X = x.reshape(n, PIECE)[:, LEAD_IN:]
        keep = 10 * np.log10((X.astype(np.float64) ** 2).mean(1) + 1e-30) > SILENT_DB
        dirs.append(out.rstrip("/") + "-nonsilent")
        write(dirs[1], x.reshape(n, PIECE)[keep].ravel(), y.reshape(n, PIECE)[keep].ravel(), starts[keep],
              readme + f"Copy without the {int((~keep).sum())} pieces whose preamp output is below {SILENT_DB} dBFS.\n", db[keep], *((f, p[keep], c) for f, p, c in tables))
    from verify_pool import problem
    for d in dirs:
        if p := problem(d):
            sys.exit(f"FAIL {d}: {p}")
    print(" ".join(dirs), f"{n} pieces, {len(pre) + len(ctl)} controls, verified")


if __name__ == "__main__":
    main()
