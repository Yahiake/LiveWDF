"""(autolite_mod copy of bbd-lite-tools-2026-12-03/render.py: ganged pots, "gang": {first member: [the others]}, move together.)
Render a BBD pedal for the BBD Lite prototype: output y and the voltages at the chip's pins (and any extra nets) per sample.
Full = livewdf_circuit_render preview (the Preview engine; with records it lines up with the bench --live-preview to the figure
in the README). Every render starts from the document's DC state; 188 zero samples are prepended (the bench's warm-up) and kept
in the files, so an exact chip started from the first sample sees the same history as Full.
  render.py <device.json> train <out dir> [n [limit]]   n continuous 10 s stretches of T3K-sweep-v3 (as is), all knobs drawn per stretch
  render.py <device.json> val <out dir>         the 8 validation clips at default and every knob at 0 and at 1
device.json: {"doc": path, "record": ["part:pin", ...], "knobs": [pot ids], "fullScale": volts, "switches": [switch_res ids]}
BUILD=<sha> picks the bench build (default 8fb315c7, the CE-2/Carbon Copy renders)."""
import sys, os, json, subprocess, time, numpy as np, soundfile as sf
from concurrent.futures import ThreadPoolExecutor
CACHE = os.path.expanduser("~/.cache/livewdf-builds/" + os.environ.get("BUILD", "8fb315c70696ed6ed4f29d7730068caa42440f64"))
RENDER = f"{CACHE}/livewdf_circuit_render"
D = os.path.expanduser("~/Documents/livewdf-power-profile-data")
CORES = os.environ.get("AUTOMOD_CORES", "16-21")  # the owner works on the laptop: six E-cores for every local job
PRE = 188
VAL = [f"{D}/validation-inputs-2026-12-02/{n}.f32" for n in
       ["di-pf300-bends", "di-pf300-chords", "di-pf300-palm-mutes", "di-sire-t7-performance", "di-strat-single-notes", "take-143950", "take-214050"]] \
      + [f"{D}/klon-centaur/refs-2026-12-02/di.f32"]
dev = json.load(open(sys.argv[1])); mode, out = sys.argv[2], sys.argv[3]
os.makedirs(out, exist_ok=True)
doc = json.load(open(dev["doc"]))
default = {p["id"]: p["values"]["pos"] for p in doc["components"] if p["id"] in dev["knobs"]}
# switch_res ids ("A+B" = ganged poles moved together), drawn per stretch over their throws like a knob's corners; "sw:<ids>" in the knobs
SW = dev.get("switches", [])
default |= {f"sw:{k}": float(next(p for p in doc["components"] if p["id"] == k.split("+")[0])["properties"]["select"]) for k in SW}

def draw(rng, n):
    """POOL-SPEC rule 8: 50 % corners (spread 0.08), 20 % around default (spread 0.12), 30 % uniform."""
    rows = []
    for i in range(n):
        u = rng.random()
        if u < 0.5: r = {k: float(np.clip(rng.integers(0, 2) + rng.normal(0, 0.08), 0, 1)) for k in dev["knobs"]}
        elif u < 0.7: r = {k: float(np.clip(default[k] + rng.normal(0, 0.12), 0, 1)) for k in dev["knobs"]}
        else: r = {k: float(rng.random()) for k in dev["knobs"]}
        r |= {f"sw:{k}": float(rng.integers(0, 2)) for k in SW}
        rows.append(r)
    return rows

def jobs():
    if mode == "train":
        n = int(sys.argv[4]) if len(sys.argv) > 4 else 32
        rng = np.random.default_rng(int(dev.get("seed", 11)))
        sig = sf.read(f"{D}/training-signals/T3K-sweep-v3.wav", dtype="float64", always_2d=True)[0][:, 0]
        L = 480000
        starts = rng.integers(0, len(sig) - L, n)
        knobs = draw(rng, n)
        return [dict(name=f"s{i:02d}", knobs=knobs[i], start=int(starts[i]), x=sig[starts[i]:starts[i] + L]) for i in range(n)]
    sets = [("default", dict(default))] + [(f"{k}-{e}", {**default, k: float(e)}) for k in dev["knobs"] + [f"sw:{k}" for k in SW] for e in (0, 1)]
    echo = []
    if dev.get("echo"):  # echo.py's burst: 10 ms Hann-windowed attack of the Strat clip at its peak, then 4 s of silence
        c = np.fromfile(VAL[4], "<f4").astype(np.float64); at = int(np.argmax(np.abs(c))) - 100
        burst = np.concatenate([c[at:at + 480] * np.hanning(480), np.zeros(4 * 48000)])
        echo = [dict(name=f"{s}__echo", setting=s, knobs=kn, x=burst) for s, kn in sets]
    take = sf.read(os.path.expanduser("~/Music/livewdf-take-191805-di.wav"), dtype="float64", always_2d=True)[0][:, 0]
    audition = [dict(name="audition__take-191805", setting="audition", knobs=dict(default), x=take)]  # the owner's take, at its level
    return audition + echo + [dict(name=f"{s}__{os.path.basename(c)[:-4] if 'klon' not in c else 'klon-di'}", setting=s, knobs=kn,
                 x=np.fromfile(c, "<f4").astype(np.float64)) for s, kn in sets for c in VAL]

def run(j):
    w = f"{out}/{j['name']}"
    if os.path.exists(f"{w}.done"): return
    d = json.loads(json.dumps(doc))
    for p in d["components"]:
        if p["id"] in j["knobs"]: p["values"]["pos"] = j["knobs"][p["id"]]
        for k, others in dev.get("gang", {}).items():
            if p["id"] in others and k in j["knobs"]: p["values"]["pos"] = j["knobs"][k]
        for k, v in j["knobs"].items():
            if k.startswith("sw:") and p["id"] in k[3:].split("+"): p["properties"]["select"] = str(int(v))
    os.makedirs(f"{w}.tmp/h", exist_ok=True)
    json.dump(d, open(f"{w}.tmp/doc.livewdf", "w"))
    np.concatenate([np.zeros(PRE), j["x"]]).astype("<f8").tofile(f"{w}.tmp/in.f64")
    json.dump(dict(circuit=f"{w}.tmp/doc.livewdf", stimulus=f"{w}.tmp/in.f64", switches={}, positions={}, warmup=0,
                   record=dev["record"]), open(f"{w}.tmp/cfg.json", "w"))
    while float(open("/proc/loadavg").read().split()[0]) > 22:
        time.sleep(20)
    subprocess.run(["env", f"HOME={w}.tmp/h", "OMP_NUM_THREADS=2", "nice", "-n", "19", "taskset", "-c", CORES, RENDER, f"{w}.tmp/cfg.json", "preview", f"{w}.tmp/rc", "render"],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    y = np.fromfile(f"{w}.tmp/rc.f64", "<f8")
    nodes = np.fromfile(f"{w}.tmp/rc.nodes.f64", "<f8").reshape(len(y), -1)
    np.concatenate([np.zeros(PRE), j["x"]]).astype("<f4").tofile(f"{w}.x.f32")
    y.astype("<f4").tofile(f"{w}.y.f32")
    nodes.astype("<f8").tofile(f"{w}.nodes.f64")  # chip pins need double: the chip input is a few volts with mV audio on it
    open(f"{w}.done", "w").close()
    subprocess.run(["rm", "-rf", f"{w}.tmp"])
    print(j["name"], flush=True)

js = jobs()[:int(sys.argv[5])] if len(sys.argv) > 5 else jobs()  # [limit]: render only the first stretches of the n drawn
with ThreadPoolExecutor(int(os.environ.get("AUTOMOD_JOBS", 2))) as pool: list(pool.map(run, js))
meta = [{k: v for k, v in j.items() if k != "x"} | dict(samples=len(j["x"]) + PRE) for j in js]
json.dump(dict(record=dev["record"], prepend=PRE, items=meta), open(f"{out}/settings.json", "w"), indent=1)
