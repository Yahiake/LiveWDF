"""(autolite_mod copy of bbd-lite-tools-2026-12-03/data.py: a chip common on a fixed rail comes from device.json "common_const".)
Named streams for the BBD Lite fits, from render.py's files.
x, y (Full's output, volts); per chip c (device.json "chips", in order): in<c> = in pin - common, ctl<c> = clock pin - common,
out<c> = the exact chip's held output (BucketBrigade.h fed Full's in<c> and ctl<c>; Full's solve at sample n sees the value the
chip stepped to at n-1) minus its resting output; plus any extra recorded net by its record name ("net:<part:pin>")."""
import ctypes, json, os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
PRE = 188
T = 1.0 / 48000
LIB = ctypes.CDLL(os.path.expanduser("~/Documents/livewdf-power-profile-data/bbd-lite-tools-2026-12-03/bbdlib.so"))
P, D_ = ctypes.c_void_p, ctypes.c_double
LIB.bbd_new.restype = P; LIB.bbd_new.argtypes = [P]
LIB.bbd_reset.argtypes = [P, D_]; LIB.bbd_free.argtypes = [P]
LIB.bbd_rest.restype = D_; LIB.bbd_rest.argtypes = [P, D_]
LIB.bbd_run.argtypes = [P, P, P, P, ctypes.c_long, D_]
KEYS = [("stages", 4096), ("clockHz", 40000.0), ("periodMicrosecondsPerVolt", 0.0), ("inputBias", -8.25), ("outputBias", -9.479),
        ("inputSwing", 2.75), ("gain", 1.052), ("outputOhms", 5200.0), ("transferLoss", 2.8e-5), ("kneeWidth", 0.1),
        ("evenOrder", 0.014), ("slowClockLossDb", 0.5)]


def chip_params(doc, part):
    v = next(c for c in doc["components"] if c["id"] == part)["values"]
    p = [float(v.get(k, d)) for k, d in KEYS]
    p[2] *= 1e-6
    return np.array(p, dtype=np.float64)


def run_chip(params, cin, ctl, reset=None):
    h = LIB.bbd_new(params.ctypes.data)
    LIB.bbd_reset(h, float(cin[0] if reset is None else reset))
    cin, ctl = np.ascontiguousarray(cin, np.float64), np.ascontiguousarray(ctl, np.float64)
    out = np.empty_like(cin)
    LIB.bbd_run(h, cin.ctypes.data, ctl.ctypes.data, out.ctypes.data, len(cin), T)
    LIB.bbd_free(h)
    return out


def rest(params, cin0): return LIB.bbd_rest(params.ctypes.data, float(cin0))


def item(dev, folder, name, knobs=None):
    rec = dev["record"]
    x = np.fromfile(f"{folder}/{name}.x.f32", "<f4")
    y = np.fromfile(f"{folder}/{name}.y.f32", "<f4")
    nodes = np.fromfile(f"{folder}/{name}.nodes.f64", "<f8").reshape(len(y), len(rec))
    col = lambda r: nodes[:, rec.index(r)]
    s = dict(x=x, y=y)
    doc = json.load(open(dev["doc"]))
    for c, part in enumerate(dev["chips"]):
        common = col(f"{part}:common") if f"{part}:common" in rec else dev.get("common_const", {}).get(part, 0.0)  # grounded or on a rail
        cin = col(f"{part}:in") - common
        ctl = col(f"{part}:clock") - common
        p = chip_params(doc, part)
        cache = f"{dev['cache']}/{os.path.basename(folder)}-{name}-{part}.npy"  # cache is per device (device json): chip ids repeat across devices
        if os.path.exists(cache): out = np.load(cache)
        else:
            out = run_chip(p, cin, ctl)
            os.makedirs(dev["cache"], exist_ok=True); np.save(cache, out)
        held = np.concatenate([[rest(p, cin[0])], out[:-1]])
        s[f"in{c}"], s[f"ctl{c}"], s[f"out{c}"] = cin, ctl, held - rest(p, cin[0])
        s[f"pin{c}"] = col(f"{part}:out") - common
    for r in rec: s[f"net:{r}"] = col(r)
    for k, v in (knobs or {}).items(): s[f"k:{k}"] = np.full(len(y), v, np.float32)  # the stretch's knob position
    return s


def streams(devpath, folder, names):
    dev = json.load(open(devpath))
    meta = json.load(open(f"{folder}/settings.json"))
    out = {n: [] for n in names}
    for it in meta["items"]:
        s = item(dev, folder, it["name"], it["knobs"])
        for n in names: out[n].append(s[n].astype(np.float32))
    return out
