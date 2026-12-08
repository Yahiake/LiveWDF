#!/usr/bin/env python3
"""Fit a whole dynamics device for Light: no circuit runs, the power-amp way.

From renders at real playing level (render_dyn.py <slug>-whole --low: the output plus the signals before and after
the gain cell, its control volts and the sidechain's sense pin), this fits
  input stage   pre = input gain (Input knob law) x high-pass(x)
  gain cell     post = cell(control) x pre, a monotone table over control volts
  sense         sense = sense gain (Ratio knob law) x peak(high-pass(post))
  layers        output = output gain (Output pot law) x SuperSimple layers(post), the layers fitted by fastfit on
                post -> output at the Output pot's default
and writes the sidechain profile (fit_dyn.py) with these under "whole".

  whole_dyn.py <slug> [--stages 4:40,12:40] [--top-end]   (--top-end: a fitted shelf and peak after the layers)
"""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import soundfile as sf
import torch

from fit_dyn import Biquad, rbj
from render_dyn import GRIDS

DATA = Path(os.environ.get("LIVEWDF_FIT_DATA", Path.home() / "Documents/livewdf-power-profile-data")) / "dynamics"
FASTFIT = Path(__file__).resolve().parents[1] / "fitter/fastfit.py"
PY = os.environ.get("AUTOLITE_PY", str(Path.home() / "development/rpi-pedal-buildroot/.venv/bin/python"))
SHIPPED = Path(__file__).resolve().parents[2] / "schematics/power-profiles"  # the fitted sidechains
RATE = 48000

# Per device: the knob that sets the input gain, the one that sets the sense gain (each with the fraction of its pot
# in the path), and the knobs the layers keep.
WHOLE = {
    # The Output pot only divides the preamp into the output amp: its law is the pot's own taper, re its default.
    "urei-1176ln-rev-d": dict(input=("Input", lambda p: (10 ** p - 1) / 9), sense=("Ratio", lambda p: p),
                              output=("Output", lambda p: (10 ** p - 1) / 9)),
    # The T4 cell: its two photoresistors (from the document) set the gain through their total conductance.
    "teletronix-la-2a": dict(input=None, sense=("Peak Reduction", lambda p: p),
                             output=("Gain", lambda p: (10 ** p - 1) / 9), photo=["T4F", "T4S"]),
    "urei-la-3a": dict(input=None, sense=("Peak Reduction", lambda p: p), output=("Gain", lambda p: (10 ** p - 1) / 9),
                       photo=["T4BF", "T4BS"]),
}


def photo_cells(slug, parts):
    """The document's photoresistor cells as DynamicsLight reads them."""
    from docgeom import LIGHT
    doc = json.loads((Path(__file__).resolve().parents[2] / "schematics" / LIGHT[slug]["file"]).read_text())
    cells = []
    for part in doc["components"]:
        if part["id"] in parts:
            v = part["values"]
            cells.append(dict(dark_ohms=v["darkOhms"], bright_ohms=v["brightOhms"], reference_volts=v["referenceVolts"],
                              gamma=v["gamma"], attack_seconds=v["attackSeconds"], release_seconds=v["releaseSeconds"]))
    return cells


def log_conductance(cells, c):
    """The cells' total conductance following the control volts, as the engine steps them, in log."""
    from fit_dyn import Smooth
    total = 0.
    cv = torch.from_numpy(c).view(1, -1)
    for cell in cells:
        dark = 1 / cell["dark_ohms"]
        target = dark + (1 / cell["bright_ohms"] - dark) * torch.clamp(cv / cell["reference_volts"], 0, 1) ** cell["gamma"]
        down = torch.tensor([-math.expm1(-1 / (RATE * cell["release_seconds"]))], dtype=torch.float64)
        up = torch.tensor([-math.expm1(-1 / (RATE * cell["attack_seconds"]))], dtype=torch.float64)
        total = total + Smooth.apply(target, down, up, torch.tensor([dark], dtype=torch.float64))
    return torch.log(total)[0].numpy()


def hf_correction(layers_json, post, target):
    """A high shelf and a peak that bring the layers' top end (2-23 kHz) back to the circuit's."""
    from scipy.optimize import minimize
    from scipy.signal import freqz, welch
    sys.path.insert(0, str(FASTFIT.parent))
    import fastfit as ff
    model = ff.Model(knobs=[])
    gain = ff.load_profile_json(model, str(layers_json))
    with torch.no_grad():
        y = (model(torch.from_numpy(post).float().view(1, -1), torch.zeros((1, 0)))[0] * gain).numpy()
    f, py = welch(y, RATE, nperseg=4096)
    _, pt = welch(target, RATE, nperseg=4096)
    sel = (f > 2000) & (f < 23000)
    want = 10 * np.log10(pt[sel] / py[sel])

    def rbj(kind, f0, g, q):
        A, w = 10 ** (g / 40), 2 * np.pi * f0 / RATE
        c, al = np.cos(w), np.sin(w) / (2 * q)
        if kind == "high_shelf":
            b = [A * ((A + 1) + (A - 1) * c + 2 * np.sqrt(A) * al), -2 * A * ((A - 1) + (A + 1) * c),
                 A * ((A + 1) + (A - 1) * c - 2 * np.sqrt(A) * al)]
            a = [(A + 1) - (A - 1) * c + 2 * np.sqrt(A) * al, 2 * ((A - 1) - (A + 1) * c), (A + 1) - (A - 1) * c - 2 * np.sqrt(A) * al]
        else:
            b, a = [1 + al * A, -2 * c, 1 - al * A], [1 + al / A, -2 * c, 1 - al / A]
        return np.array(b) / a[0], np.array(a) / a[0]

    kinds = ("high_shelf", "peak")

    def resp(p):
        return sum(20 * np.log10(np.abs(freqz(*rbj(k, *p[3 * i:3 * i + 3]), worN=f[sel], fs=RATE)[1]))
                   for i, k in enumerate(kinds))

    def cost(p):
        ok = 3000 < p[0] < 22000 and .3 < p[2] < 3 and 3000 < p[3] < 22000 and .3 < p[5] < 5
        return ((resp(p) - want) ** 2).mean() if ok else 1e9

    r = minimize(cost, [11000, 2, .7, 15000, 2, 1], method="Nelder-Mead", options=dict(maxiter=4000))
    print(f"top end {np.sqrt((want ** 2).mean()):.2f} -> {np.sqrt(r.fun):.2f} dB rms", flush=True)
    sections = []
    for i, k in enumerate(kinds):
        f0, g, q = r.x[3 * i:3 * i + 3]
        b, a = rbj(k, f0, g, q)
        sections.append(dict(type=k, freq_hz=float(f0), gain_db=float(g), q=float(q), b0=float(b[0]), b1=float(b[1]),
                             b2=float(b[2]), a1=float(a[1]), a2=float(a[2])))
    return sections


def law_fit(positions, gains, fraction):
    """The pot's own fraction times a correction for its loading, interpolated in dB between the measured
    positions, sampled at 17 positions."""
    seen = sorted({p: g for p, g in zip(positions, gains)}.items())
    ps = np.array([p for p, _ in seen])
    corr = np.array([math.log(g / max(fraction(p), 1e-4)) for p, g in seen])
    return [float(max(fraction(p / 16), 1e-4) * math.exp(np.interp(p / 16, ps, corr))) for p in range(17)], None


def block_gain(num, den, n=96):
    m = len(num) // n * n
    nb, db = num[:m].reshape(-1, n), den[:m].reshape(-1, n)
    energy = (db * db).sum(1)
    return (nb * db).sum(1) / np.maximum(energy, 1e-30), energy


def main():
    slug = sys.argv[1]
    spec = WHOLE[slug]
    root = DATA / f"{slug}-whole" / ("v3" if (DATA / f"{slug}-whole" / "v3" / "manifest.json").exists() else "low")
    manifest = json.loads((root / "manifest.json").read_text())
    x = sf.read(root / "input.wav", dtype="float64")[0]
    rows = [(r["tag"], r["knobs"]) for r in manifest["renders"]]
    load = lambda tag, probe: sf.read(root / f"{tag}__{probe}.wav", dtype="float64")[0]

    # Input stage: a high-pass fitted to the input transformer (a fixed 20 Hz one cost the 1176 its low end and
    # 20 samples of phase), then a per-row gain tied to the Input pot.
    from scipy.signal import lfilter
    t0 = rows[0][0]
    X, Pre = torch.from_numpy(x[:60 * RATE]).view(1, -1), torch.from_numpy(load(t0, "pre")[:60 * RATE]).view(1, -1)
    d0 = lambda v: torch.nn.Parameter(torch.tensor(float(v), dtype=torch.float64))
    in_f, in_q, in_g = d0(math.log(20.)), d0(math.log(.7)), d0(0.)
    opt = torch.optim.Adam([in_f, in_q, in_g], lr=.05)
    for _ in range(150):
        opt.zero_grad()
        y = Biquad.apply(X, rbj("highpass", torch.exp(in_f), torch.exp(in_q)).view(1, 5)) * torch.exp(in_g)
        loss = ((y - Pre) ** 2).mean() / Pre.var()
        loss.backward()
        opt.step()
    in_hz, in_qv = math.exp(float(in_f)), math.exp(float(in_q))
    c = rbj("highpass", torch.tensor(in_hz, dtype=torch.float64), torch.tensor(in_qv, dtype=torch.float64)).numpy()
    xh = lfilter(c[:3], np.concatenate([[1.], c[3:]]), x)
    print(f"input high-pass {in_hz:.1f} Hz q {in_qv:.2f}, relative error {float(loss.detach()):.4f}", flush=True)
    in_gain = {t: float(np.dot(load(t, "pre"), xh) / np.dot(xh, xh)) for t, _ in rows}
    if spec["input"]:
        name, fraction = spec["input"]
        input_law, _ = law_fit([k[name] for _, k in rows], [in_gain[t] for t, _ in rows], fraction)
    else:
        name, input_law = "", [float(np.median(list(in_gain.values())))]

    # Gain cell: per 2 ms block, post over pre against the block's control volts (or, for photoresistors, the log
    # of their total conductance), as a monotone table.
    cells = photo_cells(slug, spec["photo"]) if spec.get("photo") else []
    volts, gains = [], []
    for t, _ in rows:
        pre, post, c = load(t, "pre"), load(t, "post"), load(t, "control")
        g, energy = block_gain(post, pre)
        key = log_conductance(cells, c) if cells else c
        cb = key[:len(g) * 96].reshape(-1, 96).mean(1)
        keep = energy > energy.max() * 1e-6
        volts.append(cb[keep]), gains.append(g[keep])
    volts, gains = np.concatenate(volts), np.concatenate(gains)
    edges = np.linspace(np.quantile(volts, .001), np.quantile(volts, .999), 17)
    table_v, table_g = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = (volts >= lo) & (volts <= hi)
        if sel.sum() > 20:
            table_v.append(float(np.median(volts[sel]))), table_g.append(float(np.median(gains[sel])))
    order = np.argsort(table_v)
    table_v, table_g = list(np.array(table_v)[order]), list(np.array(table_g)[order])
    # The cell only attenuates further as the control rises past rest, so keep it monotone from its first value.
    direction = np.sign(table_g[-1] - table_g[0]) or 1
    table_g = list(np.maximum.accumulate(np.array(table_g) * direction) * direction)

    # Sense: post through a high-pass and a peak, times a gain tied to the Ratio pot, fitted on the sense pin.
    posts = torch.stack([torch.from_numpy(load(t, "post")) for t, _ in rows])
    senses = torch.stack([torch.from_numpy(load(t, "sense")) for t, _ in rows])
    name_s, fraction_s = spec["sense"]
    frac = torch.tensor([fraction_s(k[name_s]) for _, k in rows], dtype=torch.float64)
    d = lambda v: torch.nn.Parameter(torch.tensor(float(v), dtype=torch.float64))
    hp_f, hp_q, pk_f, pk_q, pk_g, ga, gb = d(math.log(30)), d(math.log(.707)), d(math.log(1000)), d(math.log(.7)), \
        d(0.), d(0.), d(0.)
    opt = torch.optim.Adam([hp_f, hp_q, pk_f, pk_q, pk_g, gb], lr=.05)
    crop = slice(0, min(posts.shape[1], 30 * RATE))
    for step in range(80):
        opt.zero_grad()
        B = len(rows)
        y = Biquad.apply(posts[:, crop], rbj("highpass", torch.exp(hp_f), torch.exp(hp_q)).expand(B, 5))
        y = Biquad.apply(y, rbj("peak", torch.exp(pk_f), torch.exp(pk_q), pk_g).expand(B, 5))
        y = y * (torch.exp(gb) * frac).unsqueeze(-1)  # a pot divides the sense: no gain at its zero end
        loss = ((y - senses[:, crop]) ** 2).mean() / senses[:, crop].var()
        loss.backward()
        opt.step()
    sense_law = [float(max(math.exp(gb) * fraction_s(p / 16), 1e-6)) for p in range(17)]
    print(f"sense fit relative error {float(loss):.4f}", flush=True)

    # Layers: fastfit on post -> output at the Output pot's default; the pot itself is the output law below.
    sweep = DATA / f"{slug}-whole" / "sweep"
    out_name, out_fraction = spec["output"]
    default = rows[0][1][out_name]
    sweep.mkdir(parents=True, exist_ok=True)
    held = manifest["renders"][-1]["tag"]
    for t, k in rows:
        if abs(k[out_name] - default) > 1e-6:
            continue
        d_ = sweep / t
        d_.mkdir(exist_ok=True)
        sf.write(d_ / "train-input.wav", load(t, "post").astype(np.float32), RATE, subtype="FLOAT")
        sf.write(d_ / "train-target.wav", sf.read(root / f"{t}.wav", dtype="float32")[0], RATE, subtype="FLOAT")
        (d_ / "manifest.json").write_text(json.dumps(dict(role="held" if t == held else "train", controls={})))
    (sweep / "controls.json").write_text("[]")
    output_law = [out_fraction(p / 16) / out_fraction(default) for p in range(17)]
    layers_json = DATA / f"{slug}-whole" / "layers.json"
    stages = sys.argv[sys.argv.index("--stages") + 1] if "--stages" in sys.argv else "4:40,12:40"
    subprocess.run([PY, str(FASTFIT), "fit", "--sweep", str(sweep), "--json-out", str(layers_json), "--stages", stages],
                   check=True)

    layers = json.loads(layers_json.read_text())
    t0 = next(t for t, k in rows if abs(k[out_name] - default) < 1e-6)
    if "--top-end" in sys.argv:  # only when a measurement shows the layers' top end off
        shelf = json.loads(json.dumps(next(l for l in layers["layers"] if l["layer_mode"] == "biquad")))
        shelf.update(biquad_sections=hf_correction(layers_json, load(t0, "post"), sf.read(root / f"{t0}.wav")[0]),
                     output_gain=1.0, input_gain=1.0)
        layers["layers"].append(shelf)
        layers["layer_pattern"].append("biquad")
        layers["num_layers"] += 1
    profile = json.loads((SHIPPED / f"{slug}.json").read_text())
    profile["whole"] = dict(
        input_highpass=dict(hz=in_hz, q=in_qv), input_gain=dict(knob=name, values=input_law),
        cell=dict(photo=cells, log_conductance=table_v, gain=table_g) if cells else dict(control_volts=table_v, gain=table_g),
        sense_highpass=dict(hz=math.exp(float(hp_f)), q=math.exp(float(hp_q))),
        sense_peak=dict(hz=math.exp(float(pk_f)), q=math.exp(float(pk_q)), gain_db=float(pk_g)),
        sense_gain=dict(knob=name_s, values=sense_law), output_gain=dict(knob=out_name, values=output_law),
        layers=layers)
    out = DATA / f"{slug}-whole" / "light-profile.json"
    out.write_text(json.dumps(profile, indent=1) + "\n")
    print("input law", [round(v, 4) for v in input_law[::4]], "cell", list(zip(np.round(table_v, 3), np.round(table_g, 3))))
    print("wrote", out)


if __name__ == "__main__":
    main()
