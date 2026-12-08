#!/usr/bin/env python3
"""Fit the Light sidechain of a dynamics device against the exact circuit's cut signals.

The Light document keeps the audio path and the gain element exact and drops the heavy sidechain; a rail on the
gain element's control pin takes the fitted sidechain's output each sample, fed by the sense pin's voltage one
sample earlier. The sidechain: high-pass and peak biquads, gain into a tanh clip, a full-wave rectifier with a
soft diode drop, a leaky peak detector (a capacitor charged through a diode and always drained; the times follow
the knobs whose circuit was removed, through the
pot's own taper), then a monotone piecewise-linear map to control volts.

The loss is on what the gain element sees: control volts, or for photoresistors the simulated cell conductances.
Scored through the gain element's law h (circuit gain reduction against that quantity, fitted on the full
renders), so the reported dB is an open-loop estimate of the Light gain-reduction error.

  fit_dyn.py <slug> [--iters 400] [--held TAG] [--v3] [--init profile.json] [--crop seconds]
      -> dynamics/<slug>/light-profile[-v3].json + metrics
"""
import ctypes
import os
import json
import math
import sys
from pathlib import Path

import numpy as np
import soundfile as sf
import torch

from devices import DEV
import cfg  # noqa: F401

RATE = 48000
DATA = Path(os.environ.get("LIVEWDF_FIT_DATA", Path.home() / "Documents/livewdf-power-profile-data")) / "dynamics"
K = ctypes.CDLL(str(Path(__file__).with_name("dynkern.so")))
P = ctypes.POINTER(ctypes.c_double)
ptr = lambda a: a.data_ptr() and ctypes.cast(a.data_ptr(), P)
KNOTS = [0., .02, .05, .1, .2, .4, .8, 1.6, 3.2, 6.4]


def taper(kind, pos, mid=0.0):
    p = min(max(pos, 0.), 1.)
    if kind == "Linear":
        return p
    if mid > 0:
        if p <= 0 or p >= 1:
            return p
        odds = (p / (1 - p)) ** 1.78
        return mid * odds / (1 - mid + mid * odds)
    return (10 ** p - 1) / 9


# Knobs whose circuit the Light document removes: which detector time they set and the fraction of the pot's
# track in the timing path at a position (pot high-to-wiper half, or the rheostat's wiper-to-end half).
# Each law (attack and release seconds, sidechain gain) is a fixed part plus, when a knob whose circuit the Light
# document removes sets it, a span times the fraction of that pot's track in the path: value = e^a + e^b * fraction.
# Starting points come from the removed circuit's own resistors and capacitors.
DEVICES = {
    "teletronix-la-2a": dict(law="photo", quiescent=0.0, clip=40., diode=.6, knobs={},
                             init=dict(attack=[2e-5], release=[1e-3], gain=[18.]),
                             cells=[dict(bright=820., attack=.01, release=.085), dict(bright=1800., attack=.42, release=2.4)],
                             dark=1e7, reference=1., gamma=1.75),
    "urei-la-3a": dict(law="photo", quiescent=0.0, clip=40., diode=.6,
                       knobs={"HF Emphasis": ("peak_gain", lambda p: p)}, init=dict(attack=[2e-5], release=[1e-3],
                                                                                gain=[18.], peak_gain=[.5, 2.]),
                       cells=[dict(bright=1300., attack=.004, release=.085), dict(bright=2700., attack=.32, release=2.)],
                       dark=1e7, reference=1.2, gamma=1.65),
    "boss-cs-3-compression-sustainer-august-1986": dict(
        law="blackmer", reference=4.5, quiescent=4.6629020, clip=4., diode=.6, polarity=-1, slope=.02,
        knobs={"Attack": ("release", lambda p: taper("Log", 1 - p, .15)), "Sustain": ("quiescent", lambda p: p)},
        init=dict(attack=[2e-3], release=[.1, 1.2], gain=[4.], quiescent=[4.5355, .224])),
    "urei-1176ln-rev-d": dict(law="volts", quiescent=-1.4594588, clip=20., diode=.6,
                              knobs={"Attack": ("attack", lambda p: 1 - taper("Log", p)), "Release": ("release", lambda p: 1 - p)},
                              init=dict(attack=[1e-4, 5.5e-3], release=[.048, 1.1], gain=[10.])),
    "boss-ns-2-noise-suppressor": dict(law="vca", reference=4.5, full_gain_volts=1., quiescent=4.266676, clip=4., diode=.6,
                                       knobs={"Decay": ("release", lambda p: taper("Log", p, .15)),
                                              "Threshold": ("gain", lambda p: taper("Log", 1 - p, .15))},
                                       init=dict(attack=[1e-3], release=[.022, 1.175], gain=[11., 4545.])),
}


class Smooth(torch.autograd.Function):
    @staticmethod
    def forward(ctx, t, down, up, g0):
        t = t.contiguous()
        g = torch.empty_like(t)
        B, N = t.shape
        K.smooth_fwd(ptr(t), ptr(g), ptr(down.contiguous()), ptr(up.contiguous()), ptr(g0.contiguous()), B, N)
        ctx.save_for_backward(t, g, down, up, g0)
        return g

    @staticmethod
    def backward(ctx, lam):
        t, g, down, up, g0 = ctx.saved_tensors
        lam = lam.contiguous()
        dt, dd, du = torch.empty_like(t), torch.empty_like(down), torch.empty_like(up)
        B, N = t.shape
        K.smooth_bwd(ptr(t), ptr(g), ptr(down.contiguous()), ptr(up.contiguous()), ptr(g0.contiguous()), ptr(lam),
                     ptr(dt), ptr(dd), ptr(du), B, N)
        return dt, dd, du, None


class Leak(torch.autograd.Function):
    @staticmethod
    def forward(ctx, r, down, up):
        r = r.contiguous()
        s = torch.empty_like(r)
        K.leak_fwd(ptr(r), ptr(s), ptr(down.contiguous()), ptr(up.contiguous()), *r.shape)
        ctx.save_for_backward(r, s, down, up)
        return s

    @staticmethod
    def backward(ctx, lam):
        r, s, down, up = ctx.saved_tensors
        dr, dd, du = torch.empty_like(r), torch.empty_like(down), torch.empty_like(up)
        K.leak_bwd(ptr(r), ptr(s), ptr(down.contiguous()), ptr(up.contiguous()), ptr(lam.contiguous()), ptr(dr),
                   ptr(dd), ptr(du), *r.shape)
        return dr, dd, du


class Biquad(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, c):
        x, c = x.contiguous(), c.contiguous()
        y = torch.empty_like(x)
        K.biquad_fwd(ptr(x), ptr(y), ptr(c), *x.shape)
        ctx.save_for_backward(x, y, c)
        return y

    @staticmethod
    def backward(ctx, lam):
        x, y, c = ctx.saved_tensors
        dx, dc = torch.empty_like(x), torch.empty_like(c)
        K.biquad_bwd(ptr(x), ptr(y), ptr(c), ptr(lam.contiguous()), ptr(dx), ptr(dc), *x.shape)
        return dx, dc


def rbj(kind, f, q, gain_db=None, rate=RATE):
    w = 2 * math.pi * f / rate
    cw, alpha = torch.cos(w), torch.sin(w) / (2 * q)
    if kind == "highpass":
        b = [(1 + cw) / 2, -(1 + cw), (1 + cw) / 2]
        a = [1 + alpha, -2 * cw, 1 - alpha]
    else:
        A = 10 ** (gain_db / 40)
        b = [1 + alpha * A, -2 * cw, 1 - alpha * A]
        a = [1 + alpha / A, -2 * cw, 1 - alpha / A]
    return torch.stack([b[0] / a[0], b[1] / a[0], b[2] / a[0], a[1] / a[0], a[2] / a[0]])


class Sidechain(torch.nn.Module):
    def __init__(self, dev):
        super().__init__()
        d = lambda v: torch.nn.Parameter(torch.tensor(float(v), dtype=torch.float64))
        self.hp_f, self.hp_q = d(math.log(30.)), d(math.log(.707))
        self.pk_f, self.pk_q = d(math.log(1000.)), d(math.log(.7))
        self.clip, self.diode = d(math.log(dev["clip"])), d(dev["diode"])
        self.c0 = d(dev["quiescent"])
        self.slopes = torch.nn.Parameter(torch.full((len(KNOTS),), math.log(math.expm1(dev.get("slope", .46))),
                                                    dtype=torch.float64))
        self.laws = torch.nn.ParameterDict({law: torch.nn.Parameter(torch.tensor([math.log(v) for v in init],
                                                                                 dtype=torch.float64))
                                            for law, init in {"peak_gain": [1.], **dev["init"]}.items()})
        self.dev = dev

    def law(self, which, knobs):
        """Per row: e^a, plus e^b times the setting knob's track fraction."""
        p = self.laws[which]
        tapered = [(k, f) for k, (w, f) in self.dev["knobs"].items() if w == which]
        if not tapered:
            return torch.exp(p[0]).expand(len(knobs))
        name, fraction = tapered[0]
        frac = torch.tensor([fraction(k[name]) for k in knobs], dtype=torch.float64)
        return torch.exp(p[0]) + torch.exp(p[1]) * frac

    def forward(self, u, knobs):
        B = u.shape[0]
        hp = rbj("highpass", torch.exp(self.hp_f), torch.exp(self.hp_q)).expand(B, 5)
        pk = torch.stack([rbj("peak", torch.exp(self.pk_f), torch.exp(self.pk_q), 20 * torch.log10(g))
                          for g in self.law("peak_gain", knobs)])
        x = Biquad.apply(Biquad.apply(u, hp), pk)
        clip = torch.exp(self.clip)
        v = clip * torch.tanh(self.law("gain", knobs).unsqueeze(-1) * x / clip)
        r = torch.nn.functional.softplus(torch.sqrt(v * v + 1e-8) - self.diode.clamp(min=0.), beta=20.)
        down = -torch.expm1(-1 / (RATE * self.law("release", knobs)))
        up = -torch.expm1(-1 / (RATE * self.law("attack", knobs)))
        s = Leak.apply(r, down, up)
        slopes = self.dev.get("polarity", 1) * torch.nn.functional.softplus(self.slopes)
        c0 = self.law("quiescent", knobs).unsqueeze(-1) if "quiescent" in self.laws else self.c0
        c = c0 + torch.zeros_like(s)
        for j, knot in enumerate(KNOTS):
            width = KNOTS[j + 1] - knot if j + 1 < len(KNOTS) else math.inf
            c = c + slopes[j] * torch.clamp(s - knot, min=0, max=width)
        return c

    def export(self):
        f = lambda t: float(t.detach())
        out = dict(highpass=dict(hz=math.exp(f(self.hp_f)), q=math.exp(f(self.hp_q))),
                   peak=dict(hz=math.exp(f(self.pk_f)), q=math.exp(f(self.pk_q))),
                   clip_volts=math.exp(f(self.clip)), diode_volts=max(f(self.diode), 0.),
                   diode_sharpness=20.0, quiescent_volts=f(self.c0), knots=KNOTS,
                   slopes=[float(x) for x in self.dev.get("polarity", 1) * torch.nn.functional.softplus(self.slopes).detach()])
        for which in [law for law in ("attack", "release", "gain", "peak_gain", "quiescent") if law in self.laws]:
            tapered = [k for k, (w, _) in self.dev["knobs"].items() if w == which]
            grid = [{tapered[0]: p / 16} for p in range(17)] if tapered else [{}]
            out[which] = dict(knob=tapered[0] if tapered else "", values=[float(v) for v in self.law(which, grid).detach()])
        return out


def warm_start(model, profile):
    """Start from a fitted profile (fit_dyn.py's own export), so a refit on new renders needs few steps."""
    with torch.no_grad():
        model.hp_f.fill_(math.log(profile["highpass"]["hz"])), model.hp_q.fill_(math.log(profile["highpass"]["q"]))
        model.pk_f.fill_(math.log(profile["peak"]["hz"])), model.pk_q.fill_(math.log(profile["peak"]["q"]))
        model.clip.fill_(math.log(profile["clip_volts"])), model.diode.fill_(profile["diode_volts"])
        model.c0.fill_(profile["quiescent_volts"])
        slopes = torch.tensor([abs(v) for v in profile["slopes"]], dtype=torch.float64).clamp(min=1e-6)
        model.slopes.copy_(torch.log(torch.expm1(slopes)))
        for law, param in model.laws.items():
            values = profile[law]["values"] if law in profile else [math.exp(float(param[0]))]
            tapered = [(k, f) for k, (w, f) in model.dev["knobs"].items() if w == law]
            if len(param) == 1 or not tapered:
                param[0] = math.log(max(values[0], 1e-9))
                continue
            frac = np.array([tapered[0][1](p / (len(values) - 1)) for p in range(len(values))])
            A = np.stack([np.ones(len(values)), frac], 1)
            a, b = np.linalg.lstsq(A, np.array(values), rcond=None)[0]
            param[0], param[1] = math.log(max(a, 1e-9)), math.log(max(b, 1e-9))


def gain_quantity(dev, c):
    """What the gain element responds to: control volts, or log total conductance of the photoresistor cells."""
    if dev["law"] == "volts":
        return c
    if dev["law"] == "vca":
        # Linear VCA: gain is the control over its full-gain volts, in dB, floored where a closed gate stops mattering.
        w = .002
        return torch.clamp(20 * torch.log10(torch.nn.functional.softplus((c - dev["reference"]) / w) * w
                                            / dev["full_gain_volts"] + 1e-5), min=-60.)
    if dev["law"] == "blackmer":
        # Unclamped while fitting: the engine's -110..40 dB clamp would zero the gradient of a far-off start.
        return (c - dev["reference"]) / .0061
    B = c.shape[0]
    light = torch.clamp(c / dev["reference"], 0., 1.) ** dev["gamma"]
    dark = 1 / dev["dark"]
    total = 0.
    for cell in dev["cells"]:
        target = dark + (1 / cell["bright"] - dark) * light
        down = torch.full((B,), -math.expm1(-1 / (RATE * cell["release"])), dtype=torch.float64)
        up = torch.full((B,), -math.expm1(-1 / (RATE * cell["attack"])), dtype=torch.float64)
        total = total + Smooth.apply(target, down, up, torch.full((B,), dark, dtype=torch.float64))
    return torch.log(total)


def frames(x, n=480):
    m = x.shape[-1] // n * n
    return x[..., :m].reshape(*x.shape[:-1], -1, n)


def main():
    slug = sys.argv[1]
    iters = int(sys.argv[sys.argv.index("--iters") + 1]) if "--iters" in sys.argv else 400
    held = sys.argv[sys.argv.index("--held") + 1] if "--held" in sys.argv else None
    dev = DEV[slug]["fit"]
    LIGHT = {slug: dict(removed=DEV[slug]["removed"], sense=DEV[slug]["sense"], control=DEV[slug]["control"])}
    root = DATA / slug
    roots = [root / "v3p"]
    manifest = json.loads((roots[0] / "manifest.json").read_text())
    rows = []
    for r in roots:
        by_tag = {x["tag"]: x["knobs"] for x in json.loads((r / "manifest.json").read_text())["renders"]}
        rows += [(r, t, by_tag[t]) for t in sorted(by_tag)
                 if (r / f"{t}__sense.wav").exists() and (r / f"{t}__control.wav").exists()]
    tags = [f"{r.name}/{t}" for r, t, _ in rows]
    held = held or rows[-1][1]
    load = lambda r, name: torch.from_numpy(sf.read(r / name, dtype="float64")[0])
    u = torch.stack([torch.cat([torch.zeros(1, dtype=torch.float64), load(r, f"{t}__sense.wav")[:-1]]) for r, t, _ in rows])
    c = torch.stack([load(r, f"{t}__control.wav") for r, t, _ in rows])
    knobs = [k for _, _, k in rows]
    train = [i for i, (_, t, _) in enumerate(rows) if t != held]
    model = Sidechain(dev)
    if "--fix-c0" in sys.argv:
        # The control's resting volts as measured: a free c0 drifts outside the control's range on gates.
        model.c0.requires_grad_(False)
    if "--fix-clip" in sys.argv:
        # A clip the training signal never needed caps the gain reduction when the unit is driven hotter.
        model.clip.data.fill_(math.log(float(sys.argv[sys.argv.index("--fix-clip") + 1])))
        model.clip.requires_grad_(False)
    if "--fix-diode" in sys.argv:
        # A drop that drifts above the sense swing leaves the soft diode flat, so deep compression gets no gradient.
        model.diode.data.fill_(float(sys.argv[sys.argv.index("--fix-diode") + 1]))
        model.diode.requires_grad_(False)
    if "--init" in sys.argv:
        warm_start(model, json.loads(Path(sys.argv[sys.argv.index("--init") + 1]).read_text()))
    with torch.no_grad():
        z = gain_quantity(dev, c)
    zscale = z[train].std()
    lr = float(sys.argv[sys.argv.index("--lr") + 1]) if "--lr" in sys.argv else .05
    opt = torch.optim.Adam(model.parameters(), lr=lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, iters)
    # Train on the takes and bursts; the steps, plucks and noise after them only score.
    crop = next((s["start"] for s in manifest["segments"] if s["label"] == "steps"), u.shape[1])
    if "--crop" in sys.argv:
        crop = min(crop, int(float(sys.argv[sys.argv.index("--crop") + 1]) * RATE))
    # Windows: each step every training row on one random stretch of the capture (warm-up excluded from the loss),
    # so a step costs seconds instead of the whole capture.
    window = int(float(sys.argv[sys.argv.index("--window") + 1]) * RATE) if "--window" in sys.argv else 0
    warm = int(2 * RATE)
    gen = torch.Generator().manual_seed(3)
    for step in range(iters):
        opt.zero_grad()
        loss = 0.
        if window:
            starts = torch.randint(0, crop - window - warm, (len(train),), generator=gen)
            ui = torch.stack([u[i, s:s + warm + window] for i, s in zip(train, starts.tolist())])
            zi = torch.stack([z[i, s + warm:s + warm + window] for i, s in zip(train, starts.tolist())])
            cm = model(ui, [knobs[i] for i in train])[:, warm:]
            share = ((gain_quantity(dev, cm) - zi) ** 2).mean() / zscale ** 2
            share.backward()
            loss = float(share.detach())
        else:
            # Two rows at a time, gradients summed: a whole batch of full-length renders needs tens of GB.
            for part in [train[i:i + 2] for i in range(0, len(train), 2)]:
                cm = model(u[part, :crop], [knobs[i] for i in part])
                share = ((gain_quantity(dev, cm) - z[part, :crop]) ** 2).mean() / zscale ** 2 * len(part) / len(train)
                share.backward()
                loss += float(share.detach())
        opt.step()
        sched.step()
        if step % 25 == 0 or step == iters - 1:
            print(f"{step:4d} loss {loss:.5f}", flush=True)

    with torch.no_grad():
        cm = torch.cat([model(u[i:i + 1], knobs[i:i + 1]) for i in range(len(rows))])
        zm = torch.cat([gain_quantity(dev, cm[i:i + 1]) for i in range(len(rows))])
    def program(r):
        x = torch.from_numpy(sf.read(r / "input.wav", dtype="float64")[0])
        env = frames(x).pow(2).mean(-1).sqrt()
        prog = torch.zeros(len(env), dtype=torch.bool)
        for s in json.loads((r / "manifest.json").read_text())["segments"]:
            if s["label"] == "program":
                prog[s["start"] // 480:(s["start"] + s["length"]) // 480] = True
        return env, env > env.max() * 10 ** (-40 / 20), prog
    inputs = {r: program(r) for r in roots}
    zf, zmf = frames(z).mean(-1), frames(zm).mean(-1)
    report = dict(device=manifest["device"], held=held, settings={})
    grs, zs, actives = [], [], []
    for i, (r, t, _) in enumerate(rows):
        env_in, active, _ = inputs[r]
        if not (r / f"{t}.wav").exists():
            continue
        gr = 20 * torch.log10(frames(load(r, f"{t}.wav")).pow(2).mean(-1).sqrt() / env_in)
        grs.append(gr[active] - gr[active].max())
        zs.append(zf[i][active])
        actives.append(active)
    # The gain element's law: circuit gain reduction (re the loudest frame) against the frame's gain quantity.
    zall, gall = torch.cat(zs), torch.cat(grs)
    edges = torch.quantile(zall, torch.linspace(0, 1, 41, dtype=torch.float64))
    centers, values = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = (zall >= lo) & (zall <= hi)
        if sel.any():
            centers.append(float(zall[sel].median())), values.append(float(gall[sel].median()))
    h = lambda q: torch.from_numpy(np.interp(q.numpy(), centers, values))
    for i, (r, t, k) in enumerate(rows):
        _, active, prog = inputs[r]
        sel = active & prog
        err = (h(zmf[i][sel]) - h(zf[i][sel])).abs()
        cerr = (cm[i] - c[i]).abs()
        report["settings"][tags[i]] = dict(
            role="held" if t == held else "train", knobs=k,
            gr_err_db=dict(median=float(err.median()), p95=float(torch.quantile(err, .95)), mean=float(err.mean())),
            level_err_db=float((h(zmf[i][sel]) - h(zf[i][sel])).mean()),
            control_rms_volts=float(cerr.pow(2).mean().sqrt()), control_swing_volts=float(c[i].max() - c[i].min()),
            max_step_volts=dict(light=float((cm[i][1:] - cm[i][:-1]).abs().max()),
                                circuit=float((c[i][1:] - c[i][:-1]).abs().max())))
    # How well h itself explains the circuit's own gain reduction, the floor under the estimate above.
    hfloor = [float((h(z) - g).abs().median()) for z, g in zip(zs, grs)]
    report["law_floor_median_db"] = hfloor
    spec = model.export()
    profile = dict(format="livewdf-dynamics-light", version=1, device=manifest["device"], sample_rate=RATE,
                   removed=LIGHT[slug]["removed"], sense=dict(part=LIGHT[slug]["sense"][0], pin=LIGHT[slug]["sense"][1]),
                   control=dict(part=LIGHT[slug]["control"][0], pin=LIGHT[slug]["control"][1]), **spec)
    suffix = "-v3p"
    (root / f"light-profile{suffix}.json").write_text(json.dumps(profile, indent=1) + "\n")
    (root / f"light-metrics{suffix}.json").write_text(json.dumps(report, indent=1) + "\n")
    for t, r in report["settings"].items():
        print(f"{t:60s} {r['role']:5s} GR err med {r['gr_err_db']['median']:.2f} p95 {r['gr_err_db']['p95']:.2f} "
              f"level {r['level_err_db']:+.2f} dB  control rms {r['control_rms_volts']:.4f}/{r['control_swing_volts']:.3f} V")
    print("law floor (median dB):", [round(v, 2) for v in hfloor])


if __name__ == "__main__":
    main()
