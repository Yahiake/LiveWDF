"""The four refitted dynamics Lites: the shipped profiles' cut (removed, sense, control) and fit_dyn.py's DEVICES laws;
resting volts, polarity and map slope from this capture's drawn-knob control probe (quiescent.json), as auto() did."""
import json as _json, pathlib as _p
from devices import add
from fit_laws import taper

_qf = _p.Path(__file__).with_name("quiescent.json")
QUIESCENT = _json.loads(_qf.read_text()) if _qf.exists() else {}
PROF = _p.Path("/home/jopdorp/development/LiveWDF-wt-profiles-dyn2/schematics/power-profiles")


def shipped(slug, file, base_q, **fit):
    p = _json.loads((PROF / f"{slug}.json").read_text())
    q, pol, lo, hi = QUIESCENT.get(slug) or [base_q, 1., 0., 1.]
    fit.setdefault("slope", max(.46, (hi - lo) / 3.))
    fit.setdefault("polarity", pol)
    knobs = fit.pop("knobs", {})
    add(slug, file, p["removed"], (p["control"]["part"], p["control"]["pin"]), (p["sense"]["part"], p["sense"]["pin"]), q, knobs, **fit)


shipped("teletronix-la-2a", "Teletronix-LA-2A.livewdf", 0.0, law="photo", clip=40., diode=.6,
        init=dict(attack=[2e-5], release=[1e-3], gain=[18.]),
        cells=[dict(bright=820., attack=.01, release=.085), dict(bright=1800., attack=.42, release=2.4)],
        dark=1e7, reference=1., gamma=1.75)
shipped("urei-la-3a", "UREI-LA-3A.livewdf", 0.0, law="photo", clip=40., diode=.6,
        knobs={"HF Emphasis": ("peak_gain", lambda p: p)},
        init=dict(attack=[2e-5], release=[1e-3], gain=[18.], peak_gain=[.5, 2.]),
        cells=[dict(bright=1300., attack=.004, release=.085), dict(bright=2700., attack=.32, release=2.)],
        dark=1e7, reference=1.2, gamma=1.65)
shipped("urei-1176ln-rev-d", "UREI-1176LN-Rev-D.livewdf", -1.4594588, law="volts", clip=20., diode=.6,
        knobs={"Attack": ("attack", lambda p: 1 - taper("Log", p)), "Release": ("release", lambda p: 1 - p)},
        init=dict(attack=[1e-4, 5.5e-3], release=[.048, 1.1], gain=[10.]))
shipped("boss-ns-2-noise-suppressor", "Boss NS-2 Noise Suppressor.livewdf", 4.266676, law="vca", reference=4.5,
        full_gain_volts=1., clip=4., diode=.6,
        knobs={"Decay": ("release", lambda p: taper("Log", p, .15)), "Threshold": ("gain", lambda p: taper("Log", 1 - p, .15))},
        init=dict(attack=[1e-3], release=[.022, 1.175], gain=[11., 4545.]))
