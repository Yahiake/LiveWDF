#!/usr/bin/env python3
"""Check Lite training pools against POOL-SPEC.md: prints ok, or FAIL and the broken rule and exits 1.
  verify_pool.py <pool dir>..."""
import json, os, sys
import numpy as np
from gen_pool import BOOST_DB, LEVEL_LOW, PIECE, gain, signal


def changed(i, p, s):
    if not p.any():
        return f"input piece {i} is blanked to zeros where the signal file is not (rule 2)"
    g = abs(float(p @ s)) / max(float(s @ s), 1e-30)
    return f"input piece {i} is not the signal file's samples: {20 * np.log10(g + 1e-30):+.1f} dB vs the file (rule 2)"


def locate(p, sig):
    """Start in sig where p matches best (normalised cross-correlation), for pools without starts.npy."""
    m = 1 << (len(sig) + len(p)).bit_length()
    c = np.fft.irfft(np.fft.rfft(sig, m) * np.conj(np.fft.rfft(p, m)), m)[:len(sig) - len(p) + 1]
    e = np.concatenate([[0], np.cumsum(sig.astype(np.float64) ** 2)])
    e = e[len(p):] - e[:-len(p)]
    return int(np.argmax(np.abs(c) / np.sqrt(e + 1e-6 * e.max())))


def knob_problem(d, n, di):
    ctl, ps = [], []
    for f in ("",) if di else ("", "pre_"):
        c, p = json.load(open(f"{d}/{f}controls.json")), np.load(f"{d}/{f}positions.npy")
        if p.shape != (n, len(c)):
            return f"{f}positions.npy is {p.shape}, not one row per piece and one column per control {(n, len(c))} (rule 7)"
        ctl += c; ps.append(p)
    p = np.concatenate(ps, 1)
    p[:, [j for j, c in enumerate(ctl) if c.get("switch") and p[:, j].min() == p[:, j].max()]] = 0  # a held multi-throw switch holds its throw index (rules 10, 16)
    if not np.isfinite(p).all() or p.min(initial=0) < 0 or p.max(initial=1) > 1:
        return "positions outside 0..1 (rule 8)"
    level = [j for j, c in enumerate(ctl) if c.get("level")]
    if (p[:, level] < 0.001).any() or ((p[:, level] < LEVEL_LOW[1]).sum(1) > 1).any():
        return "a level knob below 0.001, or more than one level knob low in a piece (rule 9)"
    for j, c in enumerate(ctl):
        lo, hi = p[:, j].min(), p[:, j].max()
        if c.get("switch"):
            if lo != hi:
                return f"switch {c['name']} moves (rule 10)"
        elif lo > 0.05 or hi < 0.95:
            return f"knob {c['name']} only spans {lo:.3f}..{hi:.3f}, not both ends (rule 8)"


def problem(d):
    for f in ("input.f32", "target.f32", "positions.npy", "controls.json"):
        if not os.path.exists(f"{d}/{f}"):
            return f"{f} missing (rule 16)"
    x, y = np.fromfile(f"{d}/input.f32", "<f4"), np.fromfile(f"{d}/target.f32", "<f4")
    n = len(x) // PIECE
    if n == 0 or len(x) != n * PIECE:
        return f"input.f32 is not whole pieces of {PIECE} samples (rule 4)"
    sig = signal()
    starts = np.load(f"{d}/starts.npy") if os.path.exists(f"{d}/starts.npy") else None
    di = not os.path.exists(f"{d}/pre_positions.npy")  # a power pool's input is the preamp output, not the signal
    X = x.reshape(n, PIECE)
    if di and starts is None:  # older pools: name what was done to the signal before failing on the missing starts
        i, j = divmod(int(np.argmax(np.abs(x))), PIECE)
        p = X[i, j // 4096 * 4096:][:4096]  # older pools also cut shorter pieces: the loudest aligned 4096 are one stretch of the file
        s = sig[(k := locate(p, sig)):k + len(p)]
        if not np.array_equal(p, s):
            return changed(i, p, s)
    if starts is None:
        return "starts.npy missing (rule 5)"
    if starts.shape != (n,) or starts.min() < 0 or starts.max() > len(sig) - PIECE:
        return f"starts.npy is not one start inside the signal file per piece (rule 5)"
    if (starts % PIECE == 0).all():
        return f"every piece starts on a grid of {PIECE} samples (rule 5)"
    amp = open(f"{d}/README.txt").read().startswith(("preamp", "power")) if os.path.exists(f"{d}/README.txt") else None
    db = np.load(f"{d}/boost.npy") if os.path.exists(f"{d}/boost.npy") else np.zeros(n)
    if amp and not os.path.exists(f"{d}/boost.npy") or amp is False and db.any():
        return "boost.npy missing in an amp pool, or a gain in a device pool (rule 2)"
    if db.shape != (n,) or ((db != 0) & ((db < BOOST_DB[0]) | (db > BOOST_DB[1]))).any():
        return f"boost.npy is not one gain per piece, 0 or {BOOST_DB[0]}..{BOOST_DB[1]} dB (rule 2)"
    if di:
        bad = next((i for i, s in enumerate(starts) if not np.array_equal(X[i], sig[s:s + PIECE] * gain(db[i]))), None)
        if bad is not None:
            return changed(bad, X[bad], sig[starts[bad]:starts[bad] + PIECE] * gain(db[bad]))
    elif not x.any():
        return "input.f32 is all zeros (rule 15)"
    if len(y) != len(x) or not np.isfinite(y).all() or not y.any():
        return "target.f32 is not the input's length, not finite or all zeros (rule 16)"
    return knob_problem(d, n, di)


if __name__ == "__main__":
    failed = False
    for d in sys.argv[1:]:
        p = problem(d)
        ctl = [c for f in ("controls.json", "pre_controls.json") if os.path.exists(f"{d}/{f}") for c in json.load(open(f"{d}/{f}"))]
        print(f"FAIL {d}: {p}" if p else f"ok {d}" + ("" if any("level" in c for c in ctl) else " (level knobs not flagged: rule 9 not checked)"))
        failed |= bool(p)
    sys.exit(failed)
