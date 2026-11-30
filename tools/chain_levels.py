#!/usr/bin/env python3
"""Play a chain in the Rig and as chained single LiveWDF plugins, and print the level at every device output.

The single plugins are the reference: the first takes the DI at its own input calibration, the next ones take the
previous one's volts, the amp ends level matched. A pedal after the amp or in its loop gets the amp's level-matched
output at pedal level and hands it back by the exact inverse, as the Rig promises. Needs LiveWDF_PluginBench built
from the Rig (--rig) and from the single plugin's main branch (--reference); 1x Accurate.
"""
import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import soundfile

ROOT = Path(__file__).resolve().parents[1]
CHAIN_VOLTS = 1228.292224157363 / 89.01946956877224
PEDAL_VOLTS = 0.3162 * 1.4142 * 7.943
CABINET = "air-deluxe-p12q-sm57"
AMP, CAB = 4, 7
SLOTS = {"comp": 0, "drive": 1, "gate": 3, "mod": 5, "eq": 6}
PEDALS = ROOT / "schematics/pedals_fx"
AMPS = ROOT / "schematics/amps"
# Each chain in play order: (slot, file); the amp is "amp", the cab "cab". Between amp and cab is the loop.
CHAINS = {
    "ts808-deluxe": [("drive", "Ibanez TS_808"), ("amp", "Fender Deluxe Reverb AB763"), ("cab", None)],
    "ts808-deluxe-ce2": [("drive", "Ibanez TS_808"), ("amp", "Fender Deluxe Reverb AB763"), ("cab", None),
                         ("mod", "Boss CE-2 Chorus")],
    "klon-jcm800-clone": [("drive", "Klon Centaur"), ("amp", "Marshall JCM800 2203 - High Input"),
                          ("mod", "EHX Small Clone MN3007"), ("cab", None)],
    "gate-comp-deluxe-mistress-ge7": [("gate", "Boss NS-2 Noise Suppressor"), ("comp", "MXR Dyna Comp CA3080"),
                                      ("amp", "Fender Deluxe Reverb AB763"), ("mod", "EHX Electric Mistress 9V"),
                                      ("cab", None), ("eq", "Boss GE-7 Equalizer")],
}


def device(slot, name):
    return (AMPS if slot == "amp" else PEDALS) / f"{name}.livewdf"


def db(samples):
    samples = samples - samples.mean()
    return 20 * np.log10(np.sqrt(np.mean(samples ** 2)) + 1e-12)


class Bench:
    def __init__(self, path, work, flags):
        self.path, self.work, self.flags, self.count = path, work, flags, 0

    def render(self, circuit, signal, *flags):
        self.count += 1
        source, dest = self.work / f"in{self.count}.f32", self.work / f"out{self.count}.f32"
        signal.astype(np.float32).tofile(source)
        subprocess.run([self.path, circuit, "--calibration-render", source, dest, *self.flags, *flags], check=True)
        return np.fromfile(dest, np.float32)


def rig(bench, chain):
    played = [AMP if slot == "amp" else CAB if slot == "cab" else SLOTS[slot] for slot, _ in chain]
    order = played + [unit for unit in range(10) if unit not in played]
    amp = next(name for slot, name in chain if slot == "amp")
    flags = ["--order", ",".join(map(str, order)), "--cabinet", CABINET, "--taps", str(bench.work / "tap")]
    for slot, name in chain:
        if slot not in ("amp", "cab"):
            flags += ["--slot", str(SLOTS[slot]), device(slot, name)]
    out = bench.render(device("amp", amp), bench.di, *flags)
    levels = []
    for slot, name in chain:
        place = order.index(AMP if slot == "amp" else CAB if slot == "cab" else SLOTS[slot])
        tap = bench.work / f"tap{place}.f32"
        levels.append(db(np.fromfile(tap, np.float32)) if slot != "amp" and tap.exists() else None)
    return levels, db(out)


def reference(bench, chain):
    amp_at, cab_at = [slot for slot, _ in chain].index("amp"), [slot for slot, _ in chain].index("cab")
    signal, levels, matched = bench.di, [], False
    for i, (slot, name) in enumerate(chain):
        source = [] if i == 0 else ["--chain-input"]
        if slot == "amp" and cab_at == i + 1:
            signal = bench.render(device(slot, name), signal, *source, "--cabinet", CABINET)
            matched = True
        elif slot == "amp":
            # The loop sits at the cut: the preamp's level-matched send, the power section takes its volts back.
            raw = bench.render(device(slot, name), signal, *source, "--preamp-only", "--chain-output")
            send = bench.render(device(slot, name), signal, *source, "--preamp-only")
            power = np.sqrt(np.mean(send ** 2) / np.mean(raw ** 2))
            signal, matched = send, True
        elif slot == "cab":
            if amp_at < i - 1:
                signal = bench.render(device("amp", chain[amp_at][1]), signal / power, "--power-amp-only",
                                      "--chain-input", "--cabinet", CABINET)
        elif matched:
            signal = bench.render(device(slot, name), signal * (PEDAL_VOLTS / CHAIN_VOLTS), "--chain-input",
                                  "--chain-output") * (CHAIN_VOLTS / PEDAL_VOLTS)
        else:
            signal = bench.render(device(slot, name), signal, *source, "--chain-output")
        levels.append(None if slot == "amp" and cab_at != i + 1 else db(signal))
    return levels, db(signal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rig", required=True)
    parser.add_argument("--reference", required=True)
    parser.add_argument("--di", required=True)
    parser.add_argument("--chain", choices=CHAINS, action="append")
    parser.add_argument("--seconds", type=float, default=20.)
    parser.add_argument("--rig-flag", action="append", default=[], help="extra Rig bench flag, e.g. --power-profile")
    args = parser.parse_args()
    di, rate = soundfile.read(args.di, dtype="float32", always_2d=True)
    assert rate == 48000
    for name in args.chain or CHAINS:
        chain = CHAINS[name]
        with tempfile.TemporaryDirectory() as work:
            rigs, refs = Bench(args.rig, Path(work), " ".join(args.rig_flag).split()), \
                Bench(args.reference, Path(work) / "ref", [])
            refs.work.mkdir()
            rigs.di = refs.di = di[:int(args.seconds * rate), 0]
            (rig_levels, rig_out), (ref_levels, ref_out) = rig(rigs, chain), reference(refs, chain)
        print(f"{name}  (dBFS: rig / reference / difference)")
        for (slot, file), a, b in zip(chain, rig_levels, ref_levels):
            if a is not None and b is not None:
                print(f"  {file or 'cab ' + CABINET:40s} {a:7.2f} {b:7.2f} {a - b:+6.2f}")
        print(f"  {'output':40s} {rig_out:7.2f} {ref_out:7.2f} {rig_out - ref_out:+6.2f}")


if __name__ == "__main__":
    main()
