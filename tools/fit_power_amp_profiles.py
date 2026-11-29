#!/usr/bin/env python3
"""Fit SuperSimple power-section profiles from LiveWDF's exact amp models."""

import argparse
import csv
import json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import soundfile as sf


SAMPLE_RATE = 48000
BCF = "biquad,clip,fir"
MARSHALL = "biquad,clip,biquad,clip,fir,clip"


def slug(text):
    return "-".join("".join(c.lower() if c.isalnum() else " " for c in text).split())


def has_power_section(doc):
    return any("preampTap" in part.get("properties", {}) for part in doc.get("components", []))


def variant(doc, mode):
    result = json.loads(json.dumps(doc))
    if mode == "default":
        return result
    for part in result.get("components", []):
        values = part.get("values", {})
        if "pos" not in values:
            continue
        name = (part.get("id", "") + " " + part.get("properties", {}).get("label", "")).lower()
        if mode == "dimed" or any(word in name for word in ("gain", "volume", "drive", "master")):
            values["pos"] = 1.0 if mode == "dimed" else 0.5
    result.pop("powerAmpProfile", None)
    return result


def run(command):
    subprocess.run([str(item) for item in command], check=True)


def render(bench, document, source, output, preamp):
    command = [bench, document, "--calibration-render", source, output,
               "--power-profile", "off"]
    if preamp:
        command.append("--preamp-only")
    run(command)


def null_db(reference, candidate):
    denominator = float(np.dot(candidate, candidate))
    gain = float(np.dot(reference, candidate) / denominator) if denominator else 0.0
    residual = reference - candidate * gain
    return 20.0 * np.log10((np.sqrt(np.mean(residual * residual)) + 1e-12)
                           / (np.sqrt(np.mean(reference * reference)) + 1e-12))


def spectral_error_db(reference, candidate):
    size, hop = 4096, 2048
    count = 1 + max(0, (len(reference) - size) // hop)
    if count == 0:
        return float("inf")
    window = np.hanning(size)
    ref = np.mean([np.abs(np.fft.rfft(reference[i * hop:i * hop + size] * window))
                       for i in range(count)], axis=0)
    got = np.mean([np.abs(np.fft.rfft(candidate[i * hop:i * hop + size] * window))
                       for i in range(count)], axis=0)
    frequencies = np.fft.rfftfreq(size, 1.0 / SAMPLE_RATE)
    keep = (frequencies >= 20) & (frequencies <= 20000) & (ref > ref.max() * 1e-4)
    difference = 20.0 * np.log10((got[keep] + 1e-12) / (ref[keep] + 1e-12))
    return float(np.sqrt(np.mean(difference * difference)))


def train(args, directory, name, inputs, targets, pattern):
    train_input = directory / "train-input.wav"
    train_target = directory / "train-target.wav"
    sf.write(train_input, np.concatenate(inputs), SAMPLE_RATE, subtype="FLOAT")
    sf.write(train_target, np.concatenate(targets), SAMPLE_RATE, subtype="FLOAT")
    stem = directory / f"{name}-supersimple"
    rendered = directory / f"{name}-render.wav"
    report = directory / f"{name}-report.json"
    run([args.python, args.trainer, "--input", train_input, "--target", train_target,
         "--branches", "1", "--kernel-size", "32", "--layer-pattern", pattern,
         "--epochs", str(args.epochs), "--min-epochs", str(args.min_epochs),
         "--patience", "5", "--max-train-seconds", str(args.max_train_seconds),
         "--device", args.device, "--render-out", rendered, "--model-out", stem.with_suffix(".pt"),
         "--report-out", report, "--heartbeat-seconds", "30"])
    profile = Path(json.loads(report.read_text())["json_model_out"])
    model_output, rate = sf.read(rendered, dtype="float32")
    if rate != SAMPLE_RATE:
        raise RuntimeError(f"trainer rendered at {rate} Hz")
    return profile, report, model_output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", required=True, type=Path)
    parser.add_argument("--trainer", required=True, type=Path)
    parser.add_argument("--take", required=True, type=Path)
    parser.add_argument("--factory-dir", type=Path, default=Path("schematics/amps"))
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--profiles-dir", type=Path, default=Path("schematics/power-profiles"))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--device", default="cpu", choices=("cpu", "cuda", "xpu", "auto"))
    parser.add_argument("--epochs", type=int, default=50)
    parser.add_argument("--min-epochs", type=int, default=20)
    parser.add_argument("--max-train-seconds", type=int, default=300)
    parser.add_argument("--null-threshold", type=float, default=-4.5)
    parser.add_argument("--spectral-threshold", type=float, default=8.0)
    parser.add_argument("--try-six-layer", action="store_true")
    parser.add_argument("--skip-profiled", action="store_true")
    parser.add_argument("--only", action="append", default=[])
    args = parser.parse_args()

    take, rate = sf.read(args.take, dtype="float32", always_2d=True)
    if rate != SAMPLE_RATE:
        raise SystemExit("the take must be 48 kHz")
    take = take[:SAMPLE_RATE * 6, 0]
    take /= max(float(np.max(np.abs(take))), 1e-12)
    args.work_dir.mkdir(parents=True, exist_ok=True)
    args.profiles_dir.mkdir(parents=True, exist_ok=True)
    rows = []

    for source in sorted(args.factory_dir.glob("*.livewdf")):
        document = json.loads(source.read_text())
        name = slug(document.get("name", source.stem))
        if (not has_power_section(document) or args.only and name not in args.only
                or args.skip_profiled and document.get("powerAmpProfile")):
            continue
        directory = args.work_dir / name
        directory.mkdir(parents=True, exist_ok=True)
        inputs, targets, spans = [], [], []
        for mode in ("default", "crunch", "dimed"):
            variant_path = directory / f"{mode}.livewdf"
            variant_path.write_text(json.dumps(variant(document, mode), indent=2) + "\n")
            for level in (0.25, 0.5, 1.0):
                raw = directory / f"{mode}-{level:g}-input.f32"
                (take * level).astype("<f4").tofile(raw)
                preamp = directory / f"{mode}-{level:g}-preamp.f32"
                full = directory / f"{mode}-{level:g}-full.f32"
                render(args.bench, variant_path, raw, preamp, True)
                render(args.bench, variant_path, raw, full, False)
                start = sum(len(item) for item in targets)
                inputs.append(np.fromfile(preamp, dtype="<f4"))
                targets.append(np.fromfile(full, dtype="<f4"))
                spans.append((mode, level, start, start + len(targets[-1])))

        pattern = BCF
        profile, report, output = train(args, directory, name, inputs, targets, pattern)
        joined_targets = np.concatenate(targets)
        metrics = [(mode, level, null_db(joined_targets[start:end], output[start:end]),
                    spectral_error_db(joined_targets[start:end], output[start:end]))
                   for mode, level, start, end in spans]
        worst_null = max(item[2] for item in metrics)
        worst_spectral = max(item[3] for item in metrics)
        accepted = worst_null <= args.null_threshold and worst_spectral <= args.spectral_threshold
        if not accepted and args.try_six_layer:
            pattern = MARSHALL
            profile, report, output = train(args, directory, name, inputs, targets, pattern)
            metrics = [(mode, level, null_db(joined_targets[start:end], output[start:end]),
                        spectral_error_db(joined_targets[start:end], output[start:end]))
                       for mode, level, start, end in spans]
            worst_null = max(item[2] for item in metrics)
            worst_spectral = max(item[3] for item in metrics)
            accepted = worst_null <= args.null_threshold and worst_spectral <= args.spectral_threshold
        model = json.loads(profile.read_text())
        parameters = 4 + len(model["layers"]) * (2 + model["branches"] * model["kernel_size"]
                                                    + 15 + 1 + 12 + 10)
        if accepted:
            destination = args.profiles_dir / f"{name}.json"
            shutil.copyfile(profile, destination)
        rows.append({"amp": document.get("name", source.stem), "pattern": pattern,
                     "parameters": parameters, "loss": json.loads(report.read_text())["loss"],
                     "worst_null_db": worst_null, "worst_spectral_db": worst_spectral,
                     "accepted": accepted})
        print(json.dumps(rows[-1]), flush=True)

    with (args.work_dir / "power-profile-results.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=rows[0].keys() if rows else ("amp",))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
