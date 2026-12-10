"""Fit from a piece pool: <dir>/input.f32, target.f32 (pieces of 8192 samples back to back), positions.npy [pieces, knobs],
controls.json. Every piece is its own setting; each L-BFGS round draws POOL_PICK pieces."""
import os, sys, json, numpy as np, torch
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fastfit as F
pool, out = sys.argv[1], sys.argv[2]
F.BALANCE = os.environ.get("POOL_BALANCE", "1") == "1"
F.FEATURES = tuple(os.environ.get("POOL_FEATURES", "bias_env").split(","))
import os
knobs = [(c["name"], c["default"]) for c in json.load(open(f"{pool}/controls.json"))]
import os
PIECE, SKIP = int(os.environ.get("PIECE", str(F.CHUNK))), int(os.environ.get("SKIP", "0"))  # loss only after SKIP samples of each piece
x = torch.from_numpy(np.fromfile(f"{pool}/input.f32", "<f4").copy()).view(-1, PIECE)
y = torch.from_numpy(np.fromfile(f"{pool}/target.f32", "<f4").copy()).view(-1, PIECE)
pos = torch.from_numpy(np.load(f"{pool}/positions.npy")).float()
if os.environ.get("POOL_FLATTEN"):  # series level knobs leave most pieces near silent: draw the pieces evenly over input level
    db = 20 * torch.log10(x[:, -int(os.environ.get("FLATTEN_TAIL", PIECE - SKIP)):].std(1) + 1e-9)
    bins = torch.clamp(((db + 66) / 6).floor(), 0, 10).long()  # 6 dB steps from -66 dB up, everything quieter in the first
    per = int(os.environ["POOL_FLATTEN"])
    keep = torch.cat([idx[torch.randperm(len(idx), generator=torch.Generator().manual_seed(5))[:per]] for b in bins.unique() for idx in [(bins == b).nonzero().flatten()]])
    print("flatten: kept", len(keep), "of", len(x), "per level bin", torch.bincount(bins[keep], minlength=11).tolist(), flush=True)
    x, y, pos = x[keep], y[keep], pos[keep]
if os.environ.get("POOL_MINVOL"):  # a level knob near zero leaves a piece near silent and steers L-BFGS into a bad basin: train without those
    lv = [i for i, c in enumerate(json.load(open(f"{pool}/controls.json"))) if any(w in c["name"].lower() for w in ("gain", "volume", "drive", "master", "level"))]
    keep = (pos[:, lv] >= float(os.environ["POOL_MINVOL"])).all(1); x, y, pos = x[keep], y[keep], pos[keep]; print("minvol: kept", int(keep.sum()), "of", len(keep), "level knobs", lv, flush=True)
near = None
if os.environ.get("POOL_DEFAULT_FIRST"):  # from scratch the fit has to find clipping and gain before the knob mappings, or it lands off in level at every setting
    near = ((pos - torch.tensor([d for _, d in knobs])).abs().max(1).values < float(os.environ["POOL_DEFAULT_FIRST"])).nonzero().flatten()
    print("default first:", len(near), "of", len(x), "pieces near default", flush=True)
SPECTRAL = os.environ.get("SPECTRAL", "mel")  # mel, or the fitter's own mrstft (loss grid row r50)
fixed = torch.randperm(len(x), generator=torch.Generator().manual_seed(3))[:int(os.environ.get("FIXED", "256"))]
def tail(a):
    return a[:, SKIP:].reshape(-1, F.CHUNK)
def shares(tag, m):
    """Loss parts on the Adam stage's fixed pieces (with its row weights), plus the raw spectral distances the grid sets weights from."""
    tgt = F.prepare_target(tail(y[fixed]), SPECTRAL, tail(x[fixed]))
    if os.environ.get("LOWVOL_WEIGHT"):
        tgt["row_w"] = torch.where(pos[fixed, 0] < 0.05, float(os.environ["LOWVOL_WEIGHT"]), 1.0).repeat_interleave(tail(y[fixed]).shape[0] // len(fixed))
    with torch.no_grad():
        p, t = tail(m(x[fixed], pos[fixed])), tgt["target"]
        F.RECORD = True; F.PARTS.clear(); total = float(F.objective(p, tgt, m)); F.RECORD = False
        l1 = torch.nn.functional.l1_loss
        raw = dict(mel_raw=l1(F.mel_spectrogram(p), F.mel_spectrogram(t)), short_raw=sum(l1(F.log_power_stft(p, n), F.log_power_stft(t, n)) for n in (128, 256)) / 2,
                   mrstft_raw=F.mrstft_loss(p, t), nam_mrstft_raw=F.nam_mrstft(F.LOSS["nam_gain"] * p, F.LOSS["nam_gain"] * t))
    print("SHARES", tag, json.dumps({"total": total, **{k: float(v) for k, v in {**F.PARTS, **raw}.items()}}), flush=True)
F.ON_START = lambda m: shares("start", m)
settings = [(x[i, -F.CHUNK:], y[i, -F.CHUNK:], pos[i]) for i in (range(len(x)) if near is None else near.tolist())]  # the L-BFGS start sees one block per piece
pattern = sys.argv[3].split(",") if len(sys.argv) > 3 else F.PREAMP_PATTERN
if os.environ.get("START"):  # fine-tune a shipped Lite (Adam only): the env names its profile JSON, the recipe env its shape
    from holdout import load
    model = load(os.environ["START"])[0]
    if os.environ.get("PRUNE"):
        F.prune(model, int(os.environ.get("PRUNE_EQ_LAYER", "2")))
    F.KFIR_TIE = False
elif os.environ.get("STAGED"):  # stage 1: clips only, filters passed through, alignment-free loss; stage 2: filters, clips frozen
    it1, it2 = (int(v) for v in os.environ["STAGED"].split(","))
    F.PASSTHRU, F.NOALIGN, F.STAGE_TRAIN = True, True, "clip"
    model = F.fit(settings, knobs, (), ((1, it1),), SPECTRAL, pattern=pattern)
    F.PASSTHRU, F.NOALIGN, F.STAGE_TRAIN = False, False, "filters"
    model = F.fit(settings, knobs, (), ((1, it2),), SPECTRAL, pattern=pattern, start=model)
    F.STAGE_TRAIN = None
else:
    model = F.fit(settings, knobs, (), ((1, int(os.environ.get("POOL_ITERS", "60"))),), SPECTRAL, pattern=pattern)
def polarity_check(tag):  # the mel loss cannot tell an inverted fit; keep the sign that follows the target's waveform
    with torch.no_grad():
        pick = torch.arange(0, len(x), max(1, len(x) // 128))
        if float((model(x[pick], pos[pick])[:, SKIP:] * y[pick][:, SKIP:]).sum()) < 0:
            model.polarity = -model.polarity
            print("polarity flipped", tag, flush=True)
polarity_check("after L-BFGS")
if F.KFIR_TIE:  # stage 2: untie the knob FIR's corner sets from the shared taps
    with torch.no_grad():
        for layer in model.layers:
            if layer.mode == "kfir":
                layer.kfir_taps.copy_(layer.kfir_taps[:1].expand_as(layer.kfir_taps))
    F.KFIR_TIE = False
    print("kfir untied", flush=True)
steps = int(__import__("os").environ.get("ADAM_STEPS", "0"))
if steps:  # minibatch Adam over the pool, NAM-style: a fresh random mix every step, cosine learning rate
    import os, math, time
    batch, lr = int(os.environ.get("ADAM_BATCH", "32")), float(os.environ.get("ADAM_LR", "0.01"))
    params = [p for p in model.parameters() if p.requires_grad]
    opt = torch.optim.Adam(params, lr=lr)
    gen = torch.Generator().manual_seed(7 + int(os.environ.get("SEED", "0")))
    fixed_t = F.prepare_target(tail(y[fixed]), SPECTRAL, tail(x[fixed]))
    t0 = time.perf_counter()
    for step in range(steps):
        for group in opt.param_groups:
            group["lr"] = lr * (0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * step / steps)))
        pick = torch.randint(len(x), (batch,), generator=gen)
        if near is not None and step < 250:  # ramp from the near-default pieces to the whole pool
            pick = torch.where(torch.rand(batch, generator=gen) > step / 250, near[torch.randint(len(near), (batch,), generator=gen)], pick)
        opt.zero_grad()
        tgt = F.prepare_target(tail(y[pick]), SPECTRAL, tail(x[pick]))
        if os.environ.get("LOWVOL_WEIGHT"):  # pieces below Volume 0.05 count this much in the Adam stage
            tgt["row_w"] = torch.where(pos[pick, 0] < 0.05, float(os.environ["LOWVOL_WEIGHT"]), 1.0).repeat_interleave(tail(y[pick]).shape[0] // len(pick))
        loss = F.objective(tail(model(x[pick], pos[pick])), tgt, model)
        loss.backward()
        opt.step()
        if step % 200 == 0 or step == steps - 1:
            with torch.no_grad():
                print(f"adam step {step} batch loss {loss.item():.5f} fixed {F.objective(tail(model(x[fixed], pos[fixed])), fixed_t, model).item():.5f} seconds {time.perf_counter() - t0:.1f}", flush=True)
polarity_check("at the end")
shares("end", model)
gain = 1.0  # the model's own output gain carries the level
torch.save((model, gain, knobs), out)
print("saved", out, "gain", gain)
