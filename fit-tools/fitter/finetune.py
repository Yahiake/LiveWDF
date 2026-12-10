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
    db = 20 * torch.log10(x[:, SKIP:].std(1) + 1e-9)
    bins = torch.clamp(((db + 66) / 6).floor(), 0, 10).long()  # 6 dB steps from -66 dB up, everything quieter in the first
    per = int(os.environ["POOL_FLATTEN"])
    keep = torch.cat([idx[torch.randperm(len(idx), generator=torch.Generator().manual_seed(5))[:per]] for b in bins.unique() for idx in [(bins == b).nonzero().flatten()]])
    print("flatten: kept", len(keep), "of", len(x), "per level bin", torch.bincount(bins[keep], minlength=11).tolist(), flush=True)
    x, y, pos = x[keep], y[keep], pos[keep]
settings = [(x[i, -F.CHUNK:], y[i, -F.CHUNK:], pos[i]) for i in range(len(x))]  # the L-BFGS start sees one block per piece
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from holdout import load
model, _, _ = load(os.environ["START"])  # finish an existing fit (Adam only) instead of starting one
if os.environ.get("PRUNE"):  # keep the fitted shape: knobs move only the tone-stack layer's filters
    F.prune(model, int(os.environ.get("PRUNE_EQ_LAYER", "2")))
def polarity_check(tag):  # the mel loss cannot tell an inverted fit; keep the sign that follows the target's waveform
    with torch.no_grad():
        pick = torch.arange(0, len(x), max(1, len(x) // 128))
        if float((model(x[pick], pos[pick])[:, SKIP:] * y[pick][:, SKIP:]).sum()) < 0:
            model.polarity = -model.polarity
            print("polarity flipped", tag, flush=True)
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
    gen = torch.Generator().manual_seed(7)
    fixed = torch.randperm(len(x), generator=torch.Generator().manual_seed(3))[:int(os.environ.get("FIXED", "256"))]
    def tail(a):
        return a[:, SKIP:].reshape(-1, F.CHUNK)
    fixed_t = F.prepare_target(tail(y[fixed]), "mel")
    t0 = time.perf_counter()
    for step in range(steps):
        for group in opt.param_groups:
            group["lr"] = lr * (0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * step / steps)))
        pick = torch.randint(len(x), (batch,), generator=gen)
        opt.zero_grad()
        loss = F.objective(tail(model(x[pick], pos[pick])), F.prepare_target(tail(y[pick]), "mel"), model)
        loss.backward()
        opt.step()
        if step % 200 == 0 or step == steps - 1:
            with torch.no_grad():
                print(f"adam step {step} batch loss {loss.item():.5f} fixed {F.objective(tail(model(x[fixed], pos[fixed])), fixed_t, model).item():.5f} seconds {time.perf_counter() - t0:.1f}", flush=True)
polarity_check("at the end")
gain = 1.0  # the model's own output gain carries the level
torch.save((model, gain, knobs), out)
print("saved", out, "gain", gain)
