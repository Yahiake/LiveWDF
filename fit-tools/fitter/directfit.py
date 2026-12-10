"""Experiment: a Lite fit without the seed lottery. Deterministic start (the pool's best linear approximation for the filters,
then one drive scale for the clips), the output gain solved in closed form at every evaluation (variable projection on the
only parameter the output is linear in), full-batch L-BFGS on N whole pool pieces picked by input level. No random draw.
  directfit.py <grid fit dir (env.json, fit.json)> <kind> <pieces> <subset 0..2> <iters> <out dir>
out: fit-<iters at checkpoint>.pt (model, gain, knobs) as poolfit saves it, log.jsonl with seconds and loss per checkpoint."""
import json, math, os, sys, time
fd, kind, N, sub, iters, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), sys.argv[6]
env = json.load(open(f"{fd}/env.json")); pool = json.load(open(f"{fd}/fit.json"))["pool"]
os.environ.update({k: v for k, v in env.items() if k not in ("KFIR_TIE", "SEED", "SYMBREAK")})
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, torch
import fastfit as F
from torch.nn.utils import parameters_to_vector, vector_to_parameters
F.BALANCE, F.FEATURES = True, tuple(os.environ.get("POOL_FEATURES", "bias_env").split(","))
PIECE, SKIP = int(env["PIECE"]), int(env["SKIP"])
t0 = time.perf_counter()
ctl = json.load(open(f"{pool}/controls.json"))
order = [j for j, c in enumerate(ctl) if c.get("level")][:1] if kind == "drive" else []  # autolite view(): a drive's level knob first
order += [j for j in range(len(ctl)) if j not in order]
knobs = [(ctl[j]["name"], ctl[j]["default"]) for j in order]
x = torch.from_numpy(np.fromfile(f"{pool}/input.f32", "<f4").copy()).view(-1, PIECE)
y = torch.from_numpy(np.fromfile(f"{pool}/target.f32", "<f4").copy()).view(-1, PIECE)
pos = torch.from_numpy(np.load(f"{pool}/positions.npy")[:, order]).float()
db = 20 * torch.log10(x[:, SKIP:].std(1) + 1e-9)  # the training side of poolfit's POOL_FLATTEN split, so the gate's held pieces stay unseen
bins = torch.clamp(((db + 66) / 6).floor(), 0, 10).long()
keep = torch.cat([idx[torch.randperm(len(idx), generator=torch.Generator().manual_seed(5))[:int(env["POOL_FLATTEN"])]] for b in bins.unique() for idx in [(bins == b).nonzero().flatten()]])
rank = keep[torch.argsort(db[keep])]
pick = torch.from_numpy(np.load(os.environ["DF_PICKS"]))[:N] if os.environ.get("DF_PICKS") else rank[torch.clamp((torch.arange(N) * len(rank) / N + sub * len(rank) / (3 * N)).long(), max=len(rank) - 1)]
xb, yb, pb = x[pick], y[pick], pos[pick]
tail = lambda a: a[:, SKIP:].reshape(-1, F.CHUNK)
tgt = F.prepare_target(tail(yb))
tgt["row_w"] = torch.where(pb[:, 0] < 0.05, float(os.environ.get("DF_LOWVOL", env.get("LOWVOL_WEIGHT", "1"))), 1.0).repeat_interleave((PIECE - SKIP) // F.CHUNK)

model = F.Model(env.get("SHAPE", "biquad,clip,biquad,kfir,clip,biquad").split(","), knobs=knobs)
F.break_symmetry(model, 0.0)  # its deterministic part only: band frequencies spread per layer, clip texture on
F.prune(model, int(env["PRUNE_EQ_LAYER"]))
lin = [(xb[i, SKIP:], yb[i, SKIP:], pb[i]) for i in range(N) if min(xb[i, SKIP:].std(), yb[i, SKIP:].std()) > 1e-6]
lin = [s for s in lin if torch.isfinite(F.transfer_db(s[0], s[1])).all()]
if os.environ.get("DF_INIT", "bla") == "bla":
    F.spectral_seed(model, lin, lambda s: print(s, flush=True))
og = model.layers[-1].output_gain_raw
w = tgt["wave_w"] * tgt["row_w"].unsqueeze(1)


def project(pred):
    """The output gain that minimises the weighted waveform term, applied: (scaled prediction, gain)."""
    p = tail(pred)
    g = ((w * p * tgt["target"]).sum() / (w * p * p).sum().clamp(min=1e-30)).clamp(min=1e-3)  # never negative: polarity is its own choice
    return p * g, float(g)  # g stays in the graph: it minimises the waveform term only, so the loss still moves with it


@torch.no_grad()
def scale_drives(d):
    for layer in model.layers:
        if layer.mode == "clip":
            layer.input_gain_raw += math.log(d); layer.output_gain_raw -= math.log(d)  # small-signal gain kept: the linear fit stands


best = (float("inf"), 1.0, 1.0)
with torch.no_grad():
    for d in np.geomspace(0.25, 16, 13):
        scale_drives(d)
        for sign in (1.0, -1.0):
            model.polarity = sign
            p, g = project(model(xb, pb))
            best = min(best, (float(F.objective(p, tgt, model)), d, sign))
        scale_drives(1 / d)
    scale_drives(best[1]); model.polarity = best[2]
print(f"start drive {best[1]:.2f} polarity {best[2]:+.0f} loss {best[0]:.5f} seconds {time.perf_counter() - t0:.1f}", flush=True)
if os.environ.get("DF_START"):  # continue an earlier solve on other pieces
    model = torch.load(os.environ["DF_START"], weights_only=False)[0]; F.prune(model, int(env["PRUNE_EQ_LAYER"])); og = model.layers[-1].output_gain_raw
TABLE = os.environ.get("DF_TABLE") == "1"  # the last clip as a table solved by least squares (tableclip.py)
if TABLE:
    import tableclip
    at = max(i for i, layer in enumerate(model.layers) if layer.mode == "clip")
    seen = []
    hook = model.layers[at].register_forward_pre_hook(lambda layer, a: seen.append(a[0]))
    with torch.no_grad():
        model(xb, pb)
    hook.remove()
    model.layers[at] = tableclip.Table(len(knobs), model.knob_default.clone(), 2.0 / float(seen[0][:, SKIP:].abs().quantile(0.99)))  # the loudest samples reach the table's knee
    model.polarity = 1.0  # the table carries the sign
    solve = lambda: tableclip.solve(model, at, xb, pb, SKIP, tgt["target"].reshape(N, -1), w.reshape(N, -1))
    solve()
PROJECT = os.environ.get("DF_PROJECT", "1") == "1"  # 0: the gain solved once at the start, then a free parameter like the rest
params = [p for p in model.parameters() if p.requires_grad and (p is not og or not PROJECT)]
evals = [0]


def loss_and_grad(flat):
    vector_to_parameters(flat, params)
    with torch.enable_grad():
        for p in params:
            p.grad = None
        pred, g = project(model(xb, pb)) if PROJECT else (tail(model(xb, pb)), 1.0)
        loss = F.objective(pred, tgt, model)
        loss.backward()
    with torch.no_grad():
        og.add_(math.log(g))
    evals[0] += 1
    return float(loss), torch.cat([torch.zeros(p.numel()) if p.grad is None else p.grad.reshape(-1) for p in params])


os.makedirs(out, exist_ok=True)
F.KEEP_MEMORY = True  # segments continue one L-BFGS run
torch.save((model, 1.0, knobs), f"{out}/fit-0.pt")
log = open(f"{out}/log.jsonl", "a")
with torch.no_grad():
    _, g = loss_and_grad(parameters_to_vector(params))
    print(f"parameters {g.numel()} with a gradient {int((g != 0).sum())}", flush=True)
    done = 0
    if TABLE:
        rec = dict(iters=0, evals=0, seconds=round(time.perf_counter() - t0, 1), loss=float(F.objective(tail(model(xb, pb)), tgt, model)), pieces=N, subset=sub)
        print(json.dumps(rec), flush=True); log.write(json.dumps(rec) + "\n"); log.flush()
    for seg in [s for s in (range(10, iters + 1, 10) if TABLE else (10, 20, 40, 80, 160)) if s <= iters]:
        if TABLE:  # block coordinate descent: table values in closed form, then L-BFGS on the rest with them held
            solve(); F.LBFGS_MEMORY[0].clear(); F.LBFGS_MEMORY[1].clear()
        vector_to_parameters(F.lbfgs(loss_and_grad, parameters_to_vector(params), seg - done), params)
        done = seg
        pred, g = project(model(xb, pb)) if PROJECT else (tail(model(xb, pb)), 1.0)
        og.add_(math.log(g)); loss = float(F.objective(pred, tgt, model))  # the line search's last evaluation may not be the accepted point
        if seg not in (10, 20, 40, 80, 160):
            continue
        rec = dict(iters=seg, evals=evals[0], seconds=round(time.perf_counter() - t0, 1), loss=loss, pieces=N, subset=sub, threads=torch.get_num_threads())
        print(json.dumps(rec), flush=True); log.write(json.dumps(rec) + "\n"); log.flush()
        torch.save((model, 1.0, knobs), f"{out}/fit-{seg}.pt")
json.dump(dict(env, SHAPE=env.get("SHAPE", "biquad,clip,biquad,kfir,clip,biquad")), open(f"{out}/env.json", "w"), indent=1)
