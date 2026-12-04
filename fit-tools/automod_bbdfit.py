"""(autolite_mod copy of bbd-lite-tools-2026-12-03/bbdfit.py: + cg@<stream>, the signal times a curve over that stream, a tremolo's
gain element on the clock cut's output; its knots start by least squares.)
Fit one Lite section around a BBD chip from Full's signals at the chip's pins.
  bbdfit.py --train <dir or streams.npz> [--dev <device.json>] --paths "<in>[*knob]|<layers>;..." [--post <layers>]
            --target <name> --out <file.json> [--lbfgs 50 --adam 1000 --batch 16 --lr 0.01 --pieces 256]
Inputs and targets are named streams from data.py (x, chip-in, chip-out held, feedback ...).
A section = paths (each one input through a chain of layers), summed, then a post chain, plus a constant (the DC the chip sits on).
Layers: lp<f> / hp<f> / bp<f> / id<f> = one general biquad started as that response at f Hz (poles by frequency and Q, numerator a
low/band/high-pass mix of the same poles, so every second-order section is reachable); clip = the shipped clip's x / (1 + |x|) with drive, bias and output gain (rest removed);
fir<n> = n-tap FIR started as a unit impulse; g = gain.
Recipe = the shipped drive Lites' (lites.sqlite3): 50 L-BFGS iterations on 256 pieces, then 1000 Adam steps, batch 16, lr 0.01.
Pieces: 32768 samples at any offset of the continuous stretches, the first 8192 lead-in and not scored. Loss: per-piece ESR, averaged."""
import argparse, ctypes, json, math, os, subprocess, sys, tempfile, time
import numpy as np, torch
FS = 48000
torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", "2")))

C_SOURCE = r"""
void iir2(const float* x, float* y, int rows, int n, const double* coef, int stride) {
  #pragma omp parallel for schedule(static)
  for (int r = 0; r < rows; r++) {
    const double* c = coef + (long)r * stride; const double b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
    const float* xr = x + (long)r * n; float* yr = y + (long)r * n;
    double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (int i = 0; i < n; i++) { double xi = xr[i], yi = b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2; x2 = x1; x1 = xi; y2 = y1; y1 = yi; yr[i] = (float)yi; }
  }
}
void iir2_bwd(const float* x, const float* y, const float* g, float* gx, double* gcoef, int rows, int n, const double* coef, int stride) {
  #pragma omp parallel for schedule(static)
  for (int r = 0; r < rows; r++) {
    const double* c = coef + (long)r * stride; const double b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
    const float* xr = x + (long)r * n; const float* yr = y + (long)r * n; const float* gr = g + (long)r * n; float* gxr = gx + (long)r * n;
    double u1 = 0, u2 = 0, s0 = 0, s1 = 0, s2 = 0, t1 = 0, t2 = 0;
    for (int i = n - 1; i >= 0; i--) {
      double ui = gr[i] - a1 * u1 - a2 * u2; gxr[i] = (float)(b0 * ui + b1 * u1 + b2 * u2); s0 += ui * xr[i];
      if (i >= 1) { s1 += ui * xr[i - 1]; t1 += ui * yr[i - 1]; }
      if (i >= 2) { s2 += ui * xr[i - 2]; t2 += ui * yr[i - 2]; }
      u2 = u1; u1 = ui;
    }
    double* gc = gcoef + (long)r * 5; gc[0] = s0; gc[1] = s1; gc[2] = s2; gc[3] = -t1; gc[4] = -t2;
  }
}
"""


def load_kernel():
    tmp = tempfile.mkdtemp()
    src, lib = f"{tmp}/iir.c", f"{tmp}/iir.so"
    open(src, "w").write(C_SOURCE)
    subprocess.run(["gcc", "-O3", "-march=native", "-fopenmp", "-shared", "-fPIC", src, "-o", lib], check=True)
    k = ctypes.CDLL(lib)
    f, i = ctypes.c_void_p, ctypes.c_int
    k.iir2.argtypes = [f, f, i, i, f, i]
    k.iir2_bwd.argtypes = [f, f, f, f, f, i, i, f, i]
    subprocess.run(["rm", "-rf", tmp])
    return k


K = load_kernel()


class IIR2(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, coef):
        x = x.contiguous(); y = torch.empty_like(x); c = coef.detach().double().contiguous()
        K.iir2(x.data_ptr(), y.data_ptr(), x.shape[0], x.shape[1], c.data_ptr(), 0)
        ctx.save_for_backward(x, y, coef)
        return y

    @staticmethod
    def backward(ctx, g):
        x, y, coef = ctx.saved_tensors
        g = g.contiguous(); gx = torch.empty_like(g); gc = torch.empty(g.shape[0], 5, dtype=torch.float64)
        c = coef.detach().double().contiguous()
        K.iir2_bwd(x.data_ptr(), y.data_ptr(), g.data_ptr(), gx.data_ptr(), gc.data_ptr(), g.shape[0], g.shape[1], c.data_ptr(), 0)
        return gx, gc.sum(0).to(coef.dtype)


def logit(p): p = min(1 - 1e-6, max(1e-6, p)); return math.log(p / (1 - p))


class Biquad(torch.nn.Module):
    """Poles by frequency (0.5 Hz .. 23 kHz, log) and Q (0.2 .. 30, log); numerator gL LP + gB BP + gH HP of the same poles."""
    LO, HI, QLO, QHI = 0.5, 23000.0, 0.2, 30.0

    def __init__(self, kind, f, q=0.707):
        super().__init__()
        self.fr = torch.nn.Parameter(torch.tensor(logit(math.log(f / self.LO) / math.log(self.HI / self.LO)), dtype=torch.float64))
        self.qr = torch.nn.Parameter(torch.tensor(logit(math.log(q / self.QLO) / math.log(self.QHI / self.QLO)), dtype=torch.float64))
        g = dict(lp=(1, 0, 0), hp=(0, 0, 1), bp=(0, 1, 0), id=(1, 1, 1))[kind]
        self.g = torch.nn.Parameter(torch.tensor(g, dtype=torch.float64))

    def coef(self):
        f = self.LO * torch.exp(math.log(self.HI / self.LO) * torch.sigmoid(self.fr))
        q = self.QLO * torch.exp(math.log(self.QHI / self.QLO) * torch.sigmoid(self.qr))
        w = 2 * math.pi * f / FS; cw, sw = torch.cos(w), torch.sin(w); al = sw / (2 * q)
        one = torch.ones_like(cw)
        lp = torch.stack([(1 - cw) / 2, 1 - cw, (1 - cw) / 2]); hp = torch.stack([(1 + cw) / 2, -(1 + cw), (1 + cw) / 2])
        bp = torch.stack([al, 0 * al, -al])
        b = self.g[0] * lp + self.g[1] * bp + self.g[2] * hp
        a0 = 1 + al
        return torch.cat([b / a0, torch.stack([-2 * cw, 1 - al]) / a0])

    def forward(self, x): return IIR2.apply(x, self.coef().float())
    def export(self): return dict(kind="biquad", coef=self.coef().tolist())


class Clip(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.ld = torch.nn.Parameter(torch.tensor(math.log(0.3))); self.b = torch.nn.Parameter(torch.tensor(0.0))
        self.lo = torch.nn.Parameter(torch.tensor(0.0))

    def forward(self, x):
        d = torch.exp(self.ld); z = d * x + self.b
        sat = lambda v: v / (1 + torch.sqrt(v * v + 1e-6))  # the shipped clip layer's x / (1 + |x|)
        return torch.exp(self.lo) * (sat(z) - sat(self.b)) / d

    def export(self): return dict(kind="clip", d=float(torch.exp(self.ld)), b=float(self.b), o=float(torch.exp(self.lo)))


class Fir(torch.nn.Module):
    def __init__(self, n):
        super().__init__(); t = torch.zeros(n); t[0] = 1; self.t = torch.nn.Parameter(t)

    def forward(self, x):
        n = len(self.t)
        return torch.nn.functional.conv1d(torch.nn.functional.pad(x[:, None], (n - 1, 0)), self.t.flip(0)[None, None])[:, 0]

    def export(self): return dict(kind="fir", taps=self.t.tolist())


class Gain(torch.nn.Module):
    """g: a gain; gb: a gain and an offset (before an expander, the offset is its control feedthrough)."""
    def __init__(self, bias=False):
        super().__init__(); self.g = torch.nn.Parameter(torch.tensor(1.0)); self.c = torch.nn.Parameter(torch.tensor(0.0), requires_grad=bias)
    def forward(self, x): return self.g * x + self.c
    def export(self): return dict(kind="gain", g=float(self.g), c=float(self.c))


class Compander(torch.nn.Module):
    """The dynamics gain law with an SA571-style detector: e = one-pole(|highpass(sense)|), gain G = k (e + e0)^gamma.
    cmp@<stream>: a feedback compressor, trained on Full's own output as its sense (in the player: its output one sample back);
    exp: a feedforward expander, its sense is its own input."""
    def __init__(self, sense, gamma):
        super().__init__()
        self.sense = sense
        self.hp = Biquad("hp", 20.0)
        self.pr = torch.nn.Parameter(torch.tensor(logit(math.exp(-1 / (0.0022 * FS))), dtype=torch.float64))
        self.lk = torch.nn.Parameter(torch.tensor(0.0, dtype=torch.float64))
        self.le0 = torch.nn.Parameter(torch.tensor(math.log(0.01), dtype=torch.float64))
        self.gamma = torch.nn.Parameter(torch.tensor(gamma, dtype=torch.float64))

    def law(self, s):
        p = torch.sigmoid(self.pr)
        r = torch.sqrt(self.hp(s) ** 2 + 1e-10)
        e = IIR2.apply(r, torch.stack([1 - p, 0 * p, 0 * p, -p, 0 * p]).float())
        return torch.exp(self.lk).float() * (torch.relu(e) + torch.exp(self.le0).float()) ** self.gamma.float()

    def forward(self, x, streams):
        return x * self.law(x if self.sense is None else streams[self.sense] - OFFSETS.get(self.sense, 0.0))

    def export(self):
        return dict(kind="compander", hp=self.hp.coef().tolist(), pole=float(torch.sigmoid(self.pr)), k=float(torch.exp(self.lk)),
                    e0=float(torch.exp(self.le0)), gamma=float(self.gamma), feedback=self.sense is not None, sense=self.sense)


class CtlGain(torch.nn.Module):
    """cg@<stream>: the signal times a curve over the stream's volts, linear between CG_KNOTS points from its lowest to its highest
    training value (set in main)."""
    def __init__(self, sense):
        super().__init__(); self.sense, self.lo, self.hi = sense, 0.0, 1.0
        self.curve = torch.nn.Parameter(torch.ones(CG_KNOTS, dtype=torch.float64))

    def forward(self, x, streams):
        at = ((streams[self.sense].double() - self.lo) / (self.hi - self.lo)).clamp(0, 1) * (CG_KNOTS - 1)
        j = at.floor().clamp(max=CG_KNOTS - 2).long()
        return x * (self.curve[j] * (1 - (at - j)) + self.curve[j + 1] * (at - j)).float()

    def export(self): return dict(kind="control_gain", lo=self.lo, hi=self.hi, curve=self.curve.tolist())


CG_KNOTS = 9


def layer(spec):
    for k in ("lp", "hp", "bp", "id"):
        if spec.startswith(k):
            f, *q = spec[2:].split("q")
            return Biquad(k, float(f), float(q[0]) if q else 0.707)
    if spec == "clip": return Clip()
    if spec.startswith("fir"): return Fir(int(spec[3:]))
    if spec in ("g", "gb"): return Gain(spec == "gb")
    if spec.startswith("cmp"): g, sense = spec[3:].split("@"); return Compander(sense, -float(g or 0.5))  # cmp1@s: start at 2:1
    if spec.startswith("exp"): return Compander(None, float(spec[3:] or 0.5))  # exp1: start at the NE570's 1:2
    if spec.startswith("cg@"): return CtlGain(spec[3:])
    raise ValueError(spec)


class Chain(torch.nn.Module):
    def __init__(self, specs):
        super().__init__(); self.layers = torch.nn.ModuleList([layer(s) for s in specs.split(",") if s])

    def forward(self, x, streams):
        for l in self.layers: x = l(x, streams) if isinstance(l, (Compander, CtlGain)) else l(x)
        return x

    def senses(self): return [l.sense for l in self.layers if isinstance(l, (Compander, CtlGain)) and l.sense]


KNOTS = 5  # knob curve points, as the shipped drive Lites
OFFSETS = {}  # input stream -> its mean over the training data, taken off before the layers (a DC step would ring through them)


class Section(torch.nn.Module):
    """paths "in[*knob]|layers;..." summed, then the post chain, plus a constant. A path's gain is a scalar, or with *knob a
    5-point curve over that knob's position (linear between points)."""
    def __init__(self, paths, post):
        super().__init__()
        heads = [p.split("|")[0] for p in paths]
        self.inputs = [h.split("*")[0] for h in heads]
        self.knobs = [h.split("*")[1] if "*" in h else None for h in heads]
        self.paths = torch.nn.ModuleList([Chain(p.split("|", 1)[1]) for p in paths])
        self.post = Chain(post)
        self.c = torch.nn.Parameter(torch.tensor(0.0, dtype=torch.float64))
        self.g = torch.nn.Parameter(torch.ones(len(paths), KNOTS, dtype=torch.float64))  # started by least squares

    def names(self):
        return self.inputs + [f"k:{k}" for k in self.knobs if k] + [n for c in list(self.paths) + [self.post] for n in c.senses()]

    def gain(self, i, st):
        if self.knobs[i] is None: return self.g[i, 0].float()
        pos = st[f"k:{self.knobs[i]}"][:, :1] * (KNOTS - 1)
        j = torch.clamp(pos.floor(), 0, KNOTS - 2).long()
        t = pos - j
        return (self.g[i][j] * (1 - t) + self.g[i][j + 1] * t).float()

    def forward(self, st):
        s = sum(self.gain(i, st) * p(st[n] - OFFSETS.get(n, 0.0), st) for i, (p, n) in enumerate(zip(self.paths, self.inputs)))
        return self.post(s, st) + self.c.float()

    def export(self):
        out = []
        for i, (n, p) in enumerate(zip(self.inputs, self.paths)):
            g = dict(kind="gain", g=float(self.g[i, 0]), c=0.0) if self.knobs[i] is None else \
                dict(kind="knob_gain", knob=self.knobs[i], curve=self.g[i].tolist())
            out.append(dict(input=n, offset=OFFSETS.get(n, 0.0), layers=[dict(kind="gain", g=1.0, c=-OFFSETS.get(n, 0.0))] + [l.export() for l in p.layers] + [g]))
        return dict(paths=out, post=[l.export() for l in self.post.layers], const=float(self.c))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dev"); ap.add_argument("--train"); ap.add_argument("--paths"); ap.add_argument("--post", default="")
    ap.add_argument("--target"); ap.add_argument("--out"); ap.add_argument("--lbfgs", type=int, default=50)
    ap.add_argument("--adam", type=int, default=1000); ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--lr", type=float, default=0.01); ap.add_argument("--pieces", type=int, default=256)
    ap.add_argument("--pool", type=int, default=1024)
    ap.add_argument("--skip", type=int, default=0, help="pieces start this many samples into a stretch at the earliest (Full's start-up)")
    a = ap.parse_args()
    t0 = time.time()
    paths = a.paths.split(";")
    model = Section(paths, a.post)
    names = list(dict.fromkeys(model.names() + [a.target]))
    if a.train.endswith(".npz"):  # streams.py's snapshot: name/stretch -> array (what a remote fit gets)
        z = np.load(a.train); streams = {n: [z[f"{n}/{i}"] for i in range(int(z["count"]))] for n in names}
    else:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import data as D
        streams = D.streams(a.dev, a.train, names)
    PRE = 188
    for n in model.inputs + [n for c in list(model.paths) + [model.post] for n in c.senses()]:
        if not n.startswith("k:"): OFFSETS[n] = float(np.mean([v[PRE:].mean() for v in streams[n]]))
    print("input offsets", OFFSETS, flush=True)
    cgs = [l for c in list(model.paths) + [model.post] for l in c.layers if isinstance(l, CtlGain)]
    for l in cgs:
        l.lo, l.hi = (float(f([f(v[PRE:]) for v in streams[l.sense]])) for f in (np.min, np.max))
    rng = np.random.default_rng(3)
    L, LEAD = 32768, 8192
    lens = [len(s) for s in streams[a.target]]
    pick = rng.integers(0, len(lens), a.pool)
    offs = np.array([rng.integers(max(PRE, a.skip), lens[s] - L) for s in pick])

    def batch(idx):
        return {n: torch.tensor(np.stack([streams[n][pick[i]][offs[i]:offs[i] + L] for i in idx]), dtype=torch.float32) for n in names}


    def loss_of(bt):
        y = bt[a.target]
        e = model(bt)[:, LEAD:] - y[:, LEAD:]
        yv = y[:, LEAD:] - y[:, LEAD:].mean(1, keepdim=True)
        return ((e.double() ** 2).sum(1) / torch.clamp((yv.double() ** 2).sum(1), min=floor)).mean()

    big = batch(np.arange(a.pieces))
    yb = big[a.target][:, LEAD:].double()
    floor = float(0.0316 * ((yb - yb.mean(1, keepdim=True)) ** 2).sum(1).mean())  # level balance floored 15 dB under the mean piece
    with torch.no_grad():  # least-squares path gains and constant for the started filters (post chain linear at the start)
        y = big[a.target]
        cols = [model.post(p(big[n], big), big)[:, LEAD:].reshape(-1).double() for p, n in zip(model.paths, model.inputs)]
        A = torch.stack(cols + [torch.ones_like(cols[0])], 1)
        sol = torch.linalg.lstsq(A, y[:, LEAD:].reshape(-1).double()[:, None]).solution[:, 0]
        model.g.copy_(sol[:-1, None].expand(-1, KNOTS)); model.c.fill_(float(sol[-1]))
        print("least-squares start gains", sol.tolist(), flush=True)
        if cgs:  # one control gain: its knots by least squares on every fourth sample (the rest of the chain linear at the start)
            cols = []
            for k in range(CG_KNOTS):
                cgs[0].curve.copy_(torch.eye(CG_KNOTS, dtype=torch.float64)[k])
                cols.append(model(big)[:, LEAD::4].reshape(-1).double() - model.c.double())
            A = torch.stack(cols + [torch.ones_like(cols[0])], 1)
            sol = torch.linalg.lstsq(A, y[:, LEAD::4].reshape(-1).double()[:, None]).solution[:, 0]
            cgs[0].curve.copy_(sol[:-1]); model.c.fill_(float(sol[-1]))
            print("least-squares control gain knots", sol.tolist(), flush=True)
    opt = torch.optim.LBFGS(model.parameters(), lr=1, max_iter=a.lbfgs, history_size=20, line_search_fn="strong_wolfe")

    def closure():
        opt.zero_grad(); l = loss_of(big); l.backward(); return l
    with torch.no_grad(): l0 = float(loss_of(big))
    opt.step(closure)
    l1 = float(loss_of(big))
    print(f"start ESR {l0:.4g}, after {a.lbfgs} L-BFGS {l1:.4g} ({time.time() - t0:.0f} s)", flush=True)
    best = (l1, json.dumps(model.export()))
    adam = torch.optim.Adam(model.parameters(), lr=a.lr)
    for step in range(a.adam):
        adam.zero_grad(); l = loss_of(batch(rng.integers(0, a.pool, a.batch)))
        if torch.isfinite(l): l.backward(); adam.step()
        if (step + 1) % 250 == 0:
            with torch.no_grad(): lb = float(loss_of(big))
            print(f"adam {step + 1}: batch {float(l):.4g}, 256 pieces {lb:.4g}", flush=True)
            if lb < best[0]: best = (lb, json.dumps(model.export()))
    with torch.no_grad(): lb = float(loss_of(big))
    if lb < best[0]: best = (lb, json.dumps(model.export()))
    res = json.loads(best[1]) | dict(train_esr=best[0], train_left_db=10 * math.log10(best[0]), paths_arg=a.paths, post_arg=a.post,
                                     target=a.target, recipe=f"{a.lbfgs} L-BFGS on {a.pieces} pieces, {a.adam} Adam batch {a.batch} lr {a.lr}",
                                     seconds=round(time.time() - t0))
    json.dump(res, open(a.out, "w"), indent=1)
    print(f"done: train ESR {best[0]:.4g} ({10 * math.log10(best[0]):.1f} dB), {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
