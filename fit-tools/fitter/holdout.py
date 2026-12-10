import sys, json, torch; sys.path.insert(0, 'tools')
import fastfit as F
import os
H = os.environ.get('HOLD', os.path.expanduser('~/Documents/livewdf-power-profile-data/marshall-jcm800-2203-high-input/holdout-191805'))
win = torch.hann_window(2048)
edges = torch.logspace(torch.log10(torch.tensor(40.)), torch.log10(torch.tensor(18000.)), 41)
freqs = torch.fft.rfftfreq(2048, 1 / 48000)
bands = [(freqs >= lo) & (freqs < hi) for lo, hi in zip(edges[:-1], edges[1:])]
def bandmag(a):
    s = torch.stft(a, 2048, 512, window=win, return_complex=True).abs()
    return torch.stack([s[b].sum(0) for b in bands])  # [bands, frames]
def metrics(y, t):
    lvl = 10 * torch.log10(y.square().mean() / t.square().mean())
    null = 10 * torch.log10((y - t).square().sum() / t.square().sum())
    P, T = bandmag(y), bandmag(t)
    e = T.sum(0); keep = e > e.max() * 1e-3
    rel = ((P - T).abs().sum(0) / e)[keep]
    # Attacks: 256-sample frames where the reference jumps 6 dB over the previous 40 ms; the 20 ms after each.
    ws = torch.hann_window(256)
    Ps, Ts = (torch.stft(a, 256, 256, window=ws, return_complex=True).abs().square() for a in (y, t))
    hi = torch.fft.rfftfreq(256, 1 / 48000) >= 2000
    te = Ts.sum(0); prev = torch.nn.functional.avg_pool1d(te.view(1, 1, -1), 8, 1).view(-1)
    on = [i for i in range(8, len(te) - 4) if te[i] > 4 * prev[i - 8] and te[i] > te.max() * 1e-4]
    on = [i for j, i in enumerate(on) if j == 0 or i - on[j - 1] > 8]
    idx = torch.tensor([i + d for i in on for d in range(4)])
    att = 10 * torch.log10(Ps[hi][:, idx].sum() / Ts[hi][:, idx].sum())
    attrel = ((Ps[:, idx].sqrt() - Ts[:, idx].sqrt()).abs().sum(0) / Ts[:, idx].sqrt().sum(0)).median()
    return f"attacks {len(on):3d}: >2k {att:+5.2f} dB, err {100*attrel:5.1f}% | level {lvl:+5.2f} dB  null {null:6.1f} dB  mel p50 {100*rel.median():5.1f}%  p95 {100*rel.quantile(.95):5.1f}%"
def load(path):
    if path.endswith('.pt'):
        import __main__
        for n in ('Model', 'Layer', 'Control'):
            setattr(__main__, n, getattr(F, n))
        return torch.load(path, weights_only=False)
    data = json.loads(open(path).read())
    knobs = [(k["name"], k["default"]) for k in data.get("knobs", [])]
    m = F.Model(data.get("layer_pattern", F.LAYER_PATTERN), knobs=knobs, features=data.get("features", ()))
    return m, F.load_profile_json(m, path), knobs


if __name__ == '__main__':
  for path in sys.argv[1:]:
    m, gain, knobs = load(path)
    for case, pos in (("default", [d for _, d in knobs]), ("dimed", [1.0] * len(knobs))):
        x, t = F.load_mono(f"{H}/preamp-{case}-input.wav"), F.load_mono(f"{H}/preamp-{case}-target.wav")
        with torch.no_grad():
            y = F.settled(m, x.view(1, -1), torch.tensor([pos]))[0] * gain
        print(f"{path.split('/')[-1][:28]:28s} {case:7s} {metrics(y, t)}")
