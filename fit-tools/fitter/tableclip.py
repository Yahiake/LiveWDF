"""Experiment for directfit.py (DF_TABLE=1): the last clip as a piecewise-linear table on fixed knots, its values linear in
the knob positions, so given everything else the output is linear in them (the output biquads are linear filters) and
they come from one weighted least-squares solve. Parallel Hammerstein by least squares (Novak et al. 2010); a linear
B-spline nonlinearity (Scarpiniti et al.). The table is 0 at 0, so silence stays exact."""
import math
import torch
from torch import nn

KNOTS = torch.tensor([0.03, 0.07, 0.12, 0.2, 0.3, 0.45, 0.65, 0.9, 1.25, 1.7, 2.3, 3.0])
KNOTS = torch.cat([-KNOTS.flip(0), torch.zeros(1), KNOTS])  # odd and even parts both free
ZERO = len(KNOTS) // 2


class Table(nn.Module):
    def __init__(self, knobs, default, drive):
        super().__init__()
        self.drive_raw = nn.Parameter(torch.tensor(math.log(drive)))
        self.register_buffer("default", default)
        self.register_buffer("values", torch.zeros(len(KNOTS), 1 + knobs))  # [knot, 1 + knobs]; row ZERO stays 0
        self.mode = "table"

    def basis(self, x):
        """Hat weights of the two knots around every sample: (lower knot index, upper weight), flat past the ends."""
        d = (x * self.drive_raw.exp()).clamp(KNOTS[0], KNOTS[-1])
        i = (torch.searchsorted(KNOTS, d.detach().contiguous()) - 1).clamp(0, len(KNOTS) - 2)
        return i, (d - KNOTS[i]) / (KNOTS[i + 1] - KNOTS[i])

    def forward(self, x, controls, low_gain, low_alpha, knobs):
        v = self.values @ torch.cat([torch.ones(len(x), 1), self.positions - self.default], 1).T  # [knot, rows]
        i, f = self.basis(x)
        lo, hi = v.T.gather(1, i), v.T.gather(1, i + 1)
        return lo + (hi - lo) * f


@torch.no_grad()
def solve(model, at, xb, pb, skip, target, w, rows=8):
    """The table values that minimise the waveform error weighted by w [pieces, scored samples], through the layers after it."""
    table, n = model.layers[at], len(KNOTS)
    feats, A, b = 1 + pb.shape[1], 0, 0
    for s in range(0, len(xb), rows):
        x, p = xb[s:s + rows], pb[s:s + rows]
        knobs, r = model.knob_controls(p), len(x)
        controls = model.control(x, knobs)
        lg, la = model.control.value("low_input_gain"), model.control.value("low_alpha")
        for layer in model.layers[:at]:
            layer.positions = p
            x = layer(x, controls, lg, la, knobs)
        i, f = table.basis(x)
        hats = torch.zeros(r, n, x.shape[1])
        hats.scatter_add_(1, i.unsqueeze(1), (1 - f).unsqueeze(1)); hats.scatter_add_(1, (i + 1).unsqueeze(1), f.unsqueeze(1))
        y = hats.reshape(r * n, -1)
        for layer in model.layers[at + 1:]:
            layer.positions = p.repeat_interleave(n, 0)
            y = layer(y, controls.repeat_interleave(n, 0), lg, la, knobs.repeat_interleave(n, 0))
        y = (y[:, skip:] * model.polarity).reshape(r, n, -1)
        kv = torch.cat([torch.ones(r, 1), p - table.default], 1)
        z = (y.unsqueeze(2) * kv[:, None, :, None]).reshape(r, n * feats, -1).double()
        zw = z * w[s:s + r].double().unsqueeze(1)
        A = A + torch.einsum("rat,rbt->ab", zw, z)
        b = b + torch.einsum("rat,rt->a", zw, target[s:s + r].double())
    keep = torch.ones(n, feats, dtype=torch.bool); keep[ZERO] = False; keep = keep.flatten()
    A, b = A[keep][:, keep], b[keep]
    c = torch.linalg.solve(A + 1e-9 * A.diagonal().mean() * torch.eye(len(b), dtype=A.dtype), b)
    values = torch.zeros(n * feats, dtype=c.dtype); values[keep] = c
    table.values.copy_(values.view(n, feats).float())
