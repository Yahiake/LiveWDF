"""Minimum-phase band-limited step and ramp residuals (Brandt 2001 minBLEP; the ramp is its running integral) and the
vectorised scatter of corrections at fractional event times, shared by the oscillator, sync and pulse modules.
The filter's low-frequency lag DELAY (samples) is applied to the naive waveform too (evaluate it at phase cum - DELAY*inc),
so both residuals end at zero inside the table. An event at time n-1+d (d in (0,1]) with jump h and slope change m (volts
per sample) adds h*S(tau) + m*A(tau) to samples n.. with tau = sample - (n-1+d)."""
import numpy as np
import torch

TAPS, OVER = 32, 64


def _tables(cutoff=0.92):
    n = TAPS * OVER
    t = (np.arange(n) - n / 2) / OVER
    h = np.sinc(cutoff * t) * cutoff * np.kaiser(n, 9.0)
    spec = np.fft.fft(h, 16 * n)
    cep = np.fft.ifft(np.log(np.abs(spec) + 1e-12)).real
    fold = np.zeros_like(cep)
    fold[0], fold[1:len(cep) // 2], fold[len(cep) // 2] = cep[0], 2 * cep[1:len(cep) // 2], cep[len(cep) // 2]
    hmin = np.fft.ifft(np.exp(np.fft.fft(fold))).real[:n]
    step = np.cumsum(hmin) / OVER
    step /= step[-1]
    ramp = np.cumsum(step) / OVER
    tau = np.arange(n) / OVER
    lag = float(tau[-1] - ramp[-1])
    return step, ramp, lag


S_TAB, A_TAB, DELAY = _tables()


def lookup(tab, tau):
    x = (tau * OVER).clamp(0, len(tab) - 1.000001)
    i = x.floor().long()
    w = x - i
    t = torch.as_tensor(tab, dtype=tau.dtype)
    return t[i] * (1 - w) + t[(i + 1).clamp(max=len(tab) - 1)] * w


def scatter(y, b, n, d, h, m):
    """Adds the corrections of events (batch b, first sample n, fraction d, jump h, slope change m) to y [B, N] in place."""
    if len(b) == 0:
        return y
    B, N = y.shape
    k = torch.arange(TAPS, dtype=torch.long)
    idx = n[:, None] + k[None, :]
    tau = (idx - (n[:, None] - 1) - d[:, None]).to(y.dtype)
    corr = h[:, None] * (lookup(S_TAB, tau) - (tau >= DELAY).to(tau.dtype)) + m[:, None] * (lookup(A_TAB, tau) - (tau - DELAY).clamp(min=0))
    ok = idx < N
    flat = (b[:, None] * N + idx)[ok]
    y.view(-1).index_add_(0, flat, corr[ok])
    return y


def crossings(cum, level):
    """Upward crossings of cum - level through integers: (batch, sample, fraction, phase increment at that sample)."""
    g = cum - level
    k = torch.floor(g)
    prev = torch.cat([k[:, :1], k[:, :-1]], 1)
    b, n = torch.nonzero(k > prev, as_tuple=True)
    gp = torch.cat([g[:, :1], g[:, :-1]], 1)
    inc = (g - gp)[b, n]
    d = ((k[b, n] - gp[b, n]) / inc).clamp(1e-9, 1.0)
    return b, n, d, inc
