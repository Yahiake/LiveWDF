"""Synth module Lite interface (research/synth-module-lite-contract.md), torch side.

A module sees named audio-rate inputs (volts at its boundary nodes), named knobs (0..1, per sample) and its own state, and
returns named outputs in volts. Tensors are [batch, samples]; parameters are torch Parameters in float64. `export()`
gives the module's profile block (`{"type", "params", "knobs"}`) that the C++ player of the same type reads; `load()`
takes it back. An oscillator also returns its resets as events: tensor [batch, samples] of the step size at the sample
where a reset's fractional time lands (0 elsewhere) plus `fraction`, enough for a synced or sub oscillator."""
import torch

REGISTRY = {}


def register(cls):
    REGISTRY[cls.type] = cls
    return cls


class Module(torch.nn.Module):
    type = ''
    inputs = ()       # names of audio/CV inputs
    knobs = ()        # names of knob inputs, 0..1
    outputs = ()      # names of outputs

    def __init__(self, spec=None):
        super().__init__()
        self.spec = spec or {}

    def reset(self, inputs, knobs):
        """State at the DC operating point for the first sample's inputs and knobs; returns the state object."""
        raise NotImplementedError

    def forward(self, inputs, knobs, state=None):
        """inputs/knobs: dict name -> [B, N] tensors. Returns (outputs dict name -> [B, N], final state)."""
        raise NotImplementedError

    def measure(self, teacher):
        """Optional: set parameters from direct measurements of the Full module (pitch law, envelope times) before any
        gradient fit; `teacher` is the driver's case list with this module's boundary nodes."""

    def export(self):
        return {'type': self.type, 'params': {}, 'knobs': {}}

    def load(self, block):
        raise NotImplementedError


def table(knots, values, x):
    """Piecewise-linear table lookup, clamped at the ends: the knob map form the C++ player uses (VoiceLite.h table())."""
    k = torch.as_tensor(knots, dtype=values.dtype)
    xc = x.clamp(k[0], k[-1])
    i = torch.searchsorted(k, xc.detach().contiguous(), right=True).clamp(1, len(k) - 1)
    x0, x1 = k[i - 1], k[i]
    w = (xc - x0) / (x1 - x0)
    return values[i - 1] * (1 - w) + values[i] * w
