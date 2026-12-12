"""Explicit, bounded command-unit transfer; no gait weights or joint gains change.

Gain 1 is the original runtime EMA. Larger gains are simulation hypotheses until
the complete navigation evaluation passes; they must not silently reach hardware.
"""
import torch


def filtered_native_command(previous, requested, gain, cap, stop):
    target = (requested * gain).clamp(-cap, cap)
    filtered = previous + .2 * (target - previous)
    return torch.where(stop[:, None], torch.zeros_like(filtered), filtered)
