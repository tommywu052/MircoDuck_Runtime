"""Frozen native walk/stand pair and target transform for simulation parity.

Only the high-level obstacle actor may be trained. This module contains no PPO
optimizer, motor access, or new gait weights. Motor-dynamics qualification is
separate from the numerical equivalence checked here.
"""
import torch


def standing_mask(command: torch.Tensor) -> torch.Tensor:
    # Runtime uses Euclidean magnitude, NOT any-nonzero or L1 magnitude.
    return torch.linalg.vector_norm(command, dim=-1, keepdim=True) <= 0.05


class FrozenNativePair(torch.nn.Module):
    def __init__(self, walk, stand, nominal_home, measured_home):
        super().__init__()
        self.walk = walk.eval()
        self.stand = stand.eval()
        for parameter in self.parameters():
            parameter.requires_grad_(False)
        self.register_buffer('home_delta', nominal_home - measured_home)

    def forward(self, observations):
        # Simulator encodes q - nominal; the real controller encodes q - home.
        obs = observations.clone()
        obs[:, 6:20] += self.home_delta
        return torch.where(standing_mask(obs[:, 48:51]), self.stand(obs), self.walk(obs))


def native_targets(actions, command, home, previous, has_previous):
    scale = torch.where(standing_mask(command), 1.0, 0.7)
    target = home + scale * actions
    alpha = torch.tensor([.7]*5 + [.5]*4 + [.7]*5, device=actions.device, dtype=actions.dtype)
    filtered = alpha * target + (1 - alpha) * previous
    return torch.where(has_previous[:, None], filtered, target)
