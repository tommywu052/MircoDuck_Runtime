"""Explicit goal-capture standing handoff, without changing pre-arrival motion.

Uses the same goal-reached signal that already stops the native controller.
No obstacle truth, teleportation, extra braking, or changed success definition.
"""
import torch


class ArrivalStand(torch.nn.Module):
    def __init__(self, walk, stand, mask):
        super().__init__()
        self.walk, self.stand = walk, stand
        self.register_buffer('stand_mask', mask)

    def forward(self, observations):
        return torch.where(self.stand_mask[:, None], self.stand(observations), self.walk(observations))


def install(cfg, path):
    base = cfg.actions.joint_pos.class_type

    class ArrivalStandAction(base):
        def __init__(self, config, env):
            super().__init__(config, env)
            stand = torch.jit.load(str(path), map_location=env.device).eval()
            self.arrival_stand_mask = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
            self.policy = ArrivalStand(self.policy, stand, self.arrival_stand_mask).eval()

        def process_actions(self, actions):
            super().process_actions(actions)
            reached = self._env.command_manager.get_term('base_velocity').destination_reached
            self.arrival_stand_mask.copy_(reached & (self.velocity_commands.abs().sum(-1) == 0))

        def reset(self, env_ids=None):
            super().reset(env_ids)
            if hasattr(self, 'arrival_stand_mask'):
                self.arrival_stand_mask[slice(None) if env_ids is None else env_ids] = False

    cfg.actions.joint_pos.class_type = ArrivalStandAction
