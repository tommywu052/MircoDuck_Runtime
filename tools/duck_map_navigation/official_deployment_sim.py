"""Evaluation-only reproduction of upstream nav_pad.py's default final limits.

Training rewards, actor and collision termination are unchanged. This explicitly
does not model a real network/body-state watchdog or certify hardware safety.
"""
import torch


def deployment_limits(commands, ranges, ages, brake=True):
    cap = commands.new_tensor([.15, .05, .75])
    sent = commands.clamp(-cap, cap)
    sent = torch.where((ages > .25)[:, None], 0., sent)
    grid = ranges.reshape(-1, 8, 8)[:, :6, 2:6]
    valid = torch.isfinite(grid) & (grid >= .12) & (grid <= 4.)
    nearest = torch.where(valid, grid, float('inf')).flatten(1).amin(1)
    stop = (nearest < .20) if brake else torch.zeros_like(nearest, dtype=torch.bool)
    sent[:, :2] = torch.where(stop[:, None], 0., sent[:, :2])
    return sent, stop


def install_profile(cfg, profile):
    from isaaclab_tasks.contrib.microduck_obstacle.mdp.actions import MicroDuckWalkingAction

    class DeploymentAction(MicroDuckWalkingAction):
        def __init__(self, config, env):
            super().__init__(config, env)
            self.deployment_brake_steps = 0
            self.deployment_total_steps = 0

        def process_actions(self, actions):
            super().process_actions(actions)
            sensor = self._env.scene['head_tof']
            sent, stop = deployment_limits(self._raw_actions, sensor.observation,
                                           sensor.sample_age, brake=profile == 'official-brake')
            self._raw_actions.copy_(sent)
            self.deployment_brake_steps += int(stop.sum())
            self.deployment_total_steps += self.num_envs

    # The real deployment caps the request before policy inference as well.
    cfg.commands.base_velocity.ranges.lin_vel_x = (0., .15)
    cfg.commands.base_velocity.forward_min_speed = .15
    cfg.commands.base_velocity.ranges.lin_vel_y = (-.05, .05)
    cfg.actions.joint_pos.class_type = DeploymentAction
