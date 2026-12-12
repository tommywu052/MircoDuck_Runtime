"""Explicit evaluation-only speed matching for the unmodified official gait."""
from isaaclab_tasks.contrib.microduck_obstacle.mdp.actions import MicroDuckWalkingAction


class MatchedSpeedAction(MicroDuckWalkingAction):
    def process_actions(self,actions):
        super().process_actions(actions)
        limits=self._raw_actions.new_tensor([.15,.05,.75])
        self._raw_actions.copy_(self._raw_actions.clamp(-limits,limits))


def match_official_speed(cfg):
    from isaac_proven_navigation import ProvenGoalCommand
    cfg.commands.base_velocity.class_type=ProvenGoalCommand
    cfg.actions.joint_pos.class_type=MatchedSpeedAction
