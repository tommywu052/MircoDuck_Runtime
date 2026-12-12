"""Offline candidate runtime contract. No robot connection or motor dispatch.

Explicit capture is necessary: a zero command from ToF braking or startup must
not be mistaken for arrival. Matches arrival_stand_sim's two selection inputs.
prepare_native_handoff.py implements this contract in an isolated robotd build;
installation is a separate step and requires a supported, paused robot.
"""
import numpy as np


def select_mode(*, phase, arrival_captured, delivered, owner_current):
    command = np.asarray(delivered, dtype=np.float32)
    if command.shape != (3,) or not np.isfinite(command).all():
        raise ValueError('Expected finite delivered command')
    if type(arrival_captured) is not bool or type(owner_current) is not bool:
        raise ValueError('Capture and ownership must be explicit booleans')
    if not owner_current or phase in ('holding', 'stopped', 'idle'):
        # No low-level output is authorized. A future native adapter must handle
        # its own pause/ownership transition; do not invent a motor command here.
        return None
    if phase not in ('moving', 'settling', 'arrived', 'settled_outside_goal'):
        raise ValueError('Unknown controller phase')
    if arrival_captured and phase == 'moving':
        raise ValueError('Moving state cannot claim captured arrival')
    if not arrival_captured and phase != 'moving':
        raise ValueError('Settling requires explicit capture')
    # Use the finally delivered twist, not the PC proposal before braking.
    return 'stand' if arrival_captured and not command.any() else 'walk'


class CandidateHandoff:
    def __init__(self, walk, stand):
        self.actors = {'walk': walk, 'stand': stand}

    def step(self, observation, **contract):
        mode = select_mode(**contract)
        if mode is None:
            return dict(mode='external_hold', action=None, motor_commands_sent=0)
        obs = np.asarray(observation, dtype=np.float32)
        if obs.shape != (61,) or not np.isfinite(obs).all():
            raise ValueError('Expected complete 61-D measured observation')
        if not np.array_equal(obs[48:51], np.asarray(contract['delivered'], dtype=np.float32)):
            raise ValueError('Observation must contain actually delivered command')
        action = np.asarray(self.actors[mode](obs), dtype=np.float32)
        if action.shape != (14,) or not np.isfinite(action).all():
            raise ValueError('Invalid low-level model output')
        return dict(mode=mode, action=action.tolist(), motor_commands_sent=0)
