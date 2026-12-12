"""Map pose -> destination request -> pinned Isaac Lab ToF residual actor.

No hardware access. All timestamps passed to step are from ONE monotonic clock.
The actor never receives simulator ground truth or map pixels. A missing model
is an error, never a substitution by an analytic avoidance controller.
"""
from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from rl_upstream import (OBS_LEN, DEFAULT_POSE, MOUTH_INDEX, TOF_HISTORY,
                         TOF_MIN_M, TOF_MAX_M, TOF_VALID_STATUS, command_from_action)

UPSTREAM = '802b8d5daa12b42c48ee205de506a07b08d412c1'


def vector(value, size, name):
    a = np.asarray(value, dtype=np.float32)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'{name}: expected {size} finite values')
    return a


def relative_goal(pose, goal):
    x, y, yaw = vector(pose, 3, 'map pose')
    gx, gy = vector(goal, 2, 'map goal')
    dx, dy = gx-x, gy-y
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c*dx+s*dy, -s*dx+c*dy], np.float32)


def goal_request(pose, goal, speed=.15, tolerance=.08, slow_distance=.5, minimum_forward_speed=0.):
    """Upstream destination formula; adjustable arrival band for Duck 1.

    Defaults retain the upstream .5 m slowdown. A frozen-gait training profile
    may explicitly supply an approach floor; it must train with the same floor.
    This changes the goal request, never the obstacle actor's braking output.
    """
    if (not 0 < speed <= .2 or tolerance < 0 or slow_distance <= 0
            or not 0 <= minimum_forward_speed <= speed):
        raise ValueError('invalid goal controller parameters')
    local = relative_goal(pose, goal)
    distance = float(np.linalg.norm(local))
    bearing = math.atan2(float(local[1]), float(local[0]))
    approach = max(minimum_forward_speed/speed, min(1., distance/slow_distance))
    request = np.array([speed*max(0., math.cos(bearing))*approach,
                        0., np.clip(1.5*bearing, -.75, .75)], np.float32)
    if distance <= tolerance:
        request[:] = 0
    return request, dict(distance_m=distance, bearing_rad=bearing, relative_goal=local.tolist())


class OnnxActor:
    def __init__(self, model, manifest=None):
        import onnxruntime as ort
        self.model = Path(model)
        self.sha256 = hashlib.sha256(self.model.read_bytes()).hexdigest()
        self.manifest = json.loads(Path(manifest).read_text(encoding='utf-8')) if manifest else {}
        if self.manifest and self.manifest.get('navigation_sha256') != self.sha256:
            raise ValueError('Navigation checkpoint does not match manifest')
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(self.model), options, providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or inputs[0].shape != [1, OBS_LEN] or inputs[0].type != 'tensor(float)':
            raise ValueError('Expected float32 observation [1, 1343]')
        if len(outputs) != 1 or outputs[0].shape != [1, 3]:
            raise ValueError('Expected residual action [1, 3]')
        self.input_name = inputs[0].name

    def __call__(self, obs):
        return vector(self.session.run(None, {self.input_name: obs[None]})[0][0], 3, 'actor output')


class ObservationHistory:
    def __init__(self, excluded=(7, 15, 23)):
        self.excluded = tuple(excluded)
        self.reset()

    def reset(self):
        self.history = deque(maxlen=TOF_HISTORY)
        self.previous_dq = None
        self.previous_action = np.zeros(3, np.float32)
        self.previous_applied = np.zeros(3, np.float32)

    def build(self, state, tof, requested, now):
        q = np.delete(vector(state['q'], 15, 'joint positions'), MOUTH_INDEX)-DEFAULT_POSE
        dq = np.delete(vector(state['dq'], 15, 'joint velocities'), MOUTH_INDEX)
        delayed = dq if self.previous_dq is None else self.previous_dq
        self.previous_dq = dq.copy()
        ranges = vector(tof['mm'], 64, 'raw axial ToF')/1000.
        status = np.asarray(tof['status'])
        if status.shape != (64,):
            raise ValueError('Expected 64 ToF status values')
        valid = np.isin(status, list(TOF_VALID_STATUS)) & (ranges >= TOF_MIN_M) & (ranges <= TOF_MAX_M)
        if 'count' in tof:
            valid &= vector(tof['count'], 64, 'target count') > 0
        valid[list(self.excluded)] = False
        ranges = np.where(valid, ranges, 0.).astype(np.float32)
        age = max(0., now-float(tof['stamp']))
        self.history.append((ranges, valid.astype(np.float32), age))
        while len(self.history) < TOF_HISTORY:
            self.history.appendleft((np.zeros(64, np.float32), np.zeros(64, np.float32), 1.))
        # Each entry is a CONTROL TICK, not a new camera frame. Ages are those
        # seen at each historical tick, exactly as upstream's stack wrapper.
        obs = np.concatenate([vector(state['gyro'], 3, 'body gyro'),
                              vector(state['grav'], 3, 'body gravity'), q, delayed,
                              self.previous_action, requested, np.zeros(10, np.float32),
                              self.previous_applied,
                              *[np.concatenate([r, v]) for r, v, _ in self.history],
                              np.array([a for _, _, a in self.history], np.float32)]).astype(np.float32)
        vector(obs, OBS_LEN, 'policy observation')
        return obs, age


@dataclass
class Settings:
    speed: float = .15
    arrival_m: float = .08
    settled_m: float = .10
    settle_s: float = 2.
    maximum_age_s: float = .25
    resume_s: float = .3
    slow_distance: float = .5
    recapture_attempts: int = 1
    minimum_forward_speed: float = 0.

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for k,v in vars(self).items() if k != 'minimum_forward_speed'):
            raise ValueError('Goal controller settings must be positive and finite')
        if self.speed > .15 or self.settled_m < self.arrival_m or self.maximum_age_s > .25:
            raise ValueError('Unsupported speed, settling tolerance, or freshness setting')
        if not math.isfinite(self.minimum_forward_speed) or not 0 <= self.minimum_forward_speed <= self.speed:
            raise ValueError('Invalid minimum approach speed')


class NavigationController:
    """One persistent destination, including temporary holds and settled arrival."""
    def __init__(self, actor, settings=None):
        self.actor = actor
        self.settings = settings or Settings()
        self.observations = ObservationHistory()
        self.goal = None
        self.previous_t = None
        self.phase = 'idle'
        self.captured_at = None
        self.fresh_since = None
        self.recaptures = 0

    def start(self, goal):
        self.goal = vector(goal, 2, 'goal').tolist()
        self.observations.reset()
        self.previous_t = self.captured_at = self.fresh_since = None
        self.phase = 'moving'
        self.recaptures = 0

    def stop(self):
        self.phase = 'stopped'
        self.observations.previous_applied[:] = 0

    def suspend(self):
        """Board did not complete delivery: retain destination, recheck arrival.

        Even a terminal PC reply may have been lost in transit. Its settling
        interval cannot count as confirmed board-side stopping after a gap.
        """
        if self.goal is not None and self.phase != 'stopped':
            self.phase = 'holding'
            self.fresh_since = self.captured_at = self.previous_t = None
            self.observations.reset()

    def applied(self, command):
        """Call AFTER the final geometry brake and successful command dispatch."""
        self.observations.previous_applied = vector(command, 3, 'applied command').copy()

    def step(self, pose, state, tof, now, pose_stamp, localization_ok=True, target=None):
        cfg = self.settings
        if not math.isfinite(now) or not math.isfinite(pose_stamp):
            raise ValueError('Non-finite time')
        if self.goal is None:
            raise ValueError('No destination')
        goal_distance = float(np.linalg.norm(relative_goal(pose, self.goal)))
        result = dict(command=[0., 0., 0.], requested=[0., 0., 0.], phase=self.phase,
                      arrival_captured=self.captured_at is not None,
                      goal_distance_m=goal_distance, terminal=self.phase in ('arrived', 'stopped', 'settled_outside_goal'))
        if self.phase == 'stopped':
            return result
        stamps = [float(state['stamp']), float(tof['stamp']), float(pose_stamp)]
        if not all(math.isfinite(s) for s in stamps):
            raise ValueError('Invalid source timestamp')
        fresh = localization_ok and all(-.02 <= now-s <= cfg.maximum_age_s for s in stamps)
        if not fresh:
            self.phase = 'holding'
            self.fresh_since = self.captured_at = None
            self.observations.previous_applied[:] = 0
            self.previous_t = now
            result.update(phase=self.phase, arrival_captured=False, terminal=False,
                          reason='waiting_for_fresh_sensors_or_localization')
            return result
        if result['terminal']:
            return result
        if self.phase == 'holding':
            if self.fresh_since is None:
                self.fresh_since = now
            if now-self.fresh_since < cfg.resume_s:
                result['phase'] = 'holding'
                return result
            self.phase = 'moving'
            self.observations.reset()
        if self.captured_at is not None or goal_distance <= cfg.arrival_m:
            if self.captured_at is None:
                self.captured_at = now
            self.phase = 'settling'
            if now-self.captured_at >= cfg.settle_s:
                # A miss after braking is reported explicitly; no repeated
                # pivot/chase loop around a point that was already captured.
                self.phase = 'arrived' if goal_distance <= cfg.settled_m else 'settled_outside_goal'
                if self.phase == 'settled_outside_goal' and self.recaptures < cfg.recapture_attempts:
                    # Map matching after stopping can invalidate the capture.
                    # Keep the destination and permit one fresh approach after
                    # settling, rather than declaring success or chasing forever.
                    self.recaptures += 1
                    self.captured_at = None
                    self.previous_t = now
                    self.observations.reset()
                    self.phase = 'moving'
            self.observations.previous_applied[:] = 0
            result.update(phase=self.phase, terminal=self.phase in ('arrived', 'settled_outside_goal'),
                          arrival_captured=self.captured_at is not None,
                          recapture_attempts=self.recaptures)
            return result
        request, detail = goal_request(pose, self.goal if target is None else target,
                                        cfg.speed, 0., cfg.slow_distance, cfg.minimum_forward_speed)
        obs, tof_age = self.observations.build(state, tof, request, now)
        action = vector(self.actor(obs), 3, 'residual action')
        dt = .02 if self.previous_t is None else min(.1, max(.01, now-self.previous_t))
        self.previous_t = now
        command = command_from_action(action, request, self.observations.previous_applied, True, tof_age, dt)
        command = np.clip(command, [0., -.05, -.75], [.15, .05, .75])
        self.observations.previous_action = action.copy()
        self.phase = 'moving'
        result.update(command=command.tolist(), requested=request.tolist(), residual=action.tolist(),
                      phase=self.phase, tof_age_s=tof_age, **detail)
        return result


def continuous_target(grid, pose, goal, lookahead=.45):
    """Optional A* guidance with continuous lookahead, not stop/start segments."""
    plan = grid.plan_test_departure(pose[:2], goal)
    return grid.next_leg(plan['points'], maximum=lookahead), plan
