# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause
# Extracted without formula changes from scripts/deploy/microduck_tof_nav/nav_pad.py
# isaac-sim/IsaacLab commit 802b8d5daa12b42c48ee205de506a07b08d412c1.
# Only constants and residual processing are vendored; no SSH/gamepad lifecycle code.
import numpy as np

OBS_LEN = 1343
MOUTH_INDEX = 9  # robotd reports 15 joints; the policy uses 14
DEFAULT_POSE = np.array(
    [
        0.0,
        -0.0873,
        -0.4579,
        -0.0049,
        0.4530,  # left leg
        0.3491,
        0.3491,
        0.0,
        0.0,  # neck / head
        0.0,
        0.0873,
        0.4579,
        0.0049,
        -0.4530,
    ],  # right leg
    dtype=np.float32,
)
TOF_HISTORY, TOF_ZONES = 10, 64
TOF_VALID_STATUS = {5, 9}  # VL53L5CX target status codes for a valid range
TOF_MIN_M, TOF_MAX_M = 0.12, 4.0  # readings outside this count as invalid
TOF_MAX_AGE_S = 0.25  # older than this and the command is zeroed
CMD_LIMITS = np.array([0.35, 0.12, 0.75], np.float32)
CMD_SLEW = np.array([1.0, 1.0, 3.0], np.float32)  # per second

def command_from_action(action, requested, prev_applied, have_tof, tof_age, dt):
    """The training command processing: residual on top of the request, limits, slew, speed cap."""
    if not all(np.isfinite(x).all() for x in (action, requested, prev_applied)):
        raise ValueError("Non-finite action or velocity command")
    cmd = requested + np.clip(action, -1.0, 1.0) * CMD_LIMITS
    cmd = np.clip(cmd, [0.0, -CMD_LIMITS[1], -CMD_LIMITS[2]], CMD_LIMITS)
    req_speed, speed = np.linalg.norm(requested[:2]), max(np.linalg.norm(cmd[:2]), 1e-6)
    cmd[:2] *= min(req_speed / speed, 1.0)  # never faster than you asked
    cmd = prev_applied + np.clip(cmd - prev_applied, -CMD_SLEW * dt, CMD_SLEW * dt)
    cmd[1] = np.clip(cmd[1], -0.35 * cmd[0], 0.35 * cmd[0])
    if not requested.any() or not have_tof or tof_age > TOF_MAX_AGE_S:
        cmd[:] = 0.0
    return cmd.astype(np.float32)
