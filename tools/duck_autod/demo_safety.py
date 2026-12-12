"""Autonomous-only IMU-paired ToF gate; navigation's manual policy is unchanged."""
import math

STOP_M=.15
MAX_FRONT_AGE_S=.9
MAX_SENSOR_AGE_S=.25

def assess(o):
    age=o.get('age_s');sensor=o.get('sensor_age_s',0.)
    fresh=bool(o.get('fresh')) and isinstance(age,(float,int)) and math.isfinite(age) and 0<=age<=MAX_FRONT_AGE_S
    fresh=fresh and isinstance(sensor,(float,int)) and math.isfinite(sensor) and 0<=sensor<=MAX_SENSOR_AGE_S
    gap=o.get('clearance_mm',o.get('nearest_mm'))
    gap=None if gap is None else gap/1000.
    near=o.get('nearby_clearance_m')
    # The estimated all-around turning envelope is diagnostic only. It must
    # not veto the operator-requested escape turn near a frontal obstacle.
    if near is not None and (not isinstance(near,(float,int)) or not math.isfinite(near)):near=None
    valid=gap is None or isinstance(gap,(float,int)) and math.isfinite(gap)
    fresh=fresh and valid
    blocked=gap is not None and gap<=STOP_M
    reason='tof_unseen' if not fresh else 'tof_front_stop' if blocked else 'clear'
    return dict(enabled=True,fresh=fresh,reason=reason,front_gap_m=gap,nearby_clearance_m=near,
                stop_m=STOP_M,translation_allowed=fresh and not blocked,
                turn_allowed=fresh,body_pose_allowed=fresh and not blocked,
                floor_profile=o.get('floor_profile'),sensor_age_s=sensor,front_age_s=age)

def apply(command,o):
    safety=assess(o);cmd=list(command)
    if not safety['translation_allowed']:cmd[:2]=[0.,0.]
    if not safety['turn_allowed']:cmd[2]=0.
    return cmd,safety
