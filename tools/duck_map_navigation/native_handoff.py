"""Board-side dispatch contract; stdlib only, no inference or hardware access."""
import math


def navigation_dispatch(reply, delivered):
    phase, captured = reply['phase'], reply['arrival_captured']
    if type(captured) is not bool:
        raise ValueError('Navigation capture must be explicit')
    if (len(delivered) != 3 or any(type(v) not in (int, float) or not math.isfinite(v)
                                 for v in delivered)):
        raise ValueError('Invalid delivered navigation command')
    if phase in ('holding', 'stopped', 'idle'):
        return 'robot.stop', {}
    if phase not in ('moving', 'settling', 'arrived', 'settled_outside_goal'):
        raise ValueError('Unknown navigation phase')
    if captured != (phase != 'moving'):
        raise ValueError('Navigation phase and captured arrival disagree')
    if captured and any(delivered):
        raise ValueError('Captured arrival cannot request motion')
    return 'robot.move', dict(vx=delivered[0], vy=delivered[1], vyaw=delivered[2],
                             navigation_capture=captured)
