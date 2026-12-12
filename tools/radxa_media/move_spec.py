"""Shared PC/board movement quantities. Units are never silently truncated."""
import math

MAX_TURN_DEGREES = 1800
MAX_MOTION_SECONDS = 60.
TURN_SPEED = 1.5  # Native padd --max-angular default, rad/s at full stick.


def movement_spec(args):
    keys = [k for k in ('steps', 'duration_s', 'degrees', 'turns') if k in args]
    if len(keys) > 1:
        raise ValueError('步數、秒數、角度、圈數每次只能指定一種')
    unit = keys[0] if keys else 'steps'
    value = args.get(unit, 1)
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Invalid movement quantity')
    turning = args.get('direction') in ('turn_left', 'turn_right')
    if unit == 'steps':
        if type(value) is not int or not 1 <= value <= 20:
            raise ValueError('步數須為 1–20 的整數')
        return dict(duration=.5+.5*value, unit=unit, requested=value, target_radians=None)
    if unit == 'duration_s':
        if not .2 <= value <= 20:
            raise ValueError('移動秒數須為 0.2–20 秒')
        return dict(duration=float(value), unit=unit, requested=value, target_radians=None)
    if not turning:
        raise ValueError('角度與圈數只適用身體左轉／右轉')
    degrees = value*360 if unit == 'turns' else value
    if not 1 <= degrees <= MAX_TURN_DEGREES:
        raise ValueError('轉角須為 1–1800 度，最多五圈')
    amount = args.get('amount', .5)
    if type(amount) not in (int, float) or not math.isfinite(amount) or not 0 <= amount <= 1:
        raise ValueError('Invalid amount')
    target = math.radians(degrees)
    # Command rate is a policy input, not measured chassis angular velocity.
    # Allow a conservative initial budget; fresh heading progress can extend it.
    return dict(duration=min(MAX_MOTION_SECONDS, 3+target/.2), unit=unit,
                requested=value, target_radians=target)


def validate_radxa_action(value):
    from server import validate_action, normalize_action
    if not isinstance(value, dict):
        raise ValueError('Expected action object')
    extra = {k: value[k] for k in ('degrees', 'turns') if k in value}
    base = {k: v for k, v in value.items() if k not in extra}
    args = {**validate_action(normalize_action(base)), **extra}
    if extra and args['action'] != 'move':
        raise ValueError('角度／圈數只用於 move')
    if args['action'] == 'move':
        movement_spec(args)
    return args
