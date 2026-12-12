"""Distance and clearance checks used on both motion transports."""
import math
from numbers import Real
from .preflight import finite

FORWARD_HEAD_YAW_RAD = .24


class MovementInputExpired(ValueError):
    def __init__(self):
        self.details={'cause':'movement_input_expired','source':'8097'}
        super().__init__('8097 速度更新逾時，板端已將移動輸入歸零')


class ClearanceStop(ValueError):
    def __init__(self,reason,details):
        self.details=details
        super().__init__(reason)


class ForwardClearanceStop(ClearanceStop):
    pass


class TurnClearanceStop(ClearanceStop):
    pass


def clearance_matches_face(gap, face_cm, near_cm, advance_cm=0.):
    # The simulated camera returns NumPy real scalars; the board returns JSON numbers.
    def measured(value):
        return isinstance(value,Real) and not isinstance(value,bool) and math.isfinite(value)
    if not measured(gap) or not measured(face_cm):
        return False
    near=min(near_cm,face_cm) if measured(near_cm) else face_cm
    return bool(near-advance_cm-3 <= gap <= face_cm-advance_cm+3)


def corridor_budget_cm(status,remaining_cm):
    """Available travel before an independently observed nearer return."""
    gap,limit=status.get('front_cm'),status.get('stop_m')
    if not status.get('forward_allowed') or not finite(gap) or not finite(limit) or limit<0:
        return 0.
    return max(0.,min(remaining_cm,gap-100*limit-3.))


def check_turn_range(status,requested,turned):
    if status.get('range_source')=='target_and_floor' and status.get('turn_allowed'):
        return  # A search pivot has no forward component and needs no target range.
    gap=status['front_cm']
    details={k:status.get(k) for k in ('front_cm','raw_front_cm','turn_allowed','front_age_s','sensor_age_s','board_reason','profile')}
    details.update(limit_cm=20,requested_deg=requested,turned_deg=round(turned,2))
    if not finite(gap):reason='原地轉向缺少新鮮前方淨距'
    elif gap<=20:reason=f'原地轉向前方淨空 {gap:.2f} cm，需大於 20 cm'
    elif not status.get('turn_allowed'):reason=f'板端禁止轉向，前方淨空 {gap:.2f} cm'
    else:return
    raise TurnClearanceStop(reason,details)


def check_forward_range(status,advance_cm,pulses):
    gap,stop=status['front_cm'],status['stop_m']
    limit=max(22,100*stop+5) if finite(stop) and stop>=0 else None
    details={key:status.get(key) for key in (
        'profile','frame_id','front_cm','raw_front_cm','sensor_age_s','front_age_s','forward_allowed','stop_m','board_reason')}
    details.update(limit_cm=limit,segment_odom_cm=round(advance_cm,2),pulses=pulses)
    if not finite(gap):
        code,reason='range_unavailable','前方 ToF 缺少有效淨距'
        if finite(status.get('sensor_age_s')) and status['sensor_age_s']>.25:
            reason+=f'，感測資料已過 {status["sensor_age_s"]:.2f} 秒'
        elif finite(status.get('front_age_s')) and status['front_age_s']>.9:
            reason+=f'，前方估距已過 {status["front_age_s"]:.2f} 秒'
    elif limit is None:
        code,reason='missing_limit','板端未提供有效停車門檻'
    elif not status['forward_allowed']:
        code,reason='board_blocked',f'板端禁止前進，前方淨空 {gap:.2f} cm'
    elif gap<=limit:
        code,reason='clearance_limit',f'前方淨空 {gap:.2f} cm 已達工作台停車門檻 {limit:.2f} cm'
    else:
        return
    details['cause']=code
    if status.get('board_reason'):reason+='（板端 '+str(status['board_reason'])+'）'
    raise ForwardClearanceStop(reason,details)


def approach_stride(cm,status):
    check_forward_range(status,0,0)
    limit=max(22,100*status['stop_m']+5)
    # forward() allows 3 cm of stopping error and a 1.5 cm odometry deadband.
    budget=status['front_cm']-limit-3
    if budget<=1.5:
        reason=f"前方淨空 {status['front_cm']:.2f} cm，扣除 {limit:g} cm 門檻及 3 cm 停步餘量，無可執行步距"
        raise ForwardClearanceStop(reason,{**status,'limit_cm':limit,'cause':'braking_margin','pulses':0})
    return min(cm,budget)


def face_lateral_cm(used):
    """Lateral distance to the supported part of an already identified surface."""
    rows={}
    grid={}
    for cell in used:
        if not finite(cell.get('left_mm')):continue
        rows.setdefault(cell['row'],[]).append(cell['left_mm'])
        if 'col' in cell and finite(cell.get('front_mm')):
            grid[cell['row'],cell['col']]=cell
    offsets={row:max(0,min(values),-max(values))/10 for row,values in rows.items() if len(values)>=2}
    bands=[max(offset,offsets[row+1]) for row,offset in offsets.items() if row+1 in offsets]
    if bands:return min(bands)

    # A clipped object can leave a single visible column; a low one, a single row.
    # Use only adjacent points already associated with the same target. A vertical
    # strip measures lateral position at the sampled locations, never object width.
    for row,col in grid:
        for dr,dc in ((1,0),(0,1)):
            line=[grid.get((row+k*dr,col+k*dc)) for k in range(3)]
            if not all(line):continue
            depths=[c['front_mm'] for c in line]
            if max(depths)-min(depths)>35:continue
            lateral=[c['left_mm'] for c in line]
            if dr:
                if max(lateral)-min(lateral)>35:continue
                bands.append(max(abs(mm) for mm in lateral)/10)
            else:
                bands.append(max(0,min(lateral),-max(lateral))/10)
    return min(bands,default=None)


def nearest_face_cm(cells):
    """Nearest pair of adjacent returns on the already associated visible face."""
    values={(row,col):depth for row,col,depth in cells if finite(depth)}
    pairs=[]
    for (row,col),depth in values.items():
        for neighbor in ((row+1,col),(row,col+1)):
            other=values.get(neighbor)
            if other is not None and abs(depth-other)<=4.5:
                pairs.append((depth+other)/2)
    return min(pairs,default=None)
