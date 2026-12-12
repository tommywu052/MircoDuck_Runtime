"""Measure a visible target from a second head angle while the feet stay planted."""
import math
import sys
from statistics import median

PITCH_LIMITS_DEG = (3., 12.)


def field_box_cells(sample):
    box=sample.get('box')
    if not box:return []
    l,t,r,b=box
    return [[p['row'],p['col'],p['tof_mm']] for p in sample.get('cells',[])
            if p.get('front_mm',0)>0 and l<=p['u']/(sample['width']-1)<=r
            and t<=p['v']/(sample['height']-1)<=b]


def box_cells(frame,box):
    if 'box_cells' in frame:return frame['box_cells']
    if not box:return []
    l,t,r,b=box
    return [[i//8,i%8,mm] for i,mm in enumerate(frame.get('tof_mm',[])) if mm and mm>0
            and l<=(i%8+.5)/8<=r and t<=(i//8+.5)/8<=b]


def box_angles(frame, box):
    from object_skill import FOV
    left, top, right, bottom = box
    tan_x, tan_y = frame.get('rgb_half_fov_tan') or (FOV, .75 * FOV)
    return math.atan((1-left-right)*tan_x), math.atan((1-top-bottom)*tan_y)


def range_column(frame, box, tried):
    """Aim a narrow target at working zones. Their *old* depths never range the target."""
    grid = {(row,col):(u,v) for row,col,u,v in frame.get('projected_tof',())}
    left, top, right, bottom = box
    cx, cy = (left+right)/2, (top+bottom)/2
    spacings = [abs(u-grid[row,col+1][0]) for (row,col),(u,v) in grid.items()
                if (row,col+1) in grid]
    if not spacings:
        return None
    spacing=median(spacings)
    if not spacing or right-left > 2.5*spacing:
        return None
    options = []
    for (row,col),(u,v) in grid.items():
        if col in tried or (row+1,col) not in grid:
            continue
        nu,nv = grid[row+1,col]
        # Avoid the silhouette boundary, including the support under the object.
        height=bottom-top
        inside=top+.08*height <= v < nv <= bottom-.15*height
        # If the object blocks depth, usable neighbouring rays can lie above
        # its rim. Move the rim onto them only when the whole box will still fit.
        near_rim=top-.55*height <= v < nv <= top+.45*height
        shift=v-(top+.15*height)
        if not (inside or near_rim) or top+shift<.05 or bottom+shift>.95:
            continue
        x,y = (u+nu)/2,(v+nv)/2
        margin=(right-left)/2+spacing/2
        if abs(x-cx) < spacing/2 or not margin < x < 1-margin:
            continue
        options.append((not inside,abs(x-cx),abs(y-cy),row,col,x))
    if options:
        _,_,_,row,col,x = min(options)
        return row,col,x


def stationary(origin, pose):
    return (not pose.get('down') and not pose.get('fallen')
            and math.hypot(pose['x']-origin['x'],pose['y']-origin['y']) <= .01
            and abs(math.remainder(pose['yaw']-origin['yaw'],360.)) <= 2.)


def shift_in_view(bounds, half_fov_tan, delta):
    """Project both outline edges after a measured head rotation."""
    shifted=[(1-math.tan(math.atan((1-2*x)*half_fov_tan)-delta)/half_fov_tan)/2 for x in bounds]
    margin=min(.05,max(0.,min(bounds[0],1-bounds[1])))
    return margin-1e-6 <= shifted[0] < shifted[1] <= 1-margin+1e-6


async def aim_zone(robot, origin, pose, frame, box, column, yaw, pitch, record):
    """Close the loop on actual head travel while keeping the whole silhouette visible."""
    left,top,right,bottom=box
    tan_x,tan_y=frame['rgb_half_fov_tan']
    row,col,x=column
    grid={(r,c):(u,v) for r,c,u,v in frame['projected_tof']}
    # The upper part can return depth when the middle of a narrow object does not.
    y=grid[row,col][1]
    def bearing(v,tan):return math.atan((1-2*v)*tan)
    target=[bearing((left+right)/2,tan_x)-bearing(x,tan_x),
            bearing(top+.15*(bottom-top),tan_y)-bearing(y,tan_y)]
    head=pose['head_rad']
    start=[head[2], head[1]]
    cmd=[yaw,pitch]
    delta=[0.,0.]
    def inputs(c):return dict(head_yaw=c[0],head_pitch=c[1],neck_pitch=0.,head_roll=0.)
    for _ in range(8):
        residual=[a-b for a,b in zip(target,delta)]
        if max(map(abs,residual)) <= math.radians(1.5):break
        next_cmd=[c if abs(e)<=math.radians(1.5) else max(-.5,min(.5,c+max(-.06,min(.06,e))))
                  for c,e in zip(cmd,residual)]
        if next_cmd==cmd:break
        ack=await robot.use('native.head',inputs(next_cmd))
        if not ack['receipt'].get('ok') or not stationary(origin,ack['pose']):return None
        head=ack['pose']['head_rad']
        actual=[head[2]-start[0],head[1]-start[1]]
        if not (shift_in_view((left,right),tan_x,actual[0]) and shift_in_view((top,bottom),tan_y,actual[1])):
            ack=await robot.use('native.head',inputs(cmd))
            if not ack['receipt'].get('ok') or not stationary(origin,ack['pose']):return None
            restored=ack['pose']['head_rad']
            delta=[restored[2]-start[0],restored[1]-start[1]]
            if not (shift_in_view((left,right),tan_x,delta[0]) and shift_in_view((top,bottom),tan_y,delta[1])):return None
            break
        cmd,delta=next_cmd,actual
    record('view_replan',phase='head_range_aim',t=pose['t'],frame=frame['frame_id'],
           aim_zones=[[row,col],[row+1,col]],yaw_command=cmd[0],pitch_command=cmd[1],
           requested_deg=[round(math.degrees(v),2) for v in target],
           measured_deg=[round(math.degrees(v),2) for v in delta],
           reason=f'保持目標完整入鏡，原地對準 R{row+1}C{col+1}、R{row+2}C{col+1}；實測頭部左右 {math.degrees(delta[0]):+.1f}°、上下 {math.degrees(delta[1]):+.1f}°')
    return cmd


async def reframe(robot, record, ground, target, frame, pose, candidate, anchor=None, *, carton=True):
    from object_search import synchronized
    from semantic_approach import UnusableExposure, assess_grounding

    source = frame['frame_id']
    origin = await robot.hold(.32)
    if not stationary(pose, origin) or not synchronized(frame):
        return None
    hint = candidate
    current=pose.get('head_input') or [0.]*4
    pitch,yaw=current[1:3]
    used_rgb, used_depth = {source}, {frame['tof_frame_id']}
    tried_columns = set()
    result = None
    def trace(f,p,raw,surface,phase,why):
        cells=(surface or {}).get('target_cells',[])
        grid='、'.join(f'R{r+1}C{c+1}' for r,c in cells) or '無'
        record('view_replan',phase=phase,t=p['t'],source_frame=source,frame=f.get('frame_id'),
               tof_frame=f.get('tof_frame_id'),box=raw.get('box'),target_cells=cells,
               box_cells=box_cells(f,raw.get('box')),
               yaw_command=yaw,pitch_command=pitch,pose=[p['x'],p['y'],p['yaw']],
               shift_cm=round(100*math.hypot(p['x']-origin['x'],p['y']-origin['y']),3),
               turn_deg=round(math.remainder(p['yaw']-origin['yaw'],360.),3),
               head_rad=p.get('head_rad'),reason=f'{why}；採用 {grid}')
    def command(y,p):
        return dict(head_yaw=y,head_pitch=p,neck_pitch=0.,head_roll=0.)
    trace(frame,pose,hint,None,'head_range_start',f'已看見{target}，依辨識框轉頭補拍，機身保持站穩')
    try:
        for limit in PITCH_LIMITS_DEG:
            dx,dy=box_angles(frame,hint['box'])
            column=range_column(frame,hint['box'],tried_columns) if frame.get('rgb_half_fov_tan') else None
            if column and len(pose.get('head_rad') or [])>=3:
                tried_columns.add(column[1])
                reached=await aim_zone(robot,origin,pose,frame,hint['box'],column,yaw,pitch,record)
                if reached is None:break
                yaw,pitch=reached
            else:
                yaw=max(-.35,min(.35,yaw+dx))
                pitch=max(-.35,min(.35,pitch+max(-math.radians(limit),min(math.radians(limit),dy))))
                ack=await robot.use('native.head',command(yaw,pitch))
                if not ack['receipt'].get('ok') or not stationary(origin,ack['pose']):break
            try:
                shot=await robot.use('vision.observe',{'view':'current'})
            except UnusableExposure as exc:
                record('view_replan',phase='head_range_invalid',source_frame=source,reason=str(exc))
                break  # The last measured box belongs to the previous head pose.
            frame,pose=shot['receipt'],shot['pose']
            if (not frame.get('ok') or not stationary(origin,pose) or not synchronized(frame)
                    or frame['frame_id'] in used_rgb or frame['tof_frame_id'] in used_depth):
                trace(frame,pose,{},None,'head_range_invalid','補拍缺少穩定姿態或獨立的新影格')
                break
            used_rgb.add(frame['frame_id'])
            used_depth.add(frame['tof_frame_id'])
            raw=await ground(frame['frame_id'],target,anchor is not None,role='fast' if record.vision_confirm else 'manual',
                             reason='原地轉頭後複核目標和同步 ToF',view='current',reference_frame=source)
            surface,why,_=assess_grounding(raw,frame,pose,anchor,carton=carton)
            if not surface and frame.get('range_rejection'):why=frame['range_rejection']
            trace(frame,pose,raw,surface,'head_range_capture',why)
            if surface:
                result=frame,pose,raw,surface
                break
            if not raw.get('found') or not raw.get('box') or raw.get('confidence',0)<.55:break
            hint=raw
    finally:
        primary=sys.exc_info()[1]
        try:
            neutral=await robot.use('native.head',command(0.,0.))
            if not neutral['receipt'].get('ok') or not stationary(origin,neutral['pose']):
                raise ValueError('未確認原地站穩')
        except (ValueError,ConnectionError,TimeoutError) as exc:
            outcome=(f'影格 #{frame["frame_id"]} 已取得目標前緣距離 {result[3]["gap_cm"]:.2f} cm'
                     if result else '已補拍，仍缺少可確認目標表面的 ToF')
            message=f'{outcome}；補拍後未確認頭部回正：{exc}'
            record('view_replan',phase='head_range_neutral_failed',frame=frame['frame_id'],reason=message)
            if primary is None:raise UnusableExposure(message) from exc
    return result
