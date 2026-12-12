"""Movement supervision shared by the physics and board I/O adapters."""
import asyncio
import math
import time

from .motion_limits import ClearanceStop, ForwardClearanceStop, MovementInputExpired, approach_stride, check_turn_range, clearance_matches_face, corridor_budget_cm
from .preflight import finite
from .object_motion import ObjectMotionIO
from .moving_face import compare as compare_moving_face


class OdometryDrift(ValueError):
    def __init__(self, along_cm, cross_cm, yaw_rad):
        self.details=dict(advance_cm=round(along_cm,2),cross_track_cm=round(cross_cm,2),
                          heading_error_deg=round(math.degrees(yaw_rad),2),
                          cross_limit_cm=6.,heading_limit_deg=round(math.degrees(.24),2))
        super().__init__(f'里程計偏移：前進 {along_cm:.2f} cm，側移 {cross_cm:+.2f} cm，偏航 {math.degrees(yaw_rad):+.2f}°')


def check_drift(along_cm,cross_cm,yaw_rad):
    if abs(cross_cm)>6 or abs(yaw_rad)>.24:
        raise OdometryDrift(along_cm,cross_cm,yaw_rad)


class GuardedDrive:
    """All adapters report body pose in metres/degrees and navigation clearance in cm."""
    turn_from_current_pose=True

    def __init__(self,backend,io,record):
        self.backend,self.io,self.record=backend,io,record
        self.recent_face_fix=None
        self.straight_origin=None
        self.target_face=None
        self.reacquire_face=False

    @classmethod
    def for_object(cls, backend, io, record, goal_cm=None):
        return cls(backend, ObjectMotionIO(io,goal_cm), record)

    @staticmethod
    def can_follow_face(surface,goal_cm,arrival_band):
        lateral=surface.get('face_lateral_cm')
        return (finite(lateral) and 0<=lateral<=10.5 and math.hypot(goal_cm,lateral)<=goal_cm+arrival_band
                and surface.get('rays',0)>=3)

    @classmethod
    def cruise_bearing(cls,surface,goal,band):
        bearing=surface.get('bearing')
        if (surface.get('forward_steer_limit_deg') and surface.get('gap_cm',0)>goal+12 and finite(bearing)
                and abs(bearing)<=surface['forward_steer_limit_deg'] and surface.get('rays',0)>=3
                and (abs(bearing)>19 or surface.get('face_lateral_cm') is None)):
            return float(bearing)
        if cls.can_follow_face(surface,goal,band):
            # A visible edge can fit the final distance band while the body is
            # still aimed past it. Steer toward that face during the open approach.
            far=surface.get('gap_cm',0)>goal+12
            if finite(bearing) and abs(bearing)<=19 and (surface['face_lateral_cm']>3 or (far and abs(bearing)>6)):
                return float(bearing)
            return 0.
        if (surface.get('rays',0)>=3 and finite(surface.get('face_lateral_cm'))
                and finite(bearing) and abs(bearing)<=19):
            return float(bearing)
        return None

    def set_target_surface(self,surface,pose,goal_cm,arrival_band):
        self.target_face=None
        if isinstance(self.io,ObjectMotionIO):
            self.io.observe_surface(surface,pose,surface.get('source_frame'))
        if self.can_follow_face(surface,goal_cm,arrival_band) or (isinstance(self.io,ObjectMotionIO) and self.io.surface):
            self.target_face=(surface['gap_cm'],surface.get('navigation_face_cm'),pose,goal_cm,arrival_band)

    def __getattr__(self,name):
        return getattr(self.backend,name)

    async def face_heading(self,target,*,settled_tolerance=10.):
        origin=pose=await self.io.pose()
        start_t=last_t=best_t=pose['t']
        last_update=time.monotonic()
        error=math.remainder(target-pose['yaw'],360)
        best=abs(error)
        if best<=7:
            settled=await self.io.hold(.32)
            if not settled.get('down') and not settled.get('fallen') and abs(math.remainder(target-settled['yaw'],360))<=settled_tolerance:return True
            pose=settled
        prepare=getattr(self.io,'prepare_heading',None)
        if prepare:await prepare()
        ticks=0
        reason='已對準'
        recovered=False
        try:
            while True:
                error=math.remainder(target-pose['yaw'],360)
                if not pose.get('ok') or pose.get('down') or pose.get('fallen'):
                    reason='姿態失效';break
                if math.hypot(pose['x']-origin['x'],pose['y']-origin['y'])>.09:
                    reason='原地轉向期間機身位移過大';break
                if abs(error)<=7:break
                if best-abs(error)>=2:
                    best,best_t=abs(error),pose['t']
                if pose['t']<last_t or pose['t']-best_t>2 or pose['t']-start_t>15 or time.monotonic()-last_update>3:
                    reason='里程計未確認轉向持續接近目標';break
                last_t=pose['t']
                try:
                    gate=await self.io.clearance()
                    check_turn_range(gate,error,math.remainder(pose['yaw']-origin['yaw'],360))
                    rate=math.copysign(min(.85,max(.50,abs(error)*.045)),error)
                    pose=await self.io.cruise_tick(dict(vx=0.,vy=0.,vyaw=rate),.10)
                except (MovementInputExpired,ClearanceStop) as exc:
                    cause=exc.details.get('cause')
                    if cause not in ('movement_input_expired','motion_ack_timeout','status_timeout'):
                        raise
                    if recovered:
                        self.record('turn_recovery_exhausted',target_deg=target,cause=cause,
                                    reason='同一轉向再次通訊逾時，停止搜尋')
                        raise
                    # A late command may have moved the body. Confirm a neutral
                    # stop and use the settled odometry against the original goal.
                    pose=await self.io.stop()
                    if pose['t']<=last_t:
                        reason='停穩後缺少更新的里程計';break
                    recovered=True
                    best,best_t=abs(math.remainder(target-pose['yaw'],360)),pose['t']
                    last_update=time.monotonic()
                    self.record('turn_recovery',target_deg=target,settled_deg=pose['yaw'],
                                remaining_deg=math.remainder(target-pose['yaw'],360),cause=cause,
                                reason='逾時已停穩，依實際朝向重算原目標剩餘角度')
                    continue
                if pose['t']>last_t:last_update=time.monotonic()
                ticks+=1
        finally:
            settled=await self.io.stop()
        ok=(reason=='已對準' and settled.get('ok') and not settled.get('down') and not settled.get('fallen')
            and abs(math.remainder(target-settled['yaw'],360))<=settled_tolerance)
        self.record('turn_settled',target_deg=target,start_deg=origin['yaw'],end_deg=settled['yaw'],
                    ticks=ticks,reached=bool(ok),reason=reason if reason!='已對準' or ok else '停穩後超出朝向容差')
        return bool(ok)

    def continuous_match(self,anchor,surface,frame,pose):
        fix=self.recent_face_fix
        if not fix or not surface or not fix['source_xy'] or surface.get('rays',0)<3:return False
        if frame.get('frame_id',-1)<=fix['frame'] or math.dist(anchor,fix['source_xy'])>.12:return False
        dx,dy=pose['x']-fix['x'],pose['y']-fix['y']
        expected=fix['gap_cm']-100*(dx*fix['axis'][0]+dy*fix['axis'][1])
        return math.hypot(dx,dy)<=.15 and abs(surface['gap_cm']-expected)<=4.

    async def follow_face(self, surface, origin, goal, band, *, observation=None):
        """Advance along a confirmed stationary face with an uninterrupted stick command."""
        self.recent_face_fix=None
        offset=self.cruise_bearing(surface,goal,band)
        self.target_face=None
        if offset is None:return None
        self.reacquire_face=False
        start_gap,near=surface['gap_cm'],surface.get('navigation_face_cm')
        yaw=math.radians(origin['yaw']+offset)
        dx_axis,dy_axis=math.cos(yaw),math.sin(yaw)
        pose=origin
        ticks=0
        sample_t=origin['t']
        commanded_s=last_progress_s=0.
        last_telemetry_wall=time.monotonic()
        last_progress=0.
        reason='進入目標附近，停穩複核'
        deviation_since=None
        corridor_end=None
        moving_depth=getattr(self.io,'moving_depth',None)
        cells=surface.get('target_cells') or []
        evidence_enabled=(isinstance(self.io,ObjectMotionIO) and moving_depth and observation
                          and len(observation.get('tof_mm') or [])==64 and len(cells)>=3)
        previous_pair=(observation.get('frame_id'),observation.get('tof_frame_id')) if observation else None
        last_check=shortening=0.
        sample=None
        async def sample_depth():
            reading=await moving_depth()
            # Match the range to its exposure pose when the adapter supplies it.
            at=(reading or {}).get('capture_pose') or await self.io.pose()
            traveled=100*((at['x']-origin['x'])*dx_axis+(at['y']-origin['y'])*dy_axis)
            return reading,traveled,at
        self.straight_origin=None
        self.record('approach_odometry_start',target_cm=goal,initial_gap_cm=start_gap,
                    heading_offset_deg=offset,planned_advance_cm=max(0.,start_gap-goal),
                    source_frame=surface.get('source_frame'),reason='已定位目標表面，依里程計連續接近')
        try:
            while True:
                dx,dy=pose['x']-origin['x'],pose['y']-origin['y']
                advance=100*(dx*dx_axis+dy*dy_axis)
                lateral=100*(-dx*dy_axis+dy*dx_axis)
                heading=math.remainder(math.radians(pose['yaw'])-yaw,2*math.pi)
                remaining=start_gap-advance-shortening-goal
                if remaining<=band:break
                if evidence_enabled and sample is None and advance-last_check>=7:
                    # The gait watchdog must keep receiving updates during this read.
                    sample=asyncio.create_task(sample_depth())
                if isinstance(self.io,ObjectMotionIO) and advance-last_check>=10:
                    evidence=None
                    if sample and sample.done():
                        reading,sample_at,exposure_pose=sample.result()
                        if 0<=advance-sample_at<=4.5:
                            evidence=compare_moving_face(observation,cells,reading,sample_at,previous_pair)
                    if evidence is None:
                        self.reacquire_face=True
                        reason='已走約 10 cm，行進中未確認同一表面，停穩重測'
                        break
                    self.record('moving_target_tof',**evidence,source_frame=observation['frame_id'],
                                odometry_cm=sample_at,checkpoint_cm=advance,
                                reason=f'行進中 ToF #{evidence["tof_frame_id"]}，原目標 {len(evidence["cells"])} 格'
                                       f'確認接近 {evidence["measured_gain_cm"]:.1f} cm，里程計 {sample_at:.1f} cm，繼續走')
                    self.recent_face_fix=dict(source_xy=surface.get('xy'),frame=evidence['frame_id'],
                        x=exposure_pose['x'],y=exposure_pose['y'],
                        axis=(dx_axis,dy_axis),gap_cm=start_gap-evidence['measured_gain_cm'])
                    previous_pair=evidence['frame_id'],evidence['tof_frame_id']
                    # Early arrival relative to odometry can shorten the remaining walk.
                    shortening=max(shortening,evidence['measured_gain_cm']-sample_at)
                    remaining=start_gap-advance-shortening-goal
                    if remaining<=band:break
                    last_check=advance
                    sample=None
                if abs(lateral)>6 or abs(heading)>max(.24,abs(math.radians(offset))+.04):
                    if deviation_since is None:deviation_since=pose['t']
                    if abs(lateral)>8 or abs(heading)>.50 or pose['t']-deviation_since>=.32:
                        raise OdometryDrift(advance,lateral,heading)
                else:deviation_since=None
                if advance>last_progress+.5:
                    last_progress,last_progress_s=advance,commanded_s
                # Stationary head/range checks can advance the posture clock by seconds.
                # Only the time actually spent commanding the gait can establish a stall.
                if (commanded_s-last_progress_s>1.6 or time.monotonic()-last_telemetry_wall>1.6
                        or commanded_s>max(4.,(start_gap-goal)*.35)):
                    raise ClearanceStop('里程計未確認持續接近，停穩後從實際位置重測',
                                        dict(cause='odometry_stalled',advance_cm=advance,ticks=ticks,commanded_s=commanded_s,
                                             without_progress_s=commanded_s-last_progress_s))
                gate=await self.io.clearance()
                gap=gate.get('front_cm')
                if not finite(gap) or not gate.get('forward_allowed'):
                    from .motion_limits import check_forward_range
                    check_forward_range(gate,advance,ticks)
                if not finite(gate.get('stop_m')) or gate['stop_m']<0:
                    raise ForwardClearanceStop('缺少板端停步距離',dict(gate,cause='missing_limit'))
                matched=clearance_matches_face(gap,start_gap,near,advance)
                minimum=max(goal-band,100*gate['stop_m'])
                if matched:
                    corridor_end=None
                    allowed=min(remaining,gap-minimum)
                elif gap>start_gap-advance+3:
                    # The safety ray may see background. It can constrain travel,
                    # but only the initial box range and odometry set the destination.
                    self.reacquire_face=True
                    allowed=min(remaining-band,gap-minimum)
                    reason='依里程計接近已定位的箱面，停穩後用新影格確認距離'
                elif self.can_follow_face(surface,goal,band):
                    allowed=corridor_budget_cm(gate,remaining-band)
                    if corridor_end is None:corridor_end=advance+allowed
                else:
                    allowed=approach_stride(remaining,gate)
                if corridor_end is not None:
                    allowed=min(allowed,corridor_end-advance)
                    if allowed<=1.5:
                        raise ForwardClearanceStop(f'箱面仍在前方，行走淨空 {gap:.2f} cm 已無足夠停步距離',
                                                   dict(gate,cause='corridor_braking',available_cm=allowed,
                                                        stop_cm=100*gate['stop_m'],segment_odom_cm=advance,pulses=ticks,
                                                        estimated_face_cm=start_gap-advance,minimum_stride_cm=1.5))
                # Budget travel through the adapter's longest bounded command.
                # Legacy 8097 has a 450 ms watchdog and 100 ms polling period.
                horizon=gate.get('command_horizon_s',.55)
                if not finite(horizon) or not .10<=horizon<=.55:
                    raise ValueError('缺少有效的速度命令停步時限')
                tick_method=self.io.cruise_tick
                if (matched and corridor_end is None and gate.get('near_horizon_s')==.15
                        and horizon>.15 and allowed-.5<100*.18*horizon):
                    horizon=.15
                    tick_method=self.io.near_cruise_tick
                speed=min(.18,max(0.,allowed-.5)/(100*horizon))
                # Once the gait is underway, it can coast into the measured
                # stopping window. A standing start needs a stronger command.
                coast=ticks and matched and (allowed>1. or (advance>.5 and speed>=.02))
                if speed<.075 and not coast:
                    if corridor_end is not None:
                        raise ForwardClearanceStop('較近回波已用盡可穩定行走的步距，停穩重測',
                                                   dict(gate,cause='corridor_braking',advance_cm=advance))
                    if not ticks and matched and start_gap-goal<=6.:
                        raise ForwardClearanceStop('前方距離可用，但扣除板端停距後不足以起步，停穩重測',
                                                   dict(gate,cause='target_braking',advance_cm=advance,pulses=0))
                    break
                turn_limit=.38 if offset and remaining>12 else .22
                correction=max(-turn_limit,min(turn_limit,-1.4*heading-.025*lateral))
                if offset and abs(heading)>math.radians(7) and not gate.get('turn_allowed'):
                    check_turn_range(gate,offset,math.degrees(heading))
                if abs(correction)>.04 and not gate.get('turn_allowed'):correction=0.
                command=dict(vx=speed,vy=0.,vyaw=correction)
                tick=.10
                pose=await tick_method(command,tick)
                if not pose.get('ok') or pose.get('fallen') or pose.get('down'):
                    raise ValueError('行進中姿態失效')
                if pose['t']<sample_t:raise ValueError('行進中里程計時鐘倒退')
                if pose['t']>sample_t:last_telemetry_wall=time.monotonic()
                commanded_s+=min(tick,pose['t']-sample_t)
                sample_t=pose['t'];ticks+=1
                observed=100*((pose['x']-origin['x'])*dx_axis+(pose['y']-origin['y'])*dy_axis)
                self.record('approach_cruise_sample',command=command,pose=pose,advance_cm=observed,
                            estimated_gap_cm=start_gap-observed,front_cm=gap,frame=gate.get('frame_id'),target_match=matched,
                            range_source=gate.get('range_source'),target_frame=gate.get('target_frame'),
                            scene_front_cm=gate.get('scene_front_cm'),scene_reason=gate.get('scene_reason'))
        finally:
            if sample:sample.cancel()
            try:
                pose=await self.io.stop()
            finally:
                if sample:await asyncio.gather(sample,return_exceptions=True)
        self.record('approach_cruise_end',reason=reason,pose=pose,ticks=ticks,requires_grounding=self.reacquire_face)
        return pose

    async def request(self,name,**args):
        if name!='mission_velocity':return await self.backend.request(name,**args)
        command=args['command']
        vx,vy,wz=(command.get(k,0.) for k in ('vx','vy','vyaw'))
        before=await self.io.pose()
        face,self.target_face=self.target_face,None
        remaining=args['seconds']
        pose=before
        status={}
        straight=vx>0 and vy==0 and abs(wz)<1e-6
        if not straight:self.straight_origin=None
        if straight and self.straight_origin is None:self.straight_origin=before
        origin=self.straight_origin if straight else before
        elapsed=0.
        def verify(p):
            heading=math.radians(origin['yaw'])
            dx,dy=p['x']-origin['x'],p['y']-origin['y']
            along=100*(dx*math.cos(heading)+dy*math.sin(heading))
            lateral=100*(-dx*math.sin(heading)+dy*math.cos(heading))
            actual=math.remainder(math.radians(p['yaw']-origin['yaw']),2*math.pi)
            requested=wz*elapsed
            # A joystick commands a turn, not an exact integrated body angle.
            # The admissible arc includes the initial heading during gait startup.
            yaw=actual-max(min(0.,requested),min(actual,max(0.,requested)))
            if vx>0 and vy==0:check_drift(along,lateral,yaw)
            elif not vx and not vy and math.hypot(dx,dy)>.09:raise OdometryDrift(along,lateral,yaw)
            return along
        try:
            while remaining>1e-6:
                # Check again before extending a pulse. Preserve the board veto even
                # if the VLM associates a more distant return with the target.
                status=await self.io.clearance()
                dt=min(.16,remaining)
                issued=command
                shortened=False
                if vx>0:
                    forward=vx
                    desired=forward*100*dt
                    gap=status.get('front_cm')
                    known_target=False
                    if face and finite(gap) and not vy and (not wz or isinstance(self.io,ObjectMotionIO)) and status.get('forward_allowed') and finite(status.get('stop_m')) and status['stop_m']>=0:
                        surface_cm,near_face_cm,observed_at,goal,band=face
                        heading=math.radians(observed_at['yaw'])
                        travel=100*((pose['x']-observed_at['x'])*math.cos(heading)+(pose['y']-observed_at['y'])*math.sin(heading))
                        known_target=clearance_matches_face(gap,surface_cm,near_face_cm,travel)
                    if known_target:
                        # Stop at the requested face; the board's own minimum and
                        # veto also apply. Use the servo's 120 ms handoff time;
                        # the last approach pulse slows as the remaining gap shrinks.
                        limit=max(100*status['stop_m'],goal-band)
                        # Fit a full control period plus braking into the available
                        # distance. Tiny full-speed pulses cannot start the gait.
                        headroom=gap-limit
                        if headroom>0:
                            forward=min(vx,headroom/(100*(dt+.12)))
                            issued=dict(command,vx=forward)
                            desired=forward*100*dt
                        reserve=min(3.,100*.12*max(forward,pose['speed_mps']))
                        allowed=min(desired,gap-limit-reserve,surface_cm-travel-goal)
                        if allowed<=0:
                            raise ForwardClearanceStop('已到確認目標表面或板端的停步餘量，需停穩重測',
                                dict(cause='target_braking',front_cm=gap,limit_cm=limit,target_cm=goal))
                    else:allowed=approach_stride(desired,status)
                    shortened=allowed<desired-1e-6
                    dt=allowed/(forward*100)
                if wz and (not vx or not status.get('turn_allowed')):
                    check_turn_range(status,math.degrees(wz*remaining),0)
                if (vx<0 or vy!=0) and not status.get('other_directions_clear'):
                    raise ClearanceStop('缺少該移動方向的淨空讀值',status)
                if dt<.02:
                    # Both transports stop and reobserve below one 20 ms control tick.
                    break
                pose=await self.io.velocity(issued,dt)
                if not pose.get('ok') or pose.get('down') or pose.get('fallen'):
                    raise ValueError(pose.get('error') or '姿態回報未確認')
                elapsed+=dt
                self.record('motion_sample',command=issued,seconds=dt,pose=pose,start_pose=origin,
                            clearance_cm=status.get('front_cm'),frame=status.get('frame_id'))
                verify(pose)
                remaining=0 if shortened else remaining-dt
            pose=await self.io.finish_velocity(pose)
            if verify(pose)>=12:self.straight_origin=None
            return pose
        except (ClearanceStop,OdometryDrift) as exc:
            self.straight_origin=None
            self.record('approach_interrupted',reason=str(exc),evidence=exc.details,pose=pose,start_pose=origin)
            stopped=await self.io.stop()
            if isinstance(exc,ForwardClearanceStop) and exc.details.get('cause') in ('board_blocked','range_unavailable'):
                # A scalar minimum can refer to the same remembered return for
                # 1.5 s. Count distinct sensor frames, never consecutive HTTP polls.
                deadline=time.monotonic()+2.5
                last=status.get('frame_id')
                window=[]
                clears=0
                while time.monotonic()<deadline:
                    await self.io.hold(.10)
                    try:sample=await self.io.clearance()
                    except ValueError as failed_check:
                        exc.details['recheck_error']=str(failed_check)
                        break
                    seq=sample.get('frame_id')
                    if seq is None:break
                    if last is not None and seq<last:break
                    if seq==last:continue
                    last=seq
                    valid=sample.get('forward_allowed') and finite(sample.get('front_cm'))
                    clears=clears+1 if valid else 0
                    window.append(dict(seq=seq,gap_cm=sample.get('front_cm'),permitted=bool(valid)))
                    if clears>=2:break
                exc.details.update(stationary_navigation=window,board_clear_confirmed=clears>=2)
            if isinstance(exc,OdometryDrift):
                try:verify(stopped)
                except OdometryDrift as residual:
                    exc.details['settled_within_limits']=False
                    exc.details['settled_drift']=residual.details
                else:exc.details['settled_within_limits']=True
                exc.details['settled_yaw_change_deg']=round(math.remainder(stopped['yaw']-origin['yaw'],360),2)
            self.record('approach_stopped',reason=str(exc),pose=stopped,evidence=exc.details)
            raise
        except BaseException:
            await self.io.stop()
            raise
