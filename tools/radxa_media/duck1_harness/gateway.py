"""Real controller client. One operator lease per active actuating job."""
import asyncio
import contextlib
import io
import math
import time
from collections import deque

import aiohttp
from PIL import Image
from .mjpeg import camera_frames
from .preflight import GATEWAY, PROFILE, finite, inspect_status

ZERO={'vx':0.,'vy':0.,'vyaw':0.}
SEATED_DIRECTIONS={
    'forward':('scoot_fwd','vx',.15), 'back':('scoot_back','vx',-.15),
    'left':('scoot_left','vy',.15), 'right':('scoot_right','vy',-.15),
    # The board scales yaw by 0.2 and classifies a pure pivot near 0.16 rad/s.
    'turn_left':('scoot_ccw','vyaw',1.), 'turn_right':('scoot_cw','vyaw',-1.),
}


from .motion_limits import (ClearanceStop, ForwardClearanceStop, TurnClearanceStop, MovementInputExpired,
                            approach_stride, check_forward_range, check_turn_range)


class Gateway:
    def __init__(self,http,base=GATEWAY,record=None,profile=PROFILE,rgbd=None):
        self.http,self.base=http,base
        self.profile,self.rgbd=profile,rgbd
        self.record=record
        self.ws=self.reader=self.telemetry=None
        self.received=0.;self.request_id=0;self.pending={};self.dirty=False;self.head_owned=False
        self.input_expired=False
        self.head_reference=None
        self.cup_probe_used=False
        self.neutral_settle_error=None
        self.control_snapshot=False
        self.survey_poses=deque(maxlen=256)

    async def status(self):
        async with self.http.get(self.base+'/api/status',allow_redirects=False,timeout=aiohttp.ClientTimeout(total=5)) as r:
            r.raise_for_status()
            wire=await r.json()
            self.image_range_filter=wire.get('image_range_filter')==1
            self.control_snapshot=wire.get('control_snapshot')==1
            return inspect_status(wire,self.profile)

    async def check(self,control=False):
        status=await self.status()
        if not status['matched'] or (control and not status['ready']):
            raise ValueError('；'.join(status['issues']) or '一號機識別不符')
        return status

    async def moving_clearance(self,control=True):
        if not self.control_snapshot:
            return await self.check(control=control)
        wire=await self.rpc('nooa.control_snapshot')
        status=inspect_status(wire,self.profile)
        if not status['matched'] or not status['ready']:
            raise ValueError('；'.join(status['issues']) or '一號機識別不符')
        return status

    async def wait_for_start_range(self):
        # The board wakes the front sensor after a controller acquires its lease.
        start=time.monotonic()
        while True:
            status=await self.check(control=True)
            if not self.quiet(self.state()):
                raise ValueError('起步測距前必須先停穩')
            elapsed=time.monotonic()-start
            if finite(status['front_cm']):
                result={k:status.get(k) for k in ('front_cm','raw_front_cm','front_age_s','sensor_age_s','forward_allowed',
                                                    'turn_allowed','stop_m','board_reason','profile')}
                return dict(result,wait_s=round(elapsed,3))
            if elapsed>=2.5:
                raise ValueError('接手後等待 2.5 秒仍無新鮮前方 ToF，未送出移動命令')
            await asyncio.sleep(.1)

    async def picture(self):
        async with asyncio.timeout(12), contextlib.aclosing(camera_frames(self)) as frames:
            data,headers=await anext(frames)
            with Image.open(io.BytesIO(data)) as im:
                if im.format!='JPEG' or im.width*im.height>5_000_000:raise ValueError('影格格式無效')
                im.verify()
            return data,headers.get('X-Sequence')

    async def acquire(self):
        await self.check(control=True)
        self.ws=await self.http.ws_connect(self.base+'/ws',origin=self.base,heartbeat=5,max_msg_size=256000)
        self.reader=asyncio.create_task(self.receive())
        await self.rpc('hello',{'api_version':17})
        await self.rpc('robot.subscribe',{'hz':5})
        await self.wait_for(lambda s:True,timeout=3,stable=0)

    async def receive(self):
        try:
            async for msg in self.ws:
                if msg.type!=aiohttp.WSMsgType.TEXT:break
                data=msg.json()
                if data.get('method')=='robot.state':
                    s=data['params']
                    if finite(s.get('t')) and (not self.telemetry or s['t']>self.telemetry['t']):
                        self.telemetry=s;self.received=time.monotonic()
                        stamp=s.get('t_ns') or s.get('mobile_received_ns')
                        if stamp:self.survey_poses.append((stamp,s))
                elif data.get('method')=='mobile.input_expired':
                    # This notification neutralizes the stick; the socket still
                    # owns the controller and must consume stop/neutral replies.
                    self.input_expired=True
                    if self.record:self.record('mobile.input_expired',message=str(MovementInputExpired()))
                elif data.get('id') in self.pending:
                    fut=self.pending[data['id']]
                    if not fut.done():fut.set_result(data)
        finally:
            self.received=0
            for fut in self.pending.values():
                if not fut.done():fut.set_exception(ConnectionError('控制連線已中斷'))

    async def rpc(self,method,params=None,timeout=2):
        if self.ws.closed or self.reader.done():raise ConnectionError('控制權已釋放')
        move=method in ('nooa.move_tick','nooa.near_tick','robot.move')
        neutral=move and params==ZERO
        if self.input_expired and move and not neutral:raise MovementInputExpired()
        self.request_id+=1
        key=self.request_id
        self.pending[key]=fut=asyncio.get_running_loop().create_future()
        start=time.monotonic();accepted=False
        try:
            if move or (method not in ('hello','robot.subscribe') and not method.startswith('nooa.')):self.dirty=True
            await self.ws.send_json(dict(jsonrpc='2.0',id=key,method=method,params=params or {}))
            data=await asyncio.wait_for(fut,timeout)
            result=data.get('result')
            if 'error' in data or not isinstance(result,dict) or result.get('accepted') is False or result.get('ok') is False:
                if move and not neutral and (self.input_expired or '操作訊號曾逾時' in str(data.get('error',''))):
                    self.input_expired=True
                    raise MovementInputExpired()
                raise ValueError(str(data.get('error') or result or '控制器未確認指令')[:220])
            accepted=True
            if neutral:self.input_expired=False
            elif move and self.input_expired:raise MovementInputExpired()
            return result
        finally:
            self.pending.pop(key,None)
            if self.record and method!='nooa.control_snapshot':self.record(method,request_id=key,params=params or {},acknowledged=accepted,
                                       duration_s=round(time.monotonic()-start,3))

    def state(self,*,during_roll=False):
        s=self.telemetry
        if not s or time.monotonic()-self.received>.8 or self.reader.done():raise ValueError('缺少新鮮 robot.state')
        if self.input_expired:raise MovementInputExpired()
        safety=s.get('safety',{})
        if (safety.get('fallen') is not False and not (during_roll and safety.get('fallen') is True)) or safety.get('limp') is not False:
            raise ValueError('已跌倒、卸力或姿態未知')
        return s

    async def wait_for(self,test,timeout=6,stable=.5):
        end=time.monotonic()+timeout
        since=None
        while time.monotonic()<end:
            if not self.telemetry and not self.reader.done():await asyncio.sleep(.04);continue
            s=self.state()
            if test(s):
                if since is None:since=s['t']
                if s['t']-since>=stable:return s
            else:since=None
            await asyncio.sleep(.045)
        raise ValueError('姿態或速度未在期限內達標')

    @staticmethod
    def quiet(s):
        m=s.get('move') or {}
        return all(isinstance(m.get(k),list) and len(m[k])==3 and
                   all(finite(x) and abs(x)<=.015 for x in m[k]) for k in ('applied','requested'))

    async def posture(self,goal):
        s=self.state()
        if s['policy']!=goal:
            if {goal,s['policy']}!={'sit','stand'}:raise ValueError('請先在手柄完成起立並進入穩定站姿')
            if not self.quiet(s):raise ValueError('尚未停步')
            await self.rpc('robot.do',{'skill':'sit_toggle'})
        s=await self.wait_for(lambda v:v['policy']==goal and self.quiet(v) and
            len(v.get('imu',{}).get('gyro',[]))==3 and all(finite(x) and abs(x)<.4 for x in v['imu']['gyro']),timeout=9,stable=.6)
        return dict(policy=s['policy'],board_t=s['t'],evidence='policy + IMU + zero velocity',
                    disposition='standing' if goal=='stand' else 'seated')

    async def head(self,yaw,pitch=0.,*,observation_pitch_half_fov=None,observe_at_measured_pitch=False):
        from .motion_limits import FORWARD_HEAD_YAW_RAD
        # The board can echo a nominal zero as a denormal float.
        yaw=0. if abs(yaw)<1e-9 else yaw
        pitch=0. if abs(pitch)<1e-9 else pitch
        neutral=not (yaw or pitch)
        before=self.state()
        start_t=before['t']
        previous=(before.get('head') or [])[1:3]
        initial=(before.get('joints') or [])[6:8]
        requested=(pitch,yaw)
        changed=[abs(a-b)>1e-6 for a,b in zip(previous,requested)] if all(finite(v) for v in previous) else []
        single_axis=(not neutral and len(changed)==2 and sum(changed)==1 and
                     len(initial)==2 and all(finite(v) for v in initial) and
                     before.get('policy')=='stand' and self.quiet(before) and self.steady_imu(before))
        if not neutral and not self.head_owned:
            s=before
            cmd=s.get('head') or []
            joints=s.get('joints') or []
            self.head_reference=None
            if (s.get('policy')=='stand' and self.quiet(s) and self.steady_imu(s) and
                    len(cmd)==4 and all(finite(v) and abs(v)<.07 for v in cmd) and
                    len(joints)>7 and all(finite(v) for v in joints[6:8]) and abs(joints[7])<=FORWARD_HEAD_YAW_RAD):
                self.head_reference=tuple(joints[6:8])
        self.neutral_settle_error=None
        self.head_owned=True
        await self.rpc('robot.head',dict(head_pitch=pitch,neck_pitch=0.,head_roll=0.,head_yaw=yaw))
        def axis_checks(s):
            echo=(s.get('head') or [])[1:3]
            actual=(s.get('joints') or [])[6:8]
            target=(s.get('targets') or [])[6:8]
            if any(len(v)!=2 or not all(finite(x) for x in v) for v in (echo,actual,target)):
                return ['missing','missing']
            held_ok=(single_axis and s.get('t',0)>start_t and s.get('policy')=='stand'
                     and self.quiet(s) and self.steady_imu(s))
            checks=[]
            for i,command in enumerate(requested):
                tolerance=.07
                if len(changed)==2 and changed[i]:
                    tolerance=min(tolerance,abs(command-previous[i])/2)
                if abs(echo[i]-command)>=tolerance:checks.append('input_mismatch')
                elif abs(actual[i]-target[i])<.09:checks.append('target')
                elif held_ok and not changed[i] and abs(echo[i]-command)<.005 and abs(actual[i]-initial[i])<=.035:
                    checks.append('held')
                else:checks.append('joint_error')
            if 'held' in checks:
                i=changed.index(True)
                travel=target[i]-initial[i]
                if (checks[i]=='target' and abs(travel)>.01 and
                        math.copysign(1,travel)*(actual[i]-initial[i])<min(.009,abs(travel)/2)):
                    checks[i]='no_motion'
            return checks
        steady_view=None
        observed_neutral=False
        def aligned(s):
            nonlocal steady_view,observed_neutral
            observed_neutral=False
            checks=axis_checks(s)
            if 'missing' in checks or 'input_mismatch' in checks:return False
            follows_target=all(c in ('held','target') for c in checks)
            if (observe_at_measured_pitch and checks==['joint_error','target']
                    and (not neutral or abs(s['joints'][7])<=FORWARD_HEAD_YAW_RAD)
                    and s['t']>start_t and s['policy']=='stand' and self.quiet(s) and self.steady_imu(s)):
                # A photograph can be taken at a stable measured pitch. This
                # receipt is for observation only. The requested pitch did not land.
                actual=tuple(s['joints'][6:8])
                if steady_view is None or max(abs(a-b) for a,b in zip(steady_view,actual))>.018:
                    steady_view=actual
                    return False
                return True
            if not neutral:return follows_target
            actual=s['joints']
            if abs(actual[7])>FORWARD_HEAD_YAW_RAD:return False
            at_reference=(self.head_reference is not None and s.get('policy')=='stand' and
                          self.quiet(s) and self.steady_imu(s) and
                          all(abs(a-b)<.09 for a,b in zip(actual[6:8],self.head_reference)))
            if follows_target or at_reference:return True
            # For an observation, the calibrated projector uses measured pitch.
            # Confirm neutral input, forward yaw, and that the original sightline
            # is still in view throughout a stationary interval.
            if (not finite(observation_pitch_half_fov) or self.head_reference is None or
                    not 0<observation_pitch_half_fov<math.pi/2 or
                    abs(actual[6]-self.head_reference[0])>=observation_pitch_half_fov or checks[1]!='target' or
                    max(abs(v) for v in s['head'][1:3])>=.005 or s['t']<=start_t or s.get('policy')!='stand' or
                    not self.quiet(s) or not self.steady_imu(s)):
                steady_view=None
                return False
            if steady_view is None or max(abs(a-b) for a,b in zip(steady_view,actual[6:8]))>.035:
                steady_view=tuple(actual[6:8])
                return False
            observed_neutral=True
            return True
        try:
            s=await self.wait_for(aligned,timeout=3,stable=.25)
        except ValueError as exc:
            s=self.telemetry or {}
            evidence=dict(request_pitch_yaw=[pitch,yaw],start_pitch_yaw_rad=initial,axis_checks=axis_checks(s),echo_pitch_yaw=(s.get('head') or [])[1:3],
                          actual_pitch_yaw_rad=(s.get('joints') or [])[6:8],target_pitch_yaw_rad=(s.get('targets') or [])[6:8],
                          neutral_reference_rad=self.head_reference,policy=s.get('policy'),board_t=s.get('t'))
            why=('頭部回正' if neutral else '轉頭')+f'指令已簽收，但實測姿態未確認（{exc}）。俯仰／左右讀值 {evidence["actual_pitch_yaw_rad"]} rad'
            labels={'missing':'缺少回報','input_mismatch':'輸入未更新','joint_error':'關節未到位','no_motion':'未確認朝指令方向移動'}
            for axis,check in zip(('俯仰','左右'),evidence['axis_checks']):
                if check in labels:why+=f'，{axis}{labels[check]}'
            if neutral:self.neutral_settle_error=why
            if self.record:self.record('head.pose_unconfirmed',**evidence,reason=why)
            raise ValueError(why) from exc
        self.head_owned=bool(yaw or pitch)
        if neutral:self.head_reference=None
        if observed_neutral and self.record:
            self.record('head.view_centered',board_t=s['t'],actual_pitch_yaw_rad=s['joints'][6:8],
                        target_pitch_yaw_rad=s['targets'][6:8],message='左右已回正，俯仰已穩定；使用實測角度投影新影格')
        checks=axis_checks(s)
        if self.record and 'held' in checks:
            self.record('head.pose_verified',board_t=s['t'],request_pitch_yaw=requested,axis_checks=checks,
                        start_pitch_yaw_rad=initial,actual_pitch_yaw_rad=s['joints'][6:8],target_pitch_yaw_rad=s['targets'][6:8],
                        message='轉頭補拍已確認，指令軸到位，另一軸維持轉頭前實測角度')
        partial=observe_at_measured_pitch and checks==['joint_error','target']
        if partial and self.record:
            self.record('head.observed_pose',board_t=s['t'],request_pitch_yaw=requested,actual_pitch_yaw_rad=s['joints'][6:8],
                        target_pitch_yaw_rad=s['targets'][6:8],reason='俯仰未到要求角度，已停穩，依實測姿態取像')
        return dict(yaw_input=yaw,joint_rad=s['joints'][7],target_rad=s['targets'][7],board_t=s['t'],
                    pitch_reached=checks[0]=='target',observed_pitch_rad=s['joints'][6])

    async def observation_head(self,yaw,pitch=0.):
        return await self.head(yaw,pitch,observe_at_measured_pitch=True)

    async def roll_once(self,skill):
        def gravity(s):
            g=s['safety'].get('gravity')
            if not isinstance(g,list) or len(g)!=3 or not all(finite(x) for x in g) or math.hypot(*g)<.5:
                raise ValueError('缺少有效 IMU 重力方向')
            length=math.hypot(*g)
            return [v/length for v in g]
        s=await self.wait_for(lambda v:v['policy']=='stand' and self.quiet(v))
        initial=gravity(s)
        await self.check(control=True)
        await self.rpc('robot.do',{'skill':skill})
        peak=0.;seen=False;fallen=False;steady=None;start=time.monotonic()
        while time.monotonic()-start<12:
            s=self.state(during_roll=True)
            angle=math.degrees(math.acos(max(-1.,min(1.,sum(a*b for a,b in zip(initial,gravity(s)))))))
            peak=max(peak,angle);fallen|=s['safety']['fallen']
            seen|=s['policy'] in ({'roulade'} if skill=='roulade' else {'tumble','tumble_land'})
            gyro=s.get('imu',{}).get('gyro',[])
            upright=(seen and peak>=90 and angle<=18 and not s['safety']['fallen'] and s['policy']=='stand'
                     and self.quiet(s) and len(gyro)==3 and all(finite(v) and abs(v)<.4 for v in gyro))
            if upright:
                if steady is None:steady=s['t']
                if s['t']-steady>=.6:return dict(count=1,disposition='standing',native_policy=skill,peak_tilt_deg=round(peak,1),
                    fall_reported=fallen,recovered_to_stand=fallen,steady_s=round(s['t']-steady,2))
            else:steady=None
            await asyncio.sleep(.04)
        raise ValueError(f'翻身或站穩證據不足，未計次。policy_seen={seen}, peak={peak:.1f}°, fallen={fallen}')

    @staticmethod
    def steady_imu(s):
        gyro=s.get('imu',{}).get('gyro',[])
        return len(gyro)==3 and all(finite(v) and abs(v)<.4 for v in gyro)

    async def native_clip(self,skill):
        await self.wait_for(lambda s:s['policy']=='stand' and self.quiet(s) and self.steady_imu(s))
        await self.check(control=True)
        await self.rpc('robot.do',{'skill':skill})
        def playing(s):
            if s['policy']!=skill:return False
            return not skill.startswith('soma_') or (s.get('soma') or {}).get('phase')=='playing'
        active=await self.wait_for(playing,timeout=8,stable=0)
        end=await self.wait_for(lambda s:s['policy']=='stand' and self.quiet(s) and self.steady_imu(s),
                                timeout=30,stable=.6)
        return dict(native_policy=skill,count=1,active_board_t=active['t'],standing_board_t=end['t'],
                    disposition='standing',evidence='指定策略已執行並交回穩定站姿')

    async def seated_move(self,direction,seconds):
        label,axis,value=SEATED_DIRECTIONS[direction]
        command={**ZERO,axis:value}
        def gate(s):
            g=s.get('seated_gate')
            if not isinstance(g,list) or len(g)!=2 or type(g[0]) is not int:
                raise ValueError('板端沒有回報坐移策略的 seated_gate')
            if g[0]!=0:raise ValueError(f'板端坐移條件未滿足，gate={g[0]}')
        def seated(s):
            if s['policy']!='sit':raise ValueError('坐移需要先進入 sit 坐姿')
            gate(s)
            return self.quiet(s) and self.steady_imu(s)
        # The joystick controller arms on neutral after six seated seconds.
        await self.wait_for(seated,timeout=9,stable=6.)
        initial=await self.check(control=True)
        def clear(s):
            return (s['forward_allowed'] and s['front_cm'] is not None and finite(s['stop_m'])
                    and s['front_cm']>max(22,100*s['stop_m']+5))
        if direction=='forward' and not clear(initial):raise ValueError('前方 ToF 未確認淨空')
        started=time.monotonic();active=None;last=None
        # Poll the calibrated front distance without blocking the joystick heartbeat.
        async def guard_front():
            while True:
                await asyncio.sleep(.15)
                status=await asyncio.wait_for(self.check(control=True),.65)
                if not clear(status):raise ValueError('坐移中前方 ToF 淨空不足')
        guard=asyncio.create_task(guard_front()) if direction=='forward' else None
        try:
            while time.monotonic()-started<seconds+2.5:
                if guard is not None and guard.done():guard.result()
                s=self.state()
                gate(s)
                if direction=='forward':
                    joints=s.get('joints') or []
                    if len(joints)<=7 or not finite(joints[7]) or abs(joints[7])>.24:
                        raise ValueError('坐姿前進前必須確認頭部朝前')
                if s['policy']==label:
                    trial=s.get('seated_trial')
                    if not isinstance(trial,list) or len(trial)!=9 or not all(finite(x) for x in trial):
                        raise ValueError('坐移策略缺少動作遙測')
                    active=s['t'] if active is None else active
                    last=s['t']
                    if last-active>=seconds:break
                else:
                    # A yaw-only command passes through intermediate labels as the
                    # board ramps up. Its trial vector must already match that axis.
                    trial=s.get('seated_trial')
                    turning_up=(axis=='vyaw' and s['policy'] in ('scoot_fwd','scoot_back','scoot_curve')
                                and isinstance(trial,list) and len(trial)==9 and all(finite(x) for x in trial)
                                and math.hypot(trial[0],trial[1])<.002 and 0<trial[2]*value<.16)
                    if active is not None or (s['policy']!='sit' and not turning_up):
                        raise ValueError('坐移策略提前退出或方向不符：'+str(s['policy']))
                    if time.monotonic()-started>1.5:raise ValueError('搖桿已送出，板端未進入指定坐移策略')
                await self.rpc('robot.move',command)
                await asyncio.sleep(.09)
            else:raise ValueError('坐移計時未完成')
        finally:
            if guard is not None:
                guard.cancel()
                await asyncio.gather(guard,return_exceptions=True)
            await self.rpc('robot.move',ZERO)
        end=await self.wait_for(lambda s:s['policy']=='sit' and self.quiet(s) and self.steady_imu(s),
                                timeout=6,stable=.55)
        return dict(native_policy=label,direction=direction,active_s=round(last-active,3),
                    seated_board_t=end['t'],disposition='seated',evidence='坐移策略計時及回中後穩定坐姿')

    async def forward(self,cm,*,slow=False):
        def position(s):
            od=s.get('odom') or {};p=od.get('position')
            if not isinstance(p,list) or len(p)!=3 or not all(finite(v) for v in [*p,od.get('yaw')]):
                raise ValueError('沒有可用的實機里程計')
            return p[0],p[1],od['yaw']
        s=self.state()
        if s['policy']!='stand' or not self.quiet(s):raise ValueError('短程直走需要已啟用的穩定站姿')
        x,y,h=position(s);start=time.monotonic();advance=0.;last_change=start;last_progress=0.
        pulses=0
        def displacement(s):
            px,py,yaw=position(s);dx,dy=px-x,py-y
            along=100*(math.cos(h)*dx+math.sin(h)*dy)
            from .approach_motion import check_drift
            check_drift(along,100*(-math.sin(h)*dx+math.cos(h)*dy),math.remainder(yaw-h,2*math.pi))
            return along
        try:
            while time.monotonic()-start<5+cm*.8:
                check=await self.check(control=True)
                s=self.state()
                if s['policy'] not in ('stand','walk'):raise ValueError('行走策略已切換')
                joints=s.get('joints',[])
                if len(joints)<=7 or not finite(joints[7]) or abs(joints[7])>.24:
                    raise ValueError('前進前必須確認頭部朝前')
                advance=displacement(s)
                if advance>=cm-1.5:break
                check_forward_range(check,advance,pulses)
                if advance>last_progress+.4:
                    last_change=time.monotonic()
                    last_progress=advance
                if time.monotonic()-last_change>1.5:
                    raise ValueError(f'里程計未確認持續前進，目前 {advance:.1f} cm')
                # Renew the same gamepad command while range and odometry remain valid.
                # Writing zero between updates repeatedly takes the physical board out of walk.
                yaw_error=math.remainder(h-position(s)[2],2*math.pi)
                correction=max(-.45,min(.45,2*yaw_error))
                await self.rpc('robot.move',dict(vx=.12 if slow else .25,vy=0.,vyaw=correction))
                pulses+=1
                await asyncio.sleep(.10)
            else:raise ValueError('短程直走逾時')
        finally:
            await self.rpc('robot.move',ZERO)
            await self.rpc('robot.stop')
        s=await self.wait_for(lambda p:self.quiet(p) and p['policy']=='stand')
        advance=displacement(s)
        if abs(advance-cm)>3:raise ValueError(f'停步後里程計 {advance:.1f} cm，未達指定距離')
        return dict(odom_forward_cm=round(advance,2),goal_cm=cm,pulses=pulses)

    async def turn(self,degrees):
        def odom(s):
            od=s.get('odom') or {};p=od.get('position',[])
            if len(p)<2 or not all(finite(x) for x in [od.get('yaw'),*p[:2]]):raise ValueError('缺少轉向里程計')
            return od['yaw'],p[:2]
        s=self.state()
        if s['policy']!='stand' or not self.quiet(s):raise ValueError('轉向需要穩定站姿')
        initial,pos=odom(s);started=time.monotonic();last_change=started;last_angle=0.
        def angle(s):
            yaw,xy=odom(s)
            if math.dist(pos,xy)>.09:raise ValueError('轉向時機身漂移超過 9 cm')
            return math.degrees(math.remainder(yaw-initial,2*math.pi))
        while time.monotonic()-started<6+abs(degrees)*.3:
            check=await self.check(control=True)
            s=self.state()
            if s['policy'] not in ('stand','walk'):raise ValueError('轉向策略已切換')
            current=angle(s);remaining=degrees-current
            if abs(remaining)<=3:break
            check_turn_range(check,degrees,current)
            if abs(current-last_angle)>1:last_angle=current;last_change=time.monotonic()
            if time.monotonic()-last_change>3:raise ValueError('里程計未確認轉向')
            await self.rpc('robot.move',dict(vx=0.,vy=0.,vyaw=math.copysign(min(.65,max(.23,abs(remaining)*.03)),remaining)))
            try:await asyncio.sleep(.17)
            finally:await self.rpc('robot.move',ZERO)
        else:raise ValueError('轉向逾時')
        await self.rpc('robot.stop')
        s=await self.wait_for(lambda v:self.quiet(v) and v['policy']=='stand')
        actual=angle(s)
        if abs(actual-degrees)>5:raise ValueError(f'停穩後實測轉角 {actual:.1f} 度，超出容許範圍')
        return dict(requested_deg=degrees,odom_deg=round(actual,2))

    async def held_call(self,seconds):
        self.dirty=True
        async with self.http.ws_connect(self.base+'/mouth',origin=self.base) as ws:
            await ws.send_json({'held':True})
            reply=await ws.receive_json(timeout=2)
            if reply.get('ok') is not True or reply.get('state')!='holding':raise ValueError('長音未啟動')
            start=time.monotonic()
            try:
                while time.monotonic()-start<seconds:
                    self.state()
                    await ws.send_json({'held':True})
                    try:msg=await ws.receive(timeout=min(.095,max(.001,seconds-time.monotonic()+start)))
                    except asyncio.TimeoutError:continue
                    if msg.type!=aiohttp.WSMsgType.TEXT or msg.json().get('ok') is False:raise ValueError('長音提早中斷')
            finally:
                if not ws.closed:await ws.send_json({'held':False})
            return dict(held_s=round(time.monotonic()-start,3),evidence='板端 holding 回執及放開訊號')

    async def release(self,interrupted):
        try:
            if interrupted and self.dirty:
                if self.ws is None or self.ws.closed:raise ConnectionError('控制通道已關閉')
                if self.input_expired:await self.rpc('robot.move',ZERO)
                await self.rpc('robot.stop')
            if self.head_owned and not (interrupted and self.neutral_settle_error) and self.ws is not None and not self.ws.closed:
                self.state()
                await self.head(0.)
        finally:
            if self.ws is not None:await self.ws.close()
            if self.reader is not None:
                self.reader.cancel()
                with contextlib.suppress(asyncio.CancelledError,Exception):await self.reader

