"""Execute portable plan steps against the live Isaac 6.0.1 physics bridge."""
import asyncio
import math
from pathlib import Path
import shutil
import uuid

from .modes import MODES
from .portable import CONTRACTS
from .registry import SHARED_METHODS

SUPPORTED=MODES|set(CONTRACTS)|SHARED_METHODS|{'motion.kick_right','motion.soma_step','motion.soma_bow','motion.tumble','motion.stop','settle','system.status','short_chirp','wait','motion.sit','motion.stand',
                  'held_call','vision.observe','depth.front_clearance','native.head_yaw','motion.ground_pick',
                  'walk_forward','turn_relative','motion.roulade','vision.locate_visible','depth.target_range'}


class IsaacSession:
    def __init__(self,bridge,folder):
        from mission_io import Transport
        self.transport=Transport(bridge)
        self.folder=folder
        self.started=False
        self.photo=0
        self.pending=None
        self.active_mode=None
        self.active_clip=None

    async def request(self,op,**args):
        # If a caller cancels, drain this exact request before sending cleanup;
        # the physics service consumes a single request slot.
        self.pending=asyncio.create_task(self.transport.request(op,**args))
        try:res=await asyncio.shield(self.pending)
        finally:await self.pending
        if res.get('ok') is not True:raise ValueError(str(res.get('error') or res)[:200])
        return res

    async def begin(self,scene='watch_open'):
        try:await self.request('mission_begin',episode=self.folder.name,scenario=scene,record=False)
        finally:
            # Startup may have completed while the operator pressed Stop.
            if self.pending and self.pending.done() and not self.pending.cancelled() and not self.pending.exception():
                self.started=self.pending.result().get('ok') is True

    async def release(self,interrupted):
        if self.started:
            try:
                if self.active_mode:await self.close_mode()
                if self.active_clip:await self.close_clip()
            finally:await self.request('mission_end')

    async def close_mode(self):
        kind,session=self.active_mode
        await self.request('mission_shared_mode',mode=kind,action='close',session=session)
        self.active_mode=None

    async def native(self,method,params):
        return await self.request('execute',binding=dict(kind='native',method=method),arguments=params)

    async def confirm_clip_return(self,emit):
        p=await self.request('mission_observe')
        if p['down']:
            emit('確認跌倒，從目前姿態起身',t=p['t'])
            await self.request('mission_recover')
        return await self.wait_standing()

    async def close_clip(self):
        await self.request('mission_policy_clip',session=self.active_clip,action='close')
        self.active_clip=None

    async def policy_clip(self,name,emit):
        await self.wait_standing()
        key=uuid.uuid4().hex
        try:
            try:r=await self.request('mission_policy_clip',session=key,action='start',mode=name)
            finally:
                if self.pending.done() and not self.pending.cancelled() and not self.pending.exception() and self.pending.result().get('ok'):
                    self.active_clip=key
            while not r['done']:
                if name!='tumble' and r['pose']['down']:raise ValueError('SOMA 期間跌倒')
                r=await self.request('mission_policy_clip',session=key,action='poll')
            if name=='tumble':
                emit('側翻策略結束',**{k:r[k] for k in ('inverted','peak_tilt_deg','landing_ticks','policy_ticks')})
                if not r['inverted']:raise ValueError('側翻未觀察到反轉')
            if name!='tumble' and (not r['playing'] or r['peak_joint_delta_rad']<.05):raise ValueError('SOMA 動作缺少關節或播放回報')
        finally:
            if self.active_clip:await self.close_clip()
        pose=await self.confirm_clip_return(emit)
        return dict(**{k:v for k,v in r.items() if k not in ('pose','ok')},standing_t=pose['t'],disposition='standing')

    async def wait_standing(self):
        since=None
        for _ in range(50):
            p=await self.request('mission_hold',seconds=.14)
            if p['fallen'] or p['down']:raise ValueError('PhysX 回報跌倒')
            if p['tilt']<15 and p['height']>.075 and p['speed_mps']<.035 and p['angular_speed_dps']<18:
                if since is None:since=p['t']
                if p['t']-since>=.6:return p
            else:since=None
        raise ValueError('PhysX 未確認連續穩定站姿')

    async def frame(self,view='current'):
        return await self.request('execute',binding=dict(kind='tool',tool='duck_camera'),arguments={'view':view})

    async def gap(self,*,include_floor=False):
        frame=await self.frame()
        grid=frame.get('tof_mm') or []
        mid=[grid[i] for i in (19,20,27,28,35,36) if len(grid)>i and isinstance(grid[i],(int,float)) and grid[i]>0]
        if not mid:raise ValueError('PhysX 前方 ToF 有效回波不足')
        # The sensor is behind the front edge. Use its live calibration.
        from approach_path_controller import forward_range
        pose=frame.get('capture_pose') or await self.request('mission_observe')
        rays=forward_range(frame,pose)
        if not rays['valid']:raise ValueError('前方測距未對準或回波不足')
        distance=rays['free_cm']
        if include_floor and distance is None:distance=rays.get('observed_floor_cm')
        # Match the native number returned by the field adapter's JSON decoder.
        return float(distance) if distance is not None else None

    async def mode(self,step,finish,emit):
        import numpy as np
        from PIL import Image
        import cv2
        kind={'motion.single_leg':'single_leg','vision.track_red_dot':'laser','navigation.cruise':'cruise'}[step['skill']]
        session=uuid.uuid4().hex
        async def cmd(op):
            return await self.request('mission_shared_mode',mode=kind,action=op,session=session)
        await self.wait_standing()
        try:p=await cmd('start')
        finally:
            if self.pending and self.pending.done() and not self.pending.cancelled() and not self.pending.exception():
                if self.pending.result().get('ok') is True:self.active_mode=(kind,session)
        start=p['t'];raised=lower=lost=None;seen_once=False;reason=None;gap=None
        emit('模式接管',session=session,backend='Isaac Sim 6.0.1')
        try:
            while p['t']-start<step.get('seconds',10)+15:
                if p['fallen'] or p['down']:raise ValueError('PhysX 回報跌倒')
                if kind=='single_leg':
                    phase=p['phase']
                    if phase=='lift' and raised is None:raised=p['t'];emit('抬腳',t=raised)
                    if phase=='lower' and lower is None:lower=p['t'];emit('落腳',t=lower)
                    if phase=='stand':
                        if lower is None or (raised is None and reason is None):raise ValueError('缺少抬腳或落腳證據')
                        if reason is None and step['until']!='native_cycle' and lower-raised<step['seconds']:
                            raise ValueError('原生策略較指定時間提前落腳')
                        reason=reason or ('native_cycle' if step['until']=='native_cycle' else 'duration')
                        break
                if reason is None:
                    if finish():reason='step_button'
                    elif step['until']=='front_below':
                        gap=await self.gap()
                        if gap is not None and gap<=step['front_cm']:reason='front_below'
                    clock=raised if kind=='single_leg' else start
                    if not reason and 'seconds' in step and clock is not None and p['t']-clock>=step['seconds']:reason='duration'
                    if reason:
                        emit('停止條件成立',reason=reason,t=p['t'],front_cm=gap)
                        if kind!='single_leg':break
                        if lower is None:p=await cmd('lower')
                if kind=='laser':
                    f=await self.frame('down')
                    rgb=np.asarray(Image.open(self.transport.folder/f['image_path']).convert('RGB'))
                    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
                    mask=(((hsv[:,:,0]<9)|(hsv[:,:,0]>172))&(hsv[:,:,1]>120)&(hsv[:,:,2]>125)).astype('uint8')
                    n,_,stats,centers=cv2.connectedComponentsWithStats(mask)
                    dots=[i for i in range(1,n) if 4<=stats[i,4]<=rgb.shape[0]*rgb.shape[1]*.007
                          and .45<stats[i,2]/max(1,stats[i,3])<2.]
                    seen=len(dots)==1
                    if seen:
                        if not seen_once:
                            self.photo+=1
                            receipt=self.folder/f'frame-{50+self.photo}.jpg'
                            shutil.copyfile(self.transport.folder/f['image_path'],receipt)
                            emit('看見紅點',frame='/duck1/files/'+self.folder.name+'/'+receipt.name,
                                 camera_sequence=f['frame_id'],center_px=centers[dots[0]].round(1).tolist())
                        seen_once=True;lost=None
                    elif seen_once:
                        if lost is None:lost=p['t']
                        if step['until']=='dot_lost' and p['t']-lost>=.4:reason='dot_lost';break
                    x=(centers[dots[0],0]/rgb.shape[1]-.5)*2 if seen else 0.
                    forward=await self.frame('front') if seen else {}
                    central=[v for i,v in enumerate(forward.get('tof_mm') or []) if i in (19,20,27,28,35,36) and v and v>0]
                    vx=.09 if seen and abs(x)<.32 and central and min(central)>300 else 0.
                    p=await self.request('mission_velocity',command=dict(vx=vx,vy=0.,vyaw=float(-x*.7 if seen else .35)),seconds=.15)
                else:p=await cmd('poll')
            else:raise ValueError('模擬模式未在期限內結束')
        finally:await self.close_mode()
        end=await self.wait_standing()
        emit('控制交回',session=session,stable_s=.6,t=end['t'])
        return dict(disposition=reason,standing_verified=True,session=session,active_s=round(p['t']-start,3),
                    raised_phase_s=round(lower-raised,3) if raised is not None and lower is not None else None,
                    front_cm=gap,observed_dot=seen_once if kind=='laser' else None)

    async def picture(self):
        f=await self.frame()
        return (self.transport.folder/f['image_path']).read_bytes(),f['frame_id']

    async def drive(self,name,args):
        from .portable import drive_parameters,verify_displacement,check_pivot
        command,remaining,target=drive_parameters(name,args)
        p=origin=await self.request('mission_observe')
        initial_yaw=last=math.radians(p['yaw']);turned=0.
        try:
            while remaining>=.019 and (target is None or turned*math.copysign(1.,command['vyaw'])<target):
                if p['down'] or p['fallen']:raise ValueError('行走時姿態異常')
                if any(command.values()):
                    if command['vyaw'] and not(command['vx'] or command['vy']):
                        gap=await self.gap(include_floor=True)
                        check_pivot(dict(front_cm=gap,stop_m=.15,turn_allowed=not p['down'] and not p['fallen']),
                                    math.hypot(p['x']-origin['x'],p['y']-origin['y']))
                    else:
                        gap=await self.gap()
                        if gap is not None and gap<=20:raise ValueError('前方淨空不足')
                dt=min(.3,remaining)
                p=await self.request('mission_velocity',command=command,seconds=dt)
                yaw=math.radians(p['yaw']);turned+=math.remainder(yaw-last,math.tau);last=yaw
                remaining-=dt
        finally:await self.native('robot.stop',{})
        end=await self.wait_standing()
        turned+=math.remainder(math.radians(end['yaw'])-last,math.tau)
        distance=verify_displacement(command,target,(origin['x'],origin['y']),(end['x'],end['y']),initial_yaw,turned)
        return dict(odom_distance_m=distance,heading_delta_deg=math.degrees(turned),standing_t=end['t'])

    async def check(self):
        return await self.request('mission_observe')

    async def step(self,s,finish,emit):
        name=s['skill']
        if name in ('motion.soma_step','motion.soma_bow','motion.tumble'):
            return await self.policy_clip(name.split('.')[1],emit)
        if name in ('motion.pick','motion.ground_pick','motion.kick_right') or name=='native.do' and s['action_name'] in ('ground_pick','kick_right'):
            skill=s.get('action_name','kick_right' if name=='motion.kick_right' else 'ground_pick')
            await self.wait_standing()
            r=await self.native('robot.do',{'skill':skill})
            end=await self.confirm_clip_return(emit)
            return dict(**r,standing_t=end['t'],disposition='standing')
        if name in CONTRACTS:
            args={k:v for k,v in s.items() if k not in ('skill','when')}
            if name in ('motion.move','motion.velocity_pulse','native.move'):return await self.drive(name,args)
            if name=='native.do' and args['action_name'] in ('tumble','soma_step','soma_bow'):
                return await self.policy_clip(args['action_name'],emit)
            if name=='native.do':args={'skill':args['action_name']}
            if name=='native.do' and args['skill']=='roulade':
                return await self.step({'skill':'motion.roulade','count':1},finish,emit)
            from ooa_capabilities import validate
            entry,arguments=validate(name,args)
            return await self.request('execute',binding=entry['binding'],arguments=arguments)
        if name in MODES:return await self.mode(s,finish,emit)
        if name=='system.status':return await self.request('mission_observe')
        if name=='depth.front_clearance':return {'front_cm':await self.gap()}
        if name=='vision.observe':
            f=await self.frame();self.photo+=1
            dest=self.folder/f'frame-{self.photo}.jpg'
            shutil.copyfile(self.transport.folder/f['image_path'],dest)
            return dict(frame='/duck1/files/'+self.folder.name+'/'+dest.name,camera_sequence=f['frame_id'])
        if name=='wait':
            remaining=s['seconds']
            while remaining>.001:
                dt=min(remaining,1.);p=await self.request('mission_hold',seconds=dt);remaining-=dt
            return p
        if name=='held_call':return await self.request('mission_held_call',seconds=s['seconds'])
        if name=='native.head_yaw':return await self.native('robot.head',dict(neck_pitch=0.,head_pitch=0.,head_roll=0.,head_yaw=s['yaw']))
        if name in ('motion.stop','settle'):
            await self.native('robot.stop',{})
            return dict(disposition='standing' if name=='settle' else 'stopped',pose=await self.wait_standing())
        if name in ('motion.sit','motion.stand'):
            action=name.split('.')[1]
            result=await self.request('execute',binding=dict(kind='action',action=action),arguments={'action':action})
            return dict(**result,disposition='seated' if action=='sit' else 'standing')
        if name=='motion.roulade':
            await self.request('mission_arm_roll')
            await self.native('robot.do',{'skill':'roulade'})
            await self.wait_standing()
            result=await self.request('mission_roll_result')
            if not result.get('verified'):raise ValueError('未確認完整翻身並回站')
            return dict(**result,disposition='standing')
        if name=='short_chirp':
            for i in range(s['count']):
                await self.native('robot.sound',dict(tag='chirp'));emit('模擬音效回執',number=i+1)
            return {'accepted':s['count']}
        if name=='walk_forward':
            origin=await self.wait_standing()
            heading=math.radians(origin['yaw'])
            def advance_cm(p):
                dx,dy=p['x']-origin['x'],p['y']-origin['y']
                if abs(-dx*math.sin(heading)+dy*math.cos(heading))>.06:
                    raise ValueError('PhysX 顯示偏離直線超過 6 cm')
                return 100*(dx*math.cos(heading)+dy*math.sin(heading))
            p=origin
            last_progress,last_time=0.,p['t']
            while p['t']-origin['t']<5+s['cm']*.8:
                advance=advance_cm(p)
                yaw_error=math.remainder(math.radians(origin['yaw']-p['yaw']),2*math.pi)
                if abs(yaw_error)>.24 or p['down'] or p['fallen']:
                    raise ValueError('PhysX 顯示偏航或跌倒')
                if advance>=s['cm']-1.5:
                    p=await self.wait_standing()
                    error=s['cm']-advance_cm(p)
                    if abs(error)>3:raise ValueError(f'停穩後距離誤差 {error:.2f} cm')
                    return dict(pose=p,error=error,odom_forward_cm=round(s['cm']-error,2))
                if advance>last_progress+.4:
                    last_progress,last_time=advance,p['t']
                if p['t']-last_time>1.5:raise ValueError('PhysX 未確認持續前進')
                clearance=await self.gap()
                if clearance is None or clearance<=22:raise ValueError('前方淨空不足或缺少距離回報')
                remaining=s['cm']-advance
                speed=min(.25,max(.15,remaining*.035))
                p=await self.request('mission_velocity',command=dict(vx=speed,vy=0.,vyaw=max(-.45,min(.45,2*yaw_error))),seconds=.10 if remaining<5 else .16)
            raise ValueError('短程直走逾時')
        if name=='turn_relative':
            p=origin=await self.request('mission_observe')
            for _ in range(185):
                error=s['degrees']-((p['yaw']-origin['yaw']+180)%360-180)
                if abs(error)<3:return dict(pose=await self.wait_standing(),error=error)
                p=await self.request('mission_velocity',command=dict(vx=0.,vy=0.,vyaw=max(-.6,min(.6,error*.04))),seconds=.2)
            raise ValueError('目標未在期限內達成')
        raise ValueError('Isaac 尚未提供這個技能')
