"""Real RGB/ToF, odometry and gamepad transport for the shared object task."""
import asyncio
import base64
import json
import math
import statistics
import time
from pathlib import Path
from urllib.parse import urlsplit
from aiohttp import ClientError

from .gateway import ZERO
from .carton_reframe import field_box_cells
from .moving_face import grid
from .target_range import NoTargetInFrame, UnstableExposure
from .preflight import finite
from .motion_limits import ClearanceStop, ForwardClearanceStop, FORWARD_HEAD_YAW_RAD, nearest_face_cm
from .motion_limits import approach_stride

MOVING_REPLY_S = .14


def attach_lost_recovery(adapter,sim):
    from lost_target_recovery import recover
    from panoramic_survey import sim_sweep
    from hub_vlm import label_matches,printed_label
    from .head_sweep import field_sweep
    number=0
    async def locate(target,lost,anchor):
        nonlocal number
        number+=1
        tag=f'lost-{number}'
        async def scan():
            if sim:
                return await sim_sweep(adapter.duck,adapter.duck.transport.folder,adapter.folder,adapter.step,tag,[1.,-1.,0.])
            return await field_sweep(adapter.duck,adapter.folder,adapter.step,tag,[1.,-1.,0.],observation=True)
        async def identify(shot):
            f=shot['receipt']
            path=Path(f['image_path'])
            answer=await adapter.operator.locate(adapter.folder,adapter.step,path.read_bytes(),target,True,check_corridor=False)
            raw=answer['raw']
            label=printed_label(target)
            if label and not label_matches(label,raw.get('visible_text','')):raw=dict(raw,found=False,label_unreadable=True)
            adapter('recovery_identify',frame=f'/duck1/files/{adapter.folder.name}/{path.name}',camera_sequence=f['frame_id'],model=answer['model'],observation=raw,
                    latency_s=answer['latency_s'],reason='辨識動頭期間的實拍影格')
            return raw
        return await recover(adapter,adapter,target,lost,anchor,scan,identify,adapter.ground)
    adapter.recover_lost_target=locate


class FieldApproachIO:
    # Commands use the same normalized head inputs as native.head.
    observation_head_inputs={'left':(.32,0.),'right':(-.32,0.),'up':(0.,.32),'down':(0.,-.32)}

    def __init__(self,operator,duck,folder,step,target):
        self.operator,self.duck,self.folder,self.step,self.target=operator,duck,folder,step,target
        self.sequence=0
        self.bounded_move=False
        self.last=None
        self.last_column_time=0.
        self.cup_probe_used=getattr(duck,'cup_probe_used',False) is True
        self.moving=False
        self.range_started=0.
        self.veto_archive=None
        self.background_history={}
        self.vision_confirm=None
        self.branch_result=None

    def __call__(self,event,**data):
        message=data.get('reason') or data.get('controller') or event
        if event=='approach_cruise_sample':
            pose=data['pose']
            message=(f'板端策略 {pose["native_policy"]} · 前進命令 {data["command"]["vx"]:.3f} m/s'
                     f' · 板端套用 {pose["applied_vx"]:.3f} m/s · 里程計 {data["advance_cm"]:+.2f} cm')
            if data.get('range_source')=='target_and_floor':
                message+=f' · 目標影格 #{data["target_frame"]}，前緣估距 {data["front_cm"]:.2f} cm'
                if finite(data.get('scene_front_cm')):
                    message+=f' · 全場淨空 {data["scene_front_cm"]:.2f} cm（僅供對照）'
        if event=='target_tof' and 'floor_cells' in data:
            message=f'目標採用 {len(data["target_cells"])} 格，前緣估距 {data["gap_cm"]:.2f} cm · 地面 {len(data["floor_cells"])} 格'
        self.operator.event(self.folder,self.step,getattr(self,'skill','approach_object'),event,result=dict(data,message=message))

    async def pose(self):
        s=self.duck.state()
        od=s['odom'];x,y,h=od['position']
        gyro=s['imu']['gyro']
        if not all(finite(v) for v in (x,y,h,od['yaw'],*gyro)):raise ValueError('實機姿態無效')
        return dict(ok=True,t=s['t'],x=x,y=y,height=h,yaw=math.degrees(od['yaw']),down=False,fallen=False,
                    head_input=s.get('head'),head_rad=(s.get('joints') or [])[5:9],
                    native_policy=s['policy'],applied_vx=s['move']['applied'][0],
                    limited_by=s['move'].get('limited_by',[]),
                    speed_mps=math.hypot(*s['move']['applied'][:2]),angular_speed_dps=math.degrees(abs(gyro[2])))

    async def stop(self):
        self.moving=False
        await self.duck.rpc('robot.move',ZERO)
        await self.duck.rpc('robot.stop')
        await self.duck.wait_for(lambda s:s['policy']=='stand' and self.duck.quiet(s) and self.duck.steady_imu(s))
        return await self.pose()

    async def finish_velocity(self,pose):
        return await self.stop()

    async def hold(self,seconds):
        if self.moving:await self.stop()
        await asyncio.sleep(seconds)
        return await self.pose()

    async def clearance(self,*,stationary_forward=False):
        if stationary_forward:
            try:
                return await self.duck.check(control=True)
            except TimeoutError:
                return dict(front_cm=None,frame_id=None,forward_allowed=False,turn_allowed=False,
                            board_reason='status_timeout')
        if not self.moving:
            if not getattr(self,'object_guided',False):await self.duck.wait_for_start_range()
            elif not self.duck.quiet(self.duck.state()):raise ValueError('起步前尚未停穩')
        self.range_started=time.monotonic()
        if self.moving:
            try:
                check=getattr(self.duck,'moving_clearance',self.duck.check)
                status=await asyncio.wait_for(check(control=True),timeout=MOVING_REPLY_S)
            except TimeoutError as exc:
                raise ForwardClearanceStop('行進中等待 8097 前方淨空超過 140 ms，本輪未送前進命令',
                                           dict(cause='status_timeout',operation='nooa.control_snapshot' if getattr(self.duck,'control_snapshot',False) else 'GET /api/status',
                                                deadline_ms=round(MOVING_REPLY_S*1000))) from exc
        else:status=await self.duck.check(control=True)
        seq=status.get('frame_id')
        if (not getattr(self,'object_guided',False) and status.get('board_reason')=='tof_front_stop' and status.get('forward_allowed') is False
                and type(seq) is int and (self.veto_archive is None or self.veto_archive.done())):
            # Fetch the short board history before it rolls over. Never wait here
            # for diagnostics before returning the veto to the motion controller.
            self.veto_archive=asyncio.gather(self.archive_clearance([seq]),self.archive_veto_image(seq))
        self.bounded_move=status.get('bounded_move_ms')==200
        status['command_horizon_s']=.25 if self.bounded_move else .55
        if self.bounded_move and status.get('near_pulse_ms')==100:
            status['near_horizon_s']=.15  # 100 ms pulse, 20 ms timer, 30 ms margin
        return status

    async def prepare_heading(self):
        joints=self.duck.state().get('joints',[])
        if len(joints)<=7 or not finite(joints[7]):raise ValueError('缺少頭部角度回報')
        if self.duck.head_owned or abs(joints[7])>FORWARD_HEAD_YAW_RAD:
            await getattr(self.duck,'observation_head',self.duck.head)(0.)

    async def moving_depth(self):
        """Read the active mission stream without acquiring a camera or moving the head."""
        if not self.duck.rgbd:return None
        started=time.monotonic()
        try:
            async with asyncio.timeout(.30):
                async with self.duck.http.get(self.duck.rgbd+'/native/rgbd/status',allow_redirects=False,
                                              headers={'X-Duck-Observation':'mission'}) as response:
                    response.raise_for_status()
                    packet=await response.json()
        except (ClientError,OSError,TimeoutError,ValueError):
            return None
        age=packet.get('age_s')
        skew=packet.get('skew_ms')
        if (not packet.get('fresh') or not packet.get('paired') or not finite(age) or age<0
                or time.monotonic()-started+age>.30 or not finite(skew) or not 0<=skew<=100):
            return None
        return dict(frame_id=packet.get('seq'),tof_frame_id=packet.get('tof_seq'),
                    tof_mm=grid(packet.get('points') or []))

    async def archive_veto_image(self,seq):
        if not self.duck.rgbd:return
        try:
            async with asyncio.timeout(.75):
                async with self.duck.http.get(self.duck.rgbd+'/native/rgbd/frame',allow_redirects=False,
                                              headers={'X-Duck-Observation':'mission'}) as response:
                    response.raise_for_status()
                    packet=await response.json()
            if (packet.get('tof_seq')!=seq or not packet.get('fresh') or not packet.get('paired')
                    or not finite(packet.get('skew_ms')) or not 0<=packet['skew_ms']<=100):
                return
            data=base64.b64decode(packet['rgb_jpeg_b64'],validate=True)
            if not data.startswith(b'\xff\xd8'):return
            name=f'veto-{self.step}-{seq}.jpg'
            await asyncio.to_thread((self.folder/name).write_bytes,data)
            self('veto_image',frame=f'/duck1/files/{self.folder.name}/{name}',camera_sequence=packet['seq'],
                 tof_sequence=seq,skew_ms=packet['skew_ms'],width=packet['width'],height=packet['height'],
                 points=[{k:p[k] for k in ('row','col','u','v','tof_mm')} for p in packet['points']])
        except (ClientError,OSError,TimeoutError,ValueError,KeyError,TypeError):
            return  # The independently captured navigation grid can still be displayed.

    async def archive_clearance(self,frame_ids):
        """Capture the complete sensor grid while stationary, including rays outside the RGB image."""
        host=urlsplit(self.duck.rgbd or self.duck.base).hostname
        try:
            async with asyncio.timeout(.6):
                async with self.duck.http.get(f'http://{host}:8093/api/diagnostics',allow_redirects=False) as response:
                    response.raise_for_status()
                    diagnostic=await response.json()
            obstacle=diagnostic['obstacle']
            history=obstacle.get('raw_history') or []
            seqs={f['seq'] for f in history if len(f.get('status',[]))==len(f.get('distance_mm',[]))==64}
            item=dict(requested=frame_ids,exact_matches=sorted(seqs.intersection(frame_ids)),
                      raw_history=history,measured_head=obstacle.get('measured_head'),calibration=obstacle.get('calibration'),
                      peripheral_filter=obstacle.get('peripheral_filter'),body_occlusion=obstacle.get('body_occlusion'),pose=diagnostic.get('pose'),received=time.time())
            name=f'clearance-{self.step}-{self.sequence}-{frame_ids[-1]}.json'
            await asyncio.to_thread((self.folder/name).write_text,json.dumps(item,ensure_ascii=False),encoding='utf8')
            self('clearance_archive',grid_file=f'/duck1/files/{self.folder.name}/{name}',exact_matches=item['exact_matches'],requested=frame_ids,peripheral_filter=item['peripheral_filter'])
        except (ClientError,OSError,TimeoutError,ValueError,KeyError,TypeError) as exc:
            self('clearance_archive',reason=f'原始網格尚未取得：{type(exc).__name__}')

    async def near_cruise_tick(self,command,seconds):
        return await self.cruise_tick(command,seconds,near=True)

    async def probe_visible_cup(self,frame):
        """One low-speed odometry-bounded probe, guarded by unmodified scene clearance."""
        from .upright_range import cup_probe_target
        from semantic_approach import UnusableExposure
        hint=frame.get('cup_probe_floor')
        if self.cup_probe_used or not hint or not cup_probe_target(self.target):return None
        origin=await self.pose()
        if (self.moving or self.duck.head_owned or origin['native_policy']!='stand' or
                abs(origin['head_rad'][2])>FORWARD_HEAD_YAW_RAD or not self.duck.quiet(self.duck.state())):
            return None
        gate=await self.clearance()
        if gate.get('near_horizon_s')!=.15 or not finite(gate.get('front_cm')) or gate.get('board_reason')!='clear':
            return None
        previous=origin
        distance=0.
        began=time.monotonic()
        ticks=0
        self.cup_probe_used=self.duck.cup_probe_used=True
        self('cup_probe_start',**hint,board_front_cm=gate['front_cm'],max_cm=5,
             reason='杯身無直接回波，兩張杯底地面估距吻合，開始唯一一次低速探近')
        try:
            while time.monotonic()-began<3.:
                if ticks:gate=await self.clearance()
                latest=await self.pose()
                if latest['t']<previous['t']:
                    raise UnusableExposure('探近時里程計時鐘倒退')
                if latest['t']>previous['t']:
                    distance+=100*math.hypot(latest['x']-previous['x'],latest['y']-previous['y'])
                    previous=latest
                age=time.monotonic()-self.duck.received
                if (gate.get('near_horizon_s')!=.15 or gate.get('board_reason')!='clear' or gate.get('ground_blocked')
                        or not 0<=age<=.30 or abs(math.remainder(previous['yaw']-origin['yaw'],360.))>8):
                    break
                # Cover motion since the last encoder packet, the 100 ms board
                # pulse, and neutralization latency. Reserve 1 cm for stopping.
                remaining=5-distance-1-10*age
                if remaining<=0:break
                allowed=approach_stride(remaining,gate)
                speed=min(.10,allowed/(100*.15))
                if speed<.04:break
                pose=await self.near_cruise_tick(dict(vx=speed,vy=0.,vyaw=0.),.10)
                ticks+=1
                if pose['t']<previous['t'] or pose.get('down') or pose.get('fallen'):
                    raise UnusableExposure('探近時姿態或里程計失效')
                distance+=100*math.hypot(pose['x']-previous['x'],pose['y']-previous['y'])
                previous=pose
                if abs(math.remainder(pose['yaw']-origin['yaw'],360.))>8:break
                if time.monotonic()-began>1.5 and distance<.4:break
        finally:
            settled=await self.stop()
            distance+=100*math.hypot(settled['x']-previous['x'],settled['y']-previous['y'])
            self('cup_probe_end',ticks=ticks,odom_cm=round(distance,2),max_cm=5,
                 reason=f'探近已停穩，累積平面里程 {distance:.2f} cm，重新量測杯面')
        if distance>5:raise UnusableExposure(f'探近停穩後里程 {distance:.2f} cm 超過 5 cm，本場結束')
        return settled

    async def cruise_tick(self,command,seconds,*,near=False):
        method='nooa.near_tick' if near else 'nooa.move_tick' if self.bounded_move else 'robot.move'
        s=self.duck.state()
        if (s['policy'] not in ('stand','walk') or len(s['joints'])<=7
                or not finite(s['joints'][7]) or abs(s['joints'][7])>FORWARD_HEAD_YAW_RAD):
            raise ValueError('行進中步態或頭部朝向無效')
        self.moving=True
        # The caller owns the stick until its finally block. Network delays are
        # bounded here and in clearance(); 8097 also neutralizes an expired lease.
        try:
            await self.duck.rpc(method,command,timeout=MOVING_REPLY_S)
        except TimeoutError as exc:
            raise ClearanceStop(f'行進中未在 140 ms 內確認 {method} 回執，停穩後重測',
                                dict(cause='motion_ack_timeout',operation=method,
                                     deadline_ms=round(MOVING_REPLY_S*1000))) from exc
        # Clearance and acknowledgement belong to the same control period.
        # Count their elapsed time before waiting for the next fresh sample.
        await asyncio.sleep(max(0.,self.range_started+seconds-time.monotonic()))
        return await self.pose()

    async def velocity(self,command,seconds):
        s=self.duck.state()
        if s['policy'] not in ('stand','walk'):raise ValueError('行走策略未就緒')
        if command['vx']>0 and (len(s['joints'])<=7 or not finite(s['joints'][7]) or abs(s['joints'][7])>FORWARD_HEAD_YAW_RAD):
            raise ValueError('前進前必須確認頭部朝前')
        self.moving=True
        start=s['t']
        try:
            await self.duck.rpc('robot.move',command)
            await asyncio.sleep(seconds)
        finally:
            # A physical stick command latches. Neutralize it before polling the
            # next range or waiting for a new odometry sample.
            await self.duck.rpc('robot.move',ZERO)
        await self.duck.wait_for(lambda state:state['t']>start,stable=0)
        return await self.pose()

    async def request(self,op,**args):
        if op=='mission_observe':return await self.pose()
        if op=='mission_hold':return await self.hold(args['seconds'])
        raise ValueError('此板端未提供所需工具 '+op)

    async def use(self,name,arguments):
        if name=='native.head' and not arguments.get('head_roll') and not arguments.get('neck_pitch'):
            if self.moving:await self.stop()
            yaw,pitch=arguments.get('head_yaw',0.),arguments.get('head_pitch',0.)
            fov=(self.last or {}).get('rgb_half_fov_tan')
            options={}
            if not yaw and not pitch and fov and len(fov)==2 and finite(fov[1]) and fov[1]>0:
                options['observation_pitch_half_fov']=math.atan(fov[1])
            if callable(getattr(type(self.duck),'observation_head',None)):
                value=await self.duck.observation_head(yaw,pitch)
            else:
                value=await self.duck.head(yaw,pitch,**options)
            return dict(receipt=dict(ok=True,**value),pose=await self.pose())
        if name=='motion.sit':
            if self.moving:await self.stop()
            value=await self.duck.posture('sit')
            self.operator.event(self.folder,self.step,name,'工具回報',result=value)
            return dict(receipt=dict(ok=True,**value),pose=await self.pose())
        view=arguments.get('view','current')
        if name!='vision.observe' or (view not in ('front','current') and view not in self.observation_head_inputs):
            raise ValueError('此實機目前缺少所需的觀察或動作介面：'+name+' '+str(arguments))
        if self.moving:await self.stop()
        if view in self.observation_head_inputs:
            yaw,pitch=self.observation_head_inputs[view]
            await getattr(self.duck,'observation_head',self.duck.head)(yaw,pitch)
        elif view=='front':
            await self.prepare_heading()
        self.sequence+=1
        seated=self.duck.state()['policy']=='sit'
        action=dict(skill='vision.observe') if seated else dict(skill='depth.target_range',target=self.target)
        if not seated and getattr(self,'object_guided',False):action['range_source']='target_and_floor'
        if not seated and getattr(self,'acquisition_goal_cm',None) is not None:
            action['acquisition_goal_cm']=self.acquisition_goal_cm
        followup={}
        if (view=='front' and self.last and self.last.get('association',{}).get('method')=='upright_column_ground_contact'
                and time.monotonic()-self.last_column_time<15):
            followup['side_reference']=self.last
        try:
            r=await self.operator.step(self.duck,self.folder,self.step,action,sample=self.sequence,**followup)
        except UnstableExposure as exc:
            from semantic_approach import UnusableExposure
            raise UnusableExposure(str(exc)) from exc
        except NoTargetInFrame as exc:
            r=exc.result
            self.last=r
            p=await self.pose()
            yaw=r['range_head'][2] if r.get('range_head') else self.duck.state()['joints'][7]
            rotation=[[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1]]
            projected=[[c['row'],c['col'],c['u']/(r['width']-1),c['v']/(r['height']-1)]
                       for c in r.get('cells',[]) if c.get('front_mm',0)>0 and c['kind'] in ('hit','floor')]
            return dict(receipt=dict(ok=True,frame_id=r['camera_sequence'],tof_frame_id=r['tof_sequence'],
                        cup_probe_floor=r.get('cup_probe_floor'),
                        verified_sensor_pair=r['verified_sensor_pair'],
                        range_miss_pairs=r.get('range_miss_pairs',[]),
                        range_rejection=str(exc) if r.get('observation',{}).get('found') else None,
                        image_path=str(self.folder/r['frame'].split('/')[-1]),paired_surface=None,
                        calibrated_points=[],rotation=rotation,rgb_half_fov_tan=r.get('rgb_half_fov_tan'),
                        box_cells=field_box_cells(r),projected_tof=projected),pose=p)
        self.operator.event(self.folder,self.step,action['skill'],'量測回報' if not seated else '坐後實拍',result=r)
        p=await self.pose()
        f=dict(ok=True,frame_id=r['camera_sequence'],image_path=str(self.folder/r['frame'].split('/')[-1]),
               paired_surface=None,calibrated_points=[],rotation=None)
        if not seated:
            if not getattr(self,'object_guided',False) and getattr(self.duck,'image_range_filter',False) is True:
                from .target_range import background_view
                view=background_view(r,history=self.background_history)
                ack=await self.duck.rpc('nooa.target_view',view or {})
                self('target_background',frame=r['camera_sequence'],tof_frame=r['tof_sequence'],
                     zones=ack.get('zones',[]),surface_zones=(view or {}).get('surface_zones',[]),
                     rgb_corridor=(view or {}).get('rgb_corridor','unknown'),model=r.get('model'),
                     rgb_evidence=(r.get('observation') or {}).get('corridor'),
                     reason='同步 RGB 走道判讀 '+str((view or {}).get('rgb_corridor','unknown'))+
                            '；以目標框內已確認的 ToF 格估距')
            x,y,yaw=r['range_pose']
            head=r['range_head'][2]
            f['rotation']=[[math.cos(head),-math.sin(head),0],[math.sin(head),math.cos(head),0],[0,0,1]]
            p.update(x=x,y=y,yaw=math.degrees(yaw))
            selected={tuple(rc) for rc in r['used']}
            hits=[]
            for cell in r['cells']:
                if 'left_mm' not in cell:continue
                bx=(cell['front_mm']+r['front_extent_mm'])/1000;by=cell['left_mm']/1000
                point=dict(row=cell['row'],col=cell['col'],body=[bx,by],z=cell['trunk_z_m'],
                           xy=[x+math.cos(yaw)*bx-math.sin(yaw)*by,y+math.sin(yaw)*bx+math.cos(yaw)*by])
                if cell.get('u') is not None and cell.get('v') is not None:
                    point['pixel']=[cell['u'],cell['v']]
                is_target=(cell['row'],cell['col']) in selected
                point['kind']='target' if is_target else cell['kind']
                if is_target or cell['kind']=='floor' or not getattr(self,'object_guided',False):
                    f['calibrated_points'].append(point)
                if is_target:hits.append(point)
            sx,sy=[statistics.median(h['xy'][i] for h in hits) for i in (0,1)]
            bx,by=[statistics.median(h['body'][i] for h in hits) for i in (0,1)]
            gap=r['distance_mm']/10
            method=r.get('association',{}).get('method')
            if method=='upright_column_ground_contact':self.last_column_time=time.monotonic()
            nav_gaps=[(c['row'],c['col'],c['navigation_gap_mm']/10) for c in r['cells']
                      if (c['row'],c['col']) in selected and c['kind']=='hit'
                      and abs(c.get('navigation_left_mm',999))<120 and 'navigation_gap_mm' in c]
            # Discard isolated extremes on the measured face. A navigation
            # minimum can be nearer than the median RGB/ToF target range.
            supported=nearest_face_cm(nav_gaps)
            f.update(tof_frame_id=r['tof_sequence'],verified_sensor_pair=r['verified_sensor_pair'],
                tof_mm=grid(r['cells']),
                rgb_half_fov_tan=r.get('rgb_half_fov_tan'),
                box_cells=field_box_cells(r),
                paired_surface=dict(xy=[sx,sy],rays=len(hits),navigation_face_cm=supported,
                acquisition_column=method=='upright_column_ground_contact',
                forward_column_witness=method=='forward_hit_on_acquired_column',
                repeated_face_row=(r.get('association',{}).get('method')=='repeated_face_row' and bool(r.get('confirmed_by'))),
                gap_cm=gap,front_distance_cm=math.hypot(gap,r['face_lateral_cm'] or 0),
                bearing=math.degrees(math.atan2(by,bx)),face_lateral_cm=r['face_lateral_cm'],
                target_cells=sorted(selected),floor_cells=[(c['row'],c['col']) for c in r['cells']
                        if c['kind']=='floor' and (c['row'],c['col']) not in selected]))
        self.last=r
        return dict(receipt=f,pose=p)

    async def ground(self,frame_id,target,tracking,**options):
        r=self.last
        if not r or r['camera_sequence']!=frame_id or target!=self.target:raise ValueError('目標辨識影格不符')
        return dict(r['observation'],ground_call_id=str(frame_id))


class SessionApproachIO:
    """Observation API for callers that already own an IsaacSession."""
    def __init__(self,operator,duck,folder,step,target):
        self.operator,self.duck,self.folder,self.step=operator,duck,folder,step
        self.last=None
        self.target=target
        self.vision_confirm=self.branch_result=None

    def __call__(self,event,**data):
        self.operator.event(self.folder,self.step,getattr(self,'skill','approach_object'),event,result=data)

    async def pose(self):
        return await self.duck.request('mission_observe')

    async def hold(self,seconds):
        return await self.duck.request('mission_hold',seconds=seconds)

    async def use(self,name,args):
        if name=='vision.observe':
            r=await self.duck.frame(args.get('view','current'))
            path=(self.duck.transport.folder/r['image_path']).resolve()
            if not path.is_relative_to(self.duck.transport.folder.resolve()):raise ValueError('無效的相機影格路徑')
            r['image_path']=str(path)
            self.last=r
        else:
            from ooa_capabilities import validate
            entry,arguments=validate(name,args)
            r=await self.duck.request('execute',binding=entry['binding'],arguments=arguments)
        return dict(receipt=r,pose=r.get('capture_pose') or await self.pose())

    async def ground(self,frame_id,target,tracking,**options):
        if not self.last or self.last['frame_id']!=frame_id:raise ValueError('目標辨識影格不符')
        data=Path(self.last['image_path']).read_bytes()
        answer=await self.operator.locate(self.folder,self.step,data,target,True,check_corridor=False)
        self.operator.event(self.folder,self.step,'vision.locate_visible','辨識結果',result=answer)
        return dict(answer['raw'],ground_call_id=str(frame_id))
