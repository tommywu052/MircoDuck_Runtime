"""Duck 1 runs and receipts for the loopback 19601 operator."""
import asyncio
import json
import math
import os
import re
import threading
import time
import uuid
import copy
from contextlib import nullcontext
from pathlib import Path

import aiohttp
from .gateway import ClearanceStop, ForwardClearanceStop, TurnClearanceStop, Gateway
from .plan import READ_ONLY, catalog, make_plan
from .preflight import GATEWAY,finite,probe
from . import target_range
from . import approach_sensors
from .devices import configured
from .modes import MODES,delegated,flamingo


class ApproachStopped(ValueError):
    pass


class Duck1Operator:
    def __init__(self,root,hub,base=GATEWAY,sim_bridge=None):
        self.root,self.hub,self.base=Path(root),hub,base
        self.devices=configured()
        if base!=GATEWAY:self.devices['duck1']['base']=base
        self.lock=threading.RLock()
        self.latest=None;self.previewed={};self.active=None
        self.pulse=0;self.cancelled=False
        self.sim_bridge=sim_bridge
        self.mode_step=None;self.finish_requested=False
        self.root.mkdir(parents=True,exist_ok=True)
        last=max(self.root.glob('duck1-*/result.json'),key=lambda p:p.stat().st_mtime,default=None)
        if last:self.latest=json.loads(last.read_text(encoding='utf8'))
        # An interrupted PC process never resumes old robot commands.
        pending=max(self.root.glob('duck1-*/plan.json'),key=lambda p:p.stat().st_mtime,default=None)
        if pending and not (pending.parent/'result.json').exists():
            self.latest={**json.loads(pending.read_text(encoding='utf8')),'state':'中斷，實機結果未確認','events':[]}

    def info(self):
        from .carton_reframe import PITCH_LIMITS_DEG
        from .approach_io import FieldApproachIO
        with self.lock:return dict(**catalog(),job=copy.deepcopy(self.latest),busy=self.active is not None,mode_step=self.mode_step,
                                   object_range_policy='target_and_floor',
                                   approach_observation=dict(subscription='scoped',stationary_box='rgb_tof',ground='outside_target_plane',
                                                             sparse_tof_probe_s=target_range.SPARSE_PROBE_BUDGET_S,
                                                             narrow_surface='direct_vertical_tof_with_floor_witness',
                                                             head_feedback='commanded_axis_and_stationary_held_axis',
                                                             lost_target_recovery='standing_sweep_then_fresh_surface',
                                                             cup_probe=dict(max_cm=5,attempts=1,arrival='direct_tof'),
                                                             named_object_search='front_then_continuous_head_sweep',
                                                             observation_views=['current','front',*FieldApproachIO.observation_head_inputs],
                                                             single_target_motion='continuous_with_moving_tof',
                                                             side_view_handoff='center_then_fresh_forward_pair',
                                                             unreadable_label='adjacent_frames_then_stationary',
                                                             box_head_recheck=dict(body='stationary',pitch_limits_deg=PITCH_LIMITS_DEG,
                                                                                   narrow_target_aim='measured_head_travel_with_view_margin')))

    def platform_task(self,target):
        with self.lock:
            job=self.latest if self.latest and self.latest.get('target')==target else None
            state=dict(job=copy.deepcopy(job),busy=bool(self.active),mode_step=self.mode_step if job else None)
            if not job:
                last=next((run for run in self.recent_runs(limit=100) if run['target']==target),None)
                if last:state['job']=json.loads((self.root/last['id']/'result.json').read_text(encoding='utf8'))
            state['running_here']=bool(job and self.active==job['id'])
            return state

    def recent_runs(self,limit=12):
        runs=[]
        for folder in sorted(self.root.glob('duck1-*'),reverse=True):
            if not (folder/'result.json').is_file():continue
            try:
                plan=json.loads((folder/'plan.json').read_text(encoding='utf8'))
                runs.append({k:plan[k] for k in ('id','prompt','target','received')})
            except (OSError,KeyError,ValueError):
                continue
            if len(runs)>=limit:break
        return runs

    def preview(self,data):
        prompt=data.get('prompt')
        from memory import Memory
        started=time.monotonic()
        if not isinstance(prompt,str) or not prompt.strip() or len(prompt)>4000:raise ValueError('請輸入 1～4000 字的任務')
        plan=None
        options=data.get('options') or {}
        if data.get('workbench'):
            from watch_skills import select_watch
            from explore_skills import select_explore
            loop=select_explore(prompt) or select_watch(prompt,bool(options.get('greet_people')))
            if loop and not loop.get('sequence'):
                plan=dict(steps=[dict(skill=s) for s in loop.get('skills',[])],watch_plan=loop,
                          source='已登錄條件計畫',model=None)
            if any(options.get(k) for k in ('benchmark','interrupt_seated_wait','fresh_rules','greet_people')) or options.get('compose') is False:
                plan=dict(steps=[],source='執行時規劃',runtime=True,model=None)
        if plan is None:
            try:plan=make_plan(prompt,self.hub,data.get('model'),Memory(self.root.parent/'plan-memory.sqlite'))
            except ValueError as exc:
                if not data.get('workbench'):raise
                plan=dict(steps=[],source='執行時規劃',runtime=True,model=None,reason=str(exc))
        plan['planning_s']=round(time.monotonic()-started,3)
        plan.setdefault('model_calls',0)
        key=uuid.uuid4().hex
        result=dict(prompt=prompt,**plan,token=key,requested_model=data.get('model'),requires_control=any(s['skill'] not in READ_ONLY for s in plan['steps']))
        from .registry import SKILLS
        from floor_marking import target_side
        result['unavailable_on_duck']={s['skill']:'目前實機缺少 '+s['skill']+' 的執行介面' for s in plan['steps'] if s['skill'] not in SKILLS}
        if plan.get('watch_plan') or plan.get('runtime'):
            result['unavailable_on_duck']['runtime']=plan.get('reason') or '此長程條件或執行中產碼策略目前只有模擬執行器。'
        for s in plan['steps']:
            if s['skill']=='approach_object' and (s.get('nearest') or target_side(s['target']) is not None):
                result['unavailable_on_duck']['approach_object']='實機尚未驗證最近實例環視或地面線停距'
        from .isaac import SUPPORTED
        from .registry import PORTABILITY_NOTES
        result['unavailable_on_isaac']={s['skill']:PORTABILITY_NOTES.get(s['skill'],'Isaac 尚未接通這個技能。')
                                      for s in plan['steps'] if s['skill'] not in SUPPORTED}
        with self.lock:
            self.previewed={k:v for k,v in self.previewed.items() if time.monotonic()-v[0]<600}
            self.previewed[key]=(time.monotonic(),result)
        return result

    def start(self,token,vision=None,target='duck1',scene='watch_open',reference_cm=None):
        with self.lock:
            if self.active:raise ValueError('一號機已有任務')
            if target!='isaac' and target not in self.devices:raise ValueError('未知執行平台')
            entry=self.previewed.get(token)
            if not entry or time.monotonic()-entry[0]>600:raise ValueError('請重新預覽任務')
            plan={k:v for k,v in entry[1].items() if k!='token'}
            if target!='isaac' and plan.get('unavailable_on_duck'):raise ValueError('；'.join(plan['unavailable_on_duck'].values()))
            if reference_cm is not None and (not finite(reference_cm) or reference_cm<=0 or
                    sum(s['skill']=='depth.target_range' for s in plan['steps'])!=1):
                raise ValueError('直尺基準需為正數，且計畫內須有一個指定物件測距步驟')
            if target=='isaac':
                from .isaac import SUPPORTED
                if self.sim_bridge:
                    from scene_layout import validate_scene
                    validate_scene(scene)
                missing={s['skill'] for s in plan['steps']}-SUPPORTED
                if missing or self.sim_bridge is None:raise ValueError('Isaac 尚未接上：'+', '.join(sorted(missing)))
            self.previewed.pop(token)
            key='duck1-'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]
            folder=self.root/key
            folder.mkdir()
            self.latest=dict(id=key,**plan,target=target,scene=scene if target=='isaac' else None,events=[],state='連線檢查',received=time.time(),vision_model=vision)
            if reference_cm is not None:self.latest['reference_cm']=reference_cm
            (folder/'plan.json').write_text(json.dumps(self.latest,ensure_ascii=False),encoding='utf8')
            self.active=key;self.cancelled=False;self.pulse=time.monotonic()
            threading.Thread(target=asyncio.run,args=(self.execute(folder),),daemon=True).start()
            return dict(id=key)

    def signal(self,key,stop):
        with self.lock:
            if key!=self.active:
                if not self.active and self.latest and key==self.latest['id']:
                    return {'ok':True,'finished':True}
                raise ValueError('任務已結束或已變更')
            if stop:self.cancelled=True
            else:self.pulse=time.monotonic()
        return {'ok':True}

    def event(self,folder,step,skill,phase,**detail):
        with self.lock:
            row=dict(step=step,skill=skill,phase=phase,elapsed_s=round(time.time()-self.latest['received'],3),**detail)
            with (folder/'trace.jsonl').open('a',encoding='utf8') as f:f.write(json.dumps(row,ensure_ascii=False)+'\n')
            self.latest['events'].append(row)

    def finish_step(self,key,number):
        with self.lock:
            if not self.active or key!=self.active or type(number) is not int or self.mode_step!=number:
                raise ValueError('技能已結束或步驟已變更')
            self.finish_requested=True
            return {'ok':True}

    async def execute(self,folder):
        steps=self.latest['steps']
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=7)) as http:
            idx=0
            sim=self.latest.get('target')=='isaac'
            device=self.devices.get(self.latest.get('target'),self.devices['duck1'])
            duck=Gateway(http,device['base'],lambda method,**data:self.event(folder,idx,method,'中台工具',result=data),
                         profile=device['profile'],rgbd=device['rgbd'])
            task=asyncio.current_task()
            async def watch():
                while True:
                    await asyncio.sleep(.15)
                    with self.lock:expired=self.cancelled or time.monotonic()-self.pulse>5
                    if expired:task.cancel();return
            monitor=asyncio.create_task(watch())
            error=None
            failed_state='已結束，請查看原因'
            try:
                if sim:
                    from .isaac import IsaacSession
                    duck=IsaacSession(self.sim_bridge,folder)
                    await duck.begin(self.latest['scene'])
                else:
                    await duck.check()
                    if any(s['skill'] not in READ_ONLY for s in steps):await duck.acquire()
                with self.lock:self.latest['state']='執行中'
                outcomes={}
                search_results={}
                for idx,step in enumerate(steps,1):
                    name=step['skill']
                    guard=step.get('when')
                    if guard and outcomes.get(guard['step'])!=guard['outcome']:
                        self.event(folder,idx,name,'略過',condition=guard,observed=outcomes.get(guard['step']))
                        continue
                    self.event(folder,idx,name,'開始',arguments=step)
                    if name in MODES:
                        with self.lock:self.mode_step=idx;self.finish_requested=False
                    emit=lambda phase,**data:self.event(folder,idx,name,phase,result=data)
                    try:
                        if name in ('approach_object','find_object'):
                            prior=search_results.get(guard['step'] if guard else idx-1) if name=='approach_object' else None
                            if name=='find_object' and not step.get('nearest'):
                                needs_position=any(s['skill']=='approach_object' for s in steps[idx:])
                                value=await self.survey(duck,folder,idx,step,needs_position)
                            else:value=await self.approach(duck,folder,idx,step,prior)
                            if name=='find_object':
                                if value.get('disposition')=='found':search_results[idx]=value
                        elif sim and name not in ('vision.observe','vision.locate_visible','depth.target_range'):value=await duck.step(step,lambda:self.finish_requested,emit)
                        elif name in MODES:
                            runner=flamingo if name=='motion.single_leg' else delegated
                            value=await runner(duck,step,lambda:self.finish_requested,emit)
                        else:value=await self.step(duck,folder,idx,step)
                    finally:
                        with self.lock:self.mode_step=None;self.finish_requested=False
                    outcomes[idx]=value.get('disposition')
                    self.event(folder,idx,name,'回報',result=value)
            except asyncio.CancelledError:
                error='操作員停止' if self.cancelled else '控制頁心跳中斷'
            except ApproachStopped as exc:
                error=str(exc)
                failed_state='物件搜尋未完成，已停止' if steps[idx-1]['skill']=='find_object' else '目標尚未抵達，已停止'
            except ClearanceStop as exc:
                error=str(exc)
                failed_state='淨空受限，已停止'
            except Exception as exc:
                error=f'{type(exc).__name__}: {exc}'[:500]
            finally:
                monitor.cancel()
                try:await duck.release(error is not None)
                except Exception as exc:
                    failed_state='停止／釋放回執未確認'
                    error=(error or '')+f' 停止／釋放回執未確認 ({type(exc).__name__}: {exc})'
                with self.lock:
                    if error:self.event(folder,0,'session','結束',reason=error)
                    self.latest.update(state=failed_state if error else '執行完成',elapsed_s=round(time.time()-self.latest['received'],3))
                    try:
                        tmp=folder/'result.tmp'
                        tmp.write_text(json.dumps(self.latest,ensure_ascii=False,indent=2),encoding='utf8')
                        os.replace(tmp,folder/'result.json')
                    finally:self.active=None

    async def step(self,duck,folder,idx,step,*,sample=None,slow=False,side_reference=None):
        name=step['skill']
        from .portable import CONTRACTS,execute_field
        if name in ('walk_forward','turn_relative','motion.move','motion.velocity_pulse','native.move'):
            if name not in ('motion.velocity_pulse','native.move') or any(step[k] for k in ('vx','vy','vyaw')):
                start_range=await duck.wait_for_start_range()
                self.event(folder,idx,name,'起步前 ToF',result=start_range)
        if name in CONTRACTS:
            return await execute_field(duck,name,{k:v for k,v in step.items() if k not in ('skill','when')})
        if name=='system.status':return await duck.check()
        if name=='depth.front_clearance':
            s=await duck.check()
            if s['front_cm'] is None:raise ValueError('缺少新鮮前方 ToF 回波')
            return {k:s[k] for k in ('front_cm','sensor_age_s','front_age_s','profile')}
        if name in ('vision.observe','vision.locate_visible','depth.target_range'):
            suffix=str(idx) if sample is None else f'{idx}-{sample}'
            if name=='depth.target_range' and self.latest['target']!='isaac':
                async def observe(attempt):
                    tag=suffix if attempt==1 else f'{suffix}-r{attempt}'
                    return await self.observation(duck,folder,idx,step,tag)
                async def probe(attempt):
                    return await self.observation(duck,folder,idx,step,f'{suffix}-r{attempt}',probe_only=True)
                def record(message,result):
                    self.event(folder,idx,name,'原地複核',result=dict(result,message=message))
                follow=probe if step.get('range_source')=='target_and_floor' and approach_sensors.current(duck) else None
                from .upright_range import cup_probe_target
                return await target_range.verified_range(observe,record,probe=follow,acquisition_goal_cm=step.get('acquisition_goal_cm'),
                                                         side_reference=side_reference,cup_floor_probe=cup_probe_target(step['target']))
            return await self.observation(duck,folder,idx,step,suffix)
        duck.state()
        if name=='walk_forward':
            try:
                return await duck.forward(step['cm'],slow=slow)
            except ForwardClearanceStop as exc:
                self.event(folder,idx,name,'前進受限',result=dict(message=str(exc),**exc.details))
                raise
        if name=='turn_relative':
            try:return await duck.turn(step['degrees'])
            except TurnClearanceStop as exc:
                self.event(folder,idx,name,'轉向受限',result=dict(message=str(exc),**exc.details))
                raise
        if name=='held_call':return await duck.held_call(step['seconds'])
        if name in ('motion.sit','motion.stand'):return await duck.posture('sit' if name=='motion.sit' else 'stand')
        if name in ('motion.roulade','motion.tumble'):return await duck.roll_once(name.split('.')[1])
        if name=='motion.seated_move':return await duck.seated_move(step['direction'],step['seconds'])
        if name in ('motion.kick_left','motion.kick_right','motion.ground_pick','motion.soma_step','motion.soma_bow'):
            return await duck.native_clip(name.split('.')[1])
        if name in ('settle','motion.stop'):
            await duck.rpc('robot.stop')
            s=await duck.wait_for(lambda s:duck.quiet(s) and (name=='motion.stop' or s['policy']=='stand' and duck.steady_imu(s)))
            return dict(policy=s['policy'],board_t=s['t'],velocity=s['move']['applied'],
                        disposition='standing' if name=='settle' else 'stopped')
        if name=='native.head_yaw':
            return await duck.head(step['yaw'])
        if name=='short_chirp':
            for n in range(step['count']):
                await duck.check(control=True);duck.state()
                await duck.rpc('robot.sound',{'tag':'chirp'})
                self.event(folder,idx,name,'中台接受叫聲',number=n+1)
                await asyncio.sleep(.40)
            return dict(accepted=step['count'],evidence='robot.sound 回執')
        if name=='wait':
            previous=duck.state()['policy'];end=time.monotonic()+step['seconds']
            while time.monotonic()<end:
                if duck.state()['policy']!=previous:raise ValueError('等待中姿態已切換')
                await asyncio.sleep(.05)
            return dict(policy=previous,seconds=step['seconds'])
        raise ValueError('實機技能未註冊')

    async def locate(self,folder,idx,data,target,named_box,*,check_corridor=None):
        from hub_vlm import HubGrounder
        def locate():
            requested=self.latest['vision_model']
            if requested=='auto' or not requested:
                self.hub.read()
                requested=(self.hub.auto_pair() or {}).get('primary')
            selected=self.hub.select_vision(requested)
            if not selected:raise ValueError('沒有可用的 VLM')
            cfg=self.hub.config
            return HubGrounder(folder/'vlm.jsonl').ground(data,target,object_target=True,
                run=folder.name,step=idx,model=selected,mode=self.hub.vision_modes[selected],
                connection=(cfg.api_key,cfg.api_base),named_target_box=named_box,
                check_corridor=named_box if check_corridor is None else check_corridor)
        return await asyncio.to_thread(locate)

    async def observation(self,duck,folder,idx,step,suffix,*,probe_only=False):
        name=step['skill']
        await duck.check()
        pair=None
        if name=='depth.target_range' and self.latest['target']!='isaac':
            def rejected(evidence):
                phase={'restart_fusion':'重啟融合取像','reconnect_depth':'重新訂閱 ToF'}.get(
                    evidence.get('recovery'),'捨棄不穩定影格')
                self.event(folder,idx,name,phase,result=dict(evidence,sample=suffix))
            try:
                data,pair=await target_range.capture(duck,on_reject=rejected)
            except target_range.RangeStreamUnavailable as exc:
                self.event(folder,idx,name,'測距資料中斷',result=dict(exc.evidence,message=str(exc),sample=suffix))
                raise
            seq=pair['seq']
            tracker=approach_sensors.current(duck)
            if 'raw_tof_diagnostic' not in pair and tracker and tracker.reference and tracker.target==step['target']:
                prior=tracker.reference[1]
                if prior.get('box') and prior.get('distance_mm') is None:
                    pair['raw_tof_diagnostic']=await target_range.raw_range_diagnostic(duck,pair['tof_seq'])
            pair_file=f'rgbd-{suffix}.json'
            (folder/pair_file).write_text(json.dumps(pair,ensure_ascii=False),encoding='utf8')
        else:data,seq=await duck.picture()
        filename=f'frame-{suffix}.jpg'
        (folder/filename).write_bytes(data)
        result=dict(frame=f'/duck1/files/{folder.name}/{filename}',camera_sequence=seq)
        if step.get('range_source')=='target_and_floor':result['range_source']='target_and_floor'
        if pair:
            result.update(pair_file=f'/duck1/files/{folder.name}/{pair_file}',tof_sequence=pair['tof_seq'],
                          skew_ms=pair['skew_ms'],verified_sensor_pair=pair['paired'],width=pair['width'],height=pair['height'],
                          calibration_state=pair['calibration_state'],front_extent_mm=round(1000*pair['posture_after']['front_m'],1),
                          fusion_restarts=pair.get('fusion_restarts',0),depth_restarts=pair.get('depth_restarts',0),
                          observation_stream=pair.get('stream'),depth_source=pair.get('depth_source'))
        if name in ('vision.locate_visible','depth.target_range'):
            self.event(folder,idx,name,'取得影格',result=result.copy())
            options={'check_corridor':False} if step.get('range_source')=='target_and_floor' else {}
            tracker=approach_sensors.current(duck) if pair and options else None
            if tracker and tracker.target!=step['target']:
                tracker=None
            match=None
            async def project_pair():
                head_reference={}
                cells=await asyncio.to_thread(target_range.body_points,pair,head_reference=head_reference)
                result.update(head_reference,cells=cells,range_pose=pair['posture_after']['odom'],
                              range_head=pair['posture_after']['head'],
                              navigation_at_capture=pair['posture_after'].get('navigation_at_capture'))
            if tracker:
                if tracker.reference:
                    await project_pair()
                match,reason=await asyncio.to_thread(tracker.match,data,result,pair,range_probe='-r' in suffix)
                if not match:
                    result['grounding_reason']=reason
                    tracker.reference=None
            if match:
                used,mm,association=match.pop('measurement')
                raw=tracker.reference[1]['observation']
                identity_only=match.get('identity_only',False)
                result.update(grounding_source='stationary_rgb' if identity_only else 'stationary_rgb_tof',
                              tracking=match,observation=raw,model=None)
                self.event(folder,idx,name,'沿用目標框',result=dict(frame=result['frame'],camera_sequence=seq,
                           tof_sequence=pair['tof_seq'],**match,message='RGB 確認同一物件，重新量測這張的深度'
                           if identity_only else '原地新影格與新深度確認同一表面'))
            else:
                if probe_only:raise target_range.ProbeBoxLost('補拍的影像無法沿用同一目標框')
                answer=await self.locate(folder,idx,data,step['target'],name=='depth.target_range',**options)
                raw=answer['raw']
                result.update(model=answer['model'],observation=raw,latency_s=answer['latency_s'],grounding_source='vlm')
            if type(raw.get('found')) is not bool or not isinstance(raw.get('confidence'),(float,int)) or raw['confidence']<.55:
                self.event(folder,idx,name,'辨識未確認',result=result.copy())
                if name=='depth.target_range' and type(raw.get('found')) is bool:
                    raise target_range.NoTargetInFrame('VLM 證據不足，無法確認目標',result)
                raise ValueError('VLM 證據不足，無法判定條件分支')
            result['disposition']='found' if raw['found'] else 'not_found'
            if name=='depth.target_range':
                if not raw['found']:
                    self.event(folder,idx,name,'辨識未確認',result=result.copy())
                    raise target_range.NoTargetInFrame('視野內未確認指定物件',result)
                result['box']=raw['box']
                if pair:
                    import math
                    k=pair['camera_matrix']
                    result['rgb_half_fov_tan']=[(pair['width']-1)/(2*k[0][0]),(pair['height']-1)/(2*k[1][1])]
                    u=(raw['box'][0]+raw['box'][2])*.5*(pair['width']-1)
                    result['bearing_deg']=math.degrees(math.atan2(k[0][2]-u,k[0][0]))
                else:
                    import math
                    result['bearing_deg']=math.degrees(math.atan((1-raw['box'][0]-raw['box'][2])*math.tan(math.pi/8)))
                if pair:
                    if 'cells' not in result:await project_pair()
                    cells=result['cells']
                    result['local_ground']=target_range.local_ground(cells,raw['box'],pair['width'],pair['height'])
                    if not match:
                        association={}
                        used,mm=target_range.associate(cells,raw['box'],pair['width'],pair['height'],evidence=association,outline=pair.get('outline'))
                    result.update(association=association,used=[[p['row'],p['col']] for p in used],distance_mm=mm)
                    result['face_lateral_cm']=target_range.face_lateral_cm(used)
                    if tracker and not match:
                        tracker.reference=(data,result.copy())
                    if mm is None:
                        self.event(folder,idx,name,'測距未確認',result=result)
                        raise target_range.UnconfirmedRange(result)
                else:
                    result.update(await duck.request('execute',binding={'kind':'target_range'},
                                                    arguments={'frame_id':seq,'box':raw['box']}))
                reference=self.latest.get('reference_cm')
                if reference is not None:
                    result.update(ruler_cm=reference,error_cm=round(result['distance_mm']/10-reference,2))
        return result

    async def survey(self,duck,folder,idx,step,needs_position):
        from approach_execution import IsaacMotionIO
        from .approach_io import FieldApproachIO,SessionApproachIO
        from .approach_motion import GuardedDrive
        target=step['target'];sim=self.latest['target']=='isaac'
        adapter=(SessionApproachIO if sim else FieldApproachIO)(self,duck,folder,idx,target)
        adapter.skill='find_object'
        adapter.object_guided=True
        drive=GuardedDrive.for_object(duck if sim else adapter,IsaacMotionIO(adapter,duck) if sim else adapter,adapter)
        result=await self.sweep_target(adapter,drive,needs_position)
        if result['disposition']=='inconclusive':raise ApproachStopped(result['reason'])
        return result

    async def sweep_target(self,adapter,drive,needs_position,*,front_checked=False):
        from panoramic_survey import search_sweeps,sim_sweep,front_handoff,visible_from_start
        from semantic_approach import assess_grounding
        from object_search import synchronized
        from .head_sweep import field_sweep
        from hub_vlm import printed_label,label_matches
        duck,folder,idx,target=adapter.duck,adapter.folder,adapter.step,adapter.target
        sim=self.latest['target']=='isaac'
        origin=await adapter.hold(.45)
        if needs_position and not front_checked:
            ahead=await visible_from_start(adapter,adapter,target,adapter.ground)
            if ahead is not None:return ahead
        async def scan(number,waypoints):
            if not sim:return await field_sweep(duck,folder,idx,number,waypoints)
            return await sim_sweep(duck,duck.transport.folder,folder,idx,number,waypoints)
        async def recognize(shot):
            f=shot['receipt'];path=Path(f['image_path'])
            frame='/duck1/files/'+folder.name+'/'+path.name
            self.event(folder,idx,'vision.locate_visible','取得影格',result=dict(frame=frame,camera_sequence=f['frame_id']))
            answer=await self.locate(folder,idx,path.read_bytes(),target,True,check_corridor=False)
            raw=answer['raw']
            label=printed_label(target)
            if label and raw.get('found') and not label_matches(label,raw.get('visible_text','')):
                raw=dict(raw,found=False,label_unreadable=True)
            self.event(folder,idx,'vision.locate_visible','辨識結果',result=dict(frame=frame,model=answer['model'],
                       observation=raw,latency_s=answer['latency_s'],camera_sequence=f['frame_id']))
            return raw
        def trace(event,**data):
            if event=='head_sweep_capture':data['frame']=f'/duck1/files/{folder.name}/'+data['panorama']
            adapter(event,**data)
        result=await search_sweeps(target,origin,scan,adapter.pose,drive.face_heading,recognize,trace,folder,idx)
        if result['disposition']!='found' or not needs_position:return result
        ahead=await front_handoff(adapter,adapter,target,result,adapter.ground)
        if ahead is not None:return ahead
        if not await drive.face_heading(result['heading_deg']):
            return dict(result,disposition='inconclusive',reason='找到候選，但機身未對準')
        shot=await adapter.use('vision.observe',{'view':'front'})
        f,p=shot['receipt'],shot['pose']
        surface=None
        why='正前方缺少站穩的 RGB／ToF 配對'
        if f.get('ok') and not p.get('down') and synchronized(f):
            raw=await adapter.ground(f['frame_id'],target,False)
            surface,why,_=assess_grounding(raw,f,p,None)
        adapter('front_recheck',t=p['t'],frame_id=f['frame_id'],sweep_frame=result['frame'],
                heading_deg=result['heading_deg'],accepted=bool(surface),reason=why)
        if not surface:return dict(result,disposition='inconclusive',reason=why)
        adapter('target_tof',t=p['t'],frame_id=f['frame_id'],target=target,**surface)
        return dict(result,sweep_frame=result['frame'],frame=f['frame_id'],surface_xy=surface['xy'],gap_cm=surface['gap_cm'])

    async def approach(self,duck,folder,idx,step,prior=None):
        from approach_execution import IsaacMotionIO, run
        from semantic_approach import UnusableExposure
        from .approach_io import FieldApproachIO, SessionApproachIO
        if self.latest['target']=='isaac':
            adapter=SessionApproachIO(self,duck,folder,idx,step['target'])
            motion=IsaacMotionIO(adapter,duck)
        else:
            adapter=motion=FieldApproachIO(self,duck,folder,idx,step['target'])
        adapter.skill=step['skill']
        if step['skill']=='approach_object':
            adapter.acquisition_goal_cm=step.get('standoff_cm')
        adapter.sweep_for_approach=lambda drive:self.sweep_target(adapter,drive,True,front_checked=True)
        from .approach_io import attach_lost_recovery
        attach_lost_recovery(adapter,self.latest['target']=='isaac')
        adapter.branch_result=prior
        params={k:v for k,v in step.items() if k not in ('skill','when')}
        try:
            if step['skill']=='find_object':
                from object_search import search
                from .approach_motion import GuardedDrive
                adapter.object_guided=True
                drive=GuardedDrive.for_object(duck if self.latest['target']=='isaac' else adapter,motion,adapter)
                result=await search(adapter,drive,adapter,step['target'],adapter.ground,step.get('nearest',False))
                if result['disposition'] not in ('found','not_found'):
                    self.event(folder,idx,step['skill'],'搜尋未完成',result=result)
                    raise ApproachStopped(result['reason'])
                return result
            observation_scope=nullcontext()
            if isinstance(adapter,FieldApproachIO):
                def sensor_event(phase,**evidence):
                    self.event(folder,idx,'depth.target_range',phase,result=evidence)
                observation_scope=approach_sensors.ApproachSensors(duck,step['target'],sensor_event).subscribe()
            async with observation_scope:
                value=await run(adapter,duck if self.latest['target']=='isaac' else adapter,
                                adapter,params,adapter.ground,folder,motion)
        except UnusableExposure as exc:
            value=dict(disposition='stopped_unconfirmed',target=step['target'],reason=str(exc))
        finally:
            if isinstance(adapter,FieldApproachIO) and adapter.veto_archive is not None:
                await adapter.veto_archive
        if value.get('disposition')!='arrived':
            self.event(folder,idx,step['skill'],'未抵達' if step['skill']=='approach_object' else '搜尋未完成',result=value)
            raise ApproachStopped(value.get('reason') or '抵達尚未確認，已停止')
        return value

    def file(self,path):
        m=re.fullmatch(r'/duck1/files/(duck1-\d{8}-\d{6}-[a-f0-9]{6})/(frame-\d{1,2}(?:-\d{1,2})?(?:-r[2-6])?\.jpg|sweep-\d+-(?:lost-)?\d+-\d+(?:-\d+)?\.jpg|sweep-panorama-\d+-\d+\.jpg|head-survey-\d+\.json|rgbd-\d{1,2}(?:-\d{1,2})?(?:-r[2-6])?\.json|veto-\d{1,3}-\d{1,16}\.jpg|clearance-\d{1,3}-\d{1,5}-\d{1,16}\.json|result\.json|trace\.jsonl)',path)
        if not m:return None
        return self.root/m[1]/m[2]

