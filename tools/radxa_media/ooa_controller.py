"""Generic NOOA capability supervisor; no chair-specific execution workflow."""
import asyncio
import base64
import copy
import json
import math
from pathlib import Path
import time
import uuid
from agent_harness import NooaWorker, HarnessError
from nooa_model import public_settings
from ooa_capabilities import MicroDuckCapabilities, source_hashes

TERMINAL = {'succeeded','not_found','blocked','failed','cancelled','answered'}


class OOAController:
    def __init__(self, app, backend, worker_factory=NooaWorker):
        self.app, self.backend = app, backend
        self.tools = MicroDuckCapabilities(backend)
        self.worker_factory = worker_factory
        self.task = self.runner = None
        self.preview = None
        self.lock = asyncio.Lock()

    def status(self):
        validation=None;path=Path(self.app['state'])/'capability-validation.json'
        if path.exists():
            try:
                r=json.loads(path.read_text(encoding='utf-8'))
                validation=dict(tested=len(r['cases']),expected=r.get('expected_cases'),
                    passed=sum(bool(c['passed']) for c in r['cases']),
                    completed=r.get('completed',False),hardware_test_ready=r.get('hardware_test_ready',False),
                    failed=sorted(set(r.get('failed_cases',[]))))
            except (OSError,ValueError,KeyError):pass
        return {'controller':'NOOA / existing MicroDuck capabilities',
                'model':public_settings(), 'model_configured':public_settings()['configured'],
                'physical_motion_enabled':False,'backend':self.backend.status(),
                'capabilities':self.tools.describe(), 'validation':validation,'task':copy.deepcopy(self.task),
                'preview':copy.deepcopy(self.preview)}

    async def prepare_scene(self, scenario):
        if scenario not in ('front','right','absent'):raise ValueError('場景無效')
        if self.backend.status().get('hardware_enabled'):raise HarnessError('場景切換僅限模擬')
        result=await self.backend.prepare_scene(scenario)
        if not result.get('ok'):raise HarnessError(result.get('error','場景載入失敗'))
        self.preview=result
        self.task=None

    async def load_scene(self, scenario):
        async with self.lock:
            if self.runner and not self.runner.done():raise HarnessError('請先停止目前任務再切換場景')
            await self.prepare_scene(scenario)
            return self.status()

    def record(self, kind, **value):
        self.task['events'].append({'sequence':len(self.task['events'])+1,'at':time.time(),'kind':kind,**value})
        folder=Path(self.app['state'])/'ooa-tasks';folder.mkdir(parents=True,exist_ok=True)
        path=folder/(self.task['id']+'.json');temp=path.with_suffix('.tmp')
        temp.write_text(json.dumps(self.task,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
        for attempt in range(100):
            try:temp.replace(path);break
            except PermissionError:
                if attempt==99:raise
                time.sleep(.01)

    def finish(self, status, message):
        self.task.update(status=status,message=message)
        self.record('terminal',state=status,message=message)

    async def start(self, text, mode='isaac', scenario=None):
        if not isinstance(text,str) or not 1 <= len(text.strip()) <= 2000:
            raise ValueError('任務內容須為 1–2000 字')
        if mode != 'isaac':
            raise ValueError('此 controller 僅使用 Isaac 後端')
        if scenario is not None and scenario not in ('front','right','absent'):raise ValueError('場景無效')
        async with self.lock:
            if self.runner and not self.runner.done():raise HarnessError('請先停止目前任務')
            if not self.backend.status().get('ready'):raise HarnessError('Isaac 模擬尚未就緒')
            if self.backend.status().get('hardware_enabled'):raise HarnessError('此驗證 controller 禁止實機後端')
            if not public_settings()['configured']:raise HarnessError('模型尚未設定')
            if scenario is not None:await self.prepare_scene(scenario)
            self.task=dict(id=uuid.uuid4().hex,input=text.strip(),mode='isaac',status='accepted',
                message='已接收任務',started_at=time.time(),events=[],goal=None,observation=None,range=None,
                planner='NOOA + '+public_settings()['model'],source_hashes=source_hashes(),
                backend_evidence=self.backend.status(),
                scenario=self.backend.status().get('scene'),
                motion_history=[],range_history=[],
                search_progress={'measured_sweep_deg':0.,'remaining_deg':0.,'return_verified':False})
            self.record('accepted',message='既有 MicroDuck 能力 → Isaac PhysX；實機輸出禁止')
            self.runner=asyncio.create_task(self.run())
            return self.status()

    async def run(self):
        worker=self.worker_factory('isaac')
        fresh_image=False;range_frames=[];rotation_count=0;last_receipt=None;read_failures=0
        previous_heading=None;observed_headings=[]
        try:
            self.task['status']='running'
            async with asyncio.timeout(1200):
                goal=await worker.call('goal',text=self.task['input'])
                self.task['goal']=goal
                self.task['search_progress']['remaining_deg']=goal['search_budget_deg']
                self.record('goal',result=goal,inference=worker.last_inference)
                for index in range(128):
                    state={k:self.task[k] for k in ('input','goal','observation','range','search_progress','motion_history','range_history')}
                    state.update(recent_events=self.task['events'][-6:],verified_range_samples=len(range_frames),
                                 last_receipt=last_receipt,steps_remaining=128-index)
                    jpeg=base64.b64encode(self.backend.last_image.read_bytes()).decode() if fresh_image and self.backend.last_image else None
                    call=await worker.call('step',state=state,capabilities=self.tools.describe(),jpeg_b64=jpeg)
                    name,args=call['name'],call.get('arguments',{})
                    self.task['message']=call['message']
                    self.record('decision',action=name,message=call['message'],arguments=args,inference=worker.last_inference)
                    if name=='clarify':self.finish('blocked',call['message']);return
                    if name=='reply':
                        if goal['completion']!='chat':raise HarnessError('動作任務不能只以文字回答當作完成')
                        self.finish('answered',call['message']);return
                    if name=='done':
                        if goal['completion'] in ('target_range','search_then_range') and len(range_frames)<2:
                            raise HarnessError('尚無兩個不同新影像的目標距離驗證')
                        if goal['completion']=='action_receipt' and (not last_receipt or not last_receipt.get('ok')):
                            raise HarnessError('沒有成功的能力執行回報')
                        self.finish('succeeded',call['message']);return
                    if name=='not_found':
                        if not fresh_image:raise HarnessError('未取得轉向後的新影像，不能宣告未找到')
                        progress=self.task['search_progress']
                        if goal['search_budget_deg'] and not progress['return_verified']:
                            raise HarnessError('尚未以角度回授確認搜尋一圈並回到起始方向')
                        self.finish('not_found',call['message']);return
                    moving=name in ('motion.move','native.move','motion.velocity_pulse')
                    if moving and not fresh_image and goal['completion'] in ('target_range','search_then_range'):
                        raise HarnessError('移動／轉向前需有目前方向的新觀測')
                    forward=(name=='motion.move' and args.get('direction')=='forward') or (name in ('native.move','motion.velocity_pulse') and args.get('vx',0)>0)
                    if forward and goal['completion'] in ('target_range','search_then_range'):
                        measured=self.task['range']
                        if (not measured or measured.get('frame_id')!=self.task['observation'].get('frame_id') or
                                not measured.get('calibrated') or measured['distance_mm']<=goal['target_mm']+10):
                            raise HarnessError('沒有仍適用的新目標距離，或已在停止範圍內')
                        if not self.task['observation'].get('head_forward_verified'):
                            raise HarnessError('接近前需確認鏡頭朝前並重新量測')
                        if name=='motion.move' and ('duration_s' not in args or not .2<=args['duration_s']<=1):
                            raise HarnessError('目標接近使用既有 move duration_s，單段限 0.2–1 秒')
                        if name=='native.move':raise HarnessError('目標接近必須使用有期限並自動停止的速度脈衝')
                    receipt=await self.tools.call(name,args)
                    self.record('tool_result',tool=name,result=receipt)
                    last_receipt=receipt
                    if not receipt.get('ok') and name=='depth.target_range' and receipt.get('state')=='insufficient_roi_samples':
                        self.task['range']=None;range_frames=[];read_failures+=1
                        if read_failures<=3:continue
                    if not receipt.get('ok') or receipt.get('state') in ('motion_partial','not_observed'):
                        raise HarnessError(receipt.get('error') or receipt.get('message') or '未確認能力執行完成；不自動重試')
                    yaw=receipt.get('imu_yaw_rad')
                    has_heading=type(yaw) in (int,float) and math.isfinite(yaw)
                    progress=self.task['search_progress'];budget=goal['search_budget_deg']
                    if has_heading and budget:
                        if previous_heading is not None:
                            delta=math.degrees(math.atan2(math.sin(yaw-previous_heading),math.cos(yaw-previous_heading)))
                            progress['measured_sweep_deg']+=delta*(1 if goal['search_direction']=='turn_left' else -1)
                        previous_heading=yaw
                        if name=='vision.observe' and receipt.get('head_forward_verified'):
                            observed_headings.append(math.degrees(yaw)%360)
                        ordered=sorted(set(round(v,6) for v in observed_headings))
                        gaps=[(ordered[(i+1)%len(ordered)]-v)%360 for i,v in enumerate(ordered)] if len(ordered)>1 else [360]
                        sweep=progress['measured_sweep_deg']
                        progress.update(remaining_deg=max(0,budget-sweep),max_unobserved_gap_deg=max(gaps),
                            return_verified=bool(abs(sweep-budget)<=3 and max(gaps)<=40))
                        if sweep>budget+5:raise HarnessError('搜尋超過一圈，已停止')
                    if name=='vision.observe':
                        self.task['observation']=receipt;fresh_image=True
                        self.task['range']=None
                    if name=='depth.target_range':
                        read_failures=0
                        mm=receipt.get('distance_mm')
                        if type(mm) not in (int,float) or not math.isfinite(mm) or not receipt.get('calibrated'):
                            raise HarnessError('沒有可靠的目標距離')
                        if not fresh_image or receipt['frame_id']!=self.task['observation']['frame_id']:
                            raise HarnessError('影像與深度 evidence ID 不一致')
                        self.task['range']=receipt
                        self.task['range_history']=(self.task['range_history']+[receipt])[-8:]
                        if abs(mm-goal['target_mm'])<=10:
                            if receipt['frame_id'] not in range_frames:range_frames.append(receipt['frame_id'])
                        else:range_frames=[]
                    if moving:
                        self.task['motion_history']=(self.task['motion_history']+[dict(tool=name,arguments=args,result=receipt)])[-8:]
                        fresh_image=False;range_frames=[]
                        self.task.update(observation=None,range=None)
                        evidence=receipt.get('evidence',{})
                        if 'observed_degrees' in evidence or (name=='motion.velocity_pulse' and args.get('vyaw')):
                            rotation_count+=1
                            if rotation_count>24:raise HarnessError('超過有界轉向次數')
                            sign=1 if args.get('direction')==goal['search_direction'] else -1
                            progress=self.task['search_progress']
                            if has_heading and budget:delta=0.
                            elif 'settled_heading_delta_deg' in receipt:
                                delta=receipt['settled_heading_delta_deg']*(1 if goal['search_direction']=='turn_left' else -1)
                            else:delta=sign*evidence['observed_degrees']
                            progress['measured_sweep_deg']+=delta
                            sweep=progress['measured_sweep_deg'];budget=goal['search_budget_deg']
                            if not (has_heading and budget):progress.update(remaining_deg=max(0,budget-sweep),
                                return_verified=bool(budget and abs(sweep-budget)<=3))
                            if budget and sweep>budget+5:raise HarnessError('搜尋超過一圈，已停止')
                    elif name in ('motion.look','motion.nod','motion.shake','motion.tilt','motion.sit','motion.stand',
                                  'motion.pick','motion.roulade','native.head','native.do','native.init','native.enable','native.relax'):
                        fresh_image=False;range_frames=[]
                        self.task.update(observation=None,range=None)
                raise HarnessError('已達任務步數上限')
        except asyncio.CancelledError:
            await self.backend.stop();self.finish('cancelled','任務已取消');raise
        except (HarnessError,ValueError,TimeoutError) as error:
            await self.backend.stop();self.finish('blocked',str(error))
        except Exception:
            await self.backend.stop();self.finish('failed','能力執行未完成；請檢查任務紀錄')
        finally:await worker.close()

    async def cancel(self):
        if self.runner and not self.runner.done():
            self.runner.cancel();await asyncio.gather(self.runner,return_exceptions=True)
        return self.status()

    async def close(self):await self.cancel()
