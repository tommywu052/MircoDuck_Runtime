"""Task controller. NOOA proposes typed actions; Python owns execution/evidence.

This first milestone deliberately has no physical movement capability. Replay
exercises the complete loop; live mode captures real images and stops at the
uncalibrated target-range boundary. No imports from NOOA in the media process.
"""
import asyncio
import base64
from contextlib import suppress
import copy
import json
import os
from pathlib import Path
import sys
import time
import uuid
from nooa_model import public_settings


TERMINAL = {'succeeded', 'not_found', 'blocked', 'failed', 'cancelled', 'answered'}
ACTIONS = {'observe', 'measure_target', 'approach', 'finish', 'not_found', 'clarify', 'reply'}
SCENARIOS = {'chair', 'no_chair', 'lost_target', 'invalid_depth'}


class HarnessError(RuntimeError):
    pass


class NooaWorker:
    """One cancellable subprocess per task, one outstanding RPC per worker."""
    def __init__(self, mode):
        self.mode, self.process = mode, None
        self.last_inference = None

    async def call(self, operation, **payload):
        if self.process is None:
            env = dict(os.environ, PYTHONUTF8='1', PYTHONUNBUFFERED='1')
            if env.get('DUCK_NOOA_NATIVE_WINDOWS') == '1':
                env['NOOA_SKIP_PLATFORM_CHECK'] = '1'
            # Provider/framework diagnostics must never enter the UI or block
            # an undrained stderr pipe; only allowlisted protocol errors return.
            self.process = await asyncio.create_subprocess_exec(
                env.get('DUCK_NOOA_PYTHON', sys.executable), '-u',
                str(Path(__file__).with_name('nooa_worker.py')), self.mode,
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL, env=env, limit=1_000_000)
        packet = json.dumps({'operation': operation, **payload}, allow_nan=False)+'\n'
        try:
            self.process.stdin.write(packet.encode())
            await self.process.stdin.drain()
            line = await asyncio.wait_for(self.process.stdout.readline(), 60)
            value = json.loads(line)
            if not value.get('ok'):
                raise HarnessError(value.get('error', 'NOOA worker 未完成'))
            self.last_inference = value.get('inference')
            return value['result']
        except (ValueError, OSError, TimeoutError) as error:
            raise HarnessError('NOOA worker 無回覆；請檢查獨立環境與模型設定。') from error

    async def close(self):
        process, self.process = self.process, None
        if process:
            if process.returncode is None:
                with suppress(ProcessLookupError):
                    process.kill()
            await process.wait()


class ReplayWorld:
    """Explicit synthetic world; never references a robot/camera/motion client."""
    source = 'simulation'

    def __init__(self, scenario):
        self.scenario, self.distance_mm, self.moves = scenario, 400, 0

    async def observe(self, worker):
        await asyncio.sleep(.1)
        found = self.scenario != 'no_chair' and not (self.scenario == 'lost_target' and self.moves)
        return {'chair_visible': found, 'target_id': 'fixture-chair' if found else None,
                'confidence': .98, 'summary': '模擬：前方有椅子' if found else '模擬：目前視野沒有椅子'}

    async def measure_target(self, observation):
        return {'distance_mm': None if self.scenario == 'invalid_depth' else self.distance_mm,
                'target_id': observation['target_id'], 'calibrated': self.scenario != 'invalid_depth',
                'reference': 'body_front_to_chair_surface', 'source': self.source}

    async def approach(self, step_mm):
        await asyncio.sleep(.15)
        self.moves += 1
        self.distance_mm -= step_mm
        return {'ok': True, 'simulated_step_mm': step_mm, 'source': self.source}


class LiveWorld:
    source = 'camera'

    def __init__(self, app):
        self.app = app

    async def observe(self, worker):
        from camera_stream import rotate_jpeg
        hub = self.app.get('camera_hub')
        if hub is None:
            raise HarnessError('此開發預覽未連接相機；請從 Duck 原網頁開啟實機觀察。')
        frames = hub.frames()
        try:
            async with asyncio.timeout(20):
                sequence, captured, jpeg = await anext(frames)
                if time.monotonic()-captured > 1:
                    raise HarnessError('相機影像已過期')
                jpeg = await asyncio.to_thread(rotate_jpeg, jpeg,
                    self.app['robot'].get('camera_rotation_cw', 0))
        finally:
            await frames.aclose()
        evidence = await worker.call('inspect', jpeg_b64=base64.b64encode(jpeg).decode())
        # A semantic detection is evidence of visibility, never metric distance.
        return {**evidence, 'target_id': 'camera-chair' if evidence['chair_visible'] else None,
                'frame_sequence': sequence, 'captured_monotonic': captured,
                'view': 'current_head_pose', 'front_alignment_verified': False}

    async def measure_target(self, observation):
        raise HarnessError('尚未建立椅子與 ToF 的可靠對應、鏡頭朝前確認及機身前緣距離校正；實機移動未啟用。')

    async def approach(self, step_mm):
        raise HarnessError('本階段沒有實機移動工具；僅模擬環境允許 approach。')


class HarnessController:
    def __init__(self, app, worker_factory=NooaWorker):
        self.app, self.worker_factory = app, worker_factory
        self.task = self.runner = None
        self.lock = asyncio.Lock()

    def status(self):
        model = public_settings()
        return {'controller': 'NOOA / Predict', 'milestone': 1,
                'physical_motion_enabled': False,
                'model_configured': model['configured'],
                'model': model,
                'task': copy.deepcopy(self.task)}

    def record(self, kind, **value):
        event = {'sequence': len(self.task['events'])+1, 'at': time.time(), 'kind': kind, **value}
        self.task['events'].append(event)
        # No raw images, provider messages, keys, or model chain of thought.
        path = Path(self.app['state'])/'agent-harness'/('task-'+self.task['id']+'.json')
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(self.task, ensure_ascii=False, allow_nan=False, indent=2), encoding='utf-8')
        temporary.replace(path)

    async def start(self, text, mode='replay', scenario='chair'):
        if not isinstance(text, str) or not 1 <= len(text.strip()) <= 1000:
            raise ValueError('請輸入 1–1000 字的任務')
        if not isinstance(mode, str) or not isinstance(scenario, str) or mode not in ('replay', 'model_simulation', 'live_observe') or scenario not in SCENARIOS:
            raise ValueError('模式或模擬場景無效')
        model = public_settings()
        if mode != 'replay' and not model['configured']:
            raise HarnessError('尚未設定 NOOA 模型；請先完成 Inference Hub 或模型連線設定。')
        async with self.lock:
            if self.runner and not self.runner.done():
                raise HarnessError('已有任務進行中；請先取消')
            self.task = {'id': uuid.uuid4().hex, 'robot_id': self.app['robot']['id'],
                         'input': text.strip(), 'mode': mode,
                         'scenario': scenario if mode != 'live_observe' else None,
                         'planner': 'NOOA Predict + scripted FakeLLMClient' if mode == 'replay' else 'NOOA Predict + '+model['model'],
                         'model': {'provider':'scripted_fixture','model':'FakeLLMClient'} if mode == 'replay' else model,
                         'target_mm': 100, 'tolerance_mm': 10, 'status': 'accepted',
                         'message': '已接收任務', 'observation': None, 'range': None,
                         'events': [], 'started_at': time.time()}
            self.record('accepted', message='模擬工具不連接硬體' if mode != 'live_observe' else '實機僅觀察；不移動')
            self.runner = asyncio.create_task(self.run())
            return self.status()

    def finish(self, state, message):
        self.task.update(status=state, message=message)
        self.record('terminal', state=state, message=message)

    async def run(self):
        worker = self.worker_factory(self.task['mode'])
        world = ReplayWorld(self.task['scenario']) if self.task['mode'] != 'live_observe' else LiveWorld(self.app)
        simulated = isinstance(world, ReplayWorld)
        observation_at = range_at = 0.
        confirmation = 0
        try:
            self.task['status'] = 'running'
            async with asyncio.timeout(240):
                for step in range(32):
                    # The model gets a bounded current snapshot and recent tool
                    # outcomes; it can adapt to failed depth or a disappearing target.
                    state = {k: self.task[k] for k in ('input', 'target_mm', 'tolerance_mm', 'observation', 'range')}
                    state.update(mode=self.task['mode'], verified_samples=confirmation,
                                 recent_events=self.task['events'][-4:],
                                 goal_accepted=any(e.get('tool') == 'observe' for e in self.task['events']))
                    decision = await worker.call('choose', state=state)
                    action = decision.get('action')
                    if action not in ACTIONS:
                        raise HarnessError('NOOA 回傳未允許的工具')
                    self.record('decision', action=action, message=str(decision.get('message', ''))[:300],
                                inference=getattr(worker, 'last_inference', None))
                    self.task['message'] = {'observe':'正在觀察目前視野', 'measure_target':'正在量測椅子距離',
                        'approach':'模擬分段接近', 'finish':'正在驗證完成條件'}.get(action, '正在處理任務')
                    observation = self.task['observation']
                    distance = self.task['range']
                    if action == 'observe':
                        observation = await world.observe(worker)
                        if (type(observation.get('chair_visible')) is not bool or
                                type(observation.get('confidence')) not in (float, int) or
                                not .8 <= observation['confidence'] <= 1):
                            raise HarnessError('影像辨識信心不足，無法確認是否有椅子')
                        observation.update(source=world.source)
                        self.task.update(observation=observation, range=None)
                        observation_at, range_at = time.monotonic(), 0.
                        self.record('tool_result', tool=action, result=observation)
                    elif action == 'measure_target':
                        if not observation or not observation.get('chair_visible') or (not simulated and time.monotonic()-observation_at > 8):
                            raise HarnessError('目標遺失或觀測已過期，不能量測／移動')
                        distance = await world.measure_target(observation)
                        mm = distance.get('distance_mm')
                        if (type(mm) not in (float, int) or not 0 < mm < 5000 or
                                not distance.get('calibrated') or distance.get('target_id') != observation.get('target_id') or
                                distance.get('reference') != 'body_front_to_chair_surface'):
                            raise HarnessError('椅子距離無效或未校正，停止任務')
                        self.task['range'] = distance
                        range_at = time.monotonic()
                        confirmation = confirmation+1 if abs(mm-100) <= 10 else 0
                        self.record('tool_result', tool=action, result=distance)
                    elif action == 'approach':
                        if (not isinstance(world, ReplayWorld) or not observation or not observation.get('chair_visible') or
                                not distance or (not simulated and (time.monotonic()-observation_at > 8 or time.monotonic()-range_at > 2))):
                            raise HarnessError('沒有新鮮的目標距離或實機移動尚未開放')
                        mm = decision.get('step_mm')
                        if type(mm) not in (int, float) or not 0 < mm <= min(50, distance['distance_mm']-100):
                            raise HarnessError('接近步長超過允許範圍')
                        result = await world.approach(mm)
                        # Never retry an unknown movement; invalidate all evidence.
                        self.task.update(observation=None, range=None)
                        confirmation = 0
                        self.record('tool_result', tool=action, result=result)
                    elif action == 'finish':
                        if confirmation < 2 or not distance or (not simulated and time.monotonic()-range_at > 2):
                            raise HarnessError('未取得兩次 100±10 mm 的新量測，不能宣稱完成')
                        self.finish('succeeded', '模擬驗證完成：椅子距離 10 cm（容許 ±1 cm）；機器人沒有移動。')
                        return
                    elif action == 'not_found':
                        if not observation or observation.get('chair_visible') or (not simulated and time.monotonic()-observation_at > 8):
                            raise HarnessError('沒有新鮮影像證據，不能判定未見椅子')
                        self.finish('not_found', '模擬場景目前未見椅子；實機沒有移動。' if simulated else '目前鏡頭視野未見椅子；沒有移動。')
                        return
                    elif action == 'reply':
                        self.finish('answered', str(decision.get('message') or '本輪未提供回答')[:300])
                        return
                    else:
                        self.finish('blocked', str(decision.get('message') or '請澄清任務')[:300])
                        return
                raise HarnessError('已達 32 步上限，停止任務')
        except asyncio.CancelledError:
            if self.task['status'] not in TERMINAL:
                self.finish('cancelled', '任務已取消；本階段未下達實機移動')
            raise
        except HarnessError as error:
            self.finish('blocked', str(error))
        except TimeoutError:
            self.finish('failed', '任務逾時，已停止')
        except Exception:
            self.finish('failed', '執行未完成，請檢查 worker 環境與本機任務紀錄')
        finally:
            await worker.close()

    async def cancel(self):
        async with self.lock:
            if self.runner and not self.runner.done():
                self.runner.cancel()
                await asyncio.gather(self.runner, return_exceptions=True)
                if self.task['status'] not in TERMINAL:
                    self.finish('cancelled', '任務在開始執行前已取消')
            return self.status()

    async def close(self):
        await self.cancel()
