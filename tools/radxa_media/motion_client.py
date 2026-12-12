"""One leased SSH connection for pad events, speech envelopes and bounded actions."""
import asyncio
import json
import time
import uuid

from remote import connect


class MotionClient:
    def __init__(self, runtime):
        self.runtime = runtime
        self.client = self.channel = None
        self.task = None
        self.seq = 0
        self.pending = {}
        self.state = {}
        self.at = 0.
        self.event_id = 0
        self.session = None
        self.error = '連接手柄語音介面中'
        self.closed = False
        self.send_lock = asyncio.Lock()
        self.speech_tasks = set()
        self.last_speech = {}
        self.obstacle_notice_at = -1e9
        self.obstacle_notice_key = None
        self.obstacle_log_path = None
        self.obstacle_log_at = -1e9
        self.obstacle_mode_handler=None
        self.mode_tasks=set()
        self.mode_lock=asyncio.Lock()

    async def handle_obstacle_mode(self,mode):
        async with self.mode_lock:
            if mode!=(self.state.get('obstacle') or {}).get('mode'):return
            if self.obstacle_mode_handler:
                try:await self.obstacle_mode_handler(mode)
                except Exception as error:self.runtime.event('safety','手柄避障模式已切換；PC 平面服務：'+str(error))

    def record_obstacle(self, result):
        obstacle = result.get('obstacle', {})
        if not self.obstacle_log_path or obstacle.get('revision') != 2 or time.monotonic()-self.obstacle_log_at < .5:
            return
        self.obstacle_log_at = time.monotonic()
        try:
            path = self.obstacle_log_path
            path.parent.mkdir(parents=True, exist_ok=True)
            if path.exists() and path.stat().st_size > 2_000_000:
                path.replace(path.with_suffix('.previous.jsonl'))
            with path.open('a', encoding='utf-8') as file:
                file.write(json.dumps({'time': time.time(), 'board_temp_c': result.get('board_temp_c'),
                                       'obstacle': obstacle}, ensure_ascii=False)+'\n')
        except OSError:
            pass  # A full disk must not disrupt voice/control leases.

    def observe_obstacle(self, result):
        obstacle = result.get('obstacle', {})
        if not obstacle.get('enabled'):
            return
        key = (obstacle.get('level'), obstacle.get('interventions'))
        now = time.monotonic()
        if key != self.obstacle_notice_key and now-self.obstacle_notice_at >= 3:
            self.obstacle_notice_key, self.obstacle_notice_at = key, now
            if obstacle.get('level') != 'clear':
                self.runtime.event('safety', obstacle.get('message', 'ToF 警示'))

    def status(self):
        fresh = time.monotonic()-self.at < .5
        value = {'connected': fresh, 'error': '' if fresh else self.error,
                'button': '十字鍵左', 'fresh': fresh and bool(self.state.get('pad_fresh')),
                'ready': fresh and bool(self.state.get('pad_ready')),
                **{k: self.state.get(k) for k in ('pad_connected', 'pad_fresh', 'pad_ready', 'neutral',
                     'policy', 'gate', 'head_ready', 'movement_gate', 'action', 'speaking', 'dry_run', 'last_result', 'board_temp_c', 'motion_revision', 'obstacle','obstacle_chord_notice','voice_backup','autod_active','autod_voice_supported')},
                'wake_button': '十字鍵左', 'end_button': '十字鍵右'}
        if not fresh and (value.get('obstacle') or {}).get('enabled'):
            value['obstacle'] = {'enabled': True, 'fresh': False, 'level': 'unknown',
                                 'message': '板端避障狀態連線過期；目前狀態未知'}
        if fresh and self.state.get('motion_revision', 0) < 2:
            value['gate'] = '板端動作版本尚未更新，請先部署修正版'
        return value

    def action_context(self):
        if time.monotonic()-self.at > .5 or not (self.state.get('neutral') or self.state.get('head_ready')):
            return None
        return self.state.get('context')

    async def prepare_voice_ready(self, current):
        if time.monotonic()-self.at > .5 or self.state.get('motion_revision', 0) < 16:
            return {'ok': False, 'error': '語音站姿備用尚未連線或板端版本未更新'}
        if not current():
            return {'ok': False, 'error': '喚醒已取消'}
        context = self.state.get('context')
        preparation = uuid.uuid4().hex
        completed = False
        deadline = time.monotonic()+9
        try:
            result = await self.request({'kind': 'voice_ready', 'context': context, 'preparation_id': preparation})
            preparation = result.get('preparation_id') or preparation
            if not result.get('ok') or result.get('state') == 'ready':
                completed = True
                return result
            while current() and time.monotonic() < deadline:
                if time.monotonic()-self.at > .5:
                    return {'ok': False, 'error': '站姿準備期間控制連線過期'}
                state = self.state.get('voice_backup') or {}
                if state.get('preparation_id') == preparation and state.get('state') != 'preparing':
                    completed = True
                    return state
                await asyncio.sleep(.05)
            return {'ok': False, 'error': '站姿準備已取消或逾時'}
        finally:
            if not completed:
                try: await self.request({'kind': 'voice_release', 'preparation_id': preparation})
                except Exception: pass

    async def request(self, packet, timeout=2):
        if self.channel is None or self.channel.closed:
            return {'ok': False, 'error': '板端語音動作介面未連線'}
        self.seq += 1
        seq = self.seq
        future = asyncio.get_running_loop().create_future()
        self.pending[seq] = future
        try:
            encoded = (json.dumps({'id': seq, **packet}, allow_nan=False)+'\n').encode()
            async with self.send_lock:
                await asyncio.to_thread(self.channel.sendall, encoded)
            return await asyncio.wait_for(future, timeout)
        finally:
            self.pending.pop(seq, None)

    async def reader(self):
        buffer = b''
        while True:
            data = await asyncio.to_thread(self.channel.recv, 16384)
            if not data:
                raise ConnectionError('Voice SSH closed')
            buffer += data
            if len(buffer) > 65536:
                raise ValueError('Voice response too large')
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                value = json.loads(line)
                future = self.pending.get(value.get('id'))
                if future and not future.done():
                    future.set_result(value)

    async def heartbeat(self):
        while True:
            result = await self.request({'kind': 'lease', 'after_event': self.event_id}, timeout=6 if not self.at else 2)
            if not result.get('ok'):
                raise ConnectionError('Voice lease refused')
            self.state, self.at, self.error = result, time.monotonic(), ''
            self.record_obstacle(result)
            session = result.get('context', {}).get('session')
            if session != self.session:
                self.session, self.event_id = session, 0
                # Events predating a reconnect are never replayed as wake requests.
                self.event_id = max((e['id'] for e in result.get('events', [])), default=0)
            else:
                for event in result.get('events', []):
                    if event['id'] <= self.event_id:
                        continue
                    self.event_id = event['id']
                    if event['kind']=='obstacle_mode':
                        task=asyncio.create_task(self.handle_obstacle_mode(event.get('mode')))
                        self.mode_tasks.add(task);task.add_done_callback(self.mode_tasks.discard)
                    elif event['kind'] == 'disable':
                        if self.runtime.desired != 'disabled':
                            self.runtime.command('sleep')
                    elif event['kind'] == 'wake' and self.runtime.desired in ('disabled', 'standby'):
                        self.runtime.command('wake')
            await asyncio.sleep(.1)

    async def run(self):
        while not self.closed:
            reader = heartbeat = None
            try:
                self.client = await asyncio.to_thread(connect)
                self.channel = await asyncio.to_thread(self.client.get_transport().open_session)
                self.channel.settimeout(8)
                from helper_command import helper_command
                self.channel.exec_command(helper_command('board_voice_agent.py')+' --stdio')
                self.session = None
                reader = asyncio.create_task(self.reader())
                heartbeat = asyncio.create_task(self.heartbeat())
                done, _ = await asyncio.wait((reader, heartbeat), return_when=asyncio.FIRST_EXCEPTION)
                for task in done:
                    task.result()
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.error = '板端語音動作介面未連線（'+type(exc).__name__+'）；手柄仍可直接操作'
            finally:
                self.at = 0
                if self.channel:
                    self.channel.close()
                for task in (reader, heartbeat):
                    if task:
                        task.cancel()
                await asyncio.gather(*(t for t in (reader, heartbeat) if t), return_exceptions=True)
                if self.client:
                    self.client.close()
                for future in self.pending.values():
                    if not future.done():
                        future.set_exception(ConnectionError('Voice link lost'))
                self.channel = self.client = None
            await asyncio.sleep(2)

    async def speech(self, envelope, utterance, context):
        try:
            result = await self.request({'kind': 'speech', 'utterance': utterance, 'context': context, **envelope}, timeout=.25)
            self.last_speech = result
            return result
        except Exception:
            return {'ok': False, 'error': '嘴型連線中斷'}

    def offer_speech(self, envelope, utterance, context):
        # A lost expression connection must not stall the speaker's audio stream.
        if len(self.speech_tasks) >= 4:
            return
        task = asyncio.create_task(self.speech(envelope, utterance, context))
        self.speech_tasks.add(task)
        task.add_done_callback(self.speech_tasks.discard)

    async def finish_speech(self, utterance, context):
        await asyncio.gather(*tuple(self.speech_tasks), return_exceptions=True)
        return await self.speech({'stop': True}, utterance, context)

    async def camera_snapshot(self, direction, context, capture, current):
        if self.state.get('motion_revision', 0) < 17 or not current():
            raise RuntimeError('轉向取像介面尚未就緒')
        pose_id = uuid.uuid4().hex
        def holding():
            pose = self.state.get('camera_pose') or {}
            return (current() and time.monotonic()-self.at < .5
                    and pose.get('id') == pose_id and pose.get('settled'))
        try:
            result = await self.request({'kind': 'camera_pose', 'direction': direction,
                                         'context': context, 'pose_id': pose_id})
            if not result.get('ok') or result.get('action_id') != pose_id:
                raise RuntimeError(result.get('error') or '轉頭要求未被接受')
            deadline = time.monotonic()+2.5
            while current() and time.monotonic() < deadline:
                if holding():
                    jpeg = await capture()
                    if not holding():
                        raise RuntimeError('拍照期間轉頭已取消，不能當作指定方向的照片')
                    return jpeg
                await asyncio.sleep(.05)
            raise RuntimeError('未確認頭部已轉向並穩定，未採用該方向照片')
        finally:
            # Release only our own hold; never cancel a newer/manual action.
            await self.request({'kind': 'camera_release', 'pose_id': pose_id})

    async def execute(self, args, context, current):
        required_revision = 9 if args.get('action') == 'move' else 2
        if args.get('action') not in ('stop', 'status') and self.state.get('motion_revision', 0) < required_revision:
            return {'ok': False, 'state': 'version_mismatch', 'error': '板端動作版本尚未更新，未執行動作。'}
        try:
            response = await self.request({'kind': 'action', 'args': args, 'context': context})
            if response.get('state') != 'accepted' or 'action_id' not in response:
                return response
            action_id = response['action_id']
            angle_turn = args.get('action') == 'move' and any(k in args for k in ('degrees', 'turns'))
            deadline = time.monotonic()+(62. if angle_turn else min(95., max(3., response.get('duration_s', 1.2)+2.)))
            while current() and time.monotonic() < deadline:
                await asyncio.sleep(.05)
                result = self.state.get('last_result', {})
                if result.get('action_id') == action_id and result.get('state') in ('motion_observed', 'motion_partial', 'not_observed', 'cancelled'):
                    return result
            await self.request({'kind': 'cancel'})
            return {'ok': False, 'state': 'cancelled', 'error': '動作已中止或結果逾時；不自動重試'}
        except asyncio.CancelledError:
            try:
                await self.request({'kind': 'cancel'})
            except Exception:
                pass
            raise
        except Exception:
            return {'ok': False, 'error': '語音動作連線中斷；不自動重試'}

    async def start(self):
        self.task = asyncio.create_task(self.run())

    async def close(self):
        if self.channel is not None and not self.channel.closed:
            try: await self.request({'kind': 'voice_release'})
            except Exception: pass
        self.closed = True
        for task in tuple(self.mode_tasks):task.cancel()
        await asyncio.gather(*tuple(self.mode_tasks),return_exceptions=True)
        for task in tuple(self.speech_tasks):
            task.cancel()
        await asyncio.gather(*tuple(self.speech_tasks), return_exceptions=True)
        if self.task:
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
