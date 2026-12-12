"""Run Pollen's game core on a fresh, manually preemptible camera lease."""
import asyncio
from contextlib import AsyncExitStack, asynccontextmanager, contextmanager, suppress
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import logging
import os
import time
from pathlib import Path
from uuid import uuid4

import aiohttp

BINARY = Path(__file__).with_name('duck-games')
LASER_BINARY = Path(os.environ.get('DUCK_LASER_BINARY', str(
    Path(__file__).resolve().parents[2] / 'build/native/duck-laser-native')))
SOCKET = '/run/radxa-voice/autod.sock'
HEAD = ('neck_pitch','head_pitch','head_yaw','head_roll')
TWIST = ('vx','vy','vyaw')
LOG = logging.getLogger(__name__)
TRACE_DIR = Path('/var/lib/radxa-conversation/visual-games')
FRAME_AGE = .35
HOLD_AFTER = .32
CAMERA_RECOVERY = 1.25
HOLD_INTERVAL = .14
TRACE_MAX_BYTES = 8 * 1024 * 1024


class GameError(RuntimeError):
    def __init__(self, code, detail):
        self.code = code
        super().__init__(detail)


@contextmanager
def duration(row, key):
    start = time.monotonic()
    try:
        yield
    finally:
        row[key] = round(1000*(time.monotonic()-start), 3)


@asynccontextmanager
async def timed(seconds, code, message):
    timer = asyncio.timeout(seconds)
    try:
        async with timer:
            yield
    except TimeoutError as exc:
        if not timer.expired():
            raise
        raise GameError(code, message) from exc


class Trace:
    def __init__(self, directory, mode):
        self.file = None
        self.path = None
        self.started_at, self.started_mono = time.time(), time.monotonic()
        self.session = uuid4().hex
        if mode in ('laser','cruise-laser'):
            directory.mkdir(parents=True, exist_ok=True)
            date = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')
            self.path = directory / f'{mode}-{date}Z-{self.session}.jsonl'
            self.file = self.path.open('x', encoding='utf-8', buffering=1)

    def write(self, event, **data):
        if self.file:
            line = json.dumps(dict(event=event, session=self.session, at=time.time(),
                                            mono=time.monotonic(), **data),
                              separators=(',', ':'), ensure_ascii=False, allow_nan=False)+'\n'
            if self.file.tell()+len(line.encode('utf-8')) > TRACE_MAX_BYTES:
                self.file.close()
                previous = self.path.with_name(self.path.name+'.1')
                if previous.exists():
                    previous.replace(self.path.with_name(self.path.name+'.2'))
                self.path.replace(previous)
                self.file = self.path.open('w', encoding='utf-8', buffering=1)
                self.file.write(json.dumps(dict(event='continued',session=self.session,
                    at=time.time(),mono=time.monotonic(),started_at=self.started_at,
                    started_mono=self.started_mono),separators=(',',':'))+'\n')
            self.file.write(line)


@dataclass
class CameraFrame:
    seq: int
    stamp: float
    metadata: dict
    raw: bytes

    def record(self):
        return dict(seq=self.seq, capture_mono=self.stamp,
                    sensor_seq=self.metadata.get('sensor_sequence'),
                    sensor_timestamp_ns=self.metadata.get('sensor_timestamp_ns'),
                    distance_m=None, seen=None, submitted=None, ack=None)


class RawFrames:
    def __init__(self):
        self.queue = None
        self.trace = None
        self.seq = 0
        self.accepting = False

    def offer(self, frame, metadata):
        if self.accepting:
            if self.queue.full():
                self.discard('superseded_before_processing')
            stamp = metadata.get('dequeue_monotonic_ns')
            self.seq += 1
            self.queue.put_nowait(CameraFrame(self.seq, stamp / 1e9 if stamp else time.monotonic(), metadata, frame))

    def discard(self, reason):
        frame = self.queue.get_nowait()
        if self.trace:
            self.trace.write('frame', **frame.record(), reason=reason)

    @asynccontextmanager
    async def listen(self, hub, trace=None):
        if self.queue is not None:
            raise RuntimeError('已有追蹤遊戲執行中')
        self.queue = asyncio.Queue(1)
        self.trace, self.seq = trace, 0
        self.accepting = True
        try:
            async with hub.capture_lease():
                try:
                    yield self.queue
                finally:
                    self.accepting = False
                    if not self.queue.empty():
                        self.discard('session_ending')
        finally:
            self.accepting = False
            self.queue = None
            self.trace = None


frames = RawFrames()


class GameLease:
    def __init__(self, reader, writer):
        self.reader, self.writer = reader, writer
        self.sequence = 0

    async def request(self, kind, **params):
        self.sequence += 1
        try:
            async with timed(.32, 'control_'+kind+'_timeout', f'控制連線等候 {kind} 回覆逾時（320 ms）'):
                self.writer.write(json.dumps(dict(kind=kind,id=self.sequence,**params)).encode()+b'\n')
                await self.writer.drain()
                line = await self.reader.readline()
        except OSError as exc:
            raise GameError('control_'+kind+'_disconnected', str(exc)) from exc
        if not line:
            raise GameError('control_'+kind+'_disconnected','控制連線已關閉')
        result = json.loads(line)
        if result.get('id') != self.sequence:
            raise GameError('control_'+kind+'_unexpected_reply', '控制連線回覆序號不符')
        if not result.get('ok'):
            error = result.get('error','控制權已變更')
            code = {'manual_takeover':'manual_takeover', 'autod_rpc_timeout':'control_robot_rpc_timeout',
                    '機器姿態資料逾時':'control_pose_stale'}.get(error, 'control_'+kind+'_refused')
            raise GameError(code, error)
        return result


@asynccontextmanager
async def engine(mode):
    binary = LASER_BINARY if mode == 'laser' else BINARY
    proc = await asyncio.create_subprocess_exec(str(binary),mode,stdin=asyncio.subprocess.PIPE,
                                                stdout=asyncio.subprocess.PIPE)
    try:
        yield proc
    finally:
        if proc.returncode is None:
            with suppress(ProcessLookupError):
                proc.kill()
        await proc.wait()
        with suppress(BrokenPipeError,ConnectionResetError):
            await proc.stdin.wait_closed()


async def tick(proc, pose, frame, kick_ok=None, reset_laser_target=False):
    proc.stdin.write(json.dumps(dict(**pose,kick_ok=kick_ok,reset_laser_target=reset_laser_target),allow_nan=False).encode()+b'\n')
    proc.stdin.write(frame)
    async with timed(.23, 'vision_worker_timeout', '等候視覺辨識程序逾時（230 ms）'):
        await proc.stdin.drain()
        line = await proc.stdout.readline()
    if not line:
        raise GameError('vision_worker_closed', '視覺追蹤程序已結束')
    return json.loads(line)


class Clearance:
    def __init__(self):
        self.at = 0.
        self.value = {}

    async def watch(self):
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=.5)) as client:
            while True:
                at = time.monotonic()
                try:
                    async with client.get('http://127.0.0.1:8096/api/state') as response:
                        response.raise_for_status()
                        state = await response.json()
                    self.value = state['obstacle_safety']
                    self.at = at
                except (aiohttp.ClientError,TimeoutError,KeyError,ValueError):
                    self.value = {}
                await asyncio.sleep(.2)

    def gate(self):
        fresh = time.monotonic()-self.at < .55 and self.value.get('fresh') is True
        return dict(fresh=fresh, translate=fresh and self.value.get('translation_allowed') is True,
                    turn=fresh and self.value.get('turn_allowed') is True)

    def commands(self, result, gate=None):
        gate = self.gate() if gate is None else gate
        move = list(result['twist'] or (0.,0.,0.))
        if not gate['translate']:
            move[:2] = [0.,0.]
        if not gate['turn']:
            move[2] = 0.
        items = [['robot.move',dict(zip(TWIST,move,strict=True))],
                 ['robot.head',dict(zip(HEAD,result['head'] or [0.]*4,strict=True))]]
        if result['kick'] == 'kick_right' and gate['translate']:
            items.append(['robot.do',{'skill':'kick_right'}])
        return items


def laser_decision(result, gate, move):
    target = result['target']
    distance = target['distance_m']
    if distance is None:
        return 'no_floor_projection' if result['seen'] else 'no_dot'
    if distance < target['stop_m']:
        return 'within_stop_radius'
    if distance == target['stop_m']:
        return 'at_stop_radius'
    if not gate['fresh']:
        return 'tof_stale'
    if not gate['translate'] and result['twist'][0]:
        return 'tof_translation_blocked'
    if not gate['turn'] and result['twist'][2]:
        return 'tof_turn_blocked'
    return 'approach' if move['vx'] else 'turn_to_target' if move['vyaw'] else 'tracker_zero'


def accepted(reply):
    return not reply.get('error') and reply.get('result',{}).get('accepted') is not False


async def submit(lease, items, row):
    row.update(submitted=items[0][1], ack='unknown')
    with duration(row,'control_frame_ms'):
        replies = (await lease.request('frame',items=items))['replies']
    if len(replies) != len(items):
        raise GameError('control_frame_incomplete', '控制連線回覆數量不符')
    row['ack'] = 'accepted' if accepted(replies[0]) else 'rejected'
    kick_ok = None
    for (method,_), reply in zip(items, replies, strict=True):
        if method == 'robot.do':
            kick_ok = accepted(reply)
        elif not accepted(reply):
            raise GameError('control_command_rejected', f'控制器拒絕 {method}')
    return kick_ok


async def hold(lease, trace, last_stamp):
    row = dict(reason='camera_gap', last_capture_age_ms=(time.monotonic()-last_stamp)*1000)
    try:
        await submit(lease, [['robot.move',dict.fromkeys(TWIST,0.)]], row)
    finally:
        trace.write('hold', **row)


async def close_control(writer, trace):
    writer.close()
    trace.write('control_channel_closing')
    with suppress(OSError,TimeoutError):
        await asyncio.wait_for(writer.wait_closed(), .32)


class VisualGames:
    def __init__(self, hub, trace_dir=TRACE_DIR):
        self.hub = hub
        self.trace_dir = Path(trace_dir)
        self.task = None
        self.last = {'state':'idle'}

    def active(self):
        return self.task is not None and not self.task.done()

    async def stop(self, reason='stop_requested'):
        if self.active():
            self.task.cancel(reason)
            await asyncio.gather(self.task,return_exceptions=True)
        return {'ok':True,'state':'stopped','message':'已停止追蹤'}

    async def start(self, mode, context, current=lambda:True):
        if self.active():
            return {'ok':False,'error':'已有追蹤遊戲進行中，請先停止追蹤'}
        if mode not in ('laser','soccer'):
            return {'ok':False,'error':'未知追蹤模式'}
        ready = asyncio.get_running_loop().create_future()
        self.last=dict(state='starting',mode=mode)
        job = self.task = asyncio.create_task(self.run(mode,context,current,ready))
        def cancelled_before_start(task):
            if task.cancelled() and not ready.done():
                if self.task is task:
                    self.last=dict(state='stopped',mode=mode,reason='start_cancelled')
                ready.set_result(dict(ok=False,error='追蹤啟動已取消'))
        job.add_done_callback(cancelled_before_start)
        try:
            async with asyncio.timeout(12):
                return await ready
        except (asyncio.CancelledError,TimeoutError):
            job.cancel('start_cancelled')
            await asyncio.gather(job,return_exceptions=True)
            raise

    async def run(self, mode, context, current, ready):
        safety = Clearance()
        monitor = asyncio.create_task(safety.watch())
        trace = None
        session_limit = None if mode == 'laser' else 120
        reason, detail = 'tracker_ended', '追蹤程序已結束'
        try:
            trace = Trace(self.trace_dir, mode)
            trace.write('start', mode=mode, schema=1, frame_age_ms=FRAME_AGE*1000, hold_after_ms=HOLD_AFTER*1000,
                        camera_loss_ms=CAMERA_RECOVERY*1000, session_limit_s=session_limit)
            async with AsyncExitStack() as stack:
                proc = await stack.enter_async_context(engine(mode))
                queue = await stack.enter_async_context(frames.listen(self.hub, trace))
                async with timed(9, 'camera_start_timeout','啟動後 9 秒未收到第一幀影像'):
                    frame = await queue.get()
                # Close control first on every exit, before waiting for camera/worker cleanup.
                row = frame.record()
                try:
                    if not current():
                        raise GameError('start_cancelled','語音要求已取消')
                    if not 0 <= time.monotonic()-frame.stamp < FRAME_AGE:
                        raise GameError('camera_stale_at_start','相機第一幀已過期')
                    async with timed(.32, 'control_connect_timeout','連接控制器逾時'):
                        reader, writer = await asyncio.open_unix_connection(SOCKET)
                    stack.push_async_callback(close_control, writer, trace)
                    lease = GameLease(reader,writer)
                    await lease.request('acquire',client=mode,expected_context=context)
                except BaseException as exc:
                    trace.write('frame', **row, reason=getattr(exc,'code','startup_interrupted'))
                    raise
                if session_limit is None:
                    await self.track(mode, current, ready, safety, trace, proc, queue, lease, frame)
                else:
                    async with timed(session_limit, 'session_limit','追蹤已達 120 秒'):
                        await self.track(mode, current, ready, safety, trace, proc, queue, lease, frame)
        except asyncio.CancelledError as exc:
            reason, detail = str(exc) or 'cancelled', '追蹤已取消'
            raise
        except Exception as exc:
            reason, detail = getattr(exc,'code','session_error'), str(exc) or type(exc).__name__
            LOG.warning('visual game %s ended: %s (%s)',mode,reason,detail)
        finally:
            self.last = dict(state='stopped',mode=mode,reason=reason,detail=detail)
            if trace:
                self.last['session'] = trace.session
            if not ready.done():
                ready.set_result(dict(ok=False,error=detail,reason=reason))
            monitor.cancel()
            await asyncio.gather(monitor,return_exceptions=True)
            if trace and trace.file:
                try:
                    trace.write('end', reason=reason, detail=detail)
                finally:
                    trace.file.close()

    async def track(self, mode, current, ready, safety, trace, proc, queue, lease, frame):
        last_stamp = frame.stamp
        holding = False
        kick_ok = None
        while True:
            if frame is not None:
                row = frame.record()
                try:
                    if not ready.done() and not current():
                        raise GameError('start_cancelled','語音要求已取消')
                    if 0 <= time.monotonic()-frame.stamp < FRAME_AGE:
                        with duration(row,'control_pose_ms'):
                            p = (await lease.request('game_pose'))['pose']
                        row.update(policy=p['policy'], odom_m=p['odom'], yaw=p['yaw'])
                        with duration(row,'vision_worker_ms'):
                            result = await tick(proc,p,frame.raw,kick_ok,reset_laser_target=holding or frame.stamp-last_stamp>=FRAME_AGE)
                        target = result.get('target') or {}
                        if 'detector' in result:
                            row['detector'] = result['detector']
                        age_ms = target.get('age_ms')
                        row.update(seen=result['seen'], px=result['px'], distance_m=target.get('distance_m'),
                                   target_xy_m=target.get('xy_m'), target_age_ms=age_ms,
                                   estimate_source=None if age_ms is None else 'current_frame' if age_ms==0 else 'remembered',
                                   stop_m=target.get('stop_m'), requested=result['twist'], detect_ms=result['detect_ms'])
                    if 'requested' in row and 0 <= time.monotonic()-frame.stamp < FRAME_AGE:
                        gate = safety.gate()
                        items = safety.commands(result,gate)
                        decision = laser_decision(result,gate,items[0][1]) if mode=='laser' else result['phase']
                        row.update(gate=gate, decision=decision, reason=decision)
                        kick_ok = None
                        if p['policy'] != 'kick_right':
                            kick_ok = await submit(lease,items,row)
                        if result['kick'] and kick_ok is None:
                            kick_ok = False
                        if holding:
                            trace.write('camera_resumed', seq=frame.seq, gap_ms=(frame.stamp-last_stamp)*1000)
                        last_stamp, holding = frame.stamp, False
                        self.last = dict(state='active',mode=mode,phase=result['phase'],seen=result['seen'],session=trace.session)
                        if not ready.done():
                            ready.set_result(dict(ok=True,state='started',mode=mode,session=trace.session,
                                                  message='已開啟紅點追蹤' if mode=='laser' else '已開啟追球'))
                    else:
                        row['reason'] = 'camera_stale_frame'
                except BaseException as exc:
                    row['reason'] = getattr(exc,'code', 'interrupted' if isinstance(exc,asyncio.CancelledError) else 'frame_error')
                    raise
                finally:
                    trace.write('frame', **row, age_at_finish_ms=(time.monotonic()-frame.stamp)*1000)

            age = time.monotonic()-last_stamp
            hold_after = HOLD_AFTER if mode=='laser' else FRAME_AGE
            if age >= hold_after or holding:
                if mode != 'laser' or age >= CAMERA_RECOVERY or getattr(self.hub,'finished',False):
                    raise GameError('camera_frame_timeout', getattr(self.hub,'error','') or '相機持續未提供新鮮影像')
                if not holding:
                    trace.write('camera_gap', last_capture_age_ms=age*1000)
                    await hold(lease, trace, last_stamp)
                    holding = True
                else:
                    await lease.request('heartbeat')
                wait = min(HOLD_INTERVAL, CAMERA_RECOVERY-(time.monotonic()-last_stamp))
            else:
                wait = hold_after-age
            try:
                frame = await asyncio.wait_for(queue.get(), max(0.,wait))
            except TimeoutError:
                frame = None

