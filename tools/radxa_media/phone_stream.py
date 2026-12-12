"""Continuous phone PCM with local endpointing and cancellable cloud turns.

The microphone is never muted while a reply plays. A new speech onset revokes
the old tool lease before cancelling its producer, audio and voice motion.
"""
import asyncio
import base64
from collections import deque
from contextlib import suppress
import json
import logging
import time
import traceback
import uuid

from aiohttp import web, WSMsgType

RATE = 24000
STREAM_PROTOCOL = 2
FRAME_BYTES = 1440  # 30 ms; the existing board Silero model accepts 480 @ 16k.


def record_stream_error(runtime, stage, error):
    # Do not persist arbitrary SDK messages: they may contain URLs or credentials.
    safe_reasons = {'回覆超過 25 秒上限', 'Azure 語音回覆未完成',
        '單輪工具呼叫超過上限', '播放已結束',
        'Azure 拒絕此回合；請確認部署支援 Realtime 影像輸入',
        '手機音訊超過 3 秒未送達'}
    record = {'stage':stage, 'backend':getattr(runtime.cloud,'backend','unknown'),
        'error_type':type(error).__name__,
        'reason':str(error) if str(error) in safe_reasons else type(error).__name__,
        'locations':[{'file':frame.filename.replace('\\','/').rsplit('/',1)[-1],
                      'line':frame.lineno, 'function':frame.name}
                     for frame in traceback.extract_tb(error.__traceback__)[-8:]]}
    if isinstance(error, StopAsyncIteration):
        record['cloud_close'] = getattr(error, 'stream_close', {})
    logging.getLogger(__name__).warning('phone_stream_error %s', json.dumps(record,ensure_ascii=False))
    with suppress(Exception):
        runtime.record_diagnostic('phone_stream_error', record)


class DualOutput:
    """One PCM producer for both speakers; native submission paces the mirror.

    This aligns the streams, not acoustic arrival times. No sample-accurate
    cross-device synchronization or remote-speaker AEC is claimed.
    """
    def __init__(self, session, epoch):
        self.session, self.epoch = session, epoch
        self.queue = asyncio.Queue(maxsize=64)
        self.motion = getattr(session.runtime, 'motion', None)
        self.context = self.motion.action_context() if self.motion else None
        self.utterance = uuid.uuid4().hex
        self.play_until = time.monotonic()
        self.task = asyncio.create_task(self.play())

    async def put(self, pcm):
        pending = asyncio.create_task(self.queue.put(pcm))
        try:
            done, _ = await asyncio.wait((pending, self.task), return_when=asyncio.FIRST_COMPLETED)
            if self.task in done:
                await self.task
                if pcm is not None or not pending.done():
                    raise RuntimeError('播放已結束')
            await pending
        finally:
            pending.cancel()
            await asyncio.gather(pending, return_exceptions=True)

    async def source(self):
        while (pcm := await self.queue.get()) is not None:
            for pos in range(0, len(pcm), 3840):
                if not self.session.current(self.epoch):
                    return
                piece = pcm[pos:pos+3840]
                volume = getattr(self.session.runtime,'volume',1)
                if volume != 1:
                    from camera_sound import speaker_gain
                    piece = speaker_gain(piece,volume)
                yield piece

    async def submitted(self, pcm):
        if self.session.current(self.epoch):
            if self.session.first_output_at is None:
                self.session.first_output_at = time.monotonic()
            await self.session.socket.send_json({'type':'audio', 'epoch':self.epoch,
                'pcm':base64.b64encode(pcm).decode()})
            if self.motion and self.context:
                import numpy as np
                samples=np.frombuffer(pcm,dtype='<i2').astype(float)/32768
                now=time.monotonic()
                duration=len(pcm)/48000
                self.motion.offer_speech({'delay':max(0.,min(.24,self.play_until-now)),
                    'duration':duration,'level':float(np.sqrt(np.mean(samples*samples)))},
                    self.utterance,self.context)
                self.play_until=max(now,self.play_until)+duration

    async def play(self):
        try:
            await self.play_audio()
        finally:
            if self.motion and self.context:
                await self.motion.finish_speech(self.utterance,self.context)

    async def play_audio(self):
        if self.session.mirror:
            await self.session.runtime.device.play_stream(self.source(), self.submitted,
                lambda: self.session.current(self.epoch))
        else:
            due = time.monotonic()
            async for pcm in self.source():
                await asyncio.sleep(max(0., due-time.monotonic()-.16))
                await self.submitted(pcm)
                due = max(due,time.monotonic())+len(pcm)/48000

    async def finish(self):
        await self.put(None)
        await self.task

    async def close(self):
        self.task.cancel()
        await asyncio.gather(self.task,return_exceptions=True)


class SpeechGate:
    def __init__(self, classify):
        self.classify = classify
        self.pending = bytearray()
        self.pre = deque(maxlen=10)
        self.active = False
        self.voiced = self.quiet = self.frames = 0

    def feed(self, pcm):
        self.pending.extend(pcm)
        while len(self.pending) >= FRAME_BYTES:
            frame = bytes(self.pending[:FRAME_BYTES])
            del self.pending[:FRAME_BYTES]
            voiced = self.classify(frame)
            if not self.active:
                self.pre.append(frame)
                self.voiced = self.voiced + 1 if voiced else 0
                if self.voiced < 4:  # 120 ms confirmed speech, not an RMS spike.
                    continue
                self.active = True
                self.quiet = 0
                self.frames = len(self.pre)
                yield 'start', b''.join(self.pre)
                self.pre.clear()
            else:
                self.frames += 1
                yield 'pcm', frame
            self.quiet = 0 if voiced else self.quiet + 1
            if self.quiet >= 15 or self.frames >= 600:
                yield 'end', b''
                self.active = False
                self.voiced = self.quiet = self.frames = 0


def board_classifier(runtime):
    import numpy as np
    detector = runtime.detector.vad
    detector.reset_states()
    positions = np.arange(480) * 1.5
    def classify(frame):
        samples = np.frombuffer(frame, dtype='<i2').astype(np.float32)
        data = np.interp(positions, np.arange(720), samples).astype(np.int16)
        return float(detector.predict(data)) >= .5
    return classify


class PhoneStream:
    def __init__(self, runtime, socket, classify, *, mirror=False):
        self.runtime, self.socket = runtime, socket
        self.cloud = runtime.cloud
        self.gate = SpeechGate(classify)
        self.generation = runtime.generation
        self.epoch = 0
        self.task = self.queue = None
        self.drained = asyncio.Event()
        self.waiting_drain = False
        self.last_pcm = time.monotonic()
        self.closed = False
        self.finished = asyncio.Event()
        self.mirror = mirror
        self.output = None
        self.drain_id = 0
        self.ready = False
        self.tts_buffer = bytearray()
        self.renderer = None
        self.realtime = getattr(self.cloud, 'backend', None) == 'realtime'
        self.endpoint_at = self.first_output_at = None

    def current(self, epoch):
        return (not self.closed and self.epoch == epoch
                and self.runtime.still_current(self.generation)
                and self.runtime.desired == 'disabled' and not self.runtime.changed.is_set())

    async def send(self, kind, **data):
        await self.socket.send_json({'type': kind, 'epoch': self.epoch, **data})

    async def interrupt(self):
        self.epoch += 1  # Revoke tools immediately, before any network awaits.
        self.waiting_drain = False
        self.drained.set()
        await self.send('interrupt')
        task, self.task = self.task, None
        self.queue = None
        if task:
            task.cancel()
            await self.abort()
            await asyncio.gather(task, return_exceptions=True)
        else:
            await self.abort()
        await self.runtime.cancel_motion()

    async def feed(self, pcm):
        if not pcm or len(pcm) > 9600 or len(pcm) % 2:
            raise ValueError('PCM 格式無效')
        self.last_pcm = time.monotonic()
        for kind, data in self.gate.feed(pcm):
            if kind == 'start':
                await self.interrupt()
                self.endpoint_at = self.first_output_at = None
                self.runtime.latency = {}  # Never reuse a preceding board-mic turn's timing.
                self.runtime.capture_action_context()
                self.queue = asyncio.Queue(maxsize=100)
                self.queue.put_nowait(data)
                self.task = asyncio.create_task(self.turn(self.epoch, self.queue))
                await self.send('listening')
            elif self.queue is not None:
                self.queue.put_nowait(None if kind == 'end' else data)
                if kind == 'end':
                    self.endpoint_at = time.monotonic()
                    self.queue = None
                    await self.send('thinking')

    async def tts_audio(self, pcm):
        """Render cloud speech once, before splitting it between the speakers."""
        self.tts_buffer.extend(pcm)
        while len(self.tts_buffer) >= 7680:
            chunk = bytes(self.tts_buffer[:7680])
            del self.tts_buffer[:7680]
            await self.render_tts(chunk)

    async def render_tts(self, pcm):
        from camera_sound import SpeechRenderer
        epoch = self.epoch
        if not self.current(epoch):
            raise asyncio.CancelledError
        if self.renderer is None:
            self.renderer = SpeechRenderer(getattr(self.runtime, 'style', 'human'),
                getattr(self.runtime, 'strength', 2), getattr(self.runtime, 'interjections', False))
        pieces = await asyncio.to_thread(self.renderer.render, pcm)
        if not self.current(epoch):
            raise asyncio.CancelledError
        for piece in pieces:
            await self.audio(piece)

    async def audio(self, pcm):
        if not self.current(self.epoch):
            raise RuntimeError('對話已結束')
        if not self.output:
            self.output = DualOutput(self, self.epoch)
        for pos in range(0,len(pcm),7680):
            await self.output.put(pcm[pos:pos+7680])

    async def play_source(self, source, generation, **_):
        """Route existing sound/song tool output through the same two speakers."""
        if generation != self.generation:
            return
        async for pcm in source:
            await self.audio(pcm)
        await self.drain()

    async def drain(self):
        if self.tts_buffer:
            chunk = bytes(self.tts_buffer)
            self.tts_buffer.clear()
            await self.render_tts(chunk)
        self.renderer = None
        if self.output:
            await self.output.finish()
            self.output = None
        self.drained.clear()
        self.waiting_drain = True
        self.drain_id += 1
        await self.send('audio_end', drain_id=self.drain_id)
        try:
            await asyncio.wait_for(self.drained.wait(), 35)
        finally:
            self.waiting_drain = False

    async def abort(self):
        self.tts_buffer.clear()
        self.renderer = None
        self.drained.set()
        output, self.output = self.output, None
        if output:
            await output.close()

    async def turn(self, epoch, queue):
        async def submit():
            await self.cloud._send('utterance_start')
            total = 0
            while (pcm := await queue.get()) is not None:
                if not self.current(epoch):
                    raise asyncio.CancelledError
                total += len(pcm)
                await self.cloud.socket.send_bytes(pcm)
            if total < 33600:  # Hub's 0.7 second minimum, preserve brief commands.
                await self.cloud.socket.send_bytes(bytes(33600-total))
            return True
        stage = 'cloud_turn'
        try:
            if self.realtime:
                from phone_realtime import stream_turn
                result = await stream_turn(self.cloud, queue, lambda: self.current(epoch), self.tts_audio)
                stage = 'playback_drain'
                await self.drain()
            else:
                result = await self.cloud._run(submit, self.tts_audio)
            if self.current(epoch):
                self.runtime.latency = {
                    'source': 'browser_stream', 'backend': getattr(self.cloud, 'backend', 'hub'),
                    'mirror_duck': self.mirror, 'endpoint_silence_seconds': .45,
                    'endpoint_to_first_pcm_seconds': round(self.first_output_at-self.endpoint_at, 3)
                        if self.first_output_at is not None and self.endpoint_at is not None else None,
                    'cloud_first_audio_seconds': result.get('first_audio_seconds'),
                }
                for role, key in (('user', 'user_text'), ('assistant', 'assistant_text')):
                    if result.get(key):
                        self.runtime.event(role, result[key])
                        await self.send('transcript', role=role, text=result[key])
                if result.get('sleep'):
                    await self.socket.close()
                else:
                    await self.send('listening')
        except asyncio.CancelledError:
            if self.realtime:
                await self.cloud.close()
            raise
        except Exception as error:
            if self.current(epoch):
                record_stream_error(self.runtime, stage, error)
                if self.realtime and isinstance(error, StopAsyncIteration):
                    # stream_turn has already dropped the dead cloud session.
                    # Keep the browser microphone, but never replay a turn that
                    # may already have executed a physical action.
                    await self.abort()
                    await self.runtime.cancel_motion()
                    if not self.current(epoch):
                        return
                    self.epoch += 1
                    self.queue = None
                    self.gate = SpeechGate(self.gate.classify)
                    await self.send('interrupt')
                    await self.send('turn_failed', message='雲端回覆中斷，通話仍開啟。請再說一次，下一句會重新連線。')
                    return
                try:
                    await self.send('error', message='串流對話中斷，請重新連線')
                finally:
                    await self.socket.close()

    async def watch(self):
        while self.current(self.epoch):
            if self.ready and time.monotonic()-self.last_pcm > 3:
                record_stream_error(self.runtime, 'microphone_upload',
                                    TimeoutError('手機音訊超過 3 秒未送達'))
                break
            await asyncio.sleep(.1)
        await self.socket.close()

    async def run(self):
        old_guard, old_drain, old_abort = (getattr(self.cloud, 'generation_guard', None),
                                         getattr(self.cloud, 'drain_audio', None), getattr(self.cloud, 'abort_audio', None))
        old_streaming = getattr(self.cloud, 'streaming', False)
        if self.realtime:
            # The browser's speech gate commits each turn. Do not also let
            # Azure server VAD commit the same microphone samples.
            await self.cloud.close()
            self.cloud.streaming = False
        self.cloud.generation_guard = lambda: (lambda epoch=self.epoch: self.current(epoch))
        self.cloud.drain_audio, self.cloud.abort_audio = self.drain, self.abort
        self.runtime.phone_turn_generation = self.generation
        if getattr(self.runtime, 'camera_warmup', None):
            self.runtime.camera_warmup.changed.set()
        self.runtime.phone_stream_output = self.play_source
        watcher = asyncio.create_task(self.watch())
        try:
            await self.cloud.connect()
            self.ready = True
            self.last_pcm = time.monotonic()
            await self.send('ready', protocol=STREAM_PROTOCOL, sample_rate=RATE, speaker='browser', mirror=self.mirror)
            async for message in self.socket:
                if message.type == WSMsgType.BINARY:
                    await self.feed(message.data)
                elif message.type == WSMsgType.TEXT:
                    data = json.loads(message.data)
                    if not isinstance(data, dict):
                        raise ValueError('訊息格式無效')
                    if (data.get('type') == 'played' and data.get('epoch') == self.epoch
                            and data.get('drain_id') == self.drain_id and self.waiting_drain):
                        self.drained.set()
                    elif data.get('type') == 'cancel':
                        await self.interrupt()
                        self.gate = SpeechGate(self.gate.classify)
                    else:
                        if data.get('type') != 'played':
                            raise ValueError('未知語音訊息')
        finally:
            self.closed = True
            self.epoch += 1
            self.runtime.phone_turn_generation = None
            if getattr(self.runtime, 'camera_warmup', None):
                self.runtime.camera_warmup.changed.set()
            watcher.cancel()
            if self.task:
                self.task.cancel()
            async def cleanup():
                try:
                    await asyncio.gather(*(t for t in (watcher, self.task) if t), return_exceptions=True)
                    await self.abort()
                    await self.runtime.cancel_motion()
                    await self.cloud.close()
                finally:
                    self.cloud.generation_guard, self.cloud.drain_audio, self.cloud.abort_audio = old_guard, old_drain, old_abort
                    self.cloud.streaming = old_streaming
                    self.runtime.phase = 'idle'
                    self.runtime.phone_stream_output = None
                    self.finished.set()
            # aiohttp can cancel the handler again when a closing socket loses
            # its TCP transport. Keep the sound lock until cleanup completes.
            cleaning = asyncio.create_task(cleanup())
            try:
                await asyncio.shield(cleaning)
            except asyncio.CancelledError:
                await cleaning
                raise


async def phone_stream(request):
    from app import require_native_origin, disable_capture
    require_native_origin(request)
    mirror = request.query.get('mirror','1')
    if mirror not in ('0','1'):
        raise web.HTTPBadRequest(text='播放選項無效')
    runtime = request.app.get('camera_runtime')
    if not runtime or getattr(runtime.cloud, 'backend', None) not in ('hub', 'realtime'):
        raise web.HTTPServiceUnavailable(text='串流語音服務尚未準備完成')
    lock = request.app['sound_lock']
    if lock.locked():
        raise web.HTTPConflict(text='已有語音通話或音效正在使用')
    async with lock:
        await disable_capture(request.app)
        classify = board_classifier(runtime)
        ws = web.WebSocketResponse(heartbeat=10, max_msg_size=9600)
        await ws.prepare(request)
        try:
            await PhoneStream(runtime, ws, classify, mirror=mirror=='1').run()
        except (ValueError, RuntimeError, asyncio.QueueFull, TimeoutError) as error:
            record_stream_error(runtime, 'session', error)
            with suppress(ConnectionError):
                await ws.send_json({'type': 'error', 'message': '語音連線已停止，請重新連線'})
        finally:
            await ws.close()
        return ws
