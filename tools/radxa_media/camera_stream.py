"""One CSI capture owner shared by MJPEG viewers and conversation snapshots."""
import asyncio
import struct
import time
import os
import subprocess
from contextlib import suppress, asynccontextmanager

from remote import connect
from helper_command import helper_command
from phone_audio import voice_turn_active


def conversation_prewarm_allowed(runtime):
    # Start during wake preparation, and include browser calls whose board
    # microphone deliberately remains disabled. A stale phone lease cannot warm.
    return runtime.vision and not runtime.closed and voice_turn_active(runtime)


class TimedJPEG(bytes):
    def __new__(cls, value, metadata):
        obj = super().__new__(cls, value)
        obj.metadata = metadata
        return obj


def rotate_jpeg(jpeg, clockwise=0):
    """Orient a display/vision copy; keep calibrated sensor frames unchanged."""
    if clockwise == 0:
        return jpeg
    import cv2
    import numpy as np
    rotations = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
                 270: cv2.ROTATE_90_COUNTERCLOCKWISE}
    if clockwise not in rotations:
        raise ValueError('Camera rotation must be 0/90/180/270 degrees clockwise')
    pixels = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if pixels is None:
        raise RuntimeError('相片解碼失敗')
    pixels = cv2.rotate(pixels, rotations[clockwise])
    ok, encoded = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise RuntimeError('相片旋轉失敗')
    return TimedJPEG(encoded.tobytes(), {**getattr(jpeg, 'metadata', {}),
                                       'rotation_clockwise': clockwise})


async def source(manage_engine=False, session_seconds=20, *, encode_when=None, on_frame=None):
    client = await asyncio.to_thread(connect)
    channel = None
    try:
        def start():
            channel = client.get_transport().open_session(timeout=8)
            channel.settimeout(10)
            command = helper_command('board_camera_stream.py')
            local = os.environ.get('RADXA_LOCAL') == '1'
            if manage_engine and not local:
                command = 'sudo -S -p "" '+command+' --manage-engine'
            elif manage_engine:
                command += ' --manage-engine'
            if session_seconds != 20:
                command += ' --session-seconds '+str(int(session_seconds))
            channel.exec_command(command)
            if manage_engine and not local:
                channel.sendall((os.environ['RADXA_PASSWORD']+'\n').encode())
            return channel
        channel = await asyncio.to_thread(start)
        def read(size):
            result = bytearray()
            while len(result) < size:
                chunk = channel.recv(size-len(result))
                if not chunk:
                    raise RuntimeError('CSI 取樣程序已結束')
                result.extend(chunk)
            return bytes(result)
        while True:
            header = await asyncio.to_thread(read, 8)
            magic, size = struct.unpack('!4sI', header)
            if magic not in (b'DUCK', b'DUTS') or size != 640*360*2:
                raise RuntimeError('CSI 影像格式不符')
            metadata = {}
            if magic == b'DUTS':
                stamp, dequeued, sensor_sequence, flags = struct.unpack('!QQII', await asyncio.to_thread(read, 24))
                metadata = dict(sensor_timestamp_ns=stamp, dequeue_monotonic_ns=dequeued,
                                sensor_sequence=sensor_sequence, v4l2_flags=flags,
                                monotonic=(flags & 0xe000) == 0x2000,
                                exposure_synchronized=False)
            raw = await asyncio.to_thread(read, size)
            if on_frame:
                on_frame(time.monotonic())
            # Prewarm only the sensor/ISP. JPEG work is needed only by an
            # actual viewer or fresh snapshot request, never while idle.
            if encode_when is not None and not encode_when():
                continue
            def encode():
                import cv2
                import numpy as np
                pixels = np.frombuffer(raw, np.uint8).reshape(360,640,2)
                pixels = cv2.cvtColor(pixels, cv2.COLOR_YUV2BGR_UYVY)
                ok, jpeg = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not ok:
                    raise RuntimeError('影像編碼失敗')
                return jpeg.tobytes()
            yield TimedJPEG(await asyncio.to_thread(encode), metadata)
    finally:
        if channel:
            channel.close()
            # The local channel reaps camera cleanup in the background. Do
            # not let a new warm lease race the previous ISP shutdown.
            process = getattr(channel, 'process', None)
            if process is not None:
                with suppress(subprocess.TimeoutExpired):
                    await asyncio.to_thread(process.wait, timeout=8)
        client.close()


class CameraHub:
    def __init__(self, factory=source):
        self.factory = factory
        self.task = None
        self.users = 0
        self.capture_holds = 0
        self.condition = asyncio.Condition()
        self.latest = None
        self.sequence = 0
        self.at = 0.
        self.started = 0.
        self.error = ''
        self.finished = False
        self.warm = False
        self.sensor_at = 0.
        self.lifecycle_lock = asyncio.Lock()

    def sensor_frame(self, at):
        self.sensor_at = at

    def ensure_running(self):
        if self.task is None or self.task.done():
            self.latest = None
            self.error = ''
            self.finished = False
            self.sensor_at = 0.
            self.task = asyncio.create_task(self.run())

    async def set_warm(self, enabled):
        async with self.lifecycle_lock:
            self.warm = bool(enabled)
            if self.warm:
                self.ensure_running()
            elif self.users == 0 and not self.capture_holds:
                await self.stop_capture()

    @asynccontextmanager
    async def capture_lease(self):
        async with self.lifecycle_lock:
            self.capture_holds += 1
            self.ensure_running()
        try:
            yield
        finally:
            async with self.lifecycle_lock:
                self.capture_holds -= 1
                if not self.capture_holds and not self.users and not self.warm:
                    await self.stop_capture()

    async def run(self):
        self.started = time.monotonic()
        try:
            async for jpeg in self.factory():
                async with self.condition:
                    self.latest, self.at = jpeg, time.monotonic()
                    self.sequence += 1
                    self.error = ''
                    self.condition.notify_all()
        except asyncio.CancelledError:
            raise
        except Exception:
            self.error = 'CSI 串流中斷，請停止後重新開始；相機傳輸問題仍在排查。'
        finally:
            async with self.condition:
                self.finished = True
                self.condition.notify_all()

    async def frames(self):
        async with self.lifecycle_lock:
            self.users += 1
            self.ensure_running()
            previous = self.sequence
        try:
            while True:
                async with self.condition:
                    # Wait in this task. On board Python 3.11 an external
                    # cancellation can be lost if a wait_for child just finished.
                    async with asyncio.timeout(15):
                        await self.condition.wait_for(lambda: self.sequence != previous or self.finished)
                    if self.sequence == previous:
                        raise RuntimeError(self.error or 'CSI 沒有新影像')
                    previous = self.sequence
                    jpeg, captured = self.latest, self.at
                yield previous, captured, jpeg
        finally:
            async with self.lifecycle_lock:
                self.users -= 1
                if self.users == 0:
                    self.latest = None
                    if not self.warm and not self.capture_holds:
                        await self.stop_capture()

    async def snapshot(self):
        frames = self.frames()
        try:
            async for _, captured, jpeg in frames:
                if time.monotonic()-captured < 1:
                    return jpeg
        finally:
            await frames.aclose()

    async def close(self):
        async with self.lifecycle_lock:
            self.warm = False
            await self.stop_capture()

    async def stop_capture(self):
        task, self.task = self.task, None
        if task:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        self.latest = None
        self.sensor_at = 0.

    def status(self):
        return {'source':'CSI IMX219 → /dev/video0', 'viewers':self.users,
                'prewarming': self.warm,
                'capture_holds': self.capture_holds,
                'sensor_ready': bool(self.sensor_at and time.monotonic()-self.sensor_at < 1),
                'frames':self.sequence, 'running':bool(self.task and not self.task.done()),
                'last_frame_age_s':round(time.monotonic()-self.at,2) if self.latest else None,
                'error':self.error, 'target_fps':5}


class CameraWarmup:
    """Local-only warm lease following conversation/vision state, with heat cap."""
    def __init__(self, hub, allowed, temperature=lambda: None):
        self.hub, self.allowed, self.temperature = hub, allowed, temperature
        self.changed = asyncio.Event()
        self.task = None
        self.hot = self.failed = False
        self.state = 'off'
        self.temperature_c = None

    async def update(self):
        enabled = self.allowed()
        if not enabled:
            self.failed = False
            self.state = 'off'
            await self.hub.set_warm(False)
            return
        self.temperature_c = self.temperature()
        if self.temperature_c is not None:
            if self.temperature_c >= 98:
                self.hot = True
            elif self.temperature_c <= 93:
                self.hot = False
        if self.hub.warm and self.hub.task and self.hub.task.done() and self.hub.error:
            self.failed = True
        active = not self.hot and not self.failed
        await self.hub.set_warm(active)
        self.state = ('cooling' if self.hot else 'camera_error' if self.failed else
                      'ready' if self.hub.status()['sensor_ready'] else 'warming')

    async def run(self):
        try:
            while True:
                self.changed.clear()
                await self.update()
                try:
                    await asyncio.wait_for(self.changed.wait(), 1)
                except asyncio.TimeoutError:
                    pass
        finally:
            await self.hub.set_warm(False)

    def start(self):
        self.task = asyncio.create_task(self.run(), name='duck-camera-warmup')

    async def close(self):
        if self.task:
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
            self.task = None
        await self.hub.set_warm(False)
        self.state = 'off'

    def status(self):
        return {'state':self.state, 'temperature_c':self.temperature_c,
                'stop_at_c':98, 'resume_at_c':93, 'idle_jpeg_encoding':False}
