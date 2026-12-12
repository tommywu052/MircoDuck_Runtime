"""Native Radxa ALSA + ISP adapter for the existing XGO conversation runtime.

Runs on PC via SSH or directly on Radxa with RADXA_LOCAL=1.
The hosting process owns wake detection and DSP.
No robot motor/control commands are exposed by this adapter.
"""
import asyncio
import errno
import inspect
from contextlib import suppress
from functools import lru_cache
from pathlib import Path
import time
import wave

from remote import connect

SOUND_TAGS = ('chirp', 'greet', 'inquire', 'alarm', 'peck', 'coo', 'wheee')

def playback_error(stderr):
    detail=stderr.decode('utf8',errors='replace').strip()[-300:]
    if 'audio open error: Device or resource busy' in detail:
        # ALSA rejected open before the player could deliver any PCM to hardware.
        return BlockingIOError(errno.EBUSY,'板端喇叭正由其他音效使用')
    return RuntimeError('板端播放器提前結束'+('：'+detail if detail else '，沒有播放完成回執'))

@lru_cache(maxsize=1)
def recognition_retry_pcm():
    with wave.open(str(Path(__file__).with_name('assets')/'asr_retry.wav'), 'rb') as handle:
        if (handle.getframerate(), handle.getnchannels(), handle.getsampwidth()) != (24000, 1, 2):
            raise RuntimeError('辨識重試提示音格式錯誤')
        return handle.readframes(handle.getnframes())

class NativeDevice:
    streaming = True
    frame_bytes = 3840

    def __init__(self):
        self.client = None
        self.capture = None
        self.lock = asyncio.Lock()
        self.photo_lock = asyncio.Lock()
        self.reply_id = 0
        self.reply_wave = None
        self.io_latency = {}
        self.stream_metrics = {}
        self.camera_rotation_cw = 0

    async def connection(self):
        if self.client is None or not self.client.get_transport().is_active():
            self.client = await asyncio.to_thread(connect)
        return self.client

    async def channel(self, command):
        started = time.monotonic()
        client = await self.connection()
        def start():
            channel = client.get_transport().open_session(timeout=8)
            channel.settimeout(8)
            channel.exec_command(command)
            return channel
        channel = await asyncio.to_thread(start)
        self.io_latency['last_ssh_channel_s'] = round(time.monotonic()-started, 3)
        return channel

    async def frame(self):
        async with self.lock:
            for attempt in range(2):
                if self.capture is None:
                    self.capture = await self.channel(
                        'timeout --kill-after=2 65 arecord -q -D plughw:aic3104 -t raw -f S16_LE -r 48000 -c 2 -d 60')
                channel = self.capture
                def read():
                    result = bytearray()
                    # The on-board microphone is routed to the right ADC only.
                    hardware_bytes = self.frame_bytes*4
                    while len(result) < hardware_bytes:
                        chunk = channel.recv(hardware_bytes-len(result))
                        if not chunk:
                            return None
                        result.extend(chunk)
                    import numpy as np
                    from scipy.signal import resample_poly
                    from camera_sound import resample_window
                    right = np.frombuffer(result, dtype='<i2').reshape(-1,2)[:,1]
                    pcm = resample_poly(right.astype(np.float64), 1, 2, window=resample_window(1, 2))
                    return np.clip(pcm, -32768, 32767).astype('<i2').tobytes()
                try:
                    data = await asyncio.to_thread(read)
                except BaseException:
                    await self.pause()
                    raise
                if data is not None:
                    return data
                await self.pause()
            raise RuntimeError('Radxa 麥克風無法取樣，請檢查 ALSA 是否被其他程式占用。')

    async def pause(self):
        channel, self.capture = self.capture, None
        if channel:
            channel.close()
            # Closing SSH gives the writer SIGPIPE on its next frame.
            await asyncio.sleep(.1)

    async def record(self):
        try:
            return b''.join([await self.frame() for _ in range(50)])
        finally:
            await self.pause()

    async def play_stream(self, source, on_submit, current):
        opened = time.monotonic()
        metrics = self.stream_metrics = {'frames': 0, 'estimated_gaps': 0,
                                         'max_estimated_gap_ms': 0., 'alsa_underruns': None}
        await self.pause()
        async with self.lock:
            # Full voice-service scheduling can pause for >150 ms. Keep a
            # bounded 240 ms lead, plus one <=80 ms frame, in a 320 ms buffer.
            channel = await self.channel('timeout --kill-after=2 40 aplay -q -D plughw:aic3104 -B 320000 -F 20000 --start-delay=1 -t raw -f S16_LE -r 48000 -c 2')
            self.io_latency['play_channel_ready_s'] = round(time.monotonic()-opened, 3)
            rendered = bytearray()
            queued_until = time.monotonic()
            async def bounded_source():
                async for pcm in source:
                    for pos in range(0, len(pcm), 3840):
                        yield pcm[pos:pos+3840]
            try:
                async for pcm in bounded_source():
                    if not current():
                        break
                    if pcm:
                        await asyncio.sleep(max(0., queued_until-time.monotonic()-.24))
                        if not current():
                            break
                        if len(rendered) + len(pcm) <= 48_000*30:
                            rendered.extend(pcm)
                        import numpy as np
                        from scipy.signal import resample_poly
                        from camera_sound import resample_window
                        samples = np.frombuffer(pcm, dtype='<i2').astype(np.float64)
                        mono48 = np.clip(resample_poly(samples, 2, 1, window=resample_window(2, 1)), -32768, 32767).astype('<i2')
                        stereo48 = np.repeat(mono48[:,None],2,axis=1).tobytes()
                        gap = max(0., time.monotonic()-queued_until) if metrics['frames'] else 0.
                        if gap > .02:
                            metrics['estimated_gaps'] += 1
                            metrics['max_estimated_gap_ms'] = round(max(metrics['max_estimated_gap_ms'], gap*1000), 1)
                        sent_at = time.monotonic()
                        await asyncio.to_thread(channel.sendall, stereo48)
                        metrics['frames'] += 1
                        # Time spent waiting for a write is already playback
                        # time; counting it again hides actual starvation.
                        queued_until = max(queued_until, sent_at)+len(pcm)/48000
                        submitted = on_submit(pcm)
                        if inspect.isawaitable(submitted):
                            await submitted
                channel.shutdown_write()
                code = await asyncio.wait_for(asyncio.to_thread(channel.recv_exit_status), 40)
                stderr=b''
                if hasattr(channel, 'read_stderr'):
                    stderr = await asyncio.to_thread(channel.read_stderr)
                    metrics['alsa_underruns'] = stderr.lower().count(b'underrun')
                if code:
                    raise playback_error(stderr)
                if rendered and current():
                    import io, wave
                    memory = io.BytesIO()
                    with wave.open(memory, 'wb') as handle:
                        handle.setparams((1, 2, 24000, 0, 'NONE', 'not compressed'))
                        handle.writeframes(rendered)
                    self.reply_wave = memory.getvalue()
                    self.reply_id += 1
            except (BrokenPipeError, ConnectionError) as exc:
                if hasattr(channel,'read_stderr'):
                    raise playback_error(await asyncio.to_thread(channel.read_stderr)) from exc
                raise
            finally:
                self.io_latency['playback'] = dict(metrics)
                channel.close()

    async def play(self, pcm):
        async def source():
            yield pcm
        await self.play_stream(source(), lambda _: None, lambda: True)

    async def cue(self, awake=True):
        from camera_sound import notification_pcm
        started = time.monotonic()
        self.cue_timing = {}
        pcm = await asyncio.to_thread(notification_pcm, awake)
        async def source():
            yield pcm
        def submitted(_):
            self.cue_timing.setdefault('first_pcm_submit_s', round(time.monotonic()-started, 3))
        await self.play_stream(source(), submitted, lambda: True)
        self.cue_timing['done_s'] = round(time.monotonic()-started, 3)

    async def submission_cue(self, volume, current):
        from camera_sound import speaker_gain, submission_pcm
        if not current():
            return
        pcm = speaker_gain(submission_pcm(), volume)
        await self.play_notice(pcm, current)

    async def recognition_feedback(self, volume, current):
        from camera_sound import speaker_gain
        if current():
            await self.play_notice(speaker_gain(recognition_retry_pcm(), volume), current)

    async def play_notice(self, pcm, current):
        reply_id, reply_wave = self.reply_id, self.reply_wave
        async def source():
            yield pcm
        try:
            await self.play_stream(source(), lambda _: None, current)
        finally:
            # Notifications are not the assistant's answer/replay download.
            self.reply_id, self.reply_wave = reply_id, reply_wave

    async def bank_wave(self, tag):
        if tag not in SOUND_TAGS:
            raise ValueError('Unknown sound')
        client = await self.connection()
        def fetch():
            with client.open_sftp() as sftp:
                directory = '/var/lib/robot/sounds/' + tag
                files = sorted(n for n in sftp.listdir(directory) if n.endswith('.wav') and '/' not in n)
                if not files:
                    raise RuntimeError('板上沒有此鴨叫音效。')
                path = directory + '/' + files[0]
                with sftp.open(path, 'rb') as handle:
                    data = handle.read(4_000_001)
                if len(data) > 4_000_000 or not data.startswith(b'RIFF'):
                    raise RuntimeError('聲庫檔案無效。')
                return path, data
        return await asyncio.to_thread(fetch)

    async def play_bank(self, tag):
        path, wave_data = await self.bank_wave(tag)
        await self.pause()
        async with self.lock:
            import shlex
            channel = await self.channel('timeout --kill-after=2 20 aplay -q -D plughw:aic3104 ' + shlex.quote(path))
            try:
                code = await asyncio.wait_for(asyncio.to_thread(channel.recv_exit_status), 22)
                if code:
                    raise RuntimeError('板端聲庫播放命令失敗。')
                self.reply_wave = wave_data
                self.reply_id += 1
            finally:
                channel.close()

    async def snapshot(self):
        from camera_stream import rotate_jpeg
        jpeg = await self.sensor_snapshot()
        return await asyncio.to_thread(rotate_jpeg, jpeg, self.camera_rotation_cw)

    async def sensor_snapshot(self):
        if getattr(self, 'camera_hub', None):
            return await self.camera_hub.snapshot()
        # PC owns this capture path; the incompatible legacy mediad is disabled.
        async with self.photo_lock:
            channel = await self.channel(
                'timeout 7 v4l2-ctl -d /dev/video0 '
                '--set-fmt-video=width=640,height=360,pixelformat=UYVY '
                '--stream-mmap=4 --stream-skip=30 --stream-count=3 --stream-to=-')
            def read():
                result = bytearray()
                while True:
                    chunk = channel.recv(65536)
                    if not chunk:
                        break
                    result.extend(chunk)
                    if len(result) > 1_500_000:
                        raise RuntimeError('Radxa 相片超過大小限制。')
                return bytes(result), channel.recv_exit_status()
            try:
                raw, code = await asyncio.wait_for(asyncio.to_thread(read), 9)
                frame_size = 640*360*2
                if code or len(raw) != frame_size*3:
                    raise RuntimeError('Radxa 未傳回新相片；請檢查 ISP 與相機服務。')
                def encode():
                    import cv2
                    import numpy as np
                    frame = np.frombuffer(raw[-frame_size:], dtype=np.uint8).reshape(360, 640, 2)
                    image = cv2.cvtColor(frame, cv2.COLOR_YUV2BGR_UYVY)
                    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if not ok:
                        raise RuntimeError('相片轉換失敗。')
                    return jpeg.tobytes()
                return await asyncio.to_thread(encode)
            finally:
                channel.close()

    async def close(self):
        await self.pause()
        if self.client:
            self.client.close()
            self.client = None
