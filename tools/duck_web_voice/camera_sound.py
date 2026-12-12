"""Board playback equivalents of Web Voice styles and the same WAV sound bank."""
import asyncio
import io
import math
import random
import time
from contextlib import aclosing
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy import signal
from scipy.io import wavfile

RATE = 24000
STREAM_CHUNK_BYTES = RATE*2*320//1000
STREAM_STARTUP_BYTES = STREAM_CHUNK_BYTES*2
HERE = Path(__file__).resolve().parent
PROFILES = [(1.22,180,1600,7,2,0), (1.4,260,1800,11,3.5,.18), (1.55,320,1900,14,5,.3)]


def hub_startup_bytes(style, strength, profile='legacy', chunk_seconds=.16):
    """Reserve rendered speech, rounded to complete source PCM chunks.

    Candidate profiles are opt-in. Realtime keeps its independent policy.
    """
    speed = PROFILES[strength-1][0] if style == 'cartoon' else 1.
    reserve = {'balanced': .48, 'fast': .32}.get(profile, .8 if style == 'cartoon' else .64)
    return math.ceil(reserve * speed / chunk_seconds) * round(RATE * 2 * chunk_seconds)


@lru_cache(maxsize=8)
def resample_window(up, down):
    """Reuse scipy's default float64 FIR instead of designing it per chunk."""
    divisor = math.gcd(up, down)
    rate = max(up//divisor, down//divisor)
    window = (signal.firwin(20*rate+1, 1/rate, window=('kaiser', 5.0))
              if rate > 1 else np.ones(1))
    window.setflags(write=False)  # resample_poly copies its window before scaling.
    return window


def speaker_gain(pcm, gain):
    if gain == 1:
        return pcm
    samples = np.frombuffer(pcm,dtype='<i2').astype(np.float64)/32768*gain
    magnitude = abs(samples)
    # Linear until 70% full scale, then smooth limiting without integer overflow.
    limited = np.where(magnitude<=.7,magnitude,.7+.28*np.tanh((magnitude-.7)/.28))
    return (np.sign(samples)*limited*32767).astype('<i2').tobytes()


def wav_pcm(data):
    rate, samples = wavfile.read(io.BytesIO(data))
    if np.issubdtype(samples.dtype, np.integer):
        if samples.dtype == np.uint8:
            samples = (samples.astype(np.float32)-128)/128
        else:
            samples = samples.astype(np.float32)/max(abs(np.iinfo(samples.dtype).min), np.iinfo(samples.dtype).max)
    else:
        samples = samples.astype(np.float32)
    if samples.ndim == 2:
        samples = samples.mean(axis=1)
    if rate != RATE:
        divisor = math.gcd(rate, RATE)
        samples = signal.resample_poly(samples, RATE//divisor, rate//divisor)
    return np.clip(samples*.25*32767, -32768, 32767).astype('<i2').tobytes()


def sound(name):
    from server import SOUNDS, SONGS
    if name not in SOUNDS and name not in SONGS.values():
        raise ValueError('Unknown duck sound')
    return wav_pcm((HERE/'assets/sounds'/f'{name}.wav').read_bytes())


@lru_cache(maxsize=2)
def notification_pcm(awake=True):
    """Distinct short duck cues, with a louder wake and smoothly limited peaks."""
    return speaker_gain(sound('greet' if awake else 'chirp'), 8 if awake else 4)


@lru_cache(maxsize=1)
def submission_pcm():
    """180 ms receipt chirp; independent of TTS, voice style and sound files."""
    t = np.arange(round(RATE*.18), dtype=np.float64)/RATE
    phase = 2*np.pi*(1100*t + 1200*t*t)
    envelope = np.sin(np.linspace(0, np.pi, len(t)))**2
    samples = .18*32767*envelope*(np.sin(phase) + .2*np.sin(2*phase))
    return samples.astype('<i2').tobytes()


@lru_cache(maxsize=2)
def style_notification_pcm(style):
    if style not in ('duck', 'cartoon'):
        raise ValueError('Unknown voice style confirmation')
    chirp = notification_pcm(False)
    return chirp if style == 'duck' else chirp+bytes(RATE*2*160//1000)+chirp


class SpeechRenderer:
    def __init__(self, style='human', strength=2, interjections=False):
        self.style, self.interjections = style, interjections
        self.seconds, self.count, self.sample_index = 0., 0, 0
        self.next_sound = 0. if style == 'duck' else random.uniform(2, 5)
        rate, high, nasal, gain, self.drive, self.depth = PROFILES[strength-1]
        self.up, self.down = (100, round(rate*100))
        self.resample_fir = resample_window(self.up, self.down) if style == 'cartoon' else None
        self.high = signal.butter(2, high, btype='highpass', fs=RATE, output='sos')
        self.zi = np.zeros((len(self.high),2))
        # RBJ peaking EQ, matching the browser's nasal peaking filter.
        a = 10**(gain/40); w = 2*np.pi*nasal/RATE; alpha = np.sin(w)/(2*1.4)
        self.b = np.array([1+alpha*a, -2*np.cos(w), 1-alpha*a])/(1+alpha/a)
        self.a = np.array([1+alpha/a,-2*np.cos(w),1-alpha/a])/(1+alpha/a)
        self.eq_state = np.zeros(2)

    def render(self, pcm):
        self.seconds += len(pcm)/48000
        pieces = []
        if (self.style == 'duck' or self.interjections) and self.seconds >= self.next_sound and self.count < (10 if self.style == 'duck' else 3):
            self.count += 1
            self.next_sound = self.seconds+(random.uniform(1.2,2.2) if self.style == 'duck' else random.uniform(4,8))
            pieces.append(sound(random.choice(['chirp','greet','coo','inquire'])))
        if self.style == 'duck':
            return pieces
        if self.style == 'human':
            return pieces+[pcm]
        data = np.frombuffer(pcm,dtype='<i2').astype(np.float64)/32768
        data = signal.resample_poly(data,self.up,self.down,window=self.resample_fir)
        data,self.zi = signal.sosfilt(self.high,data,zi=self.zi)
        data,self.eq_state = signal.lfilter(self.b,self.a,data,zi=self.eq_state)
        data = np.tanh(data*self.drive)/np.tanh(self.drive)*.8
        indices = np.arange(len(data))+self.sample_index
        data *= 1-self.depth+self.depth*np.sin(2*np.pi*32*indices/RATE)
        self.sample_index += len(data)
        pieces.append(np.clip(data*32767,-32768,32767).astype('<i2').tobytes())
        return pieces


class BoardPlayer:
    """Bounded producer/consumer; start playback before response.done."""
    def __init__(self, runtime):
        self.runtime = runtime
        self.generation = runtime.generation
        self.renderer = SpeechRenderer(runtime.style, runtime.strength, runtime.interjections)
        streaming = bool(getattr(runtime,'streaming',False))
        self.queue = asyncio.Queue(maxsize=16 if streaming else 32)
        self.buffer = bytearray()
        self.chunk_bytes = getattr(runtime, 'playback_chunk_bytes', STREAM_CHUNK_BYTES) if streaming else 24000
        # Absorb uneven cloud delta delivery before starting the speaker. Once
        # started, continue in bounded chunks without waiting for response.done.
        self.startup_bytes = getattr(runtime, 'playback_startup_bytes', STREAM_STARTUP_BYTES) if streaming else self.chunk_bytes
        self.startup_profile = getattr(runtime, 'hub_playback_profile', 'legacy')
        self.startup_fallback = False
        self.started = False
        self.closing = False
        self.task = asyncio.create_task(self.run())
        self.first_play_at = None
        self.source_started = time.monotonic()
        self.source_last = None
        self.runtime.audio_source = {'pcm_seconds':0., 'elapsed_s':0., 'max_delta_gap_ms':0.,
                                     'style':runtime.style, 'strength':runtime.strength}

    async def feed(self, pcm):
        now=time.monotonic()
        metrics=self.runtime.audio_source
        metrics['pcm_seconds']=round(metrics['pcm_seconds']+len(pcm)/48000,3)
        metrics['elapsed_s']=round(now-self.source_started,3)
        if self.source_last is not None:
            metrics['max_delta_gap_ms']=round(max(metrics['max_delta_gap_ms'],(now-self.source_last)*1000),1)
            if (not self.started and self.startup_profile in ('balanced', 'fast')
                    and now-self.source_last > .35):
                # A late burst already observed before startup needs the larger
                # reserve. This cannot predict future stalls after playback starts.
                self.startup_bytes = max(self.startup_bytes, hub_startup_bytes(
                    self.runtime.style, self.runtime.strength, chunk_seconds=self.chunk_bytes/48000))
                self.startup_fallback = True
                metrics['startup_fallback'] = 'late_audio_burst'
        self.source_last=now
        self.buffer.extend(pcm)
        if not self.started:
            if len(self.buffer) < self.startup_bytes:
                return
            self.started = True
            metrics['startup_pcm_seconds'] = round(self.startup_bytes/48000, 3)
        while len(self.buffer) >= self.chunk_bytes:
            await self.put(bytes(self.buffer[:self.chunk_bytes]))
            del self.buffer[:self.chunk_bytes]

    async def put(self, pcm):
        if self.task.done():
            self.task.result()
            raise RuntimeError('播放已停止')
        # A failed consumer must not leave producer blocked on a full queue.
        enqueue = asyncio.create_task(self.queue.put(pcm))
        try:
            done,_ = await asyncio.wait((enqueue,self.task),return_when=asyncio.FIRST_COMPLETED)
            if self.task in done:
                self.task.result()
                if pcm is not None:
                    raise RuntimeError('播放已停止')
        finally:
            if not enqueue.done():
                enqueue.cancel()
            await asyncio.gather(enqueue,return_exceptions=True)

    async def run(self):
        if getattr(self.runtime, 'streaming', False) and hasattr(self.runtime, 'play_stream'):
            ahead = getattr(self.runtime, 'playback_render_ahead', 0)
            source = self.prefetched_rendered(ahead) if ahead else self.rendered()
            async with aclosing(source):
                await self.runtime.play_stream(source, self.generation)
            self.first_play_at = self.runtime.first_play_at
            return
        async for piece in self.rendered():
            await self.runtime.play_pcm(piece, self.generation)
            if self.first_play_at is None:
                self.first_play_at = self.runtime.first_play_at

    async def prefetched_rendered(self, ahead):
        # Raw cloud buffering does not cover time spent rendering on the board.
        # Prepare a small, bounded window concurrently with paced ALSA playback.
        ready = asyncio.Queue(maxsize=ahead)
        primed = asyncio.Event()

        async def prepare():
            try:
                async with aclosing(self.rendered()) as source:
                    async for piece in source:
                        await ready.put(piece)
                        if ready.full():
                            primed.set()
            except Exception as error:
                await ready.put(error)
                primed.set()
                return
            # Not in finally: cancellation must never block on a full queue.
            await ready.put(None)
            primed.set()

        producer = asyncio.create_task(prepare())
        try:
            await primed.wait()
            while not self.closing and self.runtime.still_current(self.generation):
                piece = await ready.get()
                if isinstance(piece, Exception):
                    raise piece
                if piece is None:
                    return
                yield piece
        finally:
            producer.cancel()
            await asyncio.gather(producer, return_exceptions=True)

    async def rendered(self):
        while True:
            pcm = await self.queue.get()
            try:
                if pcm is None:
                    return
                if not self.runtime.still_current(self.generation):
                    continue
                pieces = await asyncio.to_thread(self.renderer.render,pcm)
                for piece in pieces:
                    if self.closing:
                        return
                    yield piece
            finally:
                self.queue.task_done()

    async def finish(self):
        if self.buffer:
            await self.put(bytes(self.buffer));self.buffer.clear()
        await self.put(None)
        await asyncio.shield(self.task)

    async def close(self):
        self.closing = True
        self.buffer.clear()
        # Do not cancel board IO mid-play. The current bounded chunk drains;
        # stale queued chunks are discarded by generation check in run().
        while not self.queue.empty():
            self.queue.get_nowait();self.queue.task_done()
        if not self.task.done():
            await self.queue.put(None)
        await asyncio.gather(self.task,return_exceptions=True)
