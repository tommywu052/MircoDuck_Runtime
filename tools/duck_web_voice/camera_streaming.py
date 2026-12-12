"""Continuous head audio: local wake, cloud endpointing, streamed board output."""
import asyncio
import time
from camera_dsp import StreamingInput
from camera_sound import BoardPlayer


class StreamRunner:
    def __init__(self,runtime):
        self.r=runtime
        self.previous=b''
        self.input = StreamingInput()
        from camera_wake_gate import StandbyWakeGate
        self.wake_gate=StandbyWakeGate() if getattr(getattr(runtime,'detector',None),'standby_activity_gate',False) else None

    def reset(self):
        self.previous=b''
        self.input.reset()
        if self.wake_gate:self.wake_gate.reset()

    async def frame(self):
        return await getattr(self.r, 'next_audio_frame', self.r.device.frame)()

    def process(self,pcm):
        r=self.r
        # Standard mode caps high gains without amplifying a healthy mic above
        # its selected gain (the replacement board normally needs only 8x).
        gain=r.mic_gain if r.sensitivity=='sensitive' else min(r.mic_gain,64)
        speech_processing = getattr(getattr(r.cloud, 'config', None), 'speech_processing', 'webrtc')
        mode = 'wiener' if speech_processing == 'silero_v1' else 'spectral'
        clean,metrics=self.input.process(pcm,gain,r.profile,noise_mode=mode)
        r.last_metrics={**r.last_metrics,**metrics}
        return clean

    async def step(self):
        r=self.r
        if r.mode=='standby':
            at=time.monotonic()
            frames=[await r.interruptible(self.frame()) for _ in range(getattr(r.detector,'standby_frames',1))]
            pcm=b''.join(frames)
            captured=time.monotonic()
            clean=await asyncio.to_thread(self.process,pcm)
            processed=time.monotonic()
            wake_pcm=clean
            if self.wake_gate:
                wake_pcm=self.wake_gate.feed(clean,r.last_metrics['band_rms'])
                if self.wake_gate.reset_required:
                    await asyncio.to_thread(r.detector.reset)
                    self.wake_gate.reset_required=False
                r.last_metrics.update(wake_activity_gate=self.wake_gate.active,wake_noise_floor=round(self.wake_gate.floor,2))
            detected=await asyncio.to_thread(r.detector.analyze,wake_pcm,r.last_metrics,True,r.sensitivity) if wake_pcm else {'wake':False,'wake_score':0.}
            r.last_metrics.update(detected)
            r.last_metrics.update(audio_frame_ms=len(pcm)/48,capture_ms=round((captured-at)*1000,1),
                dsp_ms=round((processed-captured)*1000,1),wake_compute_ms=round((time.monotonic()-processed)*1000,1))
            r.phase='wake_listening'
            if detected['wake']:r.command('wake')
            return
        generation=r.generation
        r.phase='listening'
        r.first_play_at=None
        speech_start=speech_end=None

        async def source():
            while r.still_current(generation):
                pcm=await self.frame()
                at=time.monotonic()
                clean=await asyncio.to_thread(self.process,pcm)
                r.last_metrics['dsp_ms']=round((time.monotonic()-at)*1000,1)
                yield clean

        async def get_image():
            r.phase='thinking'
            return await r.capture_image()

        async def on_audio(chunk):
            if r.player is None:r.player=BoardPlayer(r)
            await r.player.feed(chunk)

        def on_speech(active):
            nonlocal speech_start,speech_end
            r.last_metrics['speech']=active
            if active:
                r.capture_action_context()
                speech_start=r.clock();r.last_activity=r.clock()
            else:
                speech_end = r.clock()
                if getattr(r.cloud, 'backend', None) == 'hub':
                    r.phase = 'thinking'

        try:
            result=await r.interruptible(r.cloud.listen(source,r.device.pause,get_image,
                on_audio,on_speech,r.idle_seconds))
            if result.get('empty') and getattr(r.cloud, 'backend', None) == 'hub':
                # listen() has stopped upload and cancelled/drained the receipt
                # cue before local retry speech can own the speaker.
                await r.interruptible(r.recognition_feedback())
            if result.get('idle') or result.get('sleep'):r.command('sleep')
            if r.player:
                await r.player.finish();r.player=None
        except BaseException:
            if r.player:
                await r.player.close();r.player=None
            raise
        if not r.still_current(generation):return
        r.latency={'capture_seconds':round(speech_end-speech_start,2) if speech_end and speech_start else None,
            'cloud_first_audio_seconds':result.get('first_audio_seconds'),
            'speech_end_to_play_seconds':round(r.first_play_at-speech_end,2) if r.first_play_at and speech_end else None,
            'frame_ms':80}
        if getattr(r.cloud, 'last_response_timing', None):
            r.latency.update(r.cloud.last_response_timing)
        r.latency['input_stream']=getattr(r.cloud,'input_timing',{})
        if result.get('user_text'):r.event('user',result['user_text'])
        if result.get('assistant_text'):r.event('assistant',result['assistant_text'])
        r.last_activity=r.clock()
        # Wake detection is unused while awake; reset only when entering standby.
        self.reset()
        if r.cloud.turns>=30:
            await r.cloud.close()
            r.event('system','已達 30 回合，開啟新的對話記憶。')
        await r.pause(.2)
