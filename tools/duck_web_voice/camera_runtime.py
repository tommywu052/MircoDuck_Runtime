"""One camera owner, independent of browser lifetime; no actuator transport."""
import asyncio
import errno
import json
import logging
import math
import os
import time
from collections import deque
from contextlib import suppress
from pathlib import Path

from camera_cloud import CameraCloud

LOG = logging.getLogger(__name__)
MIC_GAINS = (1, 2, 4, 8, 16, 32, 64, 128, 256, 512)


class Interrupted(Exception):
    pass


class CameraRuntime:
    automatic_images = True
    def __init__(self, device, detector, cloud, state_dir, *, idle_seconds=20, bridge=None,
                 autostart=True, clock=time.monotonic, process=None, calibrate=None):
        self.device, self.detector, self.cloud = device, detector, cloud
        self.streaming = bool(getattr(device,'streaming',False))
        self.stream_runner = None
        if self.streaming:
            from camera_streaming import StreamRunner
            self.stream_runner=StreamRunner(self)
            self.cloud.streaming=True
        self.bridge = bridge
        self.pending_action = None
        self.pending_reaction = None
        self.pending_style_cue = None
        self.reaction_status = {'state': 'idle'}
        self.pending_describe = False
        self.image_delivery = {'state':'idle'}
        self.player = None
        self.first_play_at = None
        self.latency = {}
        self.playback_until = 0.
        self.audio_delivery = {}
        self.audio_source = {}
        self.voice_button = None
        self.action_context = None
        self.clock = clock
        self.directory = Path(state_dir)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.idle_seconds = self.valid_timeout(idle_seconds)
        self.enabled = autostart
        self.vision = True
        self.sensitivity = 'sensitive'
        self.mic_gain, self.volume = 8, 3.
        self.style, self.strength, self.interjections, self.captions = 'cartoon', 2, True, True
        settings = self.directory/'settings.json'
        if settings.exists():
            value = json.loads(settings.read_text())
            self.idle_seconds = self.valid_timeout(value.get('idle_seconds', idle_seconds))
            self.enabled = bool(value.get('enabled', autostart))
            self.vision = bool(value.get('vision', True))
            self.sensitivity = value.get('sensitivity', 'sensitive')
            self.style = value.get('style', 'cartoon')
            self.strength = value.get('strength', 2)
            self.interjections = value.get('interjections', True)
            self.captions = value.get('captions', True)
            self.mic_gain = value.get('mic_gain', 8)
            self.volume = value.get('volume', 3.)
        self.cloud.captions = self.captions
        self.cloud.sensitivity = self.sensitivity
        self.cloud.execute = self.execute_action
        self.cloud.on_image = self.image_status
        self.desired = 'standby' if self.enabled else 'disabled'
        self.mode, self.phase = 'disabled', 'idle'
        self.generation = 0
        self.applied_generation = -1
        self.changed = asyncio.Event()
        self.closed = False
        self.profile = None
        profile = self.directory/'noise-profile.json'
        if profile.exists():
            self.profile = json.loads(profile.read_text())
        self.events = deque(maxlen=30)
        self.seq = 0
        self.last_activity = clock()
        self.last_metrics = {}
        self.error = ''
        self.image_ok = False
        self.snapshot_at = None
        self.task = None
        self.failures = 0
        if process is None:
            from camera_dsp import process, calibrate
        self.process, self.calibrate = process, calibrate

    @staticmethod
    def valid_timeout(value):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 5 <= value <= 300:
            raise ValueError('休眠秒數必須介於 5 與 300')
        return float(value)

    def save_settings(self):
        path = self.directory/'settings.json'
        pending = path.with_suffix('.pending')
        pending.write_text(json.dumps({'enabled': self.enabled, 'vision': self.vision, 'sensitivity': self.sensitivity,
            'style': self.style, 'strength': self.strength, 'interjections': self.interjections, 'captions': self.captions,
            'idle_seconds': self.idle_seconds, 'mic_gain':self.mic_gain, 'volume':self.volume}), encoding='utf-8')
        pending.replace(path)

    def event(self, role, text):
        self.seq += 1
        self.events.append({'id': self.seq, 'role': role, 'text': text, 'at': time.time()})
        if self.bridge and self.bridge.connected:
            asyncio.create_task(self.bridge.emit({'type':'transcript','role':role,'text':text,'delta':False}))

    def toggle_voice_style(self):
        style = 'cartoon' if self.style == 'duck' else 'duck'
        self.command('settings', {'style': style, 'captions': True})
        label = '原版鴨叫＋中文字幕' if style == 'duck' else '卡通變聲中文'
        self.event('system', '回覆聲音已切換：'+label+'；下一段回覆套用。')
        # One playback owner: defer the confirmation until the current turn ends.
        # Disabled capture stays disabled and does not claim the speaker.
        self.pending_style_cue = style if self.desired != 'disabled' else None
        return style

    def command(self, action, data=None):
        data = data or {}
        if action == 'describe':
            self.command('wake')
            self.pending_describe = True
            return
        if action == 'settings':
            timeout = self.valid_timeout(data.get('idle_seconds', self.idle_seconds))
            vision = data.get('vision', self.vision)
            sensitivity = data.get('sensitivity', self.sensitivity)
            style, strength = data.get('style', self.style), data.get('strength', self.strength)
            interjections, captions = data.get('interjections', self.interjections), data.get('captions', self.captions)
            mic_gain, volume = data.get('mic_gain',self.mic_gain), data.get('volume',self.volume)
            if type(mic_gain) is not int or mic_gain not in MIC_GAINS:
                raise ValueError('Invalid microphone gain')
            if type(volume) not in (int,float) or not math.isfinite(volume) or not .5<=volume<=3:
                raise ValueError('Invalid speaker volume')
            if type(vision) is not bool:
                raise ValueError('vision must be boolean')
            if sensitivity not in ('standard', 'sensitive'):
                raise ValueError('Invalid sensitivity')
            if style not in ('human','cartoon','duck') or type(strength) is not int or strength not in (1,2,3):
                raise ValueError('Invalid voice style')
            if type(interjections) is not bool or type(captions) is not bool:
                raise ValueError('Invalid voice options')
            self.idle_seconds, self.vision = timeout, vision
            self.sensitivity = sensitivity
            self.mic_gain, self.volume = mic_gain, volume
            self.cloud.sensitivity = sensitivity
            self.style, self.strength, self.interjections = style, strength, interjections
            self.captions = captions
            self.cloud.captions = captions  # Applied on next session; active sessions keep their schema.
            self.save_settings()
            if self.bridge and self.bridge.connected:
                asyncio.create_task(self.bridge.emit({'type':'camera_options', 'style':self.style,
                    'strength':self.strength, 'interjections':self.interjections}))
            return
        targets = {'wake': 'awake', 'sleep': 'standby', 'enable': 'standby',
                   'disable': 'disabled', 'calibrate': 'calibrate'}
        if action not in targets:
            raise ValueError('Unknown camera action')
        self.enabled = action != 'disable'
        self.pending_reaction = None
        self.pending_style_cue = None
        self.pending_action = None
        self.pending_describe = False
        if self.image_delivery['state'] in ('capturing','captured','sent'):
            self.image_delivery['state']='cancelled'
        self.desired = targets[action]
        self.action_context = None
        self.generation += 1
        if self.bridge:
            self.bridge.cancel()
            asyncio.create_task(self.bridge.emit({'type':'interrupt','generation':self.generation}))
        self.changed.set()
        self.save_settings()

    def status(self):
        remaining = max(0, self.idle_seconds-(self.clock()-self.last_activity))
        return {'configured': True, 'mode': self.mode, 'requested': self.desired,
            'phase': self.phase, 'pending': self.applied_generation != self.generation,
            'idle_seconds': self.idle_seconds, 'idle_remaining': round(remaining, 1) if self.mode == 'awake' and self.phase == 'listening' else None,
            'vision': self.vision, 'sensitivity': self.sensitivity, 'last_image_ok': self.image_ok, 'snapshot_at': self.snapshot_at,
            'image_delivery':self.image_delivery,
            'mic_gain':self.mic_gain, 'volume':self.volume,
            'style': self.style, 'strength': self.strength, 'interjections': self.interjections, 'captions': self.captions,
            'control_page_connected': bool(self.bridge and self.bridge.connected), 'latency': self.latency,
            'audio_delivery': self.audio_delivery,
            'audio_source': self.audio_source,
            'calibrated': self.profile is not None, 'metrics': self.last_metrics,
            'error': self.error, 'events': list(self.events), 'turns': self.cloud.turns,
            'wake_word': 'Hey Jarvis', 'record_seconds': .08 if self.streaming else 4,
            'transport': 'websocket' if self.streaming else 'http_block', 'enabled': self.enabled,
            'joycon_reaction': self.reaction_status}

    def queue_reaction(self, request, fresh):
        if self.desired not in ('standby', 'disabled') or self.pending_reaction:
            return False
        previous = self.desired
        self.desired = 'reaction'
        self.generation += 1
        self.pending_reaction = (request, fresh, previous)
        self.changed.set()
        return True

    async def interruptible(self, awaitable):
        # Only cloud work is cancellable. Board HTTP must drain: its firmware
        # continues recording/playing even after a client closes the connection.
        job = asyncio.create_task(awaitable)
        change = asyncio.create_task(self.changed.wait())
        try:
            done, _ = await asyncio.wait((job, change), return_when=asyncio.FIRST_COMPLETED)
            if change in done:
                raise Interrupted()
            return await job
        finally:
            for task in (job, change):
                if not task.done():
                    task.cancel()
            await asyncio.gather(job, change, return_exceptions=True)

    async def pause(self, seconds):
        with suppress(asyncio.TimeoutError):
            await asyncio.wait_for(self.changed.wait(), seconds)

    async def transition(self):
        generation, target = self.generation, self.desired
        self.changed.clear()
        self.phase = 'transition'
        await self.cloud.close()
        if self.streaming:
            await self.device.pause()
            self.stream_runner.reset()
            if target=='disabled':await self.device.close()
        if not self.still_current(generation):
            return
        if target in ('standby','calibrate') or not self.streaming:
            await asyncio.to_thread(self.detector.reset)
        if not self.still_current(generation):
            return
        self.events.clear()  # No persistent transcript or previous wake session.
        self.image_ok, self.snapshot_at = False, None
        self.mode = target
        self.applied_generation = generation
        if target == 'awake':
            await self.prepare_awake(generation)
            self.last_activity = self.clock()
            self.event('system', '我醒了，提示音後請說話。'+('即時串流收音，停頓後回答。' if self.streaming else '每句約 4 秒，長句最多 12 秒。'))
        elif target == 'standby':
            self.event('system', '待機中。說 Hey Jarvis 或按「喚醒對話」。待機音訊只在本機處理。')
        elif target == 'disabled':
            self.event('system', '已停止收音；網頁「喚醒對話」可重新啟動。')
        self.phase = 'idle'

    async def prepare_awake(self, generation):
        if self.streaming:
            await self.interruptible(self.cloud.connect())
        await self.device.cue(True)

    def still_current(self, generation):
        return not self.closed and generation == self.generation

    def capture_action_context(self):
        self.action_context=self.voice_button.action_context() if self.voice_button else None

    async def analyze(self, pcm, standby):
        clean, metrics = await asyncio.to_thread(self.process, pcm, self.profile)
        detected = await asyncio.to_thread(self.detector.analyze, clean, metrics, standby, self.sensitivity)
        self.last_metrics = {**metrics, **detected}
        return clean, detected

    def queue_action(self, args):
        from server import validate_action, normalize_action
        args = validate_action(normalize_action(args))
        if args['action'] not in ('sound','sing'):
            raise ValueError('Only local sound actions may be queued')
        self.command('wake')
        self.pending_action = args

    def image_status(self, state, detail):
        self.image_delivery.update(state=state,**detail)

    async def capture_image(self, force=False):
        generation=self.generation
        self.image_ok=False;self.snapshot_at=None
        self.image_delivery={'state':'capturing' if force or self.vision else 'disabled',
                             'trigger':'button' if force else 'voice','at':time.time()}
        if not force and (not self.vision or not self.automatic_images):
            self.image_delivery['state'] = 'on_demand' if self.vision else 'disabled'
            return None
        try:
            jpeg=await self.device.snapshot()
            if not self.still_current(generation):
                raise Interrupted()
            self.snapshot_at=time.time();self.image_ok=True
            self.image_status('captured',{'at':self.snapshot_at,'bytes':len(jpeg)})
            return jpeg
        except Interrupted:
            raise
        except Exception:
            self.image_status('failed',{'error':'拍攝失敗，未送出照片'})
            if force:
                raise RuntimeError('拍攝失敗，未送出照片；請檢查相機連線') from None
            self.event('system','本輪無法取得畫面，會只回應語音。')
            return None

    async def describe_image(self):
        from camera_sound import BoardPlayer
        generation=self.generation
        self.phase='thinking';self.first_play_at=None
        if self.streaming:
            await self.device.pause()
        jpeg = None
        if not getattr(self.cloud, 'on_demand_describe', False):
            jpeg = await self.capture_image(force=True)
        self.event('system','已要求拍照並描述鏡頭前的環境。')
        async def on_audio(chunk):
            if self.player is None:self.player=BoardPlayer(self)
            await self.player.feed(chunk)
        try:
            result=await self.interruptible(self.cloud.describe(jpeg,on_audio))
            if self.player:
                await self.player.finish();self.player=None
        except BaseException:
            if self.player:
                await self.player.close();self.player=None
            raise
        if self.still_current(generation):
            self.event('assistant',result.get('assistant_text',''))
            self.last_activity=self.clock()
            await self.pause(.2)

    async def play_stream(self, source, generation, *, motion=True, on_envelope=None):
        import uuid
        import numpy as np
        from camera_sound import speaker_gain
        from camera_reaction import notify
        utterance = uuid.uuid4().hex
        self.audio_delivery = {'frames': 0, 'estimated_gaps': 0, 'max_estimated_gap_ms': 0.}

        async def converted():
            async for piece in source:
                if not self.still_current(generation):
                    return
                yield await asyncio.to_thread(speaker_gain, piece, self.volume)

        async def submitted(chunk):
            self.audio_delivery['transport'] = getattr(self.device, 'stream_metrics', {})
            now = self.clock()
            gap = max(0., now-self.playback_until) if self.audio_delivery['frames'] else 0.
            if gap > .02:
                self.audio_delivery['estimated_gaps'] += 1
                self.audio_delivery['max_estimated_gap_ms'] = round(max(
                    self.audio_delivery['max_estimated_gap_ms'], gap*1000), 1)
            self.audio_delivery['frames'] += 1
            delay = max(0., self.playback_until-now)
            duration = len(chunk)/48000
            samples = np.frombuffer(chunk, dtype='<i2').astype(np.float32)/32768
            levels = [float(np.sqrt(np.mean(samples[i:i+960]**2))) for i in range(0,len(samples),960)]
            self.phase = 'speaking'
            if self.first_play_at is None:
                self.first_play_at = now
            self.playback_until = max(now, self.playback_until)+duration
            envelope={'at':now, 'delay':min(.5,delay), 'duration':duration, 'level':max(levels,default=0.)}
            if motion:
                notify({'kind':'speech', 'id':utterance, **envelope})
            if on_envelope:
                on_envelope(envelope)
            if self.bridge:
                await self.bridge.emit({'type':'camera_playback','generation':generation,
                    'levels':levels,'interval_ms':40,'duration_s':duration,'delay_ms':round(delay*1000)})

        try:
            await self.device.play_stream(converted(), submitted, lambda:self.still_current(generation))
        finally:
            self.audio_delivery['transport'] = getattr(self.device, 'stream_metrics', {})
            if motion:
                notify({'kind':'speech', 'id':utterance, 'at':self.clock(), 'stop':True,
                        'cancel':not self.still_current(generation)})

    async def play_pcm(self, pcm, generation, *, motion=True, on_envelope=None):
        import numpy as np
        from camera_sound import speaker_gain, STREAM_CHUNK_BYTES
        if self.streaming and hasattr(self.device, 'play_stream'):
            # Tool-requested songs/sounds need the same local envelopes as speech.
            # R has its own random gesture and envelope, so it opts out of this
            # overlay while retaining the continuous bounded audio window.
            async def source():
                for pos in range(0,len(pcm),STREAM_CHUNK_BYTES):
                    yield pcm[pos:pos+STREAM_CHUNK_BYTES]
            await self.play_stream(source(),generation,motion=motion,on_envelope=on_envelope)
            return
        pcm = speaker_gain(pcm,self.volume)
        chunk_bytes=STREAM_CHUNK_BYTES if self.streaming else 24000
        for pos in range(0,len(pcm),chunk_bytes):
            if not self.still_current(generation):
                return
            chunk = pcm[pos:pos+chunk_bytes]
            samples = np.frombuffer(chunk,dtype='<i2').astype(np.float32)/32768
            levels = [float(np.sqrt(np.mean(samples[i:i+960]**2))) for i in range(0,len(samples),960)]
            self.phase = 'speaking'
            if self.first_play_at is None:
                self.first_play_at = self.clock()
            if self.bridge:
                now = self.clock()
                delay = max(0.,self.playback_until-now)
                await self.bridge.emit({'type':'camera_playback','generation':generation,
                    'levels':levels,'interval_ms':40,'duration_s':len(chunk)/48000,
                    'delay_ms':round(delay*1000)})
            self.playback_until=max(self.clock(),self.playback_until)+len(chunk)/48000
            # Cancellation cannot stop the board; drain the submitted chunk
            # before recording or playing any new generation.
            playback = asyncio.create_task(self.device.play(chunk))
            try:
                await asyncio.shield(playback)
            except asyncio.CancelledError:
                await playback
                raise
        # An I2S write ACK means queued in DMA, not audibly finished. The browser
        # drains each envelope on its playback timeline; never clear it on ACK.

    async def execute_action(self, args):
        from server import SONGS
        from camera_sound import sound, wav_pcm
        generation = self.generation
        if args['action'] in ('sound','sing'):
            # Drain earlier speech first so requested sounds preserve ordering.
            if self.player:
                await self.player.finish()
                self.player = None
            if args.get('song') == 'generated':
                import melody
                try:
                    wav = await melody.render(args['melody'])
                    pcm = await asyncio.to_thread(wav_pcm,wav)
                except (RuntimeError, OSError, ValueError, asyncio.TimeoutError):
                    # A failed optional tool must not tear down the conversation.
                    return {'ok': False, 'state': 'failed', 'error': '旋律合成暫時失敗，未播放；可以繼續對話。'}
            else:
                name = SONGS.get(args.get('song','wistful'),'sing') if args['action']=='sing' else args.get('sound','chirp')
                pcm = await asyncio.to_thread(sound,name)
            deadline=time.monotonic()+2.0
            retries=0
            while self.still_current(generation):
                try:
                    await self.play_pcm(pcm,generation)
                    break
                except BlockingIOError as exc:
                    if exc.errno!=errno.EBUSY or time.monotonic()>=deadline:
                        return {'ok':False,'state':'failed','error':str(exc),'speaker_busy_retries':retries}
                    retries+=1
                    await asyncio.sleep(.15)
                except (OSError,RuntimeError) as exc:
                    return {'ok':False,'state':'failed','error':str(exc),'speaker_busy_retries':retries}
            if not self.still_current(generation):
                return {'ok':False,'state':'cancelled','error':'播放已取消'}
            return {'ok':True,'state':'played', 'duration_s':len(pcm)/48000,'speaker_busy_retries':retries,
                'message':'由頭部喇叭播放；Joy-Con 行走模式、搖桿回中時可自動配合嘴型，或由已啟用動作的控制頁同步。'}
        from camera_board_actions import execute
        result = await execute(self,args,generation)
        self.event('action',args['action']+'：'+str(result.get('state') if result.get('ok') else result.get('error')))
        return result

    async def step(self):
        if self.applied_generation != self.generation:
            await self.transition()
        if self.applied_generation != self.generation:
            return
        generation = self.generation
        if self.pending_reaction:
            from camera_reaction import play
            request, fresh, previous = self.pending_reaction
            self.pending_reaction = None
            try:
                await play(self, request, fresh)
            finally:
                # An explicit UI/X/sleep command takes precedence over restoration.
                if self.desired == 'reaction':
                    self.desired = previous
                    self.generation += 1
                    self.changed.set()
            return
        if self.pending_describe:
            self.pending_describe=False
            await self.describe_image()
            return
        if self.pending_action:
            args, self.pending_action = self.pending_action, None
            await self.execute_action(args)
            self.last_activity = self.clock()
            return
        if self.pending_style_cue and self.mode not in ('calibrate', 'disabled'):
            from camera_sound import style_notification_pcm
            style, self.pending_style_cue = self.pending_style_cue, None
            self.phase = 'style_cue'
            if self.streaming:
                await self.device.pause()
            pcm = await asyncio.to_thread(style_notification_pcm, style)
            if self.still_current(generation):
                # Confirmation only: do not emit head or mouth motion envelopes.
                await self.device.play(pcm)
                self.last_activity = self.clock()
            return
        if self.mode == 'disabled':
            await self.changed.wait()
            return
        if self.mode == 'calibrate':
            self.phase = 'calibrating'
            pcm = await self.device.record()
            if not self.still_current(generation):
                return
            self.profile = await asyncio.to_thread(self.calibrate, pcm)
            (self.directory/'noise-profile.json').write_text(json.dumps(self.profile), encoding='utf-8')
            self.command('sleep')
            return
        if self.mode == 'awake' and self.clock()-self.last_activity >= self.idle_seconds:
            self.command('sleep')
            return
        if self.streaming:
            await self.stream_runner.step()
            return
        self.phase = 'listening' if self.mode == 'awake' else 'wake_listening'
        capture_started = self.clock()
        pcm = await self.device.record()
        if not self.still_current(generation):
            return
        clean, detected = await self.analyze(pcm, self.mode == 'standby')
        if not self.still_current(generation):
            return
        if self.mode == 'standby':
            if detected['wake']:
                self.command('wake')
            return  # Never upload any standby audio or image.
        if not detected['speech']:
            return
        self.capture_action_context()
        # A speaker crossing a 4-second boundary can finish in the next block.
        # The current HTTP firmware has a small gap between these recordings.
        parts = [clean]
        while detected['tail_speech'] and len(parts) < 3:
            pcm = await self.device.record()
            if not self.still_current(generation):
                return
            clean, detected = await self.analyze(pcm, False)
            parts.append(clean)
        self.phase = 'thinking'
        capture_finished = self.clock()
        jpeg = None
        self.image_ok, self.snapshot_at = False, None
        if self.vision and self.automatic_images:
            try:
                jpeg = await self.device.snapshot()
                self.image_ok, self.snapshot_at = True, time.time()
            except (OSError, ValueError, RuntimeError, asyncio.TimeoutError):
                self.event('system', '這一輪無法取得畫面，會明確告知模型。')
        if not self.still_current(generation):
            return
        audio = b''.join(parts)
        if self.sensitivity == 'sensitive':
            from camera_audio import boost_speech
            audio = await asyncio.to_thread(boost_speech, audio)
        self.first_play_at = None
        from camera_sound import BoardPlayer
        async def audio_chunk(chunk):
            if self.player is None:
                self.player = BoardPlayer(self)
            await self.player.feed(chunk)
        try:
            result = await self.interruptible(self.cloud.turn(audio, jpeg, on_audio=audio_chunk))
            if result.get('sleep'):
                self.command('sleep')
            if self.player:
                await self.player.finish()
                self.player = None
        except BaseException:
            # Suppress stale queued chunks while draining the current board chunk.
            if self.player:
                await self.player.close()
                self.player = None
            raise
        self.latency = {'capture_seconds':round(capture_finished-capture_started,2),
            'cloud_first_audio_seconds':result.get('first_audio_seconds'),
            'capture_start_to_play_seconds':round(self.first_play_at-capture_started,2) if self.first_play_at else None}
        if not self.still_current(generation):
            return
        if result.get('empty'):
            return
        if result.get('user_text'):
            self.event('user', result['user_text'])
        self.event('assistant', result['assistant_text'])
        # Restart inactivity only AFTER playback, never during cloud latency/speech.
        self.last_activity = self.clock()
        await asyncio.to_thread(self.detector.reset)
        if self.cloud.turns >= 30:
            await self.cloud.close()
            self.event('system', '已達 30 回合，開啟新的對話記憶。')
        await self.pause(.35)  # Speaker tail; firmware flushes old mic DMA on record.

    async def run(self):
        while not self.closed:
            try:
                await self.step()
                self.failures = 0
                self.error = ''
            except Interrupted:
                continue
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.failures += 1
                LOG.warning('Camera iteration failed: %s', type(exc).__name__)
                diagnostic=getattr(self,'record_diagnostic',None)
                if diagnostic:
                    diagnostic('voice_error',{'error_type':type(exc).__name__,'phase':self.phase,
                        'input_stream':getattr(self.cloud,'input_timing',{}),
                        'cloud_connect':getattr(self.cloud,'connect_timing',{})})
                self.error = str(exc) if isinstance(exc, RuntimeError) else '相機／語音暫時不可用，請確認網路與設定。'
                self.phase = 'error'
                with suppress(Exception):
                    await self.cloud.close()
                # Fail closed to local standby; never endlessly retry cloud turns.
                if self.mode == 'awake':
                    self.command('sleep')
                await self.pause(min(30, 2**min(self.failures, 5)))

    async def start(self):
        self.task = asyncio.create_task(self.run(), name='duck-head-camera')

    async def close(self):
        self.closed = True
        self.changed.set()
        if self.task:
            # Let in-flight board audio drain before releasing the sole owner.
            try:
                await asyncio.wait_for(asyncio.shield(self.task), 42)
            except asyncio.TimeoutError:
                self.task.cancel()
                await asyncio.gather(self.task, return_exceptions=True)
        await self.cloud.close()
        if self.streaming:await self.device.close()


async def camera_lifecycle(app):
    """Optional feature: old browser-only installations need no extra packages."""
    if os.environ.get('DFR_CAMERA_ENABLED') != '1':
        yield
        return
    try:
        from camera_audio import Detector
        from camera_device import CameraDevice
        if os.environ.get('DFR_AUDIO_TRANSPORT')=='websocket':
            from camera_transport import StreamingDevice
            CameraDevice=StreamingDevice
        device = CameraDevice(app['http'], os.environ['DFR_CAMERA_IP'], os.environ['DFR_CAMERA_TOKEN'])
        detector = await asyncio.to_thread(Detector, os.environ['DFR_WAKE_MODELS'],
            float(os.environ.get('DFR_WAKE_THRESHOLD', '.5')))
        runtime = CameraRuntime(device, detector, CameraCloud(app['config']),
            os.environ.get('DFR_CAMERA_STATE', '/var/lib/duck-camera-voice'),
            bridge=app.get('camera_bridge'),
            idle_seconds=float(os.environ.get('DFR_IDLE_SECONDS', '20')),
            autostart=os.environ.get('DFR_CAMERA_AUTOSTART', '1') == '1')
        app['camera_runtime'] = runtime
        await runtime.start()
    except Exception as exc:
        LOG.warning('Camera startup failed: %s', type(exc).__name__)
        app['camera_start_error'] = '頭部相機啟動失敗；請檢查相機設定、模型檔與套件。'
        yield
        return
    try:
        yield
    finally:
        await runtime.close()
