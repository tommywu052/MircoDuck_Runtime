"""Half-duplex Radxa client for the Robot Voice Hub protocol v1."""
import asyncio
import base64
from collections.abc import Mapping
from contextlib import suppress
from dataclasses import dataclass, field
import json
import re
import time
import uuid
from urllib.parse import urlsplit

from aiohttp import ClientError, ClientSession, TraceConfig, WSMsgType
from camera_cloud import is_sleep_command
from move_spec import validate_radxa_action
from camera_inspection import camera_view

RATE = 24_000
PCM_SECOND = RATE * 2
MIN_INPUT = PCM_SECOND * 7 // 10  # Reference Hub --min-audio-seconds.
MAX_INPUT = PCM_SECOND * 18       # Leave margin below Hub's 20-second default.
MAX_REPLY = PCM_SECOND * 25
TURN_TIMEOUT = 360                # Includes Hub ASR, tools, LLM, TTS and playback.
TOOL_TIMEOUT = 110                # MotionClient may wait 95s, plus 9s readiness and RPC.
DESCRIBE_REQUEST = '請用相機拍一張新照片，描述你現在看到的環境。'

CAMERA_EXCLUSION = re.compile(
    r'(?:不要|不用|不使用|不准|不許|不许|不想|不必|別|别|禁止)(?:再|用|使用|去|幫我|帮我|開啟|开启|啟動|启动|打開|打开|開|开)?(?:拍|攝|摄|看|相機|相机|鏡頭|镜头)|'
    r'假設|假设|假如|如果|引述|演示|例句|昨天|前天|上次|以前|拍過|拍过|'
    r'(?:唸|念|朗讀|朗读|重複|重复|複述|复述).{0,4}[「『“\"]|'
    r"\b(?:(?:do\s+not|never|don.t)\s+(?:take|look|use|turn\s+on)|without\s+(?:using\s+)?(?:the\s+)?camera|quote|quoted|pretend|if|yesterday|last time)\b",
    re.IGNORECASE,
)


def camera_permitted(text):
    """The model selects relevant visual questions; local checks enforce refusal.

    A second positive phrase allowlist rejected valid model-selected questions.
    Keep explicit non-consent / quoted scenarios, without requiring trigger words.
    """
    return bool(text.strip() and not CAMERA_EXCLUSION.search(text))


from autod_voice import cruise_requested

def obstacle_mode_requested(text, mode):
    # A misrecognized scene question ("躲避一下有什麼東西") must not
    # silently enable assistance merely because the model selected this tool.
    if re.search(r'假設|假设|引述|[「『“\"]', text):
        return False
    if mode == 'assist':
        return bool(re.search(r'(?:開啟|开启|啟用|启用|打開|打开|啟動|启动).{0,6}(?:避障|躲避)|(?:enable|turn on)\s+(?:obstacle avoidance|avoidance)',text,re.I)
                    and not re.search(r'不要|不用|別|别|do not|don.t',text,re.I))
    return bool(re.search(r'只(?:要)?監看|只(?:要)?监看|(?:關閉|关闭|停用|停止).{0,6}(?:避障|躲避)|(?:disable|turn off)\s+(?:obstacle avoidance|avoidance)',text,re.I))


@dataclass(frozen=True)
class HubConfig:
    url: str
    robot_id: str
    token: str = field(repr=False)
    speech_processing: str = 'webrtc'
    playback_profile: str = 'legacy'

    @classmethod
    def from_env(cls, env: Mapping):
        url = env.get('DUCK_HUB_URL', '').strip()
        robot_id = env.get('DUCK_HUB_ROBOT_ID', '').strip()
        token = env.get('DUCK_HUB_TOKEN', '')
        try:
            parsed = urlsplit(url)
            valid_url = (parsed.scheme in ('ws', 'wss') and parsed.hostname and parsed.port != 0
                         and parsed.path == '/ws/robot' and parsed.username is None
                         and not parsed.query and not parsed.fragment)
        except ValueError:
            valid_url = False
        if not valid_url:
            raise ValueError('DUCK_HUB_URL 必須為 ws:// 或 wss:// 的 /ws/robot 位址')
        if not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', robot_id):
            raise ValueError('DUCK_HUB_ROBOT_ID 格式無效')
        if not token.strip():
            raise ValueError('缺少 DUCK_HUB_TOKEN')
        speech_processing = env.get('DUCK_HUB_SPEECH_PROCESSING', 'webrtc')
        if speech_processing not in ('webrtc', 'silero_v1'):
            raise ValueError('DUCK_HUB_SPEECH_PROCESSING 格式無效')
        playback_profile = env.get('DUCK_HUB_PLAYBACK_PROFILE', 'legacy')
        if playback_profile not in ('legacy', 'balanced', 'fast'):
            raise ValueError('DUCK_HUB_PLAYBACK_PROFILE 格式無效')
        return cls(url, robot_id, token, speech_processing, playback_profile)


async def _noop(*args):
    pass


async def _reject_redirect(*args):
    raise RuntimeError('Robot Voice Hub 位址不可重新導向')


class HubCloud:
    backend = 'hub'
    on_demand_describe = True

    def __init__(self, config, schema):
        self.config = config
        self.schema = schema
        self.sensitivity = 'sensitive'
        self.turns = 0
        self.http = self.socket = self.active = None
        self.inactive = asyncio.Event()
        self.inactive.set()
        self.enabled_tools = set()
        self.allowed_actions = set()
        self.capture_state = None
        # Retain IDs across sockets and sleep/wake. Closing a session never makes
        # a previously seen request executable again.
        self.seen_calls = set()
        self.execute = self.capture_requested = self.obstacle_execute = self.on_image = None
        self.autod_execute = None
        self.inspect_requested = None
        self.generation_guard = lambda: lambda: True
        self.drain_audio = self.abort_audio = _noop
        self.on_submitted = _noop

    async def connect(self):
        if self.socket and not self.socket.closed:
            return
        await self._close_socket()
        started = time.monotonic()
        tools, instructions = self.schema()
        instructions += ('發出工具請求前先等本輪逐字稿。工具執行前不要先說話。'
                         '只有完成回報才可宣稱完成，已請求或已觀測不可宣稱精確完成。')
        trace = TraceConfig()
        trace.on_request_redirect.append(_reject_redirect)
        self.http = ClientSession(trace_configs=[trace])
        ready = False
        try:
            async with asyncio.timeout(8):
                self.socket = await self.http.ws_connect(self.config.url, heartbeat=20, max_msg_size=2**20)
                await self._send('hello', protocol=1, robot_id=self.config.robot_id,
                                 token=self.config.token, sample_rate=RATE, tools=tools,
                                 input_mode='server_vad',
                                 speech_processing=self.config.speech_processing,
                                 speech_profile=self.config.playback_profile,
                                 instructions=instructions, device={'family': 'OpenMicroDuck Radxa', 'duplex': 'half'})
                event = await self._receive()
                if isinstance(event, dict) and event.get('type') == 'error':
                    if event.get('message') == 'invalid token':
                        raise RuntimeError('Robot Voice Hub 拒絕驗證，請檢查 DUCK_HUB_TOKEN')
                    raise RuntimeError('Robot Voice Hub 拒絕連線設定')
                if (not isinstance(event, dict) or event.get('type') != 'ready'
                        or event.get('protocol') != 1 or event.get('sample_rate') != RATE
                        or event.get('robot_id') != self.config.robot_id
                        or event.get('input_mode') != 'server_vad'
                        or not isinstance(event.get('tools'), list)
                        or not all(isinstance(name, str) for name in event['tools'])):
                    raise RuntimeError('Robot Voice Hub 握手回覆無效')
                if (self.config.speech_processing != 'webrtc' and
                        event.get('speech_processing') != self.config.speech_processing):
                    raise RuntimeError('Robot Voice Hub 尚未提供所選語音降噪模式')
                # An older Hub does not acknowledge this feature. Keep the old
                # reserve instead of pairing aggressive playback with old TTS.
                acknowledged = event.get('speech_profile', 'legacy')
                self.speech_profile = (acknowledged if acknowledged == self.config.playback_profile
                                       and acknowledged in ('legacy', 'balanced', 'fast') else 'legacy')
                self.enabled_tools = {tool['name'] for tool in tools}.intersection(event['tools'])
                action_schema = next(tool for tool in tools if tool['name'] == 'duck_action')
                self.allowed_actions = set(action_schema['parameters']['properties']['action']['enum'])
                self.turns = 0
                self.connect_timing = {'ready_seconds': round(time.monotonic() - started, 3)}
                ready = True
        except (ClientError, OSError, TimeoutError):
            raise RuntimeError('Robot Voice Hub 連線逾時或無法建立') from None
        finally:
            if not ready:
                await self._close_socket()

    async def close(self):
        if self.active and self.active is not asyncio.current_task():
            self.active.cancel()
            await self.inactive.wait()
        await self._close_socket()

    async def _close_socket(self):
        self.speech_profile = 'legacy'
        socket, self.socket = self.socket, None
        http, self.http = self.http, None
        try:
            if socket:
                with suppress(TimeoutError, ClientError, OSError):
                    async with asyncio.timeout(2):
                        await socket.close()
        finally:
            if http:
                await http.close()

    async def _send(self, kind, **fields):
        await self.socket.send_json({'type': kind, **fields})

    async def _receive(self):
        message = await self.socket.receive()
        if message.type == WSMsgType.BINARY:
            return message.data
        if message.type == WSMsgType.TEXT:
            try:
                event = json.loads(message.data)
            except ValueError:
                pass
            else:
                if isinstance(event, dict):
                    return event
            raise RuntimeError('Robot Voice Hub 傳回無效訊息')
        raise RuntimeError('Robot Voice Hub 連線已中斷')

    async def _capture(self, source, pause, on_speech, idle_seconds):
        started = time.monotonic()
        frames = byte_count = 0
        state = {'id': uuid.uuid4().hex, 'started': asyncio.Event(), 'stopped': asyncio.Event(),
                 'on_speech': on_speech, 'endpoint': {}}
        self.capture_state = state
        uploader = None

        async def upload():
            nonlocal frames, byte_count
            async for pcm in source():
                await self.socket.send_bytes(pcm)
                frames += 1
                byte_count += len(pcm)
            raise RuntimeError('Robot Voice Hub 收音串流已中斷')

        async def wait_for_signal(signal, timeout):
            waiter = asyncio.create_task(signal.wait())
            try:
                done, _ = await asyncio.wait((waiter, uploader), timeout=timeout,
                                             return_when=asyncio.FIRST_COMPLETED)
                if uploader in done:
                    await uploader
                if waiter not in done:
                    raise TimeoutError
            finally:
                waiter.cancel()
                await asyncio.gather(waiter, return_exceptions=True)

        try:
            await self._send('listen_start', capture_id=state['id'])
            uploader = asyncio.create_task(upload())
            try:
                await wait_for_signal(state['started'], idle_seconds)
            except TimeoutError:
                return False
            try:
                await wait_for_signal(state['stopped'], 25)
            except TimeoutError:
                raise RuntimeError('Robot Voice Hub 伺服器斷句逾時') from None
        finally:
            if uploader:
                uploader.cancel()
                await asyncio.gather(uploader, return_exceptions=True)
            if self.socket and not self.socket.closed:
                with suppress(ClientError, OSError, RuntimeError, TimeoutError):
                    async with asyncio.timeout(2):
                        await self._send('listen_stop', capture_id=state['id'])
            await pause()
            self.capture_state = None
            self.input_timing = {'frames': frames, 'sent_audio_seconds': round(byte_count / PCM_SECOND, 3),
                                 'elapsed_s': round(time.monotonic() - started, 3),
                                 'vad': 'hub_silero' if self.config.speech_processing == 'silero_v1' else 'hub_webrtc',
                                 **state['endpoint']}

        # Only a matching Hub endpoint reaches here. Keep the input task alive
        # through the cue: capture is paused, and fast reply PCM stays queued.
        await self.on_submitted(state['id'])
        return 'server_vad'

    async def listen(self, source, pause, get_image, on_audio, on_speech, idle_seconds=20):
        return await self._run(lambda: self._capture(source, pause, on_speech, idle_seconds), on_audio)

    async def turn(self, pcm, jpeg=None, on_audio=None):
        if not pcm:
            return {'empty': True}
        if len(pcm) > MAX_INPUT or len(pcm) % 2:
            raise ValueError('Robot Voice Hub PCM 超限或格式錯誤')

        async def submit():
            await self._send('utterance_start')
            await self.socket.send_bytes(pcm.ljust(MIN_INPUT, b'\0'))
            return True

        return await self._run(submit, on_audio)

    async def describe(self, jpeg=None, on_audio=None):
        return await self._run(None, on_audio, describe=True)

    def _remember(self, request_id):
        if not isinstance(request_id, str) or not 0 < len(request_id) <= 256:
            raise RuntimeError('Robot Voice Hub 工具識別碼無效')
        if request_id in self.seen_calls:
            return False
        if len(self.seen_calls) >= 32_768:
            raise RuntimeError('Robot Voice Hub 工具識別碼已達程序上限，請停止後重啟')
        self.seen_calls.add(request_id)
        return True

    async def _tool(self, name, args, current, visual, user_text, audio_started, describe):
        if name not in self.enabled_tools or not isinstance(args, dict) or not current():
            return rejected('工具未啟用、參數無效或對話已結束')
        if describe and name != 'duck_camera':
            return rejected('拍照描述只允許相機工具')
        try:
            async with asyncio.timeout(TOOL_TIMEOUT):
                if name == 'duck_sleep' and args == {} and is_sleep_command(user_text):
                    return receipt({'ok': True, 'state': 'completed'}, 'completed')
                if name == 'duck_camera':
                    view = camera_view(args)
                    if not visual or not self.capture_requested:
                        return rejected('取像未允許、已取消或本輪已觀察；請根據實際結果回覆')
                    started = time.monotonic()
                    note = ''
                    if self.inspect_requested:
                        jpeg, note = await self.inspect_requested(view, current)
                    elif view == 'current':
                        jpeg = await self.capture_requested()
                    else:
                        return rejected('方向觀察介面未啟用')
                    if jpeg and current() and len(jpeg) <= 512 * 1024:
                        return receipt({'ok': True, 'state': 'fresh_image_attached',
                                        'capture_seconds': round(time.monotonic() - started, 3),
                                        '_image_question': user_text+ ('\n拍攝範圍資訊：'+note if note else ''),
                                        '_image_data_url': 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode()},
                                       'completed')
                    return rejected('相機不可用、已取消或照片超限')
                if name == 'duck_action' and self.execute:
                    action = validate_radxa_action(args)
                    if action['action'] not in self.allowed_actions:
                        return rejected('此動作未在 Radxa 工具登錄')
                    if action['action'] in ('sound', 'sing') and audio_started:
                        return rejected('本輪語音已開始播放，無法同時播放音效')
                    result = await self.execute(action, current=current)
                    return receipt(result, 'completed' if action['action'] == 'status' and result.get('ok') else None)
                if name == 'duck_autod' and self.autod_execute and set(args)=={'mode'}:
                    if not cruise_requested(user_text,args['mode']):
                        return rejected('未確認明確的巡航操作要求；請再說「開始巡航」或「停止巡航」，這不是功能不支援')
                    return receipt(await self.autod_execute(args['mode']), 'requested')
                if (name == 'duck_obstacle' and self.obstacle_execute
                        and set(args) == {'mode'} and args['mode'] in ('monitor', 'assist')
                        and obstacle_mode_requested(user_text,args['mode'])):
                    return receipt(await self.obstacle_execute(args['mode']), 'completed')
        except (ValueError, TypeError):
            return rejected('工具參數無效')
        except (TimeoutError, OSError, RuntimeError):
            return rejected('工具失敗或逾時，未確認完成')
        return rejected('工具或參數不可用')

    async def _run(self, submit, on_audio, *, describe=False):
        if self.active:
            raise RuntimeError('Robot Voice Hub 已有進行中的回合')
        current = self.generation_guard()
        if not current():
            raise RuntimeError('Robot Voice Hub 對話已結束')
        self.active = asyncio.current_task()
        self.inactive.clear()
        try:
            await self.connect()
            if describe and 'duck_camera' not in self.enabled_tools:
                raise RuntimeError('Robot Voice Hub 未啟用拍照描述工具')
            turn = HubTurn(self, current, on_audio, describe)
            finished = False
            try:
                result = await turn.run(submit)
                finished = not result.get('sleep')
                return result
            except (ClientError, OSError, TimeoutError):
                raise RuntimeError('Robot Voice Hub 回合連線中斷或逾時') from None
            finally:
                try:
                    await turn.stop(abort=not finished)
                finally:
                    if not finished:
                        await self._close_socket()
        finally:
            self.active = None
            self.inactive.set()


def rejected(message):
    return receipt({'ok': False, 'state': 'rejected', 'error': message})


def receipt(result, outcome=None):
    ok = bool(result.get('ok'))
    state = result.get('state')
    if not ok:
        outcome = 'rejected'
    elif outcome is None:
        outcome = 'completed' if state in ('completed', 'played', 'stopped') else 'requested'
    return {'ok': ok, 'success': ok, 'receipt': outcome, **{
        key: result[key] for key in (
            'state', 'message', 'error', 'reason', 'capture_seconds', '_image_question', '_image_data_url',
            'obstacle', 'observed_at', 'policy', 'neutral', 'pad_connected', 'speaking',
            'board_temp_c', 'autod_active', 'autod_voice_supported'
        ) if key in result
    }}


class HubTurn:
    """One local input at a time. Only this receiver sends results and ACKs."""

    def __init__(self, cloud, current, on_audio, describe):
        self.cloud, self.current, self.on_audio = cloud, current, on_audio
        self.describe = describe
        self.input_task = self.receiver = self.tool_task = self.player = None
        self.submitted_at = self.first_audio = None
        self.user_text = self.assistant_text = ''
        self.bot_started = self.audio_ended = self.bot_done = False
        self.camera_used = self.image_sent = False
        self.signatures = set()
        self.audio_bytes = self.tool_count = 0
        self.pcm = asyncio.Queue(maxsize=512)
        self.pcm_tail = b''

    async def run(self, submit):
        self.receiver = asyncio.create_task(self.cloud._receive())
        if submit is None:
            self.submitted_at = time.monotonic()
            await self.cloud._send('text_input', text=DESCRIBE_REQUEST)
        else:
            self.input_task = asyncio.create_task(submit())

        async with asyncio.timeout(TURN_TIMEOUT):
            while True:
                jobs = (self.receiver, self.input_task, self.tool_task, self.player)
                done, _ = await asyncio.wait([job for job in jobs if job], return_when=asyncio.FIRST_COMPLETED)
                if not self.current():
                    raise RuntimeError('Robot Voice Hub 對話已結束')
                # A received clear/disconnect takes precedence over completed local work.
                if self.receiver in done:
                    event = self.receiver.result()
                    self.receiver = asyncio.create_task(self.cloud._receive())
                    terminal = self.handle(event)
                    if terminal:
                        return terminal
                if self.input_task in done:
                    captured = self.input_task.result()
                    self.input_task = None
                    if not captured:
                        return {'idle': True}
                    if captured != 'server_vad':
                        self.submitted_at = time.monotonic()
                        await self.cloud._send('utterance_end')
                    if not self.pcm.empty():
                        self.start_playback()
                if self.tool_task in done:
                    request_id, name, result = self.tool_task.result()
                    self.tool_task = None
                    if not self.tool_current():
                        raise RuntimeError('Robot Voice Hub 工具回覆已取消')
                    await self.cloud._send('tool_result', request_id=request_id, result=result)
                    if name == 'duck_sleep' and result['ok']:
                        return {'sleep': True, 'user_text': self.user_text}
                    if '_image_data_url' in result:
                        self.image_sent = True
                        if self.cloud.on_image:
                            self.cloud.on_image('sent', {'at': time.time()})
                    if not self.pcm.empty():
                        self.start_playback()
                if self.player in done:
                    self.player.result()
                    self.player = None
                    # Hub can time out waiting for drain. Once bot_done arrives,
                    # its untagged ACK must never be sent into the next response.
                    if not self.bot_done and self.tool_current():
                        await self.cloud._send('playback_done')
                if self.bot_done and self.player is None and self.input_task is None:
                    self.cloud.turns += 1
                    return {'user_text': self.user_text, 'assistant_text': self.assistant_text,
                            'first_audio_seconds': self.first_audio,
                            'cloud_seconds': time.monotonic() - self.submitted_at}

    def handle(self, event):
        if isinstance(event, bytes):
            if not self.bot_started or self.audio_ended or not event:
                raise RuntimeError('Robot Voice Hub PCM 順序或格式無效')
            self.audio_bytes += len(event)
            if self.audio_bytes > MAX_REPLY or self.pcm.full():
                raise RuntimeError('Robot Voice Hub 回覆超過 25 秒上限')
            # Hub forwards HTTP TTS chunks, which can split a 16-bit sample.
            chunk = self.pcm_tail + event
            aligned = len(chunk) - len(chunk) % 2
            self.pcm_tail = chunk[aligned:]
            # A panel describe requires a confirmed fresh upload before speech.
            if aligned and (not self.describe or self.image_sent):
                if self.first_audio is None:
                    self.first_audio = time.monotonic() - self.submitted_at
                self.pcm.put_nowait(chunk[:aligned])
                self.start_playback()
            return None

        kind = event.get('type')
        if kind in ('speech_started', 'speech_stopped'):
            state = self.cloud.capture_state
            if state is None or event.get('capture_id') != state['id']:
                return None
            if kind == 'speech_started':
                if not state['started'].is_set():
                    state['on_speech'](True)
                    state['started'].set()
            elif not state['stopped'].is_set():
                if not state['started'].is_set():
                    raise RuntimeError('Robot Voice Hub 斷句事件順序無效')
                self.submitted_at = time.monotonic()
                state['endpoint'] = {key: event.get(key) for key in
                                     ('endpoint', 'audio_seconds', 'voiced_ms', 'trailing_silence_ms')}
                state['on_speech'](False)
                state['stopped'].set()
            return None
        if kind in ('clear', 'error'):
            raise RuntimeError('Robot Voice Hub 已取消回合' if kind == 'clear' else 'Robot Voice Hub 回合失敗')
        if kind == 'tool_call':
            self.offer_tool(event)
        elif kind == 'utterance_rejected':
            if not self.submitted_at or self.bot_started:
                raise RuntimeError('Robot Voice Hub 回合順序無效')
            return {'empty': True}
        elif kind == 'user_transcript':
            text = event.get('text')
            if not self.submitted_at or self.user_text or not isinstance(text, str) or not text.strip():
                raise RuntimeError('Robot Voice Hub 逐字稿順序無效')
            if self.describe and text != DESCRIBE_REQUEST:
                raise RuntimeError('Robot Voice Hub 拍照描述回合無法辨識')
            self.user_text = text
        elif kind == 'bot_start':
            if not self.user_text or self.bot_started:
                raise RuntimeError('Robot Voice Hub 收到未要求的回覆')
            self.bot_started = True
        elif kind in ('bot_transcript_delta', 'bot_transcript_done'):
            text = event.get('text')
            if not self.bot_started or self.audio_ended or not isinstance(text, str):
                raise RuntimeError('Robot Voice Hub 文字順序無效')
            self.assistant_text = (self.assistant_text + text if kind.endswith('_delta') else text)[:16_000]
        elif kind == 'audio_stream_done':
            if self.describe and not self.image_sent:
                raise RuntimeError('Robot Voice Hub 未取得本輪新照片，無法描述畫面')
            if not self.bot_started or self.audio_ended or self.pcm_tail:
                raise RuntimeError('Robot Voice Hub 音訊結束順序或格式無效')
            self.audio_ended = True
            if self.pcm.full():
                raise RuntimeError('Robot Voice Hub 播放佇列已滿')
            self.pcm.put_nowait(None)
            self.start_playback()
        elif kind == 'bot_done':
            if not self.audio_ended or self.bot_done or self.tool_task:
                raise RuntimeError('Robot Voice Hub 回覆結束順序無效')
            self.bot_done = True
        return None

    def offer_tool(self, event):
        request_id = event.get('request_id')
        if not self.cloud._remember(request_id):
            return
        if not self.bot_started or self.audio_ended:
            return
        if self.tool_task:
            raise RuntimeError('Robot Voice Hub 同時送出多個工具請求')
        self.tool_count += 1
        if self.tool_count > 6:
            raise RuntimeError('Robot Voice Hub 單輪工具呼叫超過上限')
        name, args = event.get('name'), event.get('arguments')
        if not isinstance(name, str):
            raise RuntimeError('Robot Voice Hub 工具名稱無效')
        signature = (name, json.dumps(args, sort_keys=True))
        duplicate = signature in self.signatures
        self.signatures.add(signature)
        # Preserve the exact tool selected by the LLM. A head-only action
        # must not be promoted to camera capture based on transcript phrases.
        visual = name == 'duck_camera' and not self.camera_used and (
            self.describe or camera_permitted(self.user_text)
        )
        if visual:
            try:
                camera_view(args)
                self.camera_used = True
            except ValueError:
                pass

        async def execute():
            if duplicate:
                return request_id, name, rejected('同一工具與參數已在此回合收到')
            if self.local_sound and self.input_task:
                # A fast sound/sing tool also shares the speaker with the cue.
                await asyncio.shield(self.input_task)
            result = await self.cloud._tool(name, args, self.tool_current, visual, self.user_text,
                                             bool(self.audio_bytes), self.describe)
            return request_id, name, result

        # Existing sound/sing executes local playback. Buffer Hub audio until
        # that call completes so the two producers never compete for the board.
        self.local_sound = not duplicate and name == 'duck_action' and isinstance(args, dict) and args.get('action') in ('sound', 'sing')
        self.tool_task = asyncio.create_task(execute())

    def tool_current(self):
        if not self.current():
            return False
        if self.receiver and self.receiver.done():
            if self.receiver.cancelled() or self.receiver.exception():
                return False
            event = self.receiver.result()
            if isinstance(event, dict) and event.get('type') in ('clear', 'error', 'bot_done'):
                return False
        return True

    def start_playback(self):
        if self.player or self.input_task or (self.tool_task and self.local_sound):
            return
        self.player = asyncio.create_task(self.play())

    async def play(self):
        while (chunk := await self.pcm.get()) is not None:
            if not self.current():
                raise RuntimeError('Robot Voice Hub 播放已取消')
            if self.on_audio:
                await self.on_audio(chunk)
        await self.cloud.drain_audio()

    async def stop(self, *, abort):
        jobs = [job for job in (self.receiver, self.input_task, self.tool_task, self.player) if job]
        for job in jobs:
            if not job.done():
                job.cancel()
        if abort:
            # Let the producer stop before discarding its queued PCM. Motion
            # cancellation can need a round trip, so drain it concurrently.
            if self.player:
                await asyncio.gather(self.player, return_exceptions=True)
            jobs.append(asyncio.create_task(self.cloud.abort_audio()))
        await asyncio.gather(*jobs, return_exceptions=True)
