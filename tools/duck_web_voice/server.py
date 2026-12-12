"""Voice gateway for the existing UNO Q web UI, loopback or explicit LAN HTTPS."""
from __future__ import annotations

import argparse
import ast
import asyncio
import json
import math
import logging
import os
import ssl
import time
from pathlib import Path
from urllib.parse import urlparse

from aiohttp import web, ClientSession, ClientTimeout, WSMsgType, ClientError
import melody

HERE = Path(__file__).resolve().parent
ACTIONS = ['status', 'look', 'nod', 'shake', 'tilt', 'move', 'sound', 'sing', 'mouth', 'stop', 'sit', 'stand',
           'walk', 'hold', 'pick', 'roulade']
SOUNDS = ['chirp', 'greet', 'coo', 'inquire', 'peck', 'alarm', 'wheee', 'sing']
SONGS = {'wistful': 'sing', 'little_bee': 'little_bee', 'two_tigers': 'two_tigers'}
TOOL = {'type': 'function', 'name': 'duck_action',
        'description': 'Duck actions AND browser audio. For a requested song, use sing; any named song can use generated approximate notes. Audio works without robot torque. Never claim physical completion or auto-enable torque.',
        'parameters': {'type': 'object', 'additionalProperties': False,
                       'properties': {'action': {'type': 'string', 'enum': ACTIONS},
                                      'direction': {'type': 'string', 'enum': ['left', 'right', 'up', 'down', 'center', 'both', 'forward', 'backward', 'turn_left', 'turn_right']},
                                      'sound': {'type': 'string', 'enum': SOUNDS},
                                      'song': {'type': 'string', 'enum': [*SONGS, 'generated'],
                                               'description': 'For sing: known songs or generated (requires melody and title).'},
                                      'title': {'type': 'string', 'maxLength': 60},
                                      'melody': {'type': 'array', 'minItems': 3, 'maxItems': 24,
                                                 'description': 'For generated songs only. Approximate opening melody, total 3000..5000 milliseconds.',
                                                 'items': {'type': 'object', 'additionalProperties': False,
                                                           'properties': {'midi': {'type': 'integer', 'minimum': 48, 'maximum': 84},
                                                                          'duration_ms': {'type': 'integer', 'minimum': 100, 'maximum': 1500}},
                                                           'required': ['midi', 'duration_ms']}},
                                      'amount': {'type': 'number', 'minimum': 0, 'maximum': 1},
                                      'duration_s': {'type': 'number', 'minimum': .2, 'maximum': 20},
                                      'steps': {'type': 'integer', 'minimum': 1, 'maximum': 20,
                                                'description': 'Requested movement steps (estimated cadence, not measured footfalls). Only for move; do not also set duration_s or count.'},
                                      'count': {'type': 'integer', 'minimum': 1, 'maximum': 3}},
                       'required': ['action']}}
SONG_INSTRUCTIONS = '''sing 播放鴨聲哼唱，嘴巴隨音訊開合；不是朗讀歌詞或真人歌曲。使用者說張嘴唱歌、唱首歌而未點歌名，用 sing song=wistful。
「我想聽小蜜蜂／小蜜峰」、「唱小蜜蜂」是明確點歌，呼叫 sing song=little_bee；「我想聽兩隻老虎／二隻老虎／两只老虎」、「唱兩隻老虎」呼叫 sing song=two_tigers。
點歌不限於曲庫！小蜜蜂與兩隻老虎是約5秒預製片段，其他已辨識歌名直接呼叫 sing song=generated。這是外部鴨聲音符合成，不需要你用人聲唱，不需要原唱錄音，也不需要開啟機器動作。
使用者已同意3至5秒「模型近似旋律」，不要求精確復刻原曲，不用再次確認。像「唱一下虎姑婆」「唱一下千里香」「唱一下七里香」「唱一下黑色幽默」「唱一段造飛機」都用 generated；不能僅因未收錄就說只能唱小蜜蜂或兩隻老虎。辨識不清楚的歌名先詢問，不要擅改成行李箱等其他名稱。
generated 的 title 保留使用者指定歌名，melody 給3至24個近似音符（MIDI 48至84、每音100至1500毫秒）。建議8個音符各500毫秒，依曲調調整音高及長短；總長目標4秒，後端會自動縮放為3至5秒。保留旋律的起伏與重複，不要全部填同一音；不產生歌詞。
這是近似哼唱，不是已搜尋或核對的原曲；不要宣稱完全正確，也不要把另一首現成歌曲冒充所點歌曲。先呼叫工具，依工具結果簡短回覆「播放一小段近似旋律」。若工具失敗，說明實際錯誤，不能把技術錯誤說成只會兩首；沒有工具成功回報，不可說已試唱或已播放。叫一聲用 sound chirp。
'''
PROMPT = '''你是桌上的 Duck 機器鴨，用繁體中文簡短自然對話。
只有使用者明確要求機器動作才呼叫 duck_action。背景音、否定句、引述、假設與詢問能力不執行動作。
look 左右上下看；nod 點頭；shake 搖頭；mouth amount 0 關嘴、1 張嘴；sit 坐下；stand 從坐姿站起；
tilt 頭部左右側傾，direction left/right/both/center（第4頭部軸，確實支援），左右傾斜看看用 both。
頭部動作的 amount 表示幅度：輕輕／小幅用0.35，一般不指定amount，大幅／用力用1。未指定次數與秒數時不要填count、duration_s，網頁會自然變化幅度與節奏；有明確次數時保留count（1至3）。
move 實際限時移動：forward 前進、backward 後退、left 左橫移、right 右橫移、turn_left 左轉、turn_right 右轉。
使用者指定步數時，必須將中文或阿拉伯數字轉為 steps 整數，不要換成 duration_s 或 count：
「前進六步」move forward steps=6；「後退四步」move backward steps=4；「向左移動四步」move left steps=4；「往右走六步」move right steps=6。
「左轉四步」move turn_left steps=4；「往右轉六步」move turn_right steps=6。左移/右移是橫移，不等於轉向。
「一小步／一下」steps=1；「兩步」steps=2；未指定數量的移動預設 steps=1。一步是估算節奏，不是已偵測的落腳，回覆不可說精確走完。
只有使用者明確說秒數才用 duration_s（0.2至20秒），此時不帶steps。步數每次1至20步，超出時請使用者減少，不拆分呼叫累加。
標準速度前後0.25m/s、橫移0.2m/s、左右轉0.65rad/s；步數由網頁設定的節奏估算成時間。必須已在行走或預覽模式，不自動切換或上力。
walk 只切回行走與自動平衡；hold 固定站姿；pick 拾取；roulade 翻滾；stop 停止聲音、語音動作與移動。
sound 播放原版鴨子合成音效，sound 可選 chirp 短叫、greet 招呼、coo 咕咕、inquire 詢問、peck、alarm、wheee 拉長叫聲。
''' + SONG_INSTRUCTIONS + '''聲音由網頁所在電腦喇叭播放；未啟用動作也可播聲音，但嘴巴不會動。張嘴本身是無聲動作，要叫聲須 sound。
不可用連續工具呼叫繞過狀態限制。未開啟動作或未上力時，請據實說明。status 查詢狀態。
accepted 只表示送出；preview 表示不上力推論。不可說成真機完成。不自行重試遭拒的動作。
使用者插話後不繼續上一輪尚未執行的動作。'''


def normalize_action(value):
    if isinstance(value, dict) and value.get('action')=='sing' and value.get('song')=='generated':
        return {**value, 'melody': melody.normalize_notes(value.get('melody'))}
    return value


def validate_action(value):
    if not isinstance(value, dict) or set(value) - set(TOOL['parameters']['properties']):
        raise ValueError('Invalid action fields')
    if value.get('action') not in ACTIONS:
        raise ValueError('Unknown action')
    if 'direction' in value and value['direction'] not in TOOL['parameters']['properties']['direction']['enum']:
        raise ValueError('Invalid direction')
    if 'sound' in value and value['sound'] not in SOUNDS:
        raise ValueError('Invalid sound')
    if 'song' in value and (value['song'] not in [*SONGS, 'generated'] or value['action'] != 'sing'):
        raise ValueError('Unknown song, or song used outside sing')
    if value.get('song') == 'generated':
        melody.validate_notes(value.get('melody'))
        if not isinstance(value.get('title'), str) or not 1 <= len(value['title'].strip()) <= 60:
            raise ValueError('Generated melody requires a short title')
    elif 'melody' in value or 'title' in value:
        raise ValueError('Melody/title are for generated songs only')
    if value['action'] == 'sing' and 'sound' in value:
        raise ValueError('Use song to select a melody')
    directions = {'move': ['forward', 'backward', 'left', 'right', 'turn_left', 'turn_right'],
                  'tilt': ['left', 'right', 'both', 'center'], 'look': ['left', 'right', 'up', 'down', 'center']}
    if value['action'] in directions and 'direction' in value and value['direction'] not in directions[value['action']]:
        raise ValueError('Direction does not match action')
    for key, low, high in [('amount', 0, 1), ('duration_s', .2, 20 if value['action']=='move' else 5), ('count', 1, 3), ('steps', 1, 20)]:
        if key not in value:
            continue
        n = value[key]
        if type(n) not in (int, float) or not math.isfinite(n) or not low <= n <= high:
            raise ValueError('Invalid ' + key)
        if key in ('count', 'steps') and type(n) is not int:
            raise ValueError('Invalid ' + key)
    if 'steps' in value and (value['action'] != 'move' or 'duration_s' in value):
        raise ValueError('Steps are for move only, and cannot be mixed with seconds')
    if value['action'] == 'move' and ('direction' not in value or 'count' in value):
        raise ValueError('Movement requires direction; use steps rather than count')
    return value


def load_config(source=None):
    """Read only four literal os.environ.get defaults; NEVER import/run the old app."""
    names = ['AZURE_OPENAI_ENDPOINT', 'AZURE_OPENAI_API_KEY',
             'AZURE_OPENAI_DEPLOYMENT_NAME', 'REALTIME_VOICE']
    values = {n: os.environ.get(n, '') for n in names}
    if source:
        tree = ast.parse(Path(source).read_text(encoding='utf-8-sig'))
        for node in tree.body:
            if not isinstance(node, ast.Assign) or not isinstance(node.value, ast.Call):
                continue
            call = node.value
            if ast.unparse(call.func) != 'os.environ.get' or len(call.args) != 2:
                continue
            try:
                name, default = (ast.literal_eval(x) for x in call.args)
            except (ValueError, TypeError):
                continue
            if name in values and not values[name] and isinstance(default, str):
                values[name] = default
    values['REALTIME_VOICE'] = values['REALTIME_VOICE'] or 'alloy'
    endpoint = urlparse(values['AZURE_OPENAI_ENDPOINT'])
    if endpoint.scheme != 'https' or not endpoint.hostname or endpoint.username or endpoint.password or endpoint.query:
        values['AZURE_OPENAI_ENDPOINT'] = ''
    return values


def patch_index(text):
    main_tags = ('<main>', '<main class="control-page">')
    if sum(text.count(tag) for tag in main_tags) != 1 or text.count('</main>') != 1:
        raise ValueError('Unsupported Duck page version')
    main_tag = next(tag for tag in main_tags if tag in text)
    panel = (HERE / 'assets/panel.html').read_text(encoding='utf-8')
    panel += (HERE / 'assets/camera-panel.html').read_text(encoding='utf-8')
    markers = ('<section aria-labelledby="web-loss-heading">',
               '<details class="support-panel compact-details"><summary><h2 id="web-loss-heading">')
    if sum(text.count(marker) for marker in markers) != 1:
        raise ValueError('Duck controls changed; integration needs review')
    marker = next(marker for marker in markers if marker in text)
    header_end=text.find('</header>')
    if header_end<0:
        raise ValueError('Duck page header changed; integration needs review')
    content_start=header_end+len('</header>')
    motion_start=text.find('<section class="motion-panel">',content_start)
    if motion_start>=0:
        content_start=motion_start  # Keep connection status and metrics visible.
    content_end=text.index('</main>')
    tabs='''<nav id="duck-tabs" role="tablist" aria-label="Duck 功能">
<button id="duck-control-tab" role="tab" aria-selected="true" aria-controls="duck-control-view">控制</button>
<button id="duck-voice-tab" role="tab" aria-selected="false" aria-controls="duck-voice-view" tabindex="-1">Duck Web Voice</button></nav>'''
    text=text[:content_start]+tabs+'<div id="duck-control-view" role="tabpanel" aria-labelledby="duck-control-tab">'+text[content_start:content_end]+\
        '</div><div id="duck-voice-view" role="tabpanel" aria-labelledby="duck-voice-tab" hidden>'+panel+'</div>'+text[content_end:]
    text = text.replace('<title>', '<link rel="icon" href="data:,"><title>', 1)
    text = text.replace('</head>', '<link rel="stylesheet" href="/voice/voice.css"></head>') if '</head>' in text else text.replace(main_tag, '<link rel="stylesheet" href="/voice/voice.css">'+main_tag)
    return text.replace('</html>', '<link rel="stylesheet" href="/voice/camera.css"><script src="/voice/core.js"></script><script src="/voice/voice.js"></script><script src="/voice/camera.js"></script><script src="/voice/tabs.js"></script></html>')


def patch_app(text):
    # Preserve the board's heartbeat, sequence, epoch and complete command object.
    old = "try{await post('command',{twist:"
    if text.count(old) != 1 or text.count('supportsHeartbeat=s.heartbeat_version===1;') != 1:
        raise ValueError('Duck command loop changed; refusing an unsafe integration')
    start = text.index(old)
    end = text.index('});}', start)
    statement = text[start:end + 4]
    # Build once: merge the complete original command, or send it unchanged.
    obj = statement[len("try{await post('command',"):-3]
    new = "try{await post('command',window.DuckVoice?window.DuckVoice.merge(" + obj + "):" + obj + ");}"
    text = text[:start] + new + text[end + 4:]
    text = text.replace('supportsHeartbeat=s.heartbeat_version===1;',
                        'supportsHeartbeat=s.heartbeat_version===1;window.DuckVoice?.updateStatus(s);')
    # Typing in the voice text box must not operate W/A/S/D or torque-off on Space.
    text = text.replace("window.addEventListener('keydown',e=>{", "window.addEventListener('keydown',e=>{if(e.target.closest('input,textarea,select,[contenteditable]'))return;")
    text += "\nwindow.DuckWeb={post,sendCommand,zero,getEpoch:()=>webLoss?.control_epoch, getMotion:()=>[...motion],getClientId:()=>heartbeat.id};\n"
    return text


def same_origin(request):
    expected = request.app['origin']
    if request.headers.get('Host') not in request.app['hosts']:
        return False
    origin = request.headers.get('Origin')
    if origin not in (None, expected):
        return False
    if request.headers.get('Sec-Fetch-Site') == 'cross-site':
        # A user may follow the HTTP certificate setup page into HTTPS. Allow
        # only top-level document navigation; API, WebSocket and iframe stay closed.
        return (origin is None and request.method == 'GET' and request.path in ('/', '/index.html')
                and request.headers.get('Sec-Fetch-Mode') == 'navigate'
                and request.headers.get('Sec-Fetch-Dest') == 'document')
    return True


@web.middleware
async def local_only(request, handler):
    if not same_origin(request):
        raise web.HTTPForbidden(text='Use the configured Duck URL')
    return await handler(request)


async def voice_config(request):
    cfg = request.app['config']
    return web.json_response({'configured': all(cfg.get(n) for n in ['AZURE_OPENAI_ENDPOINT', 'AZURE_OPENAI_API_KEY', 'AZURE_OPENAI_DEPLOYMENT_NAME']),
                              'model': cfg.get('AZURE_OPENAI_DEPLOYMENT_NAME', ''),
                              'demo': bool(request.app.get('demo'))})


async def voice_socket(request):
    if request.headers.get('Origin') != request.app['origin']:
        raise web.HTTPForbidden()
    ws = web.WebSocketResponse(heartbeat=10, max_msg_size=256 * 1024)
    await ws.prepare(request)
    cfg = request.app['config']
    if not all(cfg.get(n) for n in ['AZURE_OPENAI_ENDPOINT', 'AZURE_OPENAI_API_KEY', 'AZURE_OPENAI_DEPLOYMENT_NAME']):
        await ws.send_json({'type': 'error', 'text': '語音服務尚未設定 Azure endpoint、key 或 deployment。'})
        await ws.close()
        return ws
    from openai import AsyncOpenAI, Omit
    tasks, pending, seen = set(), {}, set()
    generation = 0
    response_epochs = {}
    response_done = asyncio.Event()
    response_done.set()
    lock = asyncio.Lock()
    client = AsyncOpenAI(api_key=cfg['AZURE_OPENAI_API_KEY'],
                         websocket_base_url=cfg['AZURE_OPENAI_ENDPOINT'].replace('https://', 'wss://').rstrip('/') + '/openai/v1')
    try:
        # Azure API keys use api-key, not the Entra bearer-token header. Avoid a
        # redirect that can copy credentials into the WebSocket URL.
        async with client.realtime.connect(model=cfg['AZURE_OPENAI_DEPLOYMENT_NAME'],
                extra_headers={'Authorization': Omit(), 'api-key': cfg['AZURE_OPENAI_API_KEY']},
                websocket_connection_options={'open_timeout': 10, 'close_timeout': 2}) as conn:
            await conn.session.update(session={'type': 'realtime', 'instructions': PROMPT,
                'output_modalities': ['audio'], 'tools': [TOOL], 'tool_choice': 'auto',
                'audio': {'input': {'format': {'type': 'audio/pcm', 'rate': 24000},
                                    'transcription': {'model': 'whisper-1', 'language': 'zh',
                                                      'prompt': '小蜜蜂、兩隻老虎、造飛機、虎姑婆、七里香、千里香、黑色幽默、點歌、鴨子'},
                                    'turn_detection': {'type': 'server_vad', 'threshold': .5,
                                                       'prefix_padding_ms': 300, 'silence_duration_ms': 500,
                                                       'create_response': True, 'interrupt_response': True}},
                          'output': {'voice': cfg['REALTIME_VOICE'], 'format': {'type': 'audio/pcm', 'rate': 24000}}}})

            async def execute(event, epoch):
                async with lock:
                    call_id = event.call_id
                    if call_id in seen:
                        return
                    if len(seen) >= 256:
                        await ws.close(code=1000, message=b'Session action limit; reconnect')
                        return
                    seen.add(call_id)
                    result = {'ok': False, 'error': 'interrupted'}
                    try:
                        if epoch == generation and event.name == 'duck_action':
                            args = validate_action(normalize_action(json.loads(event.arguments)))
                            future = asyncio.get_running_loop().create_future()
                            pending[call_id] = future
                            await ws.send_json({'type': 'tool', 'id': call_id, 'generation': epoch,
                                                'expires_at': int(time.time()*1000)+3000, 'args': args})
                            result = await asyncio.wait_for(future, 20 if args.get('song')=='generated' else 8)
                    except (ValueError, TypeError) as exc:
                        result = {'ok': False, 'error': '工具參數未通過檢查：'+str(exc)[:180]}
                        await ws.send_json({'type': 'tool_error', 'text': result['error'], 'generation': epoch})
                    except asyncio.TimeoutError:
                        result = {'ok': False, 'error': '工具等待逾時；請查看網頁狀態，不要自動重試。'}
                        await ws.send_json({'type': 'tool_error', 'text': result['error'], 'generation': epoch})
                    finally:
                        pending.pop(call_id, None)
                    await conn.conversation.item.create(item={'type': 'function_call_output', 'call_id': call_id,
                                                              'output': json.dumps(result, ensure_ascii=False)})
                    if epoch == generation:
                        await asyncio.wait_for(response_done.wait(), 5)
                        if epoch == generation:
                            response_done.clear()
                            await conn.response.create()

            async def from_cloud():
                nonlocal generation
                async for event in conn:
                    t = event.type
                    if t == 'session.updated':
                        await ws.send_json({'type': 'ready'})
                    elif t == 'response.created':
                        response_done.clear()
                        response_epochs[event.response.id] = generation
                        if len(response_epochs) > 256:
                            del response_epochs[next(iter(response_epochs))]
                    elif t == 'response.done':
                        response_done.set()
                    elif t == 'input_audio_buffer.speech_started':
                        generation += 1
                        for f in pending.values():
                            if not f.done(): f.set_result({'ok': False, 'error': 'interrupted'})
                        await ws.send_json({'type': 'interrupt', 'generation': generation})
                    elif t in ('response.output_audio.delta', 'response.audio.delta'):
                        epoch = response_epochs.get(getattr(event, 'response_id', None), -1)
                        if epoch == generation:
                            await ws.send_json({'type': 'audio', 'audio': event.delta, 'item_id': event.item_id,
                                                'content_index': event.content_index, 'generation': epoch})
                    elif t in ('response.output_audio_transcript.delta', 'response.audio_transcript.delta'):
                        await ws.send_json({'type': 'transcript', 'role': 'assistant', 'text': event.delta, 'delta': True})
                    elif t == 'conversation.item.input_audio_transcription.completed':
                        await ws.send_json({'type': 'transcript', 'role': 'user', 'text': event.transcript})
                    elif t == 'response.function_call_arguments.done':
                        epoch = response_epochs.get(getattr(event, 'response_id', None), -1)
                        task = asyncio.create_task(execute(event, epoch)); tasks.add(task)
                        def completed(t):
                            tasks.discard(t)
                            if not t.cancelled():
                                # Retrieve exceptions and end the transport on a failed tool result.
                                if t.exception(): asyncio.create_task(ws.close())
                        task.add_done_callback(completed)
                    elif t == 'error':
                        # Never return raw exceptions / request headers / credentials.
                        code = getattr(event.error, 'code', '')
                        if code not in ('response_cancel_not_active', 'conversation_already_has_active_response'):
                            await ws.send_json({'type': 'error', 'text': '語音服務拒絕請求，請檢查部署與連線設定。'})

            async def from_browser():
                nonlocal generation
                async for msg in ws:
                    if msg.type == WSMsgType.BINARY:
                        if len(msg.data) > 24000 or len(msg.data) % 2:
                            continue
                        import base64
                        await conn.input_audio_buffer.append(audio=base64.b64encode(msg.data).decode('ascii'))
                    elif msg.type == WSMsgType.TEXT:
                        data = json.loads(msg.data)
                        if data.get('type') == 'tool_result':
                            f = pending.get(data.get('id'))
                            if f and not f.done(): f.set_result(data.get('result', {'ok': False}))
                        elif data.get('type') == 'text':
                            content = str(data.get('text', '')).strip()[:1000]
                            if content:
                                generation += 1
                                for f in pending.values():
                                    if not f.done(): f.set_result({'ok': False, 'error': 'interrupted'})
                                await ws.send_json({'type': 'interrupt', 'generation': generation})
                                await conn.response.cancel()
                                await conn.conversation.item.create(item={'type': 'message', 'role': 'user',
                                    'content': [{'type': 'input_text', 'text': content}]})
                                await conn.response.create()
                        elif data.get('type') == 'truncate':
                            item, ms = data.get('item_id'), data.get('audio_end_ms')
                            if isinstance(item, str) and type(ms) is int and 0 <= ms <= 3600000:
                                await conn.conversation.item.truncate(item_id=item, content_index=0, audio_end_ms=ms)
                        elif data.get('type') == 'cancel':
                            generation += 1
                            for f in pending.values():
                                if not f.done(): f.set_result({'ok': False, 'error': 'interrupted'})
                            await conn.response.cancel()
                            await ws.send_json({'type': 'interrupt', 'generation': generation})
            a, b = asyncio.create_task(from_cloud()), asyncio.create_task(from_browser())
            tasks.update((a, b))
            done, _ = await asyncio.wait([a, b], return_when=asyncio.FIRST_COMPLETED)
            for task in done: task.result()
    except Exception as exc:
        if not ws.closed:
            code = getattr(getattr(exc, 'response', None), 'status_code', None)
            text = 'Azure 認證失敗，請檢查電腦端金鑰與端點。' if code in (401, 403) else '語音連線失敗或已中斷；Duck 不會自動重新執行動作。'
            await ws.send_json({'type': 'error', 'text': text})
    finally:
        for task in tasks: task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await client.close()
        await ws.close()
    return ws


async def asset(request):
    name = request.match_info['name']
    if name not in {'core.js', 'voice.js', 'mic-worklet.js', 'voice.css', 'camera.js', 'camera.css', 'tabs.js'}:
        raise web.HTTPNotFound()
    return web.FileResponse(HERE / 'assets' / name, headers={'Cache-Control': 'no-store'})


async def sound_asset(request):
    name = request.match_info['name']
    if name not in SOUNDS and name not in SONGS.values():
        raise web.HTTPNotFound()
    return web.FileResponse(HERE / 'assets/sounds' / (name + '.wav'))


async def render_melody(request):
    try:
        args = validate_action(await request.json())
        if args.get('song') != 'generated':
            raise ValueError('Only generated melodies use this route')
    except (ValueError, TypeError):
        return web.json_response({'error': '旋律格式不正確，須為3至5秒。'}, status=400)
    if request.app['melody_lock'].locked():
        return web.json_response({'error': '正在合成另一段旋律，請稍後再試。'}, status=429)
    async with request.app['melody_lock']:
        try:
            audio = await melody.render(args['melody'])
        except (RuntimeError, OSError, asyncio.TimeoutError) as exc:
            message = str(exc) if isinstance(exc, RuntimeError) else '旋律合成逾時或無法啟動。'
            return web.json_response({'error': message}, status=503)
    return web.Response(body=audio, content_type='audio/wav', headers={'Cache-Control': 'no-store'})


async def proxy(request):
    path = request.rel_url.path
    if request.method not in ('GET', 'POST'):
        raise web.HTTPMethodNotAllowed(request.method, ['GET', 'POST'])
    try:
        async with request.app['http'].request(request.method, request.app['upstream'] + str(request.rel_url),
                data=await request.read(), headers={'Content-Type': request.content_type}, allow_redirects=False) as r:
            body = await r.read()
            content_type = r.headers.get('Content-Type', 'application/octet-stream')
            if r.status == 200 and request.method == 'GET':
                if path in ('/', '/index.html'):
                    body = patch_index(body.decode('utf-8')).encode('utf-8')
                elif path == '/app.js':
                    body = patch_app(body.decode('utf-8')).encode('utf-8')
            return web.Response(body=body, status=r.status, headers={'Content-Type': content_type, 'Cache-Control': 'no-store'})
    except ValueError as exc:
        return web.Response(status=502, text=str(exc))
    except (OSError, asyncio.TimeoutError, ClientError):
        return web.json_response({'detail': 'Uno Q 無法連線；請確認 USB forwarding 或 Duck 位址。'}, status=502)


async def lifecycle(app):
    async def monitor_loop():
        loop = asyncio.get_running_loop()
        while True:
            before = loop.time()
            await asyncio.sleep(.1)
            lag_ms = max(0.,(loop.time()-before-.1)*1000)
            if lag_ms > 250:
                logging.getLogger(__name__).warning('Gateway event loop delayed %.0f ms',lag_ms)
    async with ClientSession(timeout=ClientTimeout(total=3)) as session:
        app['http'] = session
        monitor = asyncio.create_task(monitor_loop(),name='gateway-latency-monitor')
        try:
            yield
        finally:
            monitor.cancel()
            await asyncio.gather(monitor,return_exceptions=True)


def public_origin(value, port=19528):
    value = value or f'http://127.0.0.1:{port}'
    parsed = urlparse(value)
    if (parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username
            or parsed.password or parsed.path or parsed.params or parsed.query or parsed.fragment):
        raise ValueError('Public origin must be scheme://host[:port], without a path')
    if parsed.scheme != 'https' and parsed.hostname not in ('127.0.0.1', 'localhost', '::1'):
        raise ValueError('LAN microphone access requires HTTPS')
    _ = parsed.port  # Reject malformed ports before starting the listener.
    return value, parsed.netloc


def create_app(upstream, config, port=19528, voice_handler=voice_socket, origin=None):
    origin, host = public_origin(origin, port)
    app = web.Application(middlewares=[local_only], client_max_size=256 * 1024)
    app.update(upstream=upstream.rstrip('/'), config=config, origin=origin, hosts={host})
    app.cleanup_ctx.append(lifecycle)
    from camera_runtime import camera_lifecycle
    from camera_routes import install as install_camera_routes
    app.cleanup_ctx.append(camera_lifecycle)
    from camera_joycon import joycon_lifecycle
    app.cleanup_ctx.append(joycon_lifecycle)
    install_camera_routes(app)
    app['melody_lock'] = asyncio.Lock()
    app.router.add_get('/voice/config', voice_config)
    app.router.add_get('/voice/ws', voice_handler)
    app.router.add_get('/voice/sounds/{name}.wav', sound_asset)
    app.router.add_post('/voice/melody', render_melody)
    app.router.add_get('/voice/{name}', asset)
    app.router.add_route('*', '/{path:.*}', proxy)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', default='http://127.0.0.1:19527')
    parser.add_argument('--port', type=int, default=19528)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--public-origin', help='Exact browser origin, e.g. https://192.168.31.200:19528')
    parser.add_argument('--tls-cert')
    parser.add_argument('--tls-key')
    parser.add_argument('--config-source', help='Existing trusted Python file: read literal Azure defaults without executing it')
    args = parser.parse_args()
    origin, _ = public_origin(args.public_origin, args.port)
    tls = None
    if bool(args.tls_cert) != bool(args.tls_key):
        parser.error('Both --tls-cert and --tls-key are required')
    if args.tls_cert:
        if not origin.startswith('https://'):
            parser.error('TLS requires an https public origin')
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.minimum_version = ssl.TLSVersion.TLSv1_2
        tls.load_cert_chain(args.tls_cert, args.tls_key)
    if (args.bind not in ('127.0.0.1', 'localhost', '::1') or origin.startswith('https://')) and tls is None:
        parser.error('LAN serving requires a TLS certificate and HTTPS public origin')
    config = load_config(args.config_source)
    print(f'Duck voice UI: {origin} (browser microphone and speaker)')
    web.run_app(create_app(args.upstream, config, args.port, origin=origin), host=args.bind,
                port=args.port, ssl_context=tls, access_log=None)
