"""Duck UI proxy: Hub credentials stay on the board, never in the browser."""
from urllib.parse import urlsplit, urlunsplit

from aiohttp import ClientError, ClientSession, ClientTimeout, web


MODEL_PANEL = '''<div id="voice-model-panel">
<label for="voice-model">對話／看圖模型</label>
<select id="voice-model" disabled aria-describedby="voice-model-state"></select>
<button type="button" id="voice-model-save" data-voice-model-control disabled>套用模型</button>
<button type="button" id="voice-model-retry" data-voice-model-control>重新讀取</button>
<p id="voice-model-state" role="status" aria-live="polite">正在讀取 Voice Hub 模型…</p>
<p class="camera-note">一般回答與看圖共用所選模型。正在回答時，切換會於這輪結束後生效；設定會保留。</p>
</div>'''


def failed(message, status):
    return web.json_response({'error': message}, status=status,
                             headers={'Cache-Control': 'no-store'})


async def voice_model(request):
    if request.method == 'POST':
        if (request.headers.get('Origin') != request.get('trusted_origin', request.app['origin'])
                or request.headers.get('X-Duck-Camera') != '1'):
            return failed('請從這台 Duck 的對話頁切換模型。', 403)
    if request.app['voice_backend'] != 'hub':
        return failed('目前使用 Realtime；此選單只適用於 Voice Hub。', 409)
    payload = None
    if request.method == 'POST':
        try:
            payload = await request.json()
        except (ValueError, UnicodeError):
            return failed('模型設定格式錯誤。', 400)
        if (not isinstance(payload, dict) or set(payload) != {'model'}
                or not isinstance(payload['model'], str) or not 1 <= len(payload['model']) <= 160):
            return failed('模型設定格式錯誤。', 400)
    config = request.app['config']
    url = urlsplit(config.url)
    endpoint = urlunsplit(('https' if url.scheme == 'wss' else 'http', url.netloc,
                          '/api/robots/' + config.robot_id + '/voice-model', '', ''))
    try:
        async with ClientSession(timeout=ClientTimeout(total=5)) as client:
            async with client.request('PUT' if payload else 'GET', endpoint,
                    headers={'Authorization': 'Bearer ' + config.token}, json=payload,
                    allow_redirects=False) as response:
                if response.status != 200:
                    message = {
                        400: 'Hub 不支援此模型，請重新讀取選單。',
                        401: 'Voice Hub 驗證失敗，請檢查板端連線設定。',
                        404: 'Voice Hub 尚未更新模型切換功能。',
                    }.get(response.status, 'Voice Hub 暫時無法儲存或讀取模型，請稍後重新讀取確認。')
                    return failed(message, 400 if response.status == 400 else 502)
                data = await response.json()
                # Return only this small public contract, never registry/device secrets.
                public = {key: data[key] for key in
                          ('models', 'selected_model', 'active_model', 'pending', 'session_online')}
                if payload and public['selected_model'] != payload['model']:
                    return failed('Hub 未確認套用所選模型，請重新讀取確認。', 502)
                return web.json_response(public, headers={'Cache-Control': 'no-store'})
    except (ClientError, OSError, TimeoutError, ValueError, KeyError, TypeError):
        return failed('無法確認 Voice Hub 的模型設定，請稍後重新讀取確認。', 502)


def add_model_routes(app):
    app.router.add_get('/native/voice-model', voice_model)
    app.router.add_post('/native/voice-model', voice_model)
