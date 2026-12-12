"""A small web entry point that adds voice settings to the native webd tabs."""
import asyncio
import math
from html import escape
from pathlib import Path
from urllib.parse import urlsplit

from aiohttp import ClientError, ClientSession, ClientTimeout, WSMsgType, web
from yarl import URL

from board_web_access import board_only

UPSTREAM = 'http://127.0.0.1:18090'
HOP = {'connection', 'keep-alive', 'proxy-authenticate', 'proxy-authorization',
       'te', 'trailer', 'transfer-encoding', 'upgrade', 'content-length'}


def add_tab(html):
    if 'data-duck-conversation-tab' not in html:
        html = html.replace('</nav>', '<a href="/conversation" data-duck-conversation-tab>對話設定</a></nav>', 1)
    if 'id="duck-temperature"' not in html:
        html = html.replace('</nav>', '</nav>' + TEMPERATURE_PANEL, 1)
    return html


TEMPERATURE_PANEL = '''
<div id="duck-temperature" role="status" style="padding:8px 12px;border:1px solid currentColor;border-radius:8px;font-variant-numeric:tabular-nums">
主板溫度 <strong id="duck-temperature-value">讀取中…</strong>
<small id="duck-temperature-note">每 3 秒更新</small></div>
<script>(() => {
  const value = document.getElementById('duck-temperature-value');
  const note = document.getElementById('duck-temperature-note');
  async function update() {
    if (!document.hidden) {
      try {
        const response = await fetch('/duck/temperature', {cache:'no-store', signal:AbortSignal.timeout(2500)});
        if (!response.ok) throw Error('unavailable');
        const data = await response.json();
        if (!data.available || !Number.isFinite(data.soc_c)) throw Error('unavailable');
        value.textContent = data.soc_c.toFixed(1) + ' °C';
        note.textContent = 'SoC · ' + new Date().toLocaleTimeString() + ' 更新';
      } catch (_) {
        value.textContent = '無法讀取';
        note.textContent = '等待下次更新';
      }
    }
    setTimeout(update, 3000);
  }
  update();
})();</script>'''


def read_temperature(root=Path('/sys/class/thermal')):
    zones = {}
    for zone in root.glob('thermal_zone*'):
        try:
            name = (zone / 'type').read_text().strip()
            value = float((zone / 'temp').read_text().strip()) / 1000
            if math.isfinite(value) and -40 <= value <= 150:
                zones[name] = round(value, 1)
        except (OSError, ValueError):
            continue
    soc = zones.get('soc-thermal')
    if soc is None:
        soc = next((v for k, v in zones.items() if 'cpu' in k.lower()), None)
    return {'available': soc is not None, 'soc_c': soc, 'zones_c': zones}


async def temperature(request):
    return web.json_response(await asyncio.to_thread(read_temperature),
                             headers={'Cache-Control': 'no-store'})


def conversation_page(host):
    hostname = urlsplit('http://' + host).hostname
    frame = 'http://' + hostname + ':19543/#camera-voice-panel'
    return '''<!doctype html><html lang="zh-Hant"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OpenMicroDuck · 對話設定</title><link rel="stylesheet" href="/style.css">
<style>body{margin:0}main{max-width:none;margin:0;padding:12px 16px 0}
header{flex-wrap:wrap}nav{flex-wrap:wrap}iframe{display:block;width:100%;height:calc(100dvh - 125px);min-height:480px;border:0}
.conversation-note{margin:0 0 8px;font-size:13px}</style>
<main><header><div><small>局域网控制</small><h1>OpenMicroDuck</h1></div>
<nav><a href="/">控制</a><a href="/calibrate">标定</a><a href="/servo">舵机</a>
<a href="/logs">日志</a><a href="/conversation" aria-current="page" data-duck-conversation-tab>對話設定</a></nav>
</header><p class="conversation-note">設定儲存在本台小鴨。開啟分頁不會自動開始對話。
<a href="'''+escape(frame, quote=True)+'''" target="_blank" rel="noopener">獨立開啟對話頁</a></p>
<iframe title="小鴨對話設定" src="'''+escape(frame, quote=True)+'''"></iframe></main></html>'''


async def websocket(request):
    headers = {key: value for key, value in request.headers.items()
               if key.lower() not in HOP and not key.lower().startswith('sec-websocket-')}
    try:
        upstream = await request.app['session'].ws_connect(
            URL(UPSTREAM + request.raw_path, encoded=True), headers=headers)
    except Exception:
        raise web.HTTPBadGateway(text='Native control service is unavailable') from None
    downstream = web.WebSocketResponse()
    await downstream.prepare(request)
    pair = (upstream, downstream)
    request.app['websockets'].add(pair)

    async def relay(source, target):
        async for message in source:
            if message.type == WSMsgType.TEXT:
                await target.send_str(message.data)
            elif message.type == WSMsgType.BINARY:
                await target.send_bytes(message.data)
            elif message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                break

    tasks = [asyncio.create_task(relay(upstream, downstream)),
             asyncio.create_task(relay(downstream, upstream))]
    try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await upstream.close()
        await downstream.close()
        request.app['websockets'].discard(pair)
    return downstream


async def proxy(request):
    if request.path == '/conversation' and request.method == 'GET':
        return web.Response(text=add_tab(conversation_page(request.host)), content_type='text/html',
                            headers={'Cache-Control': 'no-store'})
    if request.headers.get('Upgrade', '').lower() == 'websocket':
        return await websocket(request)
    headers = {key: value for key, value in request.headers.items() if key.lower() not in HOP}
    headers['Accept-Encoding'] = 'identity'
    try:
        async with request.app['session'].request(request.method,
                URL(UPSTREAM + request.raw_path, encoded=True), headers=headers,
                data=await request.read(), allow_redirects=False) as response:
            outgoing = {key: value for key, value in response.headers.items() if key.lower() not in HOP}
            if response.content_type == 'text/html':
                html = add_tab(await response.text())
                outgoing.pop('etag', None)
                outgoing.pop('ETag', None)
                return web.Response(body=html.encode('utf-8'), status=response.status, headers=outgoing)
            result = web.StreamResponse(status=response.status, headers=outgoing)
            await result.prepare(request)
            async for chunk in response.content.iter_chunked(65536):
                await result.write(chunk)
            await result.write_eof()
            return result
    except (ClientError, ConnectionError, asyncio.TimeoutError):
        raise web.HTTPBadGateway(text='Native control service is unavailable') from None


async def close_sockets(app):
    sockets = [socket for pair in tuple(app['websockets']) for socket in pair]
    if sockets:
        try:
            await asyncio.wait_for(asyncio.gather(*(socket.close() for socket in sockets),
                                                 return_exceptions=True), 2)
        except asyncio.TimeoutError:
            pass


async def lifecycle(app):
    async with ClientSession(timeout=ClientTimeout(total=None, connect=5), auto_decompress=False) as session:
        app['session'] = session
        yield


def create_app():
    app = web.Application(middlewares=[board_only], client_max_size=16*1024*1024)
    app.update(origin='http://127.0.0.1:8090', hosts={'127.0.0.1:8090', 'localhost:8090'})
    app['websockets'] = set()
    app.on_shutdown.append(close_sockets)
    app.cleanup_ctx.append(lifecycle)
    app.router.add_get('/duck/temperature', temperature)
    app.router.add_route('*', '/{path:.*}', proxy)
    return app


if __name__ == '__main__':
    web.run_app(create_app(), host='0.0.0.0', port=8090, access_log=None, shutdown_timeout=3)
