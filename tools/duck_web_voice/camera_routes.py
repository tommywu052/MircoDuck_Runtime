"""Same-origin controls for the server-owned head camera conversation."""
import asyncio
from pathlib import Path
from aiohttp import web

HERE = Path(__file__).resolve().parent


async def status(request):
    runtime = request.app.get('camera_runtime')
    value = runtime.status() if runtime else {'configured': False,
        'error': request.app.get('camera_start_error', '尚未設定頭部相機；原網頁語音仍可使用。')}
    joycon = request.app.get('camera_joycon')
    value['joycon_voice'] = joycon.status() if joycon else {'button': 'X', 'fresh': False, 'ready': False}
    return web.json_response(value, headers={'Cache-Control': 'no-store'})


async def action(request):
    if request.headers.get('Origin') != request.get('trusted_origin', request.app['origin']) or request.headers.get('X-Duck-Camera') != '1':
        raise web.HTTPForbidden()
    runtime = request.app.get('camera_runtime')
    if not runtime:
        return web.json_response({'error': '頭部相機尚未啟用'}, status=503)
    try:
        data = await request.json()
        if not isinstance(data, dict):
            raise ValueError('Expected object')
        runtime.command(request.match_info['action'], data)
    except (ValueError, TypeError):
        return web.json_response({'error': '設定無效，休眠秒數需為 5–300。'}, status=400)
    return web.json_response(runtime.status(), headers={'Cache-Control': 'no-store'})


async def frame(request):
    runtime = request.app.get('camera_runtime')
    if not runtime:
        raise web.HTTPServiceUnavailable()
    if request.app['camera_frame_lock'].locked():
        raise web.HTTPTooManyRequests()
    async with request.app['camera_frame_lock']:
        try:
            jpeg = await runtime.device.snapshot()
        except Exception:
            raise web.HTTPBadGateway(text='相機畫面暫時不可用') from None
    return web.Response(body=jpeg, content_type='image/jpeg', headers={'Cache-Control': 'no-store'})


async def page(request):
    panel = (HERE/'assets/camera-panel.html').read_text(encoding='utf-8')
    html = '''<!doctype html><html lang="zh-Hant"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Duck 頭部相機對話</title><link rel="icon" href="data:,"><link rel="stylesheet" href="/voice/camera.css">
<body><main><p><a href="/">← 返回 Duck 控制頁</a></p>'''+panel+'''
</main><script src="/voice/camera.js"></script></body></html>'''
    return web.Response(text=html, content_type='text/html', headers={'Cache-Control': 'no-store', 'X-Frame-Options': 'DENY'})


def install(app):
    from camera_bridge import CameraBridge, control_socket
    app['camera_bridge'] = CameraBridge()
    app['camera_frame_lock'] = asyncio.Lock()
    app.router.add_get('/voice/camera', page)
    app.router.add_get('/voice/camera/status', status)
    app.router.add_get('/voice/camera/frame', frame)
    app.router.add_get('/voice/camera/control', control_socket)
    app.router.add_post('/voice/camera/{action}', action)
