"""Relay camera tool calls to one existing browser controller, never servo IO."""
import asyncio
import secrets
import time
from aiohttp import web, WSMsgType


class CameraBridge:
    def __init__(self):
        self.ws = None
        self.pending = {}
        self.actions = False

    @property
    def connected(self):
        return self.ws is not None and not self.ws.closed

    async def emit(self, message):
        if self.connected:
            try:
                await self.ws.send_json(message)
            except (OSError, ConnectionError):
                pass

    def cancel(self):
        for future in self.pending.values():
            if not future.done():
                future.set_result({'ok': False, 'error': '控制頁已離線或對話已中止'})

    async def execute(self, args, generation):
        from server import validate_action, normalize_action
        args = validate_action(normalize_action(args))
        if not self.connected:
            return {'ok': False, 'error': '請開啟原 Duck 控制頁並連接「頭部 ESP 相機」模式，才能執行動作'}
        if args['action'] != 'status' and not self.actions:
            return {'ok': False, 'error': '原控制頁的「語音控制 Duck」尚未開啟'}
        call_id = secrets.token_hex(12)
        future = asyncio.get_running_loop().create_future()
        self.pending[call_id] = future
        try:
            await self.emit({'type': 'tool', 'id': call_id, 'generation': generation,
                'expires_at': int(time.time()*1000)+3000, 'args': args})
            return await asyncio.wait_for(future, 5)
        except asyncio.TimeoutError:
            return {'ok': False, 'error': '控制頁回報逾時；不自動重試'}
        finally:
            self.pending.pop(call_id, None)


async def control_socket(request):
    if request.headers.get('Origin') != request.app['origin']:
        raise web.HTTPForbidden()
    runtime = request.app.get('camera_runtime')
    if not runtime:
        raise web.HTTPServiceUnavailable(text='Head camera unavailable')
    bridge = request.app['camera_bridge']
    if bridge.connected:
        raise web.HTTPConflict(text='已有相機控制頁連線，請先在該頁結束連線')
    ws = web.WebSocketResponse(heartbeat=10, max_msg_size=16384)
    await ws.prepare(request)
    bridge.ws, bridge.actions = ws, False
    await ws.send_json({'type': 'ready', 'generation': runtime.generation,
        'camera': True, 'style': runtime.style, 'strength': runtime.strength,
        'interjections': runtime.interjections})
    try:
        async for message in ws:
            if message.type != WSMsgType.TEXT:
                continue
            try:
                data = message.json()
                if not isinstance(data, dict):
                    raise ValueError('Invalid camera command')
                kind = data.get('type')
                if kind == 'tool_result':
                    future = bridge.pending.get(data.get('id'))
                    result = data.get('result')
                    if future and not future.done() and isinstance(result, dict):
                        future.set_result(result)
                elif kind == 'options':
                    bridge.actions = data.get('actions') is True
                    runtime.command('settings', {k: data[k] for k in ('style','strength','interjections') if k in data})
                elif kind in ('wake', 'sleep', 'disable', 'describe'):
                    runtime.command(kind)
                elif kind == 'cancel':
                    runtime.command('wake')  # invalidate queued response and motion; remain awake
                elif kind == 'local_action':
                    runtime.queue_action(data.get('args'))
                elif kind == 'text':
                    # Audio is the camera mode's input; don't silently drop typed text.
                    await ws.send_json({'type': 'error', 'text': '頭部相機模式請直接說話；文字輸入可切回手機／電腦模式。'})
            except (ValueError, TypeError, KeyError):
                await ws.send_json({'type': 'error', 'text': '相機設定或指令格式無效。'})
    finally:
        if bridge.ws is ws:
            bridge.cancel()
            bridge.ws, bridge.actions = None, False
    return ws
