"""Isolated browser verification fixture. Never connects to a robot or cloud."""
import asyncio
import base64
import copy
import json
import math
from pathlib import Path
import struct
from aiohttp import web, WSMsgType
from server import create_app, validate_action

BASE = Path(__file__).resolve().parents[2] / 'output/duck_web_voice/baseline'
status = json.loads((BASE / 'status.json').read_text(encoding='utf-8'))
status.update(mode='off', enabled=False, last_error='', active_model=None)
records = []


async def mock(request):
    path = request.path
    if path == '/api/status': return web.json_response(status)
    if path == '/api/test-records': return web.json_response(records[-1000:])
    if request.method == 'POST':
        body = await request.json(); records.append({'path': path, 'body': body})
        if path == '/api/mode':
            status.update(mode=body['mode'], enabled=body['mode'] in ('hold', 'policy'))
            status['recovery'].update(active=body['mode'] in ('shadow', 'policy'), phase='walk')
            status['sitstand']['active'] = False
        elif path == '/api/command':
            status['head'] = body['head'];status['mouth'] = body['mouth'];status['command'] = body['twist']
        elif path == '/api/sitstand':
            status['sitstand'].update(active=True, target=body['posture'], can_return_walk=body['posture']=='stand')
        return web.json_response({'ok': True, 'accepted': True, 'preview': status['mode']=='shadow'})
    name = 'index.html' if path == '/' else path.lstrip('/')
    if name in ['index.html', 'app.js', 'heartbeat.js', 'trace-status.js', 'style.css', 'actions.css']:
        return web.FileResponse(BASE / name)
    raise web.HTTPNotFound()


async def mock_voice(request):
    ws=web.WebSocketResponse();await ws.prepare(request)
    await ws.send_json({'type':'ready'})
    epoch=0
    async for msg in ws:
        if msg.type==WSMsgType.BINARY: continue
        if msg.type!=WSMsgType.TEXT: continue
        data=json.loads(msg.data)
        if data['type']=='text':
            epoch+=1;await ws.send_json({'type':'interrupt','generation':epoch})
            text=data['text']
            if text in ('audio','long_audio','pulsed_audio'):
                length=24000 if text=='audio' else 4800
                for packet in range(1 if text=='audio' else 75):
                    audio=b''.join(struct.pack('<h',int(8000*math.sin(2*math.pi*330*i/24000))
                        if text!='pulsed_audio' or (packet*length+i)%6000<3600 else 0) for i in range(length))
                    await ws.send_json({'type':'audio','audio':base64.b64encode(audio).decode(),'item_id':'demo-audio','content_index':0,'generation':epoch})
                await ws.send_json({'type':'transcript','role':'assistant','text':'測試音訊與嘴型。','delta':True})
            else:
                args=validate_action(json.loads(text)) if text.startswith('{') else ({'action':text} if text in ['nod','shake','tilt','sing','sit','stand','walk','hold','stop','status','pick','roulade'] else {'action':'look','direction':'left'})
                await ws.send_json({'type':'tool','id':'demo-'+str(epoch),'generation':epoch,'args':args})
        elif data['type']=='tool_result': records.append({'tool_result':data})
        elif data['type']=='truncate': records.append({'truncate':data})
        elif data['type']=='cancel':
            epoch+=1;await ws.send_json({'type':'interrupt','generation':epoch})
    return ws


async def main():
    board=web.Application();board.router.add_route('*','/{path:.*}',mock)
    board_runner=web.AppRunner(board);await board_runner.setup();await web.TCPSite(board_runner,'127.0.0.1',19529).start()
    app=create_app('http://127.0.0.1:19529',{'AZURE_OPENAI_ENDPOINT':'mock','AZURE_OPENAI_API_KEY':'mock','AZURE_OPENAI_DEPLOYMENT_NAME':'DEMO — no robot / no cloud'},19530,voice_handler=mock_voice)
    app['demo']=True
    runner=web.AppRunner(app);await runner.setup();await web.TCPSite(runner,'127.0.0.1',19530).start()
    print('Isolated demo http://127.0.0.1:19530',flush=True)
    try: await asyncio.Event().wait()
    finally: await runner.cleanup();await board_runner.cleanup()


if __name__=='__main__': asyncio.run(main())
