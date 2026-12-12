"""Bounded local RPC; never simulates HID or takes control from the operator."""
import asyncio
import json
import os
from pathlib import Path
import socket
import time
import uuid

SOCKET='/home/arduino/ArduinoApps/xgoduck_runtime_arduino-9dc3678/data/joycon-voice-actions.sock'


async def request(args,context=None,current=lambda:True,path=None):
    path=Path(path or os.environ.get('DUCK_VOICE_ACTION_SOCKET',SOCKET))
    token=uuid.uuid4().hex
    client=path.parent/('va-'+token+'.sock')
    sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
    sock.setblocking(False)
    sent=False;done=False
    def send(kind,**fields):
        sock.sendto(json.dumps({'id':token,'at':time.monotonic(),'kind':kind,**fields}).encode(),str(path))
    try:
        sock.bind(str(client));os.chmod(client,0o600)
        if not current():return {'ok':False,'state':'cancelled','error':'對話已中止'}
        send('action',args=args,context=context);sent=True
        loop=asyncio.get_running_loop();start=time.monotonic();accepted=False
        while current():
            if time.monotonic()-start>(22 if accepted else 1):
                return {'ok':False,'state':'unconfirmed','error':'板上動作回報逾時；已送出取消，不自動重試'}
            if accepted:send('lease')
            try:data=await asyncio.wait_for(loop.sock_recv(sock,8192),.1)
            except asyncio.TimeoutError:continue
            result=json.loads(data)
            if not isinstance(result,dict) or result.get('id')!=token:continue
            if result.get('state')=='accepted':accepted=True;continue
            done=True;return result
        return {'ok':False,'state':'cancelled','error':'對話已中止'}
    except (OSError,ValueError) as exc:
        return {'ok':False,'state':'unavailable' if not sent else 'unconfirmed',
                'error':'板上語音動作連線不可用；不自動重試','detail':type(exc).__name__}
    finally:
        if sent and not done:
            try:send('cancel')
            except OSError:pass
        sock.close()
        # A failed bind in a read-only service namespace never created a socket.
        # Cleanup must not replace the useful failure reply or cancellation.
        try:client.unlink(missing_ok=True)
        except OSError:pass


async def execute(runtime,args,generation):
    # Status is read-only: only this discovery step may fall back to the existing
    # browser route. Never retry an ambiguous motor request on another path.
    current=lambda:runtime.still_current(generation)
    state=await request({'action':'status'},current=current)
    if not current():return {'ok':False,'error':'對話已中止'}
    if state.get('ok') and state.get('control_source')=='joycon':
        if args['action']=='status':return state
        if not runtime.action_context:
            return {'ok':False,'error':'缺少新鮮的手把語音授權；放開按鍵與搖桿後重新說一次'}
        return await request(args,context=runtime.action_context,current=current)
    if runtime.bridge and runtime.bridge.connected:
        return await runtime.bridge.execute(args,generation)
    if args['action']=='status' and state.get('ok'):return state
    return {'ok':False,'error':'請先用 Joy-Con 手動啟用，或連接原控制頁並開啟語音控制；語音不會自行上力'}
