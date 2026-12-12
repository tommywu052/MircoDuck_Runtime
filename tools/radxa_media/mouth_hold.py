"""Leased LT trigger: native mouth ramp and the gamepad's wheee hold/release."""
import asyncio
from contextlib import suppress
import json
import time

from aiohttp import web, WSMsgType

LEASE_SECONDS=.45
MAX_SECONDS=30


async def mouth_hold(request):
    from app import require_native_origin, disable_capture
    require_native_origin(request)
    lock=request.app['sound_lock']
    if lock.locked():raise web.HTTPConflict(text='小鴨正在播放其他音訊')
    runtime=request.app.get('camera_runtime')
    if not runtime:raise web.HTTPServiceUnavailable()
    async with lock:
        await disable_capture(request.app)
        generation=runtime.generation
        reader,writer=await asyncio.open_unix_connection('/run/robotd.sock')
        ws=web.WebSocketResponse(heartbeat=2,max_msg_size=1024)
        stopped=asyncio.Event()
        tasks=[]
        started=time.monotonic()
        last_hold=started
        identifier=0

        async def command(method, params):
            nonlocal identifier
            identifier+=1
            writer.write((json.dumps({'jsonrpc':'2.0','id':identifier,'method':method,
                                      'params':params})+'\n').encode())
            await writer.drain()
            result=json.loads(await asyncio.wait_for(reader.readline(),.8))
            if result.get('error') or result.get('result',{}).get('accepted') is False:
                raise RuntimeError('控制器尚未允許嘴部或原生音效')

        async def mouth(value):
            await command('robot.mouth', {'open':value})

        def current():
            now=time.monotonic()
            return (not stopped.is_set() and now-last_hold<LEASE_SECONDS
                    and now-started<MAX_SECONDS and runtime.still_current(generation))

        async def inputs():
            nonlocal last_hold
            async for message in ws:
                if message.type!=WSMsgType.TEXT:break
                packet=json.loads(message.data)
                if packet!={'held':True}:break
                last_hold=time.monotonic()
            stopped.set()

        async def ramp():
            while current():
                await mouth(min(1.,.12+(time.monotonic()-started)/2.5))
                await command('robot.sound', {'tag':'wheee','hold':True})
                await asyncio.sleep(.08)

        async def watchdog():
            while current():await asyncio.sleep(.04)

        try:
            await ws.prepare(request)
            first=await ws.receive(timeout=LEASE_SECONDS)
            if first.type!=WSMsgType.TEXT or json.loads(first.data)!={'held':True}:
                return ws
            started=last_hold=time.monotonic()
            await mouth(.12)
            await command('robot.sound', {'tag':'wheee','hold':True})
            await ws.send_json({'ok':True,'state':'holding'})
            tasks=[asyncio.create_task(coro()) for coro in (inputs,ramp,watchdog)]
            done,_=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                if task.exception():raise task.exception()
        except (RuntimeError,ValueError,TimeoutError):
            if ws.prepared and not ws.closed:
                await ws.send_json({'ok':False,'error':'長音已停止，請確認控制器與音訊狀態'})
        finally:
            stopped.set()
            for task in tasks:task.cancel()
            await asyncio.gather(*tasks,return_exceptions=True)
            with suppress(Exception):await command('robot.sound', {'tag':'wheee','hold':False})
            with suppress(Exception):await mouth(0.)
            writer.close()
            with suppress(Exception):await writer.wait_closed()
            if ws.prepared:await ws.close()
    return ws
