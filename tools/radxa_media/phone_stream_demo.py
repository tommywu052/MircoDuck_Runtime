"""Local full-stack browser fixture. Fake Hub, voice detector and Duck hardware.

Real mobile gateway, WebSockets, PhoneStream, AudioWorklet and browser AEC API.
"""
import asyncio
import json
from pathlib import Path
from aiohttp import web
from phone_stream import PhoneStream
from test_phone_stream import StreamingTests, SPEECH
from test_mobile_remote import Gateway


async def main():
    hub=StreamingTests()
    await hub.asyncSetUp()
    await hub.ws.close()
    await hub.session.finished.wait()
    hub.reply_pcm=SPEECH*100
    gateway=Gateway();gateway.demo=True
    await gateway.asyncSetUp()
    sessions=[]
    async def stream(request):
        ws=web.WebSocketResponse();await ws.prepare(request)
        session=PhoneStream(hub.runtime,ws,lambda pcm:any(pcm),mirror=request.query.get('mirror')=='1')
        sessions.append(session)
        await session.run();await ws.close();return ws
    gateway.stream_handler=stream
    # A separate loopback-only test endpoint exposes counts, not microphone PCM.
    from aiohttp.test_utils import TestServer
    async def state(_):
        return web.json_response({'duck_bytes':sum(map(len,hub.duck_pcm)),
            'hub_utterances':len(hub.inputs),'hub_connections':hub.connections,
            'sessions':len(sessions),'closed':sum(s.finished.is_set() for s in sessions),
            'cancel_motion_calls':hub.runtime.cancel_motion.await_count})
    info=web.Application();info.router.add_get('/',state)
    info_server=TestServer(info);await info_server.start_server()
    paths={'url':str(gateway.client.make_url('/')),'state':str(info_server.make_url('/'))}
    path=Path('output/duck_mobile_remote/stream-demo.json')
    path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(paths))
    print(json.dumps(paths),flush=True)
    try:await asyncio.Event().wait()
    finally:
        await gateway.asyncTearDown()
        await info_server.close()
        await hub.asyncTearDown()


if __name__=='__main__':asyncio.run(main())
