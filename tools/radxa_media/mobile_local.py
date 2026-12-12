"""Serve local controller assets; retain the robot's shared control lease and APIs."""
import argparse
import asyncio
from pathlib import Path

from aiohttp import ClientSession, ClientTimeout, WSServerHandshakeError, WSMsgType, web
import mobile_remote


def create_app(upstream):
    app = web.Application(middlewares=[mobile_remote.same_origin], client_max_size=800000)

    async def lifecycle(app):
        async with ClientSession(timeout=ClientTimeout(total=None, sock_connect=5)) as session:
            app['http'] = session
            app['sockets'] = set()
            yield

    async def shutdown(app):
        await asyncio.gather(*(ws.close(code=1001, message=b'Local service stopping')
                               for ws in list(app['sockets'])))

    async def proxy(request):
        headers = {'Origin': upstream, 'X-Duck-Mobile': '1', 'X-Duck-Camera': '1'}
        if request.content_type:
            headers['Content-Type'] = request.headers.get('Content-Type', 'application/json')
        url = upstream + request.rel_url.path_qs
        if request.path in {'/ws', '/voice-stream', '/mouth'}:
            # All pages share the board's exclusive lease, including the local page.
            try:
                remote = await app['http'].ws_connect(url, headers=headers, max_msg_size=2**20)
            except WSServerHandshakeError as error:
                return web.Response(status=error.status,
                                    text='Duck 拒絕連線；請確認其他控制頁、手柄與通話已關閉')
            async with remote:
                local = web.WebSocketResponse(heartbeat=30, max_msg_size=2**20)
                await local.prepare(request)
                app['sockets'].add(local)

                async def relay(source, target):
                    async for msg in source:
                        if msg.type == WSMsgType.TEXT:
                            await target.send_str(msg.data)
                        elif msg.type == WSMsgType.BINARY:
                            await target.send_bytes(msg.data)
                        elif msg.type == WSMsgType.ERROR:
                            break

                tasks = [asyncio.create_task(relay(local, remote)),
                         asyncio.create_task(relay(remote, local))]
                try:
                    await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                finally:
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)
                    code = remote.close_code or local.close_code or 1000
                    if code in (1005, 1006, 1015):
                        code = 1011
                    await remote.close()
                    await local.close(code=code)
                    app['sockets'].discard(local)
                return local
        data = await request.read() if request.can_read_body else None
        async with app['http'].request(request.method, url, data=data, headers=headers,
                                       allow_redirects=False) as remote:
            response = web.StreamResponse(status=remote.status, headers={
                'Content-Type': remote.headers.get('Content-Type', 'application/octet-stream'),
                'Cache-Control': 'no-store', 'X-Duck-Local': '1'})
            await response.prepare(request)
            try:
                async for chunk in remote.content.iter_any():
                    await response.write(chunk)
            except (ConnectionResetError, BrokenPipeError):
                pass
            return response

    async def flamingo_page(request):
        return web.FileResponse(Path(__file__).parent / 'assets/flamingo.html',
                                headers={'Cache-Control': 'no-store'})

    app.cleanup_ctx.append(lifecycle)
    app.on_shutdown.append(shutdown)
    app.router.add_get('/', mobile_remote.asset)
    app.router.add_get('/assets/{name}', mobile_remote.asset)
    app.router.add_get('/flamingo', flamingo_page)
    for path in ('/api/status', '/api/flamingo', '/api/laser', '/camera.mjpg',
                 '/duck-mobile-ca.crt', '/ws', '/voice-stream', '/mouth'):
        app.router.add_get(path, proxy)
    for path in ('/api/takeover', '/api/flamingo', '/api/laser',
                 '/api/cruise/{operation:start|heartbeat|stop}', '/api/voice/{operation}'):
        app.router.add_post(path, proxy)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duck', default='192.0.2.10')
    parser.add_argument('--duck-port', type=int, default=8097)
    parser.add_argument('--port', type=int, default=8097)
    args = parser.parse_args()
    web.run_app(create_app(f'http://{args.duck}:{args.duck_port}'),
                host='127.0.0.1', port=args.port, access_log=None)
