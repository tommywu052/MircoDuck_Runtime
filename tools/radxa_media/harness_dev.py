"""Hardware-free controller preview, bound to localhost only."""
import argparse
import os
from pathlib import Path
from aiohttp import web
from agent_harness_http import install, PANEL

def create_dev_app(state, port=19550):
    @web.middleware
    async def loopback(request, handler):
        if request.host not in {f'127.0.0.1:{port}', f'localhost:{port}'}:
            raise web.HTTPForbidden()
        return await handler(request)
    app = web.Application(middlewares=[loopback], client_max_size=8000)
    app.update(state=Path(state), robot={'id': 'dev', 'label': '本機開發預覽 · 無硬體'},
               origin=f'http://127.0.0.1:{port}')
    install(app)
    async def home(request):
        return web.Response(text='<html lang="zh-Hant"><meta charset="utf-8"><title>Harness 開發預覽</title><h1>MicroDuck 開發預覽 · 無硬體</h1>'+PANEL, content_type='text/html')
    app.router.add_get('/', home)
    async def robot_status(request):
        return web.json_response({'current':app['robot'], 'robots':{}})
    app.router.add_get('/native/robots', robot_status)
    return app

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=19550)
    parser.add_argument('--state', default='output/agent-harness/dev')
    parser.add_argument('--inference-hub', action='store_true', help='Reuse server-side Inference Hub configuration')
    args = parser.parse_args()
    if args.inference_hub:
        os.environ['DUCK_NOOA_PROVIDER'] = 'inference_hub'
    web.run_app(create_dev_app(args.state, args.port), host='127.0.0.1', port=args.port, access_log=None)
