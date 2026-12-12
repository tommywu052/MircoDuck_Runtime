"""Serve the handheld UI locally without robot, microphone or cloud connections."""
import argparse
from pathlib import Path
from aiohttp import web

ASSETS = Path(__file__).resolve().parents[1] / 'tools/radxa_media/assets'


def create_app():
    async def index(request):
        return web.FileResponse(ASSETS / 'mobile.html')

    async def disconnected(request):
        raise web.HTTPServiceUnavailable(text='Offline UI preview: no robot connected')

    app = web.Application()
    app.router.add_get('/', index)
    app.router.add_static('/assets/', ASSETS)
    app.router.add_route('*', '/{path:.*}', disconnected)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8098)
    args = parser.parse_args()
    web.run_app(create_app(), host='127.0.0.1', port=args.port, access_log=None)
