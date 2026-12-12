"""NOOA → existing MicroDuck capabilities → Isaac bridge. Hardware IO absent."""
import argparse
import asyncio
import os
from pathlib import Path
from aiohttp import web
from ooa_bridge import IsaacBridge
from ooa_controller import OOAController
from agent_harness_http import install


def create_app(directory, state, port=19552):
    @web.middleware
    async def loopback(request, handler):
        if request.host not in {f'127.0.0.1:{port}',f'localhost:{port}'}:raise web.HTTPForbidden()
        return await handler(request)
    app=web.Application(middlewares=[loopback],client_max_size=16000)
    app.update(origin=f'http://127.0.0.1:{port}',state=Path(state),
               robot={'id':'isaac','label':'Isaac PhysX · 非實機'},agent_harness_page='ooa-harness.html')
    backend=IsaacBridge(directory)
    install(app,OOAController(app,backend))
    async def image(request):
        if backend.last_image is None:raise web.HTTPNotFound()
        return web.FileResponse(backend.last_image,headers={'Cache-Control':'no-store'})
    app.router.add_get('/agent-harness/image',image)
    async def third_image(request):
        if backend.last_third_image is None:raise web.HTTPNotFound()
        return web.FileResponse(backend.last_third_image,headers={'Cache-Control':'no-store'})
    app.router.add_get('/agent-harness/third-image',third_image)
    async def home(request):raise web.HTTPFound('/agent-harness')
    app.router.add_get('/',home)
    async def watch_stop(application):
        stop=Path(state)/('ooa-dev-'+str(port)+'.stop')
        while not stop.exists():await asyncio.sleep(.5)
        await application.shutdown();await application.cleanup()
        raise web.GracefulExit()
    async def start_watcher(application):
        Path(state).mkdir(parents=True,exist_ok=True)
        application['shutdown_watcher']=asyncio.create_task(watch_stop(application))
    app.on_startup.append(start_watcher)
    return app


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bridge',required=True)
    p.add_argument('--state',default='output/agent-harness/isaac')
    p.add_argument('--port',type=int,default=19552)
    a=p.parse_args()
    os.environ.setdefault('DUCK_NOOA_PROVIDER','inference_hub')
    web.run_app(create_app(a.bridge,a.state,a.port),host='127.0.0.1',port=a.port,access_log=None)
