"""Harness UI/routes, shared by Duck UI and hardware-free dev preview."""
from pathlib import Path
import os
from aiohttp import web
from agent_harness import HarnessController, HarnessError

PANEL = '''<section id="agent-harness-entry"><h2>Agent Harness Mode · NOOA</h2>
<p>椅子接近任務：觀察 → 量測 → 分段接近 → 驗證。原有網頁控制繼續使用。</p>
<p><a href="/agent-harness">開啟 Agent Harness Mode controller</a> · 真實模型決策＋模擬工具／實機僅觀察</p></section>'''

def response(value, status=200):
    return web.json_response(value, status=status, headers={'Cache-Control': 'no-store'})

async def status(request):
    return response(request.app['agent_harness'].status())

async def control(request):
    if (request.headers.get('Origin') != request.get('trusted_origin', request.app['origin']) or
            request.headers.get('X-Duck-Camera') != '1'):
        raise web.HTTPForbidden()
    controller = request.app['agent_harness']
    try:
        data = await request.json()
        if not isinstance(data, dict):
            raise ValueError('參數必須是物件')
        if request.match_info['operation'] == 'cancel':
            if data:
                raise ValueError('取消不接受額外參數')
            return response(await controller.cancel())
        if request.match_info['operation'] == 'scene':
            if set(data)!={'scenario'} or not hasattr(controller,'load_scene'):raise ValueError('場景操作無效')
            return response(await controller.load_scene(data['scenario']))
        if set(data) != {'text', 'mode', 'scenario'}:
            raise ValueError('任務參數無效')
        return response(await controller.start(**data), 202)
    except (ValueError, TypeError):
        return response({'error': '任務參數無效'}, 400)
    except HarnessError as error:
        return response({'error': str(error)}, 409)

async def page(request):
    return web.FileResponse(Path(__file__).with_name(request.app.get('agent_harness_page','agent-harness.html')), headers={'Cache-Control': 'no-store'})

async def asset(request):
    return web.FileResponse(Path(__file__).with_name('agent-harness.js'), headers={'Cache-Control': 'no-store'})

def install(app, controller=None):
    if controller is None and os.environ.get('DUCK_OOA_ISAAC_BRIDGE'):
        from ooa_bridge import IsaacBridge
        from ooa_controller import OOAController
        backend=IsaacBridge(os.environ['DUCK_OOA_ISAAC_BRIDGE'])
        controller=OOAController(app,backend)
        app['agent_harness_page']='ooa-harness.html'
        async def image(request):
            if backend.last_image is None:raise web.HTTPNotFound()
            return web.FileResponse(backend.last_image,headers={'Cache-Control':'no-store'})
        app.router.add_get('/agent-harness/image',image)
        async def third_image(request):
            if backend.last_third_image is None:raise web.HTTPNotFound()
            return web.FileResponse(backend.last_third_image,headers={'Cache-Control':'no-store'})
        app.router.add_get('/agent-harness/third-image',third_image)
    app['agent_harness'] = controller if controller is not None else HarnessController(app)
    app.router.add_get('/agent-harness', page)
    app.router.add_get('/agent-harness.js', asset)
    app.router.add_get('/agent-harness/status', status)
    app.router.add_post('/agent-harness/{operation:start|cancel|scene}', control)
    async def close(application):
        await application['agent_harness'].close()
    app.on_cleanup.append(close)
