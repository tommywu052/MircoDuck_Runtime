"""Routes for the existing phone controller. All motion goes through the board arbiter."""
import asyncio
from aiohttp import ClientTimeout, web


def install(app,voice,nav,upstream):
    app['laser_switching']=False
    app['laser_generation']=0

    async def laser(request):
        if request.method=='GET':
            return web.json_response(await upstream(app,voice,'/native/laser'),
                                     headers={'Cache-Control':'no-store'})
        data=await request.json()
        if not isinstance(data,dict) or data.get('action') not in ('start','stop'):
            raise web.HTTPBadRequest()
        if app['laser_switching']:
            raise RuntimeError('正在切換追蹤模式')
        generation=app['laser_generation']
        app['laser_switching']=True
        try:
            if data['action']=='start' and not data.get('cruise'):
                if (await upstream(app,nav,'/api/state')).get('active'):
                    raise RuntimeError('請先結束目前導航')
                owner=app['owner']
                if owner is not None:
                    await owner.close()
                    async with asyncio.timeout(3):
                        while app['owner'] is not None:
                            await asyncio.sleep(.02)
            if generation!=app['laser_generation']:
                raise RuntimeError('已切回手動')
            async with app['http'].post(voice+'/native/laser',json=data,
                    headers={'Origin':voice,'X-Duck-Camera':'1'},timeout=ClientTimeout(total=15)) as res:
                body=await res.read()
                if generation!=app['laser_generation'] and data['action']=='start':
                    result=await res.json()
                    if not data.get('cruise') and result.get('ok') and result.get('session'):
                        await upstream(app,voice,'/native/laser',dict(action='stop',session=result['session']))
                    raise RuntimeError('已切回手動')
                return web.Response(body=body,status=res.status,content_type=res.content_type)
        finally:
            app['laser_switching']=False

    app.router.add_get('/api/laser',laser)
    app.router.add_post('/api/laser',laser)
