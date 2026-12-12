"""Phone gamepad gateway. Fixed upstreams, exclusive input lease and deadman stop."""
import asyncio
import contextlib
import json
import math
import logging
import re
from pathlib import Path
import time
try:
    from nooa_modes import OwnedMode
except ModuleNotFoundError as error:
    if error.name!='nooa_modes':raise
    OwnedMode=None  # Older handheld-only installations omit the optional adapter.

from aiohttp import ClientError, ClientSession, ClientTimeout, WSMsgType, web

HERE = Path(__file__).resolve().parent
NATIVE = 'http://127.0.0.1:18090'
VOICE = 'http://127.0.0.1:19543'
AUTOD = 'http://127.0.0.1:8096'
NAV = 'http://127.0.0.1:8093'
ZERO = {'vx': 0., 'vy': 0., 'vyaw': 0.}
SKILLS = {'vertical_hop', 'replica_hop_c7', 'replica_hop_c1', 'replica_hop', 'headstand_capture', 'headstand_sustain', 'headstand_crown', 'headstand_brake', 'headstand', 'roulade', 'tumble', 'march', 'sit_toggle', 'kick_left', 'kick_right', 'ground_pick',
          'soma_step', 'soma_bow'}
LOG = logging.getLogger('duck.mobile.control')


@web.middleware
async def same_origin(request, handler):
    navigation = (request.method == 'GET' and request.path in ('/', '/index.html', '/flamingo', '/duck-mobile-ca.crt')
                  and request.headers.get('Sec-Fetch-Mode') == 'navigate'
                  and request.headers.get('Sec-Fetch-Dest') == 'document')
    if request.headers.get('Origin') not in (None, f'{request.scheme}://{request.host}'):
        raise web.HTTPForbidden(text='請從本機遙控頁操作')
    if request.headers.get('Sec-Fetch-Site') == 'cross-site' and not navigation:
        raise web.HTTPForbidden()
    if request.method != 'GET' and request.headers.get('X-Duck-Mobile') != '1':
        raise web.HTTPForbidden()
    try:
        return await handler(request)
    except RuntimeError as error:
        raise web.HTTPConflict(text=str(error)) from None
    except (ClientError, asyncio.TimeoutError):
        raise web.HTTPBadGateway(text='Duck 服務暫時無法連線') from None


async def asset(request):
    name = request.match_info.get('name', 'mobile.html')
    if name not in ('mobile.html', 'mobile.css', 'mobile.js', 'mobile-worklet.js', 'mobile-call.js', 'mobile-stream-worklet.js', 'mobile-laser.js',
                   'controller-bg.jpg', 'pose-sit.png', 'pose-reach.png', 'pose-walk.png',
                   'pose-roll.png', 'pose-stand.png'):
        raise web.HTTPNotFound()
    return web.FileResponse(HERE / 'assets' / name, headers={'Cache-Control': 'no-store'})


async def certificate(request):
    path = Path('/etc/duck-mobile/duck-mobile-ca.crt')
    if not path.exists():
        raise web.HTTPNotFound(text='尚未安裝 HTTPS 憑證')
    return web.FileResponse(path, headers={'Content-Type': 'application/x-x509-ca-cert'})


async def upstream_json(app, base, path, data=None):
    headers = {'Origin': base, 'X-Duck-Camera': '1', 'Content-Type': 'application/json'}
    if data is not None and base in (AUTOD, NAV):
        async with app['http'].get(base+'/',timeout=ClientTimeout(total=4)) as page:
            match = re.search(r"const token\s*=\s*['\"]([a-f0-9]{24,128})['\"]", await page.text())
        if not match:
            raise RuntimeError('無法取得巡航控制驗證碼')
        headers['X-Control-Token'] = match[1]
    async with app['http'].request('GET' if data is None else 'POST', base + path,
                                       json=data, headers=headers, timeout=ClientTimeout(total=20 if path=='/native/action' else 15 if path=='/native/laser' else 6)) as r:
        result = await r.json()
        if r.status >= 400:
            raise RuntimeError(result.get('error', 'Duck 服務拒絕操作'))
        return result


async def idle(app, *, manual=False):
    if app.get('laser_switching'):
        raise RuntimeError('正在切換追蹤模式')
    autod,nav,s=await asyncio.gather(upstream_json(app,AUTOD,'/api/state'),
                                      upstream_json(app,NAV,'/api/state'),
                                      upstream_json(app,VOICE,'/voice/camera/status'))
    if autod.get('active') or nav.get('active'):
        raise RuntimeError('自主巡航正在執行，請先按「接管手動」')
    if (s.get('visual_game') or {}).get('state') in ('starting','active'):
        raise RuntimeError('視覺追蹤中，請先停止追蹤或接管手動')
    if s.get('mode') not in (None, 'disabled'):
        raise RuntimeError('Duck 麥克風對話中，請先按「接管手動」')
    if s.get('radxa_motion', {}).get('pad_connected'):
        raise RuntimeError('請先關閉實體手柄，避免同時控制')
    backup = s.get('radxa_motion', {}).get('voice_backup') or {}
    if manual and (backup.get('ready') or backup.get('preparing')):
        # Native web commands bypass the pad arbiter. Explicitly release the
        # detached voice zero-speed writer before handing it a manual command.
        result = await upstream_json(app, VOICE, '/native/stop', {})
        if not result.get('ok'):
            raise RuntimeError('語音控制尚未釋放，請重新接管手動')
    return s,autod


async def status(request):
    results = await asyncio.gather(
        upstream_json(request.app, VOICE, '/voice/camera/status'),
        upstream_json(request.app, AUTOD, '/api/state'), return_exceptions=True)
    return web.json_response({k: ({'error': str(v)} if isinstance(v, Exception) else v)
                              for k, v in zip(('voice', 'autod'), results)} | {'bounded_move_ms':200,'near_pulse_ms':100,'control_snapshot':1,'image_range_filter':1,'head_sweep':1})


async def takeover(request):
    request.app['laser_generation']+=1
    await upstream_json(request.app, VOICE, '/voice/camera/disable', {})
    for base in (AUTOD, NAV):
        await upstream_json(request.app, base, '/api/stop', {})
    await upstream_json(request.app, VOICE, '/native/stop', {})
    async with asyncio.timeout(15):
        while request.app['laser_switching']:
            await asyncio.sleep(.02)
    await idle(request.app)
    return web.json_response({'ok': True})


async def cruise(request):
    operation = request.match_info['operation']
    if operation == 'start':
        owner = request.app['owner']
        if owner is not None:
            await owner.close()
            async with asyncio.timeout(3):
                while request.app['owner'] is not None:
                    await asyncio.sleep(.02)
        await idle(request.app)
        data = {'seconds':60, 'radius':1.5, 'mode':'unlocalized', 'showcase':True}
    elif operation == 'heartbeat':
        data = await request.json()
        if not isinstance(data, dict) or set(data) != {'id', 'lease'}:
            raise web.HTTPBadRequest()
    else:
        data = {}
    try:
        return web.json_response(await upstream_json(request.app, AUTOD, '/api/'+operation, data))
    except RuntimeError as error:
        raise web.HTTPConflict(text=str(error)) from None


async def voice_proxy(request):
    paths = {'audio': '/native/phone-audio', 'disable': '/voice/camera/disable',
             'wake': '/voice/camera/wake', 'describe': '/voice/camera/describe',
             'sound': '/native/sound', 'obstacle': '/native/obstacle'}
    path = paths.get(request.match_info['operation'])
    operation=request.match_info['operation']
    if operation in ('song','sleep','tof-start','tof-poll'):
        data=await request.json()
        if operation=='song':
            if not isinstance(data,dict) or set(data)!={'song'} or data['song'] not in ('wistful','little_bee','two_tigers'):
                raise web.HTTPBadRequest(text='未知曲目')
            return web.json_response(await upstream_json(request.app,VOICE,'/native/action',{'action':'sing',**data}))
        if data!={}:raise web.HTTPBadRequest(text='不接受額外參數')
        route={'sleep':'/voice/camera/sleep','tof-start':'/native/tof/start','tof-poll':'/native/tof/poll'}[operation]
        return web.json_response(await upstream_json(request.app,VOICE,route,{}))
    if not path:
        raise web.HTTPNotFound()
    headers = {'Origin': VOICE, 'X-Duck-Camera': '1',
               'Content-Type': request.content_type}
    async with request.app['http'].post(VOICE + path, data=await request.read(), headers=headers,
                                       timeout=ClientTimeout(total=100)) as r:
        return web.Response(body=await r.read(), status=r.status, content_type=r.content_type)


async def camera(request):
    # The phone viewer owns capture until it closes the stream.
    async with request.app['http'].get(VOICE + '/camera/stream.mjpg?continuous=1') as r:
        if r.status != 200:
            raise web.HTTPBadGateway(text='相機暫時無法開啟')
        result = web.StreamResponse(headers={'Content-Type': r.headers['Content-Type'],
                                             'Cache-Control': 'no-store'})
        await result.prepare(request)
        async for chunk in r.content.iter_chunked(16384):
            await result.write(chunk)
        return result


async def mouth_hold_proxy(request):
    owner=request.app['owner']
    if owner is None:raise web.HTTPConflict(text='請先接管手動控制')
    await idle(request.app)
    async with request.app['http'].ws_connect(VOICE+'/native/mouth-hold',
            headers={'Origin':VOICE,'X-Duck-Camera':'1'}) as upstream:
        downstream=web.WebSocketResponse(heartbeat=2,max_msg_size=1024)
        await downstream.prepare(request)

        async def relay(source,target):
            async for message in source:
                if message.type!=WSMsgType.TEXT:break
                await target.send_str(message.data)

        async def owner_watch():
            while request.app['owner'] is owner and not owner.closed:
                await asyncio.sleep(.05)

        tasks=[asyncio.create_task(coro) for coro in (
            relay(downstream,upstream),relay(upstream,downstream),owner_watch())]
        try:await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in tasks:task.cancel()
            await asyncio.gather(*tasks,return_exceptions=True)
            await upstream.close()
            await downstream.close()
        return downstream


async def phone_stream_proxy(request):
    if request.headers.get('Origin') != f'{request.scheme}://{request.host}':
        raise web.HTTPForbidden()
    owner = request.app['owner']
    if owner is None or owner.closed:
        raise web.HTTPConflict(text='請先接管手動控制')
    await idle(request.app)
    mirror = request.query.get('mirror','1')
    if mirror not in ('0','1'):
        raise web.HTTPBadRequest()
    async with request.app['http'].ws_connect(VOICE+'/native/phone-stream?mirror='+mirror,
            headers={'Origin': VOICE, 'X-Duck-Camera': '1'}, max_msg_size=32768) as upstream:
        # Match the voice service's 5-second pong allowance. The independent
        # 3-second PCM watchdog still ends calls whose microphone stops.
        downstream = web.WebSocketResponse(heartbeat=10, max_msg_size=9600)
        await downstream.prepare(request)
        started = time.monotonic()
        stats = {side:{'messages':0, 'last_data':started} for side in ('browser','voice')}

        async def relay(source, target, side):
            while True:
                message = await source.receive()
                if message.type == WSMsgType.TEXT:
                    await target.send_str(message.data)
                elif message.type == WSMsgType.BINARY:
                    await target.send_bytes(message.data)
                else:
                    stats[side]['close_type'] = message.type.name
                    if message.type == WSMsgType.CLOSE:
                        stats[side]['close_code'] = message.data
                        # Only persist our fixed browser reason labels.
                        reason = message.extra or ''
                        if re.fullmatch(r'browser:[a-z_]{1,40}', reason):
                            stats[side]['reason'] = reason
                    break
                stats[side]['messages'] += 1
                stats[side]['last_data'] = time.monotonic()

        async def owner_watch():
            while request.app['owner'] is owner and not owner.closed:
                await asyncio.sleep(.05)

        tasks = [asyncio.create_task(coro,name=name) for name,coro in (
            ('browser',relay(downstream, upstream,'browser')),
            ('voice',relay(upstream, downstream,'voice')), ('control_owner',owner_watch()))]
        ended = []
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            ended = [task.get_name() for task in done]
            for task in done:
                task.result()
        finally:
            now = time.monotonic()
            for side, socket in (('browser',downstream),('voice',upstream)):
                stats[side]['data_age_s'] = round(now-stats[side].pop('last_data'),3)
                stats[side]['socket_code'] = socket.close_code
                stats[side]['error_type'] = type(socket.exception()).__name__ if socket.exception() else None
            LOG.warning('phone_transport_closed peer=%s duration=%.2f ended=%s detail=%s',
                        request.remote,now-started,ended,json.dumps(stats))
            for task in tasks: task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            await upstream.close()
            await downstream.close()
        return downstream


def validate(packet):
    method, p = packet.get('method'), packet.get('params', {})
    if not isinstance(p, dict):
        raise ValueError('參數無效')
    if method == 'robot.move':
        if set(p) != set(ZERO) or any(type(p[k]) not in (int, float) or
                not math.isfinite(p[k]) or abs(p[k]) > limit
                for k, limit in (('vx', .3), ('vy', .3), ('vyaw', 1.5))):
            raise ValueError('速度超出範圍')
    elif method == 'robot.head':
        if set(p) != {'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll'} or any(
                type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1 for v in p.values()):
            raise ValueError('頭部角度無效')
    elif method == 'nooa.head_stick':
        stick=p.get('x')
        if set(p)!={'x'} or type(stick) not in (float,int) or not math.isfinite(stick) or abs(stick)>1:
            raise ValueError('手柄頭部輸入須介於 -1 和 1')
        return 'robot.head',dict(neck_pitch=0.,head_pitch=0.,head_yaw=-2.5*stick,head_roll=0.)
    elif method == 'robot.mouth':
        if set(p) != {'open'} or type(p['open']) not in (int, float) or not 0 <= p['open'] <= 1:
            raise ValueError('嘴部參數無效')
    elif method=='robot.pose':
        bounds={'z':(-.025,.010),'roll':(-.26,.26),'pitch':(-.26,.26)}
        if set(p)!={*bounds,'active'} or type(p['active']) is not bool or any(
                type(p[k]) not in (float,int) or not lo<=p[k]<=hi for k,(lo,hi) in bounds.items()):
            raise ValueError('站姿參數無效')
    elif method == 'robot.sound':
        if p != {'tag':'chirp'}:
            raise ValueError('RT 僅支援手柄原生叫聲')
    elif method == 'robot.do':
        if set(p) != {'skill'} or p['skill'] not in SKILLS:
            raise ValueError('未知動作')
    elif method == 'robot.enable':
        if set(p) != {'on', 'toggle'} or type(p['on']) is not bool or p['toggle'] is not False:
            raise ValueError('行走參數無效')
    elif method not in {'robot.init', 'robot.stop', 'robot.relax', 'robot.health', 'hello', 'robot.subscribe'}:
        raise ValueError('未知指令')
    return method, p


async def control(request):
    if request.app['owner'] is not None:
        raise web.HTTPConflict(text='另一支手機正在控制')
    # Allow ordinary Wi-Fi jitter while the independent 450 ms movement
    # watchdog continues to stop expired joystick input immediately.
    ws = web.WebSocketResponse(heartbeat=30, max_msg_size=4096)
    request.app['owner'] = ws
    upstream = None
    tasks = []
    dirty = False
    last_input = time.monotonic()
    moving = False
    input_expired = False
    movement_timeout = .45
    pulse_deadline = 0.
    mouth_open = False
    pose_deadline = 0.
    mouth_release = None
    mode = OwnedMode(lambda base,path,data=None: upstream_json(request.app,base,path,data),
                     lambda: idle(request.app,manual=True), VOICE, AUTOD) if OwnedMode else None
    pending_mode = None
    sweep_head = False
    reason = 'connection_closed'
    try:
        await idle(request.app)
        upstream = await request.app['http'].ws_connect(NATIVE + '/ws')
        await ws.prepare(request)

        async def send(method, params):
            await upstream.send_json({'jsonrpc': '2.0', 'method': method, 'params': params})

        async def release_chirp():
            nonlocal mouth_open
            await asyncio.sleep(.25)
            await send('robot.mouth', {'open':0.})
            mouth_open = False

        async def inputs():
            nonlocal sweep_head
            nonlocal pulse_deadline, movement_timeout, dirty, last_input, moving, input_expired, mouth_open, mouth_release, pending_mode, pose_deadline
            checked = 0.
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    break
                packet = json.loads(msg.data)
                try:
                    if packet.get('method')=='nooa.target_view':
                        from rgbd_spikes import VIEW_FILE, publish
                        if moving or (mode and mode.kind):raise ValueError('請先停穩')
                        view=packet.get('params')
                        if view:publish(view)
                        else:VIEW_FILE.unlink(missing_ok=True)
                        await ws.send_json(dict(id=packet.get('id'),result=dict(ok=True,
                            zones=[i for i,v in enumerate(view.get('background',[])) if v])))
                        continue
                    if packet.get('method') in ('nooa.mode_start','nooa.mode_poll','nooa.mode_stop'):
                        if mode is None:raise ValueError('未安裝 NOOA 場次交接功能')
                        if moving:raise ValueError('請先停步')
                        params=packet.get('params')
                        if not isinstance(params,dict):raise ValueError('模式參數無效')
                        pending_mode=asyncio.create_task(mode.call(packet['method'],params))
                        result=await asyncio.shield(pending_mode)
                        if packet['method']=='nooa.mode_start':dirty=False
                        await ws.send_json(dict(id=packet.get('id'),result=result))
                        continue
                    if packet.get('method')=='nooa.control_snapshot':
                        # Same owner's interlocks and live navigation. The following tick can
                        # reuse this ownership check, but this read never renews the deadman.
                        began=time.monotonic()
                        checked=0.
                        voice,autod=await idle(request.app,manual=True)
                        motion=voice.get('radxa_motion') or {}
                        gate=dict(voice=dict(mode=voice.get('mode'),visual_game=dict(state=(voice.get('visual_game') or {}).get('state')),
                                             radxa_motion={k:motion.get(k) for k in ('connected','pad_connected','policy')}),
                                  autod=dict(obstacle_safety=autod.get('obstacle_safety'),navigation=dict(obstacle=dict(
                                      seq=((autod.get('navigation') or {}).get('obstacle') or {}).get('seq')))),
                                  bounded_move_ms=200,near_pulse_ms=100)
                        if 'active' in autod:gate['autod']['active']=autod['active']
                        checked=began
                        await ws.send_json(dict(id=packet.get('id'),result=gate))
                        continue
                    near=packet.get('method')=='nooa.near_tick'
                    bounded=near or packet.get('method')=='nooa.move_tick'
                    if bounded:packet=dict(packet,method='robot.move')
                    method, p = validate(packet)
                    if near and not (0<p['vx']<=.18 and p['vy']==0 and abs(p['vyaw'])<=.38):
                        raise ValueError('近距前進命令超出範圍')
                    if mode and mode.kind and method not in ('hello','robot.subscribe','robot.health'):
                        raise ValueError('請先結束目前場次並確認控制交回')
                    neutral = method == 'robot.move' and not any(p.values())
                    if method == 'robot.move' and input_expired and not neutral:
                        raise ValueError('操作訊號曾逾時，請放開圓盤後重新操作')
                    if not neutral and method not in {'hello', 'robot.subscribe', 'robot.health', 'robot.stop'}:
                        if time.monotonic() - checked > .5:
                            await idle(request.app, manual=True)
                            checked = time.monotonic()
                        # A slow ownership check may overlap the watchdog.
                        if method == 'robot.move' and input_expired:
                            raise ValueError('操作訊號曾逾時，請放開圓盤後重新操作')
                        dirty = True
                    if method == 'robot.move':
                        if neutral: input_expired = False
                        movement_timeout=.20 if bounded else .45
                        last_input = time.monotonic()
                        pulse_deadline=last_input+.10 if near else 0.
                        moving = any(p.values())
                    elif method=='robot.stop':
                        pulse_deadline=0.
                    # Bound subscription rate and handshake parameters.
                    if method == 'hello': p = {'api_version': 17}
                    if method == 'robot.subscribe': p = {'hz': 5}
                    if method=='robot.pose':pose_deadline=time.monotonic()+.65 if p['active'] else 0.
                    if method=='robot.mouth':mouth_open=bool(p['open'])
                    if method == 'robot.sound':
                        if mouth_release:
                            mouth_release.cancel()
                            await asyncio.gather(mouth_release, return_exceptions=True)
                        mouth_open = True
                        await send('robot.mouth', {'open':1.})
                    if packet.get('method')=='nooa.head_stick':
                        if moving:raise ValueError('請先停步再環視')
                        sweep_head=bool(p['head_yaw'])
                    await upstream.send_json({**packet, 'method':method, 'params': p})
                    if method == 'robot.sound':
                        mouth_release = asyncio.create_task(release_chirp())
                except (ValueError, RuntimeError) as error:
                    await ws.send_json({'id': packet.get('id'), 'error': {'message': str(error)}})
                    if moving:
                        await send('robot.move', ZERO)
                        moving = False

        async def replies():
            async for msg in upstream:
                if msg.type == WSMsgType.TEXT:
                    packet=msg.json()
                    if packet.get('method')=='robot.state' and not packet['params'].get('t_ns'):
                        packet['params']['mobile_received_ns']=time.monotonic_ns()
                        await ws.send_json(packet)
                    else:await ws.send_str(msg.data)

        async def deadman():
            nonlocal moving, input_expired, pose_deadline, pulse_deadline
            while True:
                await asyncio.sleep(.02)
                if pulse_deadline and time.monotonic()>=pulse_deadline:
                    pulse_deadline=0.
                    await send('robot.move', ZERO)
                if pose_deadline and time.monotonic()>=pose_deadline:
                    await send('robot.pose',dict(z=0.,pitch=0.,roll=0.,active=False))
                    pose_deadline=0.
                if mode and mode.kind and time.monotonic()-mode.last_poll>4 and not mode.lock.locked():
                    raise RuntimeError('NOOA 模式心跳逾時')
                if moving and time.monotonic() - last_input > movement_timeout:
                    input_expired = True
                    moving = False
                    await send('robot.move', ZERO)
                    LOG.warning('control_input_expired peer=%s input_age=%.2f',
                                request.remote, time.monotonic()-last_input)
                    await ws.send_json({'method':'mobile.input_expired', 'params':{}})

        tasks = [asyncio.create_task(coro()) for coro in (inputs, replies, deadman)]
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        if tasks[1] in done and not ws.closed:
            reason = 'robot_link_lost'
        for task in done:
            if not task.cancelled() and task.exception():
                LOG.warning('control_task_failed peer=%s error=%r', request.remote, task.exception())
    except RuntimeError as error:
        raise web.HTTPConflict(text=str(error)) from None
    finally:
        LOG.warning('control_closed peer=%s reason=%s code=%s error=%r input_age=%.2f moving=%s',
                    request.remote, reason, ws.close_code, ws.exception(), time.monotonic()-last_input, moving)
        for task in tasks: task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        with contextlib.suppress(ImportError,OSError):
            from rgbd_spikes import VIEW_FILE
            VIEW_FILE.unlink(missing_ok=True)
        if pending_mode is not None:
            await asyncio.gather(pending_mode,return_exceptions=True)
        try:
            if mode:await mode.disconnect()
        except Exception:LOG.exception('NOOA scoped mode cleanup failed')
        if mouth_release:
            mouth_release.cancel()
            await asyncio.gather(mouth_release, return_exceptions=True)
        if upstream:
            if sweep_head:
                with contextlib.suppress(Exception):
                    await send('robot.head',dict(neck_pitch=0.,head_pitch=0.,head_yaw=0.,head_roll=0.))
            if pose_deadline:
                with contextlib.suppress(Exception):
                    await upstream.send_json({'jsonrpc':'2.0','method':'robot.pose','params':dict(z=0.,pitch=0.,roll=0.,active=False)})
            if mouth_open:
                with contextlib.suppress(Exception):
                    await upstream.send_json({'jsonrpc':'2.0','method':'robot.mouth','params':{'open':0.}})
            if dirty:
                with contextlib.suppress(Exception):
                    await upstream.send_json({'jsonrpc': '2.0', 'method': 'robot.move', 'params': ZERO})
            await upstream.close()
        if ws.prepared:
            await ws.close(code=1011 if reason=='robot_link_lost' else 1000,
                           message=b'Robot link lost' if reason=='robot_link_lost' else b'')
        request.app['owner'] = None
    return ws


async def lifecycle(app):
    async with ClientSession(timeout=ClientTimeout(total=None, sock_connect=5)) as http:
        app['http'] = http
        yield


async def shutdown(app):
    owner = app['owner']
    if owner is not None:
        await owner.close(code=1001, message=b'Service stopping')


def create_app():
    app = web.Application(middlewares=[same_origin], client_max_size=800000)
    app['owner'] = None
    app.cleanup_ctx.append(lifecycle)
    app.on_shutdown.append(shutdown)
    from flamingo_web import install
    install(app,upstream_json)
    app.router.add_get('/', asset)
    app.router.add_get('/assets/{name}', asset)
    app.router.add_get('/duck-mobile-ca.crt', certificate)
    from mobile_laser import install as install_laser
    install_laser(app,VOICE,NAV,upstream_json)
    app.router.add_get('/api/status', status)
    app.router.add_post('/api/takeover', takeover)
    app.router.add_post('/api/cruise/{operation:start|heartbeat|stop}', cruise)
    app.router.add_post('/api/voice/{operation}', voice_proxy)
    app.router.add_get('/camera.mjpg', camera)
    app.router.add_get('/ws', control)
    app.router.add_get('/mouth', mouth_hold_proxy)
    app.router.add_get('/voice-stream', phone_stream_proxy)
    return app


if __name__ == '__main__':
    import argparse
    import ssl
    p = argparse.ArgumentParser()
    p.add_argument('--port', type=int, default=8097)
    p.add_argument('--cert')
    p.add_argument('--key')
    p.add_argument('--https-port', type=int, default=8443)
    args = p.parse_args()
    tls = None
    if args.cert:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(args.cert, args.key)
    async def serve():
        runner = web.AppRunner(create_app(), access_log=None)
        await runner.setup()
        try:
            await web.TCPSite(runner, '0.0.0.0', args.port).start()
            if tls:
                await web.TCPSite(runner, '0.0.0.0', args.https_port, ssl_context=tls).start()
            await asyncio.Event().wait()
        finally:
            await runner.cleanup()
    asyncio.run(serve())
