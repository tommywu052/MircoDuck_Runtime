import asyncio
import json
import unittest
from unittest.mock import patch

from aiohttp import web, WSMsgType, WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer
import mobile_remote as m


class Validation(unittest.TestCase):
    def test_rt_uses_native_chirp_without_selecting_fixed_audio(self):
        self.assertEqual(m.validate({'method':'robot.sound','params':{'tag':'chirp'}}),
                         ('robot.sound',{'tag':'chirp'}))
        for params in ({'tag':'wheee','hold':True},{'tag':'chirp','hold':True},{'tag':'bad'}):
            with self.assertRaises(ValueError):m.validate({'method':'robot.sound','params':params})
    def test_rejects_nonfinite_overspeed_and_unlisted_methods(self):
        for params in ({'vx':.31,'vy':0,'vyaw':0}, {'vx':float('nan'),'vy':0,'vyaw':0},
                       {'vx':True,'vy':0,'vyaw':0}, {'vx':0}, {'vx':0,'vy':0,'vyaw':0,'x':1}):
            with self.assertRaises(ValueError): m.validate({'method':'robot.move','params':params})
        for name in ('servo.set','robot.calibrate','system.shutdown'):
            with self.assertRaises(ValueError): m.validate({'method':name})


class Gateway(unittest.IsolatedAsyncioTestCase):
    async def test_timed_body_pose_returns_to_neutral_on_expiry_and_disconnect(self):
        for disconnect in (False,True):
            self.received.clear()
            ws=await self.client.ws_connect('/ws')
            await ws.send_json(dict(id=1,method='robot.pose',params=dict(z=-.01,roll=0.,pitch=.04,active=True)))
            self.assertNotIn('error',await ws.receive_json())
            if disconnect:await ws.close()
            for _ in range(30):
                if any(p['method']=='robot.pose' and p['params']['active'] is False for p in self.received):break
                await asyncio.sleep(.05)
            self.assertTrue(any(p.get('params')==dict(z=0.,roll=0.,pitch=0.,active=False) for p in self.received))
            if not disconnect:await ws.close()
    async def test_shared_voice_routes_restrict_song_and_inputs(self):
        headers={'X-Duck-Mobile':'1'}
        for route,payload,expected in [('song',{'song':'little_bee'},'/native/action'),('sleep',{},'/voice/camera/sleep'),
                ('tof-start',{},'/native/tof/start'),('tof-poll',{},'/native/tof/poll')]:
            res=await self.client.post('/api/voice/'+route,json=payload,headers=headers)
            self.assertEqual(res.status,200)
            self.assertEqual(self.posts[-1],expected)
        count=len(self.posts)
        for route,payload in [('song',{'song':'little_bee','action':'move'}),('song',{'song':'unknown'}),('sleep',{'x':1})]:
            res=await self.client.post('/api/voice/'+route,json=payload,headers=headers)
            self.assertEqual(res.status,400)
        self.assertEqual(len(self.posts),count)
    async def test_soma_uses_continuous_native_channel_and_retains_manual_control(self):
        ws=await self.client.ws_connect('/ws')
        packets=[('robot.move',m.ZERO),('robot.do',{'skill':'soma_step'}),
                 ('robot.do',{'skill':'soma_bow'}),('robot.stop',{}),
                 ('robot.move',{'vx':.1,'vy':0.,'vyaw':0.})]
        for i,(method,params) in enumerate(packets):
            await ws.send_json({'id':i,'method':method,'params':params})
            response=await ws.receive_json()
            self.assertNotIn('error',response)
        await ws.close()
        self.assertEqual([(p['method'],p.get('params',{})) for p in self.received[:5]],packets)
        self.assertFalse(any(p['method'] in ('robot.relax','robot.enable','robot.init') for p in self.received))

    async def asyncSetUp(self):
        self.received=[]
        self.active=False
        self.pad=False
        self.voice_ready=False
        self.voice_bytes=None
        self.posts=[]
        self.state_paused=False
        self.demo_policy='stand'
        self.demo_sockets=set()
        async def upstream(request):
            if request.path=='/':return web.Response(text="const token='"+'a'*48+"';")
            if request.method=='POST':
                self.posts.append(request.path)
                if request.path.startswith('/api/'):
                    self.assertEqual(request.headers.get('X-Control-Token'),'a'*48)
            if request.path=='/api/stop':
                self.active=False
                return web.json_response({'ok':True})
            if request.path=='/api/start':
                self.active=True
                if not (await request.json()).get('showcase'):
                    self.assertIsNotNone(self.client.app['owner'])
                else:self.assertIsNone(self.client.app['owner'])
                return web.json_response({'id':'test','lease':'lease'})
            if request.path=='/api/nooa-capabilities':return web.json_response({'stop_owned':True})
            if request.path in ('/api/heartbeat','/api/stop-owned'):
                if await request.json()!={'id':'test','lease':'lease'}:raise web.HTTPConflict()
                if request.path=='/api/stop-owned':self.active=False
                return web.json_response({'ok':True})
            if request.path in ('/ws','/native/mouth-hold','/native/phone-stream'):
                if request.path=='/native/phone-stream' and getattr(self,'stream_handler',None):
                    return await self.stream_handler(request)
                ws=web.WebSocketResponse();await ws.prepare(request)
                self.demo_sockets.add(ws)
                if request.path=='/native/phone-stream':
                    self.assertEqual(request.headers.get('X-Duck-Camera'),'1')
                    async for msg in ws:
                        if msg.type==WSMsgType.BINARY:await ws.send_bytes(msg.data)
                        elif msg.type==WSMsgType.TEXT:await ws.send_str(msg.data)
                    return ws
                async def states():
                    while True:
                        await asyncio.sleep(.2)
                        if not self.state_paused:
                            await ws.send_json({'method':'robot.state','params':{'policy':self.demo_policy,'safety':{}}})
                task=asyncio.create_task(states()) if getattr(self,'demo',False) and request.path=='/ws' else None
                try:
                    async for msg in ws:
                        if msg.type!=WSMsgType.TEXT:break
                        p=json.loads(msg.data);self.received.append(p)
                        if request.path=='/native/mouth-hold':
                            if p.get('held') is not True:break
                            await ws.send_json({'ok':True});continue
                        if getattr(self,'demo',False):
                            if p.get('method')=='robot.do' and p.get('params')=={'skill':'march'}:
                                self.demo_policy='march'
                            elif p.get('method')=='robot.stop' and self.demo_policy=='march':
                                self.demo_policy='stand'
                        if 'id' in p:await ws.send_json({'id':p['id'],'result':{'accepted':True}})
                finally:
                    self.demo_sockets.discard(ws)
                    if task:task.cancel();await asyncio.gather(task,return_exceptions=True)
                return ws
            if request.path=='/api/state':
                return web.json_response({'active':self.active,'telemetry_diagnostic':{
                    'policy':self.demo_policy,'raw_age_s':10 if self.state_paused else 0,'safety':{}}})
            if request.path=='/voice/camera/status':return web.json_response({'radxa_motion':{
                'pad_connected':self.pad,'voice_backup':{'ready':self.voice_ready}}})
            if request.path=='/native/stop':
                self.voice_ready=False
            if request.path=='/native/phone-audio':
                self.voice_bytes=await request.read()
                self.assertEqual(request.headers['Origin'],str(self.source.make_url('')).rstrip('/'))
            return web.json_response({'ok':True})
        app=web.Application();app.router.add_route('*','/{p:.*}',upstream)
        self.source=TestServer(app);await self.source.start_server()
        base=str(self.source.make_url('')).rstrip('/')
        self.patches=[patch.object(m,key,base) for key in ('VOICE','AUTOD','NAV','NATIVE')]
        for p in self.patches:p.start()
        gateway=m.create_app()
        if getattr(self,'demo',False):
            async def fault(request):
                operation=request.match_info['operation']
                if operation=='pause':self.state_paused=True
                elif operation=='resume':self.state_paused=False
                elif operation=='policy_soma':self.demo_policy='soma_step'
                elif operation=='policy_stand':self.demo_policy='stand'
                elif operation=='drop':
                    for socket in list(self.demo_sockets):await socket.close(code=1011)
                return web.json_response({'packets':self.received})
            gateway.router.add_get('/test/{operation}',fault)
        self.client=TestClient(TestServer(gateway));await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close();await self.source.close()
        for p in self.patches:p.stop()

    async def move(self,ws):
        await ws.send_json({'id':1,'method':'robot.move','params':{'vx':.1,'vy':0,'vyaw':0}})
        self.assertEqual((await ws.receive_json())['id'],1)

    async def test_scoped_mode_blocks_writes_and_releases_on_disconnect(self):
        ws=await self.client.ws_connect('/ws')
        async def command(method,params):
            await ws.send_json(dict(id=3,method=method,params=params))
            return await ws.receive_json(timeout=3)
        started=await command('nooa.mode_start',{'mode':'cruise','seconds':12})
        self.assertEqual(started['result'],{'ok':True,'session':'test'})
        self.assertIn('error',await command('robot.move',dict(vx=.1,vy=0.,vyaw=0.)))
        self.assertIn('error',await command('nooa.mode_stop',dict(session='different')))
        self.assertTrue((await command('nooa.mode_poll',dict(session='test')))['result']['ok'])
        await ws.close()
        for _ in range(40):
            if not self.active:break
            await asyncio.sleep(.05)
        self.assertFalse(self.active);self.assertIn('/api/stop-owned',self.posts)
        self.assertNotIn('/api/stop',self.posts)

    async def test_chirp_opens_then_closes_mouth(self):
        ws=await self.client.ws_connect('/ws')
        await ws.send_json({'id':10,'method':'robot.sound','params':{'tag':'chirp'}})
        self.assertEqual((await ws.receive_json())['id'],10)
        await asyncio.sleep(.35)
        self.assertEqual([(p['method'],p['params']) for p in self.received], [
            ('robot.mouth',{'open':1.}), ('robot.sound',{'tag':'chirp'}),
            ('robot.mouth',{'open':0.})])
        await ws.close()

    async def test_chirp_disconnect_closes_mouth_before_timer(self):
        ws=await self.client.ws_connect('/ws')
        await ws.send_json({'id':10,'method':'robot.sound','params':{'tag':'chirp'}})
        await ws.receive_json()
        await ws.close()
        await asyncio.sleep(.05)
        self.assertEqual([p['params']['open'] for p in self.received
                          if p['method']=='robot.mouth'],[1.,0.])

    async def test_repeated_chirp_restarts_mouth_close_timer(self):
        ws=await self.client.ws_connect('/ws')
        for _ in range(2):
            await ws.send_json({'id':10,'method':'robot.sound','params':{'tag':'chirp'}})
            await ws.receive_json()
            await asyncio.sleep(.1)
        self.assertFalse(any(p['params']=={'open':0.} for p in self.received))
        await asyncio.sleep(.2)
        self.assertEqual([p['params']['open'] for p in self.received
                          if p['method']=='robot.mouth'],[1.,1.,0.])
        await ws.close()

    async def test_near_tick_releases_before_watchdog_and_requires_fresh_input(self):
        ws=await self.client.ws_connect('/ws')
        cmd=dict(m.ZERO,vx=.18)
        await ws.send_json(dict(id=10,method='nooa.near_tick',params=cmd))
        self.assertEqual((await ws.receive_json())['id'],10)
        await asyncio.sleep(.145)
        self.assertEqual([p['params'] for p in self.received if p['method']=='robot.move'],[cmd,m.ZERO])
        msg=await asyncio.wait_for(ws.receive_json(),.16)
        self.assertEqual(msg['method'],'mobile.input_expired')
        await ws.send_json(dict(id=11,method='nooa.near_tick',params=cmd))
        self.assertIn('error',await ws.receive_json())
        await ws.close()

    async def test_timed_approach_renews_and_expires_on_the_board(self):
        ws=await self.client.ws_connect('/ws')
        cmd={'vx':.18,'vy':0,'vyaw':0}
        for i in range(3):
            await ws.send_json({'id':10+i,'method':'nooa.move_tick','params':cmd})
            self.assertEqual((await ws.receive_json())['id'],10+i)
            await asyncio.sleep(.085)
        moves=[p['params'] for p in self.received if p['method']=='robot.move']
        self.assertEqual(moves,[cmd]*3)
        msg=await asyncio.wait_for(ws.receive_json(),.23)
        self.assertEqual(msg['method'],'mobile.input_expired')
        self.assertEqual(self.received[-1]['params'],m.ZERO)
        await ws.close()

    async def test_control_snapshot_checks_owner_once_and_reads_do_not_renew_motion(self):
        from duck1_harness.preflight import inspect_status
        from unittest.mock import AsyncMock
        voice=dict(mode='disabled',visual_game={},radxa_motion=dict(connected=True,pad_connected=False,policy='walk'))
        nav=dict(active=False,obstacle_safety=dict(enabled=True,fresh=True,floor_profile='duck1-floor-22cm-v1',
                 front_gap_m=.2828,front_age_s=.05,sensor_age_s=.03,translation_allowed=True,turn_allowed=True,stop_m=.15),
                 navigation=dict(obstacle=dict(seq=17994)))
        async def source(app,base,path,*args):
            return voice if path=='/voice/camera/status' else nav
        async with self.client.ws_connect('/ws') as ws:
            with patch.object(m,'upstream_json',AsyncMock(side_effect=source)) as reads:
                await ws.send_json(dict(id=10,method='nooa.control_snapshot',params={}))
                snapshot=(await ws.receive_json())['result']
                expected=dict(voice=voice,autod=nav,bounded_move_ms=200,near_pulse_ms=100)
                self.assertEqual(inspect_status(snapshot),inspect_status(expected))
                self.assertEqual(reads.await_count,3)
                await ws.send_json(dict(id=11,method='nooa.move_tick',params=dict(vx=.18,vy=0.,vyaw=0.)))
                self.assertEqual((await ws.receive_json())['id'],11)
                self.assertEqual(reads.await_count,3)
                await ws.send_json(dict(id=12,method='nooa.control_snapshot',params={}))
                self.assertEqual((await ws.receive_json())['id'],12)
                expired=await asyncio.wait_for(ws.receive_json(),.5)
                self.assertEqual(expired['method'],'mobile.input_expired')
                self.assertEqual(self.received[-1]['params'],m.ZERO)
                nav['active']=True
                await ws.send_json(dict(id=13,method='nooa.control_snapshot',params={}))
                self.assertIn('error',await ws.receive_json())

    async def test_workbench_keeps_receiving_after_board_deadman(self):
        from duck1_harness.gateway import Gateway as Workbench
        from duck1_harness.motion_limits import MovementInputExpired
        expired=asyncio.Event()
        def record(method,**fields):
            if method=='mobile.input_expired':expired.set()
        duck=Workbench(self.client.session,record=record)
        duck.ws=await self.client.ws_connect('/ws')
        duck.reader=asyncio.create_task(duck.receive())
        try:
            command=dict(m.ZERO,vx=.18)
            await duck.rpc('nooa.move_tick',command)
            await asyncio.wait_for(expired.wait(),1.5)
            self.assertFalse(duck.reader.done())
            with self.assertRaises(MovementInputExpired):
                await duck.rpc('nooa.move_tick',command)
            self.assertEqual(self.received[-1]['params'],m.ZERO)
            await duck.release(interrupted=True)
            self.assertIn('robot.stop',[p['method'] for p in self.received])
            self.assertFalse(duck.input_expired)
            self.assertEqual([p['params'] for p in self.received if p.get('params',{}).get('vx')],[command])
        finally:
            if not duck.ws.closed:await duck.release(interrupted=True)

    async def test_search_pivot_resumes_remaining_angle_after_board_expiry(self):
        import math
        import time
        from unittest.mock import AsyncMock
        from duck1_harness.approach_io import FieldApproachIO
        from duck1_harness.approach_motion import GuardedDrive
        from duck1_harness.gateway import Gateway as Workbench

        expired=asyncio.Event()
        def record(method,**fields):
            if method=='mobile.input_expired':expired.set()
        duck=Workbench(self.client.session,record=record)
        duck.ws=await self.client.ws_connect('/ws')
        duck.reader=asyncio.create_task(duck.receive())
        duck.check=AsyncMock(return_value=dict(front_cm=65.,turn_allowed=True,bounded_move_ms=200))
        async def telemetry():
            yaw=math.radians(-6.07)
            previous=time.monotonic()
            while True:
                now=time.monotonic()
                cmd=next((p['params'] for p in reversed(self.received) if p.get('method')=='robot.move'),m.ZERO)
                yaw+=cmd['vyaw']*(now-previous)
                previous=now
                values=[cmd[k] for k in ('vx','vy','vyaw')]
                duck.received=now
                duck.telemetry=dict(t=now,policy='walk' if any(values) else 'stand',joints=[0.]*8,
                                    odom=dict(position=[0.,0.,.12],yaw=yaw),imu=dict(gyro=[0.,0.,cmd['vyaw']]),
                                    safety=dict(fallen=False,limp=False),move=dict(applied=values,requested=values))
                await asyncio.sleep(.01)
        stream=asyncio.create_task(telemetry())
        try:
            await asyncio.sleep(0)
            io=FieldApproachIO(None,duck,None,2,'green bag')
            check=io.clearance
            async def delayed_check():
                if io.moving and not expired.is_set():
                    await asyncio.wait_for(expired.wait(),1.5)
                return await check()
            io.clearance=delayed_check
            trace=[]
            drive=GuardedDrive(None,io,lambda event,**fields:trace.append((event,fields)))
            self.assertTrue(await drive.face_heading(38.37))
            recoveries=[fields for event,fields in trace if event=='turn_recovery']
            self.assertEqual(len(recoveries),1)
            self.assertEqual(recoveries[0]['cause'],'movement_input_expired')
            self.assertGreater(recoveries[0]['settled_deg'],-6.07)
            self.assertAlmostEqual(recoveries[0]['remaining_deg'],38.37-recoveries[0]['settled_deg'])
            self.assertLess(abs(trace[-1][1]['end_deg']-38.37),10.)
            first_stop=next(i for i,p in enumerate(self.received) if p['method']=='robot.stop')
            self.assertEqual(self.received[first_stop-1]['params'],m.ZERO)
            self.assertTrue(any(p.get('params',{}).get('vyaw',0)>0 for p in self.received[first_stop+1:]))
        finally:
            stream.cancel()
            await asyncio.gather(stream,return_exceptions=True)
            await duck.release(interrupted=True)

    async def test_deadman_stops_stale_browser(self):
        ws=await self.client.ws_connect('/ws');await self.move(ws)
        await asyncio.sleep(.65)
        self.assertEqual(self.received[-1]['params'],m.ZERO)
        self.assertEqual((await ws.receive_json())['method'],'mobile.input_expired')
        # Buffered nonzero commands cannot restart motion after a gap.
        count=len(self.received)
        await ws.send_json({'id':2,'method':'robot.move','params':{'vx':.1,'vy':0,'vyaw':0}})
        self.assertIn('error',await ws.receive_json())
        self.assertEqual(len(self.received),count)
        await ws.send_json({'id':3,'method':'robot.move','params':m.ZERO})
        self.assertEqual((await ws.receive_json())['id'],3)
        await self.move(ws)
        await ws.close()

    async def test_manual_move_releases_detached_voice_before_forwarding(self):
        self.voice_ready=True
        ws=await self.client.ws_connect('/ws')
        # Merely opening the page must not interrupt a voice session.
        self.assertTrue(self.voice_ready)
        await self.move(ws)
        self.assertFalse(self.voice_ready)
        self.assertIn('/native/stop',self.posts)
        await ws.close()

    async def test_neutral_stop_does_not_wait_for_ownership_checks(self):
        ws=await self.client.ws_connect('/ws');await self.move(ws)
        await asyncio.sleep(.1)
        with patch.object(m,'idle',side_effect=RuntimeError('slow ownership service')):
            await ws.send_json({'id':2,'method':'robot.move','params':m.ZERO})
            self.assertEqual((await ws.receive_json())['id'],2)
        self.assertEqual(self.received[-1]['params'],m.ZERO)
        await ws.close()

    async def test_release_one_axis_preserves_other_axis(self):
        ws=await self.client.ws_connect('/ws')
        for vx,yaw in ((.1,.5),(.1,0),(0,0)):
            await ws.send_json({'id':2,'method':'robot.move','params':{'vx':vx,'vy':0,'vyaw':yaw}})
            await ws.receive_json()
        self.assertEqual([p['params']['vyaw'] for p in self.received],[.5,0,0])
        await ws.close()

    async def test_exclusive_owner_and_disconnect_zero(self):
        ws=await self.client.ws_connect('/ws');await self.move(ws)
        with self.assertRaises(WSServerHandshakeError) as error:await self.client.ws_connect('/ws')
        self.assertEqual(error.exception.status,409)
        await ws.close();await asyncio.sleep(.1)
        self.assertEqual(self.received[-1]['params'],m.ZERO)
        ws2=await self.client.ws_connect('/ws');await ws2.close()

    async def test_autonomous_and_physical_controller_block_mobile(self):
        for field in ('active','pad'):
            setattr(self,field,True)
            with self.assertRaises(WSServerHandshakeError) as error:await self.client.ws_connect('/ws')
            self.assertEqual(error.exception.status,409)
            setattr(self,field,False)
        self.assertEqual(self.received,[])
        ws=await self.client.ws_connect('/ws');await ws.close()

    async def test_read_only_connection_does_not_send_motor_commands(self):
        ws=await self.client.ws_connect('/ws')
        await ws.send_json({'id':1,'method':'hello','params':{}});await ws.receive_json()
        await ws.close();await asyncio.sleep(.1)
        self.assertEqual([p['method'] for p in self.received],['hello'])

    async def test_upstream_disconnect_is_reported_as_recoverable(self):
        ws=await self.client.ws_connect('/ws')
        await ws.send_json({'id':1,'method':'hello','params':{}});await ws.receive_json()
        for socket in list(self.demo_sockets):await socket.close(code=1011)
        message=await ws.receive(timeout=2)
        self.assertEqual(message.type,WSMsgType.CLOSE)
        self.assertEqual(message.data,1011)
        self.assertEqual(message.extra,'Robot link lost')
        self.assertEqual([p['method'] for p in self.received],['hello'])
        await ws.close()

    async def test_idle_connection_tolerates_delayed_pong(self):
        ws=await self.client.ws_connect('/ws',autoping=False)
        ping=await ws.receive(timeout=32)
        self.assertEqual(ping.type,WSMsgType.PING)
        await asyncio.sleep(1.5)
        await ws.pong(ping.data)
        await ws.send_json({'id':1,'method':'robot.health','params':{}})
        self.assertEqual((await ws.receive_json(timeout=2))['id'],1)
        self.assertEqual([p['method'] for p in self.received],['robot.health'])
        await ws.close()

    async def test_cross_origin_and_missing_header_rejected(self):
        for headers in ({},{'Origin':'http://evil.example','X-Duck-Mobile':'1'}):
            r=await self.client.post('/api/takeover',json={},headers=headers)
            self.assertEqual(r.status,403)

    async def test_link_navigation_is_allowed_but_cross_site_controls_stay_blocked(self):
        headers={'Sec-Fetch-Site':'cross-site','Sec-Fetch-Mode':'navigate','Sec-Fetch-Dest':'document'}
        r=await self.client.get('/',headers=headers)
        self.assertEqual(r.status,200)
        for path in ('/ws','/api/status','/assets/mobile.js'):
            r=await self.client.get(path,headers=headers)
            self.assertEqual(r.status,403)
        r=await self.client.post('/api/takeover',json={},headers={**headers,'X-Duck-Mobile':'1'})
        self.assertEqual(r.status,403)
        r=await self.client.get('/',headers={**headers,'Origin':'https://evil.example'})
        self.assertEqual(r.status,403)

    async def test_audio_keeps_pcm_and_uses_upstream_origin(self):
        pcm=b'\x01\x02'*2400
        r=await self.client.post('/api/voice/audio',data=pcm,
            headers={'X-Duck-Mobile':'1','Content-Type':'application/octet-stream'})
        self.assertEqual(r.status,200);self.assertEqual(self.voice_bytes,pcm)

    async def test_assets_and_no_open_proxy(self):
        r=await self.client.get('/');self.assertEqual(r.status,200)
        r=await self.client.get('/assets/../../remote.py');self.assertEqual(r.status,404)
        r=await self.client.post('/api/voice/unknown',json={},headers={'X-Duck-Mobile':'1'})
        self.assertEqual(r.status,404)

    async def test_takeover_authenticates_stop_and_clears_autonomy(self):
        self.active=True
        r=await self.client.post('/api/takeover',json={},headers={'X-Duck-Mobile':'1'})
        self.assertEqual(r.status,200)
        self.assertFalse(self.active)
        self.assertEqual(self.posts,['/voice/camera/disable','/api/stop','/api/stop','/native/stop'])

    async def test_cruise_start_releases_manual_control_before_starting(self):
        ws=await self.client.ws_connect('/ws');await self.move(ws)
        r=await self.client.post('/api/cruise/start',json={},headers={'X-Duck-Mobile':'1'})
        self.assertEqual(r.status,200)
        self.assertEqual((await r.json())['lease'],'lease')
        self.assertEqual(self.received[-1]['params'],m.ZERO)
        await ws.close()

    async def test_mouth_hold_uses_voice_socket_and_needs_manual_owner(self):
        with self.assertRaises(WSServerHandshakeError):await self.client.ws_connect('/mouth')
        control=await self.client.ws_connect('/ws')
        mouth=await self.client.ws_connect('/mouth')
        await mouth.send_json({'held':True});self.assertTrue((await mouth.receive_json())['ok'])
        await control.close()
        self.assertEqual((await mouth.receive(timeout=1)).type,WSMsgType.CLOSE)

    async def test_voice_stream_origin_owner_pcm_and_disconnect(self):
        headers={'Origin':str(self.client.make_url('')).rstrip('/')}
        with self.assertRaises(WSServerHandshakeError) as error:
            await self.client.ws_connect('/voice-stream',headers=headers)
        self.assertEqual(error.exception.status,409)
        owner=await self.client.ws_connect('/ws')
        for invalid in ({},{'Origin':'http://other.example'}):
            with self.assertRaises(WSServerHandshakeError) as error:
                await self.client.ws_connect('/voice-stream',headers=invalid)
            self.assertEqual(error.exception.status,403)
        stream=await self.client.ws_connect('/voice-stream',headers=headers)
        pcm=b'\x01\x02'*960
        await stream.send_bytes(pcm)
        self.assertEqual((await stream.receive()).data,pcm)
        await stream.send_json({'type':'cancel'})
        self.assertEqual((await stream.receive_json())['type'],'cancel')
        await owner.close()
        self.assertEqual((await stream.receive(timeout=1)).type,WSMsgType.CLOSE)

    async def test_voice_stream_tolerates_short_delayed_pong(self):
        headers={'Origin':str(self.client.make_url('')).rstrip('/')}
        owner=await self.client.ws_connect('/ws')
        stream=await self.client.ws_connect('/voice-stream',headers=headers,autoping=False)
        # A brief Wi-Fi/browser stall must not kill an otherwise healthy call.
        async def delayed_reply():
            async for message in stream:
                if message.type==WSMsgType.PING:
                    await asyncio.sleep(1.5)
                    await stream.pong(message.data)
                    await stream.send_json({'type':'cancel'})
                elif message.type==WSMsgType.TEXT:
                    return json.loads(message.data)
        result=await asyncio.wait_for(delayed_reply(),35)
        self.assertEqual(result,{'type':'cancel'})
        await stream.close();await owner.close()


if __name__=='__main__':
    import sys
    if '--serve' in sys.argv:
        async def serve():
            g=Gateway();g.demo=True;await g.asyncSetUp()
            print(g.client.make_url('/'),flush=True)
            try:await asyncio.Event().wait()
            finally:await g.asyncTearDown()
        asyncio.run(serve())
    else:unittest.main()
