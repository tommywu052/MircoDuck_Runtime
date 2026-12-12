"""Same-origin one-button API; robotd owns the entire bounded motion."""
import asyncio,hashlib,json,math,os,time,tomllib,logging
from pathlib import Path
from aiohttp import web
import flamingo_record as record

SOCKET=os.environ.get('DUCK_ROBOT_SOCKET', '/run/robotd.sock')
CONTROLLER_SHA='30be67e208cedd12ed2f0a0d6a1c5efc00ddbe8d22f581a328f39b6ad502eec0'
SKILL='flamingo_catch'

def profile_error(capabilities):
    if capabilities.get(SKILL) != CONTROLLER_SHA:
        return '已選新版 Flamingo，一號機的動作控制程式尚未載入此版本'
    if capabilities.get('flamingo_support_side') != 'right' or capabilities.get('flamingo_lift_side') != 'left':
        return '尚未載入右腳支撐版本，暫不啟動單腳站立'
    return ''

async def controller_profile():
    try:
        return await rpc('robot.modelApi')
    except (RuntimeError, OSError, asyncio.TimeoutError):
        return {}

def battery_error(health):
    battery = health.get('battery') or {}
    volts, percent = battery.get('volts'), battery.get('percent')
    if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (volts,percent)):
        return '等待電池電量讀值'
    if volts <= 6.6 or percent <= 0:
        return '電量已到放電下限，請先充電'
    return ''

def conflict(message):
    return web.HTTPConflict(text=json.dumps({'ok':False,'error':message},ensure_ascii=False),
                            content_type='application/json')

CONFIG=Path(os.environ.get('DUCK_ROBOT_CONFIG', '/etc/robot/robotd.toml'))
MODEL=Path(os.environ.get('DUCK_FLAMINGO_MODEL', '/opt/microduck-runtime/policies/flamingo/settle.onnx'))
MODEL_SHA='9f7e3bcb30cff9b9e000fbe06d5d18e7fe1063d3017fb93cdf6335c34b0b7715'
MODEL_OK=MODEL.is_file() and hashlib.sha256(MODEL.read_bytes()).hexdigest()==MODEL_SHA
async def rpc(method,params=None):
    reader,writer=await asyncio.wait_for(asyncio.open_unix_connection(SOCKET),3)
    try:
        writer.write((json.dumps(dict(jsonrpc='2.0',id=1,method=method,params=params or {}))+'\n').encode());await writer.drain()
        while True:
            line=await asyncio.wait_for(reader.readline(),4)
            if not line:raise RuntimeError('機器人連線已中斷')
            d=json.loads(line)
            if method=='robot.subscribe' and d.get('method')=='robot.state':return d['params']
            if d.get('id')==1 and method!='robot.subscribe':
                if 'error' in d:raise RuntimeError(d['error'].get('message','機器人拒絕操作'))
                return d.get('result',{})
    finally:writer.close();await writer.wait_closed()
def describe(label):
    side='左腳' if label.endswith('_left') else '右腳' if label.endswith('_right') else ''
    if label=='flamingo_prepare':return '雙腳站穩，準備移重心'
    if label.startswith('flamingo_lift'):return '正在抬'+side
    if label.startswith('flamingo_hold'):return side+'保持 1 秒'
    if label.startswith('flamingo_lower'):return '正在放下'+side
    if label=='flamingo_handoff':return '已落腳，交回原本 Joy 策略'
    if label=='flamingo_fault':return '測試已中止並保持姿態，請扶穩後按暫停'
    if label=='held':return '已暫停；雙腳站穩後可按單腳站立'
    return '就緒；右腳支撐、左腳抬高'
def near_home(state):
    cfg=tomllib.loads(CONFIG.read_text());home=cfg['policy']['home'];j=state.get('joints',[])
    return len(j)==15 and max(abs(j[i]-math.radians(home[i])) for i in [0,1,2,3,4,10,11,12,13,14])<.35
def readiness(s,h):
    if reason:=battery_error(h):return reason
    if not os.access(record.TRIALS,os.W_OK|os.X_OK):return '實機錄製目錄無法寫入'
    if not MODEL_OK:return '模型檔案與本次驗證版本不符'
    if not h.get('healthy') or not h.get('imu',{}).get('ready'):return '正在等待控制器和 IMU 就緒'
    if s.get('policy') not in ('held','stand','walk'):return '請等目前動作結束'
    if max(abs(v) for k in ('requested','applied') for v in s['move'][k])>.01:return '請將搖桿回中'
    g=s['safety']['gravity'];gyro=s['imu']['gyro']
    if s['safety']['fallen'] or g[2]>=-.9781476 or sum(v*v for v in gyro)>=.64:return '請扶穩小鴨，讓雙腳直立站好'
    if s['policy']=='held' and not near_home(s):return '請用原控制器起立，雙腳站穩後再開始'
    return ''
async def status(request):
    s,h,capabilities,recorder=await asyncio.gather(rpc('robot.subscribe'),rpc('robot.health'),controller_profile(),
        request.app['flamingo_upstream'](request.app,'http://127.0.0.1:8098','/api/state'))
    runtime_error=profile_error(capabilities)
    recording_error=record.readiness(recorder)
    reasons=[reason for reason in (runtime_error,readiness(s,h),recording_error) if reason]
    if request.app['flamingo_tasks']:reasons.append('正在記錄落腳後的狀態，請稍候')
    policy=s['policy']
    active=policy.startswith('flamingo_')
    return web.json_response(dict(
        ok=True,model_variant='Kissqy v260 · Flamingo R8.3',skill=SKILL,
        support_side='right',lift_side='left',
        controller_sha256=CONTROLLER_SHA,loaded_controller_sha256=capabilities.get(SKILL),
        model_sha256=MODEL_SHA,available=MODEL_OK and not runtime_error,policy=policy,active=active,
        ready=not reasons and not active,description=(describe(policy) if active else '。'.join(reasons) or describe(policy)),
        recording_ready=not recording_error,recording_error=recording_error,
        healthy=h.get('healthy',False),battery=h.get('battery',{})),headers={'Cache-Control':'no-store'})
async def page(request):return web.FileResponse(Path(__file__).parent/'assets/flamingo.html',headers={'Cache-Control':'no-store'})
async def operate(request):
    payload=await request.json()
    if set(payload)!={'operation'} or payload['operation'] not in ('start_catch','toggle','stop','pause'):raise web.HTTPBadRequest(text='操作無效')
    async with request.app['flamingo_lock']:
        op=payload['operation']
        if op in ('pause','stop') and request.app['flamingo_current'][0]:
            try:record.event(request.app['flamingo_current'][0],op)
            except OSError:logging.exception('Flamingo event could not be recorded; operator control continues')
        if op=='pause':
            await rpc('robot.enable',{'on':False,'toggle':False});return web.json_response(dict(ok=True,message='已暫停'))
        if op=='stop':
            await rpc('robot.stop');return web.json_response(dict(ok=True,message='已要求提前落腳'))
        s=await rpc('robot.subscribe')
        if s['policy'].startswith('flamingo_'):
            if s['policy']=='flamingo_fault':raise RuntimeError('測試已中止，請扶穩後按暫停')
            await rpc('robot.stop');return web.json_response(dict(ok=True,message='已要求提前落腳'))
        if reason:=profile_error(await controller_profile()):raise conflict(reason)
        if reason:=battery_error(await rpc('robot.health')):raise conflict(reason)
        for base in ('http://127.0.0.1:8096','http://127.0.0.1:8093'):
            data=await request.app['flamingo_upstream'](request.app,base,'/api/state')
            if data.get('active'):raise conflict('自主模式正在執行，請先結束自主模式')
        voice=await request.app['flamingo_upstream'](request.app,'http://127.0.0.1:19543','/voice/camera/status')
        if voice.get('mode') not in (None,'disabled'):raise conflict('請先結束語音對話')
        if request.app['flamingo_tasks']:raise web.HTTPConflict(text='正在記錄上一輪落腳後的狀態，請稍候')
        reason=readiness(s,await rpc('robot.health'))
        if reason:raise web.HTTPConflict(text=reason)
        recorder=await request.app['flamingo_upstream'](request.app,'http://127.0.0.1:8098','/api/state')
        if reason:=record.readiness(recorder):raise conflict(reason)
        try:
            trial=record.begin(s,recorder,MODEL_SHA,CONTROLLER_SHA,SKILL)
            record.event(trial,'user_start',{'support_side':'right','lift_side':'left'})
        except (OSError,ValueError,RuntimeError,KeyError,TypeError) as exc:
            logging.exception('Flamingo recording setup failed before motion')
            raise web.HTTPServiceUnavailable(text='無法建立實機紀錄，請檢查記錄器') from exc
        request.app['flamingo_current'][0]=trial
        task=asyncio.create_task(record.extract(trial,rpc))
        request.app['flamingo_tasks'].add(task);task.add_done_callback(request.app['flamingo_tasks'].discard)
        enabled_here=False
        try:
            if s['policy']=='held':
                if not near_home(s):raise RuntimeError('目前不是站姿，請先使用原控制器起立')
                await rpc('robot.move',dict(vx=0.,vy=0.,vyaw=0.));await rpc('robot.enable',dict(on=True,toggle=False));enabled_here=True
                deadline=time.monotonic()+4
                while time.monotonic()<deadline:
                    await asyncio.sleep(.1);s=await rpc('robot.subscribe')
                    if s['policy'] in ('stand','walk'):break
                if s['policy'] not in ('stand','walk'):raise RuntimeError('尚未回到雙腳站穩狀態')
            for _ in range(5):
                s=await rpc('robot.subscribe')
                reason=readiness(s,await rpc('robot.health'))
                if reason or s['policy'] not in ('stand','walk'):raise web.HTTPConflict(text=reason or '等待 Joy 站穩')
                await asyncio.sleep(.1)
            if reason:=profile_error(await controller_profile()):raise conflict(reason)
            result=await rpc('robot.do',{'skill':SKILL})
            record.event(trial,'robot.do',result)
            if result.get('accepted') is False:raise RuntimeError(result.get('reason','單腳站立尚未載入'))
            for _ in range(6):
                if (await rpc('robot.subscribe'))['policy'].startswith('flamingo_'):break
                await asyncio.sleep(.1)
            else:raise RuntimeError('測試未啟動，請先放開所有控制並確認已站穩')
        except Exception as exc:
            record.event(trial,'start_failed',str(exc))
            if enabled_here:await rpc('robot.enable',dict(on=False,toggle=False))
            raise
        return web.json_response(dict(ok=True,message='已開始右腳支撐、左腳抬高；再次按下會提前落腳'))
def install(app,upstream):
    app['flamingo_tasks']=set();app['flamingo_current']=[None]
    app['flamingo_lock']=asyncio.Lock();app['flamingo_upstream']=upstream
    app.router.add_get('/flamingo',page)
    app.router.add_get('/api/flamingo',status)
    app.router.add_post('/api/flamingo',operate)
