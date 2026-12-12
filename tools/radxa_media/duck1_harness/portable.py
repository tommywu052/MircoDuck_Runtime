"""Common, finite operations using the original gamepad, voice and sensor contracts."""
import asyncio
import math
import time
from functools import lru_cache
import aiohttp

from .preflight import finite

def number(lo,hi):return dict(type='number',minimum=lo,maximum=hi)
def choice(*items):return dict(type='string',enum=list(items))
def contract(label,properties=None,required=None):
    props=properties or {}
    return label,dict(type='object',properties=props,required=list(props) if required is None else required,additionalProperties=False)

HEAD=('neck_pitch','head_pitch','head_yaw','head_roll')
TWIST={k:number(-v,v) for k,v in [('vx',.3),('vy',.3),('vyaw',1.5)]}
ZERO=dict.fromkeys(TWIST,0.)
NEUTRAL=dict.fromkeys(HEAD,0.)
count=dict(type='integer',minimum=1,maximum=3)
gesture={'amount':number(0,1),'duration_s':number(.2,2)}
CONTRACTS={
    'native.health':contract('讀取 robotd 健康回執'),
    'native.head':contract('設定四個頭頸軸並核對關節回授',{k:number(-1,1) for k in HEAD}),
    'native.pose':contract('站姿偏移維持 0.45 秒後回中',dict(z=number(-.025,.01),roll=number(-.26,.26),pitch=number(-.26,.26),active=dict(type='boolean'))),
    'native.mouth':contract('設定嘴部開合',{'open':number(0,1)}),
    'native.sound':contract('播放手柄原生叫聲',{'tag':choice('chirp')}),
    'native.stop':contract('停止搖桿輸入並確認零速度'),
    'native.move':contract('單次有期限的手柄速度指令，0.45 秒後停止',TWIST),
    'motion.velocity_pulse':contract('按指定秒數輸出速度，檢查測距與里程，再停步',{**TWIST,'duration_s':number(.1,1)}),
    'motion.move':contract('依步數估時、秒數、轉角或圈數移動並停步，一次選一種單位',
        dict(direction=choice('forward','backward','left','right','turn_left','turn_right'),amount=number(0,1),
        duration_s=number(.2,20),steps=dict(type='integer',minimum=1,maximum=20),degrees=number(1,1800),turns=number(1/360,5)),['direction']),
    'motion.pick':contract('執行原生 ground_pick，回站後結束'),
    'native.do':contract('執行具名原生動作；共用參數 action_name 可選兩端已接通的動作',
        {'action_name':choice('ground_pick','roulade','sit_toggle','kick_right','soma_step','soma_bow','tumble')}),
    'motion.look':contract('向指定方向看再回正',{**gesture,'direction':choice('left','right','up','down','center')},['direction']),
    'motion.tilt':contract('頭部側傾再回正',{**gesture,'direction':choice('left','right','both','center'),'count':count},['direction']),
    'motion.nod':contract('點頭後回正',{**gesture,'count':count},[]),
    'motion.shake':contract('搖頭後回正',{**gesture,'count':count},[]),
    'motion.mouth':contract('張合嘴部後收回',gesture,[]),
    'audio.sound':contract('播放曲庫音效並取得回執',{'sound':choice('chirp','greet','inquire','alarm','peck','coo','wheee')}),
    'audio.sing':contract('播放已收錄的曲目',{'song':choice('wistful','little_bee','two_tigers')}),
    'obstacle.set_mode':contract('設定並核對避障模式',{'mode':choice('monitor','assist')}),
    'voice.sleep':contract('讓語音服務進入待喚醒狀態'),
    'depth.read':contract('讀取新鮮的 8×8 ToF 原始資料與資料年齡'),
}

@lru_cache
def validator(name):
    from jsonschema import Draft7Validator
    return Draft7Validator(CONTRACTS[name][1])

def validate(name,args):
    error=next(validator(name).iter_errors(args),None)
    if error:raise ValueError(f'{name}: {error.message}')
    if any(isinstance(v,float) and not math.isfinite(v) for v in args.values()):raise ValueError('數值必須有限')
    if name=='motion.move':
        from move_spec import movement_spec
        movement_spec(args)

async def proxy(duck,operation,data):
    async with duck.http.post(duck.base+'/api/voice/'+operation,json=data,
            headers={'X-Duck-Mobile':'1'},allow_redirects=False,
            timeout=aiohttp.ClientTimeout(total=22 if operation in ('sound','song') else 6)) as response:
        if response.status==404 and operation in ('song','sleep','tof-start','tof-poll'):
            raise ValueError(f'一號機 8097 缺少 {operation} 介面，請安裝共用技能板端更新（-InstallModes）')
        response.raise_for_status()
        return await response.json()

async def read_depth(duck):
    from tof_view import validated_frame
    for index in range(20):
        d=await proxy(duck,'tof-start' if index==0 else 'tof-poll',{})
        if d.get('fresh') is True and finite(d.get('age_s')) and 0<=d['age_s']<=.25 and d.get('frame'):
            return dict(**validated_frame(d['frame']),age_s=d['age_s'],source=d.get('sensor'),
                        received_unix_s=time.time())
        await asyncio.sleep(.1)
    raise ValueError('沒有新鮮的 8×8 ToF 影格')

async def pose_head(duck,args):
    duck.head_owned=True
    await duck.rpc('robot.head',args)
    def aligned(s):
        h=s.get('head',[]);q=s.get('joints',[]);goal=s.get('targets',[])
        return len(h)==4 and len(q)>=9 and len(goal)>=9 and all(finite(h[i]) and finite(q[5+i]) and finite(goal[5+i])
            and abs(h[i]-args[k])<.07 and abs(q[5+i]-goal[5+i])<.09 for i,k in enumerate(HEAD))
    s=await duck.wait_for(aligned,timeout=3,stable=.2)
    duck.head_owned=any(args.values())
    return dict(head=s['head'],joints=s['joints'][5:9],board_t=s['t'])

async def gesture_action(duck,name,args):
    from motion_core import MotionCore
    core=MotionCore()
    core.lease_at=time.monotonic();core.update_robot(duck.state())
    accepted=core.action(dict(action=name.split('.')[1],**args),core.context())
    if not accepted.get('ok'):raise ValueError(str(accepted))
    mouth=name=='motion.mouth'
    try:
        while core.plan:
            core.lease_at=time.monotonic()
            core.update_robot(duck.state())
            output=core.overlay()
            if output:
                if mouth:await duck.rpc('robot.mouth',{'open':output['mouth']})
                else:await duck.rpc('robot.head',output['head'])
                if core.plan:core.plan['outputs']+=1
            await asyncio.sleep(.045)
    finally:
        if mouth:await duck.rpc('robot.mouth',{'open':0.})
        else:await duck.rpc('robot.head',NEUTRAL)
    if not core.last_result.get('ok'):raise ValueError(str(core.last_result))
    return core.last_result

def check_pivot(status,displacement):
    """Check a pure pivot against the measured stop envelope and turn interlock."""
    gap,stop=status.get('front_cm'),status.get('stop_m')
    if not finite(gap) or not finite(stop) or stop<=0 or gap<=100*stop or not status.get('turn_allowed'):
        raise ValueError('原地轉向缺少淨空或板端禁止轉向')
    if displacement>.09:raise ValueError('原地轉向期間機身位移超過 9 cm')

async def drive(duck,cmd,seconds,target=None):
    def pose():
        s=duck.state()
        if s.get('policy') not in ('stand','walk'):raise ValueError('缺少可行走姿態')
        od=s.get('odom') or {};xy=(od.get('position') or [])[:2];yaw=od.get('yaw')
        if len(xy)!=2 or not all(finite(x) for x in [*xy,yaw]):raise ValueError('缺少里程計')
        return xy,yaw,s
    start_xy,start_yaw,s=pose()
    last_yaw=start_yaw
    if not duck.quiet(s):raise ValueError('起步前需要零速回報')
    turned=0.;start=time.monotonic();next_check=start;seen=False
    try:
        while time.monotonic()-start<seconds:
            xy,yaw,s=pose()
            turned+=math.remainder(yaw-last_yaw,math.tau);last_yaw=yaw
            if target is not None and turned*math.copysign(1,cmd['vyaw'])>=target:break
            if any(cmd.values()) and time.monotonic()>=next_check:
                status=await duck.check(control=True)
                head=s.get('joints',[])
                if cmd['vyaw'] and not(cmd['vx'] or cmd['vy']):
                    check_pivot(status,math.dist(start_xy,xy))
                elif not finite(status.get('front_cm')) or status['front_cm']<=max(20,100*(status.get('stop_m') or .15)+5):
                    raise ValueError('前方淨空不足或已過期')
                if ((cmd['vx'] or cmd['vy']) and not status['forward_allowed']) or (cmd['vyaw'] and not status['turn_allowed']):
                    raise ValueError('板端拒絕移動')
                if cmd['vx']>0 and (len(head)<8 or not finite(head[7]) or abs(head[7])>.24):raise ValueError('前進前須確認頭部朝前')
                next_check=time.monotonic()+.12
            applied=s.get('move',{}).get('applied',[])
            if len(applied)==3:seen|=any(cmd[k]*applied[i]>.0001 for i,k in enumerate(TWIST))
            await duck.rpc('robot.move',cmd)
            await asyncio.sleep(min(.08,max(0,seconds-(time.monotonic()-start))))
    finally:
        await duck.rpc('robot.move',ZERO);await duck.rpc('robot.stop')
    s=await duck.wait_for(duck.quiet,stable=.3)
    xy,yaw,_=pose();turned+=math.remainder(yaw-last_yaw,math.tau)
    distance=verify_displacement(cmd,target,start_xy,xy,start_yaw,turned)
    return dict(odom_distance_m=distance,heading_delta_deg=math.degrees(turned),applied_seen=seen,board_t=s['t'])

def verify_displacement(cmd,target,start_xy,xy,start_yaw,turned):
    distance=math.dist(xy,start_xy)
    if not cmd['vyaw'] and (cmd['vx'] or cmd['vy']):
        dx,dy=xy[0]-start_xy[0],xy[1]-start_xy[1]
        forward=dx*math.cos(start_yaw)+dy*math.sin(start_yaw)
        lateral=-dx*math.sin(start_yaw)+dy*math.cos(start_yaw)
        projected=(forward*cmd['vx']+lateral*cmd['vy'])/math.hypot(cmd['vx'],cmd['vy'])
        if projected<=.0005:raise ValueError('里程計未確認沿指令方向移動')
    elif cmd['vyaw'] and (abs(turned)<.003 or turned*cmd['vyaw']<=0):raise ValueError('未觀察到指定方向的轉動')
    if target is not None and abs(turned-math.copysign(target,cmd['vyaw']))>math.radians(7):raise ValueError('未達指定角度')
    return distance

def drive_parameters(name,args):
    if name!='motion.move':return {k:args[k] for k in TWIST},args.get('duration_s',.45),None
    from move_spec import movement_spec,TURN_SPEED
    from motion_core import VOICE_FORWARD_SPEED,VOICE_MOVE_SPEED,BACKWARD_SPEED
    spec=movement_spec(args)
    axis,rate={'forward':('vx',VOICE_FORWARD_SPEED),'backward':('vx',-BACKWARD_SPEED),
               'left':('vy',VOICE_MOVE_SPEED),'right':('vy',-VOICE_MOVE_SPEED),
               'turn_left':('vyaw',TURN_SPEED),'turn_right':('vyaw',-TURN_SPEED)}[args['direction']]
    return {**ZERO,axis:rate},spec['duration'],spec['target_radians']

async def execute_field(duck,name,args):
    if name=='depth.read':return await read_depth(duck)
    s=duck.state()
    if name=='native.head':return await pose_head(duck,args)
    if name=='native.pose':
        if s['policy']!='stand' or not duck.quiet(s):raise ValueError('站姿偏移需要先站穩')
        try:
            await duck.rpc('robot.pose',args)
            await asyncio.sleep(.45)
            duck.state()
        finally:await duck.rpc('robot.pose',dict(z=0.,roll=0.,pitch=0.,active=False))
        end=await duck.wait_for(lambda v:v['policy']=='stand' and duck.quiet(v) and duck.steady_imu(v))
        return dict(neutral_acknowledged=True,board_t=end['t'])
    if name=='native.health':
        result=await duck.rpc('robot.health')
        if type(result.get('healthy')) is not bool:raise ValueError('缺少 robot.health 內容')
        return result
    if name in ('native.mouth','native.sound'):return await duck.rpc('robot.'+name.split('.')[1],args)
    if name=='native.stop':
        await duck.rpc('robot.stop');end=await duck.wait_for(duck.quiet)
        return dict(disposition='stopped',board_t=end['t'])
    if name in ('motion.move','motion.velocity_pulse','native.move'):
        return await drive(duck,*drive_parameters(name,args))
    if name in ('motion.pick','native.do'):
        clip=args.get('action_name','ground_pick')
        if clip in ('roulade','tumble'):return await duck.roll_once(clip)
        if clip=='sit_toggle':
            if s['policy'] not in ('sit','stand'):raise ValueError('未知起始姿態')
            return await duck.posture('stand' if s['policy']=='sit' else 'sit')
        return await duck.native_clip(clip)
    if name in ('motion.nod','motion.shake','motion.tilt','motion.look','motion.mouth'):
        return await gesture_action(duck,name,args)
    if name in ('audio.sound','audio.sing'):
        reply=await proxy(duck,'sound' if name=='audio.sound' else 'song',args)
        if reply.get('ok') is not True:raise ValueError('板端未確認播放：'+str(reply.get('error') or reply.get('state') or '缺少回執'))
        if name=='audio.sing':
            if reply.get('state')!='played':raise ValueError('板端尚未回報歌曲播放完成')
            return dict(acknowledged=True,acoustic_verified=False,song=args['song'],
                        board_receipt={k:reply[k] for k in ('ok','state','duration_s','message','speaker_busy_retries') if k in reply})
        return dict(acknowledged=True,acoustic_verified=False,**args)
    if name=='obstacle.set_mode':
        reply=await proxy(duck,'obstacle',args)
        if reply.get('mode')!=args['mode'] or reply.get('connected') is not True:raise ValueError('避障模式未確認')
        return dict(mode=reply['mode'])
    if name=='voice.sleep':
        reply=await proxy(duck,'sleep',{})
        for _ in range(20):
            if reply.get('mode')=='standby':return dict(state='standby')
            await asyncio.sleep(.1)
            async with duck.http.get(duck.base+'/api/status',allow_redirects=False) as r:
                r.raise_for_status();reply=(await r.json()).get('voice',{})
        raise ValueError('未取得待喚醒回報')
    raise ValueError('未知的共用技能')
