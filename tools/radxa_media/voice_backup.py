"""Explicit wake-scoped zero-speed preparation; never executed on boot or by an action tool."""
import asyncio
import math
import uuid

ZERO={'vx':0.,'vy':0.,'vyaw':0.}


class VoiceBackup:
    def __init__(self,core,rpc,dry_run=False):
        self.core,self.rpc,self.dry_run=core,rpc,dry_run

    def begin(self,context,preparation_id=None):
        c=self.core
        if preparation_id is not None and (not isinstance(preparation_id,str) or not 1<=len(preparation_id)<=64):
            return {'ok':False,'error':'Invalid preparation ID'}
        error=c.voice_prepare_error(context,recovery=True)
        if error:return {'ok':False,'state':'rejected','error':error}
        if c.robot.get('policy') not in ('held','stand','walk','sit') or c.clock()<c.skill_until:
            return {'ok':False,'state':'rejected','error':'目前姿態／原生動作不允許準備站姿'}
        if self.dry_run:return {'ok':False,'state':'dry_run','error':'驗證模式未送出站姿啟用命令'}
        if c.voice_preparing:return {'ok':True,'state':'preparing','preparation_id':c.voice_preparation_id,'duplicate':True}
        if c.voice_ready and c.robot.get('policy') in ('stand','walk'):
            return {'ok':True,'state':'ready','preparation_id':c.voice_preparation_id,'duplicate':True}
        c.cancel('喚醒後準備零速站姿')
        c.voice_authorized=True
        c.voice_epoch+=1;c.voice_context=dict(context)
        c.voice_ready=False;c.voice_preparing=True;c.voice_preparation_id=preparation_id or uuid.uuid4().hex
        c.voice_result={'ok':True,'state':'preparing','preparation_id':c.voice_preparation_id,'message':'原控制器正在準備零速站姿／倒地復位'}
        return dict(c.voice_result)

    async def run(self,epoch):
        c=self.core;context=dict(c.voice_context);initial=c.robot.get('policy');enabled=False;stand_requested=False
        def valid():
            return epoch==c.voice_epoch and c.voice_preparing and not c.voice_prepare_error(context,recovery=True)
        async def send(method,params):
            if not valid():raise RuntimeError('準備已被取消或控制狀態改變')
            reply=await self.rpc(method,params)
            if not reply.get('accepted'):raise RuntimeError(reply.get('reason','原控制器拒絕站姿準備'))
        try:
            # Zero is submitted before enabling policy; never use a toggle or nonzero twist.
            await send('robot.move',dict(ZERO))
            await send('robot.pose',{'z':0.,'roll':0.,'pitch':0.,'active':False})
            await send('robot.setMode',{'mode':'walk'})
            await send('robot.enable',{'on':True,'toggle':False});enabled=True
            if initial=='sit':
                await send('robot.do',{'skill':'sit_toggle'})
                stand_requested=True
            deadline=c.clock()+8;last_seq=c.robot_seq;stable=0
            while c.clock()<deadline:
                if not valid():raise RuntimeError('準備已被取消或控制狀態改變')
                if c.robot_seq!=last_seq:
                    last_seq=c.robot_seq;move=c.robot.get('move',{})
                    # Relaxed robots publish held while the native seated latch survives.
                    # Observe the policy after enable/homing, then request stand once.
                    if c.robot.get('policy')=='sit' and not stand_requested:
                        await send('robot.do',{'skill':'sit_toggle'})
                        stand_requested=True
                        c.voice_result={**c.voice_result,'phase':'rising_from_sit',
                                        'message':'已讀回坐姿，原控制器正在站起'}
                    arrays=[move.get(k) for k in ('requested','applied')]
                    stopped=all(isinstance(a,list) and len(a)==3 and all(type(v) in (int,float) and math.isfinite(v) and abs(v)<=.001 for v in a) for a in arrays)
                    safety=c.robot.get('safety',{})
                    upright=not any(safety.get(k) for k in ('fallen','limp','stand_recovery'))
                    stable=stable+1 if c.robot.get('policy') in ('stand','walk') and stopped and upright else 0
                    if stable>=3:
                        c.voice_ready=True;c.voice_preparing=False
                        c.voice_result={'ok':True,'state':'ready','preparation_id':c.voice_preparation_id,
                            'message':'站姿與零速已回報，語音備用待命'}
                        return
                await asyncio.sleep(.02)
            raise RuntimeError('零速復位逾時，尚未確認站穩；未開放行走，不自動重試')
        except (OSError,RuntimeError,TimeoutError,ValueError,asyncio.CancelledError) as error:
            if epoch==c.voice_epoch:
                c.suspend_voice(str(error));c.cancel(str(error))
                c.voice_result['evidence']={'policy':c.robot.get('policy'),
                    'native_stand_requested':stand_requested,
                    'safety':{k:bool(c.robot.get('safety',{}).get(k)) for k in ('fallen','limp','stand_recovery')}}
                # A takeover owns the motor stream immediately; do not overwrite it.
                if enabled and c.context_valid(context) and not c.pad:
                    try:await self.rpc('robot.move',dict(ZERO))
                    except (OSError,RuntimeError,TimeoutError):pass
            if isinstance(error,asyncio.CancelledError):raise
