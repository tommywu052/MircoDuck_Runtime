"""Bounded PC floor fitting/verification. No RGB, motor commands or board-side fitting."""
import asyncio
from collections import deque
import math
import time
from ground_plane import estimate_temporal_ground,estimate_ground
from tof_geometry import point_cloud


def plane_support(snapshot,model):
    points=point_cloud(snapshot)['points']
    n=model['normal'];d=model['offset_mm'];tol=model['tolerance_mm']
    floor=[p for p in points if abs(sum(n[k]*p[a]*1000 for k,a in enumerate(('x','y','z')))+d)<=tol]
    return len(floor)>=6 and len({p['row'] for p in floor})>=2 and len({p['col'] for p in floor})>=3


def bounded_plane(old,fit):
    return (fit.get('available') and max(abs(a-b) for a,b in zip(old['normal'],fit['normal']))<=.12
            and abs(old['offset_mm']-fit['offset_mm'])<=40)


class GroundTracker:
    def __init__(self,view,motion):
        self.view,self.motion=view,motion
        self.task=None;self.enabled=False;self.model=None
        self.info={'phase':'off','message':'地面平面／高度判斷關閉'}

    def status(self):
        return {'enabled':self.enabled,'method':'plane_height','model':self.model,**self.info}

    async def start(self):
        state=self.motion.status()
        if not state.get('connected') or not state.get('neutral') or state.get('action') or state.get('policy') not in ('stand','walk'):
            raise ValueError('請先站立、停止動作並將搖桿回中，再啟用地面平面')
        if (state.get('obstacle') or {}).get('ground_revision')!=1:
            raise ValueError('板端平面／高度版本尚未部署；未啟用排除')
        if self.task and not self.task.done():return self.status()
        # Explicitly retire the old zone-distance model; never silently reuse it.
        result=await self.motion.request({'kind':'ground_plane_wait'})
        if not result.get('ok'):raise ValueError(result.get('error','無法停用舊地面模型'))
        self.enabled=True;self.model=None
        self.info={'phase':'acquiring','message':'收集深度並估計平面；尚未取得有效平面'}
        await self.view.start()
        self.task=asyncio.create_task(self.run())
        return self.status()

    async def stop(self):
        self.enabled=False
        if self.task:
            self.task.cancel();await asyncio.gather(self.task,return_exceptions=True);self.task=None
        self.model=None;self.info={'phase':'off','message':'地面平面／高度判斷關閉'}
        # ToF viewer lease expires normally; another viewer may still be using it.

    async def run(self):
        history=deque(maxlen=16);candidate=None;matches=0;head_ref=None;signature=None;last_seq=None
        follow_candidate=None;follow_seq=None;unsupported=0
        retry_at=0.;retry_delay=1.
        try:
            while self.enabled:
                self.view.renew();snap=self.view.status();state=self.motion.status()
                if not snap.get('running',True) and time.monotonic()>=retry_at:
                    await self.view.start();snap=self.view.status()
                    retry_at=time.monotonic()+retry_delay
                    retry_delay=min(8.,retry_delay*2)
                if snap.get('fresh'):retry_delay=1.
                head=(state.get('obstacle') or {}).get('head_command')
                valid_head=isinstance(head,list) and len(head)==4 and all(type(v) in (int,float) and math.isfinite(v) for v in head)
                pose_ok=valid_head and (head_ref is None or max(abs(a-b) for a,b in zip(head,head_ref))<=.03)
                new_signature=(snap.get('sensor'),repr(snap.get('mask')))
                if not state.get('connected') or not pose_ok or signature not in (None,new_signature):
                    history.clear();self.model=None;candidate=None;matches=0;head_ref=None;follow_candidate=None
                    self.info={'phase':'waiting','message':'連線／頭部角度／遮罩改變；停止後重新估計，舊平面不再續期'}
                signature=new_signature
                idle=state.get('neutral') and not state.get('action') and state.get('policy') in ('stand','walk')
                if state.get('connected') and valid_head and snap.get('fresh') and pose_ok:
                    seq=snap['frame']['seq']
                    if seq!=last_seq:
                        history.append((time.monotonic(),snap));last_seq=seq
                    recent=[s for at,s in history if time.monotonic()-at<=3]
                    if self.model is None and idle:
                        if head_ref is None:
                            if (state.get('obstacle') or {}).get('ground_config',{}).get('enabled'):
                                result=await self.motion.request({'kind':'ground_plane_wait'})
                                if not result.get('ok'):raise ValueError(result.get('error','無法更新地面等待狀態'))
                            head_ref=list(head)
                        fit=await asyncio.to_thread(estimate_temporal_ground,recent)
                        self.info={**fit,'phase':'acquiring'}
                        if fit.get('available'):
                            same=candidate and max(abs(a-b) for a,b in zip(fit['normal'],candidate['normal']))<.03 and abs(fit['offset_mm']-candidate['offset_mm'])<10
                            matches=matches+1 if same and seq!=getattr(self,'candidate_seq',None) else 1
                            self.candidate_seq=seq;candidate=fit
                            if matches>=3:
                                self.model={'kind':'plane','tracked':True,'sensor':snap['sensor'],'head_reference':head_ref,
                                    'normal':fit['normal'],'offset_mm':fit['offset_mm'],'tolerance_mm':20}
                        else:candidate=None;matches=0
                    if self.model is not None:
                        # Fit current geometry even during walking: the body changes sensor tilt/height.
                        # Require broad planar support, two matching observations, and bounded updates.
                        fit=await asyncio.to_thread(estimate_ground,snap,min_support=8,lower_row=4)
                        if bounded_plane(self.model,fit):
                            consistent=(follow_candidate and seq!=follow_seq
                                and max(abs(a-b) for a,b in zip(fit['normal'],follow_candidate['normal']))<=.05
                                and abs(fit['offset_mm']-follow_candidate['offset_mm'])<=20)
                            follow_candidate=fit;follow_seq=seq
                            if consistent:self.model={**self.model,'normal':fit['normal'],'offset_mm':fit['offset_mm']}
                        else:follow_candidate=None;follow_seq=None
                        if plane_support(snap,self.model):
                            unsupported=0
                            result=await self.motion.request({'kind':'ground_plane_update','model':self.model,'mask':snap['mask']})
                            if result.get('ok'):
                                self.info={'phase':'active','message':'平面高度判斷啟用；每 0.5 秒追蹤，2 秒未驗證則警示續行',
                                    'sensor_plane_distance_mm':round(-self.model['offset_mm'],1),'tolerance_mm':20,'seq':seq}
                            else:
                                self.info={'phase':'waiting','message':result.get('error','板端未接受平面')}
                                self.model=None;history.clear();candidate=None;matches=0;head_ref=None
                        else:
                            unsupported+=1
                            self.info={'phase':'waiting','message':'地面支持點不足／與既有平面不符；警示續行'}
                            if idle and unsupported>=4:
                                self.model=None;candidate=None;matches=0;history.clear();head_ref=None
                                unsupported=0;follow_candidate=None;follow_seq=None
                elif not snap.get('fresh'):
                    history.clear();self.info={'phase':'waiting','message':'深度資料過期；警示續行'}
                await asyncio.sleep(.5)
        except asyncio.CancelledError:raise
        except Exception as error:
            self.info={'phase':'error','message':'地面追蹤失敗：'+type(error).__name__+'；警示續行'}
            self.enabled=False
