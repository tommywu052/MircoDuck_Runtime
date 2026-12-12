"""Manual-first autonomous lease on the existing pad proxy's ordered robot stream.

No ONNX, policy state machine, torque commands, or pad service management here.
Both writers share the same upstream socket: reset precedes manual input and
late autonomous frames are rejected, including cleanup from a revoked client.
"""
import asyncio
import json
import secrets

LEASE_SECONDS=.4
ALLOWED={'robot.move','robot.head','robot.pose','robot.mouth','robot.sound','robot.stop','robot.do'}
NEUTRAL=[('robot.stop',{}),('robot.head',dict(neck_pitch=0.,head_pitch=0.,head_yaw=0.,head_roll=0.)),
         ('robot.pose',dict(z=0.,pitch=0.,roll=0.,active=False)),('robot.mouth',dict(open=0.)),
         ('robot.sound',dict(tag='wheee',hold=False))]

def wire(packet):return (json.dumps(packet,allow_nan=False,separators=(',',':'))+'\n').encode()

def manual_packet(packet):
    method=packet.get('method');p=packet.get('params') or {}
    if method=='robot.move':return any(abs(p.get(k,0))>.001 for k in ('vx','vy','vyaw'))
    if method=='robot.head':return any(abs(p.get(k,0))>.02 for k in ('neck_pitch','head_pitch','head_yaw','head_roll'))
    if method=='robot.pose':return bool(p.get('active')) or any(abs(p.get(k,0))>.001 for k in ('z','pitch','roll'))
    if method=='robot.mouth':return p.get('open',0)>.03
    if method=='robot.sound':return p.get('hold') is not False
    return method in ('robot.enable','robot.init','robot.relax','robot.do','robot.stop','robot.setMode','robot.shutdown')

class AutodArbiter:
    def __init__(self,agent):
        self.agent=agent;self.owner=None;self.context=None;self.at=-1e9
        self.reason='idle';self.client_name=None;self.pending={};self.seq=0;self.prefix='autod-'+secrets.token_hex(8)+'-'

    @property
    def core(self):return self.agent.core

    def availability(self):
        c=self.core
        if self.agent.dry_run:return 'proxy_dry_run'
        if self.agent.pad_upstream is None:return 'pad_proxy_disconnected'
        # An attached, actively used pad takes priority. Absence is not a gate.
        if c.pad and not c.neutral():return 'manual_takeover'
        if c.pad and getattr(self.agent,'pad_body_active',False):return 'manual_pose_mode'
        if c.plan or c.envelopes or c.had_overlay or c.voice_ready or c.voice_preparing:return 'manual_or_voice_action'
        return ''

    def check(self):
        if self.owner is not None:
            reason=self.availability()
            if not reason and self.core.context()!=self.context:reason='manual_takeover'
            if not reason and self.core.clock()-self.at>LEASE_SECONDS:reason='autod_lease_expired'
            if reason:self.revoke(reason)
        return self.owner is not None

    def reset(self):
        writer=self.agent.pad_upstream
        if writer is not None:
            writer.write(b''.join(wire(dict(jsonrpc='2.0',method=m,params=p)) for m,p in NEUTRAL))

    def revoke(self,reason):
        if self.owner is None:return
        self.owner=None;self.client_name=None;self.reason=reason
        # Synchronous write into the SAME stream as the following manual packet.
        # There is no delayed cleanup that could cancel the new operator command.
        self.reset()

    def acquire(self,owner,client_name='autod',expected_context=None):
        self.check()
        if client_name not in ('autod','navigation'):raise ValueError('invalid_control_client')
        if self.owner is not None:raise RuntimeError('control_busy:'+self.client_name)
        if expected_context is not None and expected_context!=self.core.context():raise RuntimeError('shortcut_cancelled_by_manual_input')
        reason=self.availability()
        if reason:raise RuntimeError(reason)
        self.owner=owner;self.client_name=client_name;self.context=self.core.context();self.at=self.core.clock();self.reason='active'

    def pad_lifecycle(self,before):
        # Connection alone is not manual input. Preserve any earlier real input.
        if self.owner is not None and self.context==before:self.context=self.core.context()

    def require(self,owner):
        if not self.check() or self.owner is not owner:raise RuntimeError(self.reason if self.owner is None else 'autod_not_owner')

    def filter_pad(self,packet):
        self.check()
        if self.owner is None:return False
        if manual_packet(packet):
            self.revoke('manual_takeover');return False
        # Only neutral periodic intent is suppressed. Reads and other RPCs pass.
        return packet.get('method') in ('robot.move','robot.head','robot.pose','robot.mouth','robot.sound')

    def response(self,packet):
        ident=packet.get('id')
        if not isinstance(ident,str) or not ident.startswith(self.prefix):return False
        future=self.pending.get(ident)
        if future and not future.done():future.set_result(packet)
        return True

    async def frame(self,owner,items):
        if not isinstance(items,list) or not 1<=len(items)<=8:raise ValueError('invalid_autod_frame')
        for item in items:
            if not isinstance(item,list) or len(item)!=2 or item[0] not in ALLOWED or not isinstance(item[1],dict):
                raise ValueError('invalid_autod_intent')
            if item[0]=='robot.do' and item[1].get('skill') not in ('ground_pick','roulade','sit_toggle'):
                raise ValueError('invalid_autod_skill')
        # No await between the last ownership check and writing the entire frame.
        self.require(owner);self.at=self.core.clock()
        futures=[];packets=[];ids=[]
        try:
            for method,params in items:
                self.seq+=1;ident=self.prefix+str(self.seq)
                future=asyncio.get_running_loop().create_future()
                self.pending[ident]=future;ids.append(ident);futures.append(future)
                packets.append(dict(jsonrpc='2.0',id=ident,method=method,params=params))
            self.agent.pad_upstream.write(b''.join(wire(p) for p in packets))
            results=await asyncio.wait_for(asyncio.gather(*futures),.2)
            self.require(owner)
            return results
        finally:
            for ident in ids:self.pending.pop(ident,None)

    def disconnected(self):
        self.revoke('pad_proxy_disconnected')
        for future in self.pending.values():
            if not future.done():future.set_exception(RuntimeError('pad_proxy_disconnected'))

    async def watchdog(self):
        while True:
            self.check()
            await asyncio.sleep(.02)

    async def client(self,reader,writer):
        owner=object();acquired=False
        try:
            while line:=await reader.readline():
                packet={}
                try:
                    packet=json.loads(line)
                    if not isinstance(packet,dict):raise ValueError('invalid_request')
                    kind=packet.get('kind');result={}
                    if kind=='status':
                        self.check()
                        unavailable=('control_busy:'+self.client_name) if self.owner is not None else self.availability()
                        shortcut=getattr(self.agent,'autod_button',None)
                        result=dict(protocol=3,active=self.owner is not None,owner=self.client_name,reason=self.reason,available=not unavailable,unavailable_reason=unavailable,gamepad_required=False,
                                    shortcut=shortcut.status if shortcut else None)
                    elif kind=='acquire':
                        if acquired:raise RuntimeError('new_explicit_session_required')
                        self.acquire(owner,packet.get('client','autod'),packet.get('expected_context'));acquired=True
                    elif kind=='heartbeat':self.require(owner);self.at=self.core.clock()
                    elif kind=='frame':result['replies']=await self.frame(owner,packet.get('items'))
                    elif kind=='release':
                        if self.owner is owner:self.revoke('released')
                    else:raise ValueError('unknown_autod_request')
                    reply=dict(ok=True,**result)
                except (ValueError,TypeError,KeyError,RuntimeError,TimeoutError) as e:
                    reply=dict(ok=False,error=str(e) or 'autod_rpc_timeout')
                writer.write(wire(dict(id=packet.get('id') if isinstance(packet,dict) else None,**reply)))
                await writer.drain()
        except (OSError,ConnectionError):pass
        finally:
            if self.owner is owner:self.revoke('autod_disconnected')
            writer.close()
