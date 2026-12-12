"""Autod client of the existing live gamepad proxy; never manages padd.service."""
import json
import socket
import threading
from leg_navigation import Hardware

class ControlRevoked(RuntimeError):pass

class ManualPriorityHardware(Hardware):
    manual_priority=True
    def __init__(self,path,marker,gateway='/run/radxa-voice/autod.sock',client_name='autod'):
        super().__init__(path,marker)
        self.client_name=client_name
        self.gateway=gateway;self.client=None;self.reader=None;self.seq=0
        self.io=threading.RLock();self.halt=threading.Event();self.keeper=None
        self.revoked=False;self.revoke_reason=''

    def request(self,kind,**params):
        with self.io:
            if self.client is None:raise ControlRevoked('autod_not_acquired')
            self.seq+=1
            try:
                self.client.sendall((json.dumps(dict(id=self.seq,kind=kind,**params),allow_nan=False)+'\n').encode())
                line=self.reader.readline(65536)
                if not line:raise EOFError('autod_gateway_disconnected')
                reply=json.loads(line)
                if reply.get('id')!=self.seq:raise RuntimeError('autod_ack_mismatch')
                if not reply.get('ok'):raise ControlRevoked(reply.get('error','autod_rejected'))
                return reply
            except Exception as e:
                self.revoked=True;self.revoke_reason=str(e)
                raise ControlRevoked(self.revoke_reason) from e

    def acquire(self,expected_context=None):
        self.revoked=False;self.revoke_reason='';self.halt.clear()
        self.client=socket.socket(socket.AF_UNIX);self.client.settimeout(.3)
        try:
            self.client.connect(self.gateway);self.reader=self.client.makefile('rb')
            self.request('acquire',client=self.client_name,expected_context=expected_context)
            self.keeper=threading.Thread(target=self.keepalive,daemon=True);self.keeper.start()
        except Exception:
            self.release();raise

    def control_status(self):
        try:
            with socket.socket(socket.AF_UNIX) as probe:
                probe.settimeout(.3);probe.connect(self.gateway)
                probe.sendall(b'{"id":1,"kind":"status"}\n')
                with probe.makefile('rb') as reader:reply=json.loads(reader.readline(65536))
            if reply.get('protocol')!=3:raise RuntimeError('請更新共同控制權服務')
            return reply
        except OSError as e:raise RuntimeError('手柄優先介面未連線，請先安裝新版指令轉接層') from e

    def check_ready(self):
        reply=self.control_status()
        if not reply.get('available'):
            owner=reply.get('owner')
            if owner:raise RuntimeError(('自主展示' if owner=='autod' else '導航')+'執行中，請先停止再開始另一項任務')
            reason=reply.get('unavailable_reason','manual_priority_unavailable')
            raise RuntimeError({'manual_takeover':'請將正在操作的手柄回中並放開按鍵',
                'manual_pose_mode':'請先按 B 離開身體姿態模式',
                'manual_or_voice_action':'請先完成目前的手動或語音動作',
                'pad_proxy_disconnected':'控制連線尚未就緒，請稍候'}.get(reason,'控制介面尚未就緒：'+reason))

    def keepalive(self):
        while not self.halt.wait(.1):
            try:self.request('heartbeat')
            except ControlRevoked:return

    def ensure_control(self):
        if self.revoked:raise ControlRevoked(self.revoke_reason)

    def send(self,items):
        self.ensure_control()
        replies=self.request('frame',items=list(items))['replies']
        for reply in replies:
            if reply.get('error') or reply.get('result',{}).get('accepted') is False:
                raise RuntimeError('robot_frame_rejected:'+str(reply))
        return replies

    def call(self,method,params=None):
        # Telemetry/health are read-only and do not acquire the motion lease.
        if method in ('robot.health','robot.state'):return super().call(method,params)
        if self.client is None:
            if method=='robot.stop':return dict(result=dict(accepted=True,reason='autod_not_owner'))
            raise ControlRevoked('autod_not_acquired')
        return self.send([(method,params or {})])[0]

    def release(self):
        self.halt.set()
        if self.keeper and self.keeper is not threading.current_thread():self.keeper.join(.5)
        with self.io:
            if self.client and self.reader and not self.revoked:
                try:self.request('release')
                except ControlRevoked:pass
            if self.reader:self.reader.close()
            if self.client:self.client.close()
            self.reader=self.client=None;self.keeper=None

    def close(self):
        # FullAutod closes its tick channel before cleanup/release. This object
        # is the channel too, so only release() ends its ownership.
        pass
