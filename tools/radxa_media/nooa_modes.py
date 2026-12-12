"""A delegated controller belongs to one mobile WebSocket for its lifetime."""
import asyncio
import math
import time


class OwnedMode:
    def __init__(self, request_json, idle, voice, autod):
        self.request, self.idle = request_json, idle
        self.voice, self.autod = voice, autod
        self.kind = self.key = self.lease = None
        self.last_poll = 0.
        self.lock = asyncio.Lock()

    async def call(self, method, params):
        async with self.lock:
            if method == 'nooa.mode_start':
                if self.kind or set(params) != {'mode','seconds'}:
                    raise ValueError('模式忙碌或參數錯誤')
                kind, seconds = params['mode'], params['seconds']
                if kind not in ('laser','cruise') or type(seconds) not in (int,float) or not math.isfinite(seconds) or not 1 <= seconds <= (115 if kind=='laser' else 295):
                    raise ValueError('模式或時間超出範圍')
                await self.idle()
                if kind=='laser':
                    result=await self.request(self.voice,'/native/laser',{'action':'start'})
                    key=result.get('session') if result.get('ok') is True else None
                else:
                    caps=await self.request(self.autod,'/api/nooa-capabilities')
                    if caps.get('stop_owned') is not True:raise ValueError('巡航服務需支援依場次停止')
                    result=await self.request(self.autod,'/api/start',dict(seconds=max(10,seconds+5),radius=1.5,mode='unlocalized',showcase=False))
                    key=result.get('id')
                    self.lease=result.get('lease')
                    if not self.lease:raise ValueError('巡航未核發控制權')
                if not isinstance(key,str) or not key:raise ValueError('未取得本次模式的場次')
                self.kind,self.key,self.last_poll=kind,key,time.monotonic()
                return dict(ok=True,session=key)
            if not self.kind or params!={'session':self.key}:raise ValueError('場次已結束或不屬於此連線')
            if method=='nooa.mode_stop':return await self.stop()
            if method!='nooa.mode_poll':raise ValueError('未知操作')
            self.last_poll=time.monotonic()
            if self.kind=='cruise':
                reply=await self.request(self.autod,'/api/heartbeat',dict(id=self.key,lease=self.lease))
                if reply.get('ok') is not True:raise ValueError('巡航控制權已變更')
                return dict(ok=True,session=self.key)
            game=(await self.request(self.voice,'/native/laser')).get('game') or {}
            if game.get('session')!=self.key or game.get('mode')!='laser' or game.get('state')!='active':
                raise ValueError('追蹤控制權已變更或提前結束')
            return dict(ok=True,session=self.key,seen=game.get('seen'))

    async def stop(self):
        if not self.kind:return {}
        key=self.key
        if self.kind=='laser':
            end=await self.request(self.voice,'/native/laser',dict(action='stop',session=key))
            if end.get('state')!='stopped' or end.get('ok') is not True:raise ValueError('追蹤未確認停止')
        else:
            end=await self.request(self.autod,'/api/stop-owned',dict(id=key,lease=self.lease))
            if end.get('ok') is not True:raise ValueError('巡航未確認停止要求')
        self.kind=self.key=self.lease=None
        return dict(ok=True,session=key)

    async def disconnect(self):
        async with self.lock:
            await self.stop()
