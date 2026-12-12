"""B double tap: preserve native single-B pose mode; start only after release."""
import asyncio
import json

B=305
class AutodButton:
    def __init__(self,agent,path='/run/duck-autod/control.sock'):
        self.agent=agent;self.path=path;self.first=None;self.down=None;self.second=False
        self.pending=None;self.seq=0;self.blocked_until=0.
        self.status={'message':'快速雙按 B：無定位完整展示 120 秒；單按保留原功能','result':'idle'}

    def clear(self):
        self.first=self.down=self.pending=None;self.second=False

    def report(self,report,was_autonomous=False):
        core=self.agent.core;now=core.clock();kind=report.get('report')
        if kind in ('attached','detached'):
            self.clear();self.seq=0;return
        if kind!='frame' or not core.pad:return
        seq=report.get('seq',0)
        if type(seq) is not int or seq<=self.seq:return
        self.seq=seq
        if was_autonomous:
            self.clear();self.blocked_until=now+1.
            return
        if now<self.blocked_until or report.get('after_drop') or report.get('socket_dropped'):
            self.clear();return
        if not core.neutral(ignore_buttons=(B,)):
            self.clear();return
        for event in report.get('events',[]):
            if event.get('kind')!=1:continue
            if event.get('code')!=B:
                self.clear();return
            value=event.get('value')
            if value==1 and self.down is None:
                self.pending=None;self.down=now
                self.second=self.first is not None and now-self.first<=.65
                if not self.second:self.first=None
            elif value==0 and self.down is not None:
                duration=now-self.down;self.down=None
                if duration>.35:self.clear();continue
                if self.second:
                    self.pending={'context':core.context(),'ready':now+.15,'expires':now+.8}
                    self.first=None;self.second=False
                else:self.first=now

    async def dispatch(self,context):
        reader,writer=await asyncio.wait_for(asyncio.open_unix_connection(self.path),.5)
        try:
            writer.write((json.dumps({'kind':'start_unlocalized','context':context})+'\n').encode())
            await writer.drain()
            reply=json.loads(await asyncio.wait_for(reader.readline(),1.))
            if not reply.get('ok'):raise RuntimeError(reply.get('error','展示未啟動'))
            return reply
        finally:
            writer.close();await writer.wait_closed()

    async def tick(self):
        p=self.pending
        if not p:return
        c=self.agent.core;now=c.clock()
        if c.context()!=p['context'] or not c.pad or not c.neutral() or self.agent.autod.owner is not None:
            self.clear();return
        if now>p['expires']:
            self.clear();self.status={'result':'cancelled','message':'雙按 B 未啟動：請先回到一般走路模式'};return
        if now<p['ready'] or not c.pad_ready or now-c.pad_at>.25 or self.agent.pad_body_active:return
        self.pending=None;self.blocked_until=now+1.
        try:
            await self.dispatch(p['context'])
            self.status={'result':'started','message':'B 雙按已啟動無定位完整展示（120 秒）'}
        except (OSError,ValueError,RuntimeError,TimeoutError) as e:
            self.status={'result':'failed','message':'B 雙按未啟動：'+str(e)}

    async def run(self):
        while True:
            await self.tick();await asyncio.sleep(.02)
