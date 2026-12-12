"""Two-browser ownership fixture. Fake controller only; no robot or cloud access."""
import asyncio
import threading
from types import SimpleNamespace
from aiohttp import web
import demo_server as demo
from control_gate import ControlGate
from server import create_app
from prepare_control_owner import OUT


class Controller:
    def __init__(self):self.lock=threading.RLock();self.seq={}
    @property
    def mode(self):return demo.status['mode']
    @property
    def feedback(self):return SimpleNamespace(enabled=demo.status['enabled'])
    head=property(lambda self:demo.status['head'],lambda self,v:demo.status.update(head=v))
    twist=property(lambda self:demo.status['command'],lambda self,v:demo.status.update(command=v))
    mouth=property(lambda self:demo.status['mouth'],lambda self,v:demo.status.update(mouth=v))
    def status(self):return dict(demo.status)
    def set_mode(self,mode):
        demo.status.update(mode=mode,enabled=mode in ('hold','policy'))
        demo.status['recovery'].update(active=mode in ('shadow','policy'),phase='walk')
        demo.status['sitstand']['active']=False
        return {'mode':mode}
    def command(self,client,head,twist,mouth,**kw):
        if client['seq']<=self.seq.get(client['id'],-1):return {'ok':True,'accepted':False}
        self.seq[client['id']]=client['seq'];self.head=head;self.twist=twist;self.mouth=mouth
        demo.records.append({'client':client['id'],'head':head,'mouth':mouth})
        return {'ok':True,'accepted':True}


async def main():
    gate=ControlGate(Controller(),lambda c:c)
    async def mock(request):
        if request.path=='/app.js':return web.FileResponse(OUT/'assets/app.js')
        if request.path=='/api/status':return web.json_response(gate.status())
        handlers={'/api/command':gate.command,'/api/mode':gate.mode,'/api/control/claim':gate.claim}
        if request.path in handlers and request.method=='POST':
            try:return web.json_response(handlers[request.path](await request.json()))
            except ValueError as e:return web.json_response({'detail':str(e)},status=400)
        return await demo.mock(request)
    board=web.Application();board.router.add_route('*','/{path:.*}',mock)
    board_runner=web.AppRunner(board);await board_runner.setup();await web.TCPSite(board_runner,'127.0.0.1',19532).start()
    gateway=create_app('http://127.0.0.1:19532',{'AZURE_OPENAI_ENDPOINT':'mock','AZURE_OPENAI_API_KEY':'mock','AZURE_OPENAI_DEPLOYMENT_NAME':'isolated'},19533,voice_handler=demo.mock_voice)
    gateway['demo']=True
    runner=web.AppRunner(gateway);await runner.setup();await web.TCPSite(runner,'127.0.0.1',19533).start()
    print('Isolated two-browser fixture http://127.0.0.1:19533',flush=True)
    try:await asyncio.Event().wait()
    finally:await runner.cleanup();await board_runner.cleanup()


if __name__=='__main__':asyncio.run(main())
