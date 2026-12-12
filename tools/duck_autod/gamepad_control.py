"""Local button/voice entrypoint; browser routes cannot choose this lifetime."""
import json
import os
from pathlib import Path
import socketserver
import threading

def handle(manager,packet):
    if not isinstance(packet,dict) or packet.get('kind') not in ('start_unlocalized','voice_start','voice_stop'):raise ValueError('Unknown local request')
    context=packet.get('context')
    if not isinstance(context,dict) or not isinstance(context.get('session'),str) or type(context.get('manual_seq')) is not int:
        raise ValueError('Invalid button context')
    if packet['kind']=='voice_stop':
        manager.stop('voice_stop')
        return dict(state='stopping',message='正在停止巡航')
    manager.routes.feed.touch()
    result=manager.start(seconds=120,radius=2.,mode='unlocalized',showcase=True,source='voice' if packet['kind']=='voice_start' else 'gamepad',trigger_context=context)
    ready=manager.confirm_started(result['id'])
    return {**result,'state':'started' if ready else 'preparing',
            'message':'開始巡航' if ready else '正在準備巡航，等待測距或控制就緒'}

def serve(manager,path='/run/duck-autod/control.sock'):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists():
        if not path.is_socket():raise RuntimeError('Button socket path occupied')
        path.unlink()
    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(2.)
            try:reply={'ok':True,**handle(manager,json.loads(self.rfile.readline(4096)))}
            except (OSError,ValueError,RuntimeError,KeyError) as e:reply={'ok':False,'error':str(e)}
            self.wfile.write((json.dumps(reply,ensure_ascii=False)+'\n').encode())
    class Server(socketserver.ThreadingUnixStreamServer):daemon_threads=True
    server=Server(str(path),Handler);path.chmod(0o660)
    import grp
    os.chown(path,-1,grp.getgrnam('robot').gr_gid)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    return server
