import asyncio,json,os,socket,subprocess,sys,tempfile,time
from pathlib import Path
import aiohttp

ROOT=Path(__file__).resolve().parents[1]
BIN=Path(os.environ.get('DUCK_TEST_BIN_DIR', str(ROOT/'controller/target/release')))
sys.path.insert(0,str(ROOT/'scripts'))
from find_onnxruntime import find_library

def rpc(path,method):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(4);s.connect(str(path))
        s.sendall((json.dumps(dict(jsonrpc='2.0',id=1,method=method,params={}))+'\n').encode())
        for line in s.makefile():
            value=json.loads(line)
            if value.get('id')==1:
                if 'error' in value:raise RuntimeError(value['error'])
                return value['result']

async def check_web(port):
    async with aiohttp.ClientSession() as client:
        for _ in range(60):
            try:
                async with client.get(f'http://127.0.0.1:{port}/') as response:
                    assert response.status==200
                    assert '<html' in await response.text()
                break
            except aiohttp.ClientError:await asyncio.sleep(.1)
        else:raise RuntimeError('webd did not start')
        async with client.ws_connect(f'http://127.0.0.1:{port}/ws') as ws:
            await ws.send_json(dict(jsonrpc='2.0',id=2,method='robot.health',params={}))
            result=await ws.receive_json(timeout=5)
            assert result['id']==2 and 'result' in result,result
    print('PASS: release webd HTTP assets + real WebSocket -> fake robotd health RPC')

with tempfile.TemporaryDirectory(prefix='microduck-fake-audit-') as temp:
    folder=Path(temp);sock=folder/'robot.sock'
    config=(ROOT/'config/robotd.example.toml').read_text().replace('/opt/microduck-runtime/',str(ROOT)+'/')
    (folder/'params.toml').write_text(config)
    env=dict(os.environ,DUCK_RUNTIME_DIR=str(folder/'runtime'),ORT_DYLIB_PATH=str(find_library()),
             SOMA_BUNDLE=str(ROOT/'policies/soma-r23'),DUCK1_CATCH_PROFILE=str(ROOT/'policies/flamingo'),
             DUCK1_HEADSTAND_DIR=str(ROOT/'policies/headstand'),DUCK1_MARCH_ONNX=str(ROOT/'policies/march.onnx'),
             DUCK1_TUMBLE_ONNX=str(ROOT/'policies/tumble.onnx'),DUCK1_REPLICA_HOP=str(ROOT/'policies/hop/original.onnx'),
             DUCK1_REPLICA_HOP_C1=str(ROOT/'policies/hop/c1.onnx'),DUCK1_REPLICA_HOP_C7=str(ROOT/'policies/hop/c7.onnx'),
             DUCK1_SEATED_TRIAL=str(ROOT/'policies/seated/policy.onnx'),DUCK1_VERTICAL_HOP='0')
    with socket.socket() as free:free.bind(('127.0.0.1',0));port=free.getsockname()[1]
    log=open(folder/'fake-stack.log','w')
    daemon=subprocess.Popen([str(BIN/'robotd'),'--fake','--socket',str(sock),'--params',str(folder/'params.toml')],env=env,stdout=log,stderr=log)
    web=None
    try:
        for _ in range(100):
            if sock.exists():break
            if daemon.poll() is not None:raise RuntimeError('fake robotd exited; inspect redacted local log')
            time.sleep(.1)
        expected=['replica_hop','replica_hop_c1','replica_hop_c7','headstand_capture','headstand',
                  'march','tumble','seated_omni_trial','flamingo_catch']
        for _ in range(60):
            capabilities=rpc(sock,'robot.modelApi')
            missing=[key for key in expected if not capabilities.get(key)]
            if not missing:break
            time.sleep(.1)
        assert not missing,missing
        assert capabilities['seated_omni_trial']['mode']=='stick_follow'
        print('PASS: fake daemon loaded all nine advanced capability groups + base policies')
        web=subprocess.Popen([str(BIN/'webd'),'--host','127.0.0.1','--port',str(port),'--robot-socket',str(sock)],stdout=log,stderr=log)
        asyncio.run(check_web(port))
    finally:
        for process in [web,daemon]:
            if process is not None:
                process.terminate()
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.kill();process.wait()
        log.close()
