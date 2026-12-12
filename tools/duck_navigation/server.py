"""Local prototype console. Simulation and explicitly requested photos only; no motor API."""
import argparse
import base64
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time
import urllib.request
from urllib.parse import urlparse, parse_qs
import uuid
from storage import save_json as save

HERE = Path(__file__).resolve().parent
ARCHIVE_RUNS = HERE.parents[1]/'output/duck_navigation'
# Keep heavy prototype records off a nearly-full system drive. Existing records
# remain readable; no user files or installed applications are moved.
RUNS = Path(os.environ.get('DUCK_NAV_RUNS',
    'D:/CodexArtifacts/open_microduck/duck_navigation' if os.name=='nt' and Path('D:/').exists()
    else str(ARCHIVE_RUNS)))
SIM = Path('C:/Nvidia/isaac-sim-standalone-5.1.0-windows-x86_64')
SCENARIOS = ('center','offset','blocked','absent','hidden','moving','drift','sealed','chair_slow','chair_fast')
from hub_vlm import MODEL, HubGrounder
grounder = HubGrounder(RUNS/'hub-usage.jsonl')
lock = threading.Lock()
process = None
active_run = None


def terminate_tree(current):
    if current.poll() is not None:return
    if os.name=='nt':
        subprocess.run(['taskkill','/PID',str(current.pid),'/T','/F'],
                       stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,
                       creationflags=subprocess.CREATE_NO_WINDOW,timeout=10)
    else:current.terminate()


def fail_status(directory, message, phase='error'):
    status=read(directory/'status.json',{})
    status.update(running=False,phase=phase,error=message)
    save(directory/'status.json',status)


def abort_simulation(current, directory, message, phase='error'):
    try:fail_status(directory,message,phase)
    except OSError:pass  # Process state remains authoritative even if storage is unavailable.
    finally:terminate_tree(current)


def supervise(current, directory, log, progress_timeout=90., cancel_grace=3.):
    """Independent watchdog: works even when Kit blocks in a native render call."""
    started=time.monotonic()
    while current.poll() is None:
        if (directory/'cancel').exists():
            if time.time()-(directory/'cancel').stat().st_mtime >= cancel_grace:
                abort_simulation(current,directory,'任務已停止；模擬程序已清理，可以重新啟動。','cancelled')
                break
        status_path=directory/'status.json'
        progress_age=time.time()-status_path.stat().st_mtime if status_path.exists() else time.monotonic()-started
        if progress_age > progress_timeout:
            abort_simulation(current,directory,f'模擬 {progress_timeout:g} 秒沒有新進度，已停止程序。請重新啟動；詳情見 simulator.log。')
            break
        try:
            with (directory/'simulator.log').open('rb') as renderer_log:
                renderer_log.seek(max(0,renderer_log.seek(0,2)-65536))
                tail=renderer_log.read()
            if b'No device could be created' in tail or b'Failed to create any GPU devices' in tail:
                abort_simulation(current,directory,'RTX 渲染器無法建立 GPU 裝置，已停止模擬。請釋放系統資源後再試；詳情見 simulator.log。')
                break
        except OSError:pass
        time.sleep(.25)
    code=current.wait();log.close()
    status=read(directory/'status.json',{})
    if status.get('running',True):
        try:fail_status(directory,f'模擬程序已退出（代碼 {code}），未完成驗證。詳情見 simulator.log。')
        except OSError:pass
    try:save(directory/'exit.json',{'exit_code':code})
    except OSError:pass


def state_for(directory):
    status=read(directory/'status.json',{'running':True,'phase':'啟動 Isaac Sim…','steps':0})
    if status.get('running'):
        if (directory/'exit.json').exists():
            status.update(running=False,phase='error',error='模擬程序已結束；請查看 simulator.log')
        elif directory.name != active_run:
            status.update(running=False,phase='error',error='先前服務的任務已中斷；請重新啟動驗證。')
        elif process is not None and process.poll() is not None:
            status.update(running=False,phase='error',error='模擬程序已退出；狀態檔未完成更新，請查看 simulator.log。')
    if status.get('running'):
        try:status['progress_age_s']=round(max(0,time.time()-(directory/'status.json').stat().st_mtime),1)
        except OSError:status['progress_age_s']=0
    return status


def run_dir(name):
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', name):
        raise ValueError('Invalid run')
    if (RUNS/name).exists():return RUNS/name
    if (ARCHIVE_RUNS/name).exists():return ARCHIVE_RUNS/name
    return RUNS/name


def read(path, default):
    try: return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError): return default


class Handler(BaseHTTPRequestHandler):
    def reply(self, value, status=200, kind='application/json; charset=utf-8'):
        body = json.dumps(value, ensure_ascii=False).encode() if isinstance(value, (dict,list)) else value
        self.send_response(status)
        self.send_header('Content-Type',kind)
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.end_headers(); self.wfile.write(body)

    def do_GET(self):
        p = urlparse(self.path)
        try:
            if p.path == '/':
                return self.reply((HERE/'index.html').read_bytes(),kind='text/html; charset=utf-8')
            if p.path == '/api/info':
                return self.reply({'runs_directory':str(RUNS),'archive_directory':str(ARCHIVE_RUNS),
                                   'records_free_bytes':shutil.disk_usage(RUNS).free,
                                   'provider':'nvidia-inference-hub','model':MODEL,'azure_fallback':False})
            if p.path == '/api/runs':
                directories={d.name:d for root in (ARCHIVE_RUNS,RUNS) if root.exists()
                             for d in root.iterdir() if d.is_dir() and (d/'job.json').exists()}
                return self.reply([{'id':d.name,'status':state_for(d),
                                    'job':read(d/'job.json',{})}
                                   for d in sorted(directories.values(),key=lambda x:x.stat().st_mtime,reverse=True)])
            if p.path == '/api/state':
                directory = run_dir(parse_qs(p.query).get('run',[''])[0])
                status = state_for(directory)
                return self.reply({'status':status,'trace':read(directory/'trace.json',[]),
                                   'report':read(directory/'report.json',None)})
            if p.path.startswith('/media/'):
                _,_,name,filename = p.path.split('/')
                directory = run_dir(name)
                if not re.fullmatch(r'frame-\d{3}\.jpg',filename): raise ValueError('Invalid frame')
                return self.reply((directory/filename).read_bytes(),kind='image/jpeg')
            return self.reply({'error':'Not found'},404)
        except (ValueError,OSError): self.reply({'error':'Not found'},404)

    def do_POST(self):
        global process, active_run
        origin = self.headers.get('Origin')
        if self.headers.get('Host') != f'127.0.0.1:{self.server.server_port}' or (origin and origin != f'http://127.0.0.1:{self.server.server_port}'):
            return self.reply({'error':'Origin rejected'},403)
        try:
            size = int(self.headers.get('Content-Length',0))
            if not 0 < size <= (2000000 if self.path=='/api/ground' else 4096): raise ValueError('Invalid request size')
            data = json.loads(self.rfile.read(size))
            if self.path == '/api/ground':
                return self.reply(grounder.ground(base64.b64decode(data['image'],validate=True),data['goal'],
                                                  run=data.get('run'),step=data.get('step')))
            if self.path == '/api/start':
                scenario = data.get('scenario','center')
                goal = data.get('goal','走到門口')
                max_steps = data.get('max_steps',180)
                if scenario not in SCENARIOS or not isinstance(goal,str) or not 0 < len(goal) <= 120:
                    raise ValueError('Invalid scenario or goal')
                if type(max_steps) is not int or not 1 <= max_steps <= 180:
                    raise ValueError('max_steps must be an integer between 1 and 180')
                with lock:
                    if process and process.poll() is None:
                        return self.reply({'error':'已有模擬在執行，請先停止或等待完成'},409)
                    if shutil.disk_usage(RUNS).free < 1024**3:
                        raise ValueError('驗證紀錄所在磁碟不足 1 GB，請先釋放空間；沒有啟動模擬。')
                    if os.name=='nt' and shutil.disk_usage('C:/').free < 128*1024**2:
                        raise ValueError('系統 C 槽不足 128 MB；暫停啟動以免渲染器卡住，請先釋放空間。')
                    name = datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:5]
                    chair_test=scenario in ('chair_slow','chair_fast')
                    directory = run_dir(name); directory.mkdir(parents=True)
                    save(directory/'status.json',{'running':True,'phase':'啟動渲染器與模擬場景…','steps':0})
                    (directory/'job.json').write_text(json.dumps({'scenario':scenario,'goal':goal,
                        'model':None if chair_test else MODEL,
                        'provider':'local-rgb-tof-fixture' if chair_test else 'nvidia-inference-hub',
                        'max_steps':max_steps,'graphics_api':'d3d12',
                        'bridge_url':f'http://127.0.0.1:{self.server.server_port}/api/ground'},ensure_ascii=False),encoding='utf-8')
                    log = (directory/'simulator.log').open('wb')
                    child_env=os.environ.copy()
                    temporary=RUNS/'runtime-temp';temporary.mkdir(exist_ok=True)
                    child_env.update(TEMP=str(temporary),TMP=str(temporary))
                    # All arguments are generated local paths. User text stays in JSON, not a shell.
                    process = subprocess.Popen([str(SIM/'python.bat'),str(HERE/'isaac_door.py'),
                        '--job',str(directory/'job.json')],stdout=log,stderr=subprocess.STDOUT,
                        cwd=str(HERE.parents[1]),env=child_env,
                        creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0)
                    current = process
                    active_run=name
                    threading.Thread(target=supervise,args=(current,directory,log),daemon=True).start()
                return self.reply({'run':name})
            if self.path == '/api/stop':
                directory=run_dir(data['run'])
                (directory/'cancel').touch()
                status=read(directory/'status.json',{})
                if data['run']==active_run and process and process.poll() is None:
                    status.update(phase='停止中，正在清理模擬程序…')
                    save(directory/'status.json',status)
                return self.reply({'ok':True})
            if self.path == '/api/photo':
                from PIL import Image,ImageDraw
                from vlm import ground
                name = 'photo-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:5]
                directory=run_dir(name); directory.mkdir(parents=True)
                req=urllib.request.Request('http://127.0.0.1:19541/native/photo',data=b'{}',
                    headers={'Origin':'http://127.0.0.1:19541','X-Duck-Camera':'1','Content-Type':'application/json'})
                with urllib.request.urlopen(req,timeout=40) as r: image=Image.open(io.BytesIO(r.read())).convert('RGB')
                inference={}
                parsed,raw,latency=ground(image,data.get('goal','走到門口'),MODEL,
                    bridge_url=f'http://127.0.0.1:{self.server.server_port}/api/ground',
                    metadata=inference,run=name,step=0)
                if parsed:
                    b=parsed['box'];w,h=image.size
                    ImageDraw.Draw(image).rectangle((b[0]*w,b[1]*h,b[2]*w,b[3]*h),outline='lime',width=3)
                image.save(directory/'frame-000.jpg')
                (directory/'job.json').write_text(json.dumps({'scenario':'robot-photo','goal':data.get('goal','走到門口')}))
                report={'outcome':'photo_only','detection':raw,'vlm_latency_s':latency,
                        'inference':inference,'hardware_motor_commands':0}
                (directory/'report.json').write_text(json.dumps(report,ensure_ascii=False),encoding='utf-8')
                (directory/'status.json').write_text(json.dumps({'running':False,'phase':'實機單張辨識完成，未移動',
                    'steps':1,'frame':'frame-000.jpg'},ensure_ascii=False),encoding='utf-8')
                return self.reply({'run':name})
            self.reply({'error':'Not found'},404)
        except Exception as e:
            self.reply({'error':str(e)},400)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=19561)
    args=parser.parse_args();RUNS.mkdir(parents=True,exist_ok=True)
    print(f'Duck navigation prototype: http://127.0.0.1:{args.port}/',flush=True)
    ThreadingHTTPServer(('127.0.0.1',args.port),Handler).serve_forever()
