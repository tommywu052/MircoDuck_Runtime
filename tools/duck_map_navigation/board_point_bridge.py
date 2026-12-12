"""Board-local watchdog for the Rust trial driver. Default is observation only.

No services/configuration are changed. A missing frontend response, conflicting
command, stale state, malformed packet, or end of input ends a live trial.
"""
import argparse
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import threading
import time


def rpc(path,method,params=None,timeout=.15):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(timeout);s.connect(path)
        s.sendall((json.dumps(dict(jsonrpc='2.0',id=1,method=method,params=params or {}))+'\n').encode())
        result=json.loads(s.makefile().readline())
        if 'error' in result:raise RuntimeError(str(result['error']))
        if result.get('result',{}).get('accepted') is False:raise RuntimeError('Daemon rejected command: '+str(result))
        return result


def valid_command(value):
    import math
    return isinstance(value,list) and len(value)==3 and all(isinstance(x,(float,int)) and math.isfinite(x) for x in value) and 0<=value[0]<=.2 and value[1]==0 and abs(value[2])<=.4


def read_reply(timeout=.15,stream=None):
    stream=sys.stdin if stream is None else stream
    deadline=time.monotonic()+timeout;data=bytearray()
    while True:
        remaining=deadline-time.monotonic()
        if remaining<=0 or not select.select([stream.fileno()],[],[],remaining)[0]:
            raise TimeoutError('Rust driver watchdog expired')
        chunk=os.read(stream.fileno(),4096)
        if not chunk:raise EOFError('Rust driver disconnected')
        data.extend(chunk)
        if len(data)>8192:raise ValueError('Response exceeds size limit')
        if b'\n' in data:
            line,trailing=bytes(data).split(b'\n',1)
            if trailing.strip():raise ValueError('Pipelined command is not allowed')
            return json.loads(line)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--socket',default='/run/robotd.sock')
    ap.add_argument('--out',type=Path,required=True);ap.add_argument('--live',action='store_true')
    ap.add_argument('--core',type=Path,help='Native board Rust core; stdin then carries supervisor heartbeats only')
    ap.add_argument('--distance',type=float,default=.2);ap.add_argument('--speed',type=float,default=.15)
    ap.add_argument('--seconds',type=float,default=20);a=ap.parse_args()
    if not .1<=a.distance<=.5 or not .06<=a.speed<=.2 or not 1<=a.seconds<=20:raise ValueError('Trial bounds')
    a.out.mkdir(parents=True,exist_ok=False)
    latest={};condition=threading.Condition();done=threading.Event()
    expected=[0.,0.,0.];last_write=0.;stop_attempts=[];final='not_started';commands_sent=0
    def collect():
        try:
            with socket.socket(socket.AF_UNIX) as s:
                s.settimeout(.3);s.connect(a.socket)
                s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
                with s.makefile() as f:
                    while not done.is_set():
                        line=f.readline()
                        if not line:raise RuntimeError('State stream ended')
                        msg=json.loads(line)
                        if msg.get('method')=='robot.state':
                            with condition:
                                latest.update(state=msg['params'],received=time.monotonic());condition.notify()
        except Exception as e:
            with condition:latest['error']=str(e);condition.notify()
    worker=threading.Thread(target=collect,daemon=True)
    worker.start();start=time.monotonic();last_t=None;seq=0;offset=None;core=None
    heartbeat={'at':start,'error':None};latencies=[]
    def supervise():
        try:
            pending=bytearray()
            while not done.is_set():
                if not select.select([sys.stdin.fileno()],[],[],.05)[0]:
                    if time.monotonic()-heartbeat['at']>.5:raise TimeoutError('Heartbeat expired')
                    continue
                chunk=os.read(sys.stdin.fileno(),4096)
                if not chunk:raise EOFError('Supervisor disconnected')
                pending.extend(chunk)
                if len(pending)>8192:raise ValueError('Heartbeat too large')
                while b'\n' in pending:
                    line,_,rest=pending.partition(b'\n');pending=bytearray(rest)
                    if json.loads(line)!={'heartbeat':True}:raise RuntimeError('Operator abort or invalid heartbeat')
                    heartbeat['at']=time.monotonic()
        except Exception as e:heartbeat['error']=str(e)
    try:
        if a.core:
            threading.Thread(target=supervise,daemon=True).start()
            core=subprocess.Popen([str(a.core),str(a.distance),'alpha16',str(a.speed),'hello'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0)
            if read_reply(timeout=1,stream=core.stdout).get('event')!='ready':raise RuntimeError('Native core not ready')
        if not rpc(a.socket,'robot.health').get('result',{}).get('healthy'):raise RuntimeError('Health not ready')
        with (a.out/'bridge.jsonl').open('w') as log:
            while time.monotonic()-start<(a.seconds if a.core or a.live else 65):
                if a.core and (heartbeat['error'] or time.monotonic()-heartbeat['at']>.5):raise RuntimeError('Supervisor heartbeat lost: '+str(heartbeat['error']))
                with condition:
                    condition.wait_for(lambda:'error' in latest or ('state' in latest and latest['state']['t']!=last_t and latest['received']>last_write+.025),timeout=.12)
                    if 'error' in latest:raise RuntimeError(latest['error'])
                    if 'state' not in latest or latest['state']['t']==last_t or latest['received']<=last_write+.025:raise TimeoutError('Fresh state timeout')
                    state=latest['state'];received=latest['received']
                t=state['t'];last_t=t;now=time.monotonic()
                if offset is None:offset=received-t
                # Keeps daemon timestamp age visible even if the socket buffers old ticks.
                age=max(now-received,now-offset-t,0.)
                requested=state['move']['requested']
                conflict=a.live and max(abs(x-y) for x,y in zip(requested,expected))>=.002
                safety=state['safety'];healthy=not safety['fallen'] and not safety['limp'] and state['loop']['hz']>40
                packet=dict(t=t,now=t+age,position=state['odom']['position'],yaw=state['odom']['yaw'],
                    healthy=healthy,ready=age<=.12 and state['policy'] in ('stand','walk'),manual_override=conflict)
                if a.core:
                    begun=time.monotonic();core.stdin.write((json.dumps(packet)+'\n').encode())
                    result=read_reply(timeout=.10,stream=core.stdout);latencies.append(time.monotonic()-begun)
                    answer=dict(seq=seq,control=result['control'])
                else:
                    print(json.dumps(dict(seq=seq,packet=packet)),flush=True)
                    answer=read_reply()
                if answer.get('seq')!=seq:raise ValueError('Response sequence mismatch')
                control=answer['control'];command=control['command']
                if not valid_command(command):raise ValueError('Command exceeds first-trial bounds')
                if a.live and (conflict or not healthy or age>.12):raise RuntimeError('Safety or command conflict')
                log.write(json.dumps(dict(seq=seq,packet=packet,control=control,live=a.live))+'\n');log.flush()
                if control['terminal']:
                    final=control['state'];break
                if a.live:
                    if a.core and (heartbeat['error'] or time.monotonic()-heartbeat['at']>.5):raise RuntimeError('Supervisor heartbeat lost')
                    # Recheck after the remote calculation: a web stop or disable
                    # received while waiting must not be overwritten by this reply.
                    with condition:
                        current=latest['state'];current_received=latest['received']
                    if (current['policy'] not in ('stand','walk') or current['safety']['fallen'] or current['safety']['limp']
                            or current['loop']['hz']<=40 or time.monotonic()-current_received>.12
                            or time.monotonic()-offset-current['t']>.12
                            or max(abs(x-y) for x,y in zip(current['move']['requested'],expected))>=.002):
                        raise RuntimeError('Safety or command conflict after response')
                    rpc(a.socket,'robot.move',dict(vx=command[0],vy=0.,vyaw=command[2]));commands_sent+=1
                    expected=command;last_write=time.monotonic()
                if a.core and seq%25==0:print(json.dumps(dict(event='progress',state=control['state'],relative=control['relative'])),flush=True)
                seq+=1
            else:raise TimeoutError('Bridge overall timeout')
    except BaseException as e:
        final=type(e).__name__+': '+str(e)
    finally:
        done.set()
        if a.live:
            for _ in range(3):
                try:rpc(a.socket,'robot.stop');stop_attempts.append('acknowledged')
                except Exception as e:stop_attempts.append(str(e))
                time.sleep(.02)
        if core:
            core.stdin.close()
            try:core.wait(timeout=.3)
            except subprocess.TimeoutExpired:core.kill();core.wait()
        (a.out/'result.json').write_text(json.dumps(dict(result=final,live=a.live,commands_sent=commands_sent,
            stop_attempts=stop_attempts,hardware_accuracy_validated=False,native_core=bool(a.core),
            core_max_roundtrip_s=max(latencies,default=None)),indent=2))
        print(json.dumps(dict(event='finished',result=final,commands_sent=commands_sent)),flush=True)

if __name__=='__main__':main()
