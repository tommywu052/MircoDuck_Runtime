"""Read-only real sensor inference on PC. Never sends any movement command."""
import argparse,json,math,shlex,statistics,sys,time
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/radxa_media'))
from remote import connect
from rl_navigation import OnnxActor,ObservationHistory
from rl_transport import sensor_packet
from rl_upstream import command_from_action

REMOTE=r'''
import json,socket,time,threading,urllib.request
end=time.monotonic()+DURATION
latest={};halt=threading.Event()
def tof():
 while not halt.is_set():
  try:
   with urllib.request.urlopen('http://127.0.0.1:8093/api/diagnostics',timeout=1) as f:d=json.load(f)
   latest['frame']=d['obstacle'].get('raw_frame')
  except Exception:pass
  halt.wait(.08)
t=threading.Thread(target=tof,daemon=True);t.start()
with socket.socket(socket.AF_UNIX) as s:
 s.settimeout(3);s.connect('/run/robotd.sock')
 s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
 with s.makefile() as f:
  for line in f:
   r=json.loads(line);now=time.monotonic()
   if r.get('method')=='robot.state':
    print(json.dumps({'raw':r['params'],'frame':latest.get('frame'),'now':now}),flush=True)
   if now>=end:break
halt.set();t.join(2)
'''

def main():
 p=argparse.ArgumentParser();p.add_argument('--model-dir',type=Path,required=True)
 p.add_argument('--out',type=Path,required=True);p.add_argument('--seconds',type=int,default=15)
 a=p.parse_args()
 if not 1<=a.seconds<=180:p.error('seconds must be 1..180')
 actor=OnnxActor(a.model_dir/'policy.onnx',a.model_dir/'manifest.json')
 history=ObservationHistory();rows=[];errors={};latencies=[];client=connect()
 a.out.parent.mkdir(parents=True,exist_ok=True)
 try:
  script='DURATION='+str(a.seconds)+'\n'+REMOTE
  _,stdout,stderr=client.exec_command('python3 -u -c '+shlex.quote(script),timeout=a.seconds+20)
  with a.out.with_suffix('.jsonl').open('w',encoding='utf-8') as f:
   for line in stdout:
    packet=json.loads(line);row={'packet':packet,'motor_commands_sent':0}
    try:
     raw,frame,now=packet['raw'],packet['frame'],packet['now']
     if not raw.get('sensor_read_ns'):raise ValueError('Missing actual sensor read time')
     state,tof=sensor_packet(raw,now,frame)
     if now-state['stamp']>.25 or now-tof['stamp']>.25:raise ValueError('Stale sensor sample')
     request=np.array([.10,0.,0.],dtype=np.float32)
     history.previous_applied=np.asarray(raw['move']['applied'],dtype=np.float32)
     obs,_=history.build(state,tof,request,now)
     begin=time.perf_counter();action=actor(obs);elapsed=(time.perf_counter()-begin)*1000
     history.previous_action=action.copy()
     command=command_from_action(action,request,history.previous_applied,
                                 True,now-tof['stamp'],.02)
     row.update(action=action.tolist(),hypothetical_command=command.tolist(),
                inference_ms=elapsed,sensor_age_ms=(now-state['stamp'])*1000,
                tof_age_ms=(now-tof['stamp'])*1000)
     latencies.append(elapsed)
    except (ValueError,KeyError,TypeError) as e:
     row['rejected']=str(e);errors[str(e)]=errors.get(str(e),0)+1
    rows.append(row);f.write(json.dumps(row,allow_nan=False)+'\n')
  code=stdout.channel.recv_exit_status()
  if code:raise RuntimeError(stderr.read().decode())
 finally:client.close()
 valid=[r for r in rows if 'action' in r]
 stats=lambda values:dict(min=min(values),median=statistics.median(values),max=max(values)) if values else None
 report=dict(read_only=True,motor_commands_sent=0,seconds=a.seconds,frames=len(rows),
             successful_inferences=len(valid),rejections=errors,model_sha256=actor.sha256,
             inference_ms=stats(latencies),
             sensor_age_ms=stats([r['sensor_age_ms'] for r in valid]),
             tof_age_ms=stats([r['tof_age_ms'] for r in valid]),
             policies=sorted(set(r['packet']['raw']['policy'] for r in rows)),
             gyro_axis_range=[stats([r['packet']['raw']['imu']['gyro'][i] for r in valid]) for i in range(3)],
             velocity_range=stats([v for r in valid for v in r['packet']['raw']['velocities']]),
             requested_velocity=[.1,0,0],hypothetical_command_range=[stats([r['hypothetical_command'][i] for r in valid]) for i in range(3)],
             passed=bool(len(valid)>=a.seconds*30),
             limitation='Real sensors with hypothetical requested velocity; no actuator output, candidate walking or navigation accuracy validation.')
 a.out.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
 print(json.dumps(report,ensure_ascii=False,indent=2))
 if not report['passed']:raise SystemExit(2)

if __name__=='__main__':main()
