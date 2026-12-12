"""Leg-odometry goal UI. Startup observes only; one browser owns one bounded run.

Run on the board with duck-nav-core. --demo uses an in-memory kinematic plant,
never robot sockets or system services. HTTP, telemetry, and control are separate.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
from board_point_bridge import rpc, read_reply
from board_point_session import voice_status

ROOT=Path(__file__).resolve().parent
REVISION='turn-pulse-r7.1'
TELEMETRY_REVISION='outlier-confirm-r5'
def wrap(a): return math.atan2(math.sin(a),math.cos(a))
def valid_command(command):
    # The measured 1.0 turn input is permitted only with zero translation.
    # Forward walking keeps its existing 0.4 angular correction limit.
    return (isinstance(command,list) and len(command)==3 and
        all(type(v) in (int,float) and math.isfinite(v) for v in command) and
        0. <= command[0] <= .20 and command[1]==0. and
        abs(command[2]) <= (1.0 if command[0]==0. else .4))
def finite_pair(value):
    return isinstance(value,list) and len(value)==2 and all(type(v) in (float,int) and math.isfinite(v) for v in value)
def write_json(path,value):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8');temp.replace(path)

class Hardware:
    demo=False
    def __init__(self,path,marker): self.path=path;self.marker=marker
    def call(self,method,params=None): return rpc(self.path,method,params)
    def stream(self,halt):
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(.3);sock.connect(self.path)
            sock.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
            with sock.makefile() as f:
                while not halt.is_set():
                    line=f.readline()
                    if not line:raise EOFError('Robot telemetry disconnected')
                    msg=json.loads(line)
                    if msg.get('method')=='robot.state':yield msg['params']
    def acquire(self):
        v=voice_status()
        if not v.get('neutral') or v.get('action') or v.get('voice_backup',{}).get('ready'):
            raise RuntimeError('請先放開搖桿，等待語音動作結束')
        active=subprocess.run(['systemctl','is-active','--quiet','padd.service'],timeout=2).returncode==0
        write_json(self.marker,dict(restore_padd=active))
        if active:subprocess.run(['systemctl','stop','padd.service'],check=True,timeout=8)
        if not self.call('robot.health')['result']['healthy']:raise RuntimeError('Robot health not ready')
    def release(self):
        if self.marker.exists():
            info=json.loads(self.marker.read_text())
            if info['restore_padd']:subprocess.run(['systemctl','start','padd.service'],check=True,timeout=8)
            self.marker.unlink()

class Demo:
    """A test plant, not MuJoCo and not evidence of hardware accuracy."""
    demo=True
    def __init__(self):
        self.command=[0.,0.,0.];self.p=[0.,0.,.12];self.yaw=0.;self.policy='stand'
        self.calls=[];self.connected=True;self.stalled=False;self.released=0;self.acquired=0
    def call(self,method,params=None):
        self.calls.append(method)
        if method=='robot.move':self.command=[params[k] for k in ('vx','vy','vyaw')]
        elif method=='robot.stop':self.command=[0.,0.,0.]
        return dict(result=dict(accepted=True,healthy=True))
    def acquire(self):self.acquired+=1
    def release(self):self.released+=1
    def stream(self,halt):
        last=time.monotonic()
        while not halt.wait(.02):
            if not self.connected:raise EOFError('Demo telemetry disconnected')
            now=time.monotonic();dt=now-last;last=now
            if not self.stalled:
                self.yaw=wrap(self.yaw+self.command[2]*dt)
                self.p[0]+=self.command[0]*math.cos(self.yaw)*dt;self.p[1]+=self.command[0]*math.sin(self.yaw)*dt
            yield dict(t=now,odom=dict(position=list(self.p),yaw=self.yaw),policy=self.policy,
                safety=dict(fallen=False,limp=False),loop=dict(hz=50.),
                move=dict(requested=list(self.command),applied=list(self.command)))

class Manager:
    telemetry_heading_rate=2.5
    def __init__(self,backend,core,runs):
        self.backend=backend;self.core=core;self.runs=Path(runs);self.runs.mkdir(parents=True,exist_ok=True)
        self.lock=threading.RLock();self.command_lock=threading.Lock();self.halt=threading.Event()
        self.state=None;self.received=0.;self.raw_state=None;self.raw_received=0.;self.offset=None;self.problem='等待機器人資料';self.epoch=0;self.control_problem=''
        self.origin=None;self.history=deque(maxlen=60);self.track=deque(maxlen=1800)
        self.telemetry=deque(maxlen=128);self.last_telemetry_fault=None
        self.active=None;self.last_result=None;self.worker=None;self.command_filter=None
        self.observer=threading.Thread(target=self.observe,daemon=True);self.observer.start()
    def observe(self):
        while not self.halt.is_set():
            try:
                with self.lock:
                    self.epoch+=1;self.origin=None;self.offset=None;self.history.clear();self.track.clear();self.telemetry.clear()
                previous=None;s=None;rejected=0
                for s in self.backend.stream(self.halt):
                    now=time.monotonic();p=s['odom']['position'];yaw=s['odom']['yaw'];t=s['t']
                    # Health/manual-control checks always see the newest raw
                    # state, even when its odometry is withheld as an outlier.
                    with self.lock:self.raw_state=s;self.raw_received=now
                    if hasattr(self,'observe_control_health'):self.observe_control_health(s,now)
                    if len(p)!=3 or not all(math.isfinite(v) for v in [*p,yaw,t]):raise ValueError('Nonfinite odometry')
                    if previous:
                        dt=t-previous['t'];old=previous['odom']
                        if dt<=0:raise ValueError('telemetry_time_reset')
                        if dt>.12:raise ValueError('telemetry_source_gap')
                        position_jump=math.hypot(p[0]-old['position'][0],p[1]-old['position'][1])
                        heading_jump=abs(wrap(yaw-old['yaw']))
                        reason='telemetry_position_jump' if position_jump>.8*dt+.015 else 'telemetry_heading_jump' if heading_jump>self.telemetry_heading_rate*dt+.04 else None
                        native_expected=getattr(self,'native_motion_expected',lambda raw:False)
                        expected_native=native_expected(s) or native_expected(previous)
                        if reason and not expected_native:
                            rejected+=1
                            event=dict(reason=reason,consecutive=rejected,dt=dt,position_jump_m=position_jump,
                                heading_jump_deg=math.degrees(heading_jump),previous_t=previous['t'],previous_odom=old,raw_state=s)
                            with self.lock:
                                if self.active:self.active['rejected_samples'].append(event)
                            # Skip at most two samples. Neither timestamps nor
                            # measurements are fabricated: age still refers to
                            # the last accepted sample and the 120 ms gate stays.
                            if rejected<=2:continue
                            raise ValueError(reason)
                    rejected=0
                    with self.lock:
                        if self.offset is None:self.offset=now-t
                        self.state=s;self.received=now;self.problem='';previous=s
                        self.telemetry.append((s,now,self.offset))
                        self.history.append((now,p[:],yaw))
                        if self.origin and (not self.track or now-self.track[-1]['at']>=.1):
                            pose=self.pose(s);self.track.append(dict(at=now,x=pose[0],y=pose[1]))
            except Exception as e:
                with self.lock:
                    self.problem=str(e);self.origin=None
                    self.last_telemetry_fault=dict(reason=str(e),at=time.monotonic(),previous=previous,rejected_state=s,
                        recent=[dict(t=x[0]['t'],received=x[1],odom=x[0]['odom']) for x in list(self.telemetry)[-10:]])
                    if self.active:
                        self.active['abort']=str(e) if str(e).startswith('telemetry_') else 'telemetry_lost'
                        self.active['stop'].set()
                self.halt.wait(.3)
    def age(self):
        return max(time.monotonic()-self.received,time.monotonic()-(self.offset or 0)-(self.state or {}).get('t',0),0.)
    def pose(self,s=None,origin=None):
        s=s or self.state;o=origin or self.origin
        p=s['odom']['position'];dx=p[0]-o['position'][0];dy=p[1]-o['position'][1];a=o['yaw']
        return [math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy,p[2]-o['position'][2],wrap(s['odom']['yaw']-a)]
    def blockers(self,require_origin=True):
        b=[];s=self.state
        if self.control_problem:b.append(self.control_problem)
        if not s or self.age()>.12 or self.problem:return ['機器人資料未連線或已逾時']
        if s['policy'] not in ('stand','walk'):b.append('請先用原控制頁切到站立模式')
        if s['safety']['fallen'] or s['safety']['limp']:b.append('機器人尚未恢復可行走狀態')
        rate_problem=(self.rate_blocker() if hasattr(self,'rate_blocker') else
                      '控制資料更新過慢' if s['loop']['hz']<=40 else '')
        if rate_problem:b.append(rate_problem)
        if max(abs(x) for x in s['move']['requested'])>.002 or max(abs(x) for x in s['move']['applied'])>.015:b.append('請放開搖桿並等機器人停穩')
        if len(self.history)<25:b.append('正在確認靜止狀態')
        elif math.hypot(self.history[-1][1][0]-self.history[-25][1][0],self.history[-1][1][1]-self.history[-25][1][1])>.025 or abs(wrap(self.history[-1][2]-self.history[-25][2]))>.08:
            b.append('請等機器人停穩')
        if require_origin and not self.origin:b.append('請先設定目前位置為原點')
        return b
    def reset_origin(self):
        with self.lock:
            if self.active:raise ValueError('行走期間不能重設原點')
            b=self.blockers(False)
            if b:raise ValueError('；'.join(b))
            self.origin=dict(position=list(self.state['odom']['position']),yaw=self.state['odom']['yaw'],epoch=self.epoch,id=secrets.token_hex(8))
            self.track.clear();return self.origin['id']
    def start(self,goal,origin_id,heading_only=False):
        with self.lock:
            if self.active:raise ValueError('已有測試執行中')
            b=self.blockers()
            if b:raise ValueError('；'.join(b))
            if origin_id!=self.origin['id']:raise ValueError('原點已更新，請重新選點')
            if not finite_pair(goal) or math.hypot(*goal)>1.:raise ValueError('目標須在原點 100 公分內')
            pose=self.pose();distance=math.hypot(goal[0]-pose[0],goal[1]-pose[1])
            minimum=getattr(getattr(self,'controller_factory',None),'minimum_goal_distance',.08)
            if not heading_only and not minimum<=distance<=1.:raise ValueError(f'本次移動距離須為 {minimum*100:g}～100 公分')
            if heading_only and not getattr(self,'controller_factory',None):raise ValueError('朝向控制器未設定')
            run=dict(id=time.strftime('%Y%m%d-%H%M%S')+'-'+secrets.token_hex(3),lease=secrets.token_hex(20),heartbeat=time.monotonic(),heartbeat_count=0,
                stop=threading.Event(),abort=None,goal=list(goal),origin=dict(self.origin),epoch=self.epoch,phase='starting',started_unix=time.time(),
                start_pose=pose,walk_start_pose=None,replan_count=0,rejected_samples=[],heading_only=heading_only)
            self.active=run;self.worker=threading.Thread(target=self.run,args=(run,),daemon=True);self.worker.start()
            return dict(id=run['id'],lease=run['lease'])
    def heartbeat(self,identifier,lease):
        with self.lock:
            if not self.active or self.active['id']!=identifier or self.active['lease']!=lease:raise ValueError('控制權已結束，請重新開始')
            self.active['heartbeat']=time.monotonic()
            self.active['heartbeat_count']+=1
    def stop(self,reason='operator_stop',preserve_reason=False):
        with self.lock:
            if not self.active:return False
            if preserve_reason and self.active['stop'].is_set():return False
            self.active['abort']=reason;self.active['stop'].set()
        with self.command_lock:
            if not getattr(self.backend,'revoked',False):
                try:self.backend.call('robot.stop')
                except RuntimeError:
                    if not getattr(self.backend,'revoked',False):raise
        return True
    def check(self,run,expected=None,last_write=0.):
        if hasattr(self.backend,'ensure_control'):self.backend.ensure_control()
        with self.lock:
            if run['stop'].is_set():raise RuntimeError(run['abort'] or 'operator_stop')
            if time.monotonic()-run['heartbeat']>1.:raise RuntimeError(getattr(self,'heartbeat_failure','browser_heartbeat_lost'))
            s=self.raw_state or self.state
            if self.epoch!=run['epoch'] or not self.origin:raise RuntimeError('origin_invalidated')
            if not s or self.age()>.12 or self.problem:raise RuntimeError('telemetry_stale')
            if s['policy'] not in ('stand','walk') or s['safety']['fallen'] or s['safety']['limp'] or s['loop']['hz']<=40:raise RuntimeError('robot_not_ready')
            # Ignore samples captured before our own acknowledged write. Never
            # ignore a disable or stale state; those are checked above.
            if expected is not None and self.raw_received>last_write+.025 and max(abs(x-y) for x,y in zip(s['move']['requested'],expected))>=.002:raise RuntimeError('external_command')
            return s,self.age(),self.raw_received
    def publish_commands(self,run,output,control_done,timing,folder,progress):
        expected=[0.,0.,0.];last_write=0.;last_command_t=None;holding_since=None
        try:
            with (folder/'commands.jsonl').open('w',encoding='utf-8') as command_log:
                while not control_done.wait(.005):
                    self.check(run,expected,last_write)
                    # Take the latest output AFTER waiting for the dispatch lock.
                    # Never send a cached command that aged while waiting for it.
                    with self.command_lock:
                        if control_done.is_set():return
                        s,age,received=self.check(run,expected,last_write)
                        with self.lock:current=dict(output);stage=dict(progress)
                        now=time.monotonic()
                        if holding_since is not None and now-holding_since>=.30:
                            raise RuntimeError('control_output_stale')
                        if not current:continue
                        output_age=max(now-current['computed_at'],now-current['offset']-current['t'])
                        if output_age>.12:
                            # Discard stale output. A short scheduling delay causes
                            # zero speed, not immediate cancellation of the route.
                            # All health, telemetry, lease and manual checks remain
                            # active while waiting at zero for fresh control output.
                            if holding_since is not None:continue
                            holding_since=now
                            event=dict(at=now,output_age_s=output_age,telemetry_age_s=age,
                                source_t=current['t'],latest_telemetry_t=s['t'],
                                producer_stage=stage.get('stage'),
                                producer_stage_age_s=now-stage.get('at',now))
                            timing['output_holds'].append(event)
                            timing['stale_output_age_s']=output_age
                            timing['telemetry_age_at_stale_s']=age
                            begun=time.monotonic();self.backend.call('robot.stop')
                            last_write=time.monotonic();expected=[0.,0.,0.]
                            event['stop_ack_s']=last_write-begun
                            command_log.write(json.dumps(dict(event='stale_output_hold',**event))+'\n')
                            continue
                        if current['t']==last_command_t or received<=last_write+.025:continue
                        cmd=current['command']
                        # Recheck the current ToF observation at dispatch too.
                        if self.command_filter:cmd=self.command_filter(cmd)
                        if not valid_command(cmd):raise RuntimeError('invalid_filtered_command')
                        self.check(run,expected,last_write)
                        begun=time.monotonic()
                        # Filtering or scheduling may have consumed the budget.
                        if max(begun-current['computed_at'],begun-current['offset']-current['t'])>.12:continue
                        self.backend.call('robot.move',dict(vx=cmd[0],vy=0.,vyaw=cmd[2]))
                        last_write=time.monotonic();expected=cmd;last_command_t=current['t']
                    if holding_since is not None:
                        timing['output_holds'][-1].update(recovered=True,recovery_s=begun-holding_since)
                        holding_since=None
                    timing['commands_sent']+=1
                    timing['command_max_roundtrip_s']=max(timing['command_max_roundtrip_s'],last_write-begun)
                    command_log.write(json.dumps(dict(t=last_command_t,command=cmd,issued_at=begun,
                        ack_at=last_write,source_age_at_issue_s=begun-current['offset']-current['t']))+'\n')
        except Exception as e:
            with self.lock:
                if not run['stop'].is_set():run['abort']=str(e);run['stop'].set()

    def run(self,run):
        folder=self.runs/run['id'];folder.mkdir();core=None;controller=None;last_t=None
        result='not_started';rows=0;stops=[];endpoint=None;max_latency=0.;release_error=None
        control_done=threading.Event();output={};writer=None;phase_events=[];manual_stop=None
        timing=dict(commands_sent=0,command_max_roundtrip_s=0.,core_max_interval_s=0.,coalesced_samples=0,output_holds=[])
        progress=dict(stage="starting",at=time.monotonic())
        try:
            write_json(folder/'request.json',dict(id=run['id'],goal=run['goal'],origin=run['origin'],started_unix=run['started_unix'],demo=self.backend.demo,source='robotd_leg_odom',
                start_pose=run['start_pose'],controller_revision=self.controller_factory.revision if getattr(self,'controller_factory',None) else REVISION,telemetry_revision=TELEMETRY_REVISION))
            controller=self.controller_factory() if getattr(self,'controller_factory',None) else None
            if controller is None:
                core=subprocess.Popen([str(self.core),*map(str,run['goal'])],stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0)
                if read_reply(1.,core.stdout).get('event')!='ready':raise RuntimeError('Core handshake failed')
            self.check(run,[0.,0.,0.])
            if not self.backend.demo and not getattr(self.backend,'manual_priority',False) and (getattr(self,'require_manual_stop',False) or getattr(self,'monitor_manual_stop',False)):
                from manual_stop import ManualStop
                def input_status(value):
                    with self.lock:
                        run['manual_stop_status']=value
                        run.setdefault('manual_stop_events',[]).append(value)
                required=getattr(self,'require_manual_stop',False)
                manual_stop=ManualStop(lambda reason:self.stop(reason,preserve_reason=True),required=required,on_status=input_status)
                if required:manual_stop.open()
                manual_stop.start()
            self.backend.acquire()
            writer=threading.Thread(target=self.publish_commands,args=(run,output,control_done,timing,folder,progress),daemon=True);writer.start()
            with (folder/'trace.jsonl').open('w',encoding='utf-8') as log:
                began=time.monotonic();last_flush=began
                while time.monotonic()-began<95.:
                    self.check(run)
                    with self.lock:
                        pending=list(self.telemetry)[-1:] if last_t is None else [x for x in self.telemetry if x[0]['t']>last_t]
                        # The observer validates every incoming sample. Control
                        # uses the newest accepted one, so a brief scheduling
                        # delay cannot create an ever-growing replay backlog.
                        # Keep actual timestamps and the same 120 ms checks.
                        timing['coalesced_samples']+=max(0,len(pending)-1)
                        pending=pending[-1:]
                    if not pending:run['stop'].wait(.003);continue
                    for s,received,offset in pending:
                        self.check(run)
                        age=max(time.monotonic()-received,time.monotonic()-offset-s['t'],0.)
                        pose=self.pose(s,run['origin'])
                        if last_t is not None:timing['core_max_interval_s']=max(timing['core_max_interval_s'],s['t']-last_t)
                        last_t=s['t']
                        packet=dict(t=s['t'],now=s['t']+age,position=pose[:3],yaw=pose[3],
                            healthy=not s['safety']['fallen'] and not s['safety']['limp'] and s['loop']['hz']>40,
                            ready=s['policy'] in ('stand','walk'),manual_override=False)
                        with self.lock:progress.update(stage='core_reply',at=time.monotonic())
                        at=time.monotonic()
                        if controller is not None:
                            goal=self.goal_provider(s,run['origin'])
                            if isinstance(goal,dict):packet.update(goal)
                            else:packet['goal']=goal
                            control=controller.step(packet)
                        else:
                            core.stdin.write((json.dumps(packet)+'\n').encode());control=read_reply(.10,core.stdout)
                        max_latency=max(max_latency,time.monotonic()-at);cmd=control['command']
                        if not valid_command(cmd):raise RuntimeError('invalid_core_command')
                        # The publisher evaluates the current obstacle model
                        # once, immediately before sending. Applying a scaling
                        # gate here as well would square the slowdown factor.
                        self.check(run)
                        with self.lock:
                            previous_phase=run['phase']
                            if control['state']=='realigning' and previous_phase!='realigning':run['replan_count']+=1
                            if control['state']=='walking' and previous_phase!='walking':run['walk_start_pose']=pose[:]
                            run['phase']=control['state']
                            if control['terminal']:control_done.set()
                            else:output.update(command=cmd,t=last_t,offset=offset,computed_at=time.monotonic())
                        if not phase_events or phase_events[-1]['state']!=control['state']:
                            phase_events.append(dict(t=s['t'],state=control['state'],pose=pose))
                        with self.lock:progress.update(stage='trace_write',at=time.monotonic())
                        endpoint=pose;log.write(json.dumps(dict(packet=packet,control=control,robot_state=s))+'\n');rows+=1
                        if time.monotonic()-last_flush>.5:log.flush();last_flush=time.monotonic()
                        with self.lock:progress.update(stage='next_sample',at=time.monotonic())
                        if control['terminal']:result=control['state'];break
                    if control_done.is_set():break
                else:raise RuntimeError('overall_timeout')
        except Exception as e:result=str(e)
        finally:
            control_done.set()
            if writer:writer.join(timeout=1.)
            with self.lock:run['phase']='stopping'
            with self.command_lock:
                for _ in range(3):
                    if getattr(self.backend,'revoked',False):break
                    try:self.backend.call('robot.stop');stops.append('acknowledged')
                    except Exception as e:stops.append(str(e))
                    time.sleep(.02)
            if core:
                try:core.stdin.close();core.wait(timeout=.3)
                except (OSError,subprocess.TimeoutExpired):core.kill();core.wait()
                core.stdout.close()
            if manual_stop:manual_stop.close()
            try:self.backend.release()
            except Exception as e:release_error=str(e)
            revoked=getattr(self.backend,'revoked',False)
            if revoked:result=self.backend.revoke_reason
            if release_error or (not revoked and stops!=['acknowledged']*3):
                with self.lock:self.control_problem='停止或遙控器恢復未確認，請使用原控制頁並檢查服務'
            summary=dict(id=run['id'],goal=run['goal'],origin=run['origin'],started_unix=run['started_unix'],ended_unix=time.time(),
                result=result,estimated_endpoint=endpoint,measured_endpoint=None,demo=self.backend.demo,source='robotd_leg_odom',
                samples=rows,stop_acknowledgements=stops,restore_error=release_error,core_max_roundtrip_s=max_latency,
                hardware_accuracy_validated=False,timing=timing,heartbeat_count=run['heartbeat_count'],
                controller_revision=controller.revision if controller is not None else REVISION,start_pose=run['start_pose'],walk_start_pose=run['walk_start_pose'],
                replan_count=run['replan_count'],phase_events=phase_events,
                manual_stop_events=run.get('manual_stop_events',[]),
                telemetry_revision=TELEMETRY_REVISION,rejected_samples=run['rejected_samples'],
                heartbeat_age_s=time.monotonic()-run['heartbeat'],
                telemetry_fault=self.last_telemetry_fault if run['epoch']!=self.epoch or str(run['abort'] or '').startswith('telemetry_') else None)
            if endpoint:summary['estimated_goal_error_m']=math.hypot(endpoint[0]-run['goal'][0],endpoint[1]-run['goal'][1])
            try:write_json(folder/'result.json',summary)
            finally:
                with self.lock:self.last_result=summary;self.active=None
    def results(self):
        output=[]
        for p in sorted(self.runs.glob('*/result.json'),reverse=True)[:30]:
            try:output.append(json.loads(p.read_text(encoding='utf-8')))
            except (OSError,ValueError):pass
        return output
    def measure(self,identifier,xy,note):
        if not re.fullmatch(r'[0-9]{8}-[0-9]{6}-[0-9a-f]{6}',identifier or ''):raise ValueError('Invalid run')
        if not finite_pair(xy) or max(abs(x) for x in xy)>3:raise ValueError('實測座標超出範圍')
        if not isinstance(note,str) or len(note)>500:raise ValueError('備註過長')
        with self.lock:
            p=self.runs/identifier/'result.json';s=json.loads(p.read_text(encoding='utf-8'))
            s.update(measured_endpoint=xy,note=note,physical_goal_error_m=math.hypot(xy[0]-s['goal'][0],xy[1]-s['goal'][1]))
            if s.get('estimated_endpoint'):s['odom_endpoint_error_m']=math.hypot(xy[0]-s['estimated_endpoint'][0],xy[1]-s['estimated_endpoint'][1])
            write_json(p,s)
            if self.last_result and self.last_result['id']==identifier:self.last_result=s
            return s
    def status(self):
        with self.lock:
            s=self.state or {};active=self.active
            return dict(demo=self.backend.demo,connected=bool(self.state) and self.age()<=.12 and not self.problem,
                problem=self.problem,origin=self.origin,pose=self.pose() if self.state and self.origin else None,
                blockers=self.blockers(),can_reset=not active and not self.blockers(False),can_start=not active and not self.blockers(),
                policy=s.get('policy'),hz=s.get('loop',{}).get('hz'),track=list(self.track),
                active=dict(id=active['id'],goal=active['goal'],phase=active['phase'],start_pose=active['start_pose'],walk_start_pose=active['walk_start_pose'],replan_count=active['replan_count']) if active else None,
                last_result=self.last_result,source='Leg odom',vio_available=False,controller_revision=REVISION,telemetry_revision=TELEMETRY_REVISION)
    def close(self):
        try:self.stop('server_shutdown')
        except Exception:pass
        self.halt.set()
        if self.worker:self.worker.join(timeout=12)

def server(manager,host,port):
    token=secrets.token_hex(24)
    page=(ROOT/'navigation.html').read_text(encoding='utf-8').replace('__TOKEN__',token).encode()
    class Handler(BaseHTTPRequestHandler):
        def setup(self):super().setup();self.connection.settimeout(2.)
        def send(self,code,data,kind='application/json; charset=utf-8'):
            body=data if isinstance(data,bytes) else json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(code);self.send_header('Content-Type',kind);self.send_header('Cache-Control','no-store')
            self.send_header('X-Frame-Options','DENY');self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Length',str(len(body)));self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
        def do_GET(self):
            if self.path=='/':self.send(200,page,'text/html; charset=utf-8')
            elif self.path=='/api/state':self.send(200,manager.status())
            elif self.path=='/api/runs':self.send(200,manager.results())
            elif re.fullmatch(r'/api/run/[0-9]{8}-[0-9]{6}-[0-9a-f]{6}/(result.json|trace.jsonl)',self.path):
                p=manager.runs.joinpath(*self.path.split('/')[3:])
                if p.is_file():self.send(200,p.read_bytes(),'application/octet-stream')
                else:self.send(404,dict(error='找不到紀錄'))
            else:self.send(404,dict(error='not found'))
        def do_POST(self):
            if self.headers.get('X-Control-Token')!=token or self.headers.get('Origin', 'http://'+self.headers.get('Host',''))!='http://'+self.headers.get('Host',''):
                self.send(403,dict(error='請從控制頁操作'));return
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=2048:raise ValueError('Invalid request size')
                p=json.loads(self.rfile.read(size));response=dict(ok=True)
                if not isinstance(p,dict):raise ValueError('Expected JSON object')
                if self.path=='/api/origin':response['id']=manager.reset_origin()
                elif self.path=='/api/start':response=manager.start(p.get('goal'),p.get('origin_id'))
                elif self.path=='/api/heartbeat':manager.heartbeat(p.get('id'),p.get('lease'))
                elif self.path=='/api/stop':manager.stop()
                elif self.path=='/api/measure':response=manager.measure(p.get('id'),p.get('xy'),p.get('note',''))
                else:raise ValueError('Unknown operation')
                self.send(200,response)
            except (ValueError,KeyError,RuntimeError,OSError) as e:self.send(409,dict(error=str(e)))
        def log_message(self,*args):pass
    http=ThreadingHTTPServer((host,port),Handler);http.daemon_threads=True
    return http

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--host',default='0.0.0.0');ap.add_argument('--port',type=int,default=8093)
    ap.add_argument('--core',type=Path,default=Path(os.environ.get('DUCK_NAV_CORE',str(ROOT.parents[1]/'build/native/duck-nav-core'))));ap.add_argument('--runs',type=Path,default=ROOT/'runs')
    ap.add_argument('--socket',default='/run/robotd.sock');ap.add_argument('--demo',action='store_true');ap.add_argument('--cleanup',action='store_true')
    a=ap.parse_args();a.runs.mkdir(parents=True,exist_ok=True)
    backend=Demo() if a.demo else Hardware(a.socket,a.runs/'control-owner.json')
    if a.cleanup:
        if not a.demo and backend.marker.exists():
            try:backend.call('robot.stop')
            finally:backend.release()
        return
    if not a.demo and backend.marker.exists():raise RuntimeError('Previous run needs --cleanup before serving')
    manager=Manager(backend,a.core,a.runs);http=server(manager,a.host,a.port)
    def shutdown(*_):threading.Thread(target=http.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,shutdown);signal.signal(signal.SIGINT,shutdown)
    try:print(json.dumps(dict(event='listening',port=a.port,demo=a.demo)),flush=True);http.serve_forever(.1)
    finally:manager.close();http.server_close()
if __name__=='__main__':main()
