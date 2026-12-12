"""Bounded board executor for the official autonomous personality.

Starts idle through service.py --full-autod. No action at import or boot.
"""
import json
import math
import time
import secrets
import threading
from pathlib import Path
from native_actions import NativeActions, runtime_ready, runtime_recovering
from tick_rpc import TickRPC
from known_obstacles import KnownObstacles

from service import Autod
import leg_navigation as leg
from manual_stop import ManualStop
from behaviour import Behaviour, REVISION, intents, neutral_intents
from wander import Wander
from demo_safety import assess as sensor_assessment
from choreography import Choreography

# Operator disabled ground pick after unreliable physical attempts. Explicit
# voice/manual skills remain owned by their existing separate controller paths.
AUTONOMOUS_SKILLS=('roll','sit','stand')
RECOVERABLE_BACKOFF={'backoff_tof_stale','backoff_nearby_obstacle',
                     'backoff_known_obstacle','backoff_motion_not_observed'}


def backoff_sensor_fresh(obstacle,assessment_age):
    """Reverse requires live sensor/core data, not a currently observed front gap."""
    sensor=obstacle.get('sensor_age_s')
    near=obstacle.get('nearby_clearance_m')
    return (isinstance(assessment_age,(float,int)) and math.isfinite(assessment_age)
            and 0<=assessment_age<=.25 and isinstance(sensor,(float,int))
            and math.isfinite(sensor) and 0<=sensor<=.25
            and (near is None or isinstance(near,(float,int)) and math.isfinite(near)))


class FullAutod(Autod):
    tof_monitor = None

    def rate_status(self):
        driver=self.routes.driver
        return driver.rate_status() if hasattr(driver,'rate_status') else dict(blocked=False,state='ready')

    def wait_control_rate(self,s):
        if not self.rate_status()['blocked']:return False
        d=self.routes.driver;start=self.clock()
        event=dict(reason='control_rate_low',t=start-s.get('started_clock',start))
        s.setdefault('timing_holds',[]).append(event)
        with d.command_lock:
            if hasattr(d.backend,'ensure_control'):d.backend.ensure_control()
            d.backend.call('robot.stop',{})
        s['phase']='SignalHold'
        while True:
            if hasattr(d.backend,'ensure_control'):d.backend.ensure_control()
            if s['stop'].is_set():raise RuntimeError(s['reason'])
            if self.clock()>=s['deadline']:raise RuntimeError('session_complete')
            if s.get('source','browser')=='browser' and self.clock()-s['heartbeat']>2.:
                raise RuntimeError('browser_heartbeat_lost')
            self.routes.feed.touch()
            with d.lock:
                if d.problem or d.control_problem or d.age()>.12:raise RuntimeError('telemetry_stale')
                if 'identity' in s and d.epoch!=s['identity'][1]:raise RuntimeError('odometry_restarted')
            if not self.rate_status()['blocked']:
                event.update(recovered=True,seconds=self.clock()-start);return True
            s['stop'].wait(.02)

    def wait_tof(self,s):
        monitor=self.tof_monitor
        if monitor is None:return False
        if monitor.snapshot()['ready']:return False
        backend=self.routes.driver.backend;started=self.clock();warned=False
        s.setdefault('tof_events',[])
        last=None
        if hasattr(backend,'ensure_control'):backend.ensure_control()
        if s['stop'].is_set():raise RuntimeError(s['reason'])
        with self.routes.driver.command_lock:
            for method,params in [('robot.stop',{}),('robot.pose',dict(z=0.,pitch=0.,roll=0.,active=False)),
                                  ('robot.mouth',dict(open=0.)),('robot.sound',dict(tag='wheee',hold=False))]:
                backend.call(method,params)
        while True:
            if hasattr(backend,'ensure_control'):backend.ensure_control()
            if s['stop'].is_set():raise RuntimeError(s['reason'])
            if self.clock()>=s['deadline']:raise RuntimeError('session_complete')
            if s.get('source','browser')=='browser' and self.clock()-s['heartbeat']>2.:
                raise RuntimeError('browser_heartbeat_lost')
            self.routes.feed.touch()
            health=monitor.snapshot();s['phase']='ToFWait'
            key=(health['state'],health.get('attempt'),health.get('generation'))
            if key!=last:
                s['tof_events'].append(dict(t=self.clock()-s.get('started_clock',started),**health));last=key
            if health['state']=='failed':
                monitor.speaker.announce('failed')
                raise RuntimeError('tof_recovery_failed')
            if health['state']=='disconnected' and self.clock()-started>=10.:
                monitor.speaker.announce('failed')
                raise RuntimeError('tof_service_unavailable')
            if health['ready']:
                if warned:monitor.speaker.announce('recovered')
                return True
            if not warned and (health.get('last_error') or self.clock()-started>=3.):
                monitor.speaker.announce('retrying');warned=True
            s['stop'].wait(.05)

    def telemetry_diagnostic(self):
        d=self.routes.driver
        with d.lock:
            raw=d.raw_state or d.state or {}
            return dict(problem=d.problem,control_problem=d.control_problem,age_s=d.age(),
                        raw_age_s=max(0.,time.monotonic()-getattr(d,'raw_received',0.)),
                        policy=raw.get('policy'),safety=raw.get('safety'),epoch=getattr(d,'epoch',None),
                        last_fault=getattr(d,'last_telemetry_fault',None))

    def hold_transient(self,s,reason):
        """Discard delayed output, hold zero, and resume only on fresh observations."""
        d=self.routes.driver;start=self.clock();stable=None
        event=dict(reason=reason,t=start-s.get('started_clock',start),
                   telemetry=self.telemetry_diagnostic())
        s.setdefault('timing_holds',[]).append(event)
        s['phase']='SignalHold'
        def check_session():
            if hasattr(d.backend,'ensure_control'):d.backend.ensure_control()
            if s['stop'].is_set():raise RuntimeError(s['reason'])
            if self.clock()>=s['deadline']:raise RuntimeError('session_complete')
            if s.get('source','browser')=='browser' and self.clock()-s['heartbeat']>2.:
                raise RuntimeError('browser_heartbeat_lost')
        check_session()
        with d.command_lock:
            check_session();d.backend.call('robot.stop',{})
        while True:
            check_session();self.routes.feed.touch();now=self.clock()
            with d.lock:
                # A new coordinate origin is not safe to silently substitute.
                if 'identity' in s and d.epoch!=s['identity'][1]:raise RuntimeError('odometry_restarted')
                fresh=bool(d.state) and not d.problem and not d.control_problem and d.age()<=.12
            with self.routes.feed.lock:
                fresh=fresh and time.monotonic()-self.routes.feed.obstacle_at<=.25
            if fresh:
                if stable is None:stable=now
                if now-stable>=.10:
                    event.update(recovered=True,seconds=now-start);return
            else:stable=None
            if now-start>=1.:
                event.update(recovered=False,seconds=now-start)
                raise RuntimeError('persistent_'+reason)
            s['stop'].wait(.02)

    def odom_snapshot(self):
        d=self.routes.driver
        with d.lock:
            if not d.state or d.problem or d.control_problem or d.age()>.12:
                raise RuntimeError('telemetry_stale')
            raw=d.raw_state or d.state
            if self.rate_status()['blocked']:raise RuntimeError('control_rate_low')
            if not runtime_ready(raw):
                raise RuntimeError('請先在原控制頁站立，並確認機器人狀態正常')
            od=d.state['odom'];pose=[*od['position'][:2],od['yaw']]
            if not all(math.isfinite(v) for v in pose):raise RuntimeError('腿部里程計無效')
            return dict(pose=pose,grid=None,map_id=None,epoch=d.epoch)

    def start(self,seconds=60,radius=1.5,seed=7,mode='unlocalized',showcase=False,source='browser',trigger_context=None):
        if source not in ('browser','gamepad','voice'):raise ValueError('Invalid session source')
        if source in ('gamepad','voice') and (mode!='unlocalized' or not isinstance(trigger_context,dict)):
            raise ValueError('Invalid gamepad start')
        if type(showcase) is not bool:raise ValueError('Invalid showcase option')
        if showcase and seconds<90:raise ValueError('完整動作輪播請設定至少 90 秒')
        if mode not in ('localized','unlocalized'):raise ValueError('請選擇有效的展示模式')
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 10<=seconds<=300:
            raise ValueError('展示時間須為 10～300 秒')
        if type(seed) is not int or not 0<=seed<=2**32-1:raise ValueError('Invalid seed')
        with self.lock:
            if self.session or self.routes.active or (self.worker and self.worker.is_alive()):raise ValueError('已有任務執行中')
            if hasattr(self.routes.driver.backend,'check_ready'):self.routes.driver.backend.check_ready()
            snap=self.display_snapshot(mode)
            blockers=self.routes.driver.blockers(False)
            if blockers:raise ValueError('；'.join(blockers))
            self.check_obstacle_core()
            # Validate the executable and protocol before taking control. A
            # missing brain must fail the request, not die in a background task.
            probe=Behaviour(seed,map_clearance_required=False)
            try:
                reply=probe.core.request(dict(dt=.02,map_off=True,reset_seed=seed))
                if not isinstance(reply.get('command'),list) or len(reply['command'])!=3:
                    raise RuntimeError('自主展示行為程序回覆無效')
            except Exception as error:
                raise RuntimeError('自主展示行為程序未就緒：'+str(error)) from error
            finally:probe.close()
            picker=Wander(snap['pose'][:2],radius,seed)
            now=self.clock()
            s=dict(id=time.strftime('%Y%m%d-%H%M%S')+'-'+secrets.token_hex(3),lease=secrets.token_hex(24),
                heartbeat=now,deadline=now+seconds,stop=threading.Event(),reason='operator_stop',picker=picker,
                identity=(snap['map_id'],snap['epoch']),phase='Chill',goal=None,events=[],recoveries=0,
                started_unix=time.time(),seconds=seconds,radius=radius,seed=seed,mode=mode,showcase=showcase,source=source,
                startup=threading.Event())
            backend=self.routes.driver.backend
            if getattr(backend,'manual_priority',False):
                backend.acquire(expected_context=trigger_context);s['lease_acquired']=True
            self.session=s
            try:
                self.worker=threading.Thread(target=self.run,args=(s,),daemon=True);self.worker.start()
            except Exception:
                self.session=None
                if s.get('lease_acquired'):backend.release()
                raise
            return dict(id=s['id'],lease=s['lease'],mode=mode)

    def display_snapshot(self,mode):
        odom=self.odom_snapshot()
        if mode=='unlocalized':return odom
        # Known obstacles constrain motion; unknown map cells do not bar entry.
        snap=self.routes.feed.snapshot(False)
        if snap.get('mode','navigation')!='navigation':
            raise ValueError('請先結束建圖紀錄，再開始有定位展示')
        return snap

    def check_obstacle_core(self):
        with self.routes.feed.lock:
            if time.monotonic()-self.routes.feed.obstacle_at>.25:raise RuntimeError('等待即時 ToF 避障處理更新')

    def guard(self):
        with self.lock:
            s=self.session
            if not s or s.get('mode','localized')=='localized':return super().guard()
            if s['stop'].is_set():raise RuntimeError(s['reason'])
            now=self.clock()
            if s.get('source','browser')=='browser' and now-s['heartbeat']>2.:raise RuntimeError('browser_heartbeat_lost')
            if now>=s['deadline']:raise RuntimeError('session_complete')
            snap=self.odom_snapshot()
            if snap['epoch']!=s['identity'][1]:raise RuntimeError('odometry_restarted')
            if not s['picker'].inside(snap['pose']):raise RuntimeError('wander_boundary_reached')
            return snap

    def confirm_started(self,identifier,timeout=.6):
        with self.lock:
            s=self.session
            if not s or s['id']!=identifier:
                raise RuntimeError((self.last or {}).get('result','自主展示未啟動'))
        ready=s['startup'].wait(timeout)
        with self.lock:
            if (s.get('startup_error') or self.session is not s or s['stop'].is_set()):
                raise RuntimeError(s.get('startup_error') or '未確認自主展示開始，已停止本次要求')
            # Sensor wake/recovery may legitimately take longer than a voice
            # RPC. Keep the task, but explicitly report preparing, not started.
            return ready

    def stop(self,reason='operator_stop'):
        if getattr(self.routes.driver.backend,'manual_priority',False):
            with self.lock:
                if self.session:self.session['reason']=reason;self.session['stop'].set()
            return
        # Serialize explicit Stop with a complete outgoing personality tick.
        with self.routes.driver.command_lock:
            super().stop(reason)
            if self.session:
                self.routes.driver.backend.call('robot.stop')

    def run(self,s):
        driver=self.routes.driver
        backend=driver.backend
        brain=None;manual=None;channel=None;acquired=bool(s.get('lease_acquired'));result='session_complete';cleanup_errors=[]
        expected=[0.,0.,0.];last_write=0.
        choreography=Choreography(s['seed']);display_state=None
        last_context=None
        try:
            brain=Behaviour(s['seed'],map_clearance_required=False)
            validation=self.skill_validation()
            capabilities=dict(can_ground_pick=False,
                              can_sit_stand=bool(validation.get('sit',{}).get('passed')))
            def skill_feedback(event):
                if last_context and event['kind'] in ('skill_requested','recovery_wait','skill_complete'):
                    snap,obstacle=last_context
                    brain.step(self.clock()-start,.02,snap['pose'],obstacle,snap['grid'],origin,s['radius'],
                               busy=event['kind']!='skill_complete',
                               sitting=event['kind']=='skill_complete' and event.get('skill')=='sit',**capabilities)
            s['skill_feedback']=skill_feedback
            brain.prepare(self.guard()['grid'])
            # Mark acquisition before calling: partial ownership must also restore.
            acquired=True
            if not s.get('lease_acquired'):backend.acquire()
            if not backend.demo:channel=backend if getattr(backend,'manual_priority',False) else TickRPC(backend.path)
            if not backend.demo and not getattr(backend,'manual_priority',False):
                manual=ManualStop(lambda why:self.stop(why),required=False)
                manual.start()
            start=self.clock();s['started_clock']=start;previous=start;next_tick=start
            origin=self.guard()['pose'][:2]
            with (self.runs/(s['id']+'-behaviour.jsonl')).open('w',encoding='utf-8') as log:
                while True:
                    try:
                        if hasattr(backend,'ensure_control'):backend.ensure_control()
                        if self.wait_tof(s):
                            previous=self.clock();next_tick=previous;last_write=previous
                            expected=[0.,0.,0.]
                        if self.wait_native_runtime(s):
                            previous=self.clock();next_tick=previous;last_write=previous
                            expected=[0.,0.,0.]
                        if self.wait_control_rate(s):
                            previous=self.clock();next_tick=previous;last_write=previous
                            expected=[0.,0.,0.]
                        if s.get('requested_skills') and self.clock()<s['deadline']:
                            self.run_native_showcase(s,names=s.pop('requested_skills'))
                            choreography.native_finished(self.clock()-start)
                            previous=self.clock();next_tick=previous;last_write=previous
                            expected=[0.,0.,0.]
                        elif (s.get('showcase') and choreography.native_due(self.clock()-start,s.get('completed_skills',[]))
                                and self.clock()<s['deadline']):
                            # Selection is consumed once; alternate roll and sit/rise.
                            self.run_native_showcase(s,names=choreography.pending_native)
                            choreography.native_finished(self.clock()-start)
                            previous=self.clock();next_tick=previous;last_write=previous
                            expected=[0.,0.,0.]
                        with driver.command_lock:
                            self.routes.feed.touch()
                            snap=self.guard()
                            now=self.clock()
                            if now-previous>.12:raise RuntimeError('behaviour_output_stale')
                            with driver.lock:
                                raw=driver.raw_state or driver.state
                                if driver.control_problem or driver.problem or driver.age()>.12:raise RuntimeError('telemetry_stale')
                                if self.rate_status()['blocked']:raise RuntimeError('control_rate_low')
                                if not runtime_ready(raw):
                                    raise RuntimeError('robot_not_ready')
                                if driver.raw_received>last_write+.025 and max(abs(a-b) for a,b in zip(raw['move']['requested'],expected))>=.002:
                                    raise RuntimeError('external_command')
                            with self.routes.feed.lock:
                                obstacle=dict(self.routes.feed.obstacle)
                                obstacle_age=time.monotonic()-self.routes.feed.obstacle_at
                            if obstacle_age>.25:raise RuntimeError('obstacle_core_stale')
                            for key in ('age_s','sensor_age_s'):
                                if obstacle.get(key) is not None:obstacle[key]+=obstacle_age
                            dt=max(.001,min(.1,now-previous))
                            display=choreography.step(dt,display_state)
                            step=brain.step(now-start,dt,snap['pose'],obstacle,
                                            snap['grid'],origin,s['radius'],display_state=display,
                                            **(dict(can_ground_pick=False,can_sit_stand=False) if s.get('showcase') else capabilities))
                            display_state=step['state']
                            step['choreography']=dict(stage=choreography.stage,requested=display)
                            last_context=(snap,obstacle)
                            if step.get('sit_toggle') and (not s.get('showcase') or 'sit' not in s.get('completed_skills',[])):
                                s['requested_skills']=('sit','stand')
                            previous=now
                            s['phase']=step['state'];s['goal']=None
                            s['safety']=dict(step['obstacle_safety'],known_obstacle_hold=step['known_obstacle_hold'])
                            # The current runtime version may predate head alpha; omit
                            # that optional field while preserving runtime smoothing.
                            dispatch_at=self.clock()
                            s['dispatch_diagnostic']=dict(brain_seconds=dispatch_at-now)
                            if channel:
                                self.guard()
                                if self.clock()-now>.10:raise RuntimeError('behaviour_dispatch_stale')
                                channel.send(intents(step))
                            else:
                                for method,params in intents(step):
                                    self.guard()
                                    if self.clock()-now>.10:raise RuntimeError('behaviour_dispatch_stale')
                                    reply=backend.call(method,params)
                                    if reply and reply.get('error'):raise RuntimeError('robot_rpc_rejected:'+method)
                            expected=list(step['command']);last_write=self.clock()
                            s['dispatch_diagnostic']['rpc_seconds']=last_write-dispatch_at
                            if last_write-now>.10:raise RuntimeError('behaviour_dispatch_stale')
                            if s.get('startup'):s['startup'].set()
                            log.write(json.dumps(dict(t=now-start,pose=snap['pose'],
                                measured_mouth_rad=raw['joints'][9] if len(raw.get('joints') or [])>9 else None,
                                obstacle={k:v for k,v in obstacle.items() if k not in ('raw_frame','raw_history')},**step))+'\n')
                    except RuntimeError as exc:
                        if str(exc)=='control_rate_low':
                            self.wait_control_rate(s)
                            previous=self.clock();next_tick=previous;last_write=previous;expected=[0.,0.,0.]
                            continue
                        if str(exc) not in ('telemetry_stale','behaviour_output_stale','behaviour_dispatch_stale','obstacle_core_stale'):
                            raise
                        self.hold_transient(s,str(exc))
                        # Never replay the expired frame or a skill requested by it.
                        s.pop('requested_skills',None)
                        previous=self.clock();next_tick=previous;last_write=previous
                        expected=[0.,0.,0.]
                    next_tick+=.02
                    s['stop'].wait(max(0.,next_tick-self.clock()))
        except Exception as e:
            result=str(e)
            s['startup_error']=result
            if s.get('startup'):s['startup'].set()
        finally:
            if self.tof_monitor and (s['stop'].is_set() or getattr(backend,'revoked',False)):
                self.tof_monitor.speaker.close()
            if result=='session_complete' and s.get('showcase'):
                result='showcase_complete' if set(AUTONOMOUS_SKILLS).issubset(s.get('completed_skills',[])) else 'showcase_partial'
            if channel:
                try:channel.close()
                except Exception as e:cleanup_errors.append('channel_close:'+str(e))
            if manual:manual.close()
            if acquired and getattr(backend,'manual_priority',False):
                if backend.revoked:result=backend.revoke_reason
                # The proxy releases on the same stream as manual input. Never
                # send late cleanup RPCs through the direct robot socket.
                backend.release()
            elif acquired:
                with driver.command_lock:
                    for method,params in neutral_intents():
                        try:
                            reply=backend.call(method,params)
                            if reply and reply.get('error'):raise RuntimeError(str(reply['error']))
                        except Exception as e:cleanup_errors.append(method+':'+str(e))
                if s.get('abort_unconfirmed'):cleanup_errors.append('native_skill_still_busy')
                if not cleanup_errors:
                    try:backend.release()
                    except Exception as e:cleanup_errors.append('release:'+str(e))
            if cleanup_errors:driver.control_problem='；'.join(cleanup_errors)
            summary=dict(id=s['id'],result=result,events=brain.events if brain else [],
                         seconds=s['seconds'],elapsed_s=self.clock()-s.get('started_clock',self.clock()),
                         radius_m=s['radius'],seed=s['seed'],revision=REVISION,
                         started_unix=s['started_unix'],ended_unix=time.time(),cleanup_errors=cleanup_errors,
                         dispatch_diagnostic=s.get('dispatch_diagnostic'),
                         telemetry_diagnostic=self.telemetry_diagnostic(),timing_holds=s.get('timing_holds',[]),
                         tof_events=s.get('tof_events',[]),
                         completed_skills=s.get('completed_skills',[]),
                         mode=s.get('mode','localized'),showcase=s.get('showcase',False),skill_events=s.get('skill_events',[]),rgb_feedback_enabled=False,hardware_accuracy_validated=False,
                         capabilities=dict(wander=True,sounds=True,head=True,body=True,
                                           sit_stand_nap=self.skill_validation().get('sit',{}).get('passed',False),
                                           ground_pick=False,
                                           roulade=self.skill_validation().get('roll',{}).get('passed',False),laser=False,soccer=False))
            if brain:brain.close()
            try:leg.write_json(self.runs/(s['id']+'.json'),summary)
            finally:
                with self.lock:self.last=summary;self.session=None

    def skill_validation(self):
        try:return json.loads(Path(__file__).with_name('SKILLS_VALIDATION.json').read_text())['skills']
        except (OSError,ValueError,KeyError):return {}

    def wait_native_runtime(self,s):
        """Yield scheduling to robotd recovery; never issue a recovery command."""
        driver=self.routes.driver;observed=False
        while True:
            if hasattr(driver.backend,'ensure_control'):driver.backend.ensure_control()
            with driver.lock:
                raw=driver.raw_state or driver.state
                if driver.problem or driver.control_problem or driver.age()>.12:
                    raise RuntimeError('telemetry_stale')
                recovering=runtime_recovering(raw)
                if raw['safety'].get('stand_recovery_timed_out'):
                    raise RuntimeError('native_recovery_timed_out')
                if not observed and not recovering:return False
                if s['stop'].is_set():raise RuntimeError(s['reason'])
                if self.clock()>=s['deadline']:raise RuntimeError('session_complete')
                if s.get('source','browser')=='browser' and self.clock()-s['heartbeat']>2.:raise RuntimeError('browser_heartbeat_lost')
                if runtime_ready(raw):return True
                if not recovering:raise RuntimeError('robot_not_ready')
            if not observed:
                with driver.command_lock:
                    if s['stop'].is_set():raise RuntimeError(s['reason'])
                    # Clear the old walking intent so it cannot resume after getup.
                    driver.backend.call('robot.stop',{})
                observed=True
            s['phase']='GetUp'
            self.routes.feed.touch()
            s['stop'].wait(.02)

    def run_native_showcase(self,s,names=AUTONOMOUS_SKILLS):
        driver=self.routes.driver;backend=driver.backend
        s.setdefault('skill_events',[]);s.setdefault('completed_skills',[])
        def record(event):
            if event.get('reason')=='backoff_tof_stale':
                event={**event,'sensor':s.get('backoff_sensor_diagnostic',{})}
            s['skill_events'].append(dict(t=self.clock()-s['started_clock'],**event))
            if event['kind']=='backoff_started':s['phase']='Backoff'
            if event['kind']=='backoff_paused':s['phase']='BackoffSensorHold'
            if event['kind']=='backoff_resumed':s['phase']='Backoff'
            if event['kind']=='skill_requested':s['phase']={'sit':'Sit','stand':'Rise','pick':'GroundPick','roll':'Roulade'}[event['skill']]
            if event['kind']=='recovery_wait':s['phase']='GetUp'
            if event['kind']=='skill_complete' and event['skill'] not in s['completed_skills']:
                s['completed_skills'].append(event['skill'])
            if s.get('skill_feedback'):s['skill_feedback'](event)
        def read():
            if hasattr(backend,'ensure_control'):backend.ensure_control()
            with driver.lock:return driver.raw_state,time.monotonic()-driver.raw_received
        def stopping():
            return s['stop'].is_set() or (s.get('source','browser')=='browser' and self.clock()-s['heartbeat']>2.) or self.clock()>=s['deadline']
        def send(method,params):
            if method=='robot.do':driver.native_actions_active=True
            with driver.command_lock:return backend.call(method,params)
        def backoff_guard(raw):
            self.routes.feed.touch();snap=self.guard();pose=snap['pose']
            with self.routes.feed.lock:
                o=dict(self.routes.feed.obstacle);age=time.monotonic()-self.routes.feed.obstacle_at
            for key in ('age_s','sensor_age_s'):
                if o.get(key) is not None:o[key]+=age
            protection=sensor_assessment(o)
            if not backoff_sensor_fresh(o,age):
                s['backoff_sensor_diagnostic']={k:o.get(k) for k in ('sensor_age_s','age_s','fresh','nearby_clearance_m')}
                s['backoff_sensor_diagnostic']['core_age_s']=age
                raise RuntimeError('backoff_tof_stale')
            if protection['nearby_clearance_m'] is not None and protection['nearby_clearance_m']<=.08:
                raise RuntimeError('backoff_nearby_obstacle')
            points=[[pose[0]-d*math.cos(pose[2]),pose[1]-d*math.sin(pose[2])] for d in (0.,.05,.1,.15)]
            if snap['grid'] is not None and KnownObstacles(snap['grid']).blocked(points):raise RuntimeError('backoff_known_obstacle')
            if any(not s['picker'].inside(p) for p in points):raise RuntimeError('wander_boundary_reached')
        actions=NativeActions(send,read,stopping,clock=self.clock,wait=s.get('skill_wait',time.sleep),event=record,backoff_guard=backoff_guard,
                              wait_control=lambda:self.wait_control_rate(s))
        validation=self.skill_validation()
        self.wait_native_runtime(s)
        self.guard()
        for method,params in neutral_intents():send(method,params)
        for name in names:
            self.wait_control_rate(s)
            self.wait_tof(s)
            if name=='pick':
                record(dict(kind='skill_skipped',skill=name,reason='autonomous_disabled'));continue
            if s.get('showcase') and name in s['completed_skills']:continue
            if stopping():raise RuntimeError(s['reason'] if s['stop'].is_set() else 'session_complete' if self.clock()>=s['deadline'] else 'browser_heartbeat_lost')
            check='sit' if name=='stand' else name
            if not validation.get(check,{}).get('passed'):
                record(dict(kind='skill_skipped',skill=name,reason='simulation_not_validated'));continue
            if name!='stand':
                # Let head/body target filters and balance settle before handing
                # over to a finite skill; its first frame must not inherit Dance.
                for method,params in neutral_intents():send(method,params)
                settling=self.clock()+2.
                s['phase']='SkillSettle'
                while self.clock()<settling and not stopping():
                    self.wait_native_runtime(s)
                    raw=actions.state()
                    if raw['safety']['fallen'] or raw['policy'] not in ('stand','walk'):
                        raise RuntimeError('skill_start_posture:'+name)
                    s['stop'].wait(.02)
            if name!='stand':
                snap=self.guard();pose=snap['pose'];g=snap['grid']
                # Per-skill swept corridor. Backoff is also rechecked live.
                distances=[-.9+i*.05 for i in range(19)] if name=='sit' else [i*.05 for i in range(17 if name=='roll' else 7)]
                points=[[pose[0]+d*math.cos(pose[2]),pose[1]+d*math.sin(pose[2])] for d in distances]
                if g is not None and KnownObstacles(g,radius=.25).blocked(points):
                    record(dict(kind='skill_skipped',skill=name,reason='known_map_obstacle'));continue
                if any(not s['picker'].inside(p) for p in points):
                    record(dict(kind='skill_skipped',skill=name,reason='wander_boundary_reached'));continue
            # A full turn/roll needs more than the ordinary walking clearance.
            deadline=self.clock()+(5. if name=='roll' else 3.);clear=False;scan_at=self.clock();scan_index=-1
            if name=='roll':
                send('robot.head',dict(neck_pitch=0.,head_pitch=0.,head_yaw=0.,head_roll=0.))
            while self.clock()<deadline and not stopping():
                if name=='roll':
                    # The 8x8 sensor has no central column. A small measured-head
                    # sweep lets its real returns cover the centre floor strip.
                    index=min(6,int((self.clock()-scan_at)/.6))
                    if index!=scan_index:
                        scan_index=index
                        send('robot.head',dict(neck_pitch=0.,head_pitch=0.,head_yaw=(0.,-.06,.06,-.12,.12,-.06,0.)[index],head_roll=0.))
                self.routes.feed.touch()
                with self.routes.feed.lock:
                    o=dict(self.routes.feed.obstacle);elapsed=time.monotonic()-self.routes.feed.obstacle_at
                for key in ('age_s','sensor_age_s'):
                    if o.get(key) is not None:o[key]+=elapsed
                protection=sensor_assessment(o)
                required=.25 if name=='roll' else .15
                gap=protection['front_gap_m'];near=protection['nearby_clearance_m']
                clear=elapsed<=.25 and protection['fresh'] and (gap is None or (gap>required if name=='roll' else gap>=required)) and (near is None or near>=.15)
                if name=='roll':clear=clear and bool(o.get('roll_floor_25cm'))
                if clear or name=='stand':break
                s['stop'].wait(.02)
            if stopping():raise RuntimeError(s.get('reason','operator_stop') if s['stop'].is_set() else 'session_complete' if self.clock()>=s['deadline'] else 'browser_heartbeat_lost')
            if not clear and name!='stand':
                record(dict(kind='skill_skipped',skill=name,reason='tof_floor_25cm_unconfirmed' if name=='roll' else 'tof_space'));continue
            # Never toggle standing down after a skipped sit.
            if name=='stand' and read()[0]['policy']!='sit':continue
            s['phase']={'pick':'GroundPick','sit':'Sit','stand':'Rise','roll':'Roulade'}[name]
            try:
                if not actions.run(name):raise RuntimeError('operator_stop')
            except RuntimeError as exc:
                if name!='sit' or str(exc) not in RECOVERABLE_BACKOFF:raise
                # Backoff has already issued stop in its finally block and no
                # sit_toggle was sent. Skip this attempt, retain the session.
                record(dict(kind='skill_skipped',skill=name,reason=str(exc)))
                continue
            finally:
                if hasattr(driver,'finish_native_motion'):driver.finish_native_motion()
                else:driver.native_actions_active=False
                s['abort_unconfirmed']=actions.abort_unconfirmed
            if name=='sit':
                s['phase']='Nap'
                rest=self.clock()+1.
                while self.clock()<rest and not stopping():
                    actions.state();s['stop'].wait(.02)

    def status(self):
        state=super().status()
        if self.tof_monitor:state['tof_health']=self.tof_monitor.snapshot()
        state['telemetry_diagnostic']=self.telemetry_diagnostic()
        state['control_health']=self.rate_status()
        state['skill_validation']=self.skill_validation()
        if 'pick' in state['skill_validation']:
            state['skill_validation']['pick']['autonomous_enabled']=False
            state['skill_validation']['pick']['reason']='自主展示已停用撿拾'
        state['obstacle_safety']=sensor_assessment(state['navigation'].get('obstacle',{}))
        blockers=list(self.routes.driver.blockers(False))
        mapped=None
        try:
            mapped=self.display_snapshot('localized');self.check_obstacle_core()
        except (ValueError,RuntimeError) as e:blockers.append(str(e))
        blockers=list(dict.fromkeys('控制持續偏慢，等待恢復' if b=='control_rate_low' else b for b in blockers))
        localized=dict(can_start=not blockers,blockers=blockers,problem='；'.join(blockers),
                       source='ToF 地圖定位＋腿部里程計；即時 ToF 避障',
                       pose=mapped['pose'] if mapped else None,map_boundary_policy='known_obstacles_block_unknown_allowed')
        with self.routes.feed.lock:
            status=self.routes.feed.status
            tracking=status.get('tracking') or {}
            stamp=tracking.get('last_match_ns') or 0
            age=time.monotonic()-stamp/1e9 if stamp else None
            localized['localization']=dict(lost=status.get('state',{}).get('lost'),
                last_tof_match_age_s=age if age is not None and age>=0 else None,
                tof_match_fresh=age is not None and 0<=age<=10.,
                pose_valid=mapped is not None,
                outcome=tracking.get('outcome'),map_path=status.get('path'))
        blockers=list(self.routes.driver.blockers(False))
        snap=None
        try:snap=self.odom_snapshot();self.check_obstacle_core()
        except (ValueError,RuntimeError) as e:blockers.append(str(e))
        blockers=list(dict.fromkeys('控制持續偏慢，等待恢復' if b=='control_rate_low' else b for b in blockers))
        unlocalized=dict(can_start=not blockers,blockers=blockers,problem='；'.join(blockers),
                         source='腿部里程計＋即時 ToF 避障；不使用地圖定位')
        with self.lock:
            mode=(self.session or {}).get('mode','unlocalized')
            if state['active']:
                state['active']['source']=self.session.get('source','browser')
                state['active']['mode']=mode
                state['active']['safety']=self.session.get('safety')
                state['active']['showcase']=self.session.get('showcase',False)
        state.update(revision=REVISION,full_autod=True,default_mode='unlocalized',map_clearance_required=False,
                     modes=dict(unlocalized=unlocalized,localized=localized))
        backend=self.routes.driver.backend
        if hasattr(backend,'control_status'):
            try:
                state['control']=backend.control_status()
                if not state['active']:backend.check_ready()
            except (OSError,ValueError,RuntimeError) as e:
                for option in state['modes'].values():
                    option['can_start']=False;option['blockers'].append(str(e));option['problem']='；'.join(option['blockers'])
        if mode=='localized':state['navigation'].update(localized)
        if mode=='unlocalized':
            state['navigation'].update(unlocalized,pose=snap['pose'] if snap else None,track=[],map_mode='not_used')
        return state
