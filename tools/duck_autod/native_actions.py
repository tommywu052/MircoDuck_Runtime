"""One-shot board skill dispatcher. Never repeats a roll or enables torque.

The control daemon owns the finite motion. Stop cancels following actions and
waits for the current finite policy to finish before handing control back.
"""
import math,time

SKILLS={'pick':('ground_pick',{'ground_pick'},10.),'roll':('roulade',{'roulade'},12.),
        'sit':('sit_toggle',{'sit'},6.),'stand':('sit_toggle',{'rise'},10.)}
BACKOFF_SECONDS=3.
BACKOFF_SPEED=-.28

def runtime_recovering(raw):
    safety=raw.get('safety',{})
    return (bool(safety.get('fallen') or safety.get('stand_recovery'))
            or raw.get('policy','').startswith(('getup','get_up','recovery','limp_fall','limp_pose')))

def runtime_ready(raw):
    safety=raw.get('safety',{})
    return (raw.get('policy') in ('stand','walk') and not runtime_recovering(raw)
            and not safety.get('limp') and not safety.get('stand_recovery_timed_out'))

class NativeActions:
    def __init__(self,call,read,stop_requested=lambda:False,clock=time.monotonic,wait=time.sleep,event=lambda x:None,backoff_guard=lambda raw:None,wait_control=lambda:False):
        self.call=call;self.read=read;self.stop_requested=stop_requested
        self.clock=clock;self.wait=wait;self.event=event
        self.backoff_guard=backoff_guard
        self.abort_unconfirmed=False
        self.wait_control=wait_control

    def backoff(self):
        raw=self.state();baseline=raw.get('joints',[])
        if raw['policy'] not in ('stand','walk'):raise RuntimeError('backoff_start_posture')
        start=self.clock();seen=False;delta=0.
        self.event(dict(kind='backoff_started',seconds=BACKOFF_SECONDS,vx=BACKOFF_SPEED))
        try:
            while self.clock()-start<BACKOFF_SECONDS:
                if self.stop_requested():return False
                paused=self.clock()
                if self.wait_control():start+=self.clock()-paused
                raw=self.state()
                if raw['policy'] not in ('stand','walk') or raw['safety']['fallen']:raise RuntimeError('backoff_posture')
                try:self.backoff_guard(raw)
                except RuntimeError as exc:
                    if str(exc)!='backoff_tof_stale':raise
                    # Never keep the old reverse intent during a sensing gap.
                    # Only confirmed moving time counts toward the backoff.
                    self.call('robot.stop',{})
                    paused=self.clock()
                    self.event(dict(kind='backoff_paused',reason=str(exc)))
                    while True:
                        if self.stop_requested():return False
                        if self.clock()-paused>=1.:raise RuntimeError('backoff_tof_stale')
                        self.wait(.02)
                        raw=self.state()
                        if raw['policy'] not in ('stand','walk') or raw['safety']['fallen']:
                            raise RuntimeError('backoff_posture')
                        try:self.backoff_guard(raw)
                        except RuntimeError as retry:
                            if str(retry)=='backoff_tof_stale':continue
                            raise
                        break
                    start+=self.clock()-paused
                    self.event(dict(kind='backoff_resumed',pause_s=self.clock()-paused))
                    continue
                applied=raw.get('move',{}).get('applied',[])
                seen|=raw['policy']=='walk' and len(applied)==3 and applied[0]<-.05
                joints=raw.get('joints',[])
                if len(joints)==len(baseline)==15:
                    delta=max(delta,max(abs(joints[i]-baseline[i]) for i in (*range(5),*range(10,15))))
                reply=self.call('robot.move',dict(vx=BACKOFF_SPEED,vy=0.,vyaw=0.))
                if reply and reply.get('error'):raise RuntimeError('backoff_rejected')
                self.wait(.02)
        finally:self.call('robot.stop',{})
        if not seen or delta<.02:raise RuntimeError('backoff_motion_not_observed')
        self.event(dict(kind='backoff_complete',backward_seen=seen,leg_joint_delta=delta))
        return not self.stop_requested()

    def state(self,allow_recovery=False):
        raw,age=self.read()
        if raw is None or not math.isfinite(age) or not 0<=age<=.12:raise RuntimeError('skill_telemetry_stale')
        if raw['safety']['limp'] and not allow_recovery:raise RuntimeError('skill_robot_limp')
        return raw

    def run(self,name):
        self.wait_control()
        native,active,limit=SKILLS[name]
        raw=self.state();expected={'sit'} if name=='stand' else {'stand','walk'}
        if raw['policy'] not in expected or runtime_recovering(raw) or raw['safety'].get('stand_recovery_timed_out'):
            raise RuntimeError('skill_start_posture:'+name)
        if self.stop_requested():return False
        if name=='sit' and not self.backoff():return False
        self.call('robot.stop',{})
        reply=self.call('robot.do',dict(skill=native))
        result=reply.get('result',reply) if reply else {}
        if result.get('accepted') is not True:raise RuntimeError('skill_rejected:'+name+':'+str(result.get('reason','missing acknowledgement')))
        self.event(dict(kind='skill_requested',skill=name))
        start=self.clock();seen=False;settled=None;recovering=False
        try:
            while recovering or self.clock()-start<limit:
                raw=self.state(allow_recovery=True);elapsed=self.clock()-start
                if raw['safety'].get('stand_recovery_timed_out'):
                    raise RuntimeError('native_recovery_timed_out:'+name)
                seen|=raw['policy'] in active
                recovery_policy=runtime_recovering(raw)
                if recovery_policy:
                    if not recovering:self.event(dict(kind='recovery_wait',skill=name))
                    recovering=True
                # The daemon owns recovery, including its timeout. Stop/deadline
                # cancels the queue; it never disables or restarts native getup.
                if recovering and self.stop_requested():return False
                # Detect a different controller instead of toggling it back.
                if not recovery_policy and raw['policy'] not in active|expected|{'stand','walk'}:
                    raise RuntimeError('skill_external_policy:'+raw['policy'])
                if name=='sit':
                    complete=seen and raw['policy']=='sit' and not recovery_policy and not raw['safety']['limp'] and elapsed>=4.
                else:
                    stable=(seen or recovering) and runtime_ready(raw)
                    if not stable:settled=None
                    elif settled is None:settled=self.clock()
                    complete=settled is not None and self.clock()-settled>=.5
                if complete:
                    self.event(dict(kind='skill_complete',skill=name,seconds=elapsed))
                    return not self.stop_requested()
                if not seen and not recovering and elapsed>.8:raise RuntimeError('skill_not_observed:'+name)
                self.wait(.02)
            raise RuntimeError(('skill_recovery_pending:' if recovering else 'skill_recovery_timeout:')+name)
        except Exception:
            # This is a queue observer, not a second motor/recovery controller.
            if recovering:raise
            # A native skill that remains busy is reported to the owner. Never
            # disable/enable torque or manufacture a recovery transition here.
            self.abort_unconfirmed=True
            raise
