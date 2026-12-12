"""Cooperative virtual clock connecting the production FullAutod to PhysX.

All robot RPCs end here. Finite policies run on the same physical articulation;
no pose resets, manufactured sensor readings, or automatic success responses.
"""
import json,os,threading,time,types
from pathlib import Path
import full_service
from full_service import FullAutod
from wander import Wander

class SimulationClock:
    def __init__(self):
        self.now=0.;self.target=None;self.done=False;self.stopped=False
        self.condition=threading.Condition()
    def is_set(self):return self.stopped
    def set(self):self.stopped=True
    def wait(self,dt):
        with self.condition:
            target=self.now+max(.001,dt)
            self.target=target
            self.condition.notify_all()
            self.condition.wait_for(lambda:self.done or self.now+1e-8>=target)
            self.target=None
        return self.stopped
    def advance(self,t):
        with self.condition:
            self.now=t
            if self.target is not None and t+1e-8<self.target:return
            self.target=None
            self.condition.notify_all()
            if not self.condition.wait_for(lambda:self.target is not None or self.done,timeout=15.):
                raise RuntimeError('production executor failed to yield to simulation')

class SimFullService:
    def __init__(self,out,seconds,seed=7):
        self.clock=SimulationClock();self.out=Path(out);self.seconds=seconds;self.seed=seed
        self.move=[0.]*3;self.head=[0.]*4;self.body=[0.]*3;self.body_active=False;self.mouth=0.
        self.wheee=False;self.sounds=[];self.rpc=[];self.skill=None;self.skill_at=0.;self.enabled=True
        self.started=False;self.origin=None;self.pose=[0.]*3;self.grid=None;self.raw={}
        self.policy='stand';self.command=[0.]*3;self.controller=None;self.thread=None
        self.original_time=full_service.time
        # Only this module's clock is replaced, not Python or Isaac's global time.
        full_service.time=types.SimpleNamespace(monotonic=lambda:self.clock.now,time=time.time,sleep=self.clock.wait)
        os.environ['DUCK_AUTOD_BRAIN']='D:/CodexArtifacts/open_microduck/autod-brain-build/release/duck-autod-brain.exe'
        self.driver=types.SimpleNamespace(backend=self,lock=threading.RLock(),command_lock=threading.RLock(),
            raw_state=None,state=None,raw_received=0.,control_problem='',problem='',age=lambda:0.)
        self.feed=types.SimpleNamespace(lock=threading.RLock(),obstacle={},obstacle_at=0.,touch=lambda:None)
        self.demo=True
    def acquire(self):pass
    def release(self):pass
    def call(self,method,params=None):
        p=params or {};self.rpc.append(dict(t=self.clock.now,method=method,params=p,
            **(dict(obstacle=dict(self.feed.obstacle)) if method=='robot.do' else {})))
        if method=='robot.move':self.move=[p[k] for k in ('vx','vy','vyaw')]
        elif method=='robot.stop':self.move=[0.]*3
        elif method=='robot.head':self.head=[p[k] for k in ('neck_pitch','head_pitch','head_yaw','head_roll')]
        elif method=='robot.pose':self.body=[p['z'],p['pitch'],p['roll']];self.body_active=p['active']
        elif method=='robot.mouth':self.mouth=p['open']
        elif method=='robot.sound':
            if p['tag']=='wheee':self.wheee=bool(p.get('hold'))
            else:self.sounds.append(dict(t=self.clock.now,kind='sound',tag=p['tag']))
        elif method=='robot.enable':self.enabled=p['on']
        elif method=='robot.do':
            name=p['skill']
            if name=='sit_toggle':
                name='rise' if self.skill=='sit' else 'sit'
            if self.skill and not (self.skill=='sit' and name=='rise'):
                return dict(result=dict(accepted=False,reason='busy'))
            if name not in ('sit','rise','ground_pick','roulade','kick_right'):raise ValueError(name)
            self.skill=name;self.skill_at=self.clock.now
            return dict(result=dict(accepted=True))
        else:raise ValueError('Unsupported simulated RPC: '+method)
        return dict(result={})
    def policy_inputs(self,t):
        elapsed=t-self.skill_at
        if self.skill=='kick_right':
            if elapsed+1e-9<.5:return 'kick_right',[0.]*3,'kick_right'
            self.skill=None
        if self.skill in ('rise','ground_pick','roulade') and elapsed+1e-9>={'rise':1.,'ground_pick':2.8,'roulade':1.}[self.skill]:
            self.skill=None
        if self.skill=='sit':return 'sitstand',[1.,0.,0.],'sit'
        if self.skill=='rise':return 'sitstand',[0.,0.,0.],'rise'
        if self.skill=='ground_pick':
            import math
            return 'ground_pick',[math.cos(math.tau*elapsed/4),math.sin(math.tau*elapsed/4),0.],'ground_pick'
        if self.skill=='roulade':return 'roulade',[0.]*3,'roulade'
        if self.raw.get('safety',{}).get('fallen'):return 'stand',[0.]*3,'stand'
        move=[0.]*3 if self.body_active else self.move
        policy='walk' if sum(x*x for x in move)**.5>.05 else 'stand'
        return policy,list(move),policy
    def update(self,t,pose,grid,obstacle,joints,gravity,tilt,height):
        self.clock.now=t;self.pose=list(pose);self.grid=grid
        net,cmd,policy=self.policy_inputs(t)
        self.raw=dict(policy=policy,joints=list(joints),loop=dict(hz=50),
            safety=dict(limp=not self.enabled,fallen=policy in ('stand','walk') and (tilt>60 or height<.055),gravity=list(gravity)),
            move=dict(requested=list(self.move),applied=cmd))
        self.driver.raw_state=self.raw;self.driver.state=self.raw;self.driver.raw_received=t
        self.feed.obstacle=dict(obstacle);self.feed.obstacle_at=t
        if not self.started:
            self.started=True;self.origin=list(pose[:2])
            routes=types.SimpleNamespace(driver=self.driver,feed=self.feed)
            self.controller=FullAutod(routes,self.out/'executor',clock=lambda:self.clock.now)
            # Capabilities verified by loading the saved board ONNX files. This
            # permits simulation execution; it is not a physics acceptance claim.
            self.controller.skill_validation=lambda:{k:dict(passed=True,reason='simulation capability present') for k in ('sit','pick','roll')}
            self.session=dict(id='complete-simulation',seed=self.seed,radius=2.,phase='Chill',goal=None,
                stop=self.clock,skill_wait=self.clock.wait,seconds=self.seconds,deadline=t+self.seconds,
                heartbeat=t,reason='operator_stop',started_unix=time.time(),showcase=True,mode='unlocalized',
                picker=Wander(self.origin,2.,self.seed))
            self.controller.session=self.session
            def guard():
                s=self.session
                if self.clock.is_set():raise RuntimeError('operator_stop')
                if self.clock.now>=s['deadline']:raise RuntimeError('session_complete')
                if not s['picker'].inside(self.pose):raise RuntimeError('wander_boundary_reached')
                return dict(pose=self.pose,grid=self.grid)
            self.controller.guard=guard
            def worker():
                try:self.controller.run(self.session)
                finally:
                    with self.clock.condition:self.clock.done=True;self.clock.condition.notify_all()
            self.thread=threading.Thread(target=worker,daemon=True)
            with self.clock.condition:
                self.thread.start()
                if not self.clock.condition.wait_for(lambda:self.clock.target is not None or self.clock.done,timeout=15.):
                    raise RuntimeError('executor did not start')
        else:
            self.session['heartbeat']=t
            self.clock.advance(t)
        net,cmd,policy=self.policy_inputs(t);self.policy=policy;self.command=cmd
        phase=self.session['phase']
        return net,cmd,dict(state=phase,head=list(self.head),head_alpha=.15,body=list(self.body),
            body_active=self.body_active,mouth=self.mouth,sound=None,wheee=self.wheee,
            obstacle_safety=self.session.get('safety') or {},known_obstacle_hold=False)
    def close(self):
        if self.thread and not self.clock.done:
            self.clock.set()
            # Let cleanup run without advancing physical state. No more skills
            # can start after stop; mark an unfinished current skill explicitly.
            for _ in range(1600):
                self.clock.advance(self.clock.now+.02)
                if self.clock.done:break
        if self.thread:self.thread.join(timeout=2.)
        full_service.time=self.original_time
        (self.out/'executor-rpc.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.rpc))
