"""Pinned Pollen obstacle core + explicit adapters for clicked map goals.

No autonomous wandering. Coordinate math follows autod/src/map.rs; the compiled
helper executes upstream obstacle rules with an explicit saved-calibration seam
in the reprojector. Default (uncalibrated) behavior remains upstream.
"""
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import threading
from planner import leg_arrival_tolerance
from body_occlusion import body_occlusion_cells

UPSTREAM='094d4bb4af31ec181156e1ea772437fdd7a55978'
TRUSTED=(4,5,6,9,10,12,13)
# Operator-selected clearance from the model front, shared by reporting and gating.
STOP_MM=100

def load_calibration():
    path=os.environ.get('DUCK_TOF_FLOOR_PROFILE')
    if not path:return None
    value=json.loads(Path(path).read_text(encoding='utf-8'))
    for key,limit in [('pitch_deg',15),('roll_deg',15),('height_offset_m',.05)]:
        v=value.get(key)
        if type(v) not in (int,float) or not math.isfinite(v) or abs(v)>limit:
            raise ValueError('Invalid saved ToF calibration '+key)
    if not isinstance(value.get('name'),str) or not value['name']:raise ValueError('Missing calibration name')
    return {**{k:value[k] for k in ['name','pitch_deg','roll_deg','height_offset_m']},'range_is_axial':True}

def wrap(a): return math.atan2(math.sin(a),math.cos(a))

def apply(t,p):
    c,s=math.cos(t[2]),math.sin(t[2])
    return [t[0]+c*p[0]-s*p[1],t[1]+s*p[0]+c*p[1]]

def inverse_apply(t,p):
    x,y=p[0]-t[0],p[1]-t[1];c,s=math.cos(t[2]),math.sin(t[2])
    return [c*x+s*y,-s*x+c*y]

def offset(mapped,odom):
    a=wrap(mapped[2]-odom[2]);c,s=math.cos(a),math.sin(a)
    return [mapped[0]-c*odom[0]+s*odom[1],mapped[1]-s*odom[0]-c*odom[1],a]

def paired_transform(status,telemetry):
    """Mapd adapter currently timestamps reception; do not mix robot uptime in.

    A future map producer using source time must advertise timestamp_basis.
    Retain at most a 60 ms pairing error, interpolate yaw across +/-pi.
    """
    m=status.get('state',{})
    if m.get('lost') or not m.get('pose'):raise ValueError('地圖尚未定位；請先手動觀察已掃描的牆角')
    stamp=m['t_ns']/1e9
    source=m.get('timestamp_basis')=='robot_monotonic'
    samples=[((s.get('t_ns',0)/1e9 if source else at),s) for s,at,_ in telemetry]
    samples=[x for x in samples if x[0]>0]
    if not samples:raise ValueError('等待可配對的里程計資料')
    a=max((x for x in samples if x[0]<=stamp),default=samples[0],key=lambda x:x[0])
    b=min((x for x in samples if x[0]>=stamp),default=samples[-1],key=lambda x:x[0])
    if min(abs(a[0]-stamp),abs(b[0]-stamp))>.06:raise ValueError('找不到同時刻的里程計資料')
    alpha=max(0.,min(1.,(stamp-a[0])/(b[0]-a[0]))) if b[0]!=a[0] else 0.
    oa,ob=a[1]['odom'],b[1]['odom']
    od=[oa['position'][i]+alpha*(ob['position'][i]-oa['position'][i]) for i in (0,1)]
    od.append(oa['yaw']+alpha*wrap(ob['yaw']-oa['yaw']))
    p=m['pose'];return offset([p['x'],p['y'],p['yaw']],od)

def sample_of(state,received):
    joints=state.get('joints',[]);g=state.get('safety',{}).get('gravity',[])
    od=state['odom'];p=od['position']
    if len(joints)!=15 or len(g)!=3 or len(p)!=3:raise ValueError('缺少實測關節或姿態')
    values=[*joints,*g,*p,od['yaw']]
    if not all(isinstance(v,(float,int)) and math.isfinite(v) for v in values):raise ValueError('姿態資料無效')
    if not .8<=math.sqrt(sum(x*x for x in g))<=1.2:raise ValueError('重力方向尚未有效')
    source=state.get('t_ns',0)
    # Old robotd has only process uptime t. Receipt fallback is explicit in logs.
    if not source:source=round(received*1e9)
    if abs(source/1e9-received)>.12:raise ValueError('機器人來源時間與接收時間不符')
    return dict(t_ns=source,head=joints[5:9],gravity=g,trunk_height_m=p[2] if p[2]>.02 else None,
                pose=[p[0],p[1],od['yaw']])

def adapt_frame(frame):
    """Structural masks become UNKNOWN, never synthetic no-target/clear.

    255 is kept only when emitted by the raw sensor stream. Explicit target
    counts, when available, must agree. No invented no-target values.
    """
    f=dict(frame,status=list(frame['status']),distance_mm=list(frame['distance_mm']))
    if len(f['status'])!=64 or len(f['distance_mm'])!=64:raise ValueError('ToF 必須為 8×8')
    counts=frame.get('nb_target_detected');excluded=[]
    if counts is not None and len(counts)!=64:raise ValueError('ToF 目標數格式無效')
    body_cells=set(body_occlusion_cells())
    for i,(d,s) in enumerate(zip(f['distance_mm'],f['status'])):
        # Confirmed robot-local occlusions can mix structure/background over
        # a wide range: applying a short-distance cutoff leaks false hazards.
        # Treat the unreliable rays as unknown, including no-target returns.
        body=i in body_cells
        inconsistent=counts is not None and ((s in TRUSTED and counts[i]==0) or (s==255 and counts[i]>0))
        if body or inconsistent:f['status'][i]=0
        if body:excluded.append(i)
    return f,excluded

class OfficialCore:
    def __init__(self,command=None,timeout=.5):
        self.timeout=timeout
        binary=os.environ.get('DUCK_OFFICIAL_CORE',str(Path(__file__).with_name('duck-official-core')))
        self.proc=subprocess.Popen(command or [binary],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                   text=True,bufsize=1)
        self.answers=queue.Queue()
        def reader():
            for line in self.proc.stdout:self.answers.put(line)
            self.answers.put(None)
        self.reader=threading.Thread(target=reader,daemon=True);self.reader.start()
    def request(self,packet):
        self.proc.stdin.write(json.dumps(packet,allow_nan=False)+'\n');self.proc.stdin.flush()
        line=self.answers.get(timeout=self.timeout)
        if line is None:raise RuntimeError('官方避障核心已退出')
        result=json.loads(line)
        if 'error' in result:raise ValueError(result['error'])
        return result
    def close(self):
        self.proc.stdin.close()
        try:self.proc.wait(timeout=1)
        except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        self.reader.join(1);self.proc.stdout.close()

def assessment(result):
    age=result['age_s'];gap=result['ahead_m']
    seen=age is not None and age<=1.5
    level=('unseen' if not seen else 'blocked' if gap is not None and gap*1000<=STOP_MM else
           'warning' if age>.9 or gap is not None and gap<.45 else 'clear')
    messages={'unseen':'前方觀測待更新：暫停平移，保留轉向',
              'blocked':'前方近障礙：暫停平移，保留轉向',
              'warning':'接近或觀測時間提示（不減速）','clear':'前方已有有效觀測'}
    return dict(nearby_clearance_m=result.get('nearby_clearance_m'),
                roll_floor_25cm=result.get('roll_floor_25cm',False),
                roll_floor_50cm=result.get('roll_floor_50cm',False),
                turn_envelope_radius_m=result.get('turn_envelope_radius_m'),
                level=level,fresh=seen,head_forward=seen,coverage_ok=seen,enabled=True,
                nearest_mm=None if gap is None else round(gap*1000),
                clearance_mm=None if gap is None else gap*1000,
                distance_reference='model_front' if result.get('model_front') else 'beak',
                front_extent_m=result.get('front_extent_m'),mouth_tip_trunk=result.get('mouth_tip_trunk'),
                stop_mm=STOP_MM,warning_mm=450,age_s=age,away=result['away'],
                message=messages[level],official_model=True,upstream=UPSTREAM,
                pair_delta_s=result['pair_delta_s'],frame_accepted=result['frame_accepted'],
                confirmation_revision=result.get('confirmation_revision','pollen-original'),
                near_cross_zone_rejections=result.get('near_cross_zone_rejections',0))

def gate_command(command,o):
    """Pollen freshness/obstacle gate; keep target-directed turns on missing data.

    Clicked routes hold at a real blockage rather than selecting a random new
    goal. The planner owns detours; do not steer off its checked corridor.
    """
    vx,vy,wz=command;age=o.get('age_s');gap=o.get('clearance_mm',o.get('nearest_mm'))
    if age is None or age>1.5 or gap is not None and gap<=STOP_MM:return [0.,0.,wz]
    # Operator-requested test policy: warnings are diagnostic only. Distance
    # scaling drove Duck 1's policy below its starting speed (recorded .094).
    # Preserve the caller's command; the near-obstacle/unseen hold above remains.
    return [vx,vy,wz]

class GoalFollower:
    """Selected-goal adapter of Pollen Wander's pivot/steer/arrival behavior.

    Uses our existing 0.20 m/s cap and 8 cm goal tolerance, not the wanderer's
    25 cm acceptance or its 0.30 m/s startup kick. No random goals/behaviors.
    Goal input can move each tick through map->odom; odometry stays continuous.
    """
    revision='pollen-selected-goal-v5-fixed-pivot-bearing'
    minimum_goal_distance=.025  # Short checked corners use adaptive tolerance.
    def __init__(self):
        self.started=None;self.best=math.inf;self.progress=None;self.goal=None
        self.settled=None;self.pivoting=True;self.aligned_since=None;self.best_heading=math.inf
        self.pivot_heading=None;self.pivot_started=None
    def step(self,p):
        if p.get('goal_yaw') is not None:
            if not hasattr(self,'heading_controller'):self.heading_controller=HeadingFollower()
            return self.heading_controller.step(p)
        t=p['t'];goal=p['goal'];x,y=p['position'][:2];yaw=p['yaw']
        d=math.hypot(goal[0]-x,goal[1]-y);error=wrap(math.atan2(goal[1]-y,goal[0]-x)-yaw)
        if self.started is None:self.started=t
        if self.goal is None:
            # A map correction moves this segment's goal in odometry coordinates,
            # but does not create a shorter segment with a smaller arrival band.
            self.arrival_tolerance=leg_arrival_tolerance(d)
        changed=self.goal is None or math.dist(self.goal,goal)>.02
        # A 30 cm segment with 8 cm arrival tolerance cannot use the wanderer's
        # 10 cm progress quantum (its arrival tolerance is 25 cm). Credit real
        # approach in 2 cm increments, still above ordinary stationary sway.
        if changed:
            self.best=d;self.progress=t;self.goal=list(goal);self.best_heading=abs(error)
        if d<self.best-.02:self.best=d;self.progress=t
        if self.pivoting and abs(error)<self.best_heading-.10:
            self.best_heading=abs(error);self.progress=t
        state='walking';cmd=[0.,0.,0.];terminal=False
        if not p['healthy'] or not p['ready']:state='not_ready';terminal=True
        elif self.settled is not None or d<=self.arrival_tolerance:
            # Once braking starts, finish the zero-command settling phase.
            # Sway, coasting and map updates must not restart a pivot around
            # the point. The route owner checks the settled map pose and starts
            # a fresh segment if more travel is actually required.
            if self.settled is None:self.settled=t
            state='settling' if t-self.settled<2. else 'complete';terminal=state=='complete'
        else:
            if t-self.started<.3:state='arming'
            elif t-self.progress>8.:state='no_progress';terminal=True
            else:
                # Align before advancing. Separate entry/release angles prevent
                # 50 Hz turning/walking chatter and tight circles around a goal.
                walk_limit=.28 if d<.20 else .40
                if not self.pivoting and abs(error)>walk_limit:
                    self.pivoting=True;self.aligned_since=None
                    self.pivot_heading=None;self.pivot_started=None
                if self.pivoting:
                    # Fix the bearing for this pivot. A translating gait must not
                    # chase a nearby point through a full circle. After settling,
                    # hand changed geometry back to the route planner.
                    if self.pivot_heading is None:
                        self.pivot_heading=wrap(yaw+error);self.pivot_started=t
                    pivot_error=wrap(self.pivot_heading-yaw)
                    if t-self.pivot_started>6.:
                        state='alignment_replan';terminal=True
                    elif abs(pivot_error)>.18:
                        self.aligned_since=None;state='turning'
                        cmd=[0.,0.,math.copysign(max(.65,min(1.,1.5*abs(pivot_error))),pivot_error)]
                    else:
                        if self.aligned_since is None:self.aligned_since=t
                        state='align_settling'
                        if t-self.aligned_since>=.25:
                            if abs(error)>walk_limit:state='alignment_replan';terminal=True
                            else:self.pivoting=False
                else:
                    vx=max(.15,min(.20,.20*d/.4))
                    cmd=[vx,0.,max(-.4,min(.4,1.5*error))]
        return dict(command=cmd,state=state,terminal=terminal,distance_m=d,heading_error_rad=error,
                    goal_odom_local=list(goal),controller=self.revision,arrival_tolerance_m=self.arrival_tolerance,
                    progress_age_s=t-self.progress,best_distance_m=self.best,pivoting=self.pivoting)


class HeadingFollower:
    """Optional final orientation. Stop and settle once; never orbit a point."""
    tolerance=math.radians(10)
    def __init__(self):self.started=None;self.target=None;self.settled=None
    def step(self,p):
        t=p['t'];cmd=[0.,0.,0.];terminal=False
        if self.started is None:self.started=t;self.target=p['goal_yaw']
        error=wrap(self.target-p['yaw'])
        if not p['healthy'] or not p['ready']:state='not_ready';terminal=True
        elif self.settled is not None or abs(error)<=self.tolerance:
            if self.settled is None:self.settled=t
            state='heading_settling' if t-self.settled<2. else 'complete';terminal=state=='complete'
        elif t-self.started<.3:state='arming'
        elif t-self.started>10.:state='heading_not_reached';terminal=True
        else:
            state='final_heading';cmd=[0.,0.,math.copysign(max(.65,min(1.,1.5*abs(error))),error)]
        return dict(command=cmd,state=state,terminal=terminal,heading_error_rad=error,
                    goal_yaw=self.target,controller='optional-final-heading-v1',distance_m=0.,
                    arrival_tolerance_m=.08)

def new_samples(telemetry,last_sample):
    """Convert only unconsumed state; retain every fresh sample and its clock."""
    samples=[]
    for state,received,_ in telemetry:
        stamp=state.get('t_ns',0) or round(received*1e9)
        if stamp<=last_sample:continue
        sample=sample_of(state,received)
        samples.append(sample);last_sample=sample['t_ns']
    return samples,last_sample


def observations(manager,halt):
    """50 Hz memory reprojection, 15 Hz observations, independent of the UI."""
    import select
    import socket
    import time
    from collections import deque
    from rgbd_spikes import ImageRangeFilter,current_view
    peripheral=ImageRangeFilter()
    calibration=load_calibration()
    core=OfficialCore();buffer=b'';frame=None;raw=None;excluded=[]
    history=deque(maxlen=16);last_sample=0;epoch=None;last_seq=None;reset_pending=False
    try:
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(.7);sock.connect('/run/tofd/tof.sock')
            sock.sendall(b'{"jsonrpc":"2.0","id":1,"method":"tof.stream","params":{}}\n')
            while not halt.is_set():
                now=time.monotonic();frame=None
                if select.select([sock],[],[],.02)[0]:
                    block=sock.recv(65536)
                    if not block:raise EOFError('ToF 連線中斷')
                    buffer+=block
                    if len(buffer)>1024*1024:raise ValueError('ToF 串流格式錯誤')
                    while b'\n' in buffer:
                        line,buffer=buffer.split(b'\n',1);msg=json.loads(line)
                        if msg.get('method')=='tof.unavailable':
                            raw=None;frame=None;last_seq=None;history.clear();reset_pending=True
                        if msg.get('method')=='tof.frame':
                            raw=msg['params'];frame,excluded=adapt_frame(raw)
                            history.append(raw);last_seq=raw.get('seq')
                now=time.monotonic()
                with manager.lock:
                    telemetry=list(manager.telemetry);state=manager.state
                    received=manager.received;new_epoch=manager.epoch
                if not state or now-received>.12:raise RuntimeError('機器人姿態串流已逾時')
                reset=epoch!=new_epoch or reset_pending;reset_pending=False
                if reset:epoch=new_epoch;last_sample=0
                samples,last_sample=new_samples(telemetry,last_sample)
                current=sample_of(state,received);current['t_ns']=round(now*1e9)
                if reset:peripheral=ImageRangeFilter()
                if frame is not None:
                    applied=state.get('move',{}).get('applied') or []
                    standing=(state.get('policy')=='stand' and len(applied)==3 and all(abs(v)<.025 for v in applied))
                    frame=peripheral.apply(frame,current['head'],current['pose'],current_view() if standing else None)
                result=core.request(dict(samples=samples,frame=frame,current=current,reset=reset,restored_zones=peripheral.restored if frame else [],
                                         calibration=calibration if reset else None,model_front=True))
                if result.get('released_background_rays'):
                    peripheral.events.append(dict(seq=last_seq,restored=result['released_background_rays']))
                o=assessment(result)
                yield dict(o,seq=last_seq,measured_head=current['head'],source='Pollen autod obstacle.rs',
                    timestamp_basis='robot_monotonic' if state.get('t_ns') else 'reception_fallback',
                    sensor_age_s=None if raw is None else max(0.,now-raw['t_ns']/1e9),
                    raw_frame=raw,raw_history=list(history),peripheral_filter=list(peripheral.events),floor_profile=result.get('calibration') or 'official alpha MJCF + measured posture',
                    calibration=calibration,range_convention='axial_to_slant' if calibration else 'upstream_slant',
                    body_occlusion=dict(cells=list(body_occlusion_cells()),mode='known_occluded_rays_unknown',excluded=excluded))
    finally:core.close()
