"""MuJoCo policy/physics -> joint+ideal IMU odom + ray ToF -> selected goal.

Simulator translation never enters the estimator/controller. Known synthetic
occupancy is a prior map, not a pose oracle. Truth is only sensor rendering and
scoring. This tests navigation integration, not physical hardware accuracy.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/duck_vio'))
from mujoco_walk import run, NAMES
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from official_navigation import OfficialCore, GoalFollower, assessment, gate_command, adapt_frame, inverse_apply, offset, apply
from planner import Grid

class Simulation:
    command_source='Pollen obstacle core + contact odometry + selected map goal'
    def __init__(self,build,goals,scenario='route',map_feedback=False):
        suffix='.exe' if sys.platform=='win32' else ''
        self.core=OfficialCore([str(build/('duck-official-core'+suffix))])
        self.room_extent=1.2 if scenario in ('turn_translation','restrained5','pc_faults','false_odom5') else 2.1
        self.sensors=OfficialCore([str(build/('sim-sensors'+suffix)),str(self.room_extent)],timeout=30.)
        self.goals=goals;self.scenario=scenario;self.index=0;self.controller=None
        self.command=[0.,0.,0.];self.done=False;self.frames=deque();self.rows=[];self.results=[]
        self.last_frame=-1.;self.origin=None;self.truth_origin=None;self.settle_until=5.;self.last_state=None
        self.failure=None;self.contact_count=0;self.wall_time=time.monotonic()
        self.map_feedback=map_feedback;self.map_events=[];self.initialized=False
        self.pending_arrival=False
        self.arrival_radius=.08
        self.settled_arrival_radius=.08
        # Known geometry prior. Robot location is supplied ONLY by contact odom.
        n=100;res=.05;origin=[-2.5,-2.5];cells=[]
        for y in range(n):
            for x in range(n):
                px,py=origin[0]+(x+.5)*res,origin[1]+(y+.5)*res
                blocked=abs(px)>self.room_extent-.1 or abs(py)>self.room_extent-.1
                if scenario=='detour':blocked|=(.45<px<.70 and -.25<py<.25)
                cells.append('#' if blocked else '.')
        self.grid=Grid(dict(res_m=res,width=n,height=n,origin=origin,cells=''.join(cells)))
    def configure_spec(self,spec):
        # Exclude the duck from ToF rays; keep physical contacts unchanged.
        for geom in spec.geoms:geom.group=1 if geom.type!=mujoco.mjtGeom.mjGEOM_PLANE else 0
        e=self.room_extent
        for name,pos,size in [('north',[0,e,.5],[e,.04,.5]),('south',[0,-e,.5],[e,.04,.5]),
                              ('east',[e,0,.5],[.04,e,.5]),('west',[-e,0,.5],[.04,e,.5])]:
            spec.worldbody.add_geom(name=name,type=mujoco.mjtGeom.mjGEOM_BOX,pos=pos,size=size,group=0)
        if self.scenario=='detour':
            spec.worldbody.add_geom(name='box',type=mujoco.mjtGeom.mjGEOM_BOX,pos=[.575,0,.25],size=[.125,.25,.25],group=0)
        if self.scenario=='blocked':
            spec.worldbody.add_geom(name='unexpected-box',type=mujoco.mjtGeom.mjGEOM_BOX,pos=[.6,0,.25],size=[.1,.3,.25],group=0)
    def render_frame(self,model,data,sensor,t):
        r=data.xmat[self.body].reshape(3,3);p=data.xpos[self.body]
        pos=p+r@np.array(sensor['sensor_position']);distances=[];statuses=[]
        for direction,beam in zip(sensor['directions'],sensor['sensor_beams']):
            hit=np.array([-1],dtype=np.int32)
            distance=mujoco.mj_ray(model,data,pos,r@np.array(direction),np.array([1,0,0,0,0,0],dtype=np.uint8),1,-1,hit)
            valid=0<distance<=4.
            # Wire distances are axial as maploc's real-sensor configuration.
            distances.append(round(distance*beam[0]*1000) if valid else 0)
            statuses.append(5 if valid else 255)
        f=dict(t_ns=round((t+.06)*1e9),seq=round(t*1000),rows=8,cols=8,distance_mm=distances,status=statuses)
        if self.scenario=='noise':
            f['distance_mm'][7]=40;f['status'][7]=5
            if int(t*15)%7==0:f['distance_mm'][27]=180;f['status'][27]=5
        return adapt_frame(f)[0]
    def localization_check(self,model,data,sensor,t,odom):
        return dict(state='not_instrumented',arrival_allowed=True)
    def sensor_fault(self,t):return {}
    def corrected_pose(self, mapped, odom, t):return mapped
    def step(self,model,data,step):
        if step==0:
            self.body=model.body('trunk_base').id
            self.ids=np.array([model.joint(n).qposadr[0] for n in NAMES])
        if step%20:return # 1 kHz physics, 50 Hz measured state/control.
        t=float(data.time);r=data.xmat[self.body].reshape(3,3)
        q=Rotation.from_matrix(r).as_quat()[[3,0,1,2]].tolist()
        joints=np.insert(data.qpos[self.ids],9,0.).tolist()
        f=None
        if self.frames and self.frames[0]['t_ns']<=round(t*1e9):f=self.frames.popleft()
        initialize=t>=5 and not self.initialized
        sensor=self.sensors.request(dict(joints=joints,quat=q,t_ns=round(t*1e9),frame=f,
                                        commanded=any(self.command),initialize=initialize,**self.sensor_fault(t)))
        if initialize:self.initialized=True
        self.map_events.extend(sensor['map_events'])
        od=sensor['position'];yaw=sensor['yaw']
        state=dict(t_ns=round(t*1e9),head=joints[5:9],gravity=(r.T@np.array([0,0,-1.])).tolist(),
                   trunk_height_m=od[2],pose=[od[0],od[1],yaw])
        if t-self.last_frame>=1/15:
            self.frames.append(self.render_frame(model,data,sensor,t));self.last_frame=t
        result=self.core.request(dict(samples=[state],current=state,frame=f,model_front=True))
        obstacle=assessment(result)
        truth=data.xpos[self.body].copy()
        tilt=float(np.degrees(np.arccos(np.clip(r[2,2],-1,1))))
        if truth[2]<.055 or tilt>60:self.failure='fall';self.done=True;self.command=[0.,0.,0.];return
        for contact in data.contact:
            g1,g2=contact.geom1,contact.geom2
            if model.geom_type[g1]!=mujoco.mjtGeom.mjGEOM_PLANE and model.geom_type[g2]!=mujoco.mjtGeom.mjGEOM_PLANE:
                if (model.geom_group[g1]==0)!=(model.geom_group[g2]==0):self.contact_count+=1
        if t<5:return
        if self.origin is None:
            self.origin=[od[0],od[1],yaw];self.truth_origin=[truth[0],truth[1],yaw]
        xy=inverse_apply(self.origin,od);a=math.atan2(math.sin(yaw-self.origin[2]),math.cos(yaw-self.origin[2]))
        truth_xy=inverse_apply(self.truth_origin,truth)
        confidence=self.localization_check(model,data,sensor,t,dict(x=od[0],y=od[1],yaw=yaw))
        if self.map_feedback:
            if sensor['map_pose'] is None:self.failure='map_lost';self.done=True;self.command=[0.,0.,0.];return
            m=sensor['map_pose'];mapped=[m['x'],m['y'],m['yaw']]
            if sensor.get('map_pose_frame')=='simulation_world':
                mapped=[*inverse_apply(self.origin,mapped),math.atan2(math.sin(mapped[2]-self.origin[2]),math.cos(mapped[2]-self.origin[2]))]
            mapped=self.corrected_pose(mapped,[od[0],od[1],yaw],t)
            transform=offset(mapped,[od[0],od[1],yaw]);xy=mapped[:2];a=mapped[2]
        if not confidence['arrival_allowed']:
            self.command=[0.,0.,0.];self.controller=None;self.pending_arrival=False
            self.rows.append(dict(t=t,estimate=xy,truth=truth_xy,yaw=a,goal=self.goals[self.index],
                command=self.command,control=dict(state='localization_conflict',terminal=False),
                obstacle=obstacle,tilt_deg=tilt,confidence=confidence))
            return
        if t<self.settle_until:self.command=[0.,0.,0.];return
        if self.pending_arrival:
            distance=math.dist(xy,self.goals[self.index])
            if distance<=self.settled_arrival_radius:
                self.results.append(dict(goal=self.goals[self.index],t=t,estimated=xy,truth=truth_xy,
                    estimated_error_m=distance,truth_error_m=math.dist(truth_xy,self.goals[self.index]),
                    localization_error_m=math.dist(xy,truth_xy),measurement='after settling'))
                self.index+=1
            self.pending_arrival=False
        if self.controller is None:
            if self.index==len(self.goals):self.done=True;return
            self.plan=self.grid.plan(xy,self.goals[self.index]);self.target=self.grid.next_leg(self.plan['points'])
            self.controller=GoalFollower();self.leg_started=t
        if self.map_feedback:
            local_goal=inverse_apply(transform,self.target)
            packet=dict(t=t,now=t,position=od,yaw=yaw,goal=local_goal,healthy=True,ready=True)
        else:packet=dict(t=t,now=t,position=[*xy,od[2]],yaw=a,goal=self.target,healthy=True,ready=True)
        control=self.controller.step(packet);self.command=gate_command(control['command'],obstacle)
        distance=math.dist(xy,self.goals[self.index])
        if distance<=self.arrival_radius or control['terminal'] and control['state'] in ('complete','alignment_replan'):
            self.command=[0.,0.,0.];self.controller=None;self.settle_until=t+(2. if distance<=self.arrival_radius else .5)
            self.pending_arrival=distance<=self.arrival_radius
        elif control['terminal']:
            self.failure=control['state'];self.done=True;self.command=[0.,0.,0.]
        self.rows.append(dict(t=t,estimate=xy,truth=truth_xy,yaw=a,goal=self.goals[min(self.index,len(self.goals)-1)],
             command=self.command,control=control,obstacle=obstacle,tilt_deg=tilt,confidence=confidence))
        if step%5000==0:print('SIM',self.scenario,round(t,1),'goal',self.index,'xy',[round(x,3) for x in xy],
                                 control['state'],obstacle['level'],flush=True)
    def close(self,out):
        self.core.close();self.sensors.close()
        if not self.done and not self.failure:self.failure='simulation_deadline'
        report=dict(scenario=self.scenario,goals=self.goals,arrivals=self.results,failure=self.failure,
                    contacts=self.contact_count,completed=len(self.results)==len(self.goals) and self.failure is None,
                    maximum_localization_error_m=max((math.dist(r['truth'],r['estimate']) for r in self.rows),default=None),
                    wall_seconds=time.monotonic()-self.wall_time,
                    sensor_model='50 Hz joint encoders + ideal IMU attitude; 15 Hz axial ToF rays, 60 ms read latency',
                    localization='official maploc stop matching + contact odometry' if self.map_feedback else 'official contact odometry, fixed initial map transform',
                    map_feedback=self.map_feedback,map_events=self.map_events,
                    robot_commands_sent=0)
        report['expected_obstacle_hold_pass']=(self.scenario=='blocked' and self.failure=='no_progress'
                                               and self.contact_count==0 and not self.results)
        (out/'navigation.json').write_text(json.dumps(report,indent=2))
        (out/'navigation-trace.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.rows))
        print(json.dumps(report,indent=2),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True)
    p.add_argument('--build',type=Path,default=Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release'))
    p.add_argument('--scenario',choices=['route','noise','detour','blocked'],default='route')
    p.add_argument('--seconds',type=float,default=100);p.add_argument('--motor',default='native_m6')
    p.add_argument('--map-feedback',action='store_true')
    p.add_argument('--goals',type=json.loads,default=[[.5,0.],[1.,.5],[0.,0.]])
    a=p.parse_args();f=Simulation(a.build,a.goals,a.scenario,a.map_feedback)
    try:run(a.out,motor=a.motor,seconds=a.seconds,physics_hz=1000,feedback=f,walk_start=5.,walk_end=a.seconds,record=False)
    finally:
        if a.out.exists():f.close(a.out)
