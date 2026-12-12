"""Pollen autonomous personality, shared by offline physics and the board executor.

The upstream state machine owns timing and sound edges. This adapter only converts
its output and applies stricter local map/boundary limits. It never opens robot IO.
"""
import math
import os
import random
from avoidance import Avoidance
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'duck_map_navigation'))
from official_navigation import OfficialCore, gate_command
from planner import Grid
from known_obstacles import KnownObstacles
from demo_safety import apply as sensor_gate, assess as sensor_assessment

REVISION='pollen-autod-094d4bb-yaw-telemetry-v3.3.3'
HEAD_KEYS=('neck_pitch','head_pitch','head_yaw','head_roll')
LABELS={'Chill':'放鬆休息','LookAround':'好奇環顧','Wander':'探索漫步',
        'TurnInPlace':'換方向看看','Zoomies':'興奮小跑','Stretch':'伸展與搖頭',
        'Ruffle':'抖抖羽毛','Dance':'隨興跳舞','Sneeze':'打噴嚏','Survey':'觀察環境',
        'Brace':'停下避讓','Petted':'享受摸摸','Nap':'打盹'}


class Behaviour:
    def __init__(self,seed=7,binary=None,offline_exercises=False,map_clearance_required=True):
        binary=binary or os.environ.get('DUCK_AUTOD_BRAIN',str(Path(__file__).with_name('duck-autod-brain')))
        self.core=OfficialCore([str(binary)]+(['--enable-offline-exercises'] if offline_exercises else []),timeout=.3)
        self.map_clearance_required=map_clearance_required
        self.seed=seed
        self.initial=True
        self.last_state=None
        self.events=[]
        self.known_obstacles=None
        self.reserve_grid=None
        self.reserve_version=None
        self.sound_head=[0.]*4;self.sound_at=-10.
        self.mouth_sound_at=-10.
        self.returning=False
        self.avoidance=Avoidance()
        self.avoid_goal=None
        self.voice_rng=random.Random(seed+3300)
        self.long_next=self.voice_rng.uniform(8.,12.)
        self.long_until=-1.;self.was_wheee=False

    def prepare(self,grid):
        if grid is None:return
        if self.known_obstacles is None or self.known_obstacles.grid.version!=grid.version:
            self.known_obstacles=KnownObstacles(grid)
        if not self.map_clearance_required:return
        if self.reserve_version!=grid.version:
            self.reserve_grid=Grid(grid.data,radius=grid.radius+.10)
            self.reserve_version=grid.version

    def step(self,t,dt,pose,obstacle,grid,origin,radius=1.5,busy=False,heard=None,petting=False,exercise_state=None,display_state=None,can_ground_pick=False,can_sit_stand=False,sitting=False):
        self.prepare(grid)
        protection=sensor_assessment(obstacle)
        q=dict(dt=dt,pose=pose,busy=busy,heard=heard,petting=petting,map_off=grid is None,
               can_ground_pick=can_ground_pick,can_sit_stand=can_sit_stand,sitting=sitting,
               obstacle=None if not protection['fresh'] else dict(
                   ahead_m=protection['front_gap_m'],
                   age_s=obstacle.get('age_s') or 0.,away=obstacle.get('away',1.)))
        if self.avoid_goal is not None:
            q['return_to']=self.avoid_goal;self.avoid_goal=None
        if exercise_state:q['exercise_state']=exercise_state
        if display_state:q['display_state']=display_state
        # Select an inward goal before the hard radius gate stops every step.
        # Steering is still official Wander, with all gates below unchanged.
        distance=math.dist(pose[:2],origin)
        return_at=max(.1,radius-.45)
        if self.returning and distance<return_at*.5:self.returning=False
        if not busy and distance>=return_at and (not self.returning or display_state=='Wander'):
            q['return_to']=list(origin);self.returning=True
        if self.initial:
            q['reset_seed']=self.seed
        if self.initial and grid is not None:
            # Teach the official goal picker about the local activity boundary.
            # Reserve 20 cm for standing drift and the stopping tail.
            data=dict(grid.data);cells=list(data['cells'])
            for y in range(grid.h):
                for x in range(grid.w):
                    if math.dist(grid.center((x,y)),origin)>radius-.2:
                        cells[y*grid.w+x]='#'
            data['cells']=''.join(cells)
            q.update(reset_seed=self.seed,grid=data)
        s=self.core.request(q);self.initial=False
        avoid_cmd,avoid,released=self.avoidance.step(t,dt,pose,obstacle,protection,busy,
                                                    approaching=s['command'][0]>.01)
        if released:self.avoid_goal=[pose[0]+.6*math.cos(pose[2]),pose[1]+.6*math.sin(pose[2])]
        s['returning_inside_radius']=self.returning
        s['raw_command']=list(s['command'])
        cmd,protection=sensor_gate(s['command'],obstacle)
        s['avoidance']=avoid
        if avoid_cmd is not None:
            cmd=avoid_cmd;s['head']=[0.]*4
            s['body']=[0.]*3;s['body_active']=False
            s['state']=avoid['phase']
        s['obstacle_safety']=protection
        if not protection['body_pose_allowed']:
            s['body']=[0.,0.,0.];s['body_active']=False
        if not protection['turn_allowed'] and any(s['raw_command']):s['head']=[0.,0.,0.,0.]
        # Keep the entire 0.5-second predicted arc within known floor and radius.
        # This also covers reverse steps and lateral commands.
        points=[list(pose[:2])]
        for i in range(1,11):
            u=i*.05;theta=pose[2]+cmd[2]*u/2
            points.append([pose[0]+(cmd[0]*math.cos(theta)-cmd[1]*math.sin(theta))*u,
                           pose[1]+(cmd[0]*math.sin(theta)+cmd[1]*math.cos(theta))*u])
        s['boundary_hold']=any(math.dist(p,origin)>radius-.10 for p in points)
        s['map_hold']=self.map_clearance_required and grid is not None and (not grid.safe(pose[:2]) or any(not self.reserve_grid.line(a,p)
                                                 for a,p in zip(points,points[1:])))
        s['known_obstacle_hold']=grid is not None and self.known_obstacles.blocked(points)
        s['map_hold']=s['map_hold'] or s['known_obstacle_hold']
        s['map_used']=grid is not None
        s['map_clearance_required']=self.map_clearance_required
        s['motion_hold']=s['map_hold'] or s['boundary_hold']
        if busy or s['motion_hold']:cmd=[0.,0.,0.]
        if s['motion_hold']:
            # Posing can make the balance policy step while twist is zero.
            # Keep that standing adjustment away from walls too.
            s['body']=[0.,0.,0.];s['body_active']=False
        s['command']=cmd
        # The original sustained voice is independent of the rare Zoomies state.
        # It shares one audio channel with chirps: never interrupt a held phrase.
        if busy or avoid_cmd is not None:
            self.long_until=-1.
        elif t>=self.long_next:
            self.long_until=t+self.voice_rng.uniform(1.6,2.8)
            self.long_next=self.long_until+self.voice_rng.uniform(18.,28.)
        s['wheee']=not busy and avoid_cmd is None and (s['wheee'] or t<self.long_until)
        if s['wheee']:s['sound']=None
        if s['wheee'] and not self.was_wheee:
            self.events.append(dict(t=t,kind='sound',tag='wheee'))
        self.was_wheee=s['wheee']
        # Pair audible phrases with meaningful head motion, not every 50 Hz tick.
        moved=max(abs(a-b) for a,b in zip(s['head'],self.sound_head))>.12
        if not busy and not s['wheee'] and moved and t-self.sound_at>=.8 and not s['sound']:
            s['sound']='coo' if s['state'] in ('Chill','LookAround','Stretch') else 'chirp'
        if s['sound']:
            self.sound_at=t;self.sound_head=list(s['head']);self.mouth_sound_at=t
        # Added sound events need their own beak envelope. Keep it visible for
        # servo response instead of a one-tick pulse, then explicitly close.
        elapsed=t-self.mouth_sound_at
        if not busy and 0<=elapsed<.65:
            envelope=.8 if elapsed<.20 else .8*(1.-(elapsed-.20)/.45)
            s['mouth']=max(s['mouth'],envelope)
        if s['wheee'] and not busy:s['mouth']=max(s['mouth'],.65)
        if busy:s['mouth']=0.;self.mouth_sound_at=-10.
        if s['state']!=self.last_state:
            self.events.append(dict(t=t,kind='state',state=s['state']))
            self.last_state=s['state']
        if s['sound']:self.events.append(dict(t=t,kind='sound',tag=s['sound']))
        return s

    def close(self):self.core.close()


def intents(s,head_alpha_supported=False):
    """robotd RPC payloads; upstream body order is z,pitch,roll."""
    head=dict(zip(HEAD_KEYS,s['head']))
    if head_alpha_supported:head['alpha']=s['head_alpha']
    items=[('robot.move',dict(zip(('vx','vy','vyaw'),s['command']))),
           ('robot.head',head),('robot.pose',dict(z=s['body'][0],pitch=s['body'][1],roll=s['body'][2],active=s['body_active'])),
           ('robot.mouth',dict(open=s['mouth']))]
    if s['sound']:items.append(('robot.sound',dict(tag=s['sound'])))
    # Always send the level so a previous excitement sound is explicitly stopped.
    items.append(('robot.sound',dict(tag='wheee',hold=s['wheee'])))
    return items


def neutral_intents():
    return [('robot.stop',{}),('robot.head',dict.fromkeys(HEAD_KEYS,0.)),
            ('robot.pose',dict(z=0.,pitch=0.,roll=0.,active=False)),
            ('robot.mouth',dict(open=0.)),('robot.sound',dict(tag='wheee',hold=False))]
