"""Alpha CAD FK and gravity-relative ToF heights, using measured robot.state joints.

Transforms copied from JoyandAI/OpenMicroDuck motion-lab/assets/microduck/robot_walk.xml
commit 379e1919541041f23d816a01c0c9755c7b12a3c9 (CAD, CC-BY-NC-SA-4.0).
No NumPy, fitting, I2C or motor commands. Optical axes: right, down, forward.
The CAD site has axes forward, left, up. Distances retain the existing axial-depth
approximation; optical mounting/intrinsics still need physical verification.
"""
import math
import json
import os
from pathlib import Path

def load_floor_profile():
    path=os.environ.get('DUCK_TOF_FLOOR_PROFILE')
    if not path:return None
    value=json.loads(Path(path).read_text(encoding='utf-8'))
    for key,limit in [('pitch_deg',15),('roll_deg',15),('height_offset_m',.05)]:
        v=value.get(key)
        if type(v) not in (int,float) or not math.isfinite(v) or abs(v)>limit:
            raise ValueError('Invalid ToF floor profile '+key)
    if not value.get('name'):raise ValueError('Missing ToF floor profile name')
    return value

FLOOR_PROFILE=load_floor_profile()

MODEL_ID='openmd-alpha-cad-379e1919-v1'
SOURCE='https://github.com/JoyandAI/OpenMicroDuck/blob/379e1919541041f23d816a01c0c9755c7b12a3c9/motion-lab/assets/microduck/robot_walk.xml'
I=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
# Each entry is parent translation (m), fixed quaternion wxyz, measured joint index.
HEAD=(( (.026,.0145,.0324215),(0,0,1,-1),5),
      ((0,-.05,0),(0,1,0,0),6),
      ((0,.0186931,-.0145),(0,0,-1,-1),7),
      ((-.0179,0,.0145),(1,0,-1,0),8),
      ((.0135,.0224086,-.0733),(1,0,1,0),None))
LEFT=(((.006,.0175,-.005),(0,-1,-1,0),0),
      ((0,.0165,.0125),(1,-1,0,0),1),
      ((.025,0,-.0185),(1,-1,1,-1),2),
      ((.022,.0357771,-.004),(0,1,1,0),3),
      ((0,.042,-.026),(0,1,0,0),4),
      ((0,-.0238146,-.0140852),(0,0,1,1),None))
RIGHT=(((.006,-.0175,-.005),(0,1,1,0),10),
       ((0,.0165,.0125),(0,0,1,1),11),
       ((.025,0,-.0185),(1,-1,1,-1),12),
       ((-.022,.0357771,-.004),(0,1,0,0),13),
       ((-.042,0,-.026),(0,-1,-1,0),14),
       ((0,-.0238146,-.0140852),(1,-1,0,0),None))


def dot(a,b):return sum(x*y for x,y in zip(a,b))
def mv(r,v):return tuple(dot(row,v) for row in r)
def mm(a,b):return tuple(tuple(dot(row,col) for col in zip(*b)) for row in a)
def add(a,b):return tuple(x+y for x,y in zip(a,b))


def rotation(q):
    norm=math.sqrt(dot(q,q));w,x,y,z=(v/norm for v in q)
    return ((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
            (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),
            (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))


def fk(chain,joints):
    r,p=I,(0.,0.,0.)
    for offset,q,index in chain:
        p=add(p,mv(r,offset));r=mm(r,rotation(q))
        if index is not None:
            angle=joints[index];c,s=math.cos(angle),math.sin(angle)
            r=mm(r,((c,-s,0),(s,c,0),(0,0,1)))
    return r,p


def vector(value,length):
    return (isinstance(value,(list,tuple)) and len(value)==length
            and all(type(v) in (int,float) and math.isfinite(v) for v in value))


def pose_geometry(state):
    """Return a floor prior from gravity + both leg chains, without learning obstacles."""
    safety=state.get('safety') or {};joints=state.get('joints');g=safety.get('gravity')
    if state.get('policy') not in ('stand','walk') or any(safety.get(k) for k in ('fallen','limp','stand_recovery')):
        raise ValueError('站姿／行走姿態未就緒')
    if not vector(joints,15) or max(abs(v) for v in joints)>3.2:
        raise ValueError('缺少有效的實測關節角度')
    if not vector(g,3) or not .8<=math.sqrt(dot(g,g))<=1.2:
        raise ValueError('缺少有效 IMU 重力方向')
    up=tuple(-v/math.sqrt(dot(g,g)) for v in g)
    if up[2]<.6:raise ValueError('機身傾斜過大，不排除地面')
    r,p=fk(HEAD,joints);left=fk(LEFT,joints)[1];right=fk(RIGHT,joints)[1]
    # The lowest foot is the contact prior during a step. No accumulated odometry drift.
    foot_level=min(dot(up,left),dot(up,right))
    if not .055<=-foot_level<=.23 or abs(dot(up,left)-dot(up,right))>.08:
        raise ValueError('足端高度不符合支撐條件')
    height=1000*(dot(up,p)-foot_level)
    if FLOOR_PROFILE:
        position=state.get('odom',{}).get('position')
        if not vector(position,3) or not .055<=position[2]<=.24:
            raise ValueError('缺少有效離地高度，不使用個體地面模型')
        height=1000*(position[2]+dot(up,p)+FLOOR_PROFILE['height_offset_m'])
        pitch=math.radians(FLOOR_PROFILE['pitch_deg'])/2
        roll=math.radians(FLOOR_PROFILE['roll_deg'])/2
        r=mm(mm(r,rotation((math.cos(pitch),0,math.sin(pitch),0))),
             rotation((math.cos(roll),math.sin(roll),0,0)))
    if not 80<=height<=450:raise ValueError('ToF 離地高度不合理')
    optical=mm(r,((0,0,1),(-1,0,0),(0,-1,0)))
    normal=tuple(-dot(up,col) for col in zip(*optical))
    return {'model_id':MODEL_ID,'floor_profile':FLOOR_PROFILE['name'] if FLOOR_PROFILE else None,
            'sensor_height_mm':height,'normal':normal,
            'rotation':optical,'origin_mm':tuple(v*1000 for v in p),
            'foot_heights_mm':[1000*dot(up,left),1000*dot(up,right)],
            'joint_source':'robot.state.joints','gravity_source':'robot.state.safety.gravity',
            'head_joints_rad':list(joints[5:9]),'forward_observed':optical[0][2]>.5,
            'tolerance_mm':20.}


def floor_bounds(geometry):
    # Duck 1 stationary observations include -20..-31 mm floor residuals.
    # Bound this one-sided allowance; do not widen the raised-object tolerance
    # or silently classify arbitrary below-plane returns as free floor.
    below=35. if geometry.get('floor_profile')=='duck1-floor-22cm-v1' else geometry['tolerance_mm']
    return -below,geometry['tolerance_mm']


def classify(values,tangents,geometry):
    heights={};expected={};points={};floor={}
    n=geometry['normal'];height=geometry['sensor_height_mm']
    low,high=floor_bounds(geometry)
    for i,d in values.items():
        ray=(tangents[i%8],tangents[i//8],1.)
        h=height-d*dot(n,ray);heights[str(i)]=round(h,1)
        incidence=dot(n,ray)
        if incidence>.08:expected[str(i)]=round(height/incidence,1)
        points[i]=add(geometry['origin_mm'],mv(geometry['rotation'],tuple(d*v for v in ray)))
        # Below-sensor near-field ghosts are never silently converted to floor.
        if d>=80 and incidence>.08 and low<=h<=high:floor[i]=d
    if geometry.get('floor_profile')=='duck1-floor-22cm-v1':
        # A short negative outlier at a floor boundary needs independent local
        # support. Seeds are strictly +/-20 mm; expanded cells cannot grow seeds.
        seeds={i for i in floor if abs(heights[str(i)])<=20}
        for i,d in values.items():
            if i in floor or not -50<=heights[str(i)]<low or d<80:continue
            ray=(tangents[i%8],tangents[i//8],1.)
            if dot(n,ray)<=.08:continue
            neighbors={j for j in seeds if abs(j//8-i//8)<=1 and abs(j%8-i%8)<=1}
            if len(neighbors)>=2 and any(j//8>i//8 for j in neighbors):floor[i]=d
    return floor,heights,expected,points
