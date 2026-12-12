"""Physical MuJoCo obstacle fixtures, shared by rays, contacts, map and video.

Cone envelope follows upstream's 12-inch height / 9-inch base. Procedural mesh
is not the official USD asset. Box dimensions are explicit test fixtures.
"""
import math

COURSES = {
    'cone': [dict(name='traffic-cone-1',kind='cone',xy=[.5,0.],size=[.2286,.2286,.3048])],
    'obstacle_course': [
        dict(name='cardboard-box-1',kind='box',xy=[.5,0.],size=[.25,.35,.32]),
        dict(name='traffic-cone-1',kind='cone',xy=[.95,.4],size=[.2286,.2286,.3048]),
        dict(name='cardboard-box-2',kind='box',xy=[.3,.7],size=[.30,.28,.40]),
    ],
}


def occupied(item,x,y):
    # Cone includes a square base; use its entire footprint for planning.
    return abs(x-item['xy'][0]) <= item['size'][0]/2 and abs(y-item['xy'][1]) <= item['size'][1]/2


def add_obstacles(spec,mujoco,items):
    for item in items:
        name = item['name']
        x,y = item['xy']
        sx,sy,height = item['size']
        if item['kind']=='box':
            spec.worldbody.add_geom(name=name,type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[x,y,height/2],size=[sx/2,sy/2,height/2],rgba=[.63,.40,.19,1.],group=0,
                contype=1,conaffinity=1)
            continue
        base_height = .018
        spec.worldbody.add_geom(name=name+'-base',type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[x,y,base_height/2],size=[sx/2,sy/2,base_height/2],rgba=[.12,.12,.13,1.],
            group=0,contype=1,conaffinity=1)
        # Closed convex cone: both ray casting and physical collisions use this
        # same mesh. No visual-only cone hiding a cuboid underneath.
        n=32
        vertices=[]
        radius=sx/2
        for i in range(n):
            angle=2*math.pi*i/n
            vertices.extend([radius*math.cos(angle),radius*math.sin(angle),base_height])
        vertices.extend([0.,0.,height])
        vertices.extend([0.,0.,base_height])
        faces=[]
        for i in range(n):
            j=(i+1)%n
            faces.extend([i,j,n,n+1,j,i])
        spec.add_mesh(name=name+'-mesh',uservert=vertices,userface=faces)
        spec.worldbody.add_geom(name=name,type=mujoco.mjtGeom.mjGEOM_MESH,meshname=name+'-mesh',
            pos=[x,y,0.],rgba=[1.,.28,.025,1.],group=0,contype=1,conaffinity=1)
