"""Isaac Sim PhysX closed-loop AUTOD validation. Offline only; no robot/network API."""
import argparse
import csv
import hashlib
import json
import os
import shutil
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
ap=argparse.ArgumentParser()
ap.add_argument('--out',type=Path,required=True)
ap.add_argument('--seconds',type=float,default=12.)
ap.add_argument('--probe',action='store_true')
ap.add_argument('--render-from',type=Path)
ap.add_argument('--kp',type=float,default=2.)
ap.add_argument('--kd',type=float,default=.053)
ap.add_argument('--vx',type=float,default=.2)
ap.add_argument('--scenario',choices=['room','furniture','tof_loss'],default='room')
ap.add_argument('--render-fps',type=int,default=10)
ap.add_argument('--tof-map-feedback',action='store_true')
ap.add_argument('--full-autod',action='store_true')
ap.add_argument('--seed',type=int,default=7)
ap.add_argument('--action-coverage',action='store_true',help='Explicit offline action coverage, not random autonomy')
ap.add_argument('--unlocalized',action='store_true')
ap.add_argument('--physics-only',action='store_true')
ap.add_argument('--skills-coverage',action='store_true')
ap.add_argument('--complete-showcase',action='store_true',help='Run production FullAutod and native skills on one PhysX robot')
ap.add_argument('--skill-case',choices=['all','sit','pick','roll'],default='all')
ap.add_argument('--sit-backoff',action='store_true')
ap.add_argument('--sensor-demo',action='store_true',help='Map for goals only; IMU/ToF runtime protection')
ap.add_argument('--ooa-bridge',action='store_true',help='Serve existing MicroDuck capabilities to NOOA; simulation only')
ap.add_argument('--ooa-scene',choices=['front','right','absent'],default='right')
ap.add_argument('--ooa-record',action='store_true',help='Record synchronized observer/ego frames during actual physics steps')
ap.add_argument('--ooa-resume',action='store_true',help='Reopen an existing OOA validation folder, never replay its old RPC')
ap.add_argument('--runtime-config',type=Path,help='Saved robotd TOML; read only, no hardware connection')
ap.add_argument('--robot-profile',choices=['duck2'],help='Validate saved config against Training Studio deployment profile')
a=ap.parse_args()
if a.ooa_resume and (not a.ooa_bridge or not (a.out/'settings.json').is_file()):
    ap.error('--ooa-resume requires an existing OOA validation folder')
a.out.mkdir(parents=True,exist_ok=a.ooa_resume)
(a.out/'settings.json').write_text(json.dumps(dict(kp=a.kp,kd=a.kd,seconds=a.seconds,
    physics_hz=300,policy_hz=50,command_vx=a.vx,walk_start_s=3,walk_end_s=9,
    actuator_model='Unidentified position PD approximation; not an HD1910 fit',
    render_from=str(a.render_from) if a.render_from else None),indent=2))
ROOT=Path(__file__).resolve().parents[2]
profile_snapshot=None
if a.robot_profile:
    sys.path.insert(0,str(ROOT/'tools/training_studio'))
    from duck_deploy.robot_profiles import get
    from profile_contract import check
    profile_snapshot=get(a.robot_profile)
    if a.runtime_config is None:
        a.runtime_config=ROOT/'output/duck2-deployment-check/robotd-current.toml'
    check(profile_snapshot,a.runtime_config)
    (a.out/'robot-profile.json').write_text(json.dumps(profile_snapshot,ensure_ascii=False,indent=2),encoding='utf-8')
POLICIES=Path('D:/CodexArtifacts/open_microduck/duck_vio/isaac-walk-v1/policies')
MODEL=ROOT/('tmp/openmicroduck_rl/src/mjlab_microduck/robot/microduck/'+('robot_groundcontact.xml' if a.skills_coverage or a.complete_showcase or a.ooa_bridge else 'robot_walk.xml'))
def status(phase,**kw):
    (a.out/'status.json').write_text(json.dumps(dict(phase=phase,**kw)))
    print(phase,kw,flush=True)
status('starting')
# Isaac's importer supports one top-level default. Preserve all named classes
# under that single container, and resolve mesh assets without modifying source.
adapted=ET.parse(MODEL);adaptroot=adapted.getroot();defaults=adaptroot.findall('default')
for extra in defaults[1:]:
    defaults[0].extend(list(extra));adaptroot.remove(extra)
shutil.copytree(MODEL.parent/'assets',a.out/'assets',dirs_exist_ok=a.ooa_resume)
adaptroot.find('compiler').set('meshdir','assets')
for mesh in adaptroot.findall('./asset/mesh'):
    if not mesh.get('name'):mesh.set('name',Path(mesh.get('file')).stem)
if a.skills_coverage or a.complete_showcase or a.ooa_bridge:
    for index,geom in enumerate(adaptroot.findall(".//geom[@class='collision']")):
        if geom.get('name') in ('left_foot_collision','right_foot_collision'):continue
        mesh=adaptroot.find(f"./asset/mesh[@name='{geom.get('mesh')}']")
        alias=ET.SubElement(adaptroot.find('asset'),'mesh',dict(mesh.attrib))
        filename=f'ground_contact_{index}.stl'
        shutil.copyfile(a.out/'assets'/mesh.get('file'),a.out/'assets'/filename)
        alias.set('file',filename);alias.set('name',f'ground_contact_{index}')
        geom.set('mesh',alias.get('name'))
for side in ['left','right']:
    # 5.1 names collider prims by mesh rather than MJCF geom name.
    geom=adaptroot.find(f".//geom[@name='{side}_foot_collision']")
    mesh=adaptroot.find(f"./asset/mesh[@name='{geom.get('mesh')}']")
    alias=ET.SubElement(adaptroot.find('asset'),'mesh',dict(mesh.attrib))
    filename=side+'_foot_collision.stl'
    shutil.copyfile(a.out/'assets'/mesh.get('file'),a.out/'assets'/filename)
    alias.set('file',filename);alias.set('name',side+'_foot_collision');geom.set('mesh',side+'_foot_collision')
adapted.write(a.out/'import.xml',encoding='utf-8')
from isaacsim import SimulationApp
app=SimulationApp(dict(headless=True,width=640,height=360,multi_gpu=False,active_gpu=0,
    disable_viewport_updates=True,renderer='RaytracedLighting',anti_aliasing=0,
    extra_args=['--/app/vulkan=false','--/rtx-transient/resourcemanager/texturestreaming/memoryBudget=0.1',
                '--/rtx/hydra/geometrystreaming/gpuBudgetMB=2048']))
import numpy as np
from scipy.spatial.transform import Rotation
import onnxruntime as ort
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation,SingleRigidPrim
from isaacsim.core.utils.types import ArticulationAction
from pxr import UsdPhysics,PhysxSchema,UsdLux,Usd

world=World(stage_units_in_meters=1.,physics_dt=1/300,rendering_dt=1/30)
world.scene.add_default_ground_plane()
stage=world.stage
UsdLux.DomeLight.Define(stage,'/World/Light').CreateIntensityAttr(1500.)
if a.render_from:
    sys.path.insert(0,str(ROOT/'tools/duck_vio'))
    from isaac_sensors import render_sequence
    rows=json.loads((a.render_from/'rollout.json').read_text())
    sensorrows=json.loads((a.render_from/'sensors-ground-truth.json').read_text())
    recorded_settings=json.loads((a.render_from/'settings.json').read_text())
    recorded_settings.update(render_from=str(a.render_from),render_only=True)
    (a.out/'settings.json').write_text(json.dumps(recorded_settings,indent=2))
    world.reset()
    render_sequence(world,app,None,rows,sensorrows,a.out,MODEL,POLICIES)
    status('complete',frames='rendered recorded policy rollout')
    app.close();sys.exit(0)
ok,cfg=omni.kit.commands.execute('MJCFCreateImportConfig')
cfg.merge_fixed_joints=False;cfg.convex_decomp=False;cfg.import_inertia_tensor=True
cfg.fix_base=False;cfg.distance_scale=1.;cfg.set_make_instanceable(False)
ok,path=omni.kit.commands.execute('MJCFCreateAsset',mjcf_path=(a.out/'import.xml').as_posix(),import_config=cfg,prim_path='/duck')
if not ok:raise RuntimeError('MJCF import failed')
# Restore the walking model's foot-only world contact masks. MJCF's bitmasks
# are not represented by the importer, so shin/trunk self-only shells must
# not become world colliders. Small robot contacts also need a small margin.
colliders=[]
for prim_path in [str(p.GetPath()) for p in stage.Traverse(Usd.TraverseInstanceProxies())]:
    prim=stage.GetPrimAtPath(prim_path)
    if not prim or not prim_path.startswith('/duck') or not prim.HasAPI(UsdPhysics.CollisionAPI):continue
    parent=prim
    while parent and str(parent.GetPath()).startswith('/duck'):
        if parent.IsInstance():parent.SetInstanceable(False);break
        parent=parent.GetParent()
    p=stage.GetPrimAtPath(prim.GetPath())
    enabled=any(n in str(p.GetPath()) for n in ['left_foot_collision','right_foot_collision'])
    enabled=enabled or (a.skills_coverage or a.complete_showcase or a.ooa_bridge) and 'ground_contact_' in str(p.GetPath())
    UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(enabled)
    if enabled:
        api=PhysxSchema.PhysxCollisionAPI.Apply(p)
        api.CreateContactOffsetAttr().Set(.001);api.CreateRestOffsetAttr().Set(0.)
        colliders.append(str(p.GetPath()))
status('world_contact_masks',enabled_colliders=colliders)
if len(colliders)!=(10 if a.skills_coverage or a.complete_showcase or a.ooa_bridge else 2):raise ValueError('Unexpected world collider count')
arts=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
rigids=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
status('asset_structure',rigids=rigids)
# MJCF importer authors the old worldBody root; current PhysX needs the free root link.
root_link=next(p for p in rigids if p.endswith('/trunk_base'))
for old in arts:stage.GetPrimAtPath(old).RemoveAPI(UsdPhysics.ArticulationRootAPI)
UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(root_link))
arts=[root_link]
status('imported',articulation_roots=arts,import_path=str(path))
robot=world.scene.add(SingleArticulation(prim_path=arts[0],name='duck'))
world.reset()
status('initialized',joints=robot.dof_names,links=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)])
names=['left_hip_yaw','left_hip_roll','left_hip_pitch','left_knee','left_ankle',
       'neck_pitch','head_pitch','head_yaw','head_roll','right_hip_yaw','right_hip_roll','right_hip_pitch','right_knee','right_ankle']
ids=np.array([robot.get_dof_index(n) for n in names])
sys.path.insert(0,str(ROOT/'tools/duck_vio'))
from runtime_adapter import RuntimeAdapter
runtime=RuntimeAdapter(a.runtime_config) if a.runtime_config else RuntimeAdapter()
home=runtime.home
(a.out/'runtime-contract.json').write_text(json.dumps(runtime.evidence(),indent=2))
robot.set_joint_positions(home,joint_indices=ids)
robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
controller=robot.get_articulation_controller()
controller.set_gains(kps=np.full(robot.num_dof,a.kp),kds=np.full(robot.num_dof,a.kd))
controller.apply_action(ArticulationAction(joint_positions=home,joint_indices=ids))
ortopts=ort.SessionOptions();ortopts.intra_op_num_threads=1;ortopts.inter_op_num_threads=1
sessions={k:ort.InferenceSession(str(POLICIES/(k+'.onnx')),ortopts,providers=['CPUExecutionProvider']) for k in ['walk','stand']}
for k,s in sessions.items():
    pin={'walk':'24267be20b81ecfea545512d1832f4c9a49d416dc35fde2314c8505760e99402',
         'stand':'783951c98a745a80994abad3dc18681916648c7012a51dc0fe34732edc3d48c4'}[k]
    if hashlib.sha256((POLICIES/(k+'.onnx')).read_bytes()).hexdigest()!=pin:raise ValueError('Wrong policy hash')
headpath=next(p for p in rigids if p.endswith('/jaw_soft'))
head=SingleRigidPrim(headpath,name='head',reset_xform_properties=False)
head.initialize()
sys.path.insert(0,str(ROOT/'tools/duck_vio'))
from analyze import transform,chain,pose
modelroot=ET.parse(MODEL).getroot();bodies,headxml=chain(modelroot)
site=transform(headxml.find("site[@name='head_imu']"))

if a.ooa_bridge:
    from isaac_ooa import validate
elif a.skills_coverage:
    from isaac_skills import validate
else:
    from isaac_loop import validate
try:
    validate(globals())
except Exception:
    import traceback
    (a.out/'error.txt').write_text(traceback.format_exc())
    print(traceback.format_exc(),flush=True)
    raise
finally:
    app.close()
