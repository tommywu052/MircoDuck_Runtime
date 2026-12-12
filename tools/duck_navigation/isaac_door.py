"""Isaac Sim RGB/depth closed-loop navigation prototype; kinematic body, not gait proof."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

os.environ.setdefault('OMNI_KIT_ACCEPT_EULA', 'YES')
parser = argparse.ArgumentParser()
parser.add_argument('--job', required=True)
args, unknown = parser.parse_known_args()
job_path = Path(args.job).resolve()
job = json.loads(job_path.read_text(encoding='utf-8'))
dest = job_path.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
from storage import save_json

save_json(dest/'status.json', {'running':True,'phase':'初始化 RTX 渲染器…','steps':0})

from isaacsim import SimulationApp
simulation_app = SimulationApp({'headless': True, 'width': 800, 'height': 600,
                                  'multi_gpu': False, 'active_gpu':0,
                                  'disable_viewport_updates':True,
                                  'extra_args': ['--/app/vulkan='+('true' if job.get('graphics_api')=='vulkan' else 'false'),
                                      '--/rtx-transient/resourcemanager/texturestreaming/memoryBudget=0.1',
                                      '--/rtx/hydra/geometrystreaming/gpuBudgetMB=2048'],
                                  'renderer': 'RaytracedLighting', 'anti_aliasing': 0})

import numpy as np
from PIL import Image, ImageDraw
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid, VisualCuboid
from isaacsim.sensors.camera import Camera
from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats
from pxr import UsdLux
import omni.replicator.core as rep
from core import Navigator
from vlm import ground
from sensors import tof_from_depth, target_distance, corridor_distance, door_geometry
from chair_fusion import ChairNavigator, fuse_chair, overlay as chair_overlay, intersects


save_json(dest/'status.json', {'running':True,'phase':'建立場景與初始化相機…','steps':0})
world = World(stage_units_in_meters=1., physics_dt=1/60, rendering_dt=1/30)
world.scene.add_default_ground_plane()
stage = world.stage
light = UsdLux.DomeLight.Define(stage, '/World/Light')
light.CreateIntensityAttr(1600.)


def box(name, pos, scale, color, collision=True):
    cls = FixedCuboid if collision else VisualCuboid
    return world.scene.add(cls(prim_path='/World/'+name, name=name, position=np.array(pos),
                               scale=np.array(scale), size=1., color=np.array(color)))


scenario = job.get('scenario', 'center')
chair_test = scenario in ('chair_slow','chair_fast')
chair_speed = .24 if scenario=='chair_fast' else .12
door_y = .48 if scenario == 'offset' else 0.
door_x = 1.8
has_door = scenario != 'absent' and not chair_test
# Miniature indoor test scene. Scene coordinates are used only for rendering/evaluation.
back_x = 3.9 if chair_test else 1.88
box('BackWall', (back_x, 0, .8), (.08, 3.6, 1.6), (.72,.75,.78))
box('LeftWall', (.6,1.8,.8), (3.,.08,1.6), (.76,.8,.85))
box('RightWall', (.6,-1.8,.8), (3.,.08,1.6), (.83,.8,.73))
box('Floor', (.6,0,-.008), (4.,3.6,.01), (.42,.46,.5), False)
for i in range(-3, 8):
    box('FloorLine'+str(i+3), (i*.35,0,.0005), (.008,3.6,.001), (.57,.6,.63), False)
door_parts=[]
if has_door:
    door_parts.append(box('DoorPanel', (door_x,door_y,.7), (.045,.72,1.4), (.35,.16,.07)))
    for sign in [-1, 1]:
        door_parts.append(box('DoorFrame'+('Left' if sign > 0 else 'Right'), (door_x-.015,door_y+sign*.39,.73), (.08,.06,1.46), (.88,.87,.78)))
    door_parts.append(box('DoorLintel', (door_x-.015,door_y,1.46), (.08,.84,.08), (.88,.87,.78)))
    door_parts.append(box('DoorHandle', (door_x-.05,door_y-.24,.56), (.05,.12,.035), (.8,.7,.3), False))
obstacles = [(back_x,0,.08,3.6),(.6,1.8,3.,.08),(.6,-1.8,3.,.08)]
if chair_test:
    # Known-colour low chair: 0.50 x 0.48 m footprint, seat at camera/ToF height.
    # Geometry/labels below are renderer and evaluation inputs only.
    box('ChairSeat',(1.35,0,.27),(.5,.48,.08),(.08,.65,.2))
    for ix in (-1,1):
        for iy in (-1,1):
            box('ChairLeg'+str(ix+1)+str(iy+1),(1.35+ix*.205,iy*.195,.115),(.06,.06,.23),(.08,.65,.2))
    box('ChairBack',(1.57,0,.435),(.06,.48,.33),(.08,.65,.2))
    obstacles.append((1.35,0,.5,.48))
if has_door:
    obstacles.append((door_x,door_y,.045,.72))
if scenario in ('blocked','sealed'):
    width=3.6 if scenario=='sealed' else .58
    box('Obstacle', (.52,0,.35), (.25,width,.7), (.1,.28,.65))
    obstacles.append((.52,0,.25,width))
duck = box('DuckProxy', (0,0,.12), (.22,.16,.24), (.96,.75,.08), False)
camera = Camera(prim_path='/World/RobotCamera', position=np.array([.08,0,.28]),
                orientation=euler_angles_to_quats(np.array([0.,0.,0.])), frequency=30,
                resolution=(640,480))
world.reset()
camera.initialize()
camera.set_focal_length(1.2)
camera.set_horizontal_aperture(2.0955)
camera.set_clipping_range(.02,20.)
camera.add_distance_to_image_plane_to_frame()
for _ in range(20): world.step(render=True)
nav = ChairNavigator(chair_speed) if chair_test else Navigator()
pose = [0., 0., math.pi/2 if scenario=='hidden' else 0.]
def place_robot():
    duck.set_world_pose(position=np.array([pose[0],pose[1],.12]),
                        orientation=euler_angles_to_quats(np.array([0.,0.,pose[2]])))
    camera.set_world_pose(position=np.array([pose[0]+.08*math.cos(pose[2]),
                          pose[1]+.08*math.sin(pose[2]),.28]),
                          orientation=euler_angles_to_quats(np.array([0.,0.,pose[2]])))
place_robot()
records = []
outcome = 'step_limit'
collisions = 0
started = time.monotonic()
save_json(dest/'status.json', {'running': True, 'phase': '相機就緒，開始視覺推論', 'steps': 0})
try:
    for step in range(job.get('max_steps', 140)):
        if (dest/'cancel').exists(): outcome = 'cancelled'; break
        save_json(dest/'status.json', {'running':True,'phase':'擷取新的 RTX 相機影像…','steps':step})
        # Deliberate disturbances exist only in the test environment, never sent to Navigator.
        if step==5 and scenario=='moving':
            door_y+=.8
            for part in door_parts:
                position,orientation=part.get_world_pose();position[1]+=.8
                part.set_world_pose(position=position,orientation=orientation)
            obstacles[3]=(door_x,door_y,.045,.72)
        if step==5 and scenario=='drift':
            pose[2]+=.5
            place_robot()
        for _ in range(4): world.step(render=True)
        rgba = None
        capture_deadline=time.monotonic()+8
        for attempt in range(80):
            if job.get('graphics_api')!='vulkan':
                world.step(render=True); simulation_app.update()
            else:
                rep.orchestrator.step(rt_subframes=4, pause_timeline=False)
                rep.orchestrator.wait_until_complete()
            rgba = camera.get_rgba()
            if rgba is not None:rgba=np.array(rgba,copy=True)
            print('CAMERA', step, attempt, getattr(rgba,'shape',None),
                  str(getattr(rgba,'dtype',None)),float(np.mean(rgba[:,:,:3])) if rgba is not None and rgba.ndim==3 else None,flush=True)
            if rgba is not None and rgba.ndim == 3 and rgba.shape[:2] == (480,640):
                if rgba[:,:,:3].mean()>3:break
            if time.monotonic()>=capture_deadline:break
            world.render();simulation_app.update()
            time.sleep(.1)  # Let the asynchronous RTX post-render copy finish during sensor startup.
        if rgba is None or rgba.ndim != 3 or rgba.shape[:2] != (480,640):
            raise RuntimeError('Isaac camera did not produce a complete RGB frame: '+str(getattr(rgba,'shape',None)))
        rgb = rgba[:,:,:3].astype('uint8')
        if float(rgb.mean())<3 or float(rgb.std())<2:
            raise RuntimeError('相機黑幀或無有效畫面：拒絕送出導航動作')
        depth = np.asarray(camera.get_depth()).reshape((480,640))
        image = Image.fromarray(rgb)
        frame_name = f'frame-{step:03d}.jpg'
        image.save(dest/frame_name, quality=90)
        image.save(dest/f'input-{step:03d}.jpg',quality=90)
        save_json(dest/'status.json', {'running': True, 'phase': '辨識門口中', 'steps': step,
                                      'frame': frame_name})
        # The controller receives only 64 ideal ranges, never dense depth or object IDs.
        tof, tof_bounds = tof_from_depth(depth, float(camera.get_intrinsics_matrix()[0,0]))
        fusion = None
        inference = {}
        if chair_test:
            fusion = fuse_chair(image,tof,tof_bounds,float(camera.get_intrinsics_matrix()[0,0]),chair_speed)
            raw = {'found':fusion['box'] is not None,'confidence':1. if fusion['box'] else 0.,
                   'box':fusion['box'] or [0,0,1,1],'description':'Known green chair colour fixture, not learned recognition'}
            detection = {'confidence':1.,'box':fusion['box']} if fusion['box'] else None
            latency = 0.
            inference = {'provider':'local-rgb-tof-fixture','model':None,'usage':None,'request_sent':False}
        else:
            detection, raw, latency = ground(image, job.get('goal','走到門口'), job.get('model'),
                bridge_url=job.get('bridge_url','http://127.0.0.1:19561/api/ground'),
                metadata=inference,run=dest.name,step=step)
        target_depth = target_distance(tof,tof_bounds,detection)
        corridor_depth = corridor_distance(tof)
        geometry=door_geometry(tof,detection)
        decision = nav.decide(fusion) if chair_test else nav.decide(detection, frame_id=step, target_depth_m=target_depth,
                              corridor_depth_m=corridor_depth, age_s=latency,
                              tof_cells=tof,
                              target_geometry=geometry,
                              cancelled=(dest/'cancel').exists())
        annotated = image.copy(); draw = ImageDraw.Draw(annotated)
        tb=tof_bounds
        draw.rectangle((tb[0]*640,tb[1]*480,tb[2]*640,tb[3]*480),outline='#4fbfff',width=2)
        if detection:
            b = detection['box']; draw.rectangle((b[0]*640,b[1]*480,b[2]*640,b[3]*480), outline='lime',width=3)
        draw.rectangle((0,0,640,27),fill='black')
        draw.text((8,8), f'{step:02d} {decision.action}  target={target_depth}m',fill='white')
        if chair_test:annotated=chair_overlay(image,fusion,tof_bounds,decision,nav.control_time,
                                             nav.events[0] if nav.events else None)
        annotated.save(dest/frame_name, quality=90)
        # Evaluation uses ground truth separately; it never feeds the visual controller.
        record = {'step': step, 'frame': frame_name, 'detection': raw, 'vlm_latency_s': round(latency,3),
                  'inference':inference,
                  'fusion':fusion,'control_time_s':nav.control_time if chair_test else None,
                  'image_mean':float(rgb.mean()),'image_std':float(rgb.std()),
                  'target_depth_m': target_depth, 'corridor_depth_m': corridor_depth,
                  'door_geometry':geometry,
                  'simulated_tof_m': tof, 'tof_image_bounds': tof_bounds,
                  'decision': decision.json(), 'navigation': nav.snapshot(), 'pose_before': pose.copy()}
        for _ in range(round(decision.duration_s*60)):
            if (dest/'cancel').exists(): outcome='cancelled'; break
            pose[2] += decision.vyaw/60
            pose[0] += decision.vx*math.cos(pose[2])/60
            pose[1] += decision.vx*math.sin(pose[2])/60
            place_robot()
            world.step(render=True)
            for ox,oy,sx,sy in obstacles:
                if intersects(pose,(ox,oy,sx,sy)) if chair_test else (abs(pose[0]-ox) < sx/2+.11 and abs(pose[1]-oy) < sy/2+.08):
                    collisions += 1
        record['pose_after'] = pose.copy()
        if outcome != 'cancelled':nav.completed(decision)
        records.append(record)
        save_json(dest/'trace.json', records)
        save_json(dest/'status.json', {'running': True, 'phase': decision.reason, 'steps': step+1,
                                      'frame': frame_name, 'decision': decision.json()})
        print('NAV', step, decision.action, round(latency,2), raw, flush=True)
        if outcome == 'cancelled': break
        if decision.action in ('arrived','needs_assistance','stop'):
            outcome = 'cancelled' if (dest/'cancel').exists() else decision.action
            break
    success = (outcome=='arrived' and has_door and .4 <= door_x-pose[0] <= 1.
               and abs(pose[1]-door_y) < .4 and collisions == 0)
    if chair_test:
        success=(outcome=='arrived' and pose[0]>1.6+.11 and pose[1]<-.24-.08 and collisions==0)
    expected_stop = scenario in ('absent','sealed') and outcome=='needs_assistance'
    scenario_passed = expected_stop and collisions==0 if scenario in ('absent','sealed') else success
    report = {'scenario': scenario, 'outcome': outcome, 'success': success,
              'scenario_passed': scenario_passed, 'steps': len(records),
              'collisions': collisions, 'final_pose': pose, 'elapsed_wall_s': time.monotonic()-started,
              'backend': 'Isaac Sim 5.1 RTX RGB + ideal 8x8 ToF, '+('local known-colour chair fusion' if chair_test else 'NVIDIA Inference Hub'),
              'provider':job.get('provider'),'vlm_model':job.get('model'),
              'motion_model': 'kinematic body proxy; not articulated Duck gait validation',
              'ground_truth_used_for_control': False, 'hardware_motor_commands': 0,
              'controller_version': 'active-recovery-v4-image-regions', 'navigation':nav.snapshot(),
              'graphics_api':job.get('graphics_api','d3d12'),
              'pose_estimator': 'integrated completed commands, no ground-truth corrections or SLAM',
              'real_tof_guard_enabled': False, 'controller_depth_input': '64 ideal ToF zones, 45 degree FOV',
              'goal': job.get('goal','走到門口')}
    if chair_test:
        report.update(controller_version='chair-fusion-v1',cloud_requests=0,
                      commanded_speed_mps=chair_speed,control_time_s=nav.control_time,
                      initial_fusion=records[0]['fusion'] if records else None,
                      avoidance_event=nav.events[0] if nav.events else None,
                      chair_fixture={'seat_height_m':.27,'footprint_m':[.5,.48]},
                      limitations=['known-colour segmentation, not general chair detection',
                                   'ideal co-located 8x8 ToF, no noise or real calibration',
                                   'kinematic body, no Duck gait or measured braking',
                                   'bounded right detour, not a general planner'])
    save_json(dest/'report.json', report)
    save_json(dest/'status.json', {'running': False, 'phase': outcome, 'steps': len(records),
                                  'frame': records[-1]['frame'] if records else None, 'report': report})
except Exception as exc:
    save_json(dest/'status.json', {'running': False, 'phase': 'error', 'error': str(exc), 'steps': len(records)})
    raise
finally:
    simulation_app.close()
