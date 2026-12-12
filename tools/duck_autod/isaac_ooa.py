"""OOA bridge on existing PhysX articulation, MotionCore and ONNX policies.

No robot sockets, SSH or hardware IO. World object positions are construction
and evaluation data only; OOA receives camera images, sampled ToF and IMU yaw.
"""
import json
import math
import time
from pathlib import Path
import sys
import hashlib
import uuid
from types import SimpleNamespace


def read_request(path):
    """A temporarily locked request is unread, never an executed request."""
    try:return json.loads(path.read_text(encoding='utf-8'))
    except PermissionError:return None


def validate(ns):
    import numpy as np
    import onnxruntime as ort
    from scipy.spatial.transform import Rotation
    from PIL import Image
    from isaacsim.core.api.objects import FixedCuboid
    from isaacsim.sensors.camera import Camera
    from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats
    from isaacsim.core.utils.viewports import set_camera_view
    world,robot,app=ns['world'],ns['robot'],ns['app']
    mission=ns.get('mission_fixture')
    imu_history=[]
    roll_drive_active=False
    pending_roll_target=None
    out,root=ns['a'].out,ns['ROOT']
    ids,runtime,controller=ns['ids'],ns['runtime'],ns['controller']
    sys.path.insert(0,str(root/'tools/radxa_media'))
    sys.path.insert(0,str(root/'tools/duck_navigation'))
    # move_spec intentionally reuses the voice server's validator. Resolve that
    # module before another prototype's server.py can claim the generic name.
    sys.path.insert(0,str(root/'tools/duck_web_voice'))
    from server import validate_action, normalize_action
    from motion_core import MotionCore
    from move_spec import validate_radxa_action
    from sensors import tof_from_depth
    from sim_full_service import SimFullService
    from forward_assist import ForwardAssist
    from sim_tof import environment_ray
    from omni.physx import get_physx_scene_query_interface
    state=SimpleNamespace(skill=None,skill_at=0.,raw={},move=[0.]*3,body_active=False,
        body=[0.]*3,head=[0.]*4,mouth=0.,enabled=True,rpc=[],sounds=[],wheee=False,
        clock=SimpleNamespace(now=0.),feed=SimpleNamespace(obstacle={}))
    sessions=dict(ns['sessions'])
    folder=root/'output/duck_autod/skills-v23'
    manifest=json.loads((folder/'policies.json').read_text())
    if 'stand' in ns.get('policy_overrides',{}):
        manifest['stand']=ns['policy_overrides']['stand'][1]
    for name in ('sitstand','ground_pick','roulade'):
        path=folder/(name+'.onnx')
        if name in ns.get('policy_overrides',{}):
            path,manifest[name]=ns['policy_overrides'][name]
        if hashlib.sha256(path.read_bytes()).hexdigest()!=manifest[name]['sha256']:raise RuntimeError('Policy hash mismatch')
        options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        sessions[name]=ort.InferenceSession(str(path),options,providers=['CPUExecutionProvider'])
    now=0.;physics_step=0;command=np.zeros(3);head=np.zeros(4);mouth=0.;latest=None;native_until=-1.
    heading=0.;previous_yaw=None
    cruise=None;voice_mode='awake'
    single_leg=None;next_side=0
    clip=None;clip_id=None;clip_recovery_end=-1.
    assist=ForwardAssist(lambda:now);assist.sensor='VL53L5CX'
    assist.configure('monitor',dict(enabled=False,cells=[]))
    query=get_physx_scene_query_interface();last_tof_step=-100;tof_latest=None
    frame_id=max([int(p.stem.split('-')[-1]) for p in out.glob('frame-*.jpg')]+[0])
    requests=json.loads((out/'capability-trace.json').read_text(encoding='utf-8')) if (out/'capability-trace.json').exists() else []
    run_id=uuid.uuid4().hex
    core=MotionCore(lambda:now)
    core.pad_report({'report':'attached','device':{'axes':[],'buttons':[]}})
    core.pad_ready=True
    core.lease_at=core.pad_at=0.
    core_status={}
    max_tilt=0.;recovery_until=0.;fixture_resets=0
    recording_enabled=False;movie=[]
    movie_dir=out/'movie'
    if ns['a'].ooa_record:movie_dir.mkdir(exist_ok=True)

    def save(name,data):
        path=out/name;tmp=path.with_suffix('.tmp')
        tmp.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2,
            default=lambda v:v.item() if isinstance(v,np.generic) else v.tolist()),encoding='utf-8')
        for attempt in range(100):
            try:tmp.replace(path);break
            except PermissionError:
                if attempt==99:raise
                time.sleep(.01) # Retry publication only, never the executed action.

    def sample():
        p,q=robot.get_world_pose();r=Rotation.from_quat(q[[1,2,3,0]])
        joints=robot.get_joint_positions()[ids]
        tilt=float(np.degrees(np.arccos(np.clip(r.as_matrix()[2,2],-1,1))))
        yaw=float(r.as_euler('xyz')[2])
        return p,q,r,joints,tilt,yaw

    def tick(seconds):
        nonlocal now,physics_step,command,head,mouth,max_tilt,core_status,heading,previous_yaw,recovery_until,last_tof_step
        nonlocal roll_drive_active,pending_roll_target
        for step in range(max(1,round(seconds*300))):
            if mission and step%6==0 and getattr(mission,'time_limit_reached',lambda:False)():
                core.cancel('patrol time limit');command[:]=0.;state.move=[0.]*3
                raise RuntimeError('patrol_time_limit')
            if (out/'cancel').exists():
                core.cancel('OOA cancellation');command[:]=0.;state.move=[0.]*3
                raise RuntimeError('cancelled')
            if physics_step%6==0:
                p,q,r,joints,tilt,yaw=sample();max_tilt=max(max_tilt,tilt)
                if mission:
                    mission.sample(now,p,r,joints,tilt,yaw,command)
                if previous_yaw is not None:heading+=math.atan2(math.sin(yaw-previous_yaw),math.cos(yaw-previous_yaw))
                previous_yaw=yaw;state.clock.now=now
                if physics_step-last_tof_step>=20:
                    sample_assist(p,r);last_tof_step=physics_step
                state.raw={'safety':{'fallen':tilt>60 or p[2]<.055}}
                net,twist,phase=SimFullService.policy_inputs(state,now)
                q15=np.insert(joints,9,mouth).tolist()
                core.lease_at=core.pad_at=now
                core.update_robot(dict(policy=phase if phase in ('sit','walk','stand') else 'stand',
                    safety=state.raw['safety'],joints=q15,head=head.tolist(),
                    odom={'yaw':yaw},move={'requested':command.tolist(),'applied':[float(v) for v in twist]}))
                overlay=core.overlay()
                if overlay:
                    head=np.array([overlay['head'][k] for k in ('neck_pitch','head_pitch','head_yaw','head_roll')])
                    mouth=overlay['mouth'];command=np.array([overlay['twist'][k] for k in ('vx','vy','vyaw')] if overlay['twist'] is not None else [0.]*3)
                else:command=np.zeros(3)
                if now<native_until:
                    command=np.array(state.move);head=np.array(state.head);mouth=state.mouth
                filtered=assist.filter(dict(zip(('vx','vy','vyaw'),map(float,command))),
                    allowed=state.enabled,head_forward=bool(np.max(np.abs(head))<.08))
                command=np.array([filtered[k] for k in ('vx','vy','vyaw')])
                state.move=command.tolist()
                net,twist,phase=SimFullService.policy_inputs(state,now)
                if cruise is not None:
                    net,twist,behaviour=cruise.update(now,p,q,r.as_matrix(),joints,
                        r.as_matrix().T@np.array([0.,0.,-1.]),tilt,command)
                    head=.15*np.array(behaviour['head'])+.85*head;mouth=behaviour['mouth']
                    state.body_active=behaviour['body_active'];state.body=behaviour['body']
                    command=np.array(twist);phase=net
                    if net in ('sitstand','ground_pick','roulade'):recovery_until=now+5.
                if mission and mission.down and clip is None:
                    net,twist,phase=mission.recovery_policy(now)
                    command[:]=0.;state.move=[0.]*3
                gyro=r.as_matrix().T@robot.get_angular_velocity()
                gravity=r.as_matrix().T@np.array([0.,0.,-1.])
                if mission and mission.active and getattr(mission,'duck1_roll_feedback',False):
                    # The HD1910/I2C runtime reads a ±500 dps IMU and takes a
                    # component-wise median of three samples at the control tick.
                    # Truth and the fall/roll verifier keep the raw physics pose.
                    lsb=math.radians(.0175)
                    limited=np.rint(np.clip(gyro,-math.radians(500),math.radians(500))/lsb)*lsb
                    imu_history.append(np.r_[limited,gravity])
                    del imu_history[:-3]
                    if len(imu_history)==3 and net in ('stand','roulade'):
                        filtered_imu=np.median(imu_history,axis=0)
                        gyro,gravity=filtered_imu[:3],filtered_imu[3:]
                    mission.roll_imu_gravity=gravity.tolist()
                elif imu_history:imu_history.clear()
                obs=runtime.observation(gyro,gravity,joints,robot.get_joint_velocities()[ids],twist)
                obs[51:55]=head
                if state.body_active:
                    z,pitch,roll=state.body;obs[57:60]=[z,roll,pitch]
                if net in ('ground_pick','roulade','kick_right'):obs[51:61]=0.
                tumbling=clip is not None and type(clip).__name__=='Tumble' and not clip.done
                if tumbling:
                    net='stand';obs[48:61]=0.
                session=sessions[net]
                action=session.run(None,{session.get_inputs()[0].name:obs[None]})[0][0]
                if tumbling:action=clip.step(obs,action,gravity[2])
                target=runtime.targets(action,net if net in ('walk','roulade') else 'stand')
                if clip is not None and not tumbling and not clip.done:
                    target=clip.step(joints,robot.get_joint_velocities()[ids],gyro,gravity)
                if single_leg is not None and single_leg.phase!='stand':
                    target=single_leg.tick(joints,robot.get_joint_velocities()[ids],gyro,gravity)
                if mission and mission.active:
                    if phase=='sit' and not mission.down:
                        target=mission.seated_targets(now,joints,target)
                    else:
                        mission.sit_origin=None
                if mission and mission.down and not mission.native_roll and clip is None:
                    target=mission.recovery_targets(now,target,joints)
                fit=ns.get('roll_drive_fit')
                clip_fit=clip is not None or (mission and mission.down and now<clip_recovery_end)
                use_fit=bool(fit and mission and mission.active and (clip_fit or (
                    getattr(mission,'duck1_roll_feedback',False) and net in ('roulade','stand'))))
                if use_fit!=roll_drive_active:
                    kp,kd=(fit['kp'],fit['kd']) if use_fit else (ns['a'].kp,ns['a'].kd)
                    controller.set_gains(kps=np.full(robot.num_dof,kp),kds=np.full(robot.num_dof,kd))
                    roll_drive_active=use_fit
                    if use_fit:mission.event('clip_drive_fit' if clip_fit else 'roll_drive_fit',kp=kp,kd=kd,delay_s=fit['delay_s'])
                if use_fit and state.enabled:
                    pending_roll_target=(physics_step+round(300*fit['delay_s']),target.copy())
                else:
                    pending_roll_target=None
                    if state.enabled:controller.apply_action(ns['ArticulationAction'](joint_positions=target,joint_indices=ids))
                if mission and state.enabled:mission.applied_policy(net)
                # Production board_voice_agent counts each output forwarded to
                # robotd. Count here only after applying the PhysX joint target.
                if core.plan:core.plan['outputs']+=1
                core_status=dict(sim_time=now,imu_yaw_rad=yaw,tilt_deg=tilt,
                    measured_head_rad=joints[5:9].tolist(),joint_finite=bool(np.isfinite(joints).all()),
                    command=list(command),policy=phase,mouth_command=mouth,body_height_m=float(p[2]),
                    mouth_physics_available=False,source='Isaac PhysX + saved ONNX + production MotionCore')
                if not (mission and mission.active) and state.enabled and now>max(1,recovery_until) and (tilt>60 or p[2]<.055):raise RuntimeError('PhysX robot fell; action aborted')
            if pending_roll_target is not None and physics_step>=pending_roll_target[0]:
                controller.apply_action(ns['ArticulationAction'](joint_positions=pending_roll_target[1],joint_indices=ids))
                pending_roll_target=None
            world.step(render=False);physics_step+=1;now=physics_step/300
            if recording_enabled and physics_step%30==0:record_frame()

    def sample_assist(p,r):
        nonlocal tof_latest
        origin=p+r.as_matrix()@np.array([.08,0,.15]);dist=[];statuses=[]
        for row in range(8):
            for col in range(8):
                direction=np.array([1.,(1-(col+.5)/4)*math.tan(math.radians(22.5)),
                    (1-(row+.5)/4)*math.tan(math.radians(22.5))*480/640])
                direction=r.as_matrix()@(direction/np.linalg.norm(direction))
                value,status,_=environment_ray(query,tuple(map(float,origin)),tuple(map(float,direction)))
                dist.append(round(value*1000) if value is not None else 0);statuses.append(status)
        tof_latest=dict(seq=physics_step,rows=8,cols=8,distance_mm=dist,status=statuses,
            nb_target_detected=[int(s==5) for s in statuses],source='PhysX ideal 8x8 rays; nominal camera crop')
        assist.head_command=head.tolist();assist.accept(tof_latest)

    def follow_observed_path(packet):
        nonlocal native_until
        if not mission.active or not state.enabled or state.skill or mission.down:
            raise ValueError('Path tracking requires a standing robot')
        def drive(vx,vy,w):
            nonlocal native_until
            state.move=[vx,vy,w]
            native_until=now+.02
            tick(.02)
        try:
            if packet['operation']=='mission_follow_approach_path':
                return ns['track_approach'](packet['route'],lambda:mission.last,drive,lambda:capture('current'),
                                            mission.event,target_xy=packet['target_xy'])
            return ns['track_carton'](packet['segment'],packet['goal_cm'],packet['heading_deg'],lambda:mission.last,
                          drive,lambda:capture('current'),mission.event)
        finally:
            state.move=[0.]*3
            native_until=-1.

    def measure_pad_yaw(stick):
        nonlocal native_until
        if not mission.active or mission.down or state.skill or not state.enabled or not -1<=stick<=1:
            raise ValueError('Invalid standing gamepad measurement')
        # Match padd::Mode::Head: zero twist and feed the full stick demand to
        # the policy observation. The ONNX and articulation determine the yaw.
        state.move=[0.]*3
        prior=state.head
        try:
            state.head=[0.,0.,-2.5*stick,0.]
            native_until=now+1.4
            tick(1.4)
            shot=capture('current')
            return dict(**shot,stick_x=stick,pad_yaw_command=state.head[2])
        finally:
            state.head=prior
            native_until=-1.

    def sweep_pad(sticks, capture_indices=None):
        nonlocal native_until
        if not mission.active or mission.down or state.skill or not state.enabled:
            raise ValueError('Panorama requires a standing active mission')
        if not 2<=len(sticks)<=32 or any(not -1<=s<=1 for s in sticks) or sticks[-1]!=0:
            raise ValueError('Invalid bounded head sweep')
        exposures=set(range(len(sticks)) if capture_indices is None else capture_indices)
        if not exposures or any(type(i) is not int or not 0<=i<len(sticks) for i in exposures):
            raise ValueError('Invalid sweep exposure indices')
        prior=state.head
        frames=[]
        try:
            state.move=[0.]*3
            previous=0.
            for index,stick in enumerate(sticks):
                for demand in np.linspace(previous,stick,6)[1:]:
                    state.head=[0.,0.,-2.5*float(demand),0.]
                    native_until=now+.10
                    tick(.08)
                if mission.down:raise RuntimeError('Robot fell during sweep')
                if index in exposures:
                    shot=capture('current')
                    frames.append(dict(**shot,stick_x=stick,measured_head_rad=sample()[3][5:9].tolist()))
                previous=stick
            return dict(ok=True,frames=frames)
        finally:
            state.head=prior
            native_until=-1.

    def follow_orbit(packet):
        from orbit_controller import follow
        nonlocal native_until
        if not mission.active or not state.enabled or state.skill or mission.down:
            raise ValueError('Orbit unavailable for current robot state')

        def drive(vx,vy,vyaw):
            nonlocal native_until
            state.move=[vx,vy,vyaw]
            native_until=now+.02
            tick(.02)

        def front():
            p,_,rotation,_,_,yaw=sample()
            sample_assist(p,rotation)
            # Same front corridor, floor exclusion and minimum ray count as
            # the waypoint controller. Only sensor ranges enter the decision.
            body=rotation.as_matrix()
            horizontal=Rotation.from_euler('z',-yaw).as_matrix()
            hits=[]
            for i,(mm,status) in enumerate(zip(tof_latest['distance_mm'],tof_latest['status'])):
                if status!=5:continue
                row,col=divmod(i,8)
                ray=np.array([1.,(1-(col+.5)/4)*math.tan(math.pi/8),(1-(row+.5)/4)*.75*math.tan(math.pi/8)])
                pt=horizontal@body@(np.array([.08,0.,.15])+ray*(.001*mm/np.linalg.norm(ray)))
                if pt[0]>0 and abs(pt[1])<.115:hits.append((pt[0],p[2]+pt[2]))
            raised=[float(x) for x,z in hits if z>.035]
            return dict(sensor_seq=tof_latest['seq'],valid_corridor_rays=len(hits),
                        nearest_raised_cm=100*min(raised) if raised else None,
                        clear=len(hits)>=2 and sum(x<.23 for x in raised)<2)
        try:
            return follow(packet['center_xy'],packet['radius_m'],lambda:mission.last,
                          drive,front,mission.event)
        finally:
            state.move=[0.]*3
            native_until=-1.

    def box(name,pos,size,color):
        return world.scene.add(FixedCuboid('/World/'+name,name=name,position=np.array(pos),
            scale=np.array(size),size=1.,color=np.array(color)))
    if mission:mission.build_scene(box)
    for name,p,s in [('North',(0,2.1,.6),(4.2,.06,1.2)),('South',(0,-2.1,.6),(4.2,.06,1.2)),
                     ('East',(2.1,0,.6),(.06,4.2,1.2)),('West',(-2.1,0,.6),(.06,4.2,1.2))]:
        box(name,p,s,(.65,.7,.72))
    scenario=ns['a'].ooa_scene
    guard_panel=box('OOAGuardProbe',(0,0,-10),(.02,.6,.5),(.7,.2,.2))
    chair_angle=math.radians(-60 if scenario=='right' else 0)
    cx,cy=1.1*math.cos(chair_angle),1.1*math.sin(chair_angle)
    chair_parts=[]
    for name,offset,size,color in [
        ('ChairSeat',(0,0,.27),(.38,.36,.065),(.42,.22,.08)),
        ('ChairBack',(.16,0,.43),(.055,.36,.30),(.42,.22,.08)),
        *[('ChairLeg'+str(i+1)+str(j+1),(i*.145,j*.135,.12),(.045,.045,.24),(.3,.15,.06))
          for i in (-1,1) for j in (-1,1)]]:
        position=np.array([cx+offset[0],cy+offset[1],offset[2] if scenario!='absent' else offset[2]-10])
        chair_parts.append((box(name,position,size,color),offset))
    # Task execution pauses physics while awaiting LLM. Render every requested
    # exposure, rather than reusing the last 30Hz sample at an unchanged time.
    camera=Camera('/World/OOACamera',frequency=-1,resolution=(640,480))
    observer=Camera('/World/OOAObserver',name='ooa_observer',frequency=-1,resolution=(960,540))
    world.get_physics_context().set_enable_scene_query_support(True)
    world.reset();camera.initialize();camera.set_focal_length(2.5);camera.set_horizontal_aperture(2.071)
    camera.set_clipping_range(.02,10.);camera.add_distance_to_image_plane_to_frame()
    if mission:
        import omni.replicator.core as rep
        eye_rgb=rep.AnnotatorRegistry.get_annotator('rgb')
        eye_rgb.attach([camera.get_render_product_path()])
    observer.initialize();observer.set_focal_length(16.);observer.set_horizontal_aperture(36.)
    observer.set_clipping_range(.01,20.)
    robot.set_joint_positions(runtime.home,joint_indices=ids)
    robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
    controller.set_gains(kps=np.full(robot.num_dof,ns['a'].kp),kds=np.full(robot.num_dof,ns['a'].kd))
    initial_position,initial_orientation=robot.get_world_pose()
    initial_position=initial_position.copy();initial_orientation=initial_orientation.copy()
    tick(3.)
    start_yaw=sample()[-1]
    # An isolated field-replay episode may supply its measured head-camera mount.
    # Both image and ray origins must use the same transform.
    rig_path=out.with_name(out.name+'.camera.json')
    rig=json.loads(rig_path.read_text(encoding='utf8')) if rig_path.is_file() else {}
    eye_offset=np.array(rig.get('origin_m',[.08,0.,.15]))
    mount=Rotation.from_euler('xyz',rig.get('rpy_deg',[0.,0.,0.]),degrees=True)

    def update_camera_poses():
        p,q,r,joints,tilt,yaw=sample()
        head_delta=joints[5:9]-runtime.home[5:9]
        camera_euler=np.array([float(head_delta[3]),-float(head_delta[0]+head_delta[1]),yaw+float(head_delta[2])])
        rotation=Rotation.from_euler('xyz',camera_euler).as_matrix()
        if rig:
            rotation=rotation@mount.as_matrix()
            camera_euler=Rotation.from_matrix(rotation).as_euler('xyz')
        camera.set_world_pose(position=p+r.as_matrix()@eye_offset,
            orientation=euler_angles_to_quats(camera_euler))
        set_camera_view(eye=p+np.array([-1.2,1.1,.95]),target=p+np.array([.20,-.20,.10]),camera_prim_path='/World/OOAObserver')
        return head_delta,rotation

    if mission:
        mission.pose_head_camera=update_camera_poses
        mission.head_rgb=eye_rgb

    def record_frame():
        update_camera_poses()
        for _ in range(2):world.render() # Rendering only; no app.update / physics step.
        index=len(movie)
        for name,cam,shape in [('ego',camera,(480,640)),('third',observer,(540,960))]:
            pixels=np.asarray(cam.get_rgba())
            if pixels.ndim!=3 or pixels.shape[:2]!=shape:raise RuntimeError('Recording camera unavailable')
            Image.fromarray(pixels[:,:,:3].astype(np.uint8)).save(movie_dir/f'{name}-{index:05d}.jpg',quality=90)
        p,q,r,joints,tilt,yaw=sample()
        movie.append(dict(index=index,sim_time=now,position=p.tolist(),orientation=q.tolist(),
            joints=joints.tolist(),yaw_rad=yaw,tilt_deg=tilt,command=command.tolist(),policy=core_status.get('policy')))

    def capture(view='front'):
        nonlocal frame_id,latest
        if view=='around':
            from camera_inspection import combine_views
            photos=[]
            for side in ('left','front','right'):
                item=capture(side)
                if not item.get('ok'):return item
                photos.append((side,(out/item['image_path']).read_bytes()))
            frame_id+=1;path=f'frame-{frame_id:04d}.jpg';(out/path).write_bytes(combine_views(photos))
            latest=None
            return dict(ok=True,state='captured',frame_id=frame_id,image_path=path,
                source='Isaac RTX LEFT/FRONT/RIGHT composite',head_forward_verified=False)
        pose_id=None
        if view!='current':
            import uuid
            pose_id=uuid.uuid4().hex
            receipt=core.camera_pose('center' if view=='front' else view,core.context(),pose_id)
            if not receipt.get('ok'):return receipt
            for _ in range(150):
                tick(.02)
                status=core.camera_pose_status()
                if status and status['settled']:break
            else:
                core.release_camera(pose_id)
                return dict(ok=False,state='not_observed',error='Head camera hold did not settle')
        timing=mission and mission.active and getattr(mission,'startup_open',False)
        if timing:mission.startup_stamp('capture_started',view=view)
        p,q,r,joints,tilt,yaw=sample()
        head_delta,camera_rotation=update_camera_poses()
        rgba=depth=None
        for attempt in range(30):
            # World.render already pumps Kit with playSimulations=False.
            # A subsequent app.update would advance uncontrolled physics.
            world.render()
            rgba=np.array(camera.get_rgba(),copy=True)
            depth=camera.get_current_frame().get('distance_to_image_plane')
            if (attempt>=3 and rgba.ndim==3 and rgba.shape[:2]==(480,640)
                and rgba[:,:,:3].mean()>3 and depth is not None):break
        if rgba.ndim!=3 or depth is None:raise RuntimeError('RTX frame/depth unavailable')
        if mission and mission.active and mission.door.enabled:
            # The legacy Camera callback can retain the preceding physics tick's
            # image across an episode reset. Read the render product synchronously
            # after placing the eye, while holding the physics clock stationary.
            for _ in range(2):
                rep.orchestrator.step(rt_subframes=3,delta_time=0.,pause_timeline=False)
            rgba=np.array(eye_rgb.get_data(),copy=True)
            if rgba.shape[:2]!=(480,640) or rgba.ndim!=3:raise RuntimeError('Missing synchronized ego RGB')
        if timing:mission.startup_stamp('rgb_rendered')
        frame_id+=1
        path=f'frame-{frame_id:04d}.jpg';Image.fromarray(rgba[:,:,:3].astype(np.uint8)).save(out/path,quality=88)
        third_path=f'third-{frame_id:04d}.jpg'
        third_pixels=np.asarray(observer.get_rgba())
        if third_pixels.shape[:2]!=(540,960):raise RuntimeError('Observer RTX frame unavailable')
        Image.fromarray(third_pixels[:,:,:3].astype(np.uint8)).save(out/third_path,quality=90)
        focal=640/(2*math.tan(math.radians(22.5)))
        cells,bounds=tof_from_depth(np.asarray(depth),focal)
        latest=dict(frame_id=frame_id,cells=cells,bounds=bounds,pose_yaw=yaw,
            body_rotation=r.as_matrix().tolist(),camera_rotation=camera_rotation.tolist())
        save(f'depth-{frame_id:04d}.json',latest)
        if pose_id:core.release_camera(pose_id)
        calibrated={}
        if mission and mission.active:
            # Co-mounted ideal 8x8 ToF. Ray lengths come from physics, independently
            # of RGB colours and of the RTX depth image. No ray identity is exported.
            base=Rotation.from_euler('z',-yaw).as_matrix()
            origin=r.as_matrix()@eye_offset
            if mission.scenario.startswith('watch_warehouse_fig8_pair_'):
                # Evaluator-only projected mesh extents; keep identities outside the agent receipt.
                fixture=mission.door
                boxes={}
                for pack,hull in fixture.warehouse.pack_hulls.items():
                    world_xyz=hull.copy()
                    world_xyz[:,:2]=hull[:,:2]@fixture.axes.T+fixture.origin
                    rays_cam=(world_xyz-(p+origin))@camera_rotation
                    rays_cam=rays_cam[rays_cam[:,0]>.02]
                    if not len(rays_cam):continue
                    uv=.5-rays_cam[:,1:]/rays_cam[:,:1]/(2*math.tan(math.pi/8)*np.array([1.,.75]))
                    lo=np.maximum(0,uv.min(0));hi=np.minimum(1,uv.max(0))
                    if (hi>lo).all():boxes[pack]=[*lo,*hi]
                with (mission.folder/'visual-truth.jsonl').open('a') as truth:
                    truth.write(json.dumps(dict(frame_id=frame_id,boxes=boxes))+'\n')
            rays=[]
            for row in range(8):
                for col in range(8):
                    ray=np.array([1.,(1-(col+.5)/4)*math.tan(math.pi/8),
                                      (1-(row+.5)/4)*.75*math.tan(math.pi/8)])
                    u=camera_rotation@(ray/np.linalg.norm(ray))
                    dist,status,_=environment_ray(query,tuple(map(float,p+origin)),tuple(map(float,u)))
                    rays.append(round(dist*1000) if status==5 else None)
            rays=mission.door.changes.noisy(rays,frame_id)
            calibrated=dict(capture_pose=dict(ok=True,**mission.last),tof_mm=rays,tof_uncertain=mission.door.changes.active,origin=(base@origin).tolist(),
                            rotation=(base@camera_rotation).tolist(),tof_frame_id=frame_id)
        if timing:mission.startup_stamp('sensor_ready',rgb_id=frame_id,tof_id=calibrated.get('tof_frame_id'),valid=sum(v is not None for v in calibrated.get('tof_mm',[])),view=view,episode=mission.folder.name)
        return dict(ok=True,state='captured',frame_id=frame_id,image_path=path,third_image_path=third_path,
            **calibrated,
            imu_yaw_rad=yaw,rendering_frame=str(camera.get_current_frame().get('rendering_frame',0)),
            source='Isaac RTX camera',calibration='ideal co-located RGB/ToF',
            head_forward_verified=bool(view=='front' or (view=='current' and np.max(np.abs(head_delta))<.08)))

    def run_native(skill):
        nonlocal recovery_until
        state.clock.now=now
        reply=SimFullService.call(state,'robot.do',dict(skill=skill))['result']
        if not reply.get('accepted'):return dict(ok=False,state='rejected',error=reply.get('reason','Native skill rejected'))
        native=state.skill;baseline_height=float(sample()[0][2]);recovery_until=now+12.
        if native=='sit' and mission and mission.active:
            quiet=0.
            for _ in range(50):
                tick(.1)
                p=mission.last
                seated=(not mission.down and p['height']<baseline_height-.02 and p['tilt']<20
                        and p['speed_mps']<.015 and p['angular_speed_dps']<8)
                quiet=quiet+.1 if seated else 0.
                if quiet>=.6 or mission.down:break
        elif native=='rise' and mission and mission.active and getattr(mission,'patrol_rests',False):
            # Hand over to the existing standing network at normal standing height,
            # while the trunk is still upright. The two networks keep their weights.
            for _ in range(50):
                tick(.02)
                pose=mission.last
                if pose['height']>=.100 and pose['tilt']<9 and not pose['down']:
                    state.skill=None
                    mission.event('rest_stand_handoff',height_m=pose['height'],tilt_deg=pose['tilt'])
                    break
                if pose['down']:break
        else:
            if native=='kick_right':
                before=sample()[3].copy()
                peak=0.
                for _ in range(25):
                    tick(.02)
                    peak=max(peak,float(np.max(np.abs(sample()[3]-before))))
                if peak<.05:return dict(ok=False,error='Right kick joint excursion unconfirmed')
            else:tick({'rise':1.,'sit':5.,'ground_pick':2.8,'roulade':1.}[native])
        patrol_rise=native=='rise' and mission and mission.active and getattr(mission,'patrol_rests',False)
        if native!='sit':
            deadline=now+10.;stable=0.
            while now<deadline and stable<1.:
                if native=='rise' and mission and mission.active and mission.down:break
                tick(.02)
                if patrol_rise:
                    pose=mission.last
                    ready=(pose['height']>.09 and pose['tilt']<12 and pose['speed_mps']<.025
                           and pose['angular_speed_dps']<12 and not pose['down'])
                else:
                    ready=sample()[4]<25 and sample()[0][2]>.075
                stable=stable+.02 if ready else 0.
        if now<core.skill_until:tick(core.skill_until-now+.02)
        posture=sample()[4]<25 and (sample()[0][2]<baseline_height-.015 if native=='sit' else sample()[0][2]>.075)
        if patrol_rise:posture=posture and stable>=1.
        return dict(ok=bool(posture),state='policy_rehearsed',native_skill=skill,validation_level='physics',**core_status)

    def execute(binding,args):
        nonlocal latest,head,mouth,recovery_until,native_until,cruise,voice_mode
        kind=binding['kind']
        if kind=='tool' and binding['tool']=='duck_camera':return capture(args.get('view','current'))
        if kind=='tool' and binding['tool']=='duck_sleep':
            core.cancel('OOA voice sleep');state.move=[0.]*3;voice_mode='standby';tick(.1)
            return dict(ok=True,state='standby',validation_level='command_contract',physical_audio_verified=False)
        if kind=='tool' and binding['tool']=='duck_obstacle':
            assist.configure(args['mode'],assist.mask)
            current=sample();sample_assist(current[0],current[2])
            return dict(ok=True,state='configured',obstacle=assist.status(),validation_level='functional_control',
                source='Existing ForwardAssist + 15Hz PhysX rays + 50Hz command filter')
        if kind=='tool' and binding['tool']=='duck_autod':
            if args['mode']=='stop':
                core.cancel('OOA cruise stop');state.move=[0.]*3;tick(.1)
                return dict(ok=True,state='stopped')
            from isaac_ooa_autod import Cruise
            if sample()[4]>25 or sample()[0][2]<.075:
                return dict(ok=False,state='not_observed',error='Cruise requires a measured upright fixture')
            core.cancel('OOA delegates to existing FullAutod');latest=None
            cruise=adapter=Cruise(root,out/('cruise-'+str(len(requests))),world,120)
            try:
                deadline=now+123.
                while now<deadline and not adapter.service.clock.done:tick(.02)
                summary=adapter.service.controller.last if adapter.service.controller else {}
                reason=summary.get('result','session_timeout')
                return dict(ok=reason in ('session_complete','showcase_complete') and not summary.get('cleanup_errors'),
                    state=reason,validation_level='physics',elapsed_s=summary.get('elapsed_s'),
                    completed_skills=summary.get('completed_skills',[]),
                    phases=sorted({s['phase'] for s in adapter.samples if 'phase' in s}),
                    source='existing SimFullService → FullAutod → upstream brain + PhysX sensor/obstacle core')
            finally:
                cruise=None;state.move=[0.]*3;state.body_active=False
                adapter.close()
        if kind=='depth':
            if tof_latest is None:return dict(ok=False,error='No current ToF frame')
            return dict(ok=True,**tof_latest,age_s=0. if physics_step-last_tof_step<=20 else (physics_step-last_tof_step)/300)
        if kind=='target_range':
            if latest is None or latest['frame_id']!=args['frame_id']:return dict(ok=False,error='Stale frame')
            from ooa_geometry import target_ranges
            values=target_ranges(latest['cells'],latest['bounds'],args['box'],latest['body_rotation'],latest['camera_rotation'])
            if not values:return dict(ok=False,state='insufficient_roi_samples',error='No aligned 8x8 cells in ROI; remain stopped and use a whole visible target box')
            return dict(ok=True,frame_id=latest['frame_id'],distance_mm=round(min(values)*1000),
                calibrated=True,source='Isaac 8x8 depth / current image ROI',valid_cells=len(values),
                reference='horizontal clearance from body-front point at +11cm to observed target points')
        if kind in ('native','native_pose','velocity_pulse'):
            from mobile_remote import validate as validate_native
            method='robot.move' if kind=='velocity_pulse' else binding['method']
            params={k:args[k] for k in ('vx','vy','vyaw')} if kind=='velocity_pulse' else args
            if kind!='native_pose':validate_native(dict(method=method,params=params))
            else:
                if set(params)!={'z','roll','pitch','active'} or type(params['active']) is not bool:
                    raise ValueError('Invalid gamepad pose')
                if not (-.025<=params['z']<=.010 and abs(params['roll'])<=.26 and abs(params['pitch'])<=.26):
                    raise ValueError('Outside saved robotd trained pose range')
            before=heading;position=sample()[0].copy()
            if method in ('robot.health',):return dict(ok=True,**core_status)
            if method in ('robot.init','robot.relax','robot.enable'):
                state.enabled=method!='robot.relax' and params.get('on',True)
                controller.set_gains(kps=np.full(robot.num_dof,ns['a'].kp if state.enabled else 0.),
                    kds=np.full(robot.num_dof,ns['a'].kd if state.enabled else 0.))
                state.move=[0.]*3;recovery_until=now+5.;tick(4. if state.enabled else .2)
                return dict(ok=not state.enabled or (sample()[4]<25 and sample()[0][2]>.075),
                    state='enabled' if state.enabled else 'relaxed',**core_status)
            if method=='robot.do':
                skill=params['skill']
                if skill=='kick_right' and skill not in sessions:
                    path=root/'output/duck1_pick_mouth_repair_20261203/models/kick_right.onnx'
                    if hashlib.sha256(path.read_bytes()).hexdigest()!='31ce29f29a76ebb933646406a5e6e5a55b151d518e9a50c635339467fd68f5f2':
                        raise ValueError('Duck1 right kick policy digest does not match')
                    opts=ort.SessionOptions();opts.intra_op_num_threads=1;opts.inter_op_num_threads=1
                    sessions[skill]=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
                if skill not in ('sit_toggle','ground_pick','roulade','kick_right'):
                    return dict(ok=False,state='backend_unavailable',error='Saved kick policy unavailable; no substitute action')
                # Gamepad native toggle has no voice sit backoff workflow.
                return run_native(skill)
            if method=='robot.sound':return dict(ok=True,state='audio_command_recorded',validation_level='command_contract',
                acoustic_verified=False,tag=params['tag'])
            SimFullService.call(state,method,params)
            native_until=now+args.get('duration_s',.45)
            tick(args.get('duration_s',.45));state.move=[0.]*3;native_until=now+.6;tick(.6);native_until=-1.
            if kind=='native_pose':state.body_active=False;state.body=[0.]*3;tick(.6)
            latest=None
            return dict(ok=True,state='simulated',validation_level='command_contract' if method=='robot.mouth' else 'physics',
                settled_heading_delta_deg=math.degrees(heading-before),
                displacement_m=float(np.linalg.norm(sample()[0][:2]-position[:2])),**core_status)
        if kind=='action':
            action=validate_radxa_action(args)
            if mission and mission.active and action['action'] in ('sit','stand'):
                want_sit=action['action']=='sit'
                if (state.skill=='sit')==want_sit:
                    return dict(ok=True,state='already',**core_status)
                return run_native('sit_toggle')
            if action['action'] in ('sound','sing'):
                # Exercise the existing audio assets without opening any speaker.
                import wave
                from camera_sound import sound
                from server import SONGS
                name=action.get('sound','chirp') if action['action']=='sound' else SONGS.get(action.get('song','wistful'))
                if not name:return dict(ok=False,state='backend_unavailable',error='Generated melody renderer not attached to Isaac')
                pcm=sound(name);audio=out/('audio-'+str(len(requests))+'.wav')
                with wave.open(str(audio),'wb') as f:f.setnchannels(1);f.setsampwidth(2);f.setframerate(24000);f.writeframes(pcm)
                return dict(ok=True,state='rendered_offline',validation_level='audio_asset',frames=len(pcm)//2,
                    acoustic_verified=False,audio_path=audio.name)
            if action['action']=='status':return dict(ok=True,**core_status)
            before=heading
            context=core.context();receipt=core.action(action,context)
            if not receipt.get('ok'):return receipt
            if receipt.get('state')=='already':return {**receipt,**core_status}
            if action['action']=='stop':return dict(ok=True,state='stopped',**core_status)
            if 'native_skill' in receipt:
                return run_native(receipt['native_skill'])
            sequence=receipt.get('sit_sequence')
            deadline=now+65
            while core.plan and now<deadline:tick(.02)
            if core.plan:core.cancel('simulation timeout');return dict(ok=False,state='not_observed')
            result=dict(core.last_result)
            # Existing board finish_sit_sequence also requests native sit_toggle
            # only after its bounded backwards move completed successfully.
            if sequence and result.get('ok'):
                core.sit_sequence_id=None;core.skill_until=now+4.5
                native_result=run_native('sit_toggle')
                result.update(ok=bool(native_result['ok']),state='seated' if native_result['ok'] else 'not_observed',
                    native_result=native_result)
            else:tick(.6)
            latest=None
            return {**result,'settled_heading_delta_deg':math.degrees(heading-before),
                'validation_level':'command_contract' if action['action']=='mouth' else 'physics',
                'imu_yaw_rad':sample()[-1],'source':'Isaac PhysX / production MotionCore',**core_status}
        return dict(ok=False,state='backend_unavailable',error='Registered but not implemented/validated in Isaac backend')

    def reset_fixture(warmup=5.):
        """Test-runner operation; deliberately absent from the agent catalog."""
        nonlocal clip_recovery_end,clip,clip_id
        clip_recovery_end=-1.
        if clip:clip.close();clip=clip_id=None
        nonlocal head,mouth,command,latest,native_until,heading,previous_yaw,fixture_resets,recovery_until,now,physics_step,core,controller,last_tof_step,tof_latest
        nonlocal pending_roll_target,roll_drive_active
        if cruise is not None:raise RuntimeError('Cannot reset an active cruise')
        imu_history.clear()
        pending_roll_target=None
        roll_drive_active=False
        # A teleport leaves PhysX contact warm starts and control-phase history.
        # Rebuild an independent episode exactly as the reference validator does.
        world.reset();controller=robot.get_articulation_controller();now=0.;physics_step=0
        assist.configure('monitor',assist.mask);last_tof_step=-100;tof_latest=None
        core=MotionCore(lambda:now)
        core.pad_report({'report':'attached','device':{'axes':[],'buttons':[]}});core.pad_ready=True
        core.lease_at=core.pad_at=0.
        state.skill=None;state.skill_at=now;state.body_active=False;state.body=[0.]*3
        state.move=[0.]*3;state.head=[0.]*4;state.mouth=0.;state.enabled=True
        head=np.zeros(4);mouth=0.;command=np.zeros(3);native_until=-1.;latest=None
        robot.set_world_pose(initial_position,initial_orientation)
        robot.set_linear_velocity(np.zeros(3));robot.set_angular_velocity(np.zeros(3))
        robot.set_joint_positions(runtime.home,joint_indices=ids);robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
        runtime.last_action=np.zeros(14,np.float32);runtime.previous_target=None
        controller.set_gains(kps=np.full(robot.num_dof,ns['a'].kp),kds=np.full(robot.num_dof,ns['a'].kd))
        controller.apply_action(ns['ArticulationAction'](joint_positions=runtime.home,joint_indices=ids))
        heading=0.;previous_yaw=None;recovery_until=now+4.;fixture_resets+=1
        if warmup:tick(warmup)
        return dict(ok=sample()[4]<25 and sample()[0][2]>.075,state='fixture_reset',fixture_resets=fixture_resets,
                    agent_callable=False,**core_status)

    def probe_native(skill,backoff=None,warmup=5.):
        """Run the existing reference validator to diagnose an adapter mismatch."""
        if skill not in ('pick','roll','sit'):raise ValueError('Unknown reference probe')
        reset_fixture(warmup)
        from isaac_skills import validate as original_validate
        suffix='' if backoff is None and warmup==5. else '-'+str(backoff)+'-warm'+str(warmup)
        args=SimpleNamespace(**vars(ns['a']));args.out=out/('reference-'+skill+suffix);args.out.mkdir(exist_ok=True)
        args.skill_case=skill;args.seconds=22.;args.sit_backoff=skill=='sit' if backoff is None else bool(backoff)
        probe=dict(ns);probe['a']=args;probe['controller']=controller
        report=original_validate(probe)
        return dict(ok=bool(report['pass']),report=report,source='unmodified isaac_skills.validate',agent_callable=False)

    def probe_guard():
        reset_fixture();p=sample()[0].copy();assist.configure('assist',assist.mask)
        try:
            guard_panel.set_world_pose(position=np.array([p[0]+.19,p[1],.25]))
            tick(.4);before=sample()[0].copy()
            result=execute(dict(kind='velocity_pulse'),dict(vx=.2,vy=0.,vyaw=0.,duration_s=.3))
            moved=float(np.linalg.norm(sample()[0][:2]-before[:2]));guard=assist.status()
            return dict(ok=moved<.005 and guard['interventions']>0,state='guard_probe',
                displacement_m=moved,guard=guard,command_result=result,agent_callable=False)
        finally:
            guard_panel.set_world_pose(position=np.array([0.,0.,-10.]))
            assist.configure('monitor',assist.mask);tick(.2)

    available=['system.status','motion.move','motion.stop','motion.look','motion.nod','motion.shake','motion.tilt','motion.mouth',
               'motion.sit','motion.stand','motion.pick','motion.roulade','vision.observe','depth.read','depth.target_range']
    available+=['native.'+k for k in ('move','head','mouth','sound','stop','do','health','enable','init','relax')]
    available+=['motion.velocity_pulse','audio.sound','audio.sing']
    available+=['voice.sleep','obstacle.set_mode','navigation.cruise']
    available+=['native.pose']
    def publish_ready():
        save('bridge-status.json',dict(ready=True,engine=ns.get('engine','Isaac Sim 5.1 / PhysX'),capabilities=available,
            scene=scenario,scenes=['front','right','absent'],run_id=run_id,robot_commands_sent=0,hardware_enabled=False,
            limitations=['Saved 14 joint reference model; mouth physical joint unavailable',
                         'Approximate PD actuators','Ideal RGB/ToF alignment; no hardware validation']))

    def configure_scene(value):
        nonlocal scenario,cx,cy,max_tilt,start_yaw,recording_enabled
        if value not in ('front','right','absent'):raise ValueError('Unknown simulation scene')
        recording_enabled=False
        reset=reset_fixture()
        if not reset['ok']:raise RuntimeError('Scene reset failed to settle upright')
        scenario=value
        angle=math.radians(-60 if scenario=='right' else 0)
        cx,cy=1.1*math.cos(angle),1.1*math.sin(angle)
        for part,offset in chair_parts:
            part.set_world_pose(position=np.array([cx+offset[0],cy+offset[1],offset[2] if scenario!='absent' else offset[2]-10]))
        max_tilt=sample()[4];start_yaw=sample()[-1]
        tick(.08)
        preview=capture('front')
        movie.clear()
        recording_enabled=ns['a'].ooa_record
        if recording_enabled:record_frame()
        publish_ready()
        return dict(ok=True,scene=scenario,fixture_reset=reset,preview=preview,
                    image_path=preview.pop('image_path'),third_image_path=preview.pop('third_image_path'),agent_callable=False)
    source_paths=[root/'tools/duck_autod'/n for n in ('isaac_ooa.py','isaac_ooa_autod.py','isaac_validate.py','sim_full_service.py')]
    source_paths += [root/'tools/radxa_media'/n for n in ('ooa_capabilities.py','ooa_geometry.py','motion_core.py','move_spec.py','forward_assist.py')]
    save('run-'+run_id+'.json',dict(run_id=run_id,started_at=time.time(),scene=scenario,
        robot_profile=ns.get('profile_snapshot'),runtime_contract=runtime.evidence(),
        model_sha256=hashlib.sha256(ns['MODEL'].read_bytes()).hexdigest(),policies=manifest,
        roll_drive_fit=ns.get('roll_drive_fit'),
        source_hashes={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths},
        timing='Integer 300Hz physics / 50Hz policy; no idle physics; World.render only',hardware_enabled=False))
    if mission:mission.prepare(reset_fixture)
    publish_ready()
    ns['status']('ooa_ready',scene=scenario,capabilities=available)
    idle_scene=getattr(mission,'idle_scene',None)
    seen=json.loads((out/'request.json').read_text(encoding='utf-8'))['id'] if (out/'request.json').exists() else None
    try:
        while not (out/'shutdown').exists():
            path=out/'request.json'
            if not path.exists():
                if idle_scene:idle_scene(sample,save)
                time.sleep(.03);continue
            packet=read_request(path)
            if packet is None:
                # A Windows atomic rename can temporarily lock the request.
                # Wait before consuming its ID; never replay a consumed action.
                time.sleep(.01);continue
            if packet['id']==seen:
                if idle_scene:idle_scene(sample,save)
                time.sleep(.03);continue
            seen=packet['id']
            try:
                recording_start=max(0,len(movie)-1)
                if mission and packet.get('run_id',run_id)!=run_id:raise RuntimeError('Simulation run changed')
                if (out/'cancel').exists():(out/'cancel').unlink()
                if mission and mission.active and getattr(mission,'time_limit_reached',lambda:False)():
                    core.cancel('patrol time limit');state.move=[0.]*3
                if mission and mission.active and getattr(mission,'patrol_expired',False) and packet.get('operation')!='mission_end' and not (packet.get('operation')=='mission_hold' and packet.get('settling_after_stop')):
                    raise RuntimeError('patrol_time_limit')
                if mission and packet.get('operation')=='mission_policy_clip':
                    from isaac_parity_policies import Soma,Tumble
                    operation=packet['action'];key=packet['session']
                    if operation=='start':
                        if not mission.active or mission.down or clip or state.skill or not state.enabled:raise ValueError('Robot is not standing idle')
                        if packet['mode'] not in ('soma_step','soma_bow','tumble'):raise ValueError('Unknown clip')
                        clip=Tumble(root) if packet['mode']=='tumble' else Soma(root,packet['mode'])
                        clip_id=key
                    if clip is None or key!=clip_id:raise ValueError('Incorrect clip session')
                    if operation=='close':
                        if mission.down:clip_recovery_end=now+9.
                        clip.close();clip=clip_id=None
                        result=dict(ok=True)
                    elif operation in ('start','poll'):
                        try:
                            tick(.12)
                            result=dict(ok=True,**clip.evidence(),pose=mission.last)
                        except BaseException:
                            clip.close();clip=clip_id=None
                            raise
                    else:raise ValueError('Unknown clip operation')
                elif mission and packet.get('operation')=='mission_shared_mode':
                    if not mission.active:raise ValueError('No active mission')
                    name,op=packet['mode'],packet['action']
                    if name=='single_leg':
                        if op=='start':
                            if single_leg is not None:raise ValueError('Single leg already active')
                            from isaac_single_leg import Catch
                            single_leg=Catch(root,next_side,sample()[3]);next_side=1-next_side
                        elif op=='lower' and single_leg:single_leg.lower()
                        elif op=='close' and single_leg:
                            single_leg.close();single_leg=None
                        elif op!='poll' or single_leg is None:raise ValueError('Single leg inactive')
                    elif name=='cruise':
                        if op=='start':
                            if cruise is not None:raise ValueError('Cruise already active')
                            from isaac_ooa_autod import Cruise
                            cruise=Cruise(root,mission.folder/'cruise'/packet['session'],world,120)
                        elif op=='close' and cruise is not None:
                            adapter,cruise=cruise,None
                            try:adapter.close()
                            finally:state.move=[0.]*3;state.body_active=False;head[:]=0.;command[:]=0.
                        elif op!='poll' or cruise is None:raise ValueError('Cruise inactive')
                    elif name=='laser':
                        from pxr import Gf,UsdGeom,UsdShade,Sdf
                        stage=world.stage
                        path='/World/SharedTaskLaserSpot'
                        if op=='start':
                            p,_,r,_,_,_=sample()
                            xy=p[:2]+(r.as_matrix()@np.array([.50,.045,0.]))[:2]
                            spot=UsdGeom.Sphere.Define(stage,path)
                            spot.CreateRadiusAttr(.012)
                            spot.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]),float(xy[1]),.012))
                            mat=UsdShade.Material.Define(stage,path+'/Looks')
                            shader=UsdShade.Shader.Define(stage,path+'/Looks/Red')
                            shader.CreateIdAttr('UsdPreviewSurface')
                            for attr in ('diffuseColor','emissiveColor'):
                                shader.CreateInput(attr,Sdf.ValueTypeNames.Color3f).Set((1.,0.,0.))
                            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
                            UsdShade.MaterialBindingAPI.Apply(spot.GetPrim()).Bind(mat)
                        elif op=='close':stage.RemovePrim(path)
                        else:raise ValueError('Unknown laser fixture operation')
                    else:raise ValueError('Unknown shared mode')
                    tick(.12)
                    result=dict(ok=True,phase=single_leg.phase if single_leg is not None else 'cruise' if cruise else 'stand',**mission.last)
                elif mission and packet.get('operation')=='mission_velocity':
                    from mobile_remote import validate as validate_native
                    cmd=packet['command']
                    validate_native(dict(method='robot.move',params=cmd))
                    seconds=float(packet['seconds'])
                    if not mission.active or not state.enabled or state.skill or not .02<=seconds<=.8:
                        raise ValueError('Velocity unavailable for current state or duration')
                    if mission.down:
                        result=dict(ok=False,**mission.last)
                    else:
                        if getattr(mission,'startup_open',False) and cmd['vx']>.01:
                            mission.startup_stamp('forward_accepted')
                            mission.startup_open=False
                        prior_head=state.head
                        if 'head' in packet:
                            params=packet['head']
                            validate_native(dict(method='robot.head',params=params))
                            SimFullService.call(state,'robot.head',params)
                        state.move=[cmd[k] for k in ('vx','vy','vyaw')]
                        native_until=now+seconds
                        try:tick(seconds)
                        finally:
                            state.move=[0.]*3;native_until=-1.;state.head=prior_head
                        result=dict(ok=True,**mission.last)
                elif mission and packet.get('operation')=='mission_follow_orbit':
                    result=follow_orbit(packet)
                elif mission and packet.get('operation') in ('mission_track_carton','mission_follow_approach_path'):
                    result=follow_observed_path(packet)
                elif mission and packet.get('operation')=='mission_measure_pad_yaw':
                    result=measure_pad_yaw(float(packet['stick_x']))
                elif mission and packet.get('operation')=='mission_pad_sweep':
                    result=sweep_pad(packet['sticks'],packet.get('capture_indices'))
                elif mission and packet.get('operation')=='mission_held_call':
                    from patrol_audio import held_wave
                    seconds=float(packet['seconds'])
                    if not mission.active or mission.down or not .5<=seconds<=8:
                        raise ValueError('Held call unavailable')
                    wav=mission.folder/('held-'+str(frame_id)+'-'+str(physics_step)+'.wav')
                    digest=held_wave(root,wav,seconds)
                    start_t=now
                    try:
                        while now-start_t<seconds-1e-5:
                            step=min(.08,seconds-(now-start_t))
                            SimFullService.call(state,'robot.mouth',{'open':min(1.,.12+(now-start_t)/2.5)})
                            SimFullService.call(state,'robot.sound',{'tag':'wheee','hold':True})
                            state.move=[0.]*3;native_until=now+step;tick(step)
                    finally:
                        SimFullService.call(state,'robot.sound',{'tag':'wheee','hold':False})
                        SimFullService.call(state,'robot.mouth',{'open':0.});mouth=0.;native_until=-1.
                    result=dict(ok=True,t=mission.last['t']-(now-start_t),duration_s=now-start_t,
                                file=wav.name,sha256=digest,acoustic_verified=False)
                elif mission and packet.get('operation','').startswith('mission_'):
                    result=mission.handle(packet,now,sample,tick,reset_fixture)
                elif (mission and mission.down and packet.get('operation')=='execute'
                      and packet['binding'].get('method') not in ('robot.stop','robot.health')
                      and packet['binding'].get('action') not in ('stop','status')
                      and packet['binding'].get('kind') not in ('depth','target_range')
                      and not mission.allow_stalled_stand_pose(packet,now)):
                    result=dict(ok=False,state='fallen',error='Inspect pose and request recovery before further locomotion')
                elif packet.get('operation')=='reset_fixture':result=reset_fixture()
                elif packet.get('operation')=='configure_scene':result=configure_scene(packet.get('scene'))
                elif packet.get('operation')=='probe_native':result=probe_native(packet.get('skill'),packet.get('backoff'),packet.get('warmup',5.))
                elif packet.get('operation')=='probe_guard':result=probe_guard()
                elif packet.get('operation')=='execute':result=execute(packet['binding'],packet['arguments'])
                else:raise ValueError('Unsupported bridge operation')
            except Exception as error:
                import traceback
                if str(error)!='patrol_time_limit':
                    (out/'last-capability-error.txt').write_text(traceback.format_exc(),encoding='utf-8')
                core.cancel(str(error));result=dict(ok=False,error=str(error),state='not_observed')
            requests.append(dict(id=seen,run_id=run_id,operation=packet.get('operation'),binding=packet.get('binding'),arguments=packet.get('arguments'),result=result))
            if recording_enabled:
                result['recording']=dict(first=recording_start,last=max(0,len(movie)-1),fps=10)
                save('movie/trajectory.json',dict(run_id=run_id,fps=10,frames=movie,physics_hz=300,
                    source='Actual closed-loop PhysX states; observer frames never sent to model',hardware_enabled=False))
            save(('reply-'+seen+'.json') if mission else 'response.json',dict(id=seen,result=result))
            if mission:
                with (out/'capability-trace.jsonl').open('a',encoding='utf8') as trace:
                    trace.write(json.dumps(requests[-1],ensure_ascii=False)+'\n')
            if not mission or packet.get('operation')=='mission_end':
                save('capability-trace.json',requests)
            save('physics-evidence.json',dict(run_id=run_id,robot_commands_sent=0,max_tilt_deg=max_tilt,sim_time=now,fixture_resets=fixture_resets,
                start_yaw_rad=start_yaw,end_yaw_rad=sample()[-1],joint_finite=core_status.get('joint_finite'),
                evaluation_only=dict(chair_present=scenario!='absent',
                    body_disc_clearance_m=float(np.linalg.norm(np.maximum(np.abs(sample()[0][:2]-[cx,cy])-[.19,.18],0))-.11)
                        if scenario!='absent' else None,
                    body_front_point_clearance_m=float(np.linalg.norm(np.maximum(np.abs(
                        sample()[0][:2]+.11*sample()[2].as_matrix()[:2,0]-[cx,cy])-[.19,.18],0))) if scenario!='absent' else None,
                    body_front_offset_m=[.11,0.,0.],body_disc_radius_m=.11,body_xy=sample()[0][:2].tolist()),
                status=core_status,model=str(ns['MODEL']),policies=manifest))
            if mission and packet.get('operation')=='mission_end' and result.get('ok'):
                try:
                    mission.prepare(reset_fixture)
                except RuntimeError as exc:
                    if str(exc)!='Initial fixture failed':raise
                    # The ended episode is immutable. A new task will require its
                    # own verified starting stance before it can move.
                    ns['status']('next_fixture_unprepared',reason=str(exc))
    finally:
        save('bridge-status.json',dict(ready=False,capabilities=available,robot_commands_sent=0))
        ns['status']('ooa_closed',requests=len(requests))
