"""PhysX encoder/ToF closed loop and RTX replay; imported only inside Isaac Sim."""
import hashlib
import json
import math
from pathlib import Path
import sys
from collections import deque


def validate(ns):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from isaacsim.core.api.objects import FixedCuboid,VisualCuboid
    from isaacsim.sensors.camera import Camera
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.physx import get_physx_scene_query_interface
    from pxr import UsdGeom,UsdLux
    world,robot,app=ns['world'],ns['robot'],ns['app']
    a,ROOT=ns['a'],ns['ROOT']
    ids,runtime,sessions=ns['ids'],ns['runtime'],ns['sessions']
    controller=ns['controller']
    ArticulationAction=ns['ArticulationAction']
    sys.path.insert(0,str(ROOT/'tools/duck_map_navigation'))
    sys.path.insert(0,str(ROOT/'tools/duck_autod'))
    from official_navigation import OfficialCore,assessment,gate_command,adapt_frame,inverse_apply,wrap,offset
    from official_navigation import GoalFollower
    from planner import Grid
    from wander import Wander
    from sim_tof import environment_ray
    from behaviour import Behaviour
    source_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in [ROOT/'tools/duck_autod'/name for name in ('isaac_loop.py','isaac_validate.py','behaviour.py','demo_safety.py','known_obstacles.py','sim_tof.py')]+[
                       ROOT/'tools/duck_autod/native/src/main.rs',ROOT/'tools/duck_autod/native/build.rs',
                       ROOT/'tools/duck_map_navigation/upstream/autod__src__brain.rs',
                       ROOT/'tools/duck_map_navigation/upstream/autod__src__obstacle.rs',
                       ROOT/'tools/duck_map_navigation/official_core/src/main.rs',
                       ROOT/'tools/duck_map_navigation/official_core/src/bin/sim-sensors.rs',
                       ROOT/'tools/duck_map_navigation/official_navigation.py']}
    if a.full_autod:
        binary=Path('D:/CodexArtifacts/open_microduck/autod-brain-build/release/duck-autod-brain.exe')
        source_hashes[str(binary)]=hashlib.sha256(binary.read_bytes()).hexdigest()
        obstacle_binary=Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release/duck-official-core.exe')
        source_hashes[str(obstacle_binary)]=hashlib.sha256(obstacle_binary.read_bytes()).hexdigest()
        sensor_binary=obstacle_binary.with_name('sim-sensors.exe')
        source_hashes[str(sensor_binary)]=hashlib.sha256(sensor_binary.read_bytes()).hexdigest()
    (a.out/'run-source-hashes.json').write_text(json.dumps(source_hashes,indent=2))
    personality=Behaviour(a.seed,Path('D:/CodexArtifacts/open_microduck/autod-brain-build/release/duck-autod-brain.exe'),a.action_coverage,map_clearance_required=not a.sensor_demo) if a.full_autod and not a.complete_showcase else None
    complete=None
    if a.complete_showcase:
        import onnxruntime as ort
        from sim_full_service import SimFullService
        complete=SimFullService(a.out,a.seconds-5.,a.seed)
        folder=ROOT/'output/duck_autod/skills-v23'
        manifest=json.loads((folder/'policies.json').read_text())
        opts=ort.SessionOptions();opts.intra_op_num_threads=1;opts.inter_op_num_threads=1
        for name in ('walk','stand','sitstand','ground_pick','roulade'):
            path=folder/(name+'.onnx')
            assert hashlib.sha256(path.read_bytes()).hexdigest()==manifest[name]['sha256']
            sessions[name]=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
        for name in ('sim_full_service.py','full_service.py','native_actions.py'):
            path=ROOT/'tools/duck_autod'/name;source_hashes[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        (a.out/'run-source-hashes.json').write_text(json.dumps(source_hashes,indent=2))
    coverage_previous=None
    head_command=np.zeros(4)
    behaviour=None

    # Based on the already validated navigation room. The furniture dimensions
    # are explicit test geometry, not a claimed reconstruction of the real home.
    extent=2.1
    objects=[]
    def box(name,p,size,color,collide=True):
        cls=FixedCuboid if collide else VisualCuboid
        obj=world.scene.add(cls('/World/'+name,name=name,position=np.array(p),
                               scale=np.array(size),size=1.,color=np.array(color)))
        return obj
    for name,p,size in [('North',[0,extent,.55],[4.2,.06,1.1]),
                        ('South',[0,-extent,.55],[4.2,.06,1.1]),
                        ('East',[extent,0,.55],[.06,4.2,1.1]),
                        ('West',[-extent,0,.55],[.06,4.2,1.1])]:
        box(name,p,size,[.65,.71,.72])
        objects.append((name,p,size))
    if a.scenario=='furniture':
        box('Cabinet',[.70,0,.30],[.32,.54,.60],[.38,.22,.12])
        objects.append(('Cabinet',[.70,0,.30],[.32,.54,.60]))
        box('TableTop',[-.70,.80,.43],[.65,.55,.06],[.64,.44,.24])
        for ix in (-1,1):
            for iy in (-1,1):
                p=[-.70+ix*.26,.80+iy*.21,.21]
                box('Leg'+str(ix+1)+str(iy+1),p,[.06,.06,.42],[.28,.23,.18])
                objects.append(('Leg',p,[.06,.06,.42]))
    for k in range(-5,6):
        box('FloorStripeX'+str(k+5),[k*.35,0,.001],[.006,4.15,.001],[.45,.48,.49],False)
        box('FloorStripeY'+str(k+5),[0,k*.35,.001],[4.15,.006,.001],[.45,.48,.49],False)
    n=100;res=.05;origin=[-2.5,-2.5];cells=[]
    for y in range(n):
        for x in range(n):
            p=[origin[0]+(x+.5)*res,origin[1]+(y+.5)*res]
            blocked=abs(p[0])>extent-.08 or abs(p[1])>extent-.08
            if a.scenario=='furniture':
                # Entire table footprint is reserved, including the low legs.
                blocked|=(.54<p[0]<.86 and abs(p[1])<.27) or (-1.025<p[0]<-.375 and .525<p[1]<1.075)
            cells.append('#' if blocked else '.')
    grid=Grid(dict(width=n,height=n,res_m=res,origin=origin,cells=''.join(cells)))
    if personality:personality.prepare(grid)
    (a.out/'grid.json').write_text(json.dumps(grid.data))
    (a.out/'scene.json').write_text(json.dumps(dict(objects=objects,source='prior Isaac navigation room + explicit furniture fixtures',
                       true_home_reconstruction=False,rgb_localization=False),indent=2))
    query_before=world.get_physics_context().get_enable_scene_query_support()
    world.get_physics_context().set_enable_scene_query_support(True)
    world.reset()
    robot.set_joint_positions(runtime.home,joint_indices=ids)
    robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
    controller.set_gains(kps=np.full(robot.num_dof,a.kp),kds=np.full(robot.num_dof,a.kd))
    controller.apply_action(ArticulationAction(joint_positions=runtime.home,joint_indices=ids))
    build=Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release')
    sensors=OfficialCore([str(build/'sim-sensors.exe'),str(extent),a.scenario],timeout=30)
    core=OfficialCore([str(build/'duck-official-core.exe')],timeout=30)
    ray=get_physx_scene_query_interface()
    command=[0.,0.,0.];frames=deque();last_frame=-1.;origin_odom=None;origin_truth=None
    picker=None;goal=None;follower=None;settle_until=5.;arrivals=[];failure=None;failure_at=None
    logs=[];record=[];overlap_samples=0;minimum_clearance=100.;max_tilt=0.;max_error=0.
    sensor_fault_commands=[];distance_walked=0.;previous_truth=None;pending=False
    tof_records=[];proxy_hits=0;zero_proxy_hits=0
    try:
        for step in range(round(a.seconds*300)+(1 if complete else 0)):
            t=step/300
            if step%6==0:
                if step==6:
                    checks={name:ray.raycast_closest(origin,direction,4.) for name,origin,direction in (
                        ('floor',(1.,1.,1.),(0.,0.,-1.)),('wall',(0.,0.,.9),(1.,0.,0.)))}
                    (a.out/'scene-query-check.json').write_text(json.dumps(dict(enabled_before=query_before,checks=checks),default=str,indent=2))
                    if not all(hit.get('hit') for hit in checks.values()):
                        raise RuntimeError('Scene query failed: synthetic ToF cannot see floor/wall')
                p,q=robot.get_world_pose();r=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()
                joints=robot.get_joint_positions()[ids];vel=robot.get_joint_velocities()[ids]
                q15=np.insert(joints,9,0.).tolist()
                queued=frames.popleft() if frames and frames[0].get('delivery_ns',frames[0]['t_ns'])<=round(t*1e9) else None
                sensor=sensors.request(dict(joints=q15,quat=q.tolist(),t_ns=round(t*1e9),
                                           frame=queued,commanded=any(command),initialize=step==1500))
                od=sensor['position'];yaw=sensor['yaw']
                state=dict(t_ns=round(t*1e9),head=q15[5:9],gravity=(r.T@np.array([0,0,-1.])).tolist(),
                           trunk_height_m=od[2] if od[2]>.02 else None,pose=[od[0],od[1],yaw])
                if t-last_frame>=1/15:
                    pos=p+r@np.array(sensor['sensor_position']);dist=[];statuses=[]
                    for direction,beam in zip(sensor['directions'],sensor['sensor_beams']):
                        d=r@np.array(direction)
                        distance,status,ignored=environment_ray(ray,tuple(float(x) for x in pos),tuple(float(x) for x in d))
                        proxy_hits+=len(ignored);zero_proxy_hits+=sum(x==0. for x in ignored)
                        dist.append(round(distance*beam[0]*1000) if distance is not None else 0)
                        statuses.append(status)
                    if a.scenario=='tof_loss' and t>=18.:statuses=[0]*64
                    frame=dict(t_ns=round(t*1e9),delivery_ns=round((t+.06)*1e9),seq=step,rows=8,cols=8,distance_mm=dist,status=statuses)
                    frames.append(adapt_frame(frame)[0]);last_frame=t
                # The simulated VL53 frames below are axial ranges, as on Duck.
                # Use the navigation core's calibration entry point consistently.
                obstacle=assessment(core.request(dict(samples=[state],current=state,frame=queued,model_front=True,
                    calibration=dict(name='isaac-ideal-axial-v1',pitch_deg=0.,roll_deg=0.,height_offset_m=0.,range_is_axial=True))))
                if queued is not None:
                    tof_records.append(dict(t=t,state=state,frame=queued,obstacle=obstacle))
                tilt=float(np.degrees(np.arccos(np.clip(r[2,2],-1,1))));max_tilt=max(max_tilt,tilt)
                if not complete and t>1. and (p[2]<.055 or tilt>60.) and failure is None:
                    failure='fall';failure_at=t
                ctl=dict(state='standing',command=[0.,0.,0.])
                if t>=5. and origin_odom is None:
                    origin_odom=[od[0],od[1],yaw]
                    # Evaluation-only origin; no simulator XY enters control.
                    origin_truth=[float(p[0]),float(p[1]),float(Rotation.from_matrix(r).as_euler('xyz')[2])]
                    picker=Wander([0.,0.],1.5,7)
                xy=inverse_apply(origin_odom,od) if origin_odom else [0.,0.]
                heading=wrap(yaw-origin_odom[2]) if origin_odom else 0.
                odom_xy=list(xy);odom_heading=heading
                map_transform=None
                if a.tof_map_feedback and origin_odom:
                    mapped=sensor.get('map_pose')
                    if not mapped or sensor.get('map_lost'):
                        if failure is None:failure='tof_map_lost';failure_at=t
                    else:
                        xy=inverse_apply(origin_odom,[mapped['x'],mapped['y']])
                        heading=wrap(mapped['yaw']-origin_odom[2])
                        map_transform=offset([*xy,heading],[*odom_xy,odom_heading])
                truth=inverse_apply(origin_truth,p) if origin_truth else [0.,0.]
                if origin_odom:
                    max_error=max(max_error,math.dist(xy,truth))
                    if previous_truth is not None:distance_walked+=math.dist(truth,previous_truth)
                    previous_truth=truth
                    picker.visit([*xy,heading],t)
                if not complete and origin_odom and not picker.inside(xy) and failure is None:
                    failure='estimated_boundary_reached';failure_at=t
                if personality and not a.sensor_demo and not a.unlocalized and origin_odom and not grid.safe(xy) and failure is None:
                    failure='map_clearance_lost';failure_at=t
                if failure or t>=a.seconds-2.:
                    command=[0.,0.,0.];ctl['state']=failure or 'session_settling'
                elif t>=settle_until and picker and not personality and not complete:
                    if pending:
                        if math.dist(xy,goal)<=.08:
                            arrivals.append(dict(t=t,goal=goal,estimate=xy,truth=truth,truth_error_m=math.dist(truth,goal)))
                            goal=None
                        pending=False
                    if goal is None:
                        goal=picker.pick([*xy,heading],grid,t)
                        if goal is None:failure='no_safe_goal';failure_at=t
                        else:settle_until=t+2.
                    if goal is not None and t>=settle_until:
                        if follower is None:
                            plan=grid.plan(xy,goal);target=grid.next_leg(plan['points']);follower=GoalFollower()
                        ctl=follower.step(dict(t=t,now=t,position=[*odom_xy,od[2]],yaw=odom_heading,
                                              goal=inverse_apply(map_transform,target) if map_transform else target,
                                              healthy=True,ready=True))
                        command=gate_command(ctl['command'],obstacle)
                        close=math.dist(xy,goal)<=.08
                        if close or ctl['terminal'] and ctl['state'] in ('complete','alignment_replan'):
                            command=[0.,0.,0.];follower=None;settle_until=t+2.;pending=close
                        elif ctl['terminal']:
                            failure=ctl['state'];failure_at=t;command=[0.,0.,0.]
                else:command=[0.,0.,0.]
                if personality and origin_odom:
                    exercise=None
                    if a.action_coverage:
                        coverage=next((name for start,name in reversed([(5,'Stretch'),(14,'Ruffle'),(19,'Dance'),(29,'Sneeze'),(35,'LookAround'),(42,'Chill')]) if t>=start),None)
                        # Re-enter Chill between exercises if its random duration
                        # expires; this keeps coverage stationary and labelled.
                        if coverage!=coverage_previous or behaviour and behaviour['state']!=coverage:
                            exercise=coverage;coverage_previous=coverage
                    behaviour=personality.step(t,.02,[*xy,heading],obstacle,None if a.unlocalized else grid,[0.,0.],busy=bool(failure or t>=a.seconds-2.),exercise_state=exercise)
                    command=behaviour['command']
                    ctl['state']=behaviour['state']
                native_net=None
                if complete and origin_odom:
                    native_net,command,behaviour=complete.update(t,[*xy,heading],None if a.unlocalized else grid,
                        obstacle,q15,(r.T@np.array([0,0,-1.])).tolist(),tilt,float(p[2]))
                    ctl['state']=behaviour['state']
                if a.scenario=='tof_loss' and t>=20.:sensor_fault_commands.append(list(command))
                # Collision scoring uses an independent conservative body disc.
                # It does not provide obstacles or pose to the controller.
                if t>=5.:
                    clearance=min(math.hypot(max(abs(float(p[0])-pos[0])-size[0]/2,0.),
                                             max(abs(float(p[1])-pos[1])-size[1]/2,0.))-.10
                                  for _,pos,size in objects)
                    minimum_clearance=min(minimum_clearance,clearance)
                    if clearance<0:overlap_samples+=1
                obs=runtime.observation(r.T@robot.get_angular_velocity(),r.T@np.array([0,0,-1.]),joints,vel,command)
                if behaviour:
                    # Runtime head command EMA, then the trained observation block.
                    # Never add these angles directly to the policy joint targets.
                    alpha=behaviour['head_alpha']
                    head_command=alpha*np.array(behaviour['head'])+(1-alpha)*head_command
                    obs[51:55]=head_command
                    if behaviour['body_active']:
                        z,pitch,roll=behaviour['body']
                        obs[57:60]=[z,roll,pitch]
                mode=native_net or ('walk' if np.linalg.norm(command)>.05 else 'stand')
                if mode in ('ground_pick','roulade'):
                    # robotd zeros external head/body commands for these finite
                    # policies; sit/rise keep them live. Preserve pick phase.
                    obs[51:61]=0.
                session=sessions[mode]
                action=session.run(None,{session.get_inputs()[0].name:obs[None]})[0][0]
                target_q=runtime.targets(action,'walk' if mode=='walk' else 'stand')
                controller.apply_action(ArticulationAction(joint_positions=target_q,joint_indices=ids))
                if complete and not complete.enabled:
                    controller.set_gains(kps=np.zeros(robot.num_dof),kds=np.zeros(robot.num_dof))
                row=dict(t=t,estimate=xy,truth=truth,goal=goal,command=list(command),phase=ctl['state'],
                         obstacle={k:obstacle.get(k) for k in ('level','nearest_mm','age_s')},
                         tilt_deg=tilt,height_m=float(p[2]),arrivals=len(arrivals),failure=failure,
                         tof_map_feedback=a.tof_map_feedback,tracking=sensor.get('tracking'),behaviour=behaviour,
                         measured_head_rad=joints[5:9].tolist())
                logs.append(row)
                if step%max(6,round(300/a.render_fps/6)*6)==0:
                    record.append(dict(p=p.tolist(),q=q.tolist(),joints=joints.tolist(),row=row))
                if step%1500==0:
                    ns['status']('autod_physics',t=t,xy=xy,control_state=ctl['state'],arrivals=len(arrivals),failure=failure)
                if failure_at is not None and t-failure_at>=2.:break
            world.step(render=False)
    finally:
        if complete:complete.close()
        sensors.close();core.close()
        if personality:personality.close()
        (a.out/'tof-observations.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in tof_records))
        (a.out/'tof-proxy-diagnostic.json').write_text(json.dumps(dict(ignored_robot_contact_proxy_hits=proxy_hits,
            zero_distance_proxy_hits=zero_proxy_hits,optical_self_occlusion='Only saved Duck structural zone mask; contact proxies excluded'),indent=2))
    report=dict(engine='Isaac Sim 5.1 / PhysX',scenario=a.scenario,seconds=t,arrivals=arrivals,
                failure=failure,fell=failure=='fall',body_envelope_overlap_samples=overlap_samples,
                minimum_envelope_clearance_m=minimum_clearance,maximum_tilt_deg=max_tilt,
                estimated_truth_error_max_m=max_error,truth_path_length_m=distance_walked,
                tof_loss_stop_pass=bool(sensor_fault_commands) and all(c==[0.,0.,0.] for c in sensor_fault_commands),
                rgb_localization=False,tof_map_feedback=a.tof_map_feedback,physics_hz=300,policy_hz=50,tof_hz=15,tof_latency_s=.06,
                robot_commands_sent=0,actuators='PhysX PD kp=2 kd=.053; approximate, not calibrated hardware',
                shared_control='Pinned Pollen Brain, shared Behaviour and live ToF gate, known-map obstacles' if a.sensor_demo else 'Pinned Pollen Brain, strict map clearance, official ToF core' if personality else 'Wander, GoalFollower, Grid, official ToF obstacle core',
                full_board_service_tested=False,truth_xy_used_by_controller=False,
                limitations=['Known synthetic initial map frame','Ideal IMU attitude and 8x8 ray ranges',
                             'Contact encoder odometry; no RGB or truth position feedback',
                             'Robot contact proxies excluded from optical rays; only saved structural zone mask models self-occlusion',
                             'Separate executor from board HTTP/ownership supervisor',
                             'Collision score is 10cm body-disc envelope, not a full contact-force audit'])
    report['pass']=not report['fell'] and overlap_samples==0 and (report['tof_loss_stop_pass'] and failure=='no_progress'
                    if a.scenario=='tof_loss' else failure is None and len(arrivals)>=1)
    if personality:
        report.update(full_autod=True,seed=a.seed,behaviour_events=personality.events,
                      display_mode='unlocalized' if a.unlocalized else 'localized',
                      map_clearance_required=not a.sensor_demo,
                      action_coverage=a.action_coverage,random_autonomy=not a.action_coverage,
                      states_seen=sorted({e['state'] for e in personality.events if e['kind']=='state'}),
                      sound_events=sum(e['kind']=='sound' for e in personality.events),
                      unsupported_capabilities=['ground_pick','sit_stand_nap','laser','soccer','microphone_input'],
                      mouth_physics=False,
                      pass_scope='Behaviour PhysX stability only; not localization accuracy or hardware approval')
        report['pass']=failure is None and overlap_samples==0 and len(report['states_seen'])>=4 and report['sound_events']>=2
        # Fault tests deliberately stop exploration; state diversity is not their
        # acceptance criterion. Require both translation AND rotation to stop.
        if a.scenario=='tof_loss':
            report['pass']=failure is None and overlap_samples==0 and report['tof_loss_stop_pass']
        report['head_motion_peak_to_peak_deg']=(np.ptp(np.array([r['measured_head_rad'] for r in logs]),axis=0)*180/math.pi).tolist()
        if a.action_coverage:
            report['pass']=report['pass'] and {'Stretch','Ruffle','Dance','Sneeze','LookAround','Chill'}<=set(report['states_seen'])
    if complete:
        result=complete.controller.last or {}
        events=list(result.get('events',[]))
        # Production event times start at session acquisition (after 5 s settling).
        events=[dict(e,t=e['t']+5.) for e in events if e['kind']=='state']+complete.sounds
        events+= [dict(t=x['t'],kind='state',state=x['phase']) for x in logs
                  if not events or x['phase'] not in ('standing',)]
        report.update(full_autod=True,complete_showcase=True,seed=a.seed,display_mode='unlocalized' if a.unlocalized else 'localized',
            full_board_service_tested=False,production_executor_tested=True,http_transport_tested=False,executor_result=result,
            roll_floor_required_m=.50,
            body_contact_model='10 ground-contact colliders',robot_pose_resets_during_show=0,
            behaviour_events=events,states_seen=sorted({x['phase'] for x in logs}),
            sound_events=len(complete.sounds),mouth_physics=False,action_coverage=True,random_autonomy=False,
            pass_scope='Production FullAutod + native skill policies on continuous PhysX state; hardware and HTTP transport not tested')
        report['pass']=result.get('result')=='showcase_complete' and overlap_samples==0
        report['failure']=None if report['pass'] else result.get('result','executor_incomplete')
    (a.out/'validation.json').write_text(json.dumps(report,indent=2))
    (a.out/'trace.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in logs))
    (a.out/'recorded.json').write_text(json.dumps(record))
    ns['status']('physics_complete',passed=report['pass'],arrivals=len(arrivals),failure=failure)
    if a.physics_only:
        ns['status']('complete',passed=report['pass'],rendered=False)
        return report
    # Cutaway walls are hidden only after physics/sensor evaluation is complete.
    for name in ('South','East'):
        UsdGeom.Imageable(world.stage.GetPrimAtPath('/World/'+name)).MakeInvisible()
    world.stage.GetRootLayer().Export(str(a.out/'scene.usda'))
    overview=Camera('/World/Overview',name='overview',resolution=(800,600))
    overview.initialize();overview.set_clipping_range(.01,30.)
    set_camera_view(eye=np.array([2.8,-3.5,2.4]),target=np.array([.1,0,.15]),camera_prim_path='/World/Overview')
    image_dir=a.out/'frames';image_dir.mkdir()
    import cv2
    for _ in range(12):world.render();app.update()
    for i,saved in enumerate(record):
        robot.set_world_pose(np.array(saved['p']),np.array(saved['q']))
        robot.set_joint_positions(np.array(saved['joints']),joint_indices=ids)
        robot.set_linear_velocity(np.zeros(3));robot.set_angular_velocity(np.zeros(3))
        robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
        rp=np.array(saved['p'])
        set_camera_view(eye=rp+np.array([.85,-1.05,.65]),target=rp+np.array([.06,0,.04]),
                        camera_prim_path='/World/Overview')
        for _ in range(2):world.render();app.update()
        rgba=np.asarray(overview.get_rgba())
        if rgba.shape!=(600,800,4):raise RuntimeError('RTX camera produced no frame')
        if i==0 and rgba[:,:,:3].std()<5:raise RuntimeError('RTX camera is blank')
        cv2.imwrite(str(image_dir/f'{i:05d}.jpg'),cv2.cvtColor(rgba,cv2.COLOR_RGBA2BGR))
        if i%60==0:ns['status']('rtx_render',frame=i,total=len(record))
    ns['status']('complete',frames=len(record),passed=report['pass'])
    return report
