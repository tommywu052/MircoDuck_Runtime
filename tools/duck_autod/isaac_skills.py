"""Physics rehearsal of the actual installed sit/pick/roll policies. No robot IO."""
import hashlib,json,math
from pathlib import Path

def validate(ns):
    import numpy as np
    import onnxruntime as ort
    from scipy.spatial.transform import Rotation
    a,ROOT=ns['a'],ns['ROOT'];robot,world,app=ns['robot'],ns['world'],ns['app']
    ids,runtime,controller=ns['ids'],ns['runtime'],ns['controller']
    folder=ROOT/'output/duck_autod/skills-v23'
    manifest=json.loads((folder/'policies.json').read_text())
    sessions={}
    opts=ort.SessionOptions();opts.intra_op_num_threads=1;opts.inter_op_num_threads=1
    for name in ('walk','stand','sitstand','ground_pick','roulade'):
        path=folder/(name+'.onnx')
        assert hashlib.sha256(path.read_bytes()).hexdigest()==manifest[name]['sha256']
        sessions[name]=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
        assert sessions[name].get_inputs()[0].shape[-1]==61
    # One native request per skill; durations follow the saved robotd control code.
    # Sit is held; rise uses sitstand for one second; pick ends at phase 0.7.
    plan=[(0.,'stand'),(5.,'ground_pick'),(7.8,'stand'),(12.,'backoff'),
          (15.,'sit'),(20.,'rise'),(21.,'stand'),(28.,'roulade'),(29.,'stand')]
    if a.skill_case=='sit':plan=[(0.,'stand'),(5.,'sit'),(10.,'rise'),(11.,'stand')]
    if a.skill_case=='pick':plan=[(0.,'stand'),(5.,'ground_pick'),(7.8,'stand')]
    if a.skill_case=='roll':plan=[(0.,'stand'),(5.,'roulade'),(6.,'stand')]
    if a.sit_backoff and a.skill_case=='sit':plan=[(0.,'stand'),(2.,'backoff')]+plan[1:]
    rows=[];record=[];previous=None;roll_angle=0.
    roll_at=next((t for t,name in plan if name=='roulade'),None)
    for step in range(round(a.seconds*300)):
        t=step/300
        if step%6==0:
            p,q=robot.get_world_pose();r=Rotation.from_quat(q[[1,2,3,0]])
            joints=robot.get_joint_positions()[ids];vel=robot.get_joint_velocities()[ids]
            start,phase=next(x for x in reversed(plan) if t>=x[0])
            net='sitstand' if phase in ('sit','rise') else 'walk' if phase=='backoff' else phase
            twist=[0.,0.,0.]
            if phase=='backoff':twist[0]=-.28
            if phase=='sit':twist[0]=1.
            if phase=='ground_pick':twist=[math.cos(math.tau*(t-start)/4.),math.sin(math.tau*(t-start)/4.),0.]
            obs=runtime.observation(r.as_matrix().T@robot.get_angular_velocity(),r.as_matrix().T@np.array([0,0,-1.]),joints,vel,twist)
            session=sessions[net]
            action=session.run(None,{session.get_inputs()[0].name:obs[None]})[0][0]
            # All three skill scales are 1.0 on this board; previous action and
            # motor target low-pass carry across policy switches as robotd does.
            target=runtime.targets(action,'walk' if phase=='backoff' else 'stand')
            controller.apply_action(ns['ArticulationAction'](joint_positions=target,joint_indices=ids))
            tilt=float(np.degrees(np.arccos(np.clip(r.as_matrix()[2,2],-1,1))))
            if previous is not None and roll_at is not None and roll_at<=t<roll_at+5:roll_angle+=abs((previous.inv()*r).as_rotvec()[1])
            previous=r
            row=dict(t=t,phase=phase,policy=net,height_m=float(p[2]),tilt_deg=tilt,position=p.tolist(),
                     joint_finite=bool(np.isfinite(joints).all()),rotation_y_rad=roll_angle)
            rows.append(row)
            if step%max(6,round(300/a.render_fps/6)*6)==0:
                record.append(dict(p=p.tolist(),q=q.tolist(),joints=joints.tolist(),row=row))
            if step%1500==0:ns['status']('skill_physics',action=phase,t=t,height_m=float(p[2]),tilt_deg=tilt)
        world.step(render=False)
    settled={}
    windows=[('initial',.5,2.),('final',a.seconds-2.,a.seconds)] if a.skill_case!='all' else [('initial',.5,2.),('after_pick',10.,12.),('after_rise',26.,28.),('after_roll',a.seconds-2.,a.seconds)]
    for name,lo,hi in windows:
        subset=[r for r in rows if lo<=r['t']<hi]
        settled[name]=dict(max_tilt_deg=max(r['tilt_deg'] for r in subset),min_height_m=min(r['height_m'] for r in subset))
        settled[name]['upright']=settled[name]['max_tilt_deg']<25 and settled[name]['min_height_m']>.075
    stand=np.median([r['height_m'] for r in rows if 1<r['t']<2])
    sit_at=next((t for t,name in plan if name=='sit'),5.)
    sitting=np.median([r['height_m'] for r in rows if sit_at+3<r['t']<sit_at+5])
    report=dict(engine='Isaac Sim 5.1 / PhysX',policies=manifest,settled=settled,skill_case=a.skill_case,sit_backoff=a.sit_backoff,
                sit_height_change_m=float(stand-sitting),roll_rotation_y_rad=roll_angle,
                robot_commands_sent=0,collision_model='curated groundcontact: 10 world colliders',
                limitations=['Approximate uncalibrated PD actuators','Saved runtime source is not proven exact board build',
                             'Skill rehearsal only; no localization or hardware acceptance'])
    report['pass']=all(v['upright'] for v in settled.values()) and (a.skill_case not in ('all','sit') or stand-sitting>.015) and (a.skill_case not in ('all','roll') or roll_angle>4.5) and all(r['joint_finite'] for r in rows)
    (a.out/'validation.json').write_text(json.dumps(report,indent=2))
    (a.out/'trace.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    (a.out/'recorded.json').write_text(json.dumps(record))
    (a.out/'run-source-hashes.json').write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [ROOT/'tools/duck_autod/isaac_skills.py',ROOT/'tools/duck_autod/isaac_validate.py',ROOT/'tools/duck_vio/runtime_adapter.py']},indent=2))
    ns['status']('complete',passed=report['pass'],settled=settled,roll_rotation=roll_angle)
    return report
