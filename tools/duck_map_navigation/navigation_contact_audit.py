"""Capture obstacle contact and sensor evidence before automatic reset, without changing actions."""
import torch


def counterpart_names(labels,expected,column_count):
    names=['obstacle' if name=='Obstacle' else name for name in labels]
    if len(names)!=column_count or len(set(names))!=len(names) or set(names)!=set(expected):
        raise ValueError(f'Unresolved collision counterpart mapping: {labels}')
    return names


def install_contact_audit(cfg):
    original=cfg.terminations.obstacle_collision.func
    def audited(env,sensor_name='obstacle_contacts',threshold=.1):
        collision=original(env,sensor_name=sensor_name,threshold=threshold)
        # Keep one second of delivered commands and measured motion on-device.
        # A single gait-phase velocity at impact cannot establish turn response.
        robot=env.scene['robot'];action=env.action_manager.get_term('joint_pos')
        if not hasattr(env,'navigation_contact_history'):env.navigation_contact_history=[]
        history=env.navigation_contact_history
        history.append((env.episode_length_buf.clone(),torch.cat((
            action.velocity_commands,
            getattr(action,'native_filtered',action.velocity_commands),
            robot.data.root_lin_vel_b.torch[:,:2],robot.data.root_ang_vel_b.torch[:,2:3]),-1).clone()))
        if len(history)>round(1./env.step_dt):history.pop(0)
        ids=collision.nonzero().flatten().tolist()
        if not ids:return collision
        if not hasattr(env,'navigation_contact_audit'):env.navigation_contact_audit=[]
        contacts=env.scene[sensor_name]
        force=contacts.data.force_matrix_w_history.torch.norm(dim=-1).amax(dim=1)
        sensor=env.scene['head_tof'];robot=env.scene['robot']
        # Newton resolves counterpart columns in its own model order, not the
        # configured obstacle dictionary order. Never label a distant object as
        # the collision partner just because its configuration index matches.
        labels=list(contacts.filter_object_names)
        names=counterpart_names(labels,env.cfg.obstacle_footprints,force.shape[-1])
        for row in ids:
            pairs=(force[row]>threshold).nonzero().tolist()
            response=[];expected_step=int(env.episode_length_buf[row])
            for steps,values in reversed(history):
                if int(steps[row])!=expected_step:break
                response.append(dict(episode_s=expected_step*env.step_dt,
                    applied=values[row,:3].cpu().tolist(),native=values[row,3:6].cpu().tolist(),
                    measured_body_twist=values[row,6:].cpu().tolist()))
                expected_step-=1
            env.navigation_contact_audit.append(dict(
                env_id=row,episode_s=float(env.episode_length_buf[row])*env.step_dt,
                bodies=list(contacts.body_names),obstacle_order=names,resolved_filter_labels=labels,
                obstacles={name:dict(position=env.scene[name].data.root_pos_w.torch[row].cpu().tolist(),
                    quaternion_xyzw=env.scene[name].data.root_quat_w.torch[row].cpu().tolist(),
                    size=env.cfg.obstacle_footprints[name].size) for name in names},
                contacts=[dict(body=contacts.body_names[b],obstacle=names[o],force_n=float(force[row,b,o])) for b,o in pairs],
                position=robot.data.root_link_pos_w.torch[row].cpu().tolist(),
                quaternion_xyzw=robot.data.root_link_quat_w.torch[row].cpu().tolist(),
                requested=env.command_manager.get_command('base_velocity')[row].cpu().tolist(),
                applied=env.action_manager.get_term('joint_pos').velocity_commands[row].cpu().tolist(),
                native_gait_command=getattr(env.action_manager.get_term('joint_pos'),'native_filtered',
                    env.action_manager.get_term('joint_pos').velocity_commands)[row].cpu().tolist(),
                measured_body_twist=torch.cat((robot.data.root_lin_vel_b.torch[row,:2],
                    robot.data.root_ang_vel_b.torch[row,2:3])).cpu().tolist(),
                preceding_response=list(reversed(response)),
                tof_age_s=float(sensor.sample_age[row]),
                delivered_tof=torch.nan_to_num(sensor.observation[row],nan=-1.,posinf=-1.,neginf=-1.).cpu().tolist(),
                ideal_tof=torch.nan_to_num(sensor.data.output[sensor.output_name].torch[row],nan=-1.,posinf=-1.,neginf=-1.).cpu().tolist(),
                ray_hits_world=torch.nan_to_num(sensor.ray_hits_w.torch[row],nan=-999.,posinf=-999.,neginf=-999.).cpu().tolist()))
        return collision
    cfg.terminations.obstacle_collision.func=audited
