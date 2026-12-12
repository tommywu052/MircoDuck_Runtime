"""Bounded rollouts of the external task, using the pinned upstream launcher."""
import argparse
import json
import math
from pathlib import Path
import time

import warp as wp
wp.config.enable_backward = False

import torch
from rsl_rl.runners import OnPolicyRunner
from isaaclab.app import launch_simulation
from isaaclab.utils import to_dict
from isaaclab_tasks.utils import resolve_task_config
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
from isaaclab_rl.entrypoints.backends.train_rsl_rl import _parse_args
from isaaclab_rl.entrypoints.backends import cli_args_rsl_rl
from isaaclab_rl.entrypoints.common import (apply_env_overrides, create_isaaclab_env,
    pre_launch_video_config, apply_video_recording)


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--seconds', type=float, default=30.)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--zero-residual', action='store_true')
    p.add_argument('--onnx-model', type=Path,
                   help='Execute the deployment export and compare every action with the native checkpoint')
    p.add_argument('--eval-seed', type=int, default=20261126)
    p.add_argument('--episode-seconds', type=float,
                   help='Explicit matched evaluation horizon; does not change the trained policy')
    p.add_argument('--goal-distance',type=float)
    p.add_argument('--command-profile',choices=['unchanged','same-speed','native-residual','no-lateral','pad-forward'],default='unchanged')
    p.add_argument('--ideal-tof',action='store_true',help='Diagnostic only: disable sensor corruption, retaining geometry/FOV')
    p.add_argument('--audit-contacts',action='store_true')
    p.add_argument('--probe-response',action='store_true')
    p.add_argument('--probe-commands',type=Path,help='Optional JSON N x 3 command grid for response diagnostics only')
    p.add_argument('--probe-no-push',action='store_true',
                   help='Response diagnostic only: isolate stop handoff from external velocity pushes')
    p.add_argument('--review-env-index', type=int, default=0)
    p.add_argument('--review-camera-center', type=float, nargs=3)
    p.add_argument('--review-camera-offset', type=float, nargs=3, default=[3.,-3.,4.])
    p.add_argument('--review-camera-focal-length', type=float, default=12.)
    p.add_argument('--stop-after-review-episode', action='store_true')
    p.add_argument('--review-frame-stride', type=int, default=1)
    p.add_argument('--official-play', action='store_true', help='Use upstream play_mode unchanged')
    p.add_argument('--layout', choices=['open','barrier','scattered','balanced',
                                      'slalom','passage','corner','ring','blocked'])
    p.add_argument('--adapter-variant', help='Controlled hardware ablation; never changes the official task rewards')
    p.add_argument('--arrival-stand-policy', type=Path,
                   help='Evaluation-only explicit standing handoff after native goal capture')
    p.add_argument('--deployment-profile', choices=['training', 'official-cap', 'official-brake'], default='training')
    options, remainder = p.parse_known_args()
    if options.probe_commands and not options.probe_response:
        p.error('--probe-commands requires --probe-response')
    if options.onnx_model and options.zero_residual:
        p.error('--onnx-model requires an active trained navigation policy')
    if options.probe_no_push and not (options.probe_response and options.zero_residual and options.layout=='open'):
        p.error('--probe-no-push is only allowed for the open-layout zero-residual response diagnostic')
    args = _parse_args(remainder)
    # Review clips must retain the actual contact body/object, not infer a side
    # collision from pixels alone. This wraps the unchanged collision predicate.
    options.audit_contacts = options.audit_contacts or bool(getattr(args,'video',None)) or not options.probe_response
    cfg, agent = resolve_task_config(args.task,args.agent,play_mode=options.official_play)
    adapter_evidence = None
    if options.adapter_variant:
        from isaac_duck1_adapter import apply_adapter
        adapter_evidence = apply_adapter(cfg, options.adapter_variant)
    apply_env_overrides(args,cfg)
    if options.probe_no_push:
        cfg.events.push_robot=None
    if options.episode_seconds is not None:
        if not math.isfinite(options.episode_seconds) or options.episode_seconds <= 0:
            raise ValueError('Evaluation episode duration must be positive and finite')
        cfg.episode_length_s=options.episode_seconds
    agent = cli_args_rsl_rl.update_rsl_rl_cfg(agent,args)
    cfg.seed = options.eval_seed
    if options.layout:
        cfg.events.obstacle_field.params.update(layout=options.layout, layout_weights=None)
    if options.goal_distance is not None:
        if not math.isfinite(options.goal_distance) or options.goal_distance <= cfg.commands.base_velocity.destination_tolerance:
            raise ValueError('Goal distance must exceed the unchanged arrival radius')
        cfg.commands.base_velocity.destination_distance=options.goal_distance
    if options.command_profile != 'unchanged':
        cfg.commands.base_velocity.ranges.lin_vel_x=(0.,.15)
        cfg.commands.base_velocity.forward_min_speed=.15
        if options.command_profile=='same-speed':
            from navigation_ablation_profiles import match_official_speed
            match_official_speed(cfg)
        if options.command_profile=='native-residual':
            cfg.actions.joint_pos.velocity_limits=(.15,.05,.75)
        elif options.command_profile=='no-lateral':
            cfg.actions.joint_pos.max_lateral_ratio=0.
        elif options.command_profile=='pad-forward':
            cfg.commands.base_velocity.ranges.lin_vel_x=(0.,.3)
            cfg.commands.base_velocity.forward_min_speed=.3
            cfg.actions.joint_pos.native_velocity_limits=(.3,.05,.75)
    if options.ideal_tof:
        cfg.scene.head_tof.randomization.enabled=False
    if options.audit_contacts:
        from navigation_contact_audit import install_contact_audit
        install_contact_audit(cfg)
    if options.deployment_profile != 'training':
        from official_deployment_sim import install_profile
        install_profile(cfg, options.deployment_profile)
    if options.arrival_stand_policy:
        from arrival_stand_sim import install
        install(cfg, options.arrival_stand_policy)
    review_id=options.review_env_index
    if not 0 <= review_id < cfg.scene.num_envs:
        raise ValueError('Review environment index is outside the simulation batch')
    if options.review_camera_center:
        from isaaclab.visualizers import VisualizerCfg
        from isaaclab_visualizers.newton import NewtonGLBackendCfg
        x,y,z=options.review_camera_center
        cfg.sim.visualizer_cfgs=VisualizerCfg(backend=NewtonGLBackendCfg(),headless=True,
            eye=tuple(a+b for a,b in zip((x,y,z),options.review_camera_offset)),lookat=(x,y,z),
            visible_env_indices=[review_id],randomly_sample_visible_envs=False,
            focal_length=options.review_camera_focal_length)
    options.out.parent.mkdir(parents=True,exist_ok=True)
    pre_launch_video_config(cfg,args)
    if options.review_frame_stride < 1:
        raise ValueError('Review frame stride must be positive')
    if getattr(args,'video',None) and options.review_frame_stride > 1:
        cfg.sim.render_interval=cfg.decimation*options.review_frame_stride
        for recorder in cfg.video_recorders:
            recorder.frame_stride=options.review_frame_stride
            recorder.fps=round(1./(cfg.sim.dt*cfg.decimation*options.review_frame_stride))
    with launch_simulation(cfg,args):
        if getattr(args, 'video', None):
            apply_video_recording(cfg,str(options.out.parent),args,subdir='official-field',
                                  checkpoint_path=args.checkpoint)
        env = RslRlVecEnvWrapper(create_isaaclab_env(args.task,cfg,args,convert_marl_to_single_agent=False),clip_actions=1.)
        try:
            if options.zero_residual:
                policy = lambda obs:torch.zeros(env.num_envs,3,device=env.device)
            else:
                if not args.checkpoint:
                    raise ValueError('A trained checkpoint is required')
                runner = OnPolicyRunner(env,to_dict(agent),log_dir=None,device=agent.device)
                runner.load(args.checkpoint)
                policy = runner.get_inference_policy(device=env.device)
            export_check = None
            if options.onnx_model:
                import numpy as np
                import hashlib
                from rl_navigation import OnnxActor
                actor = OnnxActor(options.onnx_model, options.onnx_model.with_name('manifest.json'))
                if actor.manifest.get('checkpoint_sha256') != hashlib.sha256(Path(args.checkpoint).read_bytes()).hexdigest():
                    raise ValueError('ONNX export and native checkpoint do not match')
                native_policy = policy
                export_check = dict(model_sha256=actor.sha256, samples=0,
                                    maximum_absolute_error=0., tolerance=2e-5)
                def policy(observation):
                    reference = native_policy(observation).cpu().numpy()
                    inputs = torch.cat([observation['policy'], observation['tof']], dim=-1).cpu().numpy()
                    outputs = np.stack([actor(row) for row in inputs])
                    np.testing.assert_allclose(outputs, reference, atol=2e-5, rtol=2e-5)
                    error = float(np.max(np.abs(outputs-reference)))
                    export_check['samples'] += len(inputs)
                    export_check['maximum_absolute_error'] = max(export_check['maximum_absolute_error'], error)
                    return torch.from_numpy(outputs).to(env.device)
            obs = env.get_observations()
            raw = env.unwrapped
            robot = raw.scene['robot']
            # Record compiled masses before any episode reset. Total measured mass
            # alone does not identify the real robot's per-link distribution.
            nominal_mass = robot.data.default_mass.torch.detach().cpu()
            initial_mass = robot.data.body_mass.torch.detach().cpu()
            mass_audit = dict(
                body_names=robot.body_names,
                default_buffer_body_mass_kg=nominal_mass[0].tolist(),
                default_buffer_total_mass_kg=float(nominal_mass[0].sum()),
                default_buffer_note='Snapshot after startup randomization; not the authored nominal USD mass',
                initial_total_mass_kg=initial_mass.sum(dim=-1).tolist(),
                measured_duck1_total_mass_kg=.800,
                measurement_source='User scale measurement, reported 2026-11-29',
                measured_body_mass_distribution_available=False,
                robot_usd_path=getattr(cfg.scene.robot.spawn,'usd_path',None))
            command = raw.command_manager.get_term('base_velocity')
            response_probe = None
            if options.probe_response:
                if not options.zero_residual or options.layout != 'open':
                    raise ValueError('Response probe requires open layout and zero residual')
                from navigation_response_probe import ResponseProbe
                response_probe = ResponseProbe(raw,commands=json.loads(options.probe_commands.read_text()) if options.probe_commands else None)
            from isaaclab_tasks.contrib.microduck_obstacle.mdp.geometry import obstacle_point_clearances
            from isaaclab_tasks.contrib.microduck_obstacle.mdp.events import OBSTACLE_LAYOUT_NAMES
            clearance = obstacle_point_clearances(raw, command.destination_w[:,None,:], .12).amin(-1)[:,0]
            initial_cases=dict(positions=robot.data.root_link_pos_w.torch.cpu().tolist(),
                               goals=command.destination_w.cpu().tolist(),goal_clearance_m=clearance.cpu().tolist())
            initial_scene=dict(layout_codes=raw.microduck_obstacle_layout.cpu().tolist(),
                robot_quaternion_xyzw=robot.data.root_link_quat_w.torch.cpu().tolist(),
                obstacles={name:dict(position=raw.scene[name].data.root_pos_w.torch.cpu().tolist(),
                                     quaternion_xyzw=raw.scene[name].data.root_quat_w.torch.cpu().tolist())
                           for name in cfg.obstacle_footprints})
            invalid_goals = int((clearance < 0).sum())
            close_goals = int((clearance < .1).sum())
            last = robot.data.root_link_pos_w.torch.clone()
            distance = torch.zeros(env.num_envs,device=env.device)
            # Keep aggregate counters on-device; scalar CPU reads on every tick
            # serialize otherwise asynchronous simulation/inference work.
            episodes,collisions,falls,successes = (
                torch.zeros((),dtype=torch.long,device=env.device) for _ in range(4))
            safe_successes,boundaries = (
                torch.zeros((),dtype=torch.long,device=env.device) for _ in range(2))
            episode_arrived = torch.zeros(env.num_envs,dtype=torch.bool,device=env.device)
            reached = command.destination_reached.clone()
            steps = round(options.seconds/raw.step_dt)
            trace = []
            review_trace = []
            failure_events = []
            episode_results = []
            sensor = raw.scene['head_tof']
            tracking_error = torch.zeros(3, device=env.device)
            tracking_samples = torch.zeros((),dtype=torch.long,device=env.device)
            goal_tolerance = command.cfg.destination_tolerance
            retained_successes,held_successes = (
                torch.zeros((),dtype=torch.long,device=env.device) for _ in range(2))
            inside_duration = torch.zeros(env.num_envs, device=env.device)
            zero_steps = torch.zeros(env.num_envs, dtype=torch.long, device=env.device)
            zero_origin = robot.data.root_link_pos_w.torch[:, :2].clone()
            zero_windows = []
            started = time.monotonic()
            for k in range(steps):
                if response_probe:
                    response_probe.before(k*raw.step_dt)
                    obs = env.get_observations()
                # Capture before stepping: terminal steps automatically reset
                # the scene, so post-step poses cannot explain a fall.
                before_position = robot.data.root_link_pos_w.torch.clone()
                before_rotation = robot.data.root_link_quat_w.torch.clone()
                before_goal = command.destination_w.clone()
                before_reached = command.destination_reached.clone()
                before_request = command.command.clone()
                before_applied = raw.action_manager.get_term('joint_pos').velocity_commands.clone()
                before_layout = raw.microduck_obstacle_layout.clone()
                before_length = raw.episode_length_buf.clone()
                before_tof = sensor.observation.clone()
                before_sensor_age = sensor.sample_age.clone()
                before_obstacles = torch.stack([raw.scene[n].data.root_pos_w.torch.clone()
                                                for n in cfg.obstacle_footprints], dim=1)
                with torch.inference_mode():
                    actions = policy(obs)
                    obs,_,done,info = env.step(actions)
                if response_probe:
                    response_probe.after((k+1)*raw.step_dt,done)
                pos = robot.data.root_link_pos_w.torch.clone()
                delta = (pos[:,:2]-last[:,:2]).norm(dim=-1)
                distance += torch.where(done.bool(),0.,delta)
                last = pos
                successes += (command.destination_reached & ~reached).sum()
                reached = command.destination_reached.clone()
                episode_arrived |= reached
                episodes += done.sum()
                tm = raw.termination_manager
                collisions += tm.get_term('obstacle_collision').sum()
                falls += tm.get_term('fell_over').sum()
                boundary = tm.get_term('field_boundary')
                boundaries += boundary.sum()
                failed = tm.get_term('obstacle_collision') | tm.get_term('fell_over') | boundary
                preterminal_distance = (before_goal[:, :2]-before_position[:, :2]).norm(dim=-1)
                current_distance = (command.destination_w[:, :2]-pos[:, :2]).norm(dim=-1)
                endpoint_distance = torch.where(done.bool(), preterminal_distance, current_distance)
                # A reset exposes the previous pose, not another measured tick.
                # Do not count that last pre-reset sample twice in hold time.
                inside_duration = torch.where(done.bool(), inside_duration,
                    torch.where(current_distance <= goal_tolerance, inside_duration + raw.step_dt, 0.))
                safe_arrived = (episode_arrived | before_reached) & ~failed
                retained_successes += (done.bool() & safe_arrived & (endpoint_distance <= goal_tolerance)).sum()
                held_successes += (done.bool() & safe_arrived & (inside_duration >= 1.)).sum()
                for row in failed.nonzero().flatten().tolist():
                    failure_events.append(dict(
                        t=(k+1)*raw.step_dt, env_id=row,
                        fall=bool(tm.get_term('fell_over')[row]),
                        collision=bool(tm.get_term('obstacle_collision')[row]),
                        boundary=bool(boundary[row]),
                        had_reached_goal_before_step=bool(before_reached[row]),
                        requested_before_step=before_request[row].cpu().tolist(),
                        applied_before_step=before_applied[row].cpu().tolist(),
                        position_before_step=before_position[row].cpu().tolist(),
                        quaternion_xyzw_before_step=before_rotation[row].cpu().tolist(),
                        goal_distance_before_step=float((before_goal[row,:2]-before_position[row,:2]).norm()),
                        layout=OBSTACLE_LAYOUT_NAMES[int(before_layout[row])],
                        episode_seconds_before_step=float(before_length[row])*raw.step_dt,
                        tof_before_step=torch.nan_to_num(before_tof[row], nan=-1., posinf=-1., neginf=-1.).cpu().tolist(),
                        tof_age_before_step=float(before_sensor_age[row]),
                        obstacle_positions_before_step=dict(zip(cfg.obstacle_footprints, before_obstacles[row].cpu().tolist()))))
                for row in done.nonzero().flatten().tolist():
                    episode_results.append(dict(env_id=row, t=(k+1)*raw.step_dt,
                        layout=OBSTACLE_LAYOUT_NAMES[int(before_layout[row])],
                        reached=bool(episode_arrived[row] | before_reached[row]),
                        safe_arrival=bool((episode_arrived[row] | before_reached[row]) & ~failed[row]),
                        last_preterminal_distance_m=float(preterminal_distance[row]),
                        retained_inside_goal=bool(safe_arrived[row] & (endpoint_distance[row] <= goal_tolerance)),
                        final_inside_duration_s=float(inside_duration[row]),
                        collision=bool(tm.get_term('obstacle_collision')[row]),
                        fall=bool(tm.get_term('fell_over')[row]), boundary=bool(boundary[row])))
                safe_successes += (done.bool() & episode_arrived & ~failed).sum()
                episode_arrived[done.bool()] = False
                inside_duration[done.bool()] = 0.
                applied = raw.action_manager.get_term('joint_pos').velocity_commands
                stopped = (applied.abs().sum(-1) == 0) & ~done.bool()
                entering_stop = stopped & (zero_steps == 0)
                zero_origin[entering_stop] = pos[entering_stop, :2]
                zero_steps = torch.where(stopped, zero_steps + 1, 0)
                # First current pose is time zero; 251 samples span 5 s at 50 Hz.
                window_done = zero_steps == 1 + round(5. / raw.step_dt)
                for row in window_done.nonzero().flatten().tolist():
                    zero_windows.append(dict(env_id=row, t=(k+1)*raw.step_dt,
                        duration_s=(int(zero_steps[row])-1)*raw.step_dt,
                        displacement_m=float((pos[row, :2]-zero_origin[row]).norm()),
                        had_reached_goal=bool(command.destination_reached[row])))
                moving = (applied.abs().sum(-1) > .01) & ~done.bool()
                actual_twist = torch.cat((robot.data.root_lin_vel_b.torch[:, :2],
                                         robot.data.root_ang_vel_b.torch[:, 2:3]), -1)
                tracking_error += torch.where(moving[:,None],(actual_twist-applied).abs(),0.).sum(0)
                tracking_samples += moving.sum()
                if k % 50 == 0:
                    trace.append(dict(t=k*raw.step_dt, position=pos[0].cpu().tolist(),
                        root_link_quaternion_native=robot.data.root_link_quat_w.torch[0].cpu().tolist(),
                        goal=command.destination_w[0].cpu().tolist(),
                        requested=command.command[0].cpu().tolist(),
                        measured_body_twist=actual_twist[0].cpu().tolist(),
                        applied=raw.action_manager.get_term('joint_pos').velocity_commands[0].cpu().tolist()))
                if getattr(args, 'video', None):
                    # Retain every control tick for a verifiable review overlay.
                    review_trace.append(dict(t=(k+1)*raw.step_dt, position=pos[review_id].cpu().tolist(),
                        goal=command.destination_w[review_id].cpu().tolist(),goal_reached=bool(reached[review_id]),
                        reset=bool(done[review_id]),requested=command.command[review_id].cpu().tolist(),
                        applied=applied[review_id].cpu().tolist(),
                        native_gait_command=getattr(raw.action_manager.get_term('joint_pos'),'native_filtered',applied)[review_id].cpu().tolist(),
                        measured_body_twist=actual_twist[review_id].cpu().tolist(),
                        tof=torch.nan_to_num(sensor.observation[review_id],nan=-1.,posinf=-1.,neginf=-1.).cpu().tolist(),
                        tof_age_s=float(sensor.sample_age[review_id])))
                if k % 250 == 0:
                    print('EVAL',k,steps,flush=True)
                if options.stop_after_review_episode and bool(done[review_id]):
                    break
            episodes,collisions,falls,successes,safe_successes,boundaries,retained_successes,held_successes,tracking_samples = (
                int(value) for value in (episodes,collisions,falls,successes,safe_successes,boundaries,retained_successes,held_successes,tracking_samples))
            assert episodes==len(episode_results)
            assert collisions==sum(e['collision'] for e in episode_results)
            assert falls==sum(e['fall'] for e in episode_results)
            assert boundaries==sum(e['boundary'] for e in episode_results)
            report = dict(seconds=(k+1)*raw.step_dt,num_envs=env.num_envs,steps=k+1,
                          review_env_index=review_id,review_camera_center=options.review_camera_center,
                          review_camera_offset=options.review_camera_offset,
                          review_camera_focal_length=options.review_camera_focal_length,
                          inference_backend='onnx' if options.onnx_model else 'native',
                          export_action_parity=export_check,
                          checkpoint=args.checkpoint,zero_residual=options.zero_residual,
                          completed_episodes=episodes,goal_arrivals=successes,collision_events=collisions,
                          completed_safe_goal_episodes=safe_successes,field_boundary_events=boundaries,
                          completed_retained_goal_episodes=retained_successes,
                          completed_goal_held_1s_episodes=held_successes,
                          goal_tolerance_m=goal_tolerance,
                          goal_metric_note='Official safe arrival is a latched entry; retained/held metrics additionally check the last pre-reset pose (one control step before reset).',
                          safe_goal_episode_fraction=safe_successes/max(episodes,1),
                          fall_events=falls,mean_travel_m=float(distance.mean()),
                          initial_goals_inside_footprint=invalid_goals,
                          initial_goals_clearance_below_10cm=close_goals,
                          minimum_initial_goal_clearance_m=float(clearance.min()),
                          seed=options.eval_seed,layout=cfg.events.obstacle_field.params['layout'],
                          layout_weights=cfg.events.obstacle_field.params.get('layout_weights'),
                          task=args.task,episode_length_s=cfg.episode_length_s,
                          goal_distance_m=cfg.commands.base_velocity.destination_distance,
                          command_profile=options.command_profile,ideal_tof=options.ideal_tof,
                          tof_minimum_distance_m=cfg.scene.head_tof.randomization.minimum_distance,
                          resolved_command_contract=dict(
                              request_forward_range=cfg.commands.base_velocity.ranges.lin_vel_x,
                              minimum_forward_request=cfg.commands.base_velocity.forward_min_speed,
                              request_yaw_range=cfg.commands.base_velocity.ranges.ang_vel_z,
                              residual_velocity_limits=cfg.actions.joint_pos.velocity_limits,
                              native_velocity_limits=getattr(cfg.actions.joint_pos,'native_velocity_limits',None),
                              native_transfer_gain=getattr(cfg.actions.joint_pos,'native_transfer_gain',(1.,1.,1.)),
                              native_input_cap=(raw.action_manager.get_term('joint_pos').native_command_cap.detach().cpu().tolist()
                                  if hasattr(raw.action_manager.get_term('joint_pos'),'native_command_cap') else None),
                              standing_history=('applied_target' if getattr(cfg.actions.joint_pos,'applied_history_on_stand',False)
                                  else 'zero' if getattr(cfg.actions.joint_pos,'reset_history_on_stand',False) else 'preserved'),
                              goal_command_class=type(command).__name__,
                              response_map_sha256=getattr(raw.action_manager.get_term('joint_pos'),'response_map_sha256',None),
                              maximum_lateral_ratio=cfg.actions.joint_pos.max_lateral_ratio),
                          initial_cases=initial_cases,initial_scene=initial_scene,contact_audit=getattr(raw,'navigation_contact_audit',[]),
                          response_probe=response_probe.report() if response_probe else None,
                          response_probe_external_push_disabled=options.probe_no_push,
                          external_push_contract=(dict(
                              interval_range_s=cfg.events.push_robot.interval_range_s,
                              velocity_range=cfg.events.push_robot.params.get('velocity_range'))
                              if cfg.events.push_robot is not None else None),
                          official_play_mode=options.official_play,
                          deployment_profile=options.deployment_profile,
                          arrival_stand_policy=str(options.arrival_stand_policy) if options.arrival_stand_policy else None,
                          deployment_brake_step_fraction=(
                              getattr(raw.action_manager.get_term('joint_pos'), 'deployment_brake_steps', 0)
                              / max(getattr(raw.action_manager.get_term('joint_pos'), 'deployment_total_steps', 0), 1)),
                          adapter=adapter_evidence,
                          moving_twist_mae=(tracking_error/max(tracking_samples,1)).cpu().tolist(),
                          joint_names=robot.joint_names,
                          mass_audit=mass_audit,
                          joint_armature=robot.data.joint_armature.torch[0].cpu().tolist(),
                          source_assets={name:dict(type=type(getattr(cfg.scene,name).spawn).__name__,
                              usd_path=getattr(getattr(cfg.scene,name).spawn,'usd_path',None))
                              for name in cfg.obstacle_footprints},
                          wall_seconds=time.monotonic()-started,trace=trace,review_trace=review_trace,
                          zero_command_five_second_windows=zero_windows,
                          failure_events=failure_events,episode_results=episode_results,deployment_ready=False)
            options.out.parent.mkdir(parents=True,exist_ok=True)
            options.out.write_text(json.dumps(report,indent=2),encoding='utf-8')
            print(json.dumps({k:v for k,v in report.items() if k not in ('trace','review_trace','failure_events','episode_results')},indent=2))
        finally:
            env.close()


if __name__ == '__main__':
    main()
