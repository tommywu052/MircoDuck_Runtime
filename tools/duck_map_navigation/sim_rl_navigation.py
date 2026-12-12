"""Saved Duck 1 walker + MuJoCo + contact odom/maploc + actual ONNX RL.

--interface-only explicitly uses zero residuals to test wiring. Its report and
video MUST NOT be used as evidence of trained RL obstacle avoidance.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

from sim_official_navigation import Simulation, run, mujoco, np, ROOT, inverse_apply, Rotation, NAMES
from rl_navigation import NavigationController, OnnxActor, continuous_target, Settings
from official_navigation import assessment, gate_command
from rl_obstacle_fixtures import COURSES, occupied, add_obstacles
from planner import Grid

BUILD = Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release')
CASES = {
    'straight': [[.5, 0.]],
    'route': [[.5, 0.], [1., .5], [0., 0.]],
    'detour': [[1., 0.]],
    'noise': [[.5, 0.], [1., .5], [0., 0.]],
    'restrained5': [[.7, 0.]],
    'turn_translation': [[.4, .4], [0., 0.]],
    # Isolate transport recovery from a near-wall unreachable destination.
    'pc_faults': [[.7, 0.]],
    'near_wall': [[1., 0.]],
    'sudden_obstacle': [[1., 0.]],
    'tof_delay': [[.7, 0.]],
    'cone': [[1.1,0.]],
    'obstacle_course': [[1.25,0.],[1.25,.8],[0.,0.]],
}


class RLPhysicsSimulation(Simulation):
    def __init__(self, actor, case, out, routing='direct', interface_only=False, slow_distance=.5):
        super().__init__(BUILD, CASES[case], 'pc_faults' if case == 'near_wall' else case, map_feedback=True)
        self.scenario = case
        self.actor, self.out, self.routing = actor, out, routing
        self.interface_only = interface_only
        self.nav = NavigationController(actor, Settings(slow_distance=slow_distance))
        self.command_source = 'Isaac goal controller + '+('ZERO residual interface test' if interface_only else 'ONNX RL')
        self.active_goal = None
        self.tof = None
        self.fixture = None
        self.video_states, self.video_metadata = [], []
        self.obstacles = COURSES.get(case,[])
        if self.obstacles:
            grid = dict(self.grid.data)
            cells=list(grid['cells'])
            for y in range(grid['height']):
                for x in range(grid['width']):
                    px=grid['origin'][0]+(x+.5)*grid['res_m']
                    py=grid['origin'][1]+(y+.5)*grid['res_m']
                    if any(occupied(item,px,py) for item in self.obstacles):
                        cells[y*grid['width']+x]='#'
            grid['cells']=''.join(cells)
            self.grid=Grid(grid)
        # Reject invalid fixtures before starting physics; failures must not be
        # mislabeled as a policy timeout in finally/close.
        if routing == 'astar':
            for goal in CASES[case]:
                if not self.grid.safe(goal):
                    self.core.close()
                    self.sensors.close()
                    raise ValueError('Invalid simulation fixture: goal lacks planned clearance')

    def configure_spec(self,spec):
        super().configure_spec(spec)
        add_obstacles(spec,mujoco,self.obstacles)
        if self.scenario == 'sudden_obstacle':
            body = spec.worldbody.add_body(name='rl-appearing-obstacle',mocap=True,pos=[.45,0.,-2.])
            body.add_geom(name='appearing-box',type=mujoco.mjtGeom.mjGEOM_BOX,size=[.08,.25,.25],group=0)

    def render_frame(self, model, data, sensor, t):
        frame = super().render_frame(model, data, sensor, t)
        # Keep capture time separate from transport delivery. Policy sensor age
        # and map pairing must include the injected 60 ms transport delay.
        frame['delivery_ns'] = frame['t_ns']
        frame['t_ns'] = round(t*1e9)
        return frame

    def step(self, model, data, step):
        t = float(data.time)
        if step == 0:
            self.body = model.body('trunk_base').id
            self.ids = np.array([model.joint(n).qposadr[0] for n in NAMES])
            self.dids = np.array([model.joint(n).dofadr[0] for n in NAMES])
            mujoco.mj_saveModel(model, str(self.out/'scene.mjb'), None)
        if self.scenario == 'sudden_obstacle':
            body_id = model.body('rl-appearing-obstacle').id
            data.mocap_pos[model.body_mocapid[body_id]] = [.45,0.,.25 if 8 <= t < 18 else -2.]
            mujoco.mj_forward(model,data)
        if self.scenario == 'restrained5' and 8 <= t < 13:
            if self.fixture is None:
                self.fixture = data.qpos[:2].copy()
            data.qpos[:2] = self.fixture
            data.qvel[:2] = 0
            mujoco.mj_forward(model, data)
        if self.scenario == 'turn_translation' and t > 5 and abs(self.command[2]) > .3:
            r = data.xmat[self.body].reshape(3, 3)
            data.qpos[:2] += r[:2, 1]*.03*model.opt.timestep
            mujoco.mj_forward(model, data)
        if step % 20:
            return
        r = data.xmat[self.body].reshape(3, 3)
        q = Rotation.from_matrix(r).as_quat()[[3, 0, 1, 2]].tolist()
        joints = np.insert(data.qpos[self.ids], 9, 0.).tolist()
        frame = self.frames.popleft() if self.frames and self.frames[0].get('delivery_ns', self.frames[0]['t_ns']) <= round(t*1e9) else None
        if frame is not None:
            self.tof = dict(mm=frame['distance_mm'], status=frame['status'], stamp=frame['t_ns']/1e9)
        initialize = t >= 5 and not self.initialized
        sensor = self.sensors.request(dict(joints=joints, quat=q, t_ns=round(t*1e9), frame=frame,
                                           commanded=any(self.command), initialize=initialize))
        if initialize:
            self.initialized = True
        self.map_events.extend(sensor['map_events'])
        od, yaw = sensor['position'], sensor['yaw']
        gravity = (r.T@np.array([0, 0, -1.])).tolist()
        state = dict(t_ns=round(t*1e9), head=joints[5:9], gravity=gravity,
                     trunk_height_m=od[2], pose=[od[0], od[1], yaw])
        if t-self.last_frame >= 1/15:
            self.frames.append(self.render_frame(model, data, sensor, t))
            self.last_frame = t
        obstacle = assessment(self.core.request(dict(samples=[state], current=state, frame=frame, model_front=True)))
        truth = data.xpos[self.body].copy()
        tilt = float(np.degrees(np.arccos(np.clip(r[2, 2], -1, 1))))
        if truth[2] < .055 or tilt > 60:
            self.failure, self.done, self.command = 'fall', True, [0., 0., 0.]
        for contact in data.contact:
            a, b = contact.geom1, contact.geom2
            if model.geom_type[a] != mujoco.mjtGeom.mjGEOM_PLANE and model.geom_type[b] != mujoco.mjtGeom.mjGEOM_PLANE:
                if (model.geom_group[a] == 0) != (model.geom_group[b] == 0):
                    self.contact_count += 1
        if t >= 5 and not self.done:
            if self.origin is None:
                self.origin = [od[0], od[1], yaw]
                self.truth_origin = [truth[0], truth[1], yaw]
            if sensor['map_pose'] is None:
                self.command = [0., 0., 0.]
                return
            mapped = sensor['map_pose']
            pose = [mapped['x'], mapped['y'], mapped['yaw']]
            if sensor.get('map_pose_frame') == 'simulation_world':
                pose = [*inverse_apply(self.origin, pose), pose[2]-self.origin[2]]
            truth_xy = inverse_apply(self.truth_origin, truth)
            if self.active_goal != self.index:
                self.nav.start(self.goals[self.index])
                self.active_goal = self.index
            velocity = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, self.body, velocity, 0)
            raw = dict(q=joints, dq=np.insert(data.qvel[self.dids], 9, 0.).tolist(),
                       gyro=(r.T@velocity[:3]).tolist(), grav=gravity, stamp=t)
            tof = dict(self.tof) if self.tof else dict(mm=[0]*64, status=[0]*64, stamp=-1.)
            if self.scenario == 'tof_delay' and 8 <= t < 13:
                tof['stamp'] -= .4
            target = continuous_target(self.grid, pose, self.goals[self.index])[0] if self.routing == 'astar' else None
            # 8-10 s late packets; 14-19 s PC disconnected. The held goal remains.
            fault = self.scenario == 'pc_faults' and (8 <= t < 10 or 14 <= t < 19)
            control = self.nav.step(pose, raw, tof, t, t, localization_ok=not fault, target=target)
            self.command = gate_command(control['command'], obstacle)
            self.nav.applied(self.command)
            self.pending_arrival = control['phase'] == 'settling'
            control['state'] = control['phase']
            self.rows.append(dict(t=t, estimate=pose[:2], truth=truth_xy, yaw=pose[2],
                                  goal=self.goals[self.index], command=self.command,
                                  control=control, obstacle=obstacle, tilt_deg=tilt, injected_pc_fault=fault,
                                  injected_tof_delay=self.scenario=='tof_delay' and 8 <= t < 13,
                                  injected_obstacle=self.scenario=='sudden_obstacle' and 8 <= t < 18))
            if control['terminal']:
                if control['phase'] == 'arrived':
                    self.results.append(dict(goal=self.goals[self.index], t=t, estimated=pose[:2], truth=truth_xy,
                                             estimated_error_m=math.dist(pose[:2], self.goals[self.index]),
                                             truth_error_m=math.dist(truth_xy, self.goals[self.index]),
                                             localization_error_m=math.dist(pose[:2], truth_xy)))
                    self.index += 1
                    if self.index == len(self.goals):
                        self.done = True
                else:
                    self.failure, self.done = control['phase'], True
            if step % 5000 == 0:
                print('RL SIM', round(t, 1), self.index, control['phase'], flush=True)
        if step % 40 == 0 or self.done:
            self.video_states.append(data.qpos.copy())
            self.video_metadata.append(dict(t=t, row=self.rows[-1] if self.rows else None,
                index=self.index, command=list(self.command), arrivals=len(self.results), contacts=self.contact_count,
                failure=self.failure, done=self.done, pending=self.pending_arrival,
                mocap=data.mocap_pos.tolist(), truth_origin=self.truth_origin))

    def close(self, out):
        super().close(out)
        np.savez_compressed(out/'recorded-states.npz', qpos=np.asarray(self.video_states))
        (out/'video-metadata.json').write_text(json.dumps(self.video_metadata))
        report = json.loads((out/'navigation.json').read_text())
        checks = {}
        if self.scenario in ('pc_faults','tof_delay'):
            flag = 'injected_pc_fault' if self.scenario=='pc_faults' else 'injected_tof_delay'
            injected = [r for r in self.rows if r[flag]]
            end = 19. if self.scenario=='pc_faults' else 13.
            checks = dict(fault_samples=len(injected),
                          zero_command_during_fault=bool(injected) and all(not any(r['command']) for r in injected),
                          resumed_same_goal=any(r['t']>end and any(r['command']) for r in self.rows))
        if self.scenario == 'sudden_obstacle':
            blocked = [r for r in self.rows if r['injected_obstacle'] and r['obstacle']['level']=='blocked']
            checks = dict(blocked_samples=len(blocked),
                          translation_stopped_when_blocked=bool(blocked) and all(not any(r['command'][:2]) for r in blocked),
                          first_blocked_s=blocked[0]['t'] if blocked else None,
                          resumed_after_removal=any(r['t']>18. and any(r['command'][:2]) for r in self.rows))
        report.update(controller='ZERO RESIDUAL INTERFACE TEST' if self.interface_only else 'Isaac Lab ONNX RL',
                      learned_avoidance_test=not self.interface_only, routing=self.routing,
                      model_sha256=getattr(self.actor, 'sha256', None),
                      goal_controller=vars(self.nav.settings),
                      fault_checks=checks,
                      physical_obstacles=self.obstacles,
                      obstacle_geometry_note='Procedural collision/raycast meshes; not official USD visual assets',
                      deployment_ready=False,
                      limitations=['Approximate motor/friction model; no hardware accuracy guarantee',
                                   'Uses contact odometry and ToF maploc; RGB feedback is not exercised'])
        (out/'navigation.json').write_text(json.dumps(report, indent=2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', type=Path)
    p.add_argument('--manifest', type=Path)
    p.add_argument('--interface-only', action='store_true')
    p.add_argument('--scenario', choices=CASES, default='route')
    p.add_argument('--routing', choices=['direct','astar'], default='direct')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--seconds', type=float, default=120.)
    p.add_argument('--video', action='store_true')
    p.add_argument('--slow-distance', type=float, default=.5)
    args = p.parse_args()
    if args.interface_only:
        if args.model:
            p.error('Choose a real model OR the explicit interface-only test')
        actor = lambda obs: np.zeros(3, np.float32)
    else:
        if not args.model:
            p.error('--model is required; there is no placeholder RL fallback')
        actor = OnnxActor(args.model, args.manifest)
    sim = RLPhysicsSimulation(actor, args.scenario, args.out, args.routing, args.interface_only, args.slow_distance)
    try:
        run(args.out, seconds=args.seconds, physics_hz=1000, feedback=sim, walk_start=5.,
            walk_end=args.seconds, record=False)
    except Exception as exc:
        sim.failure = 'simulation_exception: '+type(exc).__name__+': '+str(exc)
        raise
    finally:
        if args.out.exists():
            sim.close(args.out)
    if args.video:
        import video_official_navigation as video
        label = ('介面驗證：零殘差，未載入 RL 避障模型' if args.interface_only else
                 'RL 候選模型 · '+{'cone':'交通錐避障','obstacle_course':'紙箱＋交通錐三點導航'}.get(args.scenario,args.scenario)
                 +' · '+args.routing+' · 未通過部署驗證')
        video.CASES[args.scenario] = (CASES[args.scenario], args.seconds, True, label)
        video.render(args.out, args.scenario)


if __name__ == '__main__':
    main()
