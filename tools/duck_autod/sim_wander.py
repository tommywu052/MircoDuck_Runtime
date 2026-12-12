"""Real saved walking policy + MuJoCo contacts, encoder odometry and ray ToF.

The same goal picker runs on the board. Simulation uses the existing selected
goal physics harness; simulator XY is read only by rendering and scoring.
"""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'duck_map_navigation'))
from sim_official_navigation import Simulation, run
from wander import Wander


class WanderSimulation(Simulation):
    command_source = 'duck-autod shared picker + Pollen obstacle core + encoder odometry'

    def __init__(self, build, scenario, seed, seconds):
        super().__init__(build, [[.8, 0.]], 'detour' if scenario == 'furniture' else 'route')
        self.case = scenario
        self.picker = None
        self.seed = seed
        self.bouts = []
        self.pending_pick = True
        self.fault_started = None
        self.fault_commands = []
        self.stop_at = seconds-2.

    def render_frame(self, model, data, sensor, t):
        frame = super().render_frame(model, data, sensor, t)
        if self.case == 'tof_loss' and t >= 14.:
            frame['status'] = [0]*64
        return frame

    def step(self, model, data, step):
        # Reuse sensor/estimator/obstacle and selected-goal control without an
        # artificial first goal: wait at zero until the first estimated pose.
        if self.pending_pick and self.origin is None:
            self.settle_until = max(self.settle_until, 5.1)
        super().step(model, data, step)
        if step % 20 or self.origin is None:
            return
        t = float(data.time)
        if t >= self.stop_at:
            self.command = [0.,0.,0.]
            self.done = t >= self.stop_at+1.9
            return
        if self.picker is None:
            self.picker = Wander([0., 0.], radius=1.5, seed=self.seed)
        # Harness traces contain only encoder-derived control pose.
        pose = [*self.rows[-1]['estimate'], self.rows[-1]['yaw']] if self.rows else [0.,0.,0.]
        self.picker.visit(pose, t)
        if self.case == 'tof_loss' and t >= 16.:
            self.fault_commands.append(list(self.command))
        if self.pending_pick or (self.done and not self.failure):
            self.bouts.extend(self.results)
            goal = self.picker.pick(pose, self.grid, t)
            if goal is None:
                self.failure = 'no_safe_goal'
                self.command = [0.,0.,0.]
                self.done = True
                return
            self.goals = [goal]
            self.index = 0
            self.results = []
            self.controller = None
            self.done = False
            self.pending_arrival = False
            self.pending_pick = False
            self.settle_until = t+2.
            self.command = [0.,0.,0.]

    def close(self, out):
        self.bouts.extend(self.results)
        super().close(out)
        report = json.loads((out/'navigation.json').read_text())
        if report['failure'] == 'simulation_deadline':
            report['failure'] = None
        report.update(case=self.case, bouts=self.bouts, goals_arrived=len(self.bouts),
                      stop_reason=self.failure or 'session_complete',
                      tof_loss_translation_stopped=bool(self.fault_commands) and all(c[:2]==[0.,0.] for c in self.fault_commands),
                      shared_with_production='Wander.pick, Grid, GoalFollower, official obstacle core',
                      production_http_and_ownership_tested_here=False)
        summary = json.loads((out/'summary.json').read_text())
        report['pass'] = (not summary['fell'] and self.contact_count == 0 and
                          (report['tof_loss_translation_stopped'] and self.failure=='no_progress'
                           if self.case == 'tof_loss' else len(self.bouts)>=2 and self.failure is None))
        (out/'autod.json').write_text(json.dumps(report, indent=2))
        print(json.dumps({k:report[k] for k in ('case','pass','goals_arrived','contacts','failure','tof_loss_translation_stopped')}, indent=2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--build', type=Path, default=Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release'))
    p.add_argument('--scenario', choices=['room','furniture','tof_loss'], default='room')
    p.add_argument('--seconds', type=float, default=65)
    p.add_argument('--seed', type=int, default=7)
    a = p.parse_args()
    sim = WanderSimulation(a.build, a.scenario, a.seed, a.seconds)
    try:
        run(a.out, seconds=a.seconds, physics_hz=1000, feedback=sim, walk_start=5., walk_end=a.seconds, record=False)
    finally:
        if a.out.exists():
            sim.close(a.out)


if __name__ == '__main__':
    main()
