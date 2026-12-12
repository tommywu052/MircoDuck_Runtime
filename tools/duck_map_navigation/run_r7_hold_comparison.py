"""Bounded official-field baseline and stand-handoff ablation on cam."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path('/home/tommywu/duck_rl_navigation_20261125')
JOB = ROOT / 'r7-hold-comparison-20261127-v3'
REPO = ROOT / 'IsaacLab'
UV = '/home/tommywu/.local/bin/uv'


def main():
    if '--worker' not in sys.argv:
        JOB.mkdir(exist_ok=False)
        with (JOB / 'supervisor.log').open('w') as log:
            proc = subprocess.Popen([sys.executable, __file__, '--worker'], stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        print(json.dumps(dict(pid=proc.pid, state=str(JOB / 'state.json'))))
        return
    source = JOB / 'source'
    source.mkdir()
    for name in ['evaluate_isaac_navigation.py', 'isaac_duck1_adapter.py', 'isaac_corrected_navigation.py',
                 'official_deployment_sim.py', 'build_candidate_stand_handoff.py',
                 'annotate_goal_video.py', 'run_r7_hold_comparison.py']:
        shutil.copy2(ROOT / name, source / name)
    state = dict(phase='preparing', assessments=[], robot_commands_sent=0, deployment_ready=False,
                 sources={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir()},
                 acceptance=dict(metric='completed_safe_goal_episodes/completed_episodes',
                                 tolerance_percentage_points=10,
                                 interpretation='candidate >= official - 0.10; higher performance is not rejected',
                                 retention_and_falls_reported_separately=True))
    env = dict(os.environ, PYTHONPATH=str(source), DUCK1_TRAINING_DATA=str(ROOT),
               DUCK1_VALIDATED_ADAPTER='hd_candidate_runtime', PYTHONUNBUFFERED='1')
    walk = ROOT / 'corrected-training-r7/walker-selected/policy.pt'
    nav = ROOT / 'r7-predeployment-20261127/navigation-model3000.pt'
    stock = ROOT / 'official-published-navigation/navigation.pt'
    handoff = JOB / 'walker-with-stand.pt'

    def save(phase, **kw):
        state.update(phase=phase, updated_unix=time.time(), **kw)
        temp = JOB / 'state.tmp'
        temp.write_text(json.dumps(state, indent=2)); temp.replace(JOB / 'state.json')

    def run(label, cmd):
        with (JOB / (label + '.log')).open('w') as log:
            proc = subprocess.Popen(cmd, cwd=REPO, env=env, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT)
            save(label, child_pid=proc.pid)
            try:
                code = proc.wait(timeout=2400)
            except subprocess.TimeoutExpired:
                proc.terminate(); proc.wait(timeout=30); raise
            if code:
                raise RuntimeError(f'{label} exited {code}')

    try:
        subprocess.run(['git', 'diff', '--quiet'], cwd=REPO, check=True)
        run('build-handoff', [UV, 'run', 'python', str(source / 'build_candidate_stand_handoff.py'),
                             '--walk', str(walk), '--stand', str(ROOT / 'duck1_stand.pt'), '--out', str(handoff)])
        # Existing selected3000 qualification is immutable and uses the same evaluator defaults.
        for seed in [9274, 9374, 9474, 9275]:
            label = ('nav-barrier-' if seed == 9275 else 'nav-mixed-') + str(seed)
            old = ROOT / 'corrected-training-r7' / label / 'report.json'
            # The job's existing report directory is found explicitly, never guessed silently.
            if not old.exists():
                matches = list((ROOT / 'corrected-training-r7').rglob(label + '/report.json'))
                if len(matches) != 1:
                    raise FileNotFoundError(str(old))
                old = matches[0]
            target = JOB / ('candidate-' + label); target.mkdir()
            shutil.copy2(old, target / 'report.json')
            state.setdefault('reused', []).append(dict(path=str(old), sha256=hashlib.sha256(old.read_bytes()).hexdigest()))
        cases = [('original-open', False, False, 6174, 'open', 16, 20, True),
                 ('handoff-open', False, True, 6174, 'open', 16, 20, True),
                 ('official-mixed-9274', True, False, 9274, None, 32, 60, False),
                 ('handoff-mixed-9274', False, True, 9274, None, 32, 60, False),
                 ('official-mixed-9374', True, False, 9374, None, 32, 60, False),
                 ('official-mixed-9474', True, False, 9474, None, 32, 60, False),
                 ('official-barrier-9275', True, False, 9275, 'barrier', 32, 60, False)]
        for label, official, use_stand, seed, layout, n, seconds, zero in cases:
            env['DUCK1_WALKER_EXPORT'] = str(handoff if use_stand else walk)
            target = JOB / label
            cmd = [UV, 'run', 'python', str(source / 'evaluate_isaac_navigation.py'),
                   '--task', 'IsaacContrib-ObstacleAvoidance-Flat-MicroDuck' if official else 'Duck1-Corrected-Navigation-v1',
                   '--num_envs', str(n), '--device', 'cuda:0', '--visualizer', 'none',
                   '--seconds', str(seconds), '--eval-seed', str(seed), '--out', str(target / 'report.json')]
            cmd += ['--adapter-variant', 'stock'] if official else ['--external_callback', 'isaac_corrected_navigation.register']
            cmd += ['--zero-residual'] if zero else ['--checkpoint', str(stock if official else nav)]
            if layout:
                cmd += ['--layout', layout]
            run(label, cmd + ['presets=backlash'])
            report = json.loads((target / 'report.json').read_text())
            state['assessments'].append(dict(label=label, **{k: report[k] for k in (
                'completed_episodes', 'completed_safe_goal_episodes', 'collision_events', 'fall_events',
                'completed_retained_goal_episodes', 'completed_goal_held_1s_episodes')}))
            save(label)
        save('completed_review_required', child_pid=None)
    except Exception as exc:
        save('failed', error=repr(exc)); raise


if __name__ == '__main__':
    main()
