"""Read existing R6 checkpoints in official fields; no training or robot commands."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import argparse

root = Path('/home/tommywu/duck_rl_navigation_20261125')
job = root/'r6-diagnostics'
repo = root/'IsaacLab'
checkpoint_dir = repo/'logs/rsl_rl/duck1_navigation_r6/2026-11-26_02-37-54'


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--deployment', action='store_true')
    parser.add_argument('--selection', action='store_true')
    args=parser.parse_args()
    if args.deployment and args.selection: raise ValueError('Select one diagnostic mode')
    job=root/('r6-selection-validation' if args.selection else
              'r6-deployment-diagnostics' if args.deployment else 'r6-diagnostics')
    job.mkdir(exist_ok=False)
    env = dict(os.environ, PYTHONPATH=str(job/'source'),
               DUCK1_TRAINING_DATA=str(root), DUCK1_VALIDATED_ADAPTER='hd_candidate_runtime',
               DUCK1_WALKER_EXPORT=str(root/'corrected-training-r6/walker-selected/policy.pt'),
               PYTHONUNBUFFERED='1')
    import shutil
    shutil.copytree(root/'corrected-training-r6/source', job/'source')
    evaluator='evaluate_isaac_navigation_deployment.py' if args.deployment else 'evaluate_isaac_navigation_diagnostic.py'
    shutil.copy2(root/evaluator, job/'source/evaluate_isaac_navigation.py')
    if args.deployment:
        shutil.copy2(root/'official_deployment_sim.py', job/'source/official_deployment_sim.py')
    state = dict(phase='starting', started=time.time(), reports=[], robot_commands_sent=0,
                 deployment_ready=False, scope=('Official cap/brake comparison' if args.deployment else 'Checkpoint comparison')
                 + ', official mixed layouts, seed 6374; diagnostic subset, not final qualification')
    def save():
        tmp=job/'state.tmp'
        tmp.write_text(json.dumps(state, indent=2))
        tmp.replace(job/'state.json')
    save()
    try:
        if args.selection:
            state['phase']='waiting_for_diagnostics'
            save()
            # Keep GPU-intensive tests sequential; this supervisor lives on cam.
            deadline=time.monotonic()+7200
            while time.monotonic()<deadline:
                phases=[json.loads((root/n/'state.json').read_text())['phase']
                        for n in ('r6-diagnostics','r6-deployment-diagnostics')]
                if all(p in ('completed','failed') for p in phases):break
                time.sleep(15)
            else:raise TimeoutError('Earlier diagnostics did not finish')
            state['scope']='60-second checkpoint validation on new seeds 7137/7237; no deployment qualification'
        cases=([(f'{name}-{seed}',model) for name,model in [('early',1000),('final',2999)] for seed in (7137,7237)]
               if args.selection else [('official-cap',2999),('official-brake',2999)] if args.deployment else
               [('final',2999), ('middle',2000), ('early',1000), ('zero',None)])
        for name, model in cases:
            state['phase']=name
            command=['/home/tommywu/.local/bin/uv','run','python',str(job/'source/evaluate_isaac_navigation.py'),
                     '--task','Duck1-Corrected-Navigation-v1','--external_callback','isaac_corrected_navigation.register',
                     '--num_envs','32','--device','cuda:0','--visualizer','none','--seconds','60' if args.selection else '20',
                     '--eval-seed',name.rsplit('-',1)[1] if args.selection else '6374','--out',str(job/name/'report.json')]
            command += ['--zero-residual'] if model is None else ['--checkpoint',str(checkpoint_dir/f'model_{model}.pt')]
            if args.deployment: command += ['--deployment-profile',name]
            command += ['presets=backlash']
            state['command']=command
            with (job/f'{name}.log').open('w') as log:
                p=subprocess.Popen(command,cwd=repo,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
                state['child_pid']=p.pid
                save()
                try:
                    code=p.wait(timeout=1800)
                except subprocess.TimeoutExpired:
                    p.terminate()
                    try:p.wait(timeout=30)
                    except subprocess.TimeoutExpired:p.kill();p.wait()
                    raise
            if code:raise RuntimeError(f'{name}: exit {code}')
            report=json.loads((job/name/'report.json').read_text())
            state['reports'].append(dict(label=name, **{k:report[k] for k in (
                'completed_episodes','completed_safe_goal_episodes','collision_events','fall_events','goal_arrivals')}))
            save()
        state['phase']='completed'
        if args.selection:
            from run_corrected_training import select_navigation_checkpoint
            candidates=[]
            for name,model in [('early',1000),('final',2999)]:
                reports=[json.loads((job/f'{name}-{seed}'/'report.json').read_text()) for seed in (7137,7237)]
                candidates.append(dict(checkpoint=str(checkpoint_dir/f'model_{model}.pt'), **{
                    k:sum(r[k] for r in reports) for k in ('completed_episodes','completed_safe_goal_episodes',
                    'collision_events','fall_events','field_boundary_events')}))
            selected=select_navigation_checkpoint(candidates)
            (job/'checkpoint-selection.json').write_text(json.dumps(dict(candidates=candidates,selected=selected,
                deployment_ready=False,scope='Validation selection only; requires fresh qualification'),indent=2))
            state['selected']=selected
    except Exception as exc:
        state.update(phase='failed',error=str(exc))
        raise
    finally:save()


if __name__=='__main__':main()
