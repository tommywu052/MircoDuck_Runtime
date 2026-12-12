"""Persistent, bounded training -> export job on ssh cam. No robot connection."""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path)
    parser.add_argument('--official-field', action='store_true')
    parser.add_argument('--num-envs', type=int, default=256)
    parser.add_argument('--iterations', type=int, default=500)
    parser.add_argument('--detach', action='store_true')
    parser.add_argument('--tag', default='r2')
    args = parser.parse_args()
    root = args.root.resolve()
    if not re.fullmatch(r'r[0-9]+',args.tag):
        raise ValueError('Training tag must be r followed by digits')
    state_file = root/('training-job.json' if args.tag=='r2' else f'training-job-{args.tag}.json')
    if args.detach:
        if state_file.exists():
            state = json.loads(state_file.read_text())
            if state.get('status') in ('starting','training','exporting'):
                try:
                    os.kill(state['pid'],0)
                except ProcessLookupError:
                    pass
                else:
                    raise RuntimeError('A training supervisor is already running')
        argv = [sys.executable,str(Path(__file__).resolve()),'--root',str(root),
                '--iterations',str(args.iterations),'--tag',args.tag,'--num-envs',str(args.num_envs)]
        if args.checkpoint:
            argv += ['--checkpoint',str(args.checkpoint.resolve())]
        if args.official_field:
            argv += ['--official-field']
        with (root/'training-supervisor.log').open('a') as log:
            child = subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL,start_new_session=True)
        print(json.dumps(dict(supervisor_pid=child.pid,state=str(state_file))))
        return
    uv = '/home/tommywu/.local/bin/uv'
    repo = root/'IsaacLab'
    env = dict(os.environ,PYTHONPATH=str(root),DUCK1_TRAINING_DATA=str(root),PYTHONUNBUFFERED='1')
    state = dict(pid=os.getpid(),status='starting',started_unix=time.time(),iterations=args.iterations,tag=args.tag,
                 checkpoint=str(args.checkpoint) if args.checkpoint else None,
                 official_field=args.official_field,num_envs=args.num_envs,
                 deployment_ready=False,robot_commands_sent=0)
    def save(status,**extra):
        state.update(status=status,updated_unix=time.time(),**extra)
        temp = state_file.with_suffix('.tmp')
        temp.write_text(json.dumps(state,indent=2),encoding='utf-8')
        temp.replace(state_file)
    save('starting')
    (root/f'training-source-{args.tag}.py').write_bytes((root/'isaac_duck1_training.py').read_bytes())
    state['training_source_sha256'] = hashlib.sha256((root/'isaac_duck1_training.py').read_bytes()).hexdigest()
    if args.official_field:
        source = root/'isaac_official_field.py'
        (root/f'official-source-{args.tag}.py').write_bytes(source.read_bytes())
        state['official_source_sha256'] = hashlib.sha256(source.read_bytes()).hexdigest()
        subprocess.run([uv,'run','python',str(root/'audit_official_field.py')],cwd=repo,env=env,check=True)
    argv = [uv,'run','isaaclab','train','--rl_library','rsl_rl',
            '--task','Duck1-OfficialField-Navigation-v0' if args.official_field else 'Duck1-ToF-Navigation-v0',
            '--external_callback','isaac_official_field.register' if args.official_field else 'isaac_duck1_training.register',
            '--num_envs',str(args.num_envs),
            '--max_iterations',str(args.iterations),'--experiment_name','duck1_tof_rl_'+args.tag,
            '--run_name','official_field' if args.official_field else 'primitives_no_parallel_eval',
            '--no-resume_optimizer_state','--seed','20261125','--device','cuda:0','agent.save_interval=25']
    if args.checkpoint:
        argv += ['--checkpoint',str(args.checkpoint)]
    with (root/f'training-{args.tag}.log').open('w') as log:
        child = subprocess.Popen(argv,cwd=repo,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
        save('training',child_pid=child.pid,command=argv)
        code = child.wait()
    if code:
        save('failed',returncode=code,stage='training')
        return
    models = list((repo/('logs/rsl_rl/duck1_tof_rl_'+args.tag)).glob('*/model_*.pt'))
    if not models:
        save('failed',reason='No training checkpoint produced')
        return
    model = max(models,key=lambda p:p.stat().st_mtime)
    if args.official_field:
        save('evaluating_official_field',trained_checkpoint=str(model))
        evaluator = [sys.executable,str(root/'run_official_field_validation.py'),
                     '--root',str(root),'--checkpoint',str(model),'--tag',args.tag]
        with (root/f'official-validation-{args.tag}.log').open('w') as log:
            result = subprocess.run(evaluator,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
        save('trained_not_qualified' if result.returncode==0 else 'failed',
             validation_returncode=result.returncode,
             next_step='Review official field metrics and videos before custom scenarios or deployment')
        return
    out = root/f'trained-{args.tag}-export'
    save('exporting',trained_checkpoint=str(model))
    export = [uv,'run','--with','onnxruntime','python',str(root/'export_rl_checkpoint.py'),
              '--checkpoint',str(model),'--out',str(out),'--walker',str(root/'duck1_walk.onnx')]
    with (root/f'export-{args.tag}.log').open('w') as log:
        code = subprocess.run(export,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
    save('trained_not_qualified' if code==0 else 'failed',returncode=code,export=str(out),
         next_step='MuJoCo full-stack A*/direct comparison and fault tests; never auto-deploy')


if __name__ == '__main__':
    main()
