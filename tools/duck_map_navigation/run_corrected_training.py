"""Durable HD1910 walker adaptation -> official navigation -> qualification/video.

No robot connectivity. A failed gate records evidence and never produces a READY
deployment claim. Recipes retain upstream rewards/PPO and the backlash preset.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def select_navigation_checkpoint(candidates):
    """Select on validation episodes; qualification must use separate seeds."""
    if not candidates or any(c['completed_episodes'] <= 0 for c in candidates):
        raise ValueError('Each candidate needs completed validation episodes')
    def score(c):
        n=c['completed_episodes']
        return (c['completed_safe_goal_episodes']/n, -c['collision_events']/n,
                -c['fall_events']/n, -c['field_boundary_events']/n)
    return max(candidates, key=score)


def freeze_selected_walker(policy, evidence_path, destination):
    """Pin the explicitly selected export, including ONNX external tensor data.

    Known gait failures are evidence to retain, not a gate on obstacle training.
    """
    policy = Path(policy).resolve(strict=True)
    evidence = json.loads(Path(evidence_path).read_text())
    files = evidence['files']
    if policy.name != 'policy.pt' or not {'policy.pt', 'policy.onnx'} <= files.keys():
        raise ValueError('Expected the selected native/ONNX walker export')
    actual_files = {f.name for f in policy.parent.iterdir() if f.is_file()}
    if actual_files != set(files):
        raise ValueError('Walker export file set does not match selection evidence')
    for name, expected in files.items():
        if Path(name).name != name or name in ('.', '..') or digest(policy.parent/name) != expected:
            raise ValueError('Selected walker checksum mismatch: '+name)
    shutil.copytree(policy.parent, destination)
    for name, expected in files.items():
        if digest(destination/name) != expected:
            raise ValueError('Frozen walker checksum mismatch: '+name)
    return evidence


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--tag', default='r5')
    p.add_argument('--num-envs', type=int, default=4096)
    p.add_argument('--walker-iterations', type=int, default=500)
    p.add_argument('--walker-rounds', type=int, default=3)
    p.add_argument('--nav-iterations', type=int, default=3000)
    p.add_argument('--nav-seed', type=int, default=42)
    p.add_argument('--eval-seed-base', type=int, default=6174)
    p.add_argument('--nav-selection', type=Path,
                   help='Wait for completed validation selection, then resume its checkpoint with optimizer state')
    p.add_argument('--selected-walker', type=Path,
                   help='Train navigation directly with this fixed walker; no empty-field preflight or gait retraining')
    p.add_argument('--walker-evidence', type=Path,
                   help='Export hashes and prior gait assessment for the selected walker')
    p.add_argument('--official-baseline', type=Path,
                   help='Matched official-mixed-SEED/report.json and official-barrier-SEED/report.json baseline directory')
    p.add_argument('--detach', action='store_true')
    a = p.parse_args()
    if bool(a.selected_walker) != bool(a.walker_evidence):
        raise ValueError('Supply both --selected-walker and --walker-evidence')
    if not a.tag.isalnum() or min(a.num_envs, a.walker_iterations, a.walker_rounds, a.nav_iterations) < 1:
        raise ValueError('Invalid run parameters')
    root = a.root.resolve()
    job = root / ('corrected-training-' + a.tag)
    if a.detach:
        if job.exists():
            raise FileExistsError('Use a fresh tag; never overwrite an experiment')
        job.mkdir()
        command = [sys.executable, str(Path(__file__).resolve()), '--root', str(root), '--tag', a.tag,
                   '--num-envs', str(a.num_envs), '--walker-iterations', str(a.walker_iterations),
                   '--walker-rounds', str(a.walker_rounds), '--nav-iterations', str(a.nav_iterations),
                   '--nav-seed',str(a.nav_seed),'--eval-seed-base',str(a.eval_seed_base)]
        if a.nav_selection:
            command += ['--nav-selection',str(a.nav_selection.resolve())]
        if a.official_baseline:
            command += ['--official-baseline', str(a.official_baseline.resolve())]
        if a.selected_walker:
            command += ['--selected-walker', str(a.selected_walker.resolve()),
                        '--walker-evidence', str(a.walker_evidence.resolve())]
        with (job/'supervisor.log').open('w') as log:
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True)
        print(json.dumps(dict(pid=child.pid, state=str(job/'state.json'))))
        return
    job.mkdir(exist_ok=True)
    source = job/'source'
    source.mkdir(exist_ok=False)
    files = ['isaac_duck1_adapter.py', 'isaac_corrected_navigation.py', 'isaac_corrected_walking.py',
             'evaluate_isaac_navigation.py', 'export_rl_checkpoint.py', 'run_corrected_training.py',
             'audit_corrected_recipe.py', 'official_deployment_sim.py', 'annotate_goal_video.py',
             'relative_acceptance.py']
    for name in files:
        shutil.copy2(root/name, source/name)
    repo = root/'IsaacLab'
    uv = '/home/tommywu/.local/bin/uv'
    env = dict(os.environ, PYTHONPATH=str(source), DUCK1_TRAINING_DATA=str(root), PYTHONUNBUFFERED='1')
    state = dict(pid=os.getpid(), started_unix=time.time(), phase='preflight', robot_commands_sent=0,
                 deployment_ready=False, simulation_qualified=False, sources={n:digest(source/n) for n in files},
                 motor_sha256=digest(root/'motor.json'), commands=[], assessments=[])
    state['acceptance'] = dict(walker_safe_arrival_fraction=.9, walker_min_completed_episodes=32,
                               nav_official_relative_shortfall_percentage_points=10,
                               nav_official_baseline=str(a.official_baseline) if a.official_baseline else None,
                               walker_allowed_falls=0, walker_allowed_boundary_events=0,
                               official_arrival_tolerance_m=.2)
    state['navigation_budget'] = dict(num_envs=a.num_envs, iterations=a.nav_iterations,
                                      steps_per_env=24, transitions=a.num_envs*a.nav_iterations*24,seed=a.nav_seed)
    def save(phase, **extra):
        state.update(phase=phase, updated_unix=time.time(), **extra)
        temp = job/'state.tmp'
        temp.write_text(json.dumps(state, indent=2))
        temp.replace(job/'state.json')
    def run(label, argv, timeout=86400):
        state['commands'].append(dict(label=label, argv=argv))
        with (job/(label+'.log')).open('w') as log:
            child = subprocess.Popen(argv, cwd=repo, env=env, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT)
            save(label, child_pid=child.pid)
            try:
                code = child.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                child.terminate()
                try:
                    child.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                raise
            if code:
                raise RuntimeError(f'{label} returned {code}; inspect its log')
    def evaluate(label, *, checkpoint=None, seed=6174, layout=None, zero=False, video=False, variant=None):
        target = job/label
        target.mkdir(exist_ok=False)
        command = [uv, 'run', *(['--extra','video'] if video else []), 'python',
                   str(source/'evaluate_isaac_navigation.py'), '--task',
                   'IsaacContrib-ObstacleAvoidance-Flat-MicroDuck' if variant else 'Duck1-Corrected-Navigation-v1',
                   '--num_envs', '1' if video else '32', '--device', 'cuda:0', '--visualizer', 'none',
                   '--seconds', '20' if zero or video else '60', '--eval-seed', str(seed),
                   '--out', str(target/'report.json')]
        if variant:
            command += ['--adapter-variant', variant]
        else:
            command += ['--external_callback','isaac_corrected_navigation.register']
        if zero:
            command += ['--zero-residual']
        if checkpoint:
            command += ['--checkpoint',str(checkpoint)]
        if layout:
            command += ['--layout',layout]
        if video:
            command += ['--official-play','--video','newton_gl','--video_length','1000']
        command += ['presets=backlash']
        run(label, command, 1800)
        result = json.loads((target/'report.json').read_text())
        state['assessments'].append(dict(label=label, **{k:result[k] for k in (
            'goal_arrivals','completed_episodes','completed_safe_goal_episodes','collision_events','fall_events',
            'completed_retained_goal_episodes','completed_goal_held_1s_episodes') if k in result}))
        if video:
            clips=list((target/'videos').rglob('*.mp4'))
            if len(clips)!=1:raise RuntimeError('Expected one raw review video')
            run(label+'-annotate',[uv,'run','--with','opencv-python-headless','--with','pillow',
                '--with','imageio-ffmpeg','python',str(source/'annotate_goal_video.py'),
                '--report',str(target/'report.json'),'--video',str(clips[0]),'--out',str(target/'goal-review.mp4')],1800)
        save(label)
        return result
    def walker_pass(report):
        return (report['completed_safe_goal_episodes'] >= .9*report['completed_episodes']
                and report['completed_episodes'] >= 32 and report['fall_events'] == 0
                and report['collision_events'] == 0)
    def newest_model(experiment):
        models = list((repo/'logs/rsl_rl'/experiment).glob('*/model_*.pt'))
        if not models:
            raise RuntimeError('Training did not produce a checkpoint')
        return max(models, key=lambda p:p.stat().st_mtime)
    try:
        save('preflight')
        if not (repo/'assets/simready/source-manifest.json').exists():
            raise RuntimeError('Official assets are missing')
        subprocess.run(['git','diff','--quiet'], cwd=repo, check=True)
        env['DUCK1_VALIDATED_ADAPTER'] = 'hd_official_runtime'
        if not a.selected_walker:
            run('configuration-audit',[uv,'run','python',str(source/'audit_corrected_recipe.py')],120)
            shutil.copy2(repo/'corrected-recipe-audit.json',job/'configuration-audit.json')
        if a.selected_walker:
            frozen = job/'walker-selected'
            evidence = freeze_selected_walker(a.selected_walker, a.walker_evidence, frozen)
            (job/'walker-selection.json').write_text(json.dumps(evidence, indent=2))
            env['DUCK1_WALKER_EXPORT'] = str(frozen/'policy.pt')
            variant = 'hd_candidate_runtime'
            state['walker_selection'] = evidence
            state['gait_diagnostics'] = 'Independent; known failures do not gate navigation training'
        else:
            # First test the public walker with the actual HD1910 scaling/filter.
            good = []
            for seed in (6174, 6274):
                good.append(evaluate(f'public-hd-{seed}', layout='open', zero=True, seed=seed,
                                     variant='hd_official_runtime'))
            variant = 'hd_official_runtime'
            if not all(map(walker_pass, good)):
                checkpoints = list((repo/'.pretrained_checkpoints').rglob(
                    'IsaacContrib-Velocity-Rough-MicroDuck_backlash_newtonmjwarp_none_rsl_rl.pt'))
                if len(checkpoints) != 1:
                    raise RuntimeError('Published walking checkpoint is not uniquely identified')
                walking_checkpoint = checkpoints[0]
                qualified = False
                for turn in range(1, a.walker_rounds+1):
                    experiment = f'duck1_walker_{a.tag}_{turn}'
                    command = [uv,'run','isaaclab','train','--task','Duck1-Corrected-Walking-v1',
                               '--external_callback','isaac_corrected_walking.register','--rl_library','rsl_rl',
                               '--checkpoint',str(walking_checkpoint),'--no-resume_optimizer_state',
                               '--num_envs',str(a.num_envs),'--max_iterations',str(a.walker_iterations),
                               '--experiment_name',experiment,'--seed','42','--device','cuda:0',
                               '--visualizer','none','presets=backlash']
                    run(f'walker-train-{turn}',command)
                    walking_checkpoint = newest_model(experiment)
                    # Upstream play performs the native actor export, including normalization.
                    run(f'walker-export-{turn}',[uv,'run','--extra','video','isaaclab','play',
                        '--task','Duck1-Corrected-Walking-v1','--external_callback','isaac_corrected_walking.register',
                        '--rl_library','rsl_rl','--checkpoint',str(walking_checkpoint),'--num_envs','1',
                        '--visualizer','none','--video','newton_gl','--video_length','1','presets=backlash'],1800)
                    exported = walking_checkpoint.parent/'exported'
                    if not (exported/'policy.pt').exists():
                        raise FileNotFoundError(exported/'policy.pt')
                    frozen = job/f'walker-round-{turn}'
                    shutil.copytree(exported,frozen)
                    env['DUCK1_WALKER_EXPORT'] = str(frozen/'policy.pt')
                    variant = 'hd_candidate_runtime'
                    good = [evaluate(f'walker-{turn}-{seed}', layout='open', zero=True, seed=seed, variant=variant)
                            for seed in (6174,6274)]
                    if all(map(walker_pass,good)):
                        qualified = True
                        break
                if not qualified:
                    save('walker_not_qualified', reason='Do not train navigation over a failed velocity adapter')
                    return
            if variant == 'hd_official_runtime':
                public = list((repo/'.pretrained_checkpoints').rglob('exported/policy.pt'))
                if len(public) != 1:
                    raise RuntimeError('Public walker export is not uniquely identified')
                frozen = job/'walker-public'
                shutil.copytree(public[0].parent, frozen)
                env['DUCK1_WALKER_EXPORT'] = str(frozen/'policy.pt')
                variant = 'hd_candidate_runtime'
        env['DUCK1_VALIDATED_ADAPTER'] = variant
        if a.selected_walker:
            run('configuration-audit',[uv,'run','python',str(source/'audit_corrected_recipe.py')],120)
            shutil.copy2(repo/'corrected-recipe-audit.json',job/'configuration-audit.json')
        save('walker_selected' if a.selected_walker else 'walker_qualified',
             selected_adapter=variant, walker_export=env.get('DUCK1_WALKER_EXPORT'))
        experiment = f'duck1_navigation_{a.tag}'
        initial_model=None
        initial_iteration=0
        if a.nav_selection:
            save('awaiting_model_selection', selection_path=str(a.nav_selection))
            deadline=time.monotonic()+4*3600
            dependency_state=a.nav_selection.parent/'state.json'
            while time.monotonic()<deadline:
                if dependency_state.exists():
                    dependency=json.loads(dependency_state.read_text())
                    if dependency.get('phase')=='failed':
                        raise RuntimeError('Model validation failed: '+str(dependency.get('error')))
                    if dependency.get('phase')=='completed' and a.nav_selection.exists():break
                time.sleep(15)
            else:raise TimeoutError('Model selection did not complete within four hours')
            selection=json.loads(a.nav_selection.read_text())
            original=Path(selection['selected']['checkpoint']).resolve(strict=True)
            if not original.is_relative_to((repo/'logs/rsl_rl').resolve()):
                raise ValueError('Selected checkpoint must be from this training workspace')
            initial_iteration=int(original.stem.split('_')[-1])
            initial_model=job/'navigation-initial.pt'
            shutil.copy2(original,initial_model)
            if digest(original)!=digest(initial_model):raise ValueError('Initial checkpoint copy mismatch')
            shutil.copy2(a.nav_selection,job/'initial-selection.json')
            save('navigation_resume_prepared',initial_checkpoint=str(original),initial_iteration=initial_iteration,
                 initial_checkpoint_sha256=digest(initial_model),resume_optimizer_state=True,
                 experiment_hypothesis='Resume validated candidate with new seed and more official-field samples; preserve initial candidate against regression.')
        train_command=[uv,'run','isaaclab','train','--task','Duck1-Corrected-Navigation-v1',
            '--external_callback','isaac_corrected_navigation.register','--rl_library','rsl_rl',
            '--num_envs',str(a.num_envs),'--max_iterations',str(a.nav_iterations),
            '--experiment_name',experiment,'--seed',str(a.nav_seed),'--device','cuda:0',
            '--visualizer','none']
        if initial_model:train_command += ['--checkpoint',str(initial_model),'--resume_optimizer_state']
        run('navigation-train',train_command+['presets=backlash'])
        last_model = newest_model(experiment)
        available=sorted(last_model.parent.glob('model_*.pt'), key=lambda p:int(p.stem.split('_')[-1]))
        available=[p for p in available if int(p.stem.split('_')[-1]) > 0] or [last_model]
        models=list(dict.fromkeys([min(available,key=lambda p:abs(int(p.stem.split('_')[-1])-target))
                                  for target in (initial_iteration+a.nav_iterations/3,
                                                 initial_iteration+2*a.nav_iterations/3,
                                                 initial_iteration+a.nav_iterations-1)]))
        if initial_model:models.insert(0,initial_model)
        candidates=[]
        for candidate in models:
            validation=[evaluate(f'select-{candidate.stem}-{seed}',checkpoint=candidate,seed=seed)
                        for seed in (42421,42422)]
            candidates.append(dict(checkpoint=str(candidate), **{k:sum(r[k] for r in validation) for k in (
                'completed_episodes','completed_safe_goal_episodes','collision_events','fall_events','field_boundary_events')}))
        selected=select_navigation_checkpoint(candidates)
        model=Path(selected['checkpoint'])
        test_seeds=[a.eval_seed_base+i for i in (0,100,200)]
        (job/'checkpoint-selection.json').write_text(json.dumps(dict(candidates=candidates,selected=selected,
            selection_seeds=[42421,42422],qualification_seeds=test_seeds+[a.eval_seed_base+1],deployment_ready=False),indent=2))
        save('navigation_evaluation', checkpoint=str(model), checkpoint_sha256=digest(model))
        results = [evaluate(f'nav-mixed-{seed}', checkpoint=model, seed=seed) for seed in test_seeds]
        results.append(evaluate(f'nav-barrier-{a.eval_seed_base+1}', checkpoint=model, seed=a.eval_seed_base+1, layout='barrier'))
        qualified = False
        if a.official_baseline:
            from relative_acceptance import assess
            baseline = [json.loads((a.official_baseline/f'official-mixed-{seed}/report.json').read_text())
                        for seed in test_seeds]
            barrier = json.loads((a.official_baseline/f'official-barrier-{a.eval_seed_base+1}/report.json').read_text())
            state['official_relative_acceptance'] = {
                'mixed': assess(results[:-1], baseline), 'barrier': assess(results[-1:], [barrier])}
            qualified = all(r['safe_rate_criterion_met'] for r in state['official_relative_acceptance'].values())
        # Preserve representative video even on failure, with explicit failed status.
        state['position_hold_results'] = [dict(seed=r['seed'], completed=r['completed_episodes'],
                                              held_final_second=r['completed_goal_held_1s_episodes'],
                                              retained=r['completed_retained_goal_episodes'], falls=r['fall_events'])
                                         for r in results]
        videos = [evaluate(f'official-video-{layout}-{a.eval_seed_base-1}', checkpoint=model, seed=a.eval_seed_base-1,
                           layout=layout, video=True) for layout in ('barrier', 'slalom')]
        state['video_results'] = [dict(arrivals=v['goal_arrivals'], collisions=v['collision_events'],
                                      falls=v['fall_events']) for v in videos]
        if not qualified:
            save('navigation_not_qualified', reason=('Matched official baseline required to assess user relative criterion'
                 if not a.official_baseline else 'Below user authorized official-relative safe-arrival criterion'))
            return
        walker_onnx = Path(env['DUCK1_WALKER_EXPORT']).with_suffix('.onnx')
        if not walker_onnx.exists():
            raise FileNotFoundError(walker_onnx)
        run('navigation-export',[uv,'run','--with','onnxruntime','python',str(source/'export_rl_checkpoint.py'),
            '--checkpoint',str(model),'--out',str(job/'candidate/navigation'),'--walker',str(walker_onnx),
            '--goal-slow-distance','.5'],1800)
        shutil.copytree(walker_onnx.parent,job/'candidate/walker')
        shutil.copy2(root/'motor.json',job/'candidate/motor.json')
        manifest = dict(simulation_qualified=True, deployment_ready=False, robot_commands_sent=0,
                        walker_sha256=digest(walker_onnx), navigation_checkpoint_sha256=digest(model),
                        runtime=dict(walk_scale=.7, stand_scale=1., legs_alpha=.7, head_alpha=.5,
                                     walk_and_stand='same candidate walker export'),
                        official_arrival_tolerance_m=.2,
                        qualification_scope='User official-relative safe arrival only; hold/gait and hardware stages remain separate',
                        integration_validation='pending; existing localization/planner must be tested with this exact walker',
                        hardware_deployment='manual, pending user review')
        (job/'candidate/review-manifest.json').write_text(json.dumps(manifest,indent=2))
        save('official_simulation_qualified', simulation_qualified=True,
             next_step='Review video; verify full localization/planner/runtime integration before physical deployment',
             deployment_ready=False)
    except Exception as exc:
        save('failed', error=repr(exc))
        raise


if __name__ == '__main__':
    main()
