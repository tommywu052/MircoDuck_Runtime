"""Offline selection, bounded PPO continuation, held-out evaluation and replay.

Keep the frozen gait and official task/reward definitions. Include the untrained
starting actor in checkpoint selection so continuation cannot silently replace
a better model. Development seeds never substitute for held-out gate results.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time
from train_proven_r8f import first_episodes


def rank(metrics):
    # Development ranking only. Deployment uses the explicit held-out gates.
    return (-metrics['falls'],metrics['safe']-2*metrics['collisions'],
            metrics['safe'],-metrics['collisions'],metrics['held_1s'])


def main():
    p=Path(__file__).parent;root=p.parent;repo=root/'IsaacLab'
    uv='/home/tommywu/.local/bin/uv'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),
             DUCK1_TRAINING_DATA=str(root),PYTHONUNBUFFERED='1')
    official=root/'official-published-navigation/navigation.pt'
    old=root/'proven-r8f-mass-near-20261128-173455'
    old_state=json.loads((old/'state.json').read_text());r8f=Path(old_state['checkpoint'])
    pair=p/'duck1_proven_pair.pt';sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
    frozen=sha(pair)
    state=dict(pid=os.getpid(),deployment_ready=False,robot_commands_sent=0,
               frozen_pair_sha256=frozen,commands=[],results={})
    def save(phase,**kwargs):
        state.update(phase=phase,updated_unix=time.time(),**kwargs)
        f=p/'optimization-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'optimization-state.json')
    def run(label,args):
        assert sha(pair)==frozen
        with (p/(label+'.log')).open('w') as log:
            proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
            state['commands'].append(args);save(label,child_pid=proc.pid)
            code=proc.wait()
        if code:raise RuntimeError(f'{label} failed: {code}')
        assert sha(pair)==frozen
    def evaluate(label,task,model,layout,seed,video_row=None,center=None):
        out=p/label/'report.json'
        args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task',task,
              '--num_envs','32','--seconds','60.02','--episode-seconds','60',
              '--eval-seed',str(seed),'--checkpoint',str(model),'--out',str(out),'--device','cuda:0']
        if task=='IsaacContrib-ObstacleAvoidance-Flat-MicroDuck':args+=['--command-profile','same-speed']
        else:args+=['--external_callback','isaac_proven_r8g.register' if 'R8g' in task else 'isaac_proven_r8f.register']
        if layout!='mixed':args+=['--layout',layout]
        if video_row is not None:
            args+=['--video','newton_gl','--video_length','3001','--video_interval','0','--review-env-index',str(video_row),
                   '--review-frame-stride','5','--stop-after-review-episode',
                   '--review-camera-center',*[str(x) for x in center]]
        run(label,args+['presets=backlash'])
        report=json.loads(out.read_text())
        if video_row is None:state['results'][label]=first_episodes(report)
        save(label+'-complete')
        return report
    try:
        save('waiting-transfer-diagnostics')
        deadline=time.monotonic()+7200
        while True:
            f=p/'transfer-state.json'
            status=json.loads(f.read_text()) if f.exists() else {}
            if status.get('phase')=='complete':break
            if status.get('phase')=='failed':raise RuntimeError('Transfer diagnostic failed')
            if time.monotonic()>deadline:raise TimeoutError('Transfer diagnostic exceeded two hours')
            time.sleep(10)
        choices=[]
        definitions=[('official-on-native-mixed','Duck1-Proven-Navigation-R8f',official),
                     ('official-transfer-mixed','Duck1-Proven-Navigation-R8g',official),
                     ('r8f-transfer-mixed','Duck1-Proven-Navigation-R8g',r8f)]
        for label,task,model in definitions:
            metric=first_episodes(json.loads((p/label/'report.json').read_text()))
            choices.append(dict(label=label,task=task,model=str(model),metrics=metric))
        choices.append(dict(label='r8f-native-baseline',task='Duck1-Proven-Navigation-R8f',
                            model=str(r8f),metrics=old_state['reports']['candidate-mixed-8195']))
        # Isolate forward gain from yaw gain; test both starting actors serially.
        for label,model in [('official-forward-mixed',official),('r8f-forward-mixed',r8f)]:
            r=evaluate(label,'Duck1-Proven-Navigation-R8gForward',model,'mixed',8195)
            choices.append(dict(label=label,task='Duck1-Proven-Navigation-R8gForward',model=str(model),metrics=first_episodes(r)))
        # This run tests a changed command contract. Do not silently spend
        # another continuation on the unchanged, already unsuccessful R8f recipe.
        # Unchanged cases remain recorded baselines, not transfer-training starts.
        chosen=max((c for c in choices if 'R8g' in c['task']),key=lambda c:rank(c['metrics']))
        save('selected-development-start',development_choices=choices,selected=chosen)
        if chosen['metrics']['falls'] or chosen['metrics']['safe']==0:
            raise RuntimeError('No usable frozen-gait starting point')
        experiment='duck1_nav_opt_'+p.name.replace('-','_')
        callback='isaac_proven_r8g.register' if 'R8g' in chosen['task'] else 'isaac_proven_r8f.register'
        # Official PPO settings retained, including reward, entropy and LR.
        run('train',[uv,'run','isaaclab','train','--task',chosen['task'],'--external_callback',callback,
            '--rl_library','rsl_rl','--num_envs','1024','--max_iterations','200',
            '--experiment_name',experiment,'--seed','61','--device','cuda:0','--visualizer','none',
            '--checkpoint',chosen['model'],'--no-resume_optimizer_state','presets=backlash'])
        models=sorted((repo/'logs/rsl_rl'/experiment).glob('*/model_*.pt'),key=lambda f:int(f.stem.split('_')[-1]))
        # Use the middle and final saved checkpoints plus the unchanged start.
        candidates=[chosen]
        selected_models=list(dict.fromkeys([models[len(models)//2],models[-1]]))
        for model in selected_models:
            label='development-'+model.stem
            r=evaluate(label,chosen['task'],model,'mixed',8195)
            candidates.append(dict(label=label,task=chosen['task'],model=str(model),metrics=first_episodes(r)))
        best=max(candidates,key=lambda c:rank(c['metrics']))
        save('selected-checkpoint',checkpoint_candidates=candidates,selected=best,checkpoint_sha256=sha(Path(best['model'])))
        comparisons=[];replay=None
        # Entirely fresh seeds: not used to choose gains or checkpoints.
        for layout,seed in [('barrier',12011),('mixed',12012)]:
            a=evaluate('holdout-'+layout,best['task'],best['model'],layout,seed)
            b=evaluate('official-holdout-'+layout,'IsaacContrib-ObstacleAvoidance-Flat-MicroDuck',official,layout,seed)
            ca,cb=first_episodes(a),first_episodes(b)
            comparisons.append(dict(layout=layout,candidate=ca,official=cb,
                success_gap_pp=100*(ca['success_rate']-cb['success_rate']),
                passed=ca['success_rate']>=cb['success_rate']-.1 and ca['falls']==0 and ca['collisions']<=cb['collisions']))
            if layout=='mixed':replay=a
        gate=all(c['passed'] for c in comparisons)
        save('heldout-evaluated',comparisons=comparisons,simulation_gate_passed=gate)
        rows={}
        for row in replay['episode_results']:rows.setdefault(row['env_id'],row)
        # A success and a failure, where available. Replays are new rollouts and
        # must be described as such, never as cameras from the evaluation run.
        examples=[]
        for wanted in (True,False):
            ids=[i for i,r in rows.items() if bool(r['safe_arrival'])==wanted]
            if ids:examples.append((('success' if wanted else 'failure'),min(ids)))
        for label,row in examples:
            start=replay['initial_cases']['positions'][row];goal=replay['initial_cases']['goals'][row]
            center=[(start[0]+goal[0])/2,(start[1]+goal[1])/2,.15]
            evaluate('replay-'+label,best['task'],best['model'],'mixed',12012,video_row=row,center=center)
        save('complete',simulation_gate_passed=gate,comparisons=comparisons,
             next_step='Review simulation evidence; hardware unchanged. Static/export validation remains required even if simulation passes.')
    except Exception as exc:
        save('failed',error=str(exc));raise


if __name__=='__main__':main()
