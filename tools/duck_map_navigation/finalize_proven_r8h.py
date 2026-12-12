"""Select the standing-history fix on development data, then verify held-out fields.

The primary runner continues independently. No robot access, gait training,
reward edits, altered geometry, or shortened evaluation horizons are allowed.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

from optimize_proven_r8h import rank
from train_proven_r8f import first_episodes


def main():
    p=Path(__file__).parent; root=p.parent; repo=root/'IsaacLab'
    uv='/home/tommywu/.local/bin/uv'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),
             DUCK1_TRAINING_DATA=str(root),PYTHONUNBUFFERED='1')
    state=dict(phase='waiting-development',results={},deployment_ready=False,
               robot_commands_sent=0,selection_rule='same two-development-seed rank; applied history breaks exact ties',
               heldout_seeds=[13011,13012],
               holdout_note='Shared fixed cases with the primary variant for a paired ablation; selection uses development scores only.')
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        f=p/'finalization-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'finalization-state.json')
    def evaluate(label,task,model,seed,layout='mixed',row=None,center=None):
        f=p/label/'report.json'
        if f.exists() and row is None:
            r=json.loads(f.read_text())
            assert (r['task'],r['checkpoint'],r['seed'])==(task,str(model),seed)
            return r
        args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task',task,
              '--num_envs','32','--seconds','60.02','--episode-seconds','60','--eval-seed',str(seed),
              '--checkpoint',str(model),'--out',str(f),'--device','cuda:0']
        args+=['--command-profile','same-speed'] if task.startswith('IsaacContrib') else ['--external_callback','isaac_proven_r8h.register']
        if layout!='mixed':args+=['--layout',layout]
        if row is not None:
            args+=['--video','newton_gl','--video_interval','0','--video_length','3001','--review-frame-stride','5',
                   '--review-env-index',str(row),'--stop-after-review-episode','--review-camera-center',*[str(x) for x in center]]
        with (p/(label+'.log')).open('w') as log:
            proc=subprocess.Popen(args+['presets=backlash'],cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
            save(label,child_pid=proc.pid);code=proc.wait()
        if code:raise RuntimeError(f'{label} failed: {code}')
        r=json.loads(f.read_text())
        if row is None:state['results'][label]=first_episodes(r)
        save(label+'-complete');return r
    try:
        save('waiting-development')
        while True:
            primary=json.loads((p/'optimization-state.json').read_text())
            if primary['phase']=='failed':raise RuntimeError(primary.get('error'))
            # Serialize our GPU jobs after the primary suite. Concurrent small
            # Newton rollouts were much slower on this shared WSL GPU host.
            if primary['phase']=='complete':break
            time.sleep(15)
        choices=[dict(c,history='zero') for c in primary['checkpoint_candidates']]
        task='Duck1-Proven-Navigation-R8hAppliedHandoffApproach'
        start=primary['starting_upper_sha256']
        original=next(c for c in choices if hashlib.sha256(Path(c['model']).read_bytes()).hexdigest()==start)
        # Only evaluate the corrected history on the starting and selected
        # checkpoint; do not choose weights using any holdout outcomes.
        for c in {x['model']:x for x in [original,primary['selected']]}.values():
            rows=[]
            for seed in [8195,8196]:
                key='start' if c['model']==original['model'] else Path(c['model']).stem.removeprefix('model_')
                rows.append(first_episodes(evaluate(f'applied-development-{key}-{seed}',task,c['model'],seed)))
            combined={k:sum(r[k] for r in rows) for k in ('n','safe','collisions','falls','boundaries','timeouts','held_1s')}
            combined['success_rate']=combined['safe']/combined['n']
            choices.append(dict(label='applied-'+Path(c['model']).stem,task=task,model=c['model'],
                                metrics=rows[0],second_metrics=rows[1],combined=combined,history='applied'))
        best=max(choices,key=lambda c:(rank(c['combined']),c['history']=='applied'))
        save('selected',selected=best,development_choices=choices,
             selected_sha256=hashlib.sha256(Path(best['model']).read_bytes()).hexdigest())
        if best['history']=='zero':
            # Same fixed selection/rank as the primary runner: its held-out
            # reports and videos qualify this exact task/checkpoint already.
            assert best['model']==primary['selected']['model']
            while True:
                primary=json.loads((p/'optimization-state.json').read_text())
                if primary['phase']=='failed':raise RuntimeError(primary.get('error'))
                if primary['phase']=='complete':break
                time.sleep(15)
            save('complete',comparisons=primary['comparisons'],simulation_gate_passed=primary['simulation_gate_passed'],
                 reused_primary=True,video_prefix='replay-',next_step='Review stop-tail limitations before any hardware proposal.')
            return
        comparisons=[];mixed=None
        for layout,seed in [('barrier',13011),('mixed',13012)]:
            a=evaluate('final-holdout-'+layout,best['task'],best['model'],seed,layout)
            b=evaluate('official-holdout-'+layout,'IsaacContrib-ObstacleAvoidance-Flat-MicroDuck',
                       root/'official-published-navigation/navigation.pt',seed,layout)
            assert a['initial_cases']==b['initial_cases']
            assert a['initial_scene']==b['initial_scene']
            ca,cb=first_episodes(a),first_episodes(b)
            comparisons.append(dict(layout=layout,candidate=ca,official=cb,
                success_gap_pp=100*(ca['success_rate']-cb['success_rate']),
                passed=ca['success_rate']>=cb['success_rate']-.1 and ca['falls']==0 and ca['collisions']<=cb['collisions']))
            if layout=='mixed':mixed=a
        save('holdout-complete',comparisons=comparisons,simulation_gate_passed=all(c['passed'] for c in comparisons))
        rows={}
        for r in mixed['episode_results']:rows.setdefault(r['env_id'],r)
        examples={}
        for label,predicate in [('success',lambda r:r['safe_arrival']),('collision',lambda r:r['collision']),
                                ('timeout',lambda r:not(r['safe_arrival'] or r['collision'] or r['fall'] or r.get('boundary',False)))]:
            ids=[i for i,r in rows.items() if predicate(r)]
            # Review actual obstacle navigation, preferring a scattered field.
            ids.sort(key=lambda i:(rows[i]['layout']!='scattered',rows[i]['layout']=='open',i))
            if ids:examples[label]=ids[0]
        for label,row in examples.items():
            pos=mixed['initial_cases']['positions'][row];goal=mixed['initial_cases']['goals'][row]
            evaluate('final-replay-'+label,best['task'],best['model'],13012,row=row,
                     center=[(pos[0]+goal[0])/2,(pos[1]+goal[1])/2,.15])
        save('complete',video_examples=examples,video_prefix='final-replay-',reused_primary=False,
             next_step='Review actual replay outcomes and stop-tail limitations. No hardware changes.')
    except Exception as exc:
        save('failed',error=str(exc));raise


if __name__=='__main__':main()
