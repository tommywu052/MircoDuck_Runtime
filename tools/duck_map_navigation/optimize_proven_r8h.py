"""R8h official-field experiments, continuation, untouched-seed gate and videos."""
import argparse,hashlib,json,os,re,subprocess,time
from pathlib import Path
from train_proven_r8f import first_episodes


def rank(m):
    return (-m['falls'],m['safe']-2*m['collisions']+.25*m['held_1s'],m['safe'],-m['collisions'],m['held_1s'])


def main(reuse_completed_training=False):
    p=Path(__file__).parent;root=p.parent;repo=root/'IsaacLab';uv='/home/tommywu/.local/bin/uv'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(root),PYTHONUNBUFFERED='1')
    previous=json.loads((root/'proven-r8g-cross-20261211-090750/optimization-state.json').read_text())
    start=previous['selected']['model'];official=root/'official-published-navigation/navigation.pt'
    sha=lambda f:hashlib.sha256(Path(f).read_bytes()).hexdigest()
    frozen=sha(p/'duck1_proven_pair.pt')
    state=dict(pid=os.getpid(),deployment_ready=False,robot_commands_sent=0,commands=[],results={},
               frozen_pair_sha256=frozen,starting_upper_sha256=sha(start),changes=['goal approach ramp','lateral-response ablation','gyro yaw response ablation'],
               unchanged=['official obstacle layouts','official rewards/PPO','goal distance/radius','episode horizon','frozen gait weights','joint scales','motor parameters'])
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        f=p/'optimization-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'optimization-state.json')
    def run(label,args):
        assert sha(p/'duck1_proven_pair.pt')==frozen
        with (p/(label+'.log')).open('w') as log:
            proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
            state['commands'].append(args);save(label,child_pid=proc.pid)
            code=proc.wait()
        if code:raise RuntimeError(f'{label} failed: {code}')
        assert sha(p/'duck1_proven_pair.pt')==frozen
    def evaluate(label,task,model,seed=8195,layout='mixed',row=None,center=None):
        existing=p/label/'report.json'
        if row is None and existing.exists():
            report=json.loads(existing.read_text())
            if report['task']!=task or str(report['checkpoint'])!=str(model) or report['seed']!=seed:
                raise RuntimeError('Cached rollout contract differs: '+label)
            state['results'][label]=first_episodes(report);save(label+'-reused')
            return report
        args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task',task,'--num_envs','32',
              '--seconds','60.02','--episode-seconds','60','--eval-seed',str(seed),'--checkpoint',str(model),
              '--out',str(p/label/'report.json'),'--device','cuda:0']
        if task.startswith('IsaacContrib'):args+=['--command-profile','same-speed']
        else:args+=['--external_callback','isaac_proven_r8h.register' if 'R8h' in task else 'isaac_proven_r8g.register']
        if layout!='mixed':args+=['--layout',layout]
        if row is not None:
            args+=['--video','newton_gl','--video_interval','0','--video_length','3001','--review-frame-stride','5',
                   '--review-env-index',str(row),'--stop-after-review-episode','--review-camera-center',*[str(x) for x in center]]
        run(label,args+['presets=backlash'])
        report=json.loads((p/label/'report.json').read_text())
        if row is None:state['results'][label]=first_episodes(report)
        save(label+'-complete');return report
    try:
        save('waiting-response-diagnostics')
        while True:
            status=json.loads((p/'diagnostic-state.json').read_text())
            if status['phase']=='complete':break
            if status['phase']=='failed':raise RuntimeError('Response diagnostics failed')
            time.sleep(15)
        candidates=[]
        for suffix in ['Approach','NoLateral','Feedback','FeedbackNoLateral']:
            task='Duck1-Proven-Navigation-R8h'+suffix;label='development-'+suffix
            r=evaluate(label,task,start)
            candidates.append(dict(label=label,task=task,model=start,metrics=first_episodes(r)))
        selected=max(candidates,key=lambda x:rank(x['metrics']))
        parking_task=selected['task'].replace('R8h','R8hParking')
        r=evaluate('development-parking',parking_task,start)
        parking=dict(label='development-parking',task=parking_task,model=start,metrics=first_episodes(r))
        candidates.append(parking)
        handoff_task=parking_task.replace('Parking','Handoff')
        r=evaluate('development-handoff',handoff_task,start)
        candidates.append(dict(label='development-handoff',task=handoff_task,model=start,metrics=first_episodes(r)))
        # Arrival must include the requested parking fix. The boundary-capture
        # ablations remain references, not deployable/training winners merely
        # because their latched-entry metric is higher.
        selected=max((c for c in candidates if c['label'] in ('development-parking','development-handoff')),
                     key=lambda x:rank(x['metrics']))
        save('development-selected',development_choices=candidates,selected=selected)
        # The selected response contract is trained on the actual official mixed
        # obstacle task. No gait optimizer, altered geometry or relaxed success.
        experiment='duck1_nav_'+p.name.replace('-','_')
        if reuse_completed_training:
            log=(p/'train.log').read_text()
            iterations=re.findall(r'Learning iteration\s+(\d+)/(\d+)',log)
            finals=list((repo/'logs/rsl_rl'/experiment).glob('*/model_4397.pt'))
            if not iterations or iterations[-1]!=('4397','4398') or len(finals)!=1:
                raise RuntimeError('No unique completed 400-iteration training run to reuse')
            save('training-reused',completed_training_reused=True,final_training_checkpoint=str(finals[0]),
                 final_training_sha256=sha(finals[0]))
        else:
            run('train',[uv,'run','isaaclab','train','--task',selected['task'],'--external_callback','isaac_proven_r8h.register',
                '--rl_library','rsl_rl','--num_envs','1024','--max_iterations','400','--experiment_name',experiment,
                '--seed','71','--device','cuda:0','--visualizer','none','--checkpoint',start,'--no-resume_optimizer_state','presets=backlash'])
        models=sorted((repo/'logs/rsl_rl'/experiment).glob('*/model_*.pt'),key=lambda f:int(f.stem.split('_')[-1]))
        choices=[selected]
        for model in dict.fromkeys([models[len(models)//2],models[-1]]):
            label='development-'+model.stem;r=evaluate(label,selected['task'],model)
            choices.append(dict(label=label,task=selected['task'],model=str(model),metrics=first_episodes(r)))
        # Second development seed protects against selecting by one 32-case batch.
        for c in choices:
            label=c['label']+'-seed8196';r=evaluate(label,c['task'],c['model'],seed=8196)
            c['second_metrics']=first_episodes(r)
            c['combined']={k:c['metrics'][k]+c['second_metrics'][k] for k in ('n','safe','collisions','falls','boundaries','timeouts','held_1s')}
            c['combined']['success_rate']=c['combined']['safe']/c['combined']['n']
        best=max(choices,key=lambda x:rank(x['combined']))
        save('checkpoint-selected',checkpoint_candidates=choices,selected=best,checkpoint_sha256=sha(best['model']))
        comparisons=[];mixed=None
        for layout,seed in [('barrier',13011),('mixed',13012)]:
            a=evaluate('holdout-'+layout,best['task'],best['model'],seed,layout)
            b=evaluate('official-holdout-'+layout,'IsaacContrib-ObstacleAvoidance-Flat-MicroDuck',official,seed,layout)
            if a['initial_cases']!=b['initial_cases']:raise RuntimeError('Unmatched official/candidate initial cases')
            ca,cb=first_episodes(a),first_episodes(b)
            comparisons.append(dict(layout=layout,candidate=ca,official=cb,success_gap_pp=100*(ca['success_rate']-cb['success_rate']),
                passed=ca['success_rate']>=cb['success_rate']-.1 and ca['falls']==0 and ca['collisions']<=cb['collisions']))
            if layout=='mixed':mixed=a
        save('holdout-complete',comparisons=comparisons,simulation_gate_passed=all(c['passed'] for c in comparisons))
        rows={}
        for row in mixed['episode_results']:rows.setdefault(row['env_id'],row)
        chosen={}
        for label,predicate in [('success',lambda r:r['safe_arrival']),('collision',lambda r:r['collision']),
                                ('timeout',lambda r:not(r['safe_arrival'] or r['collision'] or r['fall'] or r.get('boundary',False)))]:
            ids=[i for i,r in rows.items() if predicate(r)]
            if ids:chosen[label]=min(ids)
        for label,row in chosen.items():
            startpos=mixed['initial_cases']['positions'][row];goal=mixed['initial_cases']['goals'][row]
            evaluate('replay-'+label,best['task'],best['model'],13012,'mixed',row,
                     [(startpos[0]+goal[0])/2,(startpos[1]+goal[1])/2,.15])
        save('complete',video_examples=chosen,next_step='Review actual replay outcomes. No hardware changes; failed gate forbids deployment.')
    except Exception as exc:
        save('failed',error=str(exc));raise


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--reuse-completed-training',action='store_true')
    main(parser.parse_args().reuse_completed_training)
