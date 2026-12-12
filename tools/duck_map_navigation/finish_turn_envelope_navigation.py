"""Resume completed turn-envelope training: two independent evaluation workers, unchanged test contracts."""
import argparse,hashlib,json,os,subprocess,time,threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from train_proven_r8f import first_episodes
from optimize_proven_r8h import rank


def main(task,iterations):
    p=Path(__file__).parent;repo=p.parent/'IsaacLab';uv='/home/tommywu/.local/bin/uv'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    validation=json.loads((p/'envelope-validation-state.json').read_text())
    if validation['phase']!='complete' or any(v['falls'] or v.get('resets',0) for v in validation['results'].values()):
        raise RuntimeError('Feedback validation must finish without falls/resets before training')
    start=json.loads((p/'feedback-navigation-state.json').read_text())['selected'];digest=lambda f:hashlib.sha256(Path(f).read_bytes()).hexdigest()
    frozen={n:digest(p/n) for n in ['duck1_proven_pair.pt','native-gait-profile.json','duck1_mass800.usd','response-map.json',
        '../motor.json','gyro_response_control.py','isaac_proven_r9c.py','calibrated_native_command.py','isaac_proven_r9.py',
        'isaac_proven_r8h.py','isaac_proven_gait_adapter.py','proven_gait_sim.py','isaac_proven_r9g.py','planar_imu_yaw.py','isaac_proven_r9h.py']}
    lock=threading.RLock()
    state=dict(phase='starting',robot_commands_sent=0,deployment_ready=False,results={},commands=[],frozen_hashes=frozen,
               development_seeds=[8295,8296],barrier_development_seed=8297,heldout_seeds=[19011,19012],training_iterations=0,training_task=task,training_layout='official original mixed distribution')
    video=dict(phase='waiting',outputs=[])
    def save(phase,**kw):
        with lock:
            state.update(phase=phase,updated_unix=time.time(),**kw)
            for name,data in [('envelope-navigation-state',state),('envelope-video-state',video)]:
                f=p/(name+'.tmp');f.write_text(json.dumps(data,indent=2));f.replace(p/(name+'.json'))
    def run(label,args):
        for n,h in frozen.items():
            if digest(p/n)!=h:raise RuntimeError('Frozen input changed: '+n)
        with lock:state['commands'].append(args)
        with (p/(label+'.log')).open('w') as log:
            proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
            with lock:
                state.setdefault('active_jobs',{})[label]=proc.pid
                save(label,child_pid=proc.pid)
            code=proc.wait()
            with lock:
                state['active_jobs'].pop(label,None)
                save(label+'-exited')
            if code:raise RuntimeError(label+' failed')
    def record(label,report):
        with lock:state['results'][label]=first_episodes(report)
    def evaluate(label,selected_task,model,seed,layout='mixed',num=32,row=None,center=None):
        f=p/label/'report.json'
        if f.exists() and row is None:
            r=json.loads(f.read_text())
            if (r['task'],r['checkpoint'],r['seed'],r['num_envs'])!=(selected_task,str(model),seed,num):raise RuntimeError('Cached contract mismatch')
            record(label,r);save(label+'-reused')
            return r
        official=selected_task.startswith('IsaacContrib')
        args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task',selected_task,'--num_envs',str(num),
              '--seconds','60.02','--episode-seconds','60','--eval-seed',str(seed),'--checkpoint',str(model),
              '--out',str(f),'--device','cuda:0']
        args+=['--command-profile','same-speed'] if official else ['--external_callback','isaac_proven_r9h.register' if 'R9h' in selected_task else 'isaac_proven_r9c.register' if 'R9c' in selected_task else 'isaac_proven_r9.register' if 'R9' in selected_task else 'isaac_proven_r8h.register']
        if layout!='mixed':args+=['--layout',layout]
        if row is not None:args+=['--video','newton_gl','--video_interval','0','--video_length','3001','--review-frame-stride','5',
            '--review-env-index',str(row),'--stop-after-review-episode','--review-camera-center',*map(str,center)]
        run(label,args+['presets=backlash']);r=json.loads(f.read_text())
        if row is None:record(label,r)
        save(label+'-complete');return r
    def development(label,selected_task,model):
        with ThreadPoolExecutor(max_workers=2) as pool:
            rows=list(pool.map(lambda seed:first_episodes(evaluate(f'development-{label}-{seed}',selected_task,model,seed)),state['development_seeds']))
        combined={k:sum(x[k] for x in rows) for k in ['n','safe','collisions','falls','boundaries','timeouts','held_1s']}
        combined['success_rate']=combined['safe']/combined['n']
        return dict(label=label,task=selected_task,model=str(model),metrics=rows[0],second_metrics=rows[1],combined=combined)
    if not (p/'envelope-training-complete.json').exists():raise RuntimeError('Training must already be complete')
    if json.loads((p/'envelope-reference-prefetch-state.json').read_text())['phase']!='complete':raise RuntimeError('Reference worker must be complete before parallel evaluation')
    state.update(resumed_after_completed_training=True,evaluation_workers=2,
                 training_command_source=str(p/'envelope-sequential-driver-state.json'))
    try:
        save('development')
        candidates=[development('feedback-model_4400',start['task'],start['model']),development('envelope-before',task,start['model'])]
        warm=max((c for c in candidates if c['task']==task),key=lambda c:rank(c['combined']))
        task=warm['task']
        save('before-training',development_choices=candidates,training_start=warm)
        experiment='duck1_nav_r9h_envelope_20261212'
        marker=p/'envelope-training-complete.json'
        if marker.exists():
            trained=json.loads(marker.read_text())
            if (trained['task'],trained['start_sha256'],trained['iterations'])!=(task,digest(warm['model']),iterations):
                raise RuntimeError('Completed training contract differs; do not silently retrain or reuse')
            models=[Path(f) for f in trained['models']]
            if any(digest(f)!=trained['model_hashes'][str(f)] for f in models):raise RuntimeError('Trained checkpoint changed')
        else:
            logroot=repo/'logs/rsl_rl'/experiment;existing=set(logroot.glob('*'))
            run('envelope-train',[uv,'run','isaaclab','train','--task',task,'--external_callback','isaac_proven_r9h.register',
                '--rl_library','rsl_rl','--num_envs','1024','--max_iterations',str(iterations),'--experiment_name',experiment,
                '--seed','81','--device','cuda:0','--visualizer','none','--checkpoint',warm['model'],'--no-resume_optimizer_state','presets=backlash'])
            newruns=set(logroot.glob('*'))-existing
            if len(newruns)!=1:raise RuntimeError('Cannot uniquely identify this training run')
            models=sorted(next(iter(newruns)).glob('model_*.pt'),key=lambda f:int(f.stem.split('_')[-1]))
            if not models:raise RuntimeError('No completed checkpoint')
            marker.write_text(json.dumps(dict(task=task,start_sha256=digest(warm['model']),iterations=iterations,
                models=list(map(str,models)),model_hashes={str(f):digest(f) for f in models}),indent=2))
        state['training_iterations']=iterations
        if not models:raise RuntimeError('No completed checkpoint')
        first_iteration=int(models[0].stem.split('_')[-1]);last_iteration=int(models[-1].stem.split('_')[-1])
        targets=[first_iteration+(last_iteration-first_iteration)*fraction for fraction in [1/3,2/3,1.]]
        checkpoints=[min(models,key=lambda f:abs(int(f.stem.split('_')[-1])-target)) for target in targets]
        # Mixed sampling happened to contain only 2 barrier cases in 64 episodes.
        # Select using an additional barrier batch, never the qualification seeds.
        selectable=[candidates[0],warm]
        for model in dict.fromkeys(checkpoints):
            c=development('envelope-'+model.stem,task,model);candidates.append(c);selectable.append(c)
        def barrier(c):
            metrics=first_episodes(evaluate('development-barrier-'+c['label']+'-8297',
                c['task'],c['model'],8297,layout='barrier',num=32))
            with lock:c['barrier_metrics']=metrics
        with ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(barrier,selectable))
        control=development('official-selection','IsaacContrib-ObstacleAvoidance-Flat-MicroDuck',
            p.parent/'official-published-navigation/navigation.pt')
        control['barrier_metrics']=first_episodes(evaluate('development-official-barrier-8297',control['task'],
            control['model'],8297,layout='barrier',num=32))
        state['development_official_control']=control
        def balanced_rank(c):
            fields=[c['combined'],c['barrier_metrics']]
            refs=[control['combined'],control['barrier_metrics']]
            gaps=[m['success_rate']-r['success_rate'] for m,r in zip(fields,refs)]
            excess=[max(0.,(m['collisions']-r['collisions'])/m['n']) for m,r in zip(fields,refs)]
            passed=all(g>=-.1 and e==0. and m['falls']==0 for g,e,m in zip(gaps,excess,fields))
            return (passed,-sum(m['falls'] for m in fields),min(g-2*e for g,e in zip(gaps,excess)),min(gaps),sum(gaps))
        best=max(selectable,key=balanced_rank)
        save('selected',selected=best,development_choices=candidates,selected_sha256=digest(best['model']))
        comparisons=[];mixed=None
        for layout,seed in [('barrier',19011),('mixed',19012)]:
            a=evaluate('envelope-holdout-'+layout,best['task'],best['model'],seed,layout,num=128)
            b=evaluate('official-envelope-holdout-'+layout,'IsaacContrib-ObstacleAvoidance-Flat-MicroDuck',p.parent/'official-published-navigation/navigation.pt',seed,layout,num=128)
            if a['initial_cases']!=b['initial_cases'] or a['initial_scene']!=b['initial_scene']:raise RuntimeError('Unmatched scenes/start/goals')
            ca,cb=first_episodes(a),first_episodes(b)
            comparisons.append(dict(layout=layout,candidate=ca,official=cb,success_gap_pp=100*(ca['success_rate']-cb['success_rate']),
                passed=ca['success_rate']>=cb['success_rate']-.1 and ca['falls']==0 and ca['collisions']<=cb['collisions']))
            if layout=='mixed':mixed=a
        save('holdout-complete',comparisons=comparisons,simulation_gate_passed=all(c['passed'] for c in comparisons))
        rows={}
        for row in mixed['episode_results']:rows.setdefault(row['env_id'],row)
        for label,predicate in [('success',lambda r:r['safe_arrival']),('collision',lambda r:r['collision']),
                               ('timeout',lambda r:not(r['safe_arrival'] or r['collision'] or r['fall'] or r.get('boundary',False)))]:
            ids=[i for i,r in rows.items() if predicate(r)];ids.sort(key=lambda i:(rows[i]['layout']!='scattered',rows[i]['layout']=='open',rows[i]['t'] if label=='collision' else i))
            if not ids:continue
            row=ids[0];pos=mixed['initial_cases']['positions'][row];goal=mixed['initial_cases']['goals'][row];folder='envelope-replay-'+label
            r=evaluate(folder,best['task'],best['model'],19012,num=128,row=row,center=[(pos[0]+goal[0])/2,(pos[1]+goal[1])/2,.15])
            out=p/'envelope-review-videos'/(folder+'.mp4');out.parent.mkdir(exist_ok=True)
            run(folder+'-annotation',[uv,'run','--with','opencv-python-headless','--with','imageio-ffmpeg','--with','pillow',
                'python',str(p/'assemble_navigation_replay.py'),'--folder',str(p/folder),'--out',str(out),'--scene-crop','450','250','1450','900'])
            video['outputs'].append(dict(video=str(out),actual_replay_outcome=next(x for x in r['episode_results'] if x['env_id']==row)))
        video['phase']='complete';save('complete')
    except Exception as exc:video.update(phase='failed',error=str(exc));save('failed',error=str(exc));raise


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--task',default='Duck1-Proven-Navigation-R9hTurnEnvelope');parser.add_argument('--iterations',type=int,default=600)
    a=parser.parse_args();main(a.task,a.iterations)
