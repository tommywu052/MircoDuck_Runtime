"""Evaluate published stock navigation against pinned Duck 1 R7, without retraining."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT=Path('/home/tommywu/duck_rl_navigation_20261125')
JOB=ROOT/'official-baseline-comparison'
REPO=ROOT/'IsaacLab'
UV='/home/tommywu/.local/bin/uv'

def main():
    if '--worker' not in sys.argv:
        JOB.mkdir(exist_ok=False)
        with (JOB/'supervisor.log').open('w') as log:
            child=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--worker'],
                stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        print(json.dumps(dict(pid=child.pid,state=str(JOB/'state.json'))));return
    source=JOB/'source';source.mkdir()
    for name in ['evaluate_isaac_navigation.py','isaac_duck1_adapter.py','isaac_corrected_navigation.py',
                 'official_deployment_sim.py','annotate_goal_video.py','run_official_baseline_comparison.py']:
        shutil.copy2(ROOT/name,source/name)
    stock=JOB/'official-navigation.pt';candidate=JOB/'r7-model-2700.pt'
    shutil.copy2(ROOT/'official-published-navigation/navigation.pt',stock)
    shutil.copy2(ROOT/'r7-progress-2700/model_2700.pt',candidate)
    shutil.copy2(ROOT/'official-published-navigation/download.json',JOB/'download.json')
    state=dict(phase='preflight',started_unix=time.time(),assessments=[],robot_commands_sent=0,
        deployment_ready=False,scope='Published stock full stack vs Duck1 R7; same eval seeds and evaluator',
        models={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [stock,candidate]},
        sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir()})
    env=dict(os.environ,PYTHONPATH=str(source),DUCK1_TRAINING_DATA=str(ROOT),
        DUCK1_VALIDATED_ADAPTER='hd_candidate_runtime',PYTHONUNBUFFERED='1',
        DUCK1_WALKER_EXPORT=str(ROOT/'corrected-training-r7/walker-selected/policy.pt'))
    def save(phase,**extra):
        state.update(phase=phase,updated_unix=time.time(),**extra)
        temp=JOB/'state.tmp';temp.write_text(json.dumps(state,indent=2));temp.replace(JOB/'state.json')
    def run(label,cmd):
        with (JOB/(label+'.log')).open('w') as log:
            child=subprocess.Popen(cmd,cwd=REPO,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
            save(label,child_pid=child.pid)
            try:code=child.wait(timeout=3600)
            except subprocess.TimeoutExpired:
                child.terminate();child.wait(timeout=30);raise
            if code:raise RuntimeError(f'{label} exited {code}')
    try:
        subprocess.run(['git','diff','--quiet'],cwd=REPO,check=True)
        state['upstream_head']=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip()
        # Prior R7 seed7137 used the same physics/evaluator settings; preserve it.
        old=ROOT/'r7-progress-2700/mixed-7137/report.json'
        target=JOB/'r7-mixed-7137';target.mkdir();shutil.copy2(old,target/'report.json')
        state['reused_report']=dict(path=str(old),sha256=hashlib.sha256(old.read_bytes()).hexdigest())
        cases=[('official-mixed-7137',True,7137,None,False,False),
               ('official-open-6174',True,6174,'open',True,False),
               ('r7-walker-open-6174',False,6174,'open',True,False),
               ('official-mixed-7237',True,7237,None,False,False),
               ('r7-mixed-7237',False,7237,None,False,False),
               ('official-video-barrier-6173',True,6173,'barrier',False,True),
               ('official-video-slalom-6173',True,6173,'slalom',False,True)]
        for label,is_stock,seed,layout,zero,video in cases:
            target=JOB/label;target.mkdir()
            cmd=[UV,'run',*(['--extra','video'] if video else []),'python',str(source/'evaluate_isaac_navigation.py'),
                '--task','IsaacContrib-ObstacleAvoidance-Flat-MicroDuck' if is_stock else 'Duck1-Corrected-Navigation-v1',
                '--num_envs','1' if video else ('16' if zero else '32'),'--device','cuda:0','--visualizer','none',
                '--seconds','20' if zero or video else '60','--eval-seed',str(seed),'--out',str(target/'report.json')]
            if is_stock:cmd+=['--adapter-variant','stock']
            else:cmd+=['--external_callback','isaac_corrected_navigation.register']
            if zero:cmd+=['--zero-residual']
            else:cmd+=['--checkpoint',str(stock if is_stock else candidate)]
            if layout:cmd+=['--layout',layout]
            if video:cmd+=['--official-play','--video','newton_gl','--video_length','1000']
            run(label,cmd+['presets=backlash'])
            report=json.loads((target/'report.json').read_text())
            state['assessments'].append(dict(label=label,**{k:report[k] for k in (
                'completed_episodes','goal_arrivals','completed_safe_goal_episodes','collision_events','fall_events',
                'completed_retained_goal_episodes','completed_goal_held_1s_episodes')}));save(label)
            if video:
                clips=list((target/'videos').rglob('*.mp4'));assert len(clips)==1
                run(label+'-annotate',[UV,'run','--with','opencv-python-headless','--with','pillow',
                    '--with','imageio-ffmpeg','python',str(source/'annotate_goal_video.py'),
                    '--report',str(target/'report.json'),'--video',str(clips[0]),'--out',str(target/'goal-review.mp4')])
        save('completed')
    except Exception as exc:
        save('failed',error=repr(exc));raise

if __name__=='__main__':main()
