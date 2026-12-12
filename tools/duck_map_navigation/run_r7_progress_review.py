"""Pinned interim evaluation/video alongside R7; never changes training or robot."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT=Path('/home/tommywu/duck_rl_navigation_20261125')
JOB=ROOT/'r7-progress-2700'
REPO=ROOT/'IsaacLab'
UV='/home/tommywu/.local/bin/uv'

def main():
    if '--worker' not in sys.argv:
        JOB.mkdir(exist_ok=False)
        with (JOB/'supervisor.log').open('w') as log:
            child=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--worker'],
                stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        print(json.dumps(dict(pid=child.pid,state=str(JOB/'state.json'))))
        return
    source=JOB/'source'
    shutil.copytree(ROOT/'corrected-training-r7/source',source)
    original=REPO/'logs/rsl_rl/duck1_navigation_r7/2026-11-27_00-16-14/model_2700.pt'
    checkpoint=JOB/'model_2700.pt'
    shutil.copy2(original,checkpoint)
    state=dict(phase='starting',started_unix=time.time(),checkpoint=str(original),
        checkpoint_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest(),assessments=[],
        scope='Interim model, not final R7 selection or deployment qualification',
        deployment_ready=False,robot_commands_sent=0)
    def save(phase,**extra):
        state.update(phase=phase,updated_unix=time.time(),**extra)
        temp=JOB/'state.tmp';temp.write_text(json.dumps(state,indent=2));temp.replace(JOB/'state.json')
    env=dict(os.environ,PYTHONPATH=str(source),DUCK1_TRAINING_DATA=str(ROOT),
        DUCK1_VALIDATED_ADAPTER='hd_candidate_runtime',PYTHONUNBUFFERED='1',
        DUCK1_WALKER_EXPORT=str(ROOT/'corrected-training-r7/walker-selected/policy.pt'))
    def run(label,cmd):
        with (JOB/(label+'.log')).open('w') as log:
            child=subprocess.Popen(cmd,cwd=REPO,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
            save(label,child_pid=child.pid)
            try:code=child.wait(timeout=3600)
            except subprocess.TimeoutExpired:
                child.terminate();child.wait(timeout=30);raise
            if code:raise RuntimeError(f'{label} exited {code}')
    try:
        for label,seed,layout,video in [('mixed-7137',7137,None,False),
                                     ('video-barrier-6173',6173,'barrier',True),
                                     ('video-slalom-6173',6173,'slalom',True)]:
            target=JOB/label;target.mkdir()
            cmd=[UV,'run',*(['--extra','video'] if video else []),'python',str(source/'evaluate_isaac_navigation.py'),
                '--task','Duck1-Corrected-Navigation-v1','--external_callback','isaac_corrected_navigation.register',
                '--num_envs','1' if video else '32','--device','cuda:0','--visualizer','none',
                '--seconds','20' if video else '60','--eval-seed',str(seed),
                '--checkpoint',str(checkpoint),'--out',str(target/'report.json')]
            if layout:cmd+=['--layout',layout]
            if video:cmd+=['--official-play','--video','newton_gl','--video_length','1000']
            run(label,cmd+['presets=backlash'])
            report=json.loads((target/'report.json').read_text())
            state['assessments'].append(dict(label=label,**{k:report[k] for k in (
                'completed_episodes','goal_arrivals','completed_safe_goal_episodes','collision_events','fall_events',
                'completed_retained_goal_episodes','completed_goal_held_1s_episodes')}))
            save(label)
            if video:
                clips=list((target/'videos').rglob('*.mp4'));assert len(clips)==1
                run(label+'-annotate',[UV,'run','--with','opencv-python-headless','--with','pillow',
                    '--with','imageio-ffmpeg','python',str(source/'annotate_goal_video.py'),
                    '--report',str(target/'report.json'),'--video',str(clips[0]),'--out',str(target/'goal-review.mp4')])
        save('completed')
    except Exception as exc:
        save('failed',error=repr(exc));raise

if __name__=='__main__':main()
