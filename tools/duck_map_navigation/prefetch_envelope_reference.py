"""Evaluate fixed official controls while continuation trains, after R9 releases GPU.

This never reads scores or selects checkpoints. The continuation driver later
checks/reuses the exact task/checkpoint/seed/count contract and compares scenes.
"""
import json
import os
from pathlib import Path
import subprocess
import time


def main():
    p=Path(__file__).parent;repo=p.parent/'IsaacLab';uv='/home/tommywu/.local/bin/uv'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    def save(phase,**kw):
        (p/'envelope-reference-prefetch-state.json').write_text(json.dumps(dict(phase=phase,updated_unix=time.time(),**kw)))
    save('waiting-for-focus-review')
    deadline=time.monotonic()+7200
    while time.monotonic()<deadline:
        state=json.loads((p/'focus-navigation-state.json').read_text())
        if state['phase']=='failed':raise RuntimeError('R9d development failed; inspect before allocating another GPU worker')
        if state['phase']=='complete':break
        time.sleep(10)
    else:raise TimeoutError('R9 did not release the worker slot')
    for layout,seed in [('barrier',19011),('mixed',19012)]:
        label='official-envelope-holdout-'+layout;out=p/label/'report.json'
        if out.exists():continue
        args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task','IsaacContrib-ObstacleAvoidance-Flat-MicroDuck',
            '--num_envs','128','--seconds','60.02','--episode-seconds','60','--eval-seed',str(seed),
            '--checkpoint',str(p.parent/'official-published-navigation/navigation.pt'),'--out',str(out),
            '--device','cuda:0','--command-profile','same-speed']
        if layout!='mixed':args+=['--layout',layout]
        with (p/(label+'.log')).open('w') as log:
            proc=subprocess.Popen(args+['presets=backlash'],cwd=repo,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
            save(label,pid=proc.pid)
            if proc.wait():raise RuntimeError(label+' failed')
    save('complete')


if __name__=='__main__':
    try:main()
    except Exception as exc:
        (Path(__file__).parent/'envelope-reference-prefetch-state.json').write_text(
            json.dumps(dict(phase='failed',error=str(exc),updated_unix=time.time())))
        raise
