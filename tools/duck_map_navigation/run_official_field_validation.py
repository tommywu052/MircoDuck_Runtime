"""Official Isaac field only. Never runs custom courses or deploys to Duck."""
import argparse
import json
import os
import re
from pathlib import Path
import subprocess
import time

p = argparse.ArgumentParser()
p.add_argument('--root', type=Path, required=True)
p.add_argument('--checkpoint', type=Path, required=True)
p.add_argument('--tag', default='r3')
args = p.parse_args()
if not re.fullmatch(r'r[0-9]+',args.tag):
    raise ValueError('tag must be r followed by digits')
root = args.root.resolve()
out = root / ('official-field-'+args.tag+'-diagnostic')
out.mkdir(exist_ok=True)
env = dict(os.environ, PYTHONPATH=str(root), DUCK1_TRAINING_DATA=str(root), PYTHONUNBUFFERED='1')
state = dict(pid=os.getpid(),checkpoint=str(args.checkpoint),deployment_ready=False,
             custom_scenes_deferred=True,robot_commands_sent=0,results=[])
def save(phase, **kw):
    state.update(phase=phase,updated_unix=time.time(),**kw)
    (out / 'pipeline.json').write_text(json.dumps(state,indent=2))

uv = '/home/tommywu/.local/bin/uv'
try:
    if not (root/'IsaacLab/assets/simready/source-manifest.json').exists():
        raise RuntimeError('Official assets not complete; do not substitute')
    save('audit')
    subprocess.run([uv,'run','python',str(root/'audit_official_field.py')],
                   cwd=root/'IsaacLab',env=env,check=True,timeout=120)
    cases = [
        ('mixed',32,60,6174,[]),
        ('barrier',32,60,6175,['--layout','barrier']),
        ('official-play',1,20,6173,['--official-play','--video','newton_gl',
                                   '--video_length','1000']),
    ]
    for name,num,seconds,seed,extra in cases:
        target = out/name
        target.mkdir(exist_ok=True)
        save('evaluating',case=name)
        command = [uv,'run',*(['--extra','video'] if '--video' in extra else []),
            'python',str(root/'evaluate_isaac_navigation.py'),
            '--task','Duck1-OfficialField-Navigation-v0',
            '--external_callback','isaac_official_field.register',
            '--num_envs',str(num),'--device','cuda:0','--visualizer','none',
            '--checkpoint',str(args.checkpoint),'--seconds',str(seconds),
            '--eval-seed',str(seed),'--out',str(target/'report.json'),*extra]
        with (target/'run.log').open('w') as log:
            result = subprocess.run(command,cwd=root/'IsaacLab',env=env,
                stdout=log,stderr=subprocess.STDOUT,timeout=1800)
        entry = dict(case=name,returncode=result.returncode,command=command)
        if (target/'report.json').exists():
            entry['report']=json.loads((target/'report.json').read_text())
        state['results'].append(entry)
        # A failed benchmark must stay visible; a render failure must not discard metrics.
        save('evaluating',case=name)
    save('diagnostic_complete_not_qualified')
except Exception as exc:
    save('failed',error=repr(exc))
    raise
