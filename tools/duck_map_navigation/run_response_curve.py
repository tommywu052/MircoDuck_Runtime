"""Dense open-field identification before any navigation continuation."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def main():
    p=Path(__file__).parent;repo=p.parent/'IsaacLab';uv='/home/tommywu/.local/bin/uv'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    state=dict(phase='starting',robot_commands_sent=0,deployment_ready=False,commands=[])
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        f=p/'curve-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'curve-state.json')
    try:
        grids={
            'native':[[v,0.,w] for v in [0.,.04,.08,.10,.12,.14,.16,.20,.25,.30]
                      for w in [-1.5,-1.,-.75,-.5,-.3,-.15,0.,.15,.3,.5,.75,1.,1.5]],
            'desired':[[v,0.,w] for v in [0.,.015,.03,.05,.075,.10,.15]
                       for w in [-.75,-.375,-.15,0.,.15,.375,.75]]}
        for name,grid in grids.items():(p/(name+'-commands.json')).write_text(json.dumps(grid))
        for label,task,grid in [('native-curve','Duck1-Proven-Navigation-R9NativeCurve','native'),
                                ('official-curve','IsaacContrib-ObstacleAvoidance-Flat-MicroDuck','desired')]:
            args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task',task,
                  '--num_envs',str(4*len(grids[grid])),'--seconds','15','--episode-seconds','60',
                  '--eval-seed','82101','--zero-residual','--probe-response','--probe-no-push',
                  '--probe-commands',str(p/(grid+'-commands.json')),'--layout','open',
                  '--out',str(p/label/'report.json'),'--device','cuda:0']
            if label=='native-curve':args+=['--external_callback','isaac_proven_r9.register']
            args+=['presets=backlash'];state['commands'].append(args)
            with (p/(label+'.log')).open('w') as log:
                proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
                save(label,child_pid=proc.pid)
                if proc.wait():raise RuntimeError(label+' failed')
        save('complete',frozen_pair_sha256=hashlib.sha256((p/'duck1_proven_pair.pt').read_bytes()).hexdigest())
    except Exception as exc:
        save('failed',error=str(exc));raise


if __name__=='__main__':main()
