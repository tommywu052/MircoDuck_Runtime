"""Fresh disturbed response cases; never used as navigation success scores."""
import json,os,subprocess,time
from pathlib import Path


def main():
    p=Path(__file__).parent;uv='/home/tommywu/.local/bin/uv';repo=p.parent/'IsaacLab'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    state=dict(phase='starting',robot_commands_sent=0,deployment_ready=False)
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw);f=p/'response-state.tmp'
        f.write_text(json.dumps(state,indent=2));f.replace(p/'response-state.json')
    try:
        for label,task in [('baseline','Duck1-Proven-Navigation-R8hHandoffApproach'),
                           ('calibrated','Duck1-Proven-Navigation-R9Calibrated'),
                           ('yaw','Duck1-Proven-Navigation-R9CalibratedYaw')]:
            args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task',task,
                  '--num_envs','196','--seconds','15','--episode-seconds','60','--eval-seed','82102',
                  '--zero-residual','--probe-response','--probe-commands',str(p/'desired-commands.json'),
                  '--layout','open','--out',str(p/('verify-'+label)/'report.json'),'--device','cuda:0',
                  '--external_callback','isaac_proven_r9.register' if 'R9' in task else 'isaac_proven_r8h.register','presets=backlash']
            with (p/('verify-'+label+'.log')).open('w') as log:
                proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
                save('verify-'+label,child_pid=proc.pid)
                if proc.wait():raise RuntimeError(label+' failed')
        save('complete')
    except Exception as exc:save('failed',error=str(exc));raise


if __name__=='__main__':main()
