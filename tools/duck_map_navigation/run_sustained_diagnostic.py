"""Queue sustained low-command checks after the official reference worker exits."""
from pathlib import Path
import json,os,subprocess,time


def main():
    p=Path(__file__).parent
    def save(phase,**kw):
        (p/'sustained-diagnostic-state.json').write_text(json.dumps(dict(phase=phase,updated_unix=time.time(),**kw)))
    save('waiting-for-reference-worker')
    deadline=time.monotonic()+7200
    while time.monotonic()<deadline:
        state=json.loads((p/'focus-reference-prefetch-state.json').read_text())
        if state['phase']=='complete':break
        time.sleep(10)
    else:raise TimeoutError('Official reference worker has not finished')
    commands=[[v,y,w] for v in [.015,.03,.075,.15] for y in [-.025,0.,.025] for w in [-.15,-.05,0.,.05,.15]]
    (p/'sustained-low-commands.json').write_text(json.dumps(commands))
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    args=['/home/tommywu/.local/bin/uv','run','python',str(p/'evaluate_sustained_response.py'),
        '--task','Duck1-Proven-Navigation-R9cIntegral10','--external_callback','isaac_proven_r9c.register',
        '--num_envs','240','--seconds','27','--episode-seconds','60','--eval-seed','82106',
        '--zero-residual','--probe-response','--probe-no-push','--probe-commands',str(p/'sustained-low-commands.json'),
        '--layout','open','--device','cuda:0','--out',str(p/'sustained-feedback/report.json'),'presets=backlash']
    with (p/'sustained-feedback.log').open('w') as log:
        proc=subprocess.Popen(args,cwd=p.parent/'IsaacLab',env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
        save('running',pid=proc.pid)
        code=proc.wait()
    save('complete' if code==0 else 'failed',returncode=code)


if __name__=='__main__':main()
