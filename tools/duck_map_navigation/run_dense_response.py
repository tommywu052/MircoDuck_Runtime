"""Independent disturbed simulator check for the numerical map refinement."""
import json,os,subprocess,time
from pathlib import Path


def main():
    p=Path(__file__).parent;uv='/home/tommywu/.local/bin/uv';repo=p.parent/'IsaacLab'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    state=dict(phase='starting',robot_commands_sent=0,deployment_ready=False)
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        f=p/'dense-response-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'dense-response-state.json')
    try:
        args=['nice','-n','10',uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task','Duck1-Proven-Navigation-R9bDense',
              '--num_envs','196','--seconds','15','--episode-seconds','60','--eval-seed','82102',
              '--zero-residual','--probe-response','--probe-commands',str(p/'desired-commands.json'),
              '--layout','open','--out',str(p/'verify-dense/report.json'),'--device','cuda:0',
              '--external_callback','isaac_proven_r9b.register','presets=backlash']
        with (p/'verify-dense.log').open('w') as log:
            proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
            save('verify-dense',child_pid=proc.pid)
            if proc.wait():raise RuntimeError('Dense response simulation failed')
        code="from pathlib import Path;import json;from compare_response_curves import metrics;p=Path("+repr(str(p))+" );r=metrics(json.loads((p/'verify-dense/report.json').read_text()));(p/'dense-response-comparison.json').write_text(json.dumps(r,indent=2))"
        subprocess.run([uv,'run','python','-c',code],cwd=repo,env=env,check=True)
        save('complete')
    except Exception as exc:save('failed',error=str(exc));raise


if __name__=='__main__':main()
