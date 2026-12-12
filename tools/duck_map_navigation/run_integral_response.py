"""Matched disturbed probes for bounded IMU integral response candidates."""
import json,os,subprocess,time
from pathlib import Path


def main():
    p=Path(__file__).parent;uv='/home/tommywu/.local/bin/uv';repo=p.parent/'IsaacLab'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    state=dict(phase='starting',robot_commands_sent=0,deployment_ready=False,results={})
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        f=p/'integral-response-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'integral-response-state.json')
    try:
        for suffix in ['05','10','20']:
            label='verify-integral'+suffix
            args=['nice','-n','10',uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task','Duck1-Proven-Navigation-R9cIntegral'+suffix,
                  '--num_envs','196','--seconds','15','--episode-seconds','60','--eval-seed','82102',
                  '--zero-residual','--probe-response','--probe-commands',str(p/'desired-commands.json'),
                  '--layout','open','--out',str(p/label/'report.json'),'--device','cuda:0',
                  '--external_callback','isaac_proven_r9c.register','presets=backlash']
            with (p/(label+'.log')).open('w') as log:
                proc=subprocess.Popen(args,cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
                save(label,child_pid=proc.pid)
                if proc.wait():raise RuntimeError(label+' failed')
            out=p/(label+'-metrics.json')
            code="from pathlib import Path;import json;from compare_response_curves import metrics;f=Path("+repr(str(p/label/'report.json'))+");r=metrics(json.loads(f.read_text()));Path("+repr(str(out))+").write_text(json.dumps(r,indent=2))"
            subprocess.run([uv,'run','python','-c',code],cwd=repo,env=env,check=True)
            state['results'][suffix]={k:v for k,v in json.loads(out.read_text()).items() if k!='summary'}
        save('complete')
    except Exception as exc:save('failed',error=str(exc));raise


if __name__=='__main__':main()
