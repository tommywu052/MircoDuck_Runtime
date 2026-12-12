"""Fresh-seed response and turn-reversal checks before obstacle continuation."""
import json,os,subprocess,time
from pathlib import Path


def main():
    p=Path(__file__).parent;uv='/home/tommywu/.local/bin/uv';repo=p.parent/'IsaacLab'
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    state=dict(phase='starting',robot_commands_sent=0,deployment_ready=False,results={})
    def save(phase,**kw):
        state.update(phase=phase,updated_unix=time.time(),**kw)
        f=p/'envelope-validation-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'envelope-validation-state.json')
    tasks=[('envelope-fresh','Duck1-Proven-Navigation-R9hTurnEnvelope','isaac_proven_r9h.register',False),
           ('envelope-transition','Duck1-Proven-Navigation-R9hTurnEnvelope','isaac_proven_r9h.register',True)]
    save('waiting-for-sustained-envelope')
    deadline=time.monotonic()+10800
    while time.monotonic()<deadline:
        f=p/'envelope-sustained-state.json'
        state_before=json.loads(f.read_text()) if f.exists() else {}
        if state_before.get('phase')=='complete':break
        if state_before.get('phase')=='failed':raise RuntimeError('Envelope sustained test failed')
        time.sleep(10)
    else:raise TimeoutError('Envelope sustained test not complete')
    try:
        for label,task,callback,transition in tasks:
            script='evaluate_transition_response.py' if transition else 'evaluate_isaac_navigation.py'
            args=['nice','-n','10',uv,'run','python',str(p/script),'--task',task,
                  '--num_envs','32' if transition else '196','--seconds','19' if transition else '15',
                  '--episode-seconds','60','--eval-seed','82104','--zero-residual','--probe-response',
                  '--layout','open','--out',str(p/label/'report.json'),'--device','cuda:0','--external_callback',callback]
            if not transition:args+=['--probe-commands',str(p/'desired-commands.json')]
            with (p/(label+'.log')).open('w') as log:
                proc=subprocess.Popen(args+['presets=backlash'],cwd=repo,env=env,stdout=log,stderr=subprocess.STDOUT)
                save(label,child_pid=proc.pid)
                if proc.wait():raise RuntimeError(label+' failed')
            out=p/(label+'-metrics.json')
            func='from analyze_transition_response import summarize as metrics' if transition else 'from compare_response_curves import metrics'
            code="from pathlib import Path;import json;"+func+";f=Path("+repr(str(p/label/'report.json'))+");r=metrics(json.loads(f.read_text()));Path("+repr(str(out))+").write_text(json.dumps(r,indent=2))"
            subprocess.run([uv,'run','python','-c',code],cwd=repo,env=env,check=True)
            state['results'][label]={k:v for k,v in json.loads(out.read_text()).items() if k!='summary'}
        save('complete')
    except Exception as exc:save('failed',error=str(exc));raise


if __name__=='__main__':main()
