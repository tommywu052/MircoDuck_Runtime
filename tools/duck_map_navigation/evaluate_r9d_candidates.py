"""Development-only ablation: measured response + residual braking + IMU yaw."""
from pathlib import Path
import json,os,subprocess,time
from train_proven_r8f import first_episodes


def main():
    p=Path(__file__).parent;uv='/home/tommywu/.local/bin/uv'
    selected=json.loads((p/'navigation-state.json').read_text())['selected']
    env=dict(os.environ,PYTHONPATH=str(p),DUCK1_PROVEN_GAIT=str(p),DUCK1_TRAINING_DATA=str(p.parent),PYTHONUNBUFFERED='1')
    state=dict(phase='starting',results={},model=selected['model'],robot_commands_sent=0)
    def save(phase,**kwargs):
        state.update(phase=phase,updated_unix=time.time(),**kwargs)
        f=p/'r9d-development-state.tmp';f.write_text(json.dumps(state,indent=2));f.replace(p/'r9d-development-state.json')
    try:
        for layout,seed in [('barrier',8297),('mixed',8295),('mixed',8296)]:
            label=f'development-r9d-{layout}-{seed}';out=p/label/'report.json'
            if out.exists():
                report=json.loads(out.read_text())
                if (report['task'],report['checkpoint'],report['seed'],report['num_envs'])!=('Duck1-Proven-Navigation-R9dResidualIntegral',selected['model'],seed,32):
                    raise ValueError('Cached development contract changed')
                state['results'][label]=first_episodes(report);save(label+'-reused');continue
            args=[uv,'run','python',str(p/'evaluate_isaac_navigation.py'),'--task','Duck1-Proven-Navigation-R9dResidualIntegral',
                '--external_callback','isaac_proven_r9d.register','--num_envs','32','--seconds','60.02','--episode-seconds','60',
                '--eval-seed',str(seed),'--checkpoint',selected['model'],'--out',str(out),'--device','cuda:0']
            if layout!='mixed':args+=['--layout',layout]
            with (p/(label+'.log')).open('w') as log:
                proc=subprocess.Popen(args+['presets=backlash'],cwd=p.parent/'IsaacLab',env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
                save(label,child_pid=proc.pid)
                if proc.wait():raise RuntimeError(label+' failed')
            state['results'][label]=first_episodes(json.loads(out.read_text()))
        save('complete')
    except Exception as exc:save('failed',error=str(exc));raise


if __name__=='__main__':main()
