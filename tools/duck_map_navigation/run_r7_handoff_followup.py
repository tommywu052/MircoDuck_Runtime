"""Complete bounded stand-handoff qualification and diagnostic videos after baseline."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path('/home/tommywu/duck_rl_navigation_20261125')
PRIOR = ROOT / 'r7-hold-comparison-20261127-v3'
JOB = ROOT / 'r7-arrival-stand-review-20261127'
UV = '/home/tommywu/.local/bin/uv'


def main():
    if '--worker' not in sys.argv:
        JOB.mkdir(exist_ok=False)
        with (JOB/'supervisor.log').open('w') as log:
            p = subprocess.Popen([sys.executable, __file__, '--worker'], stdout=log,
                                 stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
        print(json.dumps(dict(pid=p.pid, state=str(JOB/'state.json')))); return
    state = dict(phase='waiting_for_baseline', robot_commands_sent=0, deployment_ready=False, assessments=[])
    def save(phase, **kw):
        state.update(phase=phase, updated_unix=time.time(), **kw)
        p = JOB/'state.tmp'; p.write_text(json.dumps(state, indent=2)); p.replace(JOB/'state.json')
    save('waiting_for_baseline')
    try:
        deadline = time.monotonic()+14400
        while time.monotonic() < deadline:
            prior = json.loads((PRIOR/'state.json').read_text())
            if prior['phase'] == 'failed': raise RuntimeError('Baseline job failed')
            if prior['phase'] == 'completed_review_required': break
            time.sleep(10)
        else: raise TimeoutError('Baseline did not complete')
        for p in PRIOR.glob('*/report.json'):
            dest = JOB/p.parent.name; dest.mkdir(); shutil.copy2(p, dest/p.name)
        source = JOB/'source'; source.mkdir()
        for name in ['evaluate_isaac_navigation.py','isaac_duck1_adapter.py','isaac_corrected_navigation.py',
                     'official_deployment_sim.py','annotate_goal_video.py','relative_acceptance.py',
                     'summarize_hold_comparison.py','run_r7_handoff_followup.py','arrival_stand_sim.py']:
            shutil.copy2(ROOT/name, source/name)
        state['sources'] = {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir()}
        env = dict(os.environ, PYTHONPATH=str(source), DUCK1_TRAINING_DATA=str(ROOT),
                   DUCK1_VALIDATED_ADAPTER='hd_candidate_runtime', PYTHONUNBUFFERED='1',
                   DUCK1_WALKER_EXPORT=str(ROOT/'corrected-training-r7/walker-selected/policy.pt'))
        def run(label, args):
            with (JOB/(label+'.log')).open('w') as log:
                p = subprocess.Popen(args, cwd=ROOT/'IsaacLab', env=env, stdout=log,
                                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
                save(label, child_pid=p.pid)
                try: code = p.wait(timeout=2400)
                except subprocess.TimeoutExpired:
                    p.terminate(); p.wait(timeout=30); raise
                if code: raise RuntimeError(f'{label} exited {code}')
        for label, seed, layout, video in [
            ('arrival-stand-mixed-9274',9274,None,False),
            ('arrival-stand-mixed-9374',9374,None,False), ('arrival-stand-mixed-9474',9474,None,False),
            ('arrival-stand-barrier-9275',9275,'barrier',False),
            ('arrival-stand-video-barrier',9273,'barrier',True), ('arrival-stand-video-slalom',9273,'slalom',True)]:
            target = JOB/label
            args = [UV,'run',*(['--extra','video'] if video else []),'python',str(source/'evaluate_isaac_navigation.py'),
                    '--task','Duck1-Corrected-Navigation-v1','--external_callback','isaac_corrected_navigation.register',
                    '--num_envs','1' if video else '32','--device','cuda:0','--visualizer','none',
                    '--seconds','20' if video else '60','--eval-seed',str(seed),
                    '--checkpoint',str(ROOT/'r7-predeployment-20261127/navigation-model3000.pt'),
                    '--arrival-stand-policy',str(ROOT/'duck1_stand.pt'),
                    '--out',str(target/'report.json')]
            if layout: args+=['--layout',layout]
            if video: args+=['--official-play','--video','newton_gl','--video_length','1000']
            run(label,args+['presets=backlash'])
            report=json.loads((target/'report.json').read_text())
            state['assessments'].append(dict(label=label,**{k:report[k] for k in (
                'completed_episodes','completed_safe_goal_episodes','collision_events','fall_events',
                'completed_retained_goal_episodes','completed_goal_held_1s_episodes')}))
            if video:
                clips=list((target/'videos').rglob('*.mp4'))
                if len(clips)!=1: raise ValueError('Expected one video')
                run(label+'-annotate',[UV,'run','--with','opencv-python-headless','--with','pillow',
                    '--with','imageio-ffmpeg','python',str(source/'annotate_goal_video.py'),
                    '--report',str(target/'report.json'),'--video',str(clips[0]),'--out',str(target/'goal-review.mp4')])
        run('summarize',[sys.executable,str(source/'summarize_hold_comparison.py'),'--job',str(JOB)])
        save('completed_review_required',child_pid=None)
    except Exception as exc:
        save('failed',error=repr(exc));raise


if __name__=='__main__':main()
