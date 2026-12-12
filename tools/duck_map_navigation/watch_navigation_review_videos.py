"""Annotate completed replay processes, never an MP4 still being finalized."""
import argparse,json,subprocess,time
from pathlib import Path


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--state-name',default='optimization-state.json')
    parser.add_argument('--video-state-name',default='video-state.json')
    parser.add_argument('--prefix',default='replay-')
    args=parser.parse_args();p=Path(__file__).parent
    state_file=p/args.video_state_name
    previous=json.loads(state_file.read_text()) if state_file.exists() else {}
    outputs=previous.get('outputs',[]);state=dict(phase='waiting',outputs=outputs)
    def save(phase,**kw):
        state.update(phase=phase,**kw)
        tmp=state_file.with_suffix('.tmp');tmp.write_text(json.dumps(state,indent=2));tmp.replace(state_file)
    try:
        save('waiting')
        while True:
            status=json.loads((p/args.state_name).read_text())
            if status['phase']=='failed':raise RuntimeError(status.get('error'))
            for folder in sorted(p.glob(args.prefix+'*')):
                if not folder.is_dir() or not (folder/'report.json').exists():continue
                if any(Path(o['video']).stem==folder.name for o in outputs):continue
                # report.json is written before env.close() finalizes the MP4.
                # The owner changes phase only after the replay process exits.
                if status['phase']==folder.name:continue
                try:r=json.loads((folder/'report.json').read_text())
                except json.JSONDecodeError:continue
                out=p/'review-videos'/(folder.name+'.mp4');out.parent.mkdir(exist_ok=True)
                save('annotating',current=folder.name)
                with (p/(folder.name+'-annotation.log')).open('w') as log:
                    result=subprocess.run(['/home/tommywu/.local/bin/uv','run','--with','opencv-python-headless',
                        '--with','imageio-ffmpeg','--with','pillow','python',str(p/'assemble_navigation_replay.py'),
                        '--folder',str(folder),'--out',str(out),'--scene-crop','450','250','1450','900'],
                        cwd=p.parent/'IsaacLab',stdout=log,stderr=subprocess.STDOUT)
                if result.returncode:raise RuntimeError(folder.name+' annotation failed')
                outcome=next(x for x in r['episode_results'] if x['env_id']==r['review_env_index'])
                outputs.append(dict(video=str(out),actual_replay_outcome=outcome));save('waiting')
            if status['phase']=='complete':break
            time.sleep(15)
        save('complete')
    except Exception as exc:
        save('failed',error=str(exc));raise


if __name__=='__main__':main()
