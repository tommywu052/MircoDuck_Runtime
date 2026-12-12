"""Join contiguous recorder segments before adding trace-backed annotations."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import cv2
import imageio_ffmpeg


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--folder',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--scene-crop',type=int,nargs=4)
    args=parser.parse_args()
    clips=sorted((args.folder/'videos/official-field').glob('clip_*.mp4'))
    if not clips:raise ValueError('No recorded video segments')
    metadata=[]
    for clip in clips:
        cap=cv2.VideoCapture(str(clip))
        item=dict(path=str(clip.resolve()),frames=int(cap.get(cv2.CAP_PROP_FRAME_COUNT)),
                  fps=cap.get(cv2.CAP_PROP_FPS),width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                  height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                  sha256=hashlib.sha256(clip.read_bytes()).hexdigest())
        cap.release()
        if item['frames']<=0 or item['fps']<=0:raise ValueError('Unreadable segment')
        metadata.append(item)
    contract=lambda item:tuple(item[k] for k in ('fps','width','height'))
    if any(contract(item)!=contract(metadata[0]) for item in metadata):
        raise ValueError('Video segment formats differ')
    report=json.loads((args.folder/'report.json').read_text())
    captured_seconds=sum(item['frames'] for item in metadata)/metadata[0]['fps']
    if abs(captured_seconds-report['seconds']) > 2/metadata[0]['fps']+1e-6:
        raise ValueError('Video coverage differs from rollout duration; check missing or stale segments')
    raw=args.out.parent/'raw'/args.out.name
    raw.parent.mkdir(parents=True,exist_ok=True)
    manifest=raw.with_suffix('.concat.txt')
    manifest.write_text(''.join("file '"+clip.resolve().as_posix().replace("'", "'\\''")+"'\n" for clip in clips),encoding='utf-8')
    ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
    subprocess.run([ffmpeg,'-y','-v','error','-f','concat','-safe','0','-i',str(manifest),
                    '-c','copy','-movflags','+faststart',str(raw)],check=True)
    subprocess.run([ffmpeg,'-v','error','-xerror','-i',str(raw),'-f','null','-'],check=True)
    cap=cv2.VideoCapture(str(raw));frames=int(cap.get(cv2.CAP_PROP_FRAME_COUNT));cap.release()
    if frames!=sum(item['frames'] for item in metadata):
        raise ValueError('Merged frame count does not equal source frame counts')
    args.out.with_suffix('.assembly.json').write_text(json.dumps(dict(segments=metadata,
        merged_frames=frames,merged_seconds=frames/metadata[0]['fps'],
        report_seconds=report['seconds'],coverage_verified=True,raw_video=str(raw.resolve())),indent=2))
    command=[sys.executable,str(Path(__file__).with_name('annotate_goal_video.py')),
             '--report',str(args.folder/'report.json'),'--video',str(raw),
             '--out',str(args.out),'--first-frame-time','0.1']
    if args.scene_crop:command+=['--scene-crop',*[str(v) for v in args.scene_crop]]
    subprocess.run(command,check=True)


if __name__=='__main__':main()
