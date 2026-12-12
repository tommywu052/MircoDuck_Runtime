"""Add auditable goal/trajectory evidence to a simulation video, never invent poses."""
import argparse
import json
import math
from pathlib import Path
import subprocess

import cv2
import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--report',type=Path,required=True)
    parser.add_argument('--video',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--scene-crop',type=int,nargs=4,metavar=('LEFT','TOP','RIGHT','BOTTOM'),
                        help='Enlarge a fixed rectangle of the original rendered scene')
    parser.add_argument('--first-frame-time',type=float,default=0.,
                        help='Simulation timestamp of the first recorded frame')
    args=parser.parse_args()
    report=json.loads(args.report.read_text())
    trace=report.get('review_trace') or report['trace']
    if not trace:raise ValueError('No position evidence')
    times=np.array([r['t'] for r in trace])
    tolerance=report.get('goal_tolerance_m',.2)
    review_id=report.get('review_env_index',0)
    endings=[r for r in report.get('episode_results',[]) if r['env_id']==review_id]
    clip_collisions=sum(r['collision'] for r in endings)
    distances=[math.dist(r['position'][:2],r['goal'][:2]) for r in trace]
    # Legacy traces have only 1 Hz samples. Do not infer an exact arrival time.
    sampled=not bool(report.get('review_trace'))
    cap=cv2.VideoCapture(str(args.video))
    fps=cap.get(cv2.CAP_PROP_FPS)
    total=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    if not cap.isOpened() or fps<=0:raise ValueError('Unreadable video')
    fonts=[Path('C:/Windows/Fonts/arial.ttf'),Path('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf')]
    font=next((str(p) for p in fonts if p.exists()),None)
    def face(n):return ImageFont.truetype(font,n) if font else ImageFont.load_default(size=n)
    large,normal,small=face(27),face(21),face(17)
    plot_trace=[r for r in trace if not r.get('reset')] or trace
    xy=np.array([r['position'][:2] for r in plot_trace]+[r['goal'][:2] for r in plot_trace])
    lo=xy.min(0)-.35;hi=xy.max(0)+.35
    span=max(hi-lo);middle=(lo+hi)/2
    lo=middle-span/2;hi=middle+span/2
    def project(xy):return (int(910+330*(xy[0]-lo[0])/span),int(510-330*(xy[1]-lo[1])/span))
    args.out.parent.mkdir(parents=True,exist_ok=True)
    command=[imageio_ffmpeg.get_ffmpeg_exe(),'-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24',
             '-s','1280x720','-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','21',
             '-pix_fmt','yuv420p','-movflags','+faststart',str(args.out)]
    encoder=subprocess.Popen(command,stdin=subprocess.PIPE)
    first_hit=None;cached_index=None;panel=None;last_pre_reset_canvas=None;rendered_frames=0
    try:
        for k in range(total):
            ok,frame=cap.read()
            if not ok:raise ValueError(f'Frame {k} could not be decoded')
            t=args.first_frame_time+k/fps
            index=max(0,min(len(trace)-1,int(np.searchsorted(times,t,side='right')-1)))
            if trace[index].get('reset') and last_pre_reset_canvas is not None:
                break
            row=trace[index];distance=distances[index]
            if (row.get('goal_reached',distance<=tolerance)) and first_hit is None:first_hit=float(row['t'])
            if cached_index!=index:
                panel=Image.new('RGB',(1280,720),'#10202d');d=ImageDraw.Draw(panel)
                model=Path(report.get('checkpoint') or 'unknown-model').stem
                title='Navigation review / '+str(report.get('layout') or 'mixed')+' / '+model+f' / env {review_id}'
                d.text((24,18),title,font=large,fill='white')
                d.text((24,58),'Official arrival = entered 20 cm radius once; this is not precise final parking.',font=normal,fill='#b9ccdc')
                d.text((906,120),'TOP VIEW / sim truth',font=normal,fill='white')
                d.rectangle((900,165,1250,520),outline='#506474',width=1)
                for axis in np.arange(math.floor(lo[0]*2)/2,hi[0],.5):
                    x=project((axis,0))[0]
                    d.line((x,170,x,515),fill='#263b4a')
                for axis in np.arange(math.floor(lo[1]*2)/2,hi[1],.5):
                    y=project((0,axis))[1]
                    d.line((905,y,1245,y),fill='#263b4a')
                goal=project(row['goal']);rr=int(330*tolerance/span)
                d.ellipse((goal[0]-rr,goal[1]-rr,goal[0]+rr,goal[1]+rr),outline='#ffc660',width=3)
                d.line((goal[0]-6,goal[1],goal[0]+6,goal[1]),fill='#ffc660',width=3)
                d.line((goal[0],goal[1]-6,goal[0],goal[1]+6),fill='#ffc660',width=3)
                start=max((j for j in range(index+1) if trace[j].get('reset')),default=0)
                path=[project(r['position']) for r in trace[start:index+1]]
                if len(path)>1:d.line(path,fill='#61b4ed',width=3)
                x,y=path[-1];d.ellipse((x-6,y-6,x+6,y+6),fill='#61b4ed')
                d.text((910,530),'Blue: duck / Gold: target',font=small,fill='#b9ccdc')
                d.text((910,556),f'Distance: {distance*100:.1f} cm',font=normal,fill='white')
                ever=bool(row.get('goal_reached',first_hit is not None))
                d.text((24,630),f'Entered target radius: {"YES" if ever else "NO"}',font=normal,fill='#73dec0' if ever else 'white')
                inside=distance<=tolerance
                d.text((440,630),f'Inside radius now: {"YES" if inside else "NO"}',font=normal,fill='#73dec0' if inside else '#ffc660')
                d.text((910,589),f'XY ({row["position"][0]:.2f}, {row["position"][1]:.2f}) m',font=small,fill='#b9ccdc')
                if 'measured_body_twist' in row:
                    measured=row['measured_body_twist']
                    d.text((910,657),f'Measured vx/yaw: {measured[0]:+.2f} / {measured[2]:+.2f}',font=small,fill='#b9ccdc')
                label='1 Hz recorded samples; held between samples' if sampled else 'Recorded per-step position, 50 Hz'
                d.text((24,673),label+' | One rollout; not overall qualification',font=small,fill='#b9ccdc')
                prior_endings=[event for event in endings if event['t']<=t+.03]
                d.text((910,630),f'Selected-case collisions: {sum(e["collision"] for e in prior_endings)}',font=small,fill='white')
                if row.get('reset'):
                    d.text((910,653),'EPISODE RESET',font=small,fill='#ffc660')
                cached_index=index
            canvas=panel.copy()
            if args.scene_crop:
                left,top,right,bottom=args.scene_crop
                if not (0 <= left < right <= frame.shape[1] and 0 <= top < bottom <= frame.shape[0]):
                    raise ValueError('Scene crop lies outside the source video')
                frame=frame[top:bottom,left:right]
            scale=min(864/frame.shape[1],486/frame.shape[0])
            scaled=cv2.resize(frame,(round(frame.shape[1]*scale),round(frame.shape[0]*scale)),interpolation=cv2.INTER_AREA)
            resized=np.zeros((486,864,3),dtype=np.uint8)
            ox=(864-scaled.shape[1])//2;oy=(486-scaled.shape[0])//2
            resized[oy:oy+scaled.shape[0],ox:ox+scaled.shape[1]]=scaled
            canvas.paste(Image.fromarray(cv2.cvtColor(resized,cv2.COLOR_BGR2RGB)),(24,112))
            ImageDraw.Draw(canvas).text((30,120),f'{t:.2f}s / data {row["t"]:.2f}s',font=small,fill='white',stroke_width=1,stroke_fill='black')
            draw=ImageDraw.Draw(canvas)
            requested=row.get('requested',[0,0,0]);applied=row.get('applied',[0,0,0])
            draw.rectangle((24,573,888,618),fill='#10202d')
            draw.text((30,577),f'Request vx/yaw: {requested[0]:+.2f} m/s / {requested[2]:+.2f} rad/s   |   Upper: {applied[0]:+.2f} / {applied[2]:+.2f}',font=small,fill='white')
            if 'native_gait_command' in row:
                native=row['native_gait_command']
                draw.rectangle((24,653,888,672),fill='#10202d')
                draw.text((30,654),f'Gait input x/y/yaw (native units): {native[0]:+.2f} / {native[1]:+.2f} / {native[2]:+.2f}',font=small,fill='#b9ccdc')
            if 'tof' in row:
                ranges=np.asarray(row['tof']).flatten();valid=ranges[np.isfinite(ranges)&(ranges>0)]
                nearest=f'{valid.min()*100:.1f} cm' if len(valid) else '--'
                draw.text((30,600),f'ToF {len(valid)}/64 valid | raw minimum (includes floor): {nearest} | age {row["tof_age_s"]*1000:.0f} ms',font=small,fill='#b9ccdc')
            if not row.get('reset'):
                last_pre_reset_canvas=canvas.copy()
            encoder.stdin.write(np.asarray(canvas).tobytes())
            rendered_frames+=1
        if endings:
            final=endings[0]
            # Hold an explicit result card so an automatic environment reset is
            # not mistaken for the robot teleporting or reaching its goal.
            if last_pre_reset_canvas is not None:canvas=last_pre_reset_canvas
            draw=ImageDraw.Draw(canvas)
            draw.rectangle((902,622,1275,700),fill='#10202d')
            draw.text((910,630),f'Recorded collisions: {clip_collisions}',font=small,fill='white')
            draw.rectangle((24,200,888,405),fill='#10202d',outline='#ffc660',width=3)
            outcome=('COLLISION' if final['collision'] else 'FALL' if final['fall'] else
                     'FIELD BOUNDARY' if final.get('boundary') else 'ARRIVED' if final['safe_arrival'] else 'TIMEOUT / NOT ARRIVED')
            draw.text((50,226),outcome,font=large,fill='#ffc660')
            draw.text((50,276),f'Recorded termination: {final["t"]:.2f} s; distance before reset: {final["last_preterminal_distance_m"]*100:.1f} cm',font=normal,fill='white')
            hold=final.get('final_inside_duration_s',0.)
            draw.text((50,318),f'Inside target at finish: {"YES" if final.get("retained_inside_goal") else "NO"}; held {hold:.2f} s',font=normal,fill='white')
            impacts=[e for e in report.get('contact_audit',[]) if e['env_id']==review_id and abs(e['episode_s']-final['t'])<.03]
            contacts=[c['body']+' / '+c['obstacle'] for e in impacts for c in e['contacts']]
            detail='Contact: '+', '.join(dict.fromkeys(contacts)) if contacts else 'One recorded replay; hardware deployment is not qualified.'
            draw.text((50,357),detail[:95],font=small,fill='#b9ccdc')
            for _ in range(round(2*fps)):encoder.stdin.write(np.asarray(canvas).tobytes())
        encoder.stdin.close()
        if encoder.wait()!=0:raise RuntimeError('Video encoder failed')
    finally:
        cap.release()
        if encoder.poll() is None:encoder.terminate();encoder.wait()
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-v','error','-xerror','-i',str(args.out),'-f','null','-'],check=True)
    evidence=dict(source_video=str(args.video),source_report=str(args.report),frames=total,
        displayed_scene_frames=rendered_frames,first_frame_time=args.first_frame_time,fps=fps,
        position_sample_count=len(trace),sampled_1hz=sampled,first_observed_inside_s=first_hit,
        goal_tolerance_m=tolerance,last_displayed_sample_s=float(row['t']),
        last_displayed_distance_m=distance,last_displayed_inside=distance<=tolerance,
        last_recorded_distance_m=distances[-1],last_recorded_inside=distances[-1]<=tolerance,
        last_recorded_is_reset=bool(trace[-1].get('reset',False)),collision_events=clip_collisions,
        review_env_index=review_id,selected_episode_results=endings,
        official_goal_arrivals=report['goal_arrivals'],scene_crop=args.scene_crop,deployment_ready=False)
    args.out.with_suffix('.json').write_text(json.dumps(evidence,indent=2))
    print(json.dumps(evidence))


if __name__=='__main__':main()
