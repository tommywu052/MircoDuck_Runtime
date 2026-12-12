"""Render measured chair runs: timing comparison, RGB/ToF replay and evaluation-only path."""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from chair_fusion import overlay
from core import Decision


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('summary',type=Path)
    args=parser.parse_args();root=args.summary.parent
    runs=json.loads(args.summary.read_text(encoding='utf-8'))
    summary=[]
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,axes=plt.subplots(1,3,figsize=(16,4.8))
    for entry,colour in zip(runs,('#168bc1','#d56b14')):
        run=entry['run'];directory=root/run
        report=json.loads((directory/'report.json').read_text(encoding='utf-8'))
        trace=json.loads((directory/'trace.json').read_text(encoding='utf-8'))
        if not report['scenario_passed']:raise RuntimeError('Run did not pass: '+run)
        event=report['avoidance_event'];speed=report['commanded_speed_mps']
        trigger=next(t for t in trace if t['control_time_s']>=event['control_time_s']-1e-6)
        before=trace[0]['fusion']
        # Ground truth is used below ONLY to evaluate the result, never to drive navigation.
        truth_gap=1.10-trigger['pose_before'][0]-.11
        result={'run':run,'speed_mps':speed,'initial_estimated_gap_m':before['gap_m'],
                'initial_ttc_s':before['ttc_s'],'initial_avoid_in_s':before['avoid_in_s'],
                'actual_avoid_control_time_s':event['control_time_s'],
                'estimated_gap_at_avoid_m':event['gap_m'],'ground_truth_gap_at_avoid_m':truth_gap,
                'ttc_at_avoid_s':event['ttc_s'],'trigger_distance_m':event['trigger_distance_m'],
                'steps':report['steps'],'collisions':report['collisions'],'passed':report['scenario_passed'],
                'cloud_requests':report['cloud_requests'],'hardware_motor_commands':report['hardware_motor_commands'],
                'elapsed_control_s':report['control_time_s'],'wall_time_s':report['elapsed_wall_s']}
        summary.append(result)
        approach=[t for t in trace if t['control_time_s']<=event['control_time_s']]
        times=[t['control_time_s'] for t in approach]
        axes[0].plot(times,[t['fusion']['gap_m'] for t in approach],'-o',color=colour,label=f'{speed:.2f} m/s gap',markersize=3)
        axes[0].plot(times,[t['fusion']['trigger_distance_m'] for t in approach],'--',color=colour,label='trigger distance')
        axes[0].axvline(event['control_time_s'],color=colour,alpha=.4)
        axes[1].plot(times,[t['fusion']['ttc_s'] for t in approach],color=colour,label=f'{speed:.2f} m/s TTC')
        axes[1].plot(times,[t['fusion']['avoid_in_s'] for t in approach],'--o',color=colour,markersize=3,label='time until avoidance')
        axes[2].plot([t['pose_after'][0] for t in trace],[t['pose_after'][1] for t in trace],color=colour,label=f'{speed:.2f} m/s')
        axes[2].scatter(trigger['pose_before'][0],trigger['pose_before'][1],color=colour,marker='x',s=70)
        frames=[]
        for index,t in enumerate(trace):
            # Rebuild only the overlay from preserved RGB and sparse ToF, without rerunning sensors/control.
            active_event=event if t['control_time_s']>=event['control_time_s']-1e-6 else None
            overlay(Image.open(directory/f'input-{index:03d}.jpg'),t['fusion'],t['tof_image_bounds'],
                    Decision(**t['decision']),t['control_time_s'],active_event).save(directory/t['frame'],quality=90)
            canvas=Image.new('RGB',(1000,480),'#101820')
            canvas.paste(Image.open(directory/t['frame']).convert('RGB'),(0,0))
            draw=ImageDraw.Draw(canvas)
            def xy(x,y):return (665+x*125,280-y*140)
            draw.text((660,12),'EVALUATION VIEW (not controller input)',fill='white')
            draw.text((660,32),'Green: fixed chair footprint',fill='lightgreen')
            draw.text((660,50),'Yellow: kinematic Duck body',fill='yellow')
            draw.text((660,70),f'Control time {t["control_time_s"]:.2f}s',fill='white')
            draw.text((660,88),f'Cruise speed {speed:.2f}m/s',fill='white')
            draw.text((660,106),f'Avoidance starts at {event["control_time_s"]:.2f}s',fill='#ffe17b')
            draw.text((660,124),f'TTC at intervention {event["ttc_s"]:.2f}s',fill='#ffe17b')
            draw.rectangle((*xy(1.1,.24),*xy(1.6,-.24)),fill='#267b43',outline='lightgreen')
            path=[xy(q['pose_before'][0],q['pose_before'][1]) for q in trace[:index+1]]
            if len(path)>1:draw.line(path,fill='#4bb7f5',width=3)
            x,y,yaw=t['pose_before'];forward=np.array([np.cos(yaw),np.sin(yaw)]);side=np.array([-np.sin(yaw),np.cos(yaw)])
            polygon=[xy(*(np.array([x,y])+a*.11*forward+b*.08*side)) for a,b in ((1,1),(1,-1),(-1,-1),(-1,1))]
            draw.polygon(polygon,fill='#e5bb35',outline='white')
            draw.text((660,414),'Blue grid: 8x8 ToF / orange: RGB match',fill='white')
            draw.text((660,434),'Ideal sensors + known colour, not real gait',fill='white')
            frames.append(canvas)
        frames[0].save(root/(entry['scenario']+'-replay.gif'),save_all=True,append_images=frames[1:],duration=140,loop=0)
        initial=Image.open(directory/trace[0]['frame']);warning=Image.open(directory/trigger['frame'])
        sheet=Image.new('RGB',(1280,480));sheet.paste(initial,(0,0));sheet.paste(warning,(640,0))
        sheet.save(root/(entry['scenario']+'-fusion.png'))
    axes[0].set(title='Gap and avoidance distance',xlabel='Control time (s)',ylabel='Distance (m)')
    axes[1].set(title='Two different countdowns',xlabel='Control time (s)',ylabel='Seconds if straight speed maintained')
    axes[2].add_patch(Rectangle((1.1,-.24),.5,.48,color='#267b43',alpha=.7))
    axes[2].set(title='Ground-truth path (evaluation only)',xlabel='Forward x (m)',ylabel='Lateral y (m)',xlim=(-.1,2.4),ylim=(-.9,.65))
    axes[2].set_aspect('equal')
    for axis in axes:axis.grid(alpha=.2);axis.legend(fontsize=8)
    fig.suptitle('Isaac Sim: known-colour RGB mask + ideal 8x8 ToF | no VLM calls | kinematic body')
    fig.tight_layout();fig.savefig(root/'chair-timing-comparison.png',dpi=160);plt.close(fig)
    checks={'both_passed':all(x['passed'] for x in summary),'no_collisions':all(x['collisions']==0 for x in summary),
            'faster_triggered_farther_away':summary[1]['ground_truth_gap_at_avoid_m']>summary[0]['ground_truth_gap_at_avoid_m'],
            'no_inference_or_motors':all(x['cloud_requests']==0 and x['hardware_motor_commands']==0 for x in summary)}
    (root/'chair-timing-results.json').write_text(json.dumps({'runs':summary,'checks':checks,
        'time_definition':'simulated commanded motion/observation durations; excludes RTX rendering wall time',
        'limits':'known-colour chair; ideal ToF; assumed reaction/deceleration; not real Duck gait'},ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({'runs':summary,'checks':checks},ensure_ascii=False,indent=2))
    if not all(checks.values()):raise RuntimeError('Timing acceptance check failed')


if __name__=='__main__':main()
