"""Actual PhysX personality recording + event-timed saved Pollen sound-bank WAVs."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import wave

import cv2
import imageio_ffmpeg
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from scipy.signal import resample_poly

from behaviour import LABELS

ROOT=Path(__file__).resolve().parents[2]
FONTS={n:ImageFont.truetype('C:/Windows/Fonts/msjh.ttc',n) for n in (16,18,20,24,28,32)}


def drawtext(d,xy,s,n=20,color='#dce6ee'):d.text(xy,s,font=FONTS[n],fill=color)


def panel(folder,index,records,report):
    r=records[index]['row'];s=r.get('behaviour') or {};t=r['t']
    page=Image.new('RGB',(1280,720),'#101f2c');d=ImageDraw.Draw(page)
    photo=Image.open(folder/'frames'/f'{index:05d}.jpg').convert('RGB').resize((880,660))
    page.paste(photo,(0,60));d=ImageDraw.Draw(page)
    title='完整動作串接測試' if report.get('complete_showcase') else '動作覆蓋測試（指定動作）' if report.get('action_coverage') else '隨機自主展示'
    drawtext(d,(22,12),'Duck '+title+'｜Isaac Sim',28)
    native={'SkillSettle':'動作前站穩','Backoff':'坐下前先後退','Sit':'坐下','Nap':'坐著休息','Rise':'起立／回穩','GroundPick':'撿拾','Roulade':'翻滾／回穩','GetUp':'等待站立策略恢復'}
    drawtext(d,(905,80),native.get(s.get('state'),LABELS.get(s.get('state'),'站穩準備')),24,'#8ce2b1')
    drawtext(d,(905,130),f'模擬時間 {t:5.1f} 秒 · 原速',20)
    if s.get('state') in ('GroundPick','Sit','Nap','Rise','Roulade','GetUp'):
        # Finite policies encode phase/sit mode in the command vector; those
        # numbers are not walking velocity and must not be labelled m/s.
        drawtext(d,(905,170),'動作 ONNX 執行中',20)
        drawtext(d,(905,205),'暫停自主漫步指令',20)
    else:
        drawtext(d,(905,170),f"前進 {r['command'][0]:+.2f} m/s",20)
        drawtext(d,(905,205),f"轉向 {r['command'][2]:+.2f} rad/s",20)
    drawtext(d,(905,250),'頭部：策略實際驅動',20)
    q=r['measured_head_rad']
    drawtext(d,(905,285),f'左右 {math.degrees(q[2]):+.0f}° / 側傾 {math.degrees(q[3]):+.0f}°',18)
    drawtext(d,(905,320),'身體：由動作策略驅動',18)
    drawtext(d,(905,355),f"傾斜 {r['tilt_deg']:.1f}°",18)
    events=report['behaviour_events']
    sound=next((e['tag'] for e in reversed(events) if e['kind']=='sound' and 0<=t-e['t']<1.),None)
    if sound:drawtext(d,(905,405),'聲音：'+('咕咕聲' if sound=='coo' else '啾啾叫'),24,'#ffd48f')
    elif s.get('wheee'):drawtext(d,(905,405),'聲音：興奮叫聲',24,'#ffd48f')
    else:drawtext(d,(905,405),'依行為事件播放保存音檔',16)
    drawtext(d,(905,455),'RGB 定位：停用',20,'#8ce2b1')
    drawtext(d,(905,488),'無定位／即時 ToF' if report.get('display_mode')=='unlocalized' else '地圖模式／已知障礙與 ToF',16)
    mouth=max(0.,min(1.,s.get('mouth',0.)))
    drawtext(d,(905,522),f'嘴巴開合指令 {mouth:.0%}',18,'#ffd48f')
    d.rectangle((905,553,1235,562),fill='#31424d')
    d.rectangle((905,553,905+330*mouth,562),fill='#ffd48f')
    drawtext(d,(905,575),'診斷：尚未對齊實機控制流程',18,'#ffd48f')
    drawtext(d,(905,612),'簡化動作切換、近似馬達',16)
    drawtext(d,(905,643),'嘴部開合僅記錄，模型無嘴關節',16)
    d.rectangle((0,684,1280,720),fill='#101f2c')
    drawtext(d,(18,690),'畫面重播已記錄的 PhysX 狀態；聲音由真實保存音庫依觸發時間配入。',16)
    return page


def wav_samples(path,rate=48000):
    with wave.open(str(path),'rb') as w:
        width=w.getsampwidth();channels=w.getnchannels();source_rate=w.getframerate();raw=w.readframes(w.getnframes())
    if width!=2:raise ValueError('Expected PCM16: '+str(path))
    a=np.frombuffer(raw,dtype='<i2').astype(np.float64).reshape(-1,channels).mean(axis=1)/32768
    divisor=math.gcd(source_rate,rate)
    return resample_poly(a,rate//divisor,source_rate//divisor)


def audio(folder,records,report,destination):
    rate=48000;mix=np.zeros(round((records[-1]['row']['t']+.1)*rate));used=[];rng=random.Random(report['seed'])
    events=[dict(e) for e in report['behaviour_events'] if e['kind']=='sound']
    # Wheee is a level, not a new one-shot at every policy tick.
    previous=False
    for saved in records:
        r=saved['row'];held=bool((r.get('behaviour') or {}).get('wheee'))
        if held and not previous:events.append(dict(t=r['t'],tag='wheee',kind='sound'))
        previous=held
    for e in sorted(events,key=lambda e:e['t']):
        candidates=sorted((ROOT/'output/joycon/voice-bank'/e['tag']).glob('*.wav'))
        if e['tag']=='wheee':candidates=[p for p in candidates if '_start_' in p.name]
        if not candidates:raise RuntimeError('No real sound bank for '+e['tag'])
        p=rng.choice(candidates);samples=wav_samples(p);start=round(e['t']*rate)
        end=min(len(mix),start+len(samples))
        mix[start:end]+=samples[:end-start]*.65
        used.append(dict(**e,source=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    clipped=int(np.count_nonzero(np.abs(mix)>1.));mix=np.clip(mix,-1.,1.)
    with wave.open(str(destination),'wb') as w:
        w.setnchannels(1);w.setsampwidth(2);w.setframerate(rate);w.writeframes((mix*32767).astype('<i2').tobytes())
    return dict(events=used,clipped_samples=clipped,nonzero_samples=int(np.count_nonzero(mix)))


def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    records=json.loads((a.run/'recorded.json').read_text());report=json.loads((a.run/'validation.json').read_text())
    silent=a.out/'silent.mp4'
    writer=imageio_ffmpeg.write_frames(str(silent),(1280,720),fps=10,codec='libx264',quality=7,pix_fmt_out='yuv420p')
    writer.send(None)
    previews={}
    try:
        for i,saved in enumerate(records):
            pic=panel(a.run,i,records,report);writer.send(np.asarray(pic))
            state=(saved['row'].get('behaviour') or {}).get('state')
            if state and state not in previews:
                previews[state]=i
            if i%300==0:print('encode',i,len(records),flush=True)
    finally:writer.close()
    for state,i in previews.items():panel(a.run,min(i+10,len(records)-1),records,report).save(a.out/(state+'.jpg'))
    audio_report=audio(a.run,records,report,a.out/'events.wav')
    ff=imageio_ffmpeg.get_ffmpeg_exe();movie=a.out/'duck-autod-full-1x.mp4'
    subprocess.run([ff,'-y','-v','error','-i',str(silent),'-i',str(a.out/'events.wav'),'-c:v','copy','-c:a','aac','-b:a','160k','-shortest',str(movie)],check=True)
    # Build an explicitly labelled review cut; all excerpts remain at 1x.
    clips=[]
    for state,i in previews.items():
        start=records[i]['row']['t'];length=5. if state not in ('Stretch','Dance','Wander') else 8.
        clip=a.out/(state+'-clip.mp4')
        subprocess.run([ff,'-y','-v','error','-ss',str(start),'-i',str(movie),'-t',str(length),
                        '-c:v','libx264','-preset','fast','-crf','21','-c:a','aac',str(clip)],check=True)
        clips.append(clip)
    listing=a.out/'clips.txt';listing.write_text(''.join("file '"+p.name+"'\n" for p in clips))
    highlights=a.out/'duck-autod-highlights-1x.mp4'
    subprocess.run([ff,'-y','-v','error','-f','concat','-safe','0','-i',str(listing),'-c','copy',str(highlights)],check=True)
    cap=cv2.VideoCapture(str(movie));checks=[]
    for fraction in (0.,.25,.5,.75,.99):
        cap.set(cv2.CAP_PROP_POS_FRAMES,int((len(records)-1)*fraction));ok,frame=cap.read()
        if not ok or frame.std()<5:raise RuntimeError('Blank/undecodable review frame')
        checks.append(dict(fraction=fraction,pixel_std=float(frame.std())))
    cap.release()
    evidence=dict(run=str(a.run),physics=report,audio=audio_report,video_checks=checks,
                  native_runtime_parity_verified=False,deployment_acceptance=False,
                  edited_highlights=True,highlights_speed=1,full_video_speed=1,
                  videos={p.name:dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in (movie,highlights)})
    (a.out/'validation.json').write_text(json.dumps(evidence,indent=2,ensure_ascii=False),encoding='utf-8')
    print(json.dumps(dict(states=report['states_seen'],sounds=report['sound_events'],passed=report['pass'],movie=str(movie)),ensure_ascii=False))


if __name__=='__main__':main()
