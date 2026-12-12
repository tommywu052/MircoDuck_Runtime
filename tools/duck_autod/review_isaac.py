"""Package actual PhysX/RTX recordings with clearly labelled recorded references."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import cv2
import imageio_ffmpeg
import numpy as np
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parents[2]
ART=Path('D:/CodexArtifacts/open_microduck/autod-isaac-20261117')
sys.path.insert(0,str(ROOT/'tools/duck_map_navigation'))
from planner import Grid
from wander import Wander

FONT='C:/Windows/Fonts/msjh.ttc'
FONTS={size:ImageFont.truetype(FONT,size) for size in (16,18,20,22,24,28,32)}
TITLES={'room':'可通行房間：自主選點基線','furniture':'家具環境：保留身體淨空','tof-loss':'ToF 中斷：前進歸零與結束'}
FOLDERS={'room':'room','furniture':'furniture-r2','tof-loss':'tof-loss-r2','room-tof-feedback':'room-tof-feedback-r2'}
PHASES={'standing':'站立待命','walking':'前進','turning':'原地轉向','align_settling':'轉向後停穩',
        'arming':'準備','settling':'停穩','session_settling':'時間到，停步',
        'no_progress':'無進展，結束','complete':'片段完成'}


def text(d,p,s,size=20,color='#d9e4eb'):
    d.text(p,s,font=FONTS[size],fill=color)


def hashfile(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def references(out):
    folder=ROOT/'output/duck_map_modes/lap2-review-20261117/routes/20261117-073258-0ab0c6'
    source=folder/'grid-start.json'
    data=json.loads(source.read_text());request=json.loads((folder/'request.json').read_text())
    grid=Grid(data);pose=request['start_pose'];goal=Wander(pose[:2],1.,7).pick(pose,grid,0)
    manifest=dict(grid_source=str(source),grid_sha256=hashfile(source),pose_source=str(folder/'request.json'),
                  recorded_pose=pose,safe_cells=len(grid.free),known_free_cells=data['cells'].count('.'),
                  total_cells=len(data['cells']),selected_goal=goal,command=[0.,0.,0.] if goal is None else None,
                  expected_refusal_pass=goal is None,kind='recorded grid planner test, not PhysX rollout',
                  rgb_used_for_localization=False)
    img=Image.new('RGB',(grid.w,grid.h))
    palette={'.':(73,120,99),'#':(211,156,88),'?':(66,76,86)}
    img.putdata([palette.get(c,(66,76,86)) for c in data['cells']])
    img=img.transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((560,560),Image.Resampling.NEAREST)
    sheet=Image.new('RGB',(1280,720),'#101f2c');d=ImageDraw.Draw(sheet)
    text(d,(28,20),'既有實機地圖：嚴格淨空檢查',32)
    sheet.paste(img,(28,85))
    text(d,(625,100),'來源：既有建圖／導航保存的格網',24)
    text(d,(625,155),f"原始已知空地：{manifest['known_free_cells']} 格",24)
    text(d,(625,205),f"15 公分半徑淨空後：{len(grid.free)} 格",24)
    text(d,(625,270),'結果：沒有可安全選取的漫步目標',24,'#ffca86')
    text(d,(625,325),'保留待命，指令為零；不將未知地面當空地',20)
    text(d,(625,385),'灰＝未知　綠＝已觀測空地　橘＝障礙',20)
    text(d,(625,445),'此段是保存地圖的規劃檢查，',20)
    text(d,(625,480),'並非實機重定位或新的 PhysX 路線。',20)
    text(d,(28,675),'舊地圖保留原樣；沒有補造可通行區，也沒有使用 RGB 定位回授。',20)
    sheet.save(out/'recorded-map-gate.jpg')
    frames=json.loads((Path('D:/CodexArtifacts/open_microduck/rgb-retrieved-20261117')/'selected-frames.json').read_text())
    chosen=[frames[i] for i in (0,len(frames)//2,len(frames)-1)]
    refroot=Path('D:/CodexArtifacts/open_microduck/rgb-retrieved-20261117')
    ref=Image.new('RGB',(1280,720),'#101f2c');rd=ImageDraw.Draw(ref)
    text(rd,(28,20),'既有拍攝影像：場景參考',32)
    sources=[]
    for i,row in enumerate(chosen):
        p=refroot/(row['run_id']+'-rgb')/row['image']
        raw=Image.open(p).convert('RGB').transpose(Image.Transpose.ROTATE_270)
        raw.thumbnail((375,505))
        ref.paste(raw,(30+i*415+(375-raw.width)//2,95))
        text(rd,(30+i*415,620),'保存影像 '+str(i+1),20)
        sources.append(dict(path=str(p),sha256=hashfile(p)))
    text(rd,(28,675),'RGB 僅供外觀參考；以下是獨立搭建的測試房間，不宣稱還原住家幾何。',20)
    ref.save(out/'recorded-reference-images.jpg')
    manifest['image_references']=sources
    (out/'recorded-reference.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    return sheet,ref,manifest


def panel(root,case,index,records,report,speed=2):
    s=records[index]['row']
    canvas=Image.new('RGB',(1280,720),'#101f2c');d=ImageDraw.Draw(canvas)
    text(d,(24,16),TITLES[case],28)
    text(d,(1030,22),'Isaac Sim / PhysX',18)
    raw=Image.open(root/FOLDERS[case]/'frames'/f'{index:05d}.jpg')
    canvas.paste(raw,(20,78))
    text(d,(840,77),'估計路徑與事後真值比對',20)
    def pix(p):return (int(1038+p[0]*70),int(270-p[1]*70))
    draw=ImageDraw.Draw(canvas)
    draw.rectangle((840,115,1255,430),fill='#142b38')
    # Outline the test room and known furniture, independent of control trace.
    draw.rectangle([pix([-2.1,2.1]),pix([2.1,-2.1])],outline='#5a6c77',width=1)
    if case=='furniture':
        draw.rectangle([pix([.54,.27]),pix([.86,-.27])],fill='#a77846')
        draw.rectangle([pix([-1.025,1.075]),pix([-.375,.525])],fill='#a77846')
    points=records[:index+1]
    for key,color in [('truth','#51d5b3'),('estimate','#ffc66d')]:
        ps=[pix(x['row'][key]) for x in points if x['row']['t']>=5]
        if len(ps)>1:draw.line(ps,fill=color,width=2)
        if ps:
            x,y=ps[-1];draw.ellipse((x-4,y-4,x+4,y+4),fill=color)
    if s['goal']:
        x,y=pix(s['goal']);draw.line((x-7,y,x+7,y),fill='white',width=2);draw.line((x,y-7,x,y+7),fill='white',width=2)
    text(draw,(850,440),'綠：模擬真值　黃：'+('ToF 回授位姿' if report.get('tof_map_feedback') else '關節里程計'),18)
    text(draw,(850,482),f"時間 {s['t']:.1f}s　影片 {speed} 倍速",20)
    text(draw,(850,520),'動作：'+PHASES.get(s['phase'],s['phase']),20)
    text(draw,(850,558),f"前進 {s['command'][0]:.2f} m/s｜轉向 {s['command'][2]:.2f}",18)
    gap=s['obstacle'].get('nearest_mm');level=s['obstacle'].get('level')
    distance=str(gap)+' mm' if gap is not None else '無近障礙' if level=='clear' else '前向觀測失效'
    text(draw,(850,596),f"ToF：{level}　{distance}",18)
    text(draw,(850,632),f"完成目標 {s['arrivals']}｜傾斜 {s['tilt_deg']:.1f}°",18)
    text(draw,(850,664),'ToF 位姿：'+('尚無新匹配' if not s.get('tracking') else '依紀錄更新')
         if report.get('tof_map_feedback') else '此基線未啟用 ToF 位姿校正',16,'#ffca86')
    text(draw,(24,688),'實際 ONNX 策略 → PhysX 關節動態 → 模擬 8×8 ToF／關節里程計 → 自主選點；RGB 定位關閉',16)
    return canvas


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=ART)
    p.add_argument('--out',type=Path,default=ROOT/'output/duck_autod/isaac-review-20261117')
    args=p.parse_args();out=args.out;out.mkdir(parents=True,exist_ok=True)
    if (args.root/FOLDERS['room-tof-feedback']/'validation.json').exists():
        TITLES['room-tof-feedback']='ToF 地圖匹配回授：對照驗證'
    gate,refs,reference=references(out)
    summaries={};combined=[]
    for case in TITLES:
        report=json.loads((args.root/FOLDERS[case]/'validation.json').read_text());summaries[case]=report
        report['preliminary_motion_pass']=report['pass']
        report['odometry_drift_within_10cm']=report['estimated_truth_error_max_m']<=.10
        report['pass_scope']='No fall, no body-disc overlap, >=1 estimated arrival; fault case must stop translation. Not an accuracy acceptance.'
        records=json.loads((args.root/FOLDERS[case]/'recorded.json').read_text())
        valid=[r['row'] for r in records if r['row']['t']>=5.]
        report['position_rmse_m']=math.sqrt(sum(math.dist(r['estimate'],r['truth'])**2 for r in valid)/len(valid))
        report['observed_accepted_tof_matches']=len({r['tracking']['last_match_ns'] for r in valid
             if r.get('tracking') and r['tracking'].get('accepted')})
        movie=out/(case+'.mp4')
        writer=imageio_ffmpeg.write_frames(str(movie),(1280,720),fps=10,codec='libx264',pix_fmt_in='rgb24',pix_fmt_out='yuv420p',quality=7)
        writer.send(None)
        try:
            for i in range(0,len(records),2):
                frame=panel(args.root,case,i,records,report)
                writer.send(np.asarray(frame))
                if i==min(range(0,len(records),2),key=lambda j:abs(records[j]['row']['t']-12)):
                    frame.save(out/(case+'-preview.jpg'))
        finally:writer.close()
        print(case,report['pass'],len(records),flush=True)
        combined.append(movie)
    normal=out/'walking-1x.mp4'
    source_records=json.loads((args.root/'room/recorded.json').read_text())
    normal_writer=imageio_ffmpeg.write_frames(str(normal),(1280,720),fps=10,codec='libx264',pix_fmt_in='rgb24',pix_fmt_out='yuv420p',quality=7)
    normal_writer.send(None)
    try:
        for i,item in enumerate(source_records):
            if 7.<=item['row']['t']<22.:
                normal_writer.send(np.asarray(panel(args.root,'room',i,source_records,summaries['room'],speed=1)))
    finally:normal_writer.close()
    # Encode the brief at a consistent format, preserving all recorded motion.
    target=out/'duck-autod-isaac-review.mp4'
    writer=imageio_ffmpeg.write_frames(str(target),(1280,720),fps=10,codec='libx264',pix_fmt_in='rgb24',pix_fmt_out='yuv420p',quality=7);writer.send(None)
    try:
        cover=Image.open(out/'room-preview.jpg')
        for _ in range(20):writer.send(np.asarray(cover))
        for _ in range(40):writer.send(np.asarray(refs))
        for movie in combined:
            cap=cv2.VideoCapture(str(movie))
            while True:
                ok,frame=cap.read()
                if not ok:break
                writer.send(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
            cap.release()
        for _ in range(65):writer.send(np.asarray(gate))
        summary=Image.new('RGB',(1280,720),'#101f2c');sd=ImageDraw.Draw(summary)
        text(sd,(28,22),'本輪檢視結論',32)
        text(sd,(28,78),'真正的 PhysX 關節動態與 RTX 畫面；沒有實機動作。',24)
        y=145
        for case,report in summaries.items():
            text(sd,(28,y),TITLES[case],24)
            text(sd,(45,y+38),f"目標 {len(report['arrivals'])}｜跌倒 {'有' if report['fell'] else '無'}｜身體範圍重疊 {report['body_envelope_overlap_samples']} 次｜最大位置差 {report['estimated_truth_error_max_m']*100:.1f} cm",20)
            y+=95
        text(sd,(28,565),'舊地圖：嚴格通行區不足，應保持待命。',22,'#ffca86')
        text(sd,(28,615),'仍需確認定位漂移與未辨識的馬達近似；此輪不自動授權實機試走。',20,'#ffca86')
        summary.save(out/'summary.jpg')
        for _ in range(80):writer.send(np.asarray(summary))
    finally:writer.close()
    checks={}
    for movie in [*combined,normal,target]:
        cap=cv2.VideoCapture(str(movie));count=int(cap.get(cv2.CAP_PROP_FRAME_COUNT));fps=cap.get(cv2.CAP_PROP_FPS)
        valid=[]
        for fraction in (0,.25,.5,.75,.99):
            cap.set(cv2.CAP_PROP_POS_FRAMES,max(0,int((count-1)*fraction)));ok,frame=cap.read();valid.append(bool(ok))
            if ok and movie==target:cv2.imwrite(str(out/f'check-{int(fraction*100):02d}.jpg'),frame)
        cap.release()
        if not all(valid):raise RuntimeError('Video decode check failed: '+str(movie))
        checks[movie.name]=dict(frames=count,fps=fps,seconds=count/fps,decode_samples=valid,sha256=hashfile(movie))
    result=dict(physics=summaries,recorded_map_gate=reference,video_checks=checks,
                all_preliminary_motion_pass=all(x['pass'] for x in summaries.values()),
                all_drift_checks_pass=all(x['odometry_drift_within_10cm'] for x in summaries.values()),
                ready_for_hardware_trial=False,hardware_trial_requires_user_review=True,
                rgb_localization=False,hardware_commands_sent=0)
    (out/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(str(target))


if __name__=='__main__':main()
