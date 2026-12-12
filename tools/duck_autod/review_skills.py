"""Make a labeled, real-time review video from actual Isaac RTX frames."""
import argparse,json,subprocess
from pathlib import Path
import imageio_ffmpeg
from PIL import Image,ImageDraw,ImageFont

p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
rows=json.loads((a.folder/'recorded.json').read_text());report=json.loads((a.folder/'validation.json').read_text())
font=ImageFont.truetype('C:/Windows/Fonts/msjh.ttc',24)
small=ImageFont.truetype('C:/Windows/Fonts/msjh.ttc',18)
fps=round(1/(rows[1]['row']['t']-rows[0]['row']['t']))
a.output.parent.mkdir(parents=True,exist_ok=True)
cmd=[imageio_ffmpeg.get_ffmpeg_exe(),'-y','-f','rawvideo','-pix_fmt','rgb24','-s','1120x720','-r',str(fps),'-i','-',
     '-an','-c:v','libx264','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(a.output)]
proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=subprocess.PIPE)
labels={'stand':'站立／回穩','backoff':'先後退 3 秒','sit':'坐下／休息','rise':'起立（允許頭部接地）','ground_pick':'撿拾','roulade':'單次翻滾'}
for i,saved in enumerate(rows):
    row=saved['row'];page=Image.new('RGB',(1120,720),'#102333');d=ImageDraw.Draw(page)
    page.paste(Image.open(a.folder/'frames'/f'{i:05d}.jpg').convert('RGB'),(0,64))
    d.text((20,18),'Duck 完整動作流程｜Isaac Sim / PhysX',font=font,fill='white')
    for j,text in enumerate([labels[row['phase']],f"時間 {row['t']:.1f} 秒 · 原速",f"機身傾斜 {row['tilt_deg']:.1f}°",f"機身高度 {row['height_m']*100:.1f} cm",'測試：'+('通過' if report['pass'] else '未通過'), '實機尚待驗證']):
        d.text((815,100+60*j),text,font=small,fill='#dce6ee')
    d.text((20,678),'畫面重播真實物理狀態；近似馬達模型。此片驗證動作，未含聲音與地圖導航。',font=small,fill='#b8cbd5')
    proc.stdin.write(page.tobytes())
proc.stdin.close();error=proc.stderr.read();code=proc.wait()
if code:raise RuntimeError(error.decode()[-2000:])
Image.open(a.folder/'frames'/'00050.jpg').save(a.output.with_suffix('.jpg'))
print(a.output)
