"""Make a labelled 2x review reel from completed, unaltered 1x simulations."""
import json
from pathlib import Path
import sys
import cv2
import imageio.v2 as imageio
import numpy as np
from PIL import Image,ImageDraw,ImageFont

def make(root):
    fonts={n:ImageFont.truetype('C:/Windows/Fonts/msjh.ttc',n) for n in (18,27,38)}
    writer=imageio.get_writer(str(root/'review-overview.mp4'),fps=25,codec='libx264',quality=6,macro_block_size=1)
    def card(title,lines,seconds):
        im=Image.new('RGB',(1280,720),'#101e2b');d=ImageDraw.Draw(im)
        d.text((60,100),title,font=fonts[38],fill='#ffbc68')
        for i,line in enumerate(lines):d.text((60,210+i*67),line,font=fonts[27],fill='#e4edf3')
        for _ in range(seconds*25):writer.append_data(np.asarray(im))
    try:
        card('Duck 故障模擬：尚未通過完整定位驗證',[
            '一號機保存 policy · MuJoCo 物理模擬 · 2× 檢視版',
            '綠線：模擬真值　橘線：估計位置',
            '控制與影像管線已修正；位置精度及受阻後恢復仍未通過',
            '本次未部署、未控制實機；原速影片與報告另附'],5)
        for name in ('turn-v3','restraint-v3','pc-v3','false-odom-v3'):
            capture=cv2.VideoCapture(str(root/name/'review.mp4'));i=0
            try:
                while True:
                    ok,bgr=capture.read()
                    if not ok:break
                    i+=1
                    if i%2:continue
                    im=Image.fromarray(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB));d=ImageDraw.Draw(im)
                    d.rectangle((0,48,1279,85),fill='#101e2b')
                    d.text((20,55),'2× 檢視版 · 原速影片在報告頁 · 本次未部署實機',font=fonts[18],fill='#e4edf3')
                    writer.append_data(np.asarray(im))
            finally:capture.release()
        card('結論：先不部署整版導航',[
            '轉向未出現完整繞圈；PC 延遲、斷線處理與重連已驗證',
            '但部分目標實際仍差約 15–17 cm，未達現有 8 cm 標準',
            '錯誤里程計約 1.1 秒被辨識並停止，尚未恢復定位',
            '需繼續處理地圖部分匹配與受阻後的獨立定位證據'],7)
    finally:writer.close()
    print(root/'review-overview.mp4')

if __name__=='__main__':make(Path(sys.argv[1]))
