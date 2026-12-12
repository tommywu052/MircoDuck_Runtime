"""Build an explicitly accelerated review from measured, unedited run videos."""
import json
from pathlib import Path
import sys
import cv2
import imageio.v2 as imageio
import numpy as np
from PIL import Image,ImageDraw,ImageFont

def make(root):
    summary=json.loads((root/'validation.json').read_text())
    reports=summary['scenarios'];enabled=[r for r in reports if r['rgb_metric_enabled']]
    fonts={n:ImageFont.truetype('C:/Windows/Fonts/msjh.ttc',n) for n in (18,26,36)}
    writer=imageio.get_writer(str(root/'review-overview.mp4'),fps=25,codec='libx264',quality=6,macro_block_size=1)
    def card(title,lines,seconds=5):
        canvas=Image.new('RGB',(1280,720),'#10222d');d=ImageDraw.Draw(canvas)
        d.text((55,90),title,font=fonts[36],fill='#68ded0')
        for i,line in enumerate(lines):d.text((55,190+66*i),line,font=fonts[26],fill='#e4edf3')
        for _ in range(seconds*25):writer.append_data(np.asarray(canvas))
    try:
        card('Duck：RGB 幾何定位的模擬對照',[
            '一號機保存 policy · 頭部相機＋關節外參 · 全部在 PC 模擬',
            'RGB 特徵＋64 點 ToF 深度＋多視角三角定位 → 位置回授',
            '2× 檢視版；綠：真值／橘：控制估計／紫：原生估計',
            '先看關閉 RGB 對照，再看四種有 RGB 的情境',
            '真值僅用於感測器生成與評分；未部署實機'])
        ordered=[r for r in reports if not r['rgb_metric_enabled']]+enabled
        for report in ordered:
            cap=cv2.VideoCapture(str(root/report['folder']/'review.mp4'));i=0
            try:
                while True:
                    ok,bgr=cap.read()
                    if not ok:break
                    i+=1
                    if i%2:continue
                    canvas=Image.fromarray(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB));d=ImageDraw.Draw(canvas)
                    d.rectangle((0,48,1279,85),fill='#10222d')
                    d.text((20,55),'2× 檢視版 · 完整原速影片在報告頁 · 未部署實機',font=fonts[18],fill='#e4edf3')
                    writer.append_data(np.asarray(canvas))
            finally:cap.release()
        canvas=Image.new('RGB',(1280,720),'#10222d');d=ImageDraw.Draw(canvas)
        d.text((35,35),'同一批 ToF 點：RGB 修正是否減少地圖變形',font=fonts[36],fill='#68ded0')
        diagram=Image.open(root/enabled[0]['folder']/'mapping-comparison.png').convert('RGB');diagram.thumbnail((1260,510))
        canvas.paste(diagram,((1280-diagram.width)//2,120))
        d.text((35,655),'比較使用相同路徑、相同 ToF 點；沒有事後清理或美化牆面。',font=fonts[26],fill='#e4edf3')
        for _ in range(6*25):writer.append_data(np.asarray(canvas))
        errors=[a['truth_error_m']*100 for r in enabled for a in r['arrivals']]
        maximum=max(r['controlled_pose']['maximum_m']*100 for r in enabled)
        passed=sum(r['strict_8cm_arrival_pass'] for r in enabled)
        card('結果與實機接入範圍',[
            f'RGB 情境：{passed}/{len(enabled)} 輪全部目標符合實際 8 cm 內到達',
            f'目標實際誤差 {min(errors):.1f}–{max(errors):.1f} cm；最大定位誤差 {maximum:.1f} cm',
            '同步 RGB 與稀疏深度確實能修正位置，並改善點雲投影',
            '實機仍需核對鏡頭內參、頭部外參與時間同步',
            '這是模擬驗證；不保證實機白色櫃面也有足夠視覺特徵'],7)
    finally:writer.close()
    print(root/'review-overview.mp4',flush=True)

if __name__=='__main__':make(Path(sys.argv[1]))
