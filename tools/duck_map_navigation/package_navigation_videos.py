"""Validate decoded video, compare reruns, and create a local review page."""
import hashlib
import html
import json
from pathlib import Path
import subprocess

import cv2
import imageio_ffmpeg

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'output/duck_official_navigation/videos'
CASES = [('route', '三點往返'), ('detour', '繞箱子'), ('noise', '遮擋與單格雜訊'),
         ('surprise-near', '行走中出現近障礙'), ('blocked', '補充：未入圖固定障礙')]
ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
manifest = []
for case, title in CASES:
    folder = OUT / case
    video = folder / 'review.mp4'
    nav = json.loads((folder / 'navigation.json').read_text())
    summary = json.loads((folder / 'summary.json').read_text())
    assert nav['contacts'] == 0 and not summary['fell']
    if case in ('route', 'detour', 'noise'):
        baseline = json.loads((OUT.parent / ('verified-' + case) / 'navigation.json').read_text())
        assert nav['arrivals'] == baseline['arrivals'], case
        assert nav['completed']
    elif case == 'surprise-near':
        assert nav['expected_obstacle_hold_pass']
    cap = cv2.VideoCapture(str(video))
    frames, fps = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), cap.get(cv2.CAP_PROP_FPS)
    assert fps == 25 and frames > 100
    for fraction in [.1, .5, .95]:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(frames * fraction))
        ok, image = cap.read()
        assert ok and image.shape[:2] == (720, 1280)
        if fraction == .5:
            cv2.imwrite(str(folder / 'poster.jpg'), image)
    cap.release()
    subprocess.run([ffmpeg, '-v', 'error', '-xerror', '-i', str(video), '-f', 'null', '-'], check=True)
    manifest.append(dict(case=case, title=title, seconds=frames/fps, frames=frames,
        sha256=hashlib.sha256(video.read_bytes()).hexdigest(), navigation=nav,
        fell=summary['fell'], video=str(video)))
concat = OUT / 'concat.txt'
concat.write_text(''.join("file '" + case + "/review.mp4'\n" for case, _ in CASES[:4]))
subprocess.run([ffmpeg, '-y', '-v', 'error', '-f', 'concat', '-safe', '0', '-i', str(concat),
                '-c', 'copy', '-movflags', '+faststart', str(OUT / 'navigation-review.mp4')], check=True)
subprocess.run([ffmpeg, '-v', 'error', '-xerror', '-i', str(OUT / 'navigation-review.mp4'), '-f', 'null', '-'], check=True)
start = 0
for item in manifest[:4]:
    item['combined_start_s'] = start
    start += item['seconds']
(OUT / 'video-validation.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
cards = ''.join(f'<section><h2>{html.escape(title)}</h2><video controls preload="metadata" poster="{case}/poster.jpg" src="{case}/review.mp4"></video></section>' for case, title in CASES)
(OUT / 'index.html').write_text('''<!doctype html><html lang="zh-Hant"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Duck 模擬影片</title>
<style>body{background:#101e2b;color:#e6edf3;font:18px system-ui;max-width:1280px;margin:32px auto;padding:0 20px}video{width:100%;border-radius:12px}p{line-height:1.7;color:#bacddb}section{margin:42px 0}a{color:#6ee2c5}h1{font-size:30px}h2{font-size:24px}</style>
<h1>Duck 實機驗證前：MuJoCo 影片</h1>
<p>保存的一號機 stand / walk policy，1,000 Hz 物理模擬，25 fps 原速播放。左側為實際模擬姿態；右側綠線是真值，橘線是最近控制使用的定位估計。沒有操作實機。</p>
<p><b>結果與限制：</b>三點往返、繞箱、雜訊測試與先前到點數據完全一致，全部無跌倒或碰撞。往返三點的真值誤差約 11.3、16.1、4.8 cm；繞箱約 14.8 cm。這些場景沒有接受的地圖匹配，主要依接觸里程計；使用理想 IMU，沒有終點朝向要求。</p>
<p>突發近障礙於模擬第 8 秒出現，第 8.06 秒前進指令歸零，仍允許轉向；持續受阻後以 no_progress 結束。較遠箱子的測試主要是減速，低速 policy 幾乎不前進，不能當成硬停步反應的證據。</p>
<h2>四項完整合輯（原速）</h2><video controls preload="metadata" poster="route/poster.jpg" src="navigation-review.mp4"></video>
<p><a href="navigation-review.mp4">開啟合輯 MP4</a> · <a href="video-validation.json">檢查結果與數據</a></p>
''' + cards + '</html>', encoding='utf-8')
print(json.dumps([dict(case=x['case'],seconds=x['seconds'],start=x.get('combined_start_s')) for x in manifest]))
