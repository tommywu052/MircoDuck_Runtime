"""Package measured fault runs, including failed accuracy/recovery, for review."""
import hashlib
import html
import json
import math
from pathlib import Path
import shutil
import sys
import zipfile
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
NAMES={'turn-v3':'轉向伴隨位移','restraint-v3':'身體受阻 5 秒','pc-v3':'影像延遲與 PC 斷線','false-odom-v3':'受阻與錯誤里程計'}

def package(out):
    reports=[]
    for name,title in NAMES.items():
        folder=out/name;report=json.loads((folder/'navigation.json').read_text())
        rows=[json.loads(s) for s in (folder/'navigation-trace.jsonl').read_text().splitlines()]
        rgb=[json.loads(s) for s in (folder/'rgb-pipeline.jsonl').read_text().splitlines()]
        yaw=np.unwrap([r['yaw'] for r in rows]);start=None;maximum=0.
        for i,r in enumerate(rows):
            if any(r['command'][:2]):start=None
            elif r['control']['state']=='turning' and start is None:start=yaw[i]
            if start is not None:maximum=max(maximum,abs(yaw[i]-start))
        conflicts=[r for r in rows if not r['confidence']['arrival_allowed']]
        # UI's existing arrival contract is 8 cm. Estimated success cannot
        # substitute for scoring actual settled position against that contract.
        actual=[a['truth_error_m'] for a in report['arrivals']]
        report.update(folder=name,title=title,max_pivot_episode_deg=math.degrees(maximum),
            true_arrival_pass=report['completed'] and all(x<=.08 for x in actual),
            largest_true_arrival_error_m=max(actual,default=None),
            conflict_detection_latency_s=conflicts[0]['t']-8 if conflicts else None,
            pc_first_accepted_after_reconnect_s=next((r['t'] for r in rgb if r['t']>=22 and r['outcome']=='accepted'),None)
                if name=='pc-v3' else None)
        reports.append(report)
    replay=json.loads((out/'pc-real-replay.json').read_text())['summary']
    summary=dict(ready_for_hardware_navigation=False,robot_deployed=False,robot_commands_sent=0,
        unit_tests_passed=62,tests=['navigation-tests.txt','vision-tests.txt','confidence-regression-tests.txt'],
        scenarios=reports,real_rgb_replay=replay,
        limitations=['Ideal IMU; approximate native_m6 motor parameters and artificial textured surfaces.',
                     'Rendered camera is rigid to the trunk, not a calibrated physical head camera.',
                     'Simulated network latency uses simulation time; socket disconnect/restart is separately tested.',
                     'RGB emits appearance evidence, not metric VIO; no automatic metric RGB pose correction is validated.',
                     'Low-parallax moving-view slip and yaw-only slip are not covered by the static-image contradiction rule.',
                     'Native map matching is exercised in v3; v1/v2 walls lay beyond the mapping range and are not acceptance evidence.'],
        next_required=['Verify and correct partial native map updates against sensor truth.',
                       'Recover metric pose after slip from independent multi-direction observations; do not clear conflict merely on reconnect.',
                       'Validate real PC streaming/timestamp age and board load before enabling autonomous navigation.'])
    (out/'validation.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    paths=['tools/duck_mapping/visual_assist.py','tools/duck_mapping/pc_vision.py',
           'tools/duck_mapping/mapping_monitor.py','tools/duck_mapping/start_pc_vision.ps1',
           'tools/duck_mapping/replay_pc_service.py','tools/duck_mapping/test_pc_vision.py',
           'tools/duck_map_navigation/official_navigation.py','tools/duck_map_navigation/map_navigation.py',
           'tools/duck_map_navigation/localization_confidence.py','tools/duck_map_navigation/test_fault_recovery.py',
           'tools/duck_map_navigation/sim_official_navigation.py','tools/duck_map_navigation/sim_navigation_faults.py',
           'tools/duck_map_navigation/video_official_navigation.py','tools/duck_map_navigation/official_core/src/bin/sim-sensors.rs']
    manifest={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}
    (out/'source-hashes.json').write_text(json.dumps(manifest,indent=2))
    with zipfile.ZipFile(out/'reviewed-source.zip','w',compression=zipfile.ZIP_DEFLATED) as archive:
        for p in paths:archive.write(ROOT/p,p)
        archive.write(out/'source-hashes.json','source-hashes.json')
    table=[];cards=[]
    descriptions=[
        '每次原地轉向額外加入 3 cm/s 側移。三點估計到達，但第二點實際仍有約 15 cm 誤差。',
        '8–13 秒限制身體平面位移，腳部與姿態仍可動；解除後繼續行走，返回誤差仍偏大。',
        '8–12 秒影像延遲 2 秒，16–22 秒 PC 斷線。過期結果拒收，ToF 與導航獨立運作，連線恢復後接新影像。',
        '8–13 秒固定身體姿態，並刻意注入里程計 +6 cm/s（總計 30 cm）錯誤。這是額外壓力測試，不是宣稱實機每次都會漂 30 cm。偵測矛盾後停止；未成功恢復定位。']
    for report,description in zip(reports,descriptions):
        e=report['largest_true_arrival_error_m'];a='—' if e is None else f'{e*100:.1f} cm'
        table.append(f"<tr><td>{report['title']}</td><td>{len(report['arrivals'])}/{len(report['goals'])}</td><td>{a}</td><td>{report['maximum_localization_error_m']*100:.1f} cm</td><td>{report['max_pivot_episode_deg']:.1f}°</td></tr>")
        cards.append(f'''<article><h2>{report['title']}</h2><p>{description}</p>
        <video controls preload="metadata" poster="{report['folder']}/preview.jpg" src="{report['folder']}/review.mp4"></video>
        <p><a href="{report['folder']}/review.mp4">開啟完整原速影片</a> · <a href="{report['folder']}/navigation.json">完整數值</a></p></article>''')
    content='''<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <title>Duck 導航故障驗證</title><style>body{background:#101e2b;color:#e4edf3;font:17px/1.7 system-ui;margin:35px auto;max-width:1120px;padding:0 22px}h1{font-size:32px}h2{font-size:24px}a{color:#66d6e5}article{border-top:1px solid #344957;margin-top:36px;padding-top:14px}video{width:100%;border-radius:12px}table{border-collapse:collapse;width:100%}td,th{text-align:left;border-bottom:1px solid #344957;padding:12px}aside{background:#473023;border-left:5px solid #ffbc68;padding:18px 22px;border-radius:8px}.muted{color:#a7becd}code{color:#ffcd85}</style>
    <h1>Duck 導航：模擬影片與部署判定</h1>
    <p>2026-11-17 · 一號機保存的 policy · MuJoCo 1 kHz 物理 / 50 Hz 控制 · 全部在 PC 執行</p>
    <aside><strong>尚未通過定位精度與受阻後恢復驗證；本次未部署實機。</strong><br>
    轉向控制、取像積壓、PC 斷線處理已修正並通過相關測試。仍有目標實際誤差約 15–17 cm，且偵測到錯誤里程計後未能自動重定位。不能把「估計到達」當作實際到達。</aside>
    <h2>檢查結果</h2><p>四輪均未跌倒、未碰撞。8 cm 是現有介面的到達標準；表中的實際誤差在停穩後以模擬真值計算。最大定位誤差是整段過程中估計位置與真值的距離。</p>
    <table><tr><th>情境</th><th>估計到達</th><th>最大實際目標誤差</th><th>最大定位誤差</th><th>最長單次轉向角</th></tr>'''+''.join(table)+'''</table>
    <h2>已完成的修改</h2><ul>
    <li>取像與比對分開；待處理槽只保留最新影像；超過 0.8 秒的 PC 結果不送入位置修正。</li>
    <li>ORB 特徵與影像比對由 PC 處理，參考影像快取；PC 離線不回退到主板做重運算。ToF 與控制不依賴 PC。</li>
    <li>原始 RGB 640×360 保留；PC 比對前右轉 90°。本地 HTTP 重播 422 張實機影像、26 張參考，8 張有候選匹配；沒有把它當作已驗證的公尺定位。</li>
    <li>轉向先固定方向；位移改變路線時停穩重新規劃，不持續追逐移動中的目標方位。</li>
    <li>強紋理影像不動但腿部里程計前進時，標記定位矛盾並停止；PC 重連或時間經過不能解除矛盾。</li>
    <li>避障歷史姿態只轉換新樣本，已處理樣本不再重複轉換。</li></ul>
    <p>62 項相關測試通過。PC HTTP 實機影像重播：中位數 '''+f"{replay['median_ms']:.0f} ms，95 百分位 {replay['p95_ms']:.0f} ms"+'''。這是 PC 資料處理測試；尚未量測部署後主板降溫幅度。</p>
    <p><a href="validation.json">完整驗證報告</a> · <a href="navigation-tests.txt">導航測試</a> · <a href="vision-tests.txt">影像測試</a> · <a href="reviewed-source.zip">本次原始碼快照</a></p>
    <h2>影片</h2><video controls preload="metadata" src="review-overview.mp4"></video><p>上方是四輪測試的 2× 檢視版；下方為各輪原速影片。</p><p>全部原速 1×。綠線為真值，橘線為估計位置；碰撞計數不含施加於身體的測試固定器。PC 情境的延遲按模擬時鐘注入，另有實際 HTTP 斷線與服務重啟測試。</p>'''+''.join(cards)+'''
    <h2>尚未完成與下一步</h2><p>需繼續修正部分方向地圖匹配的位姿更新，並取得受阻後足以確認位置的獨立觀測。RGB 現在提供影像候選與矛盾檢查，尚未驗證為公尺級視覺里程計；單一牆面無法確認的方向不可直接當成已定位。</p>
    <p class="muted">限制：理想 IMU、近似馬達參數、人造紋理；渲染相機固定於軀幹，尚未重現實機頭部活動與光學校正。v1/v2 場景牆面超過建圖有效距離，不能用來證明地圖修正有效；本報告使用已修正的 v3 場景。模擬沒有讀取或控制實機。</p></html>'''
    (out/'review.html').write_text(content,encoding='utf-8')
    print(str(out/'review.html'))

if __name__=='__main__':package(Path(sys.argv[1]))
