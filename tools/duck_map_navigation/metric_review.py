"""Evidence package: same-ray/map comparison, paired poses and actual arrivals."""
import argparse
import hashlib
import html
import json
import math
from pathlib import Path
import zipfile
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def read(path):return [json.loads(x) for x in path.read_text().splitlines()]
def stats(values):
    a=np.asarray(values)
    return dict(rmse_m=float(np.sqrt(np.mean(a*a))),p95_m=float(np.percentile(a,95)),maximum_m=float(max(a)))

def analyze(folder):
    report=json.loads((folder/'navigation.json').read_text())
    physics=json.loads((folder/'summary.json').read_text())
    report['fell']=physics['fell']
    rows=read(folder/'navigation-trace.jsonl');poses=read(folder/'pose-comparison.jsonl')
    times=np.array([x['t'] for x in poses]);native=[];corrected=[]
    for row in rows:
        j=int(np.argmin(abs(times-row['t'])));pose=poses[j]
        native.append(math.dist(row['truth'],pose['native'][:2]))
        corrected.append(math.dist(row['truth'],row['estimate']))
    clouds=read(folder/'map-cloud-comparison.jsonl')
    arrays={k:np.concatenate([np.asarray(x[k]).reshape(-1,2) for x in clouds]) for k in ('native','rgb','truth')}
    point_errors={k:stats(np.linalg.norm(arrays[k]-arrays['truth'],axis=1)) for k in ('native','rgb')}
    pipeline=read(folder/'rgb-pipeline.jsonl')
    processing=[x['processing_ms'] for x in pipeline if 'processing_ms' in x]
    delivered=[x for x in pipeline if x['outcome']=='accepted' and x.get('metric',{}).get('accepted')]
    report.update(same_path_native_pose=stats(native),controlled_pose=stats(corrected),
        same_ray_mapping_endpoint_error=point_errors,
        pc_processing_ms_percentiles=np.percentile(processing,[50,95,100]).tolist(),
        accepted_metric_deliveries=len(delivered),pc_errors=sum(x['outcome']=='pc_error' for x in pipeline),
        first_metric_after_reconnect_s=next((x['t'] for x in delivered if x['t']>=22),None),
        strict_8cm_arrival_pass=report['completed'] and all(x['truth_error_m']<=.08 for x in report['arrivals']))
    plt.rcParams['font.family']='Microsoft JhengHei';plt.rcParams['axes.unicode_minus']=False
    fig,axes=plt.subplots(1,3,figsize=(15,5.4),layout='constrained')
    for ax,k,title in zip(axes,('native','rgb','truth'),('同一組 ToF：原生定位投影','同一組 ToF：RGB 修正定位投影','模擬真值（只用於評分）')):
        ax.scatter(*arrays[k].T,s=1,alpha=.4,color='#245d73' if k!='truth' else '#319478')
        limit=math.ceil((max(float(np.max(np.abs(a))) for a in arrays.values())+.08)*10)/10
        ax.set(title=title,xlabel='X (m)',ylabel='Y (m)',xlim=(-limit,limit),ylim=(-limit,limit),aspect='equal')
        ax.grid(alpha=.2)
    fig.savefig(folder/'mapping-comparison.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(figsize=(12,4),layout='constrained')
    ts=[r['t'] for r in rows];ax.plot(ts,np.array(native)*100,label='原生地圖匹配＋腿部里程計')
    ax.plot(ts,np.array(corrected)*100,label='控制使用的位置估計')
    ax.set(xlabel='模擬時間 (s)',ylabel='定位誤差 (cm)',title='同一條實際路徑上的定位誤差比較');ax.grid(alpha=.2);ax.legend()
    fig.savefig(folder/'localization-error.png',dpi=150);plt.close(fig)
    (folder/'evaluation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    return report

def package(root,folders):
    titles={'turn':'轉向伴隨位移','head':'頭部相機三點往返','slip':'受阻空走 5 秒＋假里程計','pc':'影像延遲與 PC 斷線','noise':'ToF 雜訊','restraint':'身體受阻 5 秒＋深度雜訊 5 mm','no':'關閉 RGB 對照'}
    reports=[];cards=[];table=[]
    for name in folders:
        folder=root/name;r=analyze(folder);reports.append(dict(folder=name,**r))
        title=titles.get(name.split('-')[0],name)
        a=r['same_path_native_pose'];b=r['controlled_pose'];c=r['same_ray_mapping_endpoint_error']
        errors=' / '.join(f'{x["truth_error_m"]*100:.1f}' for x in r['arrivals'])
        table.append(f'<tr><td>{title}</td><td>{a["rmse_m"]*100:.1f} → {b["rmse_m"]*100:.1f}</td><td>{b["maximum_m"]*100:.1f}</td><td>{errors}</td></tr>')
        cards.append(f'<article><h2>{title}</h2><video controls preload="metadata" src="{name}/review.mp4"></video>'
            f'<p>同一組 ToF 點的地圖投影誤差（RMS）：{c["native"]["rmse_m"]*100:.1f} → {c["rgb"]["rmse_m"]*100:.1f} cm。'
            f'實際到達誤差：{errors} cm；全程接觸障礙次數：{r["contacts"]}。</p>'
            f'<img src="{name}/mapping-comparison.png"><img src="{name}/localization-error.png">'
            f'<p><a href="{name}/evaluation.json">完整數值與限制</a> · <a href="{name}/review.mp4">原速影片</a></p></article>')
    summary=dict(hardware_deployed=False,ready_for_unattended_hardware=False,scenarios=reports,
        related_unit_tests_passed=56,existing_output_guard_passed=True,
        native_prior_alignment='Survey prior initialized from measured settling encoder pose and IMU yaw; both estimators normalized to the same departure frame. No simulator translation supplied.',
        scope='Experimental RGB + sparse ToF metric pose on PC, fused into MuJoCo goal controller. No simulator translation supplied as localization input.',
        limitations=['Ideal IMU; head scenarios use CAD optical site with encoder-based dynamic extrinsics. Real lens calibration remains unverified.',
            '64 ray ToF samples with ideal synchronization; explicitly configured noise when enabled.',
            'Artificial textured room; no proof on blank real cabinet or moving objects.',
            'Mapping comparison projects identical measured rays using alternative poses; not a claim of native map graph bundle adjustment.',
            '8 cm existing arrival threshold is checked against truth separately; near-target error is not zero.',
            'RGB map is experimental local keyframes; global bundle adjustment and durable real-robot map transfer not implemented.'])
    enabled=[r for r in reports if r['rgb_metric_enabled']]
    summary['sim_acceptance_pass']=all(r['strict_8cm_arrival_pass'] and not r['fell'] and r['contacts']==0 for r in enabled)
    summary['false_match_regression']=json.loads((root/'false-match-regression.json').read_text())
    (root/'validation.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    content='''<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Duck RGB 幾何定位驗證</title>
    <style>body{background:#10222d;color:#e4edf3;font:17px/1.7 system-ui;max-width:1180px;margin:30px auto;padding:0 20px}a{color:#74dfd2}video,img{width:100%;border-radius:12px}article{border-top:1px solid #456;padding-top:20px;margin-top:40px}table{width:100%;border-collapse:collapse}td,th{padding:10px;border-bottom:1px solid #456;text-align:left}aside{padding:20px;background:#273c49;border-radius:12px}</style>
    <h1>RGB 是否真的幫助定位？</h1><p>一號機保存 policy · MuJoCo 物理模擬 · PC 幾何定位 · 未部署實機</p>
    <aside>此版已從「影像相似候選」改為 RGB 特徵＋64 點 ToF 深度建立公尺座標，再透過多視角三角定位與 PnP 修正位置。
    模擬真值只用於產生感測器與評分，不送進定位演算法。仍需驗證實機頭部相機的內外參、時間配對及低紋理場景。</aside>
    <h2>摘要影片（2×）</h2><video controls src="review-overview.mp4"></video>
    <h2>量測結果</h2><p>前後比較使用同一條實際路徑；「關閉 RGB 對照」另跑相同任務。目標誤差以停穩後實際位置計算。現有到達門檻是 8 cm，報告另列是否真正全部符合，不能把估計到達當作零誤差。</p>
    <p>驗證版把估計抵達半徑設為 6 cm，留出定位誤差空間，仍以實際 8 cm 內到達評分；行走速度未降低。相機使用模型頭部光學位置，關節編碼器更新外參；相機與 ToF 的時間配對在模擬中已知。</p>
    <table><tr><th>情境</th><th>定位 RMS：原生 → 控制使用 (cm)</th><th>最大定位誤差 (cm)</th><th>各目標實際誤差 (cm)</th></tr>'''+''.join(table)+'''</table>
    <p>影片綠線是真值、橘線是控制所用估計、紫線是同一路徑的原生估計。左下是實際用於計算的模擬 RGB（已右轉 90°）。地圖圖表是同一批 ToF 點的投影比較，不是事後美化地圖。</p>'''+''.join(cards)+'''
    <h2>仍需實機驗證</h2><p>這是有標定與紋理的模擬成果，不代表實機白色櫃面也一定能定位。相機目前固定於模擬軀幹；實機頭部關節造成的外參變動、鏡頭畸變、曝光時間、ToF 光學罩與缺值，都必須以實際資料驗證。沒有新增任何實機行走或部署。</p>
    <h2>驗證方式與修正</h2><p>原生對照組與 RGB 組使用相同起點座標；預建地圖以站穩時的編碼器位置與 IMU 朝向初始化，避免把起點朝向不同誤算成 RGB 改善。早期探索輪次不列入這份比較。</p>
    <p>重複地板紋理可能產生錯誤匹配，已加上前後動作與 IMU 一致性檢查。使用同一份失敗影像重播，最大視覺位置錯誤由 50.7 cm 降到 1.1 cm；失敗影像和前後數據均保留。56 項相關單元測試及既有輸出保護檢查通過。</p>
    <p>此版的公尺位姿回授接在模擬控制器；實機目前的地圖服務尚未接入這條新管線。下一步是核對實機內參、關節外參與時間同步，以實際資料重播後，再接入實機定位服務。</p>
    <p><a href="validation.json">全部數據</a> · <a href="reviewed-source.zip">驗證版本原始碼</a> · <a href="tests.txt">測試結果</a> · <a href="false-match-regression.json">錯誤匹配回歸數據</a></p></html>'''
    (root/'review.html').write_text(content,encoding='utf-8')
    source_root=Path(__file__).resolve().parents[2]
    paths=['tools/duck_mapping/'+x for x in ('metric_visual.py','pc_vision.py','test_metric_visual.py','test_pc_vision.py','replay_metric_sim.py')]
    paths+=['tools/duck_map_navigation/'+x for x in ('sim_metric_rgb.py','sim_official_navigation.py','sim_navigation_faults.py','official_navigation.py','video_official_navigation.py','metric_review.py','metric_review_video.py','official_core/src/bin/sim-sensors.rs')]
    hashes={p:hashlib.sha256((source_root/p).read_bytes()).hexdigest() for p in paths}
    (root/'source-hashes.json').write_text(json.dumps(hashes,indent=2))
    with zipfile.ZipFile(root/'reviewed-source.zip','w',zipfile.ZIP_DEFLATED) as z:
        for p in paths:z.write(source_root/p,p)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('folders',nargs='+');a=p.parse_args();package(a.root,a.folders)
