"""Write evidence and next-stage plan after all official-field reports exist."""
import argparse
import json
from pathlib import Path
import statistics
import time

from summarize_hold_comparison import aggregate, compare


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--job', type=Path, required=True)
    p.add_argument('--development-status', type=Path)
    args = p.parse_args(); job = args.job.resolve()
    seeds = [9274, 9374, 9474]
    official = aggregate([job/f'official-mixed-{s}/report.json' for s in seeds])
    original = aggregate([job/f'candidate-nav-mixed-{s}/report.json' for s in seeds])
    fixed = aggregate([job/f'arrival-stand-mixed-{s}/report.json' for s in seeds])
    assessment = compare(official, fixed)
    barrier = compare(aggregate([job/'official-barrier-9275/report.json']),
                      aggregate([job/'arrival-stand-barrier-9275/report.json']))
    before = compare(official, original)
    videos = {}
    for layout in ['barrier', 'slalom']:
        folder = job/f'arrival-stand-video-{layout}'
        r = json.loads((folder/'report.json').read_text())
        annotation = json.loads((folder/'goal-review.json').read_text())
        videos[layout] = dict(file=str(folder/'goal-review.mp4'), goal_arrivals=r['goal_arrivals'],
                             collisions=r['collision_events'], falls=r['fall_events'], annotation=annotation)
    windows = []
    for seed in seeds:
        r = json.loads((job/f'arrival-stand-mixed-{seed}/report.json').read_text())
        windows.extend(w['displacement_m'] for w in r['zero_command_five_second_windows'] if w['had_reached_goal'])
    criterion = assessment['safe_rate_criterion_met'] and barrier['safe_rate_criterion_met']
    result = dict(completed_unix=time.time(), training='R7 weights unchanged, selected model_3000',
                  change='Use saved standing actor only after native goal capture and zero delivered command',
                  official_vs_original=before, official_vs_arrival_stand=assessment, barrier=barrier,
                  official_relative_safe_arrival_criterion_met=criterion,
                  deployment_ready=False, hardware_deployed=False, robot_commands_sent=0,
                  next_stage='static inference and runtime handoff verification before short supervised gait tests'
                             if criterion else 'further official-field simulation repair',
                  zero_command_5s_drift=dict(count=len(windows), median_m=statistics.median(windows) if windows else None,
                                            maximum_m=max(windows) if windows else None,
                                            scope='Official mixed environment retains native randomized pushes; not physical localization accuracy'),
                  tests=dict(relative_acceptance_and_selected_model=10, mode_selection=2), videos=videos,
                  limitations=['Official arrival radius is 20 cm, distinct from current map-controller 8 cm capture.',
                               'Arrival-only standing handoff is a simulation adapter; verify/match live runtime selection before movement.',
                               'RGB/ToF map-pose errors, live network and real actuator behavior are not validated by this field benchmark.',
                               'Original and corrected completed counts differ because failures trigger resets.',
                               'User explicitly confirmed ten percentage points; alternative relative 10% is informational only.'])
    (job/'deployment-stage-review.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    status = '符合' if criterion else '尚未符合'
    text = f'''官方對照與實機前驗證（2026-11-27）

R7 沒有再增加訓練；這次固定 model_3000，只修正抵達後的行走／站立交接。
使用者已確認：成功率最多比官方低 10 個百分點。相對 10% 的替代數字只作資訊展示，不作驗收門檻。

官方混合場：{official['completed_safe_goal_episodes']}/{official['completed_episodes']}（{100*official['safe_rate']:.2f}%）。
修正前：{original['completed_safe_goal_episodes']}/{original['completed_episodes']}（{100*original['safe_rate']:.2f}%）。
抵達後切站立：{fixed['completed_safe_goal_episodes']}/{fixed['completed_episodes']}（{100*fixed['safe_rate']:.2f}%）。
修正版與官方差 {assessment['difference_percentage_points']:.2f} 個百分點；最低可接受成功率 {100*assessment['minimum_accepted_safe_rate']:.2f}%。混合場與單障礙場均依使用者確認的門檻判定：{status}。
單障礙場：官方 {100*barrier['official_safe_rate']:.2f}%，修正版 {100*barrier['candidate_safe_rate']:.2f}%，差 {barrier['difference_percentage_points']:.2f} 個百分點。
最後仍在目標區：官方 {official['completed_retained_goal_episodes']}/{official['completed_episodes']}，修正前 {original['completed_retained_goal_episodes']}/{original['completed_episodes']}，修正版 {fixed['completed_retained_goal_episodes']}/{fixed['completed_episodes']}。
碰撞／跌倒：官方 {official['collision_events']}/{official['fall_events']}，修正前 {original['collision_events']}/{original['fall_events']}，修正版 {fixed['collision_events']}/{fixed['fall_events']}。

先測試過「所有零速都切站立」，空地保持改善，但第一組混合場只有 70/118 安全抵達；此版本沒有選為實機候選。現在的版本只在已捕捉目標且實際指令為零時切換，保持到達前的模型選擇不變。官方場景、獎勵、PPO 與到達判定均未修改。

接下來依序執行：
1. 靜態推論：核對實際走路／站立權重、61 維步態輸入、ToF 方向與時間、goal 座標轉換及 runtime 的模型切換條件；不送馬達。尤其不能把「任何零速切站立」與「抵達後切站立」混用。
2. 核對一致後，再做空曠短距離前進、轉向與零速保持 5～10 秒，分別記錄實際距離、角度和停步漂移。這一步確認實機動作，不能由模擬成功率代替。
3. 通過上述核對後才做單障礙繞行、PC 斷線／恢復，以及地圖三點往返。地圖定位與估計漂移另行衡量。

官方抵達範圍為 20 cm；現有地圖控制的 8 cm 捕捉範圍還需要獨立整合驗證。此次沒有修改實機服務、沒有部署、沒有發出動作。影片是特定回合，不能取代整批成功率；失敗影片亦保留。
'''
    (job/'REVIEW.txt').write_text(text,encoding='utf-8')
    with (job/'REVIEW.txt').open('a', encoding='utf-8') as f:
        f.write('\n影片核對（保留原先指定種子，不挑選成功影片）：\n')
        for layout, video in videos.items():
            a = video['annotation']
            f.write(f"{layout}: {a['frames']} frames @ {a['fps']} Hz; "
                    f"first entry={a['first_observed_inside_s']} s; "
                    f"last visible distance={100*a['last_displayed_distance_m']:.2f} cm; "
                    f"collisions={video['collisions']}; falls={video['falls']}.\n")
        f.write('影片最後一筆資料可能是環境重置後的新目標；上列距離採最後可見、重置前的資料。單支影片不代表整批成功率。\n')
    if args.development_status:
        s=json.loads(args.development_status.read_text())
        s.update(status='r7_arrival_stand_official_comparison_complete', active_training=None, active_validation=None,
                 latest_review=str(job/'deployment-stage-review.json'), deployment_ready=False, updated_unix=time.time(),
                 next_step=result['next_stage'], r7_arrival_stand_review=dict(official=official['safe_rate'],
                     original=original['safe_rate'], corrected=fixed['safe_rate'], relative_criterion_met=criterion))
        args.development_status.write_text(json.dumps(s,ensure_ascii=False,indent=2))
    print(json.dumps(dict(criterion_met=criterion,official=official['safe_rate'],original=original['safe_rate'],
                         corrected=fixed['safe_rate'],deployment_ready=False)))


if __name__=='__main__':main()
