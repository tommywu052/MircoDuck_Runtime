"""Record real policy-driven MuJoCo states, then render them without re-simulation.

Offline only. Recording does not alter the controller or feed truth into it.
The extra 'surprise' case introduces a mocap obstacle at t=8 s.
"""
import argparse
import json
import math
from pathlib import Path

from sim_official_navigation import Simulation, run, mujoco, np, ROOT, inverse_apply

BUILD = Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release')
CASES = {
    'route': ([[.5, 0], [1, .5], [0, 0]], 150, True, '三點往返'),
    'detour': ([[1, 0]], 140, False, '繞過已知箱子'),
    'noise': ([[.5, 0], [1, .5], [0, 0]], 150, True, '結構遮擋與單格雜訊'),
    'blocked': ([[1, 0]], 45, False, '地圖未標示的固定障礙'),
    'surprise': ([[1, 0]], 45, False, '行走中出現障礙'),
}


class RecordedSimulation(Simulation):
    def __init__(self, out, case):
        goals, _, feedback, _ = CASES[case]
        super().__init__(BUILD, goals, 'route' if case == 'surprise' else case, feedback)
        self.out, self.case = out, case
        self.video_states = []
        self.video_metadata = []

    def configure_spec(self, spec):
        super().configure_spec(spec)
        if self.case == 'surprise':
            body = spec.worldbody.add_body(name='appearing-obstacle', mocap=True, pos=[.5, 0, -2])
            body.add_geom(name='appearing-box', type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[.1, .3, .25], group=0)

    def step(self, model, data, step):
        if step == 0:
            mujoco.mj_saveModel(model, str(self.out / 'scene.mjb'), None)
        if self.case == 'surprise' and data.time >= 8:
            data.mocap_pos[0] = [.5, 0, .25]
            mujoco.mj_forward(model, data)
        super().step(model, data, step)
        if step % 40 == 0 or self.done:
            self.video_states.append(data.qpos.copy())
            self.video_metadata.append(dict(
                t=float(data.time), row=self.rows[-1] if self.rows else None,
                index=self.index, command=list(self.command), arrivals=len(self.results),
                contacts=self.contact_count, failure=self.failure, done=self.done,
                pending=self.pending_arrival, mocap=data.mocap_pos.tolist(),
                truth_origin=self.truth_origin))

    def close(self, out):
        super().close(out)
        report = json.loads((out / 'navigation.json').read_text())
        report['video_case'] = self.case
        if self.case == 'surprise':
            report['scenario'] = 'surprise'
            report['obstacle_appears_s'] = 8.
            after = [r for r in self.rows if r['t'] >= 8.]
            stopped = next((r for r in after if not any(r['command'])), None)
            translation_stopped = next((r for r in after if not any(r['command'][:2]) and r['obstacle']['level'] == 'blocked'), None)
            report['first_zero_command_after_obstacle_s'] = stopped['t'] if stopped else None
            report['first_obstacle_translation_stop_s'] = translation_stopped['t'] if translation_stopped else None
            report['expected_obstacle_hold_pass'] = bool(translation_stopped and translation_stopped['t'] < 9 and self.contact_count == 0)
        (out / 'navigation.json').write_text(json.dumps(report, indent=2))
        np.savez_compressed(out / 'recorded-states.npz', qpos=np.asarray(self.video_states))
        (out / 'video-metadata.json').write_text(json.dumps(self.video_metadata))


def record(out, case):
    f = RecordedSimulation(out, case)
    try:
        run(out, motor='native_m6', seconds=CASES[case][1], physics_hz=1000,
            feedback=f, walk_start=5, walk_end=CASES[case][1], record=False)
    finally:
        if out.exists():
            f.close(out)


def render(out, case, preview=False):
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont
    model = mujoco.MjModel.from_binary_path(str(out / 'scene.mjb'))
    data = mujoco.MjData(model)
    model.vis.global_.offwidth = 800
    model.vis.global_.offheight = 560
    # Visual styling only, after physics recording has finished.
    for name in ['north', 'south', 'east', 'west', 'box', 'unexpected-box', 'appearing-box']:
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        if gid >= 0:
            model.geom_rgba[gid] = [.72, .40, .17, 1] if 'box' in name else [.38, .46, .53, 1]
    qpos = np.load(out / 'recorded-states.npz')['qpos']
    metadata = json.loads((out / 'video-metadata.json').read_text())
    report = json.loads((out / 'navigation.json').read_text())
    metric_mode='rgb_metric_enabled' in report
    camera_data=None
    if metric_mode and (out/'camera-frames.npz').exists():
        with np.load(out/'camera-frames.npz') as saved:
            camera_data=dict(images=saved['images'],t=saved['t'])
    comparisons=[json.loads(x) for x in (out/'pose-comparison.jsonl').read_text().splitlines()] if metric_mode else []
    comparison_times=np.array([x['t'] for x in comparisons]);native_trail=[]
    fontpath = 'C:/Windows/Fonts/msjh.ttc'
    fonts = {n: ImageFont.truetype(fontpath, n) for n in [17, 20, 24, 30]}
    cam = mujoco.MjvCamera()
    cam.azimuth = 115
    cam.elevation = -32
    cam.distance = 1.15
    renderer = mujoco.Renderer(model, height=560, width=800)
    writer = None if preview else imageio.get_writer(str(out / 'review.mp4'), fps=25,
                codec='libx264', quality=6, macro_block_size=1, ffmpeg_log_level='error')
    truthtrail, esttrail = [], []
    body = model.body('trunk_base').id
    def point(p):
        return (round(870 + (p[0] + .3) * 230), round(440 - (p[1] + .45) * 230))
    try:
        indices = [min(len(metadata)-1, 400)] if preview else range(len(metadata))
        for i in indices:
            m = metadata[i]
            data.qpos[:] = qpos[i]
            data.time = m['t']
            if model.nmocap:
                data.mocap_pos[:] = m['mocap']
            mujoco.mj_forward(model, data)
            cam.lookat[:] = data.xpos[body] + np.array([.12, 0, .04])
            if report.get('physical_obstacles'):
                # Keep all props visible, so an open patch around the robot
                # cannot be mistaken for an obstacle-free qualification scene.
                cam.lookat[:] = [.65,.25,.10]
                cam.distance = 2.7
                cam.elevation = -48
            renderer.update_scene(data, camera=cam)
            canvas = Image.new('RGB', (1280, 720), '#101e2b')
            canvas.paste(Image.fromarray(renderer.render().copy()), (12, 87))
            d = ImageDraw.Draw(canvas)
            def txt(x, y, text, size=20, color='#e6edf3'):
                d.text((x, y), text, font=fonts[size], fill=color)
            title=CASES[case][3]+(' · RGB 修正開啟' if report.get('rgb_metric_enabled') else ' · RGB 修正關閉') if metric_mode else CASES[case][3]
            txt(20, 14, title, 30)
            txt(20, 55, f'一號機已保存 policy · MuJoCo 實際物理模擬 · 原速 1× · t = {m["t"]:.2f} s', 17)
            txt(840, 91, '平面軌跡（公尺）', 24)
            for v in [0, .5, 1]:
                x, _ = point([v, 0]); _, y = point([0, v])
                d.line((x, 142, x, 480), fill='#304252')
                if y >= 142:
                    d.line((845, y, 1260, y), fill='#304252')
                txt(x-10, 483, str(v), 17, '#8ea4b6')
            if case in ('detour', 'blocked') or case == 'surprise' and m['t'] >= 8:
                a, b = ((.45, -.25), (.70, .25)) if case == 'detour' else ((.5, -.3), (.7, .3))
                if case == 'surprise': a, b = (.4, -.3), (.6, .3)
                p, q = point(a), point(b)
                d.rectangle((p[0], q[1], q[0], p[1]), fill='#9c633b')
            if case == 'sudden_obstacle' and 8 <= m['t'] < 18:
                p, q = point([.37,-.25]), point([.53,.25])
                d.rectangle((p[0],q[1],q[0],p[1]),fill='#9c633b')
            for obstacle in report.get('physical_obstacles',[]):
                ox,oy=obstacle['xy'];sx,sy,_=obstacle['size']
                p,q=point([ox-sx/2,oy-sy/2]),point([ox+sx/2,oy+sy/2])
                rect=(p[0],q[1],q[0],p[1])
                d.rectangle(rect,fill='#9c633b' if obstacle['kind']=='box' else '#252b33')
                if obstacle['kind']=='cone':
                    cx,cy=point([ox,oy])
                    d.polygon([(cx,q[1]+2),(p[0]+2,p[1]-2),(q[0]-2,p[1]-2)],fill='#ff701a')
            row = m['row']
            if row:
                actual = inverse_apply(m['truth_origin'], data.xpos[body])
                truthtrail.append(point(actual)); esttrail.append(point(row['estimate']))
                if len(truthtrail) > 1:
                    if comparisons:
                        j=max(0,int(np.searchsorted(comparison_times,m['t'],side='right')-1))
                        native_trail.append(point(comparisons[j]['native']))
                        if len(native_trail)>1:d.line(native_trail,fill='#a2a6ff',width=2)
                    d.line(truthtrail, fill='#4cd6b3', width=3)
                    d.line(esttrail, fill='#ffbd66', width=2)
                for n, goal in enumerate(CASES[case][0]):
                    x, y = point(goal)
                    d.ellipse((x-7, y-7, x+7, y+7), outline='#ffffff', width=2)
                    txt(x+9, y-12, str(n+1), 17)
                x, y = point(row['estimate'])
                d.ellipse((x-5, y-5, x+5, y+5), fill='#ffbd66')
                yaw = row['yaw']
                d.line((x, y, x+22*math.cos(yaw), y-22*math.sin(yaw)), fill='#ffbd66', width=3)
                drift = math.dist(row['estimate'], actual) * 100
                txt(840, 543, f'估計與真值差：{drift:.1f} cm', 20)
                txt(840, 575, f'ToF：{row["obstacle"]["level"]}', 20)
            txt(840, 513, '綠：模擬真值    橘：最近控制估計', 17)
            txt(840, 607, f'估計到達 {m["arrivals"]}/{len(CASES[case][0])} 點 · 碰撞 {m["contacts"]}', 20)
            status = '準備站立' if m['t'] < 5 else ('停穩確認' if m['pending'] else '導航中')
            if row and not any(m['command']) and not m['pending'] and m['t'] >= 5:
                status = '零速 / 障礙觀測'
            if m['done']:
                status = '完成' if not m['failure'] else '停止：' + m['failure']
            if row and row.get('confidence',{}).get('state')=='motion_conflict':
                status='影像與里程計矛盾：已停步，定位尚未恢復'
            txt(22, 654, f'{status}　 v={m["command"][0]:.2f} m/s　ω={m["command"][2]:.2f} rad/s', 20)
            footer='RGB＋稀疏 64 點 ToF 幾何定位；紫：同路徑原生估計。理想標定，未部署實機。' if metric_mode else '理想 IMU；定位主要依接觸里程計；未設定終點朝向。模擬通過不代表實機精度。'
            txt(22, 688, footer, 17, '#a7bbcc')
            if camera_data is not None and m['t']>=5:
                j=max(0,int(np.searchsorted(camera_data['t'],m['t'],side='right')-1))
                picture=Image.fromarray(camera_data['images'][j]).resize((144,256))
                canvas.paste(picture,(24,377))
                d.rectangle((20,346,192,375),fill='#10222d')
                txt(24,350,'RGB 已右轉 90°',17)
            if m.get('fault'):
                txt(27,100,m['fault'],20,'#ffbd66')
                if row:
                    state=row.get('confidence',{}).get('state','unknown')
                    label={'metric_rgb':'RGB 幾何定位已通過並回授控制','observed':'RGB 資料正常（不代表定位正確）','rgb_unavailable':'RGB 暫不可用；ToF 獨立運作',
                           'motion_conflict':'影像與腿部位移矛盾；停止確認位置'}.get(state,state)
                    txt(27,130,label,17,'#ffffff')
            if case == 'noise':
                txt(27, 100, '注入：結構格 40 mm＋間歇單格 180 mm', 20, '#ffbd66')
            if case == 'surprise' and 8 <= m['t'] < 11:
                txt(27, 100, 't=8 s：前方障礙出現', 24, '#ffbd66')
            if preview:
                canvas.save(out / 'preview.png')
            else:
                writer.append_data(np.asarray(canvas))
            if not preview and i % 750 == 0:
                print('RENDER', case, i, '/', len(metadata), flush=True)
        if writer:
            # End card uses settled ground truth, rather than estimated arrival alone.
            card = Image.new('RGB', (1280, 720), '#101e2b'); d = ImageDraw.Draw(card)
            d.text((65, 70), CASES[case][3] + ' — 本次錄影結果', font=fonts[30], fill='white')
            lines = [f'估計到達：{len(report["arrivals"])}/{len(report["goals"])}　碰撞：{report["contacts"]}',
                     f'結束狀態：{report["failure"] or "completed"}']
            for n, arrival in enumerate(report['arrivals']):
                lines.append(f'第 {n+1} 點：估計誤差 {arrival["estimated_error_m"]*100:.1f} cm / 實際誤差 {arrival["truth_error_m"]*100:.1f} cm')
            if case in ('blocked', 'surprise'):
                lines.append('no_progress：持續受阻後結束導航；需另確認停步反應與碰撞結果。')
            lines += ['理想 IMU 與模擬馬達；仍需實機驗證。', '終點僅判斷位置，未要求最後朝向。']
            if report.get('final_confidence',{}).get('state')=='motion_conflict':
                lines.insert(2,'已偵測錯誤位移並停步；尚未成功恢復定位。')
            for n, line in enumerate(lines):
                d.text((65, 150+58*n), line, font=fonts[24], fill='#d4e4ef')
            for _ in range(100):
                writer.append_data(np.asarray(card))
    finally:
        if writer: writer.close()
        renderer.close()
    print('VIDEO DONE', out, flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--case', choices=CASES, required=True)
    p.add_argument('--render-only', action='store_true')
    p.add_argument('--preview', action='store_true')
    a = p.parse_args()
    if not a.render_only:
        record(a.out, a.case)
    render(a.out, a.case, a.preview)
