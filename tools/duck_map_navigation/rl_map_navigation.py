"""Candidate board map UI: continuous goal requests with PC ToF RL inference.

Runs alongside the old UI on port 8097; both use the SAME manual-priority
gateway. Startup and preview never acquire motion ownership. No padd restart.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import secrets
import signal
import threading
import time

import leg_navigation as leg
import map_navigation as maps
from official_navigation import gate_command
from rl_transport import PolicyClient, checked_command, sensor_packet
from shared_navigation import NavigationHardware, shared_routes
from native_handoff import navigation_dispatch


def validate_isolated_runtime(raw, walker):
    if raw.get('navigation_handoff') != 3:
        raise ValueError('導航尚未切回與手柄共用的原行走／站立模型')
    loaded = raw.get('navigation_walker')
    if not loaded or not walker or Path(loaded).resolve() != Path(walker).resolve():
        raise ValueError('導航使用的原行走模型與控制程式不一致')


def validate_proven_manifest(manifest, current):
    # Never relabel the withdrawn R7 checkpoint as trained for the saved walker.
    proven = '24267be20b81ecfea545512d1832f4c9a49d416dc35fde2314c8505760e99402'
    if current != proven or manifest.get('walker_sha256') != proven:
        raise ValueError('此版僅接受一號機已實證的原行走模型')
    binding = manifest.get('low_level_contract') or {}
    if (binding.get('version') != 3 or binding.get('weights_frozen') is not True
            or binding.get('walker_sha256') != proven
            or binding.get('stand_sha256') != '783951c98a745a80994abad3dc18681916648c7012a51dc0fe34732edc3d48c4'):
        raise ValueError('避障 RL 尚未完成原行走／站立模型的配套驗證')


class RLMapFeed(maps.MapFeed):
    # Separate ToF subscription ownership from the unchanged navigation UI.
    # An idle/closing old page must not deactivate the candidate's sensor lease.
    tof_owner = 'rl-map-navigation'


class RLRouteManager(maps.RouteManager):
    def transform_page(self, page):
        page = page.replace('Duck · 地圖導航', 'Duck · RL 地圖導航候選版')
        page = page.replace('每段最多 30 cm，段間會停穩並更新位置。',
                            '持續追蹤目標，由 PC 上的 RL 根據 ToF 調整速度，不按 30 cm 分段停走。')
        page = page.replace('可選抵達朝向（容許差 10°）；轉向後會再次檢查位置。',
                            '本版先驗證位置抵達，不指定最後朝向。')
        page = page.replace("$('arrival-mode').disabled=active;", "$('arrival-mode').disabled=true;")
        page = page.replace('已完成 ${state.active.legs} 段',
                            '${state.active.phase===\'holding\'?\'等待新鮮資料，目標保留\':state.active.phase===\'settling\'?\'已停步，確認落點\':\'持續導航中\'}')
        page = page.replace('單段導航未能在 90 秒內完成', '本次目標未能在 180 秒內完成')
        page = page.replace('已完成導航，停步前地圖估計距目標', '已完成導航，停穩後地圖估計距目標')
        page = page.replace('已交由板端執行；網頁中斷仍會繼續本次目標',
                            '已交由板端與 PC 執行；網頁中斷不取消目標，PC 中斷會暫停移動')
        if self.routing == 'direct':
            page = page.replace('路線長度 ${fmt(plan.length_m)} m', '目標直線距離 ${fmt(plan.length_m)} m')
            page = page.replace('${plan.unknown_clearance_advisory?"已檢查已知障礙；周邊未知僅提示":"已檢查通行空間"}',
                                '連線表示目標方向，不代表已規劃無障礙路線')
            page = page.replace('路線可通行；能否開始請看按鈕下方的即時狀態。',
                                '目標可選；途中由 RL 與即時 ToF 處理障礙，尚未驗證可到達。')
        return page

    def __init__(self, driver, feed, runs, *, policy_port=8098, routing='astar', walker=None):
        super().__init__(driver, feed, runs, advisory_map=True)
        self.policy_port, self.routing = policy_port, routing
        self.walker = Path(walker) if walker else None
        self.dispatch = threading.RLock()
        self.model_status = {}
        self.preflight_error = '等待 RL 模型與感測介面檢查'
        self.monitor_halt = threading.Event()
        self.monitor = threading.Thread(target=self.preflight_loop, daemon=True)
        self.monitor.start()

    def preflight_loop(self):
        while not self.monitor_halt.is_set():
            client = PolicyClient(port=self.policy_port)
            try:
                # Diagnose the installed sensor interface before asking the PC.
                # Otherwise a missing tunnel masks the actual deployment gap.
                with self.driver.lock:
                    raw, received = self.driver.raw_state, self.driver.raw_received
                if not raw:
                    raise ValueError('等待機器人原始關節與 IMU 資料')
                missing = []
                if raw.get('velocities') is None:
                    missing.append('關節速度')
                if (raw.get('imu') or {}).get('gyro') is None:
                    missing.append('軀幹角速度')
                if missing:
                    raise ValueError('控制程式尚未輸出實測'+'、'.join(missing)+'；RL 尚未啟用')
                validate_isolated_runtime(raw, self.walker)
                with self.feed.lock:
                    frame = self.feed.obstacle.get('raw_frame')
                sensor_packet(raw, received, frame)
                status = client.call(op='status')
                if status.get('ready') is False:
                    raise ValueError(status.get('reason') or 'RL 推論服務尚未準備好')
                manifest = status.get('manifest') or {}
                if not self.walker or not self.walker.is_file():
                    raise ValueError('請指定實際使用的一號機 walking policy 檔案')
                current = hashlib.sha256(self.walker.read_bytes()).hexdigest()
                if manifest.get('walker_sha256') != current:
                    raise ValueError('RL 訓練用 walker 與本次 walking policy 不一致')
                validate_proven_manifest(manifest, current)
                for name, expected in manifest.get('walker_external_files', {}).items():
                    path = (self.walker.parent/name).resolve()
                    if (not path.is_relative_to(self.walker.parent.resolve()) or not path.is_file()
                            or hashlib.sha256(path.read_bytes()).hexdigest() != expected):
                        raise ValueError('Walking policy 外部權重與候選模型不一致')
                validation = manifest.get('validation', {})
                if not (validation.get('deployment_ready') is True or
                        (validation.get('supervised_trial_ready') is True and
                         validation.get('runtime_handoff_version') == 3 and
                         validation.get('scope') == 'supervised_physical_trial')):
                    raise ValueError('RL 模型尚未完成實機測試前的整合檢查')
                with self.lock:
                    self.model_status, self.preflight_error = status, ''
            except Exception as e:
                with self.lock:
                    self.preflight_error = str(e)
            finally:
                client.close()
            self.monitor_halt.wait(2.)

    def entry_snapshot(self):
        snap = self.feed.snapshot(False)
        if snap.get('mode') != 'navigation':
            raise ValueError('請先切換導航模式，固定底圖')
        with self.feed.lock:
            if not self.feed.confidence.snapshot(time.monotonic_ns())['arrival_allowed']:
                raise ValueError('定位正在確認中')
        return snap

    def plan(self, goal, arrival_yaw=None):
        if arrival_yaw is not None:
            raise ValueError('本版 RL 先驗證位置抵達；請選擇不指定抵達朝向')
        if not leg.finite_pair(goal):
            raise ValueError('目標座標不正確')
        with self.lock:
            if self.active:
                raise ValueError('請先停止目前目標')
            snap = self.feed.snapshot(False)
            if not snap['grid'].safe(goal):
                raise ValueError('請選已觀測且具有機身空間的目標')
            if math.dist(snap['pose'][:2], goal) < .12:
                raise ValueError('請選距目前至少 12 cm 的目標')
            if self.routing == 'astar':
                plan = snap['grid'].plan_test_departure(snap['pose'][:2], goal)
            else:
                plan = dict(points=[snap['pose'][:2], goal], length_m=math.dist(snap['pose'][:2], goal),
                            map_version=snap['grid'].version, clearance_radius_m=snap['grid'].radius)
            plan.update(id=secrets.token_hex(12), goal=list(goal), arrival_yaw=None,
                        map_id=snap['map_id'], epoch=snap['epoch'], start=snap['pose'],
                        routing=self.routing, path_is_guidance_only=self.routing == 'direct')
            self.preview = plan
            return plan

    def start(self, plan_id):
        with self.lock:
            if self.active:
                raise ValueError('已有導航執行中')
            if self.preflight_error:
                raise ValueError(self.preflight_error)
            if not self.preview or self.preview['id'] != plan_id:
                raise ValueError('請先選點預覽')
            snap = self.entry_snapshot()
            if (snap['map_id'], snap['epoch']) != (self.preview['map_id'], self.preview['epoch']):
                raise ValueError('地圖或定位已改變，請重新選點')
            blockers = self.driver.blockers(False)
            if blockers:
                raise ValueError('；'.join(blockers))
            identifier = time.strftime('%Y%m%d-%H%M%S')+'-'+secrets.token_hex(3)
            run = dict(id=identifier, lease=secrets.token_hex(20), goal=self.preview['goal'],
                       map_id=snap['map_id'], epoch=snap['epoch'], plan=dict(self.preview),
                       start_pose=snap['pose'], phase='starting', legs=[], trace=[],
                       connection=dict(count=0, max_gap_s=0., recent_delays=[]), heartbeat=time.monotonic(),
                       stop=threading.Event(), reason=None, started_unix=time.time())
            self.active = run
            self.worker = threading.Thread(target=self.run, args=(run,), daemon=True)
            self.worker.start()
            return dict(id=identifier, lease=run['lease'])

    def stop(self, reason='operator_stop'):
        # Share the dispatch lock: no inference result may issue motion after Stop.
        with self.dispatch:
            with self.lock:
                if self.active:
                    self.active['reason'] = reason
                    self.active['stop'].set()
            self.driver.backend.call('robot.stop')

    def run(self, run):
        folder = self.runs/run['id']
        folder.mkdir()
        client = PolicyClient(port=self.policy_port)
        outcome, endpoint, sequence = 'error', run['start_pose'], 0
        applied = [0., 0., 0.]
        last_received = 0.
        deadline = time.monotonic()+180.
        terminal = False
        interrupted = False
        stage = 'recording_setup'
        try:
            run['recording'] = maps.ensure_navigation_recording(False)
            leg.write_json(folder/'request.json', {k:run[k] for k in
                           ('id','goal','map_id','plan','start_pose','started_unix')})
            stage = 'policy_session_start'
            client.call(op='start', run=run['id'], goal=run['goal'])
            stage = 'policy_step_loop'
            with (folder/'rl-trace.jsonl').open('w', encoding='utf-8') as log:
                while not run['stop'].is_set():
                    if time.monotonic() >= deadline:
                        outcome = 'timeout'; break
                    self.driver.backend.ensure_control()
                    self.feed.touch()
                    with self.driver.lock:
                        raw = self.driver.raw_state
                        received = self.driver.raw_received
                    if raw and (raw.get('safety', {}).get('fallen') or raw.get('safety', {}).get('limp')):
                        outcome = 'robot_not_ready'; break
                    if raw and raw.get('policy') not in ('stand', 'walk'):
                        outcome = 'robot_policy_changed'; break
                    try:
                        snap = self.entry_snapshot()
                        if (snap['map_id'], snap['epoch']) != (run['map_id'], run['epoch']):
                            outcome = 'map_or_robot_epoch_changed'; break
                        endpoint = snap['pose']
                        with self.feed.lock:
                            obstacle = dict(self.feed.obstacle)
                            obstacle_age = time.monotonic()-self.feed.obstacle_at
                        state, tof = sensor_packet(raw, received, obstacle.get('raw_frame'))
                        with self.driver.lock:
                            pose_stamp = self.driver.received
                        if received == last_received:
                            run['stop'].wait(.003); continue
                        last_received = received
                        now = time.monotonic()
                        target = None
                        if self.routing == 'astar':
                            plan = snap['grid'].plan_test_departure(endpoint[:2], run['goal'])
                            target = snap['grid'].next_leg(plan['points'], maximum=.45)
                            with self.lock:
                                run['plan'].update(plan)
                        sequence += 1
                        packet = dict(pose=endpoint, state=state, tof=tof, now=now,
                                      pose_stamp=pose_stamp, target=target)
                        applied_feedback = raw.get('move', {}).get('applied', applied)
                        reply = client.call(op='step', run=run['id'], sequence=sequence,
                                            applied=applied_feedback, input=packet,
                                            interrupted=interrupted)
                        if reply.get('run') != run['id'] or reply.get('sequence') != sequence:
                            raise RuntimeError('Policy reply does not match current request')
                        command = checked_command(reply['command'])
                        if time.monotonic()-received > .25 or time.monotonic()-now > .2:
                            raise TimeoutError('Policy command input expired')
                        # Fresh geometry assessment, independent of the RPC snapshot.
                        with self.feed.lock:
                            obstacle = dict(self.feed.obstacle)
                            obstacle_age = time.monotonic()-self.feed.obstacle_at
                        if obstacle_age > .25 or not obstacle.get('official_model'):
                            raise TimeoutError('Waiting for fresh obstacle geometry')
                        else:
                            command = gate_command(command, obstacle)
                        terminal = reply['terminal']
                        if terminal:
                            command = [0., 0., 0.]
                        with self.dispatch:
                            if run['stop'].is_set():
                                break
                            self.driver.backend.ensure_control()
                            method, params = navigation_dispatch(reply, command)
                            self.driver.backend.call(method, params)
                            applied = command
                            interrupted = False
                        with self.lock:
                            run['phase'] = reply['phase']
                        log.write(json.dumps(dict(t=time.monotonic(), pose=endpoint, input=packet,
                                                  output=reply, applied=applied,
                                                  native_policy=raw.get('policy'),
                                                  navigation_walker_active=raw.get('navigation_walker_active'),
                                                  clearance_mm=obstacle.get('clearance_mm')))+'\n')
                        if terminal:
                            outcome = reply['phase']; break
                    except (OSError, ValueError, KeyError, RuntimeError) as e:
                        # Temporary missing input holds at zero; the destination
                        # survives. A lost PC session requires an explicit restart.
                        with self.dispatch:
                            self.driver.backend.call('robot.stop')
                            applied = [0., 0., 0.]
                            interrupted = True
                        with self.lock:
                            run['phase'] = 'holding'
                        log.write(json.dumps(dict(t=time.monotonic(), event='hold', reason=str(e)))+'\n')
                        if 'session lost' in str(e):
                            outcome = 'policy_session_lost'; break
                        run['stop'].wait(.05)
                if run['stop'].is_set():
                    outcome = run['reason'] or 'operator_stop'
        except Exception as e:
            outcome = str(e)
        finally:
            with self.dispatch:
                try:
                    self.driver.backend.call('robot.stop')
                except Exception:
                    pass
            try:
                client.call(op='stop', run=run['id'])
            except Exception:
                pass
            client.close()
            summary = dict(id=run['id'], result=outcome, ended_unix=time.time(), map_id=run['map_id'],
                           goal=run['goal'], pose=endpoint, final_error_m=math.dist(endpoint[:2], run['goal']),
                           estimated_goal_error_m=math.dist(endpoint[:2], run['goal']), arrival_tolerance_m=.10,
                           controller='isaac-tof-rl', routing=self.routing, hardware_accuracy_validated=False,
                           last_stage=stage, policy_step_requests=sequence)
            leg.write_json(folder/'result.json', summary)
            with self.lock:
                self.last_result, self.active = summary, None

    def status(self):
        value = super().status()
        value.update(controller='isaac-tof-rl', routing=self.routing, rl=self.model_status,
                     execution_mode='board_goal_pc_rl', rl_problem=self.preflight_error)
        if self.preflight_error:
            value['can_start'] = False
            value['blockers'] = value.get('blockers', [])+[self.preflight_error]
        return value

    def close(self):
        self.monitor_halt.set()
        self.monitor.join(1.)
        super().close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', type=int, default=8097)
    p.add_argument('--policy-port', type=int, default=8098)
    p.add_argument('--walker', type=Path, required=True)
    p.add_argument('--routing', choices=['direct', 'astar'], default='astar')
    p.add_argument('--runs', type=Path, default=Path('/var/lib/duck-navigation-ui/rl-runs'))
    args = p.parse_args()
    backend = NavigationHardware('/run/robotd.sock', args.runs/'owner.json')
    driver = leg.Manager(backend, Path(__file__).parent/'duck-nav-core', args.runs/'telemetry')
    feed = RLMapFeed(driver, unknown_clearance_advisory=True)
    manager = shared_routes(RLRouteManager)(driver, feed, args.runs, policy_port=args.policy_port,
                                           routing=args.routing, walker=args.walker)
    server = maps.server(manager, '0.0.0.0', args.port)
    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        server.serve_forever(.1)
    finally:
        manager.close()
        server.server_close()


if __name__ == '__main__':
    main()
