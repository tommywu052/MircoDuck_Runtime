"""Board-owned wander sessions on the existing strict map route supervisor.

Boot observes only. Explicit Start grants a bounded session. Browser heartbeat
is a lease here; route and leg watchdogs independently stop stale control.
"""
import argparse
import json
import math
from pathlib import Path
import secrets
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'duck_map_navigation'))
import leg_navigation as leg
from map_navigation import MapFeed, RouteManager, browser_state
from wander import Wander, REVISION


class ToFOnlyFeed(MapFeed):
    """Do not consume RGB motion/pose feedback for autonomous wandering."""
    require_recent_match = True
    tof_owner = 'autod-display'

    def visual_poll(self):
        return

    def snapshot(self, require_depth=True, allow_blocked_turn=False):
        snap=super().snapshot(require_depth,allow_blocked_turn)
        if not self.demo:
            with self.lock:
                tracking=dict(self.status.get('tracking') or {})
            visual=tracking.get('visual') or {}
            visual_stamp=visual.get('t_ns',0) if visual.get('accepted') else 0
            match=tracking.get('last_match_ns') or 0
            if visual_stamp and match<=visual_stamp:
                raise ValueError('RGB 回授已停用；請先讓 ToF 在已建圖區域重新確認定位')
            age=time.monotonic()-match/1e9
            if not match or age<0 or (self.require_recent_match and age>10.):
                raise ValueError('等待 ToF 地圖重新確認定位；請在已建圖區域手動觀察牆角')
        return snap


class GuardedRoutes(RouteManager):
    session_guard = None

    def check(self, run):
        if self.session_guard:
            self.session_guard()
        return super().check(run)


class Autod:
    def __init__(self, routes, runs, clock=time.monotonic):
        self.routes = routes
        self.runs = Path(runs)
        self.runs.mkdir(parents=True, exist_ok=True)
        self.clock = clock
        self.lock = threading.RLock()
        self.session = None
        self.last = None
        self.worker = None
        self.routes.session_guard = self.guard

    def guard(self):
        with self.lock:
            s = self.session
            if not s or s['stop'].is_set():
                raise RuntimeError(s['reason'] if s else 'no_wander_session')
            now = self.clock()
            if now - s['heartbeat'] > 2.:
                raise RuntimeError('browser_heartbeat_lost')
            if now >= s['deadline']:
                raise RuntimeError('session_complete')
            # Fresh map pose, independent of any active route.
            snap = self.routes.feed.snapshot(False)
            if (snap['map_id'], snap['epoch']) != s['identity']:
                raise RuntimeError('map_or_localization_changed')
            if not s['picker'].inside(snap['pose']):
                raise RuntimeError('wander_boundary_reached')
            return snap

    def start(self, seconds=60, radius=1.5, seed=7, mode='localized'):
        if mode!='localized':raise ValueError('Unsupported display mode')
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or not 10 <= seconds <= 300:
            raise ValueError('漫步時間須為 10～300 秒')
        if type(seed) is not int or not 0 <= seed <= 2**32-1:
            raise ValueError('Invalid seed')
        with self.lock:
            if self.session or self.routes.active or (self.worker and self.worker.is_alive()):
                raise ValueError('已有任務執行中')
            snap = self.routes.entry_snapshot()
            blockers = self.routes.driver.blockers(False)
            if blockers:
                raise ValueError('；'.join(blockers))
            if self.routes.advisory_map or snap['grid'].unknown_clearance_advisory:
                raise ValueError('自主漫步需要嚴格地圖通行檢查')
            picker = Wander(snap['pose'][:2], radius, seed)
            if picker.pick(snap['pose'], snap['grid'], self.clock()) is None:
                raise ValueError('沒有已知且足夠寬的漫步路線，請先補掃')
            now = self.clock()
            s = dict(id=time.strftime('%Y%m%d-%H%M%S')+'-'+secrets.token_hex(3),
                     lease=secrets.token_hex(24), heartbeat=now, deadline=now+seconds,
                     stop=threading.Event(), reason='operator_stop', picker=picker,
                     identity=(snap['map_id'], snap['epoch']), phase='survey', goal=None,
                     events=[], recoveries=0, started_unix=time.time(), seconds=seconds, radius=radius, seed=seed,mode=mode)
            self.session = s
            self.worker = threading.Thread(target=self.run, args=(s,), daemon=True)
            self.worker.start()
            return dict(id=s['id'], lease=s['lease'])

    def heartbeat(self, identifier, lease):
        with self.lock:
            s = self.session
            if not s or s['id'] != identifier or not secrets.compare_digest(s['lease'], lease or ''):
                raise ValueError('漫步已結束或控制權不符')
            # A late packet cannot revive an expired lease.
            if self.clock()-s['heartbeat'] > 2.:
                raise ValueError('控制連線已逾時，請重新開始')
            s['heartbeat'] = self.clock()

    def stop(self, reason='operator_stop'):
        with self.lock:
            if self.session:
                self.session['reason'] = reason
                self.session['stop'].set()
        self.routes.stop(reason)

    def stop_owned(self, identifier, lease):
        # The worker performs ordinary controller cleanup before publishing its
        # final result. Check and signal under the same lock as session creation.
        with self.lock:
            s=self.session
            if not s or s['id']!=identifier or not isinstance(lease,str) or not secrets.compare_digest(s['lease'],lease):
                raise ValueError('巡航場次或控制權不符')
            s['reason']='nooa_stop'
            s['stop'].set()

    def run(self, s):
        result = 'session_complete'
        try:
            while True:
                snap = self.guard()
                s['picker'].visit(snap['pose'], self.clock())
                s['phase'] = 'survey'
                # Stationary observation/rest between bouts; guards remain live.
                end = self.clock()+2.
                while self.clock() < end:
                    self.guard()
                    if s['stop'].wait(.05):
                        self.guard()
                snap = self.guard()
                goal = s['picker'].pick(snap['pose'], snap['grid'], self.clock())
                if goal is None:
                    result = 'no_safe_goal'
                    break
                plan = self.routes.plan(goal)
                self.guard()
                child = self.routes.start(plan['id'])
                s['goal'] = goal
                s['phase'] = 'walking'
                while self.routes.active:
                    snap = self.guard()
                    s['picker'].visit(snap['pose'], self.clock())
                    s['stop'].wait(.05)
                outcome = self.routes.last_result
                if not outcome or outcome['id'] != child['id']:
                    raise RuntimeError('route_result_missing')
                s['events'].append(dict(goal=goal, route_id=child['id'], result=outcome['result']))
                # Safety/manual faults never auto-resume or generate another goal.
                if outcome['result'] != 'arrived':
                    if self.recover(s, outcome):
                        continue
                    result = outcome['result']
                    break
        except Exception as e:
            result = str(e)
        finally:
            self.routes.stop(result)
            if self.routes.worker:
                self.routes.worker.join(13)
            summary = dict(id=s['id'], result=result, events=s['events'],
                           started_unix=s['started_unix'], ended_unix=time.time(),
                           seconds=s['seconds'], radius_m=s['radius'], seed=s['seed'],
                           recoveries=s['recoveries'], revision=REVISION, hardware_accuracy_validated=False)
            try:
                leg.write_json(self.runs/(s['id']+'.json'), summary)
            finally:
                with self.lock:
                    self.last = summary
                    self.session = None

    def recover(self, s, outcome):
        # Retry only a measured fresh obstacle. Stale sensors, gait failures,
        # operator stops and failed controller restoration require a new Start.
        if outcome['result'] != 'no_progress' or s['recoveries'] >= 2:
            return False
        if self.routes.driver.control_problem:
            return False
        with self.routes.feed.lock:
            o = dict(self.routes.feed.obstacle)
            age = time.monotonic()-self.routes.feed.obstacle_at
        if age > .25 or not o.get('fresh') or o.get('level') != 'blocked':
            return False
        snap = self.guard()
        pose = snap['pose']
        # Remember the wall in front, rather than the unreachable goal behind it.
        point = [pose[0]+.3*math.cos(pose[2]), pose[1]+.3*math.sin(pose[2])]
        s['picker'].remember_block(point, self.clock())
        s['recoveries'] += 1
        s['events'].append(dict(result='obstacle_reselect', blocked_point=point))
        return True

    def status(self):
        nav = browser_state(self.routes.status())
        nav['source']='ToF 地圖匹配＋腿部里程計（RGB 回授停用）'
        nav['motion_confidence']=dict(state='rgb_disabled',arrival_allowed=True,rgb_fresh=False)
        if not self.routes.active and nav.get('can_start'):
            try:
                snap=self.routes.feed.snapshot(False)
                if not snap['grid'].safe(snap['pose'][:2]):
                    nav['can_start']=False
                    nav['blockers'].append('目前位置缺少足夠寬的已建圖通道，請補掃或移至已確認空地')
            except (ValueError,RuntimeError) as e:
                nav['can_start']=False
                nav['blockers'].append(str(e))
        with self.lock:
            s = self.session
            return dict(revision=REVISION, rgb_feedback_enabled=False, navigation=nav, last_result=self.last,
                        active=None if not s else dict(id=s['id'], phase=s['phase'], goal=s['goal'],
                        remaining_s=max(0, s['deadline']-self.clock()), radius_m=s['radius']))

    def close(self):
        self.stop('server_shutdown')
        if self.worker:
            self.worker.join(15)
        self.routes.close()


def server(manager, host, port):
    token = secrets.token_hex(24)
    page = (HERE/'index.html').read_text(encoding='utf-8').replace('__TOKEN__', token).encode()

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(2.)

        def send(self, code, value):
            body = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'text/html; charset=utf-8' if isinstance(value, bytes) else 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if self.path.split('?',1)[0] == '/':
                self.send(200, page)
            elif self.path == '/api/state':
                self.send(200, manager.status())
            elif self.path == '/api/nooa-capabilities':
                self.send(200, dict(stop_owned=True))
            else:
                self.send(404, dict(error='not found'))

        def do_POST(self):
            if self.headers.get('X-Control-Token') != token or self.headers.get('Origin') != 'http://'+self.headers.get('Host', ''):
                self.send(403, dict(error='請從漫步頁操作'))
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 2048:
                    raise ValueError('Invalid request size')
                p = json.loads(self.rfile.read(size))
                if not isinstance(p, dict):
                    raise ValueError('Invalid request')
                if self.path == '/api/start':
                    args=dict(seconds=p.get('seconds',60),radius=p.get('radius',1.5),seed=p.get('seed',7))
                    if 'mode' in p:args['mode']=p['mode']
                    if 'showcase' in p:args['showcase']=p['showcase']
                    value = manager.start(**args)
                elif self.path == '/api/heartbeat':
                    manager.heartbeat(p.get('id'), p.get('lease'))
                    value = dict(ok=True)
                elif self.path == '/api/stop':
                    manager.stop()
                    value = dict(ok=True)
                elif self.path == '/api/stop-owned':
                    manager.stop_owned(p.get('id'),p.get('lease'))
                    value = dict(ok=True)
                else:
                    raise ValueError('Unknown operation')
                self.send(200, value)
            except (ValueError, RuntimeError, KeyError, OSError, TypeError) as e:
                self.send(409, dict(error=str(e)))

        def log_message(self, *args):
            pass

    http = ThreadingHTTPServer((host, port), Handler)
    http.daemon_threads = True
    return http


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--port', type=int, default=8096)
    p.add_argument('--runs', type=Path, default=Path('/var/lib/duck-autod'))
    p.add_argument('--demo-grid', type=Path)
    p.add_argument('--full-autod', action='store_true')
    a = p.parse_args()
    a.runs.mkdir(parents=True, exist_ok=True)
    from manual_priority import ManualPriorityHardware
    backend = leg.Demo() if a.demo_grid else ManualPriorityHardware('/run/robotd.sock', a.runs/'control-owner.json')
    if not backend.demo and backend.marker.exists():
        raise RuntimeError('上次控制權尚未恢復，請先執行 cleanup.py')
    from native_telemetry import DisplayDriver
    driver = (DisplayDriver if a.full_autod else leg.Manager)(backend, None, a.runs/'segments')
    feed = ToFOnlyFeed(driver, json.loads(a.demo_grid.read_text()) if a.demo_grid else None)
    # A valid mapd pose persists while stationary; matched evidence need not
    # repeat every ten seconds. mapd lost/epoch and live telemetry still gate it.
    feed.require_recent_match = not a.full_autod
    driver.command_filter = feed.filter_command
    routes = GuardedRoutes(driver, feed, a.runs/'routes')
    if a.full_autod:
        from full_service import FullAutod
        manager=FullAutod(routes,a.runs/'sessions')
    else:
        manager = Autod(routes, a.runs/'sessions')
    http = server(manager, a.host, a.port)
    button_server=None
    if a.full_autod and not a.demo_grid:
        from tof_health import ToFHealth
        manager.tof_monitor=ToFHealth()
        from gamepad_control import serve as serve_buttons
        button_server=serve_buttons(manager)
    def shutdown(*_):
        manager.stop('server_shutdown')
        threading.Thread(target=http.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        print(json.dumps(dict(event='waiting_for_explicit_start', port=a.port)), flush=True)
        http.serve_forever(.1)
    finally:
        if button_server:button_server.shutdown();button_server.server_close()
        manager.close()
        if getattr(manager,'tof_monitor',None):manager.tof_monitor.close()
        http.server_close()


if __name__ == '__main__':
    main()
