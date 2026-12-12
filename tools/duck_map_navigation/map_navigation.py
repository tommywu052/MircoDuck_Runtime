"""Selected map routes using Pollen obstacle geometry and continuous goal transforms.

Startup never acquires motor control. A browser preview is separate from Start.
Mapd corrects localization at stops; moving poses propagate robotd leg odometry.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import Request, urlopen

import leg_navigation as leg
from board_point_bridge import rpc
from localization_confidence import MotionConfidence
from planner import Grid, BODY_RADIUS, relative_goal, segment_distance, leg_arrival_tolerance
from official_navigation import paired_transform, apply, inverse_apply, gate_command, GoalFollower

ROOT=Path(__file__).resolve().parent
REVISION='map-route-v30-arrival-hysteresis-stationary-rgb'
ARRIVAL_ENTER_M=.08
ARRIVAL_SETTLED_M=.10


def settled_arrival(pose, goal, observed_reached=False):
    """Two-centimetre exit hysteresis only after a verified in-band stop.

    A new goal still requires 8 cm. A stop already triggered there may settle
    within 10 cm; larger displacement invalidates the capture and needs feedback.
    """
    tolerance=ARRIVAL_SETTLED_M if observed_reached else ARRIVAL_ENTER_M
    return math.dist(pose[:2],goal)<=tolerance


def completed_corner(grid, settled, target, following, tolerance, observed_reached):
    """Keep observed route progress through coasting, with a checked continuation.

    A corner is a routing aid, not a destination to orbit after already reaching
    it. The next swept segment must still clear known obstacles.
    """
    reached = observed_reached or math.dist(settled[:2], target) <= tolerance
    return reached and grid.line(settled[:2], following, radius=BODY_RADIUS, departure=True)


class RobotTelemetryUnavailable(ValueError):
    def __init__(self, diagnostics):
        super().__init__('機器人資料已逾時')
        self.diagnostics=diagnostics


def ensure_navigation_recording(demo=False):
    """Enable the observer before motion; failure is visible, never a motion gate."""
    if demo:return dict(recording=False,reason='simulation')
    try:
        request=Request('http://127.0.0.1:8095/api/control',
            data=json.dumps(dict(op='ensure_navigation')).encode(),
            headers={'Content-Type':'application/json'},method='POST')
        with urlopen(request,timeout=2.) as response:value=json.load(response)
        if value.get('recording') is not True or not value.get('run_id'):
            raise ValueError('observer did not confirm recording')
        return value
    except Exception as e:return dict(recording=False,error=str(e))


def browser_state(state):
    """Keep repeated UI updates small; full evidence stays in logs/diagnostics."""
    view=dict(state)
    def obstacle(value):
        return {k:v for k,v in (value or {}).items() if k not in
                ('raw_frame','raw_history','ground','temporal_confirmation')}
    view['obstacle']=obstacle(state.get('obstacle'))
    if state.get('last_result'):
        view['last_result']={k:v for k,v in state['last_result'].items()
                             if k not in ('legs','warnings','stop_diagnostics')}
        view['last_result']['stop_obstacle']=obstacle(state['last_result'].get('stop_obstacle'))
    track=state.get('track',[])
    if len(track)>300:
        view['track']=[track[round(i*(len(track)-1)/299)] for i in range(300)]
    return view


def align_pose(status, telemetry, current):
    """Align mapd CLOCK_MONOTONIC reception time to received robot samples.

    robot.state.t has a different epoch. Do not subtract it from mapd t_ns.
    Interpolate around the map timestamp, then propagate to latest raw pose.
    """
    transform=paired_transform(status,telemetry)
    od=current['odom'];xy=apply(transform,od['position'])
    return [*xy,leg.wrap(od['yaw']+transform[2])]


def legacy_align_pose(status, telemetry, current):
    """Retained for comparison with saved v15 records only."""
    state=status.get('state',{})
    if state.get('lost') or not state.get('pose'): raise ValueError('地圖尚未定位；請先手動觀察已掃描的牆角')
    stamp=state['t_ns']/1e9
    if not telemetry or abs(telemetry[-1][1]-stamp)>.30: raise ValueError('地圖位置與機器人時間未同步')
    before=[x for x in telemetry if x[1]<=stamp]
    after=[x for x in telemetry if x[1]>=stamp]
    a=before[-1] if before else telemetry[0]
    b=after[0] if after else telemetry[-1]
    if min(abs(a[1]-stamp),abs(b[1]-stamp))>.06: raise ValueError('找不到同時刻的里程計資料')
    alpha=max(0.,min(1.,(stamp-a[1])/(b[1]-a[1]))) if b[1]!=a[1] else 0.
    oa,ob=a[0]['odom'],b[0]['odom']
    raw=[oa['position'][i]+alpha*(ob['position'][i]-oa['position'][i]) for i in (0,1)]
    yaw=oa['yaw']+alpha*leg.wrap(ob['yaw']-oa['yaw'])
    m=state['pose'];angle=leg.wrap(m['yaw']-yaw)
    dx,dy=current['odom']['position'][0]-raw[0],current['odom']['position'][1]-raw[1]
    return [m['x']+math.cos(angle)*dx-math.sin(angle)*dy,
            m['y']+math.sin(angle)*dx+math.cos(angle)*dy,
            leg.wrap(current['odom']['yaw']+angle)]


class MapFeed:
    tof_owner = "map-navigation"
    def __init__(self, manager, demo_grid=None, unknown_clearance_advisory=False):
        self.manager=manager;self.demo=demo_grid is not None
        self.unknown_clearance_advisory=unknown_clearance_advisory
        self.demo_transform=[.50,.15,0.]
        self.lock=threading.RLock();self.halt=threading.Event();self.viewed=0.
        self.grid=Grid(demo_grid,unknown_clearance_advisory=unknown_clearance_advisory) if self.demo else None;self.grid_at=time.monotonic() if self.demo else 0.
        self.status={};self.at=0.;self.obstacle={};self.error='等待地圖資料';self.obstacle_at=0.
        self.confidence=MotionConfidence()
        self.visual_thread=threading.Thread(target=self.visual_poll,daemon=True);self.visual_thread.start()
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
        self.guard_thread=threading.Thread(target=self.guard,daemon=True);self.guard_thread.start()
        self.grid_thread=threading.Thread(target=self.grids,daemon=True);self.grid_thread.start()

    def touch(self): self.viewed=time.monotonic()

    def run(self):
        renewed=0.
        while not self.halt.is_set():
            try:
                now=time.monotonic()
                if self.demo:
                    with self.manager.lock:
                        s=self.manager.state;received=self.manager.received
                        if not s: self.halt.wait(.03);continue
                        od=s['odom']
                        xy=apply(self.demo_transform,od['position'])
                        result=dict(mode='navigation',path='demo-map',state=dict(t_ns=int(received*1e9),keyframes=53,
                            pose=dict(x=xy[0],y=xy[1],yaw=leg.wrap(od['yaw']+self.demo_transform[2]))),
                            integration=dict(last_depth_ns=int(now*1e9)))
                    self.grid_at=now
                else:
                    if now-renewed>.8:
                        rpc('/run/tofd/tof.sock','tof.set_active',dict(active=now-self.viewed<3.,owner=self.tof_owner))
                        renewed=now
                    result=rpc('/run/mapd/map.sock','map.status')['result']
                with self.lock:self.status=result;self.at=time.monotonic();self.error=''
            except Exception as e:
                with self.lock:self.error=str(e)
            self.halt.wait(.10)
        if not self.demo:
            try:rpc('/run/tofd/tof.sock','tof.set_active',dict(active=False,owner=self.tof_owner))
            except Exception:pass

    def visual_poll(self):
        while not self.halt.is_set() and not self.demo:
            motion=None
            try:
                with urlopen('http://127.0.0.1:8095/api/visual',timeout=.6) as response:
                    motion=json.load(response).get('motion')
            except Exception:pass
            with self.lock:
                self.confidence.update(motion,time.monotonic_ns(),self.status.get('tracking'))
            self.halt.wait(.2)

    def grids(self):
        while not self.halt.is_set() and not self.demo:
            try:
                data=rpc('/run/mapd/map.sock','map.grid',dict(res_m=.025))['result']
                with self.lock:old=self.grid
                same=old and all(old.data[k]==data[k] for k in ('cells','res_m','origin','width','height'))
                grid=old if same else Grid(data,unknown_clearance_advisory=self.unknown_clearance_advisory)
                with self.lock:self.grid=grid;self.grid_at=time.monotonic()
            except Exception:pass  # Existing grid expires after four seconds.
            self.halt.wait(1.)

    def guard(self):
        while not self.halt.is_set():
            try:
                if self.demo:
                    with self.lock:
                        self.obstacle=dict(level='clear',fresh=True,head_forward=True,coverage_ok=True,enabled=True)
                        self.obstacle_at=time.monotonic()
                else:
                    from official_navigation import observations
                    for o in observations(self.manager,self.halt):
                        with self.lock:self.obstacle=o;self.obstacle_at=time.monotonic()
            except Exception as e:
                with self.lock:
                    self.obstacle=dict(level='unknown',fresh=False,enabled=True,message=str(e))
                    self.obstacle_at=time.monotonic()
            self.halt.wait(.10)

    def snapshot(self, require_depth=True, allow_blocked_turn=False):
        now=time.monotonic()
        with self.lock:
            status=self.status;grid=self.grid;o=dict(self.obstacle);error=self.error;at=self.at
            oat=self.obstacle_at;gat=self.grid_at
        if not grid: raise ValueError('等待實際地圖')
        if error or now-at>2.: raise ValueError('地圖服務未更新：'+error)
        if now-gat>4.: raise ValueError('通行區域地圖已逾時')
        if now-status.get('state',{}).get('t_ns',0)/1e9>2.: raise ValueError('地圖定位資料已逾時')
        with self.manager.lock:
            age=self.manager.age()
            if not self.manager.state or age>.12 or self.manager.problem:
                raise RobotTelemetryUnavailable(dict(age_s=age,
                    accepted_receipt_age_s=max(0.,time.monotonic()-self.manager.received),
                    raw_receipt_age_s=max(0.,time.monotonic()-self.manager.raw_received),
                    problem=self.manager.problem,epoch=self.manager.epoch,
                    active_segment=bool(self.manager.active)))
            pose=align_pose(status,list(self.manager.telemetry),self.manager.state)
            epoch=self.manager.epoch
        if require_depth:
            if o.get('official_model'):
                # Missing forward coverage holds translation in the command
                # gate; it does not terminate a target-directed pivot.
                if now-oat>.25:raise ValueError('官方避障核心未更新')
                return dict(mode=status.get('mode','unknown'),pose=pose,grid=grid,map_id=status.get('path'),epoch=epoch,
                            keyframes=status.get('state',{}).get('keyframes'),obstacle=o,
                            stamp=status['state']['t_ns'])
            if now-status.get('integration',{}).get('last_depth_ns',0)/1e9>.8: raise ValueError('等待新的 ToF 深度資料')
            if now-oat>.6 or not o.get('enabled') or not o.get('fresh') or o.get('level')=='unknown':
                raise ValueError('等待有效的近距離障礙判斷：'+o.get('message',''))
            if not o.get('head_forward',False): raise ValueError('請讓頭部朝前再開始')
            if o.get('level')=='blocked' and not allow_blocked_turn:
                raise ValueError('前方 ToF 有近障礙，暫不可前進；可選需要轉身的路線')
        return dict(mode=status.get('mode','unknown'),pose=pose,grid=grid,map_id=status.get('path'),epoch=epoch,
                    keyframes=status.get('state',{}).get('keyframes'),obstacle=o,
                    stamp=status['state']['t_ns'])

    def close(self): self.halt.set();self.thread.join(2);self.guard_thread.join(2);self.grid_thread.join(2);self.visual_thread.join(2)

    def filter_command(self,command):
        if not any(command):return list(command)
        with self.lock:o=dict(self.obstacle);age=time.monotonic()-self.obstacle_at
        if o.get('official_model'):
            if age>.25:raise RuntimeError('官方避障核心未更新')
            return gate_command(command,o)
        if age>.6 or not o.get('fresh') or o.get('level')=='unknown':raise RuntimeError('導航 ToF 判斷已逾時或無效')
        # A forward-facing sensor gates translation toward its obstacle, not
        # zero-translation turning. Map footprint checks still run during turns.
        if o.get('level')=='blocked' and (command[0]!=0. or command[1]!=0.):
            raise RuntimeError('轉身後前方 ToF 仍有近障礙，未放行前進')
        output=list(command)
        return output


class RouteManager:
    def __init__(self, driver, feed, runs, advisory_map=False):
        self.advisory_map=advisory_map
        self.driver=driver;self.feed=feed;self.runs=Path(runs);self.runs.mkdir(parents=True,exist_ok=True)
        self.driver.heartbeat_failure='control_supervisor_lost'
        self.driver.require_manual_stop=False
        self.driver.monitor_manual_stop=True
        self.driver.controller_factory=GoalFollower
        self.driver.goal_provider=self.goal_in_leg_frame
        self.lock=threading.RLock();self.active=None;self.last_result=None;self.anchor=None
        self.preview=None;self.worker=None;self.track=deque(maxlen=1800)
        try:self.anchor=json.loads((self.runs/'reference-origin.json').read_text())
        except (OSError,ValueError):pass
        # A service update must not erase the previous trip's visible result.
        for saved in sorted(self.runs.glob('*/result.json'),reverse=True):
            try:
                self.last_result=json.loads(saved.read_text())
                break
            except (OSError,ValueError):continue

    def goal_in_leg_frame(self, state, origin):
        # Called at EVERY control sample: map corrections retarget the goal,
        # never inject a jump into the native odometry pose.
        with self.lock:
            run=self.active
            if not run or 'segment_target' not in run:raise RuntimeError('沒有目前導航目標')
            target=list(run['segment_target']);map_id=run['map_id'];epoch=run['epoch']
        with self.feed.lock:status=self.feed.status;at=self.feed.at
        with self.driver.lock:telemetry=list(self.driver.telemetry);current_epoch=self.driver.epoch
        if status.get('path')!=map_id or current_epoch!=epoch:raise RuntimeError('定位或地圖已更換')
        if time.monotonic()-at>2.:raise RuntimeError('地圖服務未更新')
        with self.feed.lock:
            if not self.feed.confidence.snapshot(time.monotonic_ns())['arrival_allowed']:
                raise RuntimeError('影像與腿部位移矛盾，等待地圖重新確認位置')
        transform=paired_transform(status,telemetry)
        if run.get('aligning_heading'):
            return dict(goal=[0.,0.],goal_yaw=leg.wrap(run['arrival_yaw']-transform[2]-origin['yaw']))
        odom_goal=inverse_apply(transform,target)
        return inverse_apply([*origin['position'][:2],origin['yaw']],odom_goal)

    def plan(self, goal, arrival_yaw=None):
        if not leg.finite_pair(goal):raise ValueError('目標座標不正確')
        if arrival_yaw is not None and (type(arrival_yaw) not in (int,float) or not math.isfinite(arrival_yaw)):
            raise ValueError('抵達朝向必須為有效角度')
        with self.lock:
            if self.active:raise ValueError('行走中請先停止，再選新目標')
            snap=self.feed.snapshot(False)
            planner=snap['grid'].plan_test_departure if self.advisory_map else snap['grid'].plan
            plan=planner(snap['pose'][:2],goal)
            if plan['length_m']<.12:raise ValueError('請選距離目前位置至少 12 公分的目標')
            plan.update(id=secrets.token_hex(12),goal=goal,arrival_yaw=None if arrival_yaw is None else leg.wrap(arrival_yaw),map_id=snap['map_id'],start=snap['pose'],epoch=snap['epoch'],
                        unknown_clearance_advisory=snap['grid'].unknown_clearance_advisory)
            self.preview=plan;return plan

    def reset_origin(self):
        with self.lock:
            if self.active:raise ValueError('移動中不能更改起點')
            snap=self.feed.snapshot(False)
            if self.driver.blockers(False):raise ValueError('請停穩後再標記起點')
            self.anchor=dict(pose=snap['pose'],map_id=snap['map_id'],epoch=snap['epoch'])
            leg.write_json(self.runs/'reference-origin.json',self.anchor)
            return self.anchor

    def restore_reference(self,reference):
        """Restore a saved UI bookmark after service replacement; never set pose."""
        with self.lock:
            if self.active or self.driver.active:raise ValueError('請先停止導航')
            snap=self.feed.snapshot(False)
            if not isinstance(reference,dict) or reference.get('map_id')!=snap['map_id']:
                raise ValueError('起點標記屬於不同地圖')
            pose=reference.get('pose')
            if not isinstance(pose,list) or len(pose)!=3 or not all(type(x) in (float,int) and math.isfinite(x) for x in pose):
                raise ValueError('起點標記座標無效')
            self.anchor=dict(reference,epoch=snap['epoch'])
            leg.write_json(self.runs/'reference-origin.json',self.anchor)
            return self.anchor

    def reset_to_map_start(self, yaw=None, same_heading=False):
        """Apply an operator-confirmed position to mapd, not a display-only offset."""
        with self.lock:
            if self.active or self.driver.active:raise ValueError('請停止導航後再校正位置')
            if self.driver.blockers(False):raise ValueError('請保持零速站立後再校正位置')
            if self.feed.demo:raise ValueError('此操作適用於實機既有地圖')
            status=rpc('/run/mapd/map.sock','map.status')['result']
            current=status['state'].get('pose')
            heading_source='existing_estimate' if yaw is None else 'operator_supplied'
            if same_heading:
                reference=json.loads((self.runs/'origin-heading.json').read_text())
                if reference.get('map_id')!=status['path']:raise ValueError('保存的起點朝向屬於另一張地圖')
                yaw=reference['yaw']
                heading_source='operator_confirmed_saved_heading'
            if yaw is None:
                if not current:raise ValueError('目前無朝向估計，請先確認機身朝向')
                yaw=current['yaw']
            if type(yaw) not in (int,float) or not math.isfinite(yaw):raise ValueError('朝向數值無效')
            document=json.loads(Path(status['path']).read_text())
            first=document['graph']['nodes'][0]
            known=dict(x=first['x'],y=first['y'],yaw=yaw)
            reply=rpc('/run/mapd/map.sock','map.set_pose',known,timeout=5.)
            if 'error' in reply:raise ValueError(reply['error'].get('message','定位校正失敗'))
            accepted=reply['result']
            with self.feed.lock:self.feed.confidence=MotionConfidence()
            self.preview=None;self.track.clear()
            self.anchor=dict(pose=[accepted[k] for k in ('x','y','yaw')],map_id=status['path'],
                             epoch=self.driver.epoch,kind='operator_position',heading=heading_source)
            leg.write_json(self.runs/'reference-origin.json',self.anchor)
            audit=dict(at_unix=time.time(),before=current,anchor=self.anchor,
                       source='operator placed robot at first mapped position',heading_verified=bool(same_heading),heading_source=heading_source)
            with (self.runs/'manual-origins.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(audit)+'\n')
            return self.anchor

    def set_map_mode(self, mode):
        if mode not in ('mapping','navigation'):raise ValueError('未知地圖模式')
        with self.lock:
            if self.active:raise ValueError('請先停止導航，再切換模式')
            with self.driver.lock:
                if self.driver.active:raise ValueError('請先停止移動，再切換模式')
            blockers=self.driver.blockers(False)
            if blockers:raise ValueError('；'.join(blockers))
            result=rpc('/run/mapd/map.sock','map.set_mode',dict(mode=mode),timeout=20)['result']
            status=rpc('/run/mapd/map.sock','map.status',timeout=2)['result']
            with self.feed.lock:self.feed.status=status;self.feed.at=time.monotonic()
            self.preview=None
            with (self.runs/'map-modes.jsonl').open('a',encoding='utf-8') as f:
                f.write(json.dumps(dict(time=time.time(),mode=mode,map_id=status.get('path')))+'\n')
            return result

    def entry_snapshot(self):
        snap=self.feed.snapshot(allow_blocked_turn=True)
        if snap.get('mode','navigation')!='navigation':raise ValueError('目前為建圖／補掃；請切換「導航」固定底圖後再開始')
        with self.feed.lock:
            if not self.feed.confidence.snapshot(time.monotonic_ns())['arrival_allowed']:
                raise ValueError('影像與腿部位移矛盾，等待地圖重新確認位置')
        if snap['obstacle'].get('level')=='blocked':
            if not self.preview:raise ValueError('前方 ToF 有近障礙；請先選點預覽，需要轉身的路線可先轉向')
            target=self.preview['points'][1] if self.advisory_map else snap['grid'].next_leg([snap['pose'][:2]]+self.preview['points'][1:])
            local=relative_goal(snap['pose'],target)
            if abs(math.atan2(local[1],local[0]))<=.25:
                raise ValueError('所選路線先朝前方近障礙前進，暫不可開始')
            if not self.advisory_map and not snap['grid'].safe(snap['pose'][:2]):
                raise ValueError('目前位置的地圖轉身空間不足')
        return snap

    def start(self, plan_id):
        with self.lock:
            if self.active:raise ValueError('已有導航執行中')
            if not self.preview or self.preview['id']!=plan_id:raise ValueError('請先選點並預覽路線')
            snap=self.entry_snapshot()
            if snap['map_id']!=self.preview['map_id'] or snap['epoch']!=self.preview['epoch']:
                raise ValueError('定位或地圖已變更，請重新選點')
            blockers=self.driver.blockers(False)
            if blockers:raise ValueError('；'.join(blockers))
            # Re-plan against the current map; a changed route requires another
            # preview so Start never silently executes an unseen detour.
            points=[snap['pose'][:2]]+self.preview['points'][1:]
            if not all(snap['grid'].line(a,b,radius=0. if self.advisory_map and i==0 else None,
                                        departure=i==0 and not self.advisory_map)
                       for i,(a,b) in enumerate(zip(points,points[1:]))):
                raise ValueError('位置或地圖已更新，請重新預覽路線後再開始')
            plan=dict(points=points,length_m=sum(math.dist(a,b) for a,b in zip(points,points[1:])),
                      map_version=snap['grid'].version,clearance_radius_m=snap['grid'].radius)
            # Replanning geometry must retain the controller selected in the
            # accepted preview before the worker can begin dispatching.
            if 'navigation_controller' in self.preview:
                plan['navigation_controller']=self.preview['navigation_controller']
            identifier=time.strftime('%Y%m%d-%H%M%S')+'-'+secrets.token_hex(3)
            run=dict(id=identifier,lease=secrets.token_hex(20),heartbeat=time.monotonic(),
                connection=dict(count=0,max_gap_s=0.,recent_delays=[],last_visibility='unknown',policy='diagnostic_only'),
                stop=threading.Event(),reason=None,goal=self.preview['goal'],arrival_yaw=self.preview.get('arrival_yaw'),plan=plan,
                phase='starting',map_id=snap['map_id'],epoch=snap['epoch'],started_unix=time.time(),
                start_pose=snap['pose'],legs=[],trace=[],warnings=[],last_check=None,
                remaining_waypoints=[list(p) for p in points[1:]])
            self.active=run
            self.worker=threading.Thread(target=self.run,args=(run,),daemon=True);self.worker.start()
            return dict(id=identifier,lease=run['lease'])

    def heartbeat(self, identifier, lease, visibility='unknown'):
        with self.lock:
            r=self.active
            if not r or r['id']!=identifier or r['lease']!=lease:raise ValueError('導航已結束')
            now=time.monotonic();gap=now-r['heartbeat'];stats=r['connection']
            stats['count']+=1;stats['max_gap_s']=max(stats['max_gap_s'],gap)
            stats['last_visibility']=visibility if visibility in ('visible','hidden') else 'unknown'
            if gap>.5:
                stats['recent_delays']=(stats['recent_delays']+[dict(gap_s=gap,at_unix=time.time(),at_monotonic=now,visibility=stats['last_visibility'])])[-8:]
            r['heartbeat']=now;self.feed.touch()

    def stop(self,reason='operator_stop'):
        with self.lock:
            if self.active:self.active['reason']=reason;self.active['stop'].set()
        self.driver.stop(reason)

    def check(self, run):
        if run['stop'].is_set():raise RuntimeError(run['reason'] or 'operator_stop')
        # An accepted goal belongs to the board. Browser liveness is telemetry,
        # not a motion lease; the board supervisor still feeds the leg watchdog.
        age=time.monotonic()-run['heartbeat']
        with self.lock:
            run['connection']['current_gap_s']=age
            run['connection']['max_observed_gap_s']=max(age,run['connection'].get('max_observed_gap_s',0.))
            run['connection']['browser_stale']=age>1.
        self.feed.touch();snap=self.route_snapshot(run)
        run['last_check']=dict(t=time.monotonic(),pose=snap['pose'],map_version=snap['grid'].version,
            planning_clearance_ok=snap['grid'].safe(snap['pose'][:2]),
            body_clearance_ok=snap['grid'].safe(snap['pose'][:2],radius=BODY_RADIUS),
            body_boundary_accepted=snap['grid'].body_accepted(snap['pose'][:2]),
            body_boundary_tolerance_m=snap['grid'].body_boundary_tolerance,
            tof={k:snap['obstacle'].get(k) for k in ('level','fresh','seq','nearest_mm','blocking_cells','message','raw_frame','body_occlusion','coverage_diagnostic','pose_diagnostic')})
        with self.feed.lock:
            tracking=dict(self.feed.status.get('tracking') or {})
        last_match=tracking.get('last_match_ns')
        tracking['match_age_s']=max(0.,time.monotonic()-last_match/1e9) if last_match else None
        run['last_check']['localization']=tracking
        with self.feed.lock:confidence=self.feed.confidence.snapshot(time.monotonic_ns())
        run['last_check']['motion_confidence']=confidence
        if not confidence['arrival_allowed']:raise RuntimeError('影像與腿部位移矛盾，等待地圖重新確認位置')
        if snap['epoch']!=run['epoch'] or snap['map_id']!=run['map_id']:raise RuntimeError('定位或地圖已更換')
        run['last_check']['map_boundary_policy']='advisory' if self.advisory_map else 'strict'
        if not self.advisory_map and not run['last_check']['body_boundary_accepted']:raise RuntimeError('地圖通行檢查：身體範圍進入障礙或未掃描區域')
        return snap

    def route_snapshot(self,run):
        """Only an already idle driver may wait for a fresh inter-leg sample.

        No command is issued here and no age threshold is relaxed. Active
        segments, stream faults, cancellation and epoch changes fail normally.
        """
        began=time.monotonic();event=None
        while True:
            if run['stop'].is_set():raise RuntimeError(run.get('reason') or 'operator_stop')
            try:
                snap=self.feed.snapshot(allow_blocked_turn=True)
                if event is not None:event.update(recovered=True,wait_s=time.monotonic()-began)
                return snap
            except RobotTelemetryUnavailable as exc:
                with self.driver.lock:
                    idle=self.driver.active is None
                    healthy_stream=not self.driver.problem and self.driver.epoch==run['epoch']
                if event is None:
                    event=dict(at=time.monotonic(),phase=run.get('phase'),
                        first=exc.diagnostics,recovered=False)
                    run.setdefault('telemetry_waits',[]).append(event)
                event.update(last=exc.diagnostics,wait_s=time.monotonic()-began)
                if not idle or not healthy_stream or time.monotonic()-began>=.35:raise
                run['stop'].wait(.02)

    def wait_checked(self, run, seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:self.check(run);run['stop'].wait(.05)

    def finish_heading(self,run):
        """One final turn, then evaluate both coordinates without a chase loop."""
        snap=self.check(run)
        if abs(leg.wrap(run['arrival_yaw']-snap['pose'][2]))<=math.radians(10):return 'arrived'
        with self.lock:
            run['phase']='final_heading';run['aligning_heading']=True
            run['segment_target']=list(run['goal'])
            origin=self.driver.reset_origin()
            child=self.driver.start([0.,0.],origin,heading_only=True)
            run['last_segment_id']=child['id']
        while True:
            snap=self.check(run)
            with self.driver.lock:
                if not self.driver.active:break
                self.driver.heartbeat(child['id'],child['lease'])
            run['trace'].append(dict(**run['last_check'],phase='final_heading'))
            run['stop'].wait(.05)
        outcome=self.driver.last_result
        run['aligning_heading']=False
        if not outcome or outcome['id']!=child['id']:raise RuntimeError('heading_result_missing')
        run['legs'].append(outcome)
        if outcome['result']!='complete':return outcome['result']
        self.wait_checked(run,.5)
        pose=self.check(run)['pose']
        if math.dist(pose[:2],run['goal'])>.08:return 'heading_position_shifted'
        if abs(leg.wrap(run['arrival_yaw']-pose[2]))>math.radians(10):return 'heading_not_reached'
        return 'arrived'

    def run(self,run):
        result='not_started';endpoint=None;folder=self.runs/run['id'];folder.mkdir()
        run['recording']=ensure_navigation_recording(self.driver.backend.demo)
        leg.write_json(folder/'recording.json',run['recording'])
        leg.write_json(folder/'request.json',dict(goal=run['goal'],arrival_yaw=run.get('arrival_yaw'),map_id=run['map_id'],plan=run['plan'],start_pose=run['start_pose']))
        if self.feed.grid:leg.write_json(folder/'grid-start.json',self.feed.grid.data)
        try:
            for index in range(40):
                snap=self.check(run);pose=snap['pose'];endpoint=pose
                capture=run.pop('pending_arrival_capture',None)
                if settled_arrival(pose,run['goal'],capture is not None):
                    result='arrived'
                    if capture is not None:
                        run['arrival_capture']=dict(capture,settled_pose=list(pose),
                            settled_error_m=math.dist(pose[:2],run['goal']),settled_tolerance_m=ARRIVAL_SETTLED_M)
                    break
                if self.advisory_map:
                    # Execute the previewed corners in order. A noisy map body
                    # overlap must not invalidate the same route every pivot.
                    remaining=run['remaining_waypoints']
                    while len(remaining)>1 and math.dist(pose[:2],remaining[0])<.025:remaining.pop(0)
                    distance=math.dist(pose[:2],remaining[0]);fraction=min(1.,.30/max(distance,1e-9))
                    target=[pose[i]+fraction*(remaining[0][i]-pose[i]) for i in (0,1)]
                    finishes_corner=fraction==1.
                    points=[pose[:2]]+remaining
                    plan=dict(points=points,length_m=sum(math.dist(a,b) for a,b in zip(points,points[1:])),
                              map_version=snap['grid'].version,clearance_radius_m=snap['grid'].radius)
                else:
                    plan=snap['grid'].plan(pose[:2],run['goal'])
                    target=snap['grid'].next_leg(plan['points'])
                leg_distance=math.dist(pose[:2],target)
                if leg_distance<.025:raise RuntimeError('目前位置無法接續可通行路線')
                waypoint_tolerance=leg_arrival_tolerance(leg_distance)
                with self.lock:run['plan']=plan;run['phase']='moving';run['segment_target']=target
                with self.lock:
                    self.check(run)
                    origin=self.driver.reset_origin()
                    # Account for small stationary sway after recording origin.
                    aligned=self.feed.snapshot(allow_blocked_turn=True)['pose']
                    child=self.driver.start(relative_goal(aligned,target),origin)
                    run['last_segment_id']=child['id']
                with self.driver.lock:raw_origin=dict(self.driver.origin)
                intermediate=math.dist(target,run['goal'])>.08
                waypoint_stop=False
                waypoint_reason=None
                while True:
                    snap=self.check(run);current=snap['pose'];endpoint=current
                    with self.driver.lock:
                        active=self.driver.active;raw=self.driver.state
                        if not active:break
                        self.driver.heartbeat(child['id'],child['lease'])
                        phase=active['phase']
                    # Map arrival applies to the final goal in every phase: a
                    # translating turn can enter the goal too. The native leg
                    # has a different frame/arrival rule and must not orbit a
                    # goal already reached in map coordinates. Stop first;
                    # the outer loop checks the settled position before success.
                    final_reached=math.dist(current[:2],run['goal'])<=ARRIVAL_ENTER_M
                    # A pivot also translates this walking policy. Hand off an
                    # intermediate point in every phase, just like the final goal.
                    intermediate_reached=intermediate and math.dist(current[:2],target)<=waypoint_tolerance
                    if not waypoint_stop and (final_reached or intermediate_reached):
                        waypoint_reason='final_goal_reached' if final_reached else 'intermediate_waypoint_reached'
                        waypoint_stop=self.driver.stop(waypoint_reason,preserve_reason=True)
                        if waypoint_stop and final_reached:
                            run['pending_arrival_capture']=dict(t=time.monotonic(),pose=list(current),
                                observed_error_m=math.dist(current[:2],run['goal']),entry_tolerance_m=ARRIVAL_ENTER_M)
                    # Compare map feedback to this leg's fixed frame. A map
                    # correction is never injected as a fake instantaneous motion.
                    local=self.driver.pose(raw,raw_origin);c,s=math.cos(aligned[2]),math.sin(aligned[2])
                    predicted=[aligned[0]+c*local[0]-s*local[1],aligned[1]+s*local[0]+c*local[1]]
                    correction=math.dist(current[:2],predicted)
                    yaw_correction=abs(leg.wrap(current[2]-aligned[2]-local[3]))
                    offset=segment_distance(current[:2],pose[:2],target)
                    warning=dict(map_correction_m=correction,yaw_correction_rad=yaw_correction,
                                 path_offset_m=offset,using_planning_allowance=not run['last_check']['planning_clearance_ok'])
                    warning['map_body_overlap']=not run['last_check']['body_boundary_accepted']
                    warning['map_segment_clear']=snap['grid'].line(current[:2],target,radius=BODY_RADIUS,departure=True)
                    if correction>.08 or yaw_correction>.20 or offset>.05 or warning['map_body_overlap'] or not warning['map_segment_clear']:
                        if not run['warnings'] or time.monotonic()-run['warnings'][-1]['t']>.5:
                            run['warnings'].append(dict(t=time.monotonic(),**warning))
                    if not self.advisory_map and not waypoint_stop and not warning['map_segment_clear']:
                        # Turning can translate the real walking policy. The
                        # old waypoint may no longer be reachable by a straight
                        # segment, although a route to the goal still exists.
                        # Stop this leg first; settle and replan from fresh pose
                        # in the outer loop. Never continue the invalid segment.
                        waypoint_reason='route_replan'
                        waypoint_stop=self.driver.stop(waypoint_reason,preserve_reason=True)
                        if waypoint_stop:
                            with self.lock:
                                run['phase']='replanning'
                                run.setdefault('replans',[]).append(dict(t=time.monotonic(),
                                    pose=list(current),old_target=list(target),map_version=snap['grid'].version,
                                    cause='previous_segment_not_traversable'))
                    run['trace'].append(dict(**run['last_check'],leg=index,**warning))
                    run['stop'].wait(.05)
                outcome=self.driver.last_result
                run['legs'].append(outcome)
                accepted=outcome and (outcome['result'] in ('complete','alignment_replan') or
                    (waypoint_stop and outcome['result']==waypoint_reason))
                if not outcome or outcome['id']!=child['id'] or not accepted:
                    raise RuntimeError((outcome or {}).get('result','segment_failed'))
                with self.lock:run['phase']='replanning' if waypoint_reason=='route_replan' else 'localizing'
                # Native core already settles for two seconds. This short
                # additional interval lets mapd's completed stop update propagate.
                self.wait_checked(run,2. if waypoint_stop else .5)
                if self.advisory_map and finishes_corner and len(run['remaining_waypoints'])>1:
                    settled_snap=self.check(run);settled=settled_snap['pose']
                    if completed_corner(settled_snap['grid'],settled,target,run['remaining_waypoints'][1],
                                        waypoint_tolerance,waypoint_reason=='intermediate_waypoint_reached'):
                        run.setdefault('corner_progress',[]).append(dict(t=time.monotonic(),corner=list(target),
                            settled=list(settled),observed_reached=waypoint_reason=='intermediate_waypoint_reached',
                            continuation_checked=True))
                        run['remaining_waypoints'].pop(0)
            else:raise RuntimeError('route_iteration_limit')
            if result=='arrived' and run.get('arrival_yaw') is not None:
                result=self.finish_heading(run)
        except Exception as e:
            result=str(e)
            with self.feed.lock:
                run['stop_obstacle']=dict(self.feed.obstacle)
        finally:
            self.driver.stop(result)
            if self.driver.worker:self.driver.worker.join(12)
            child_result=self.driver.last_result
            if child_result and child_result['id']==run.get('last_segment_id') and not any(x and x['id']==child_result['id'] for x in run['legs']):
                run['legs'].append(child_result)
            if run['last_check']:endpoint=run['last_check']['pose']
            summary=dict(id=run['id'],result=result,goal=run['goal'],arrival_yaw=run.get('arrival_yaw'),
                corner_progress=run.get('corner_progress',[]),
                heading_error_rad=leg.wrap(run['arrival_yaw']-endpoint[2]) if endpoint and run.get('arrival_yaw') is not None else None,start_pose=run['start_pose'],
                estimated_endpoint=endpoint,estimated_goal_error_m=math.dist(endpoint[:2],run['goal']) if endpoint else None,
                legs=run['legs'],map_id=run['map_id'],demo=self.driver.backend.demo,
                started_unix=run['started_unix'],ended_unix=time.time(),revision=REVISION,
                arrival_tolerance_m=ARRIVAL_SETTLED_M if run.get('arrival_capture') else ARRIVAL_ENTER_M,
                arrival_entry_tolerance_m=ARRIVAL_ENTER_M,arrival_capture=run.get('arrival_capture'),hardware_accuracy_validated=False,
                recording=run.get('recording'),
                map_boundary_policy='advisory' if self.advisory_map else 'strict',
                stop_diagnostics=run['last_check'],warnings=run['warnings'],body_radius_m=BODY_RADIUS,
                stop_obstacle=run.get('stop_obstacle'),
                replans=run.get('replans',[]),
                telemetry_waits=run.get('telemetry_waits',[]),
                connection=dict(run['connection']),
                feedback='mapd stop matching + leg odometry propagation')
            leg.write_json(folder/'result.json',summary)
            if self.feed.grid:leg.write_json(folder/'grid-end.json',self.feed.grid.data)
            with (folder/'map-trace.jsonl').open('w',encoding='utf-8') as f:
                for row in run['trace']:f.write(json.dumps(row)+'\n')
            with self.lock:self.last_result=summary;self.active=None

    def status(self):
        with self.driver.lock:
            manual_stop_status=dict((self.driver.active or {}).get('manual_stop_status',{}))
        self.feed.touch();problem='';snap=None
        with self.feed.lock:
            tracking=dict(self.feed.status.get('tracking') or {})
            last_match=tracking.get('last_match_ns')
            tracking['match_age_s']=max(0.,time.monotonic()-last_match/1e9) if last_match else None
            source='腿部里程計推估；等待地圖確認'
            if tracking.get('continuous'):
                if tracking.get('accepted') and tracking['match_age_s'] is not None and tracking['match_age_s']<3.:
                    source='地圖已匹配（部分方向）＋里程計' if tracking.get('rank',3)<3 else '地圖已匹配＋里程計'
                elif tracking.get('outcome')=='awaiting next stop':source='找到候選位置；等待下一段觀測確認'
                else:source='里程計推估中；連續地圖匹配尚未確認'
            elif self.feed.status.get('mode')=='mapping':source='建圖／補掃：停點匹配＋腿部里程計'
            obstacle=dict(self.feed.obstacle)
            confidence=self.feed.confidence.snapshot(time.monotonic_ns())
            if confidence['state']=='motion_conflict':
                source='影像與腿部位移矛盾；等待地圖重新確認位置'
            elif confidence['state']=='metric_rgb':
                source='RGB 短時間位移已回授定位＋ToF／腿部里程計'
            elif confidence['state']=='rgb_unavailable':
                source+='；RGB 暫不可用'
            elapsed=time.monotonic()-self.feed.obstacle_at
            obstacle['assessment_age_s']=elapsed
            old_age=obstacle.get('age_s',0.)
            obstacle['age_s']=None if old_age is None else elapsed+old_age
            if obstacle.get('official_model'):
                if elapsed>.25 or obstacle['age_s'] is None or obstacle['age_s']>1.5:obstacle['fresh']=False
            elif obstacle['age_s'] is None or obstacle['age_s']>.6:obstacle['fresh']=False
        try:snap=self.feed.snapshot(False)
        except Exception as e:problem=str(e)
        blockers=list(self.driver.blockers(False))
        try:self.entry_snapshot()
        except Exception as e:blockers.append(str(e))
        with self.lock:
            r=self.active
            if snap:
                p=snap['pose'];self.track.append(p[:2])
            if self.anchor and snap and (self.anchor['map_id']!=snap['map_id'] or self.anchor['epoch']!=snap['epoch']):self.anchor=None
            return dict(revision=REVISION,map_mode=self.feed.status.get('mode','unknown'),map_boundary_policy='advisory' if self.advisory_map else 'strict',manual_stop_status=manual_stop_status,demo=self.driver.backend.demo,pose=snap['pose'] if snap else None,
                problem=problem,blockers=blockers,anchor=self.anchor,keyframes=snap['keyframes'] if snap else None,
                map_id=snap['map_id'] if snap else None,obstacle=obstacle,
                map_version=self.feed.grid.version if self.feed.grid else None,
                active=dict(id=r['id'],goal=r['goal'],phase=r['phase'],plan=r['plan'],legs=len(r['legs']),connection=dict(r['connection']),recording=r.get('recording')) if r else None,
                last_result=self.last_result,track=list(self.track),arrival_tolerance_m=ARRIVAL_ENTER_M,
                arrival_settled_tolerance_m=ARRIVAL_SETTLED_M,
                source=source,localization=tracking,
                motion_confidence=confidence,
                execution_mode='board_owned_goal',can_start=not r and not blockers)

    def close(self):
        self.stop('server_shutdown')
        if self.worker:self.worker.join(13)
        self.driver.close();self.feed.close()


def server(manager,host,port):
    token=secrets.token_hex(24)
    source=(ROOT/'navigation.html').read_text(encoding='utf-8')
    if hasattr(manager,'transform_page'):source=manager.transform_page(source)
    page=source.replace('__TOKEN__',token).encode()
    class Handler(BaseHTTPRequestHandler):
        def setup(self):super().setup();self.connection.settimeout(2.)
        def send(self,code,data,kind='application/json; charset=utf-8'):
            body=data if isinstance(data,bytes) else json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(code);self.send_header('Content-Type',kind);self.send_header('Cache-Control','no-store')
            self.send_header('X-Frame-Options','DENY');self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Length',str(len(body)));self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
        def do_GET(self):
            if self.path=='/':self.send(200,page,'text/html; charset=utf-8')
            elif self.path=='/favicon.ico':self.send(204,b'','image/x-icon')
            elif self.path=='/api/state':self.send(200,browser_state(manager.status()))
            elif self.path=='/api/diagnostics':self.send(200,manager.status())
            elif self.path=='/api/grid':
                manager.feed.touch();g=manager.feed.grid
                self.send(200,dict(**g.data,map_version=g.version,safe_cells=[y*g.w+x for x,y in g.free],clearance_radius_m=g.radius,
                                  unknown_clearance_advisory=g.unknown_clearance_advisory)) if g else self.send(503,dict(error='等待地圖'))
            else:self.send(404,dict(error='not found'))
        def do_POST(self):
            if self.headers.get('X-Control-Token')!=token or self.headers.get('Origin')!='http://'+self.headers.get('Host',''):
                self.send(403,dict(error='請從導航頁操作'));return
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=2048:raise ValueError('Invalid request size')
                p=json.loads(self.rfile.read(size));response=dict(ok=True)
                if not isinstance(p,dict):raise ValueError('Invalid request')
                if self.path=='/api/plan':response=manager.plan(p.get('goal'),p.get('arrival_yaw'))
                elif self.path=='/api/navigation-controller' and hasattr(manager,'select_controller'):
                    response=manager.select_controller(p.get('controller'))
                elif self.path=='/api/map-mode':response=manager.set_map_mode(p.get('mode'))
                elif self.path=='/api/origin':response=manager.reset_origin()
                elif self.path=='/api/restore-reference':response=manager.restore_reference(p.get('reference'))
                elif self.path=='/api/map-start':response=manager.reset_to_map_start(p.get('yaw'),p.get('same_heading') is True)
                elif self.path=='/api/start':response=manager.start(p.get('plan_id'))
                elif self.path=='/api/heartbeat':
                    with manager.lock:
                        if manager.active:manager.heartbeat(p.get('id'),p.get('lease'),p.get('visibility','unknown'))
                        else:response['finished']=True
                elif self.path=='/api/stop':manager.stop()
                else:raise ValueError('Unknown operation')
                self.send(200,response)
            except (ValueError,RuntimeError,KeyError,OSError) as e:self.send(409,dict(error=str(e)))
        def log_message(self,*args):pass
    http=ThreadingHTTPServer((host,port),Handler);http.daemon_threads=True;return http


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--port',type=int,default=8093);ap.add_argument('--host',default='0.0.0.0')
    ap.add_argument('--core',type=Path,default=Path(os.environ.get('DUCK_NAV_CORE',str(ROOT.parents[1]/'build/native/duck-nav-core'))));ap.add_argument('--runs',type=Path,default=Path('/var/lib/duck-navigation-ui/runs'))
    ap.add_argument('--advisory-map',action='store_true',help='Supervised test: runtime map overlap is diagnostic; live ToF still filters motion')
    ap.add_argument('--rl-walker',type=Path,help='Opt in to the original/RL selector; path must match the actual runtime walker')
    ap.add_argument('--rl-policy-port',type=int,default=8098)
    ap.add_argument('--demo-grid',type=Path);a=ap.parse_args();a.runs.mkdir(parents=True,exist_ok=True)
    from shared_navigation import NavigationHardware, shared_routes
    backend=leg.Demo() if a.demo_grid else NavigationHardware('/run/robotd.sock',a.runs/'control-owner.json')
    if not backend.demo and backend.marker.exists():raise RuntimeError('先執行既有 cleanup 恢復控制權')
    driver=leg.Manager(backend,a.core,a.runs/'segments')
    feed=MapFeed(driver,json.loads(a.demo_grid.read_text()) if a.demo_grid else None,unknown_clearance_advisory=a.advisory_map)
    driver.command_filter=feed.filter_command
    if a.rl_walker:
        from unified_navigation import UnifiedRouteManager
        manager=shared_routes(UnifiedRouteManager)(driver,feed,a.runs/'map-routes',
            advisory_map=a.advisory_map,walker=a.rl_walker,policy_port=a.rl_policy_port)
    else:
        manager=shared_routes(RouteManager)(driver,feed,a.runs/'map-routes',advisory_map=a.advisory_map)
    http=server(manager,a.host,a.port)
    def shutdown(*_):threading.Thread(target=http.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,shutdown);signal.signal(signal.SIGINT,shutdown)
    try:print(json.dumps(dict(event='listening',port=a.port,revision=REVISION)),flush=True);http.serve_forever(.1)
    finally:manager.close();http.server_close()


if __name__=='__main__':main()
