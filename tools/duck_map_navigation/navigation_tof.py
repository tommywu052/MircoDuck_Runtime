"""Independent read-only ToF assessment using Duck's deployed floor filter.

The voice status cached last gamepad command is not a live autonomous-motion
assessment. Subscribe ourselves; never submit a fabricated gamepad command.
"""
import json
from collections import deque
import os
from pathlib import Path
import socket
import sys
import time
from body_occlusion import body_occlusion_cells


# Duck 1: operator identified intermittent upper-right structural occlusion.
# Operator confirmed rows 1, 2, 3 of column 8 (raw indices 7, 15, 23).
# 60 mm is a provisional bound around the captured 28--42 mm return,
# not a calibrated guarantee that every short return belongs to the body.
BODY_OCCLUSION_CELLS=(7,15,23)
BODY_OCCLUSION_MAX_MM=60
FAST_HEAD_MESSAGE='頭部快速移動，曝光時姿態不確定；不排除地面'


def motion_pose_assessment(assessment,frame,geometry,state_age):
    """Separate uncertain floor subtraction from actual forward visibility.

    Only the explicit fast-head case gets a raw-range fallback. No floor
    returns are removed; every reliable ray (not just the corridor) can stop
    translation. Bad/missing pose and stale streams retain the original fault.
    The frame must already have the configured structural returns removed.
    """
    o=dict(assessment);ground=o.get('ground') or {}
    age=ground.get('pose_age_s')
    if not (o.get('level')=='unknown' and o.get('fresh')
            and ground.get('message')==FAST_HEAD_MESSAGE
            and isinstance(age,(int,float)) and 0<=age<=.15
            and 0<=state_age<=.12 and geometry and geometry.get('forward_observed')):
        return o
    rays={i:d for i,(d,s,n) in enumerate(zip(frame['distance_mm'],frame['status'],frame['nb_target_detected']))
          if s==5 and n>0 and 0<d<=4000}
    columns={c:sum(i%8==c for i in rays) for c in range(2,6)}
    near=[i for i,d in rays.items() if d<=o['stop_mm']]
    # Incomplete raw coverage alone does not prove a clear path during motion.
    if not near and not all(n>=2 for n in columns.values()):return o
    o.update(head_forward=True,ground_verified=False,ground_removed=False,
             level='blocked' if near else 'warning',nearest_mm=min(rays.values()),
             blocking_indices=near,
             blocking_cells=[dict(index=i,distance_mm=rays[i],confirmed=True,method='raw_range_during_head_motion') for i in near],
             temporal_confirmation={},
             message='頭部晃動期間原始測距有近障礙，停止平移' if near else '頭部晃動：暫停地面排除，依原始距離減速續行',
             pose_diagnostic=dict(reason=FAST_HEAD_MESSAGE,raw_level=assessment['level'],
                 raw_message=assessment.get('message'),state_age_s=state_age,
                 forward_observed=True,raw_valid=len(rays),raw_central_columns=columns,
                 raw_nearest_mm=min(rays.values()),floor_exclusion_used=False))
    return o


def exclude_body_returns(frame):
    """Drop only the configured near-body rays from assessment, retain raw data."""
    excluded=[i for i in body_occlusion_cells()
              if 0<frame['distance_mm'][i]<=BODY_OCCLUSION_MAX_MM
              and frame['status'][i]==5 and frame['nb_target_detected'][i]>0]
    filtered=dict(frame,nb_target_detected=list(frame['nb_target_detected']))
    for i in excluded:filtered['nb_target_detected'][i]=0
    return filtered,excluded


class CoverageMonitor:
    """Operator-requested supervised testing: coverage quality is diagnostic.

    Fresh missing returns are not labelled clear. Real obstacle, stale sensor,
    head/pose and floor-model assessments retain their original meaning.
    """
    def __init__(self):
        self.since=None;self.frames=0;self.last_seq=None
    def update(self,assessment,seq,now):
        o=dict(assessment)
        partial=(o.get('level')=='unknown' and o.get('coverage_ok') is False
                 and o.get('message')=='行進走廊觀測不足；無目標不是空曠'
                 and o.get('fresh') and o.get('head_forward') and o.get('ground_verified'))
        if partial:
            if self.since is None:self.since=now;self.frames=0
            if seq!=self.last_seq:self.frames+=1
            o['coverage_diagnostic']=dict(elapsed_s=now-self.since,frames=self.frames,
                raw_level=o['level'],action='log_only',supervised_test=True)
            o['level']='coverage_limited'
            o['message']='測試模式：ToF 部分區域觀測不足，僅記錄並續行；未確認空曠'
        else:self.since=None;self.frames=0
        self.last_seq=seq
        return o


def legacy_observations(manager, halt):
    source=Path('/opt/robot/voice/current/tools/radxa_media')
    if not (source/'forward_assist.py').is_file():source=Path('/home/radxa/radxa-media')
    if not (source/'forward_assist.py').is_file():raise RuntimeError('找不到現有地面過濾模組')
    sys.path.insert(0,str(source))
    os.environ.setdefault('DUCK_TOF_FLOOR_PROFILE','/etc/robot/duck1-tof-floor-profile.json')
    from forward_assist import ForwardAssist
    from tof_kinematics import MODEL_ID, FLOOR_PROFILE, pose_geometry
    if not FLOOR_PROFILE:raise RuntimeError('導航尚未載入個體地面模型')
    guard=ForwardAssist()
    history=deque(maxlen=16);coverage=CoverageMonitor()
    guard.configure('monitor',json.loads(Path('/var/lib/radxa-voice/body-mask.json').read_text()))
    guard.configure_ground(True,dict(kind='kinematic',sensor='VL53L5CX',model_id=MODEL_ID,
                                    head_reference=[0.]*4,tolerance_mm=20))
    with socket.socket(socket.AF_UNIX) as sock:
        sock.settimeout(.7);sock.connect('/run/tofd/tof.sock')
        sock.sendall(b'{"jsonrpc":"2.0","id":1,"method":"tof.stream","params":{}}\n')
        with sock.makefile() as f:
            while not halt.is_set():
                line=f.readline()
                if not line:raise EOFError('ToF 連線中斷')
                msg=json.loads(line)
                if 'result' in msg:
                    guard.sensor=msg['result'].get('sensor');continue
                if msg.get('method')=='tof.unavailable':raise RuntimeError('ToF 尚未測距')
                if msg.get('method')!='tof.frame':continue
                frame=msg['params']
                history.append(frame)
                stamp=frame.get('t_ns',0)/1e9
                if not 0<=time.monotonic()-stamp<=.5:raise RuntimeError('ToF 影格時間已逾時')
                with manager.lock:state=manager.raw_state;received=manager.raw_received
                if not state or time.monotonic()-received>.12:raise RuntimeError('姿態資料已逾時')
                guard.head_command=state.get('head',[0.]*4)
                guard.ground.update_pose(state,at=received)
                filtered,excluded=exclude_body_returns(frame)
                guard.accept(filtered)
                velocity=state['move']['requested']
                assessment=guard.evaluate(dict(zip(('vx','vy','vyaw'),velocity)),True)
                if (assessment.get('ground') or {}).get('message')==FAST_HEAD_MESSAGE:
                    try:geometry=pose_geometry(state)
                    except (ValueError,TypeError):geometry=None
                    assessment=motion_pose_assessment(assessment,filtered,geometry,time.monotonic()-received)
                assessment=coverage.update(assessment,frame['seq'],time.monotonic())
                yield dict(**assessment,enabled=True,seq=frame['seq'],age_s=time.monotonic()-stamp,
                           source='navigation ToF stream',floor_profile=FLOOR_PROFILE['name'],
                           raw_frame=frame,raw_history=list(history),
                           body_occlusion=dict(cells=list(BODY_OCCLUSION_CELLS),
                               max_mm=BODY_OCCLUSION_MAX_MM,excluded=excluded,provisional=True))

# Production uses the pinned official model. Legacy helpers remain only for
# old log replay/comparison and are not a fallback on official-core failure.
from official_navigation import observations
