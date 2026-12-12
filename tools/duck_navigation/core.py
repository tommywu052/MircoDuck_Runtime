"""Bounded image-feedback navigation; contains no robot transport or simulator pose."""
from dataclasses import dataclass, asdict
import math


@dataclass
class Decision:
    action: str
    vx: float = 0.
    vyaw: float = 0.
    duration_s: float = 0.
    reason: str = ''

    def json(self):
        return asdict(self)


def target(value):
    if not isinstance(value, dict) or type(value.get('found')) is not bool:
        raise ValueError('Invalid visual target response')
    if not value['found']:
        return None
    confidence = value.get('confidence')
    box = value.get('box')
    if (type(confidence) not in (int, float) or not math.isfinite(confidence)
            or not 0 <= confidence <= 1 or not isinstance(box, list) or len(box) != 4
            or any(type(x) not in (int, float) or not math.isfinite(x) or not 0 <= x <= 1 for x in box)
            or box[0] >= box[2] or box[1] >= box[3]):
        raise ValueError('Invalid visual target geometry')
    return {'confidence': confidence, 'box': box}


class Navigator:
    def __init__(self):
        self.previous = None
        self.arrival_votes = 0
        self.last_frame = -1
        # Dead reckoning from completed commands only; never simulator ground truth.
        self.odom = [0., 0., 0.]
        self.mode = 'track'
        self.scan_angle = 0.
        self.scan_samples = []
        self.recoveries = 0
        self.escape_heading = 0.
        self.escape_remaining = 0.
        self.detour_side = None
        self.home_heading = 0.
        self.goal_point = None
        self.goal_normal = None
        self.last_geometry_frame = -1000
        self.geometry_confirmed = False
        self.last_bearing = None
        self.misses = 0
        self.depth_misses = 0
        self.events = []
        self.points = []
        self.best_distance = float('inf')
        self.without_progress = 0

    @staticmethod
    def angle(value):
        return math.atan2(math.sin(value), math.cos(value))

    def completed(self, decision):
        """Call ONLY after a segment completes; cancellation must not integrate it."""
        n = round(decision.duration_s*60)
        for _ in range(n):
            self.odom[2] += decision.vyaw/60
            self.odom[0] += decision.vx*math.cos(self.odom[2])/60
            self.odom[1] += decision.vx*math.sin(self.odom[2])/60
        if decision.action == 'scan':
            self.scan_angle += abs(decision.vyaw*decision.duration_s)
        if decision.action == 'probe':
            self.escape_remaining -= decision.vx*decision.duration_s

    def snapshot(self):
        return {'mode': self.mode, 'command_odometry': self.odom.copy(),
                'goal_point_estimate': self.goal_point, 'scan_degrees': math.degrees(self.scan_angle),
                'door_normal_estimate':self.goal_normal,
                'geometry_age_frames':self.last_frame-self.last_geometry_frame,
                'recovery_attempts': self.recoveries, 'events': self.events[-8:],
                'localization': 'command dead reckoning; target movement vs pose drift unresolved'}

    def turn_to(self, heading, action='turn'):
        error = self.angle(heading-self.odom[2])
        if abs(error) < .04:
            return None
        return Decision(action, vyaw=math.copysign(.5,error),
                        duration_s=min(.5,abs(error)/.5), reason='分段轉向後重新觀察')

    def start_scan(self, reason, blocked=False):
        self.mode = 'scan'
        self.scan_angle = 0.
        self.scan_samples = []
        self.home_heading = (math.atan2(self.goal_point[1]-self.odom[1],
                             self.goal_point[0]-self.odom[0]) if self.goal_point else self.odom[2])
        self.scan_blocked = blocked
        self.previous = None
        self.arrival_votes = 0
        self.geometry_confirmed = False
        return Decision('observe', reason=reason+'；保留任務，開始環視')

    def approach(self, frame_id, corridor, fresh_geometry):
        nx,ny=self.goal_normal
        dx,dy=self.goal_point[0]-self.odom[0],self.goal_point[1]-self.odom[1]
        gap=dx*nx+dy*ny
        lateral=abs(dx*ny-dy*nx)
        at_front=.35<gap<=.8 and lateral<.22
        age=frame_id-self.last_geometry_frame
        if at_front and fresh_geometry:
            self.arrival_votes+=1
            return Decision('arrived' if self.arrival_votes>=2 else 'observe',
                            reason='確認已在門前通道範圍內' if self.arrival_votes>=2 else '再次確認門前位置與側向偏差')
        self.arrival_votes=0
        if not fresh_geometry and (at_front or age>8):
            # A side approach may put the door outside the camera. Retain the
            # confirmed waypoint briefly, then look back; never arrive on memory.
            turning=self.turn_to(math.atan2(dy,dx))
            if turning:return turning
            if age>16:return self.start_scan('門前幾何記憶過期，需要重新找目標')
            return Decision('observe',reason='轉回記憶的目標方向，等待新的門前幾何確認')
        heading=math.atan2(dy-.65*ny,dx-.65*nx)
        error=self.angle(heading-self.odom[2])
        if abs(error)>.10:
            return Decision('turn',vyaw=math.copysign(.5,error),duration_s=min(.5,abs(error)/.5),
                            reason='對準估計的門前位置，修正側向偏差')
        if corridor is None or not math.isfinite(corridor) or not self.path_clear(self.odom[2],.096):
            return self.start_scan('門前接近路徑受阻或未知',blocked=True)
        self.without_progress+=1
        if self.without_progress>60:
            self.mode='help'
            return Decision('needs_assistance',reason='門前位置持續無法確認，請求協助')
        return Decision('forward',vx=.12,duration_s=.8,
                        reason='接近門前位置後重新確認側向偏差' if fresh_geometry else '依短期目標記憶接近門前，每段仍重新檢查通行距離')

    def remember_ranges(self, cells):
        if cells is None:
            return
        x,y,yaw = self.odom
        for c in range(8):
            values=[cells[r*8+c] for r in (3,4) if cells[r*8+c] is not None
                    and math.isfinite(cells[r*8+c]) and .02 < cells[r*8+c] < 5]
            if not values:
                continue
            radial=min(values)
            angle=yaw-math.atan(((c+.5)/8*2-1)*math.tan(math.radians(22.5)))
            self.points.append((x+.08*math.cos(yaw)+radial*math.cos(angle),
                                y+.08*math.sin(yaw)+radial*math.sin(angle)))
        self.points=self.points[-2048:]

    def path_clear(self, heading, length):
        # Swept circular footprint (body half diagonal .136m + uncertainty margin).
        ux,uy=math.cos(heading),math.sin(heading)
        for px,py in self.points:
            dx,dy=px-self.odom[0],py-self.odom[1]
            along=dx*ux+dy*uy
            across=abs(-dx*uy+dy*ux)
            if -.02 < along < length+.20 and across < .21:
                return False
        return True

    def decide(self, detection, *, frame_id, target_depth_m, corridor_depth_m,
               age_s=0., cancelled=False, tof_cells=None, target_geometry=None):
        if cancelled:
            return Decision('stop', reason='使用者停止')
        if frame_id <= self.last_frame or not math.isfinite(age_s) or age_s > 20:
            return Decision('stop', reason='影像過期或重複，重新觀察')
        self.last_frame = frame_id
        self.remember_ranges(tof_cells)
        valid = detection is not None and detection['confidence'] >= .65
        close = (corridor_depth_m is not None and math.isfinite(corridor_depth_m)
                 and corridor_depth_m < .45)
        if self.mode == 'scan':
            if valid and not self.scan_blocked:
                self.mode = 'track'; self.previous = None; self.misses = 0
                self.events.append({'frame':frame_id,'event':'target_reacquired'})
                return Decision('observe', reason='重新看見目標，先用新影像確認')
            if corridor_depth_m is not None and math.isfinite(corridor_depth_m):
                self.scan_samples.append((self.odom[2],corridor_depth_m))
            if self.scan_angle < 2*math.pi-.02:
                return Decision('scan', vyaw=.5, duration_s=min(.5,(2*math.pi-self.scan_angle)/.5),
                                reason='原地環視四周，尋找目標與可通行方向')
            if not self.scan_blocked:
                self.mode='help'
                return Decision('needs_assistance', reason='已環視一圈仍找不到目標，請協助指定方向')
            if self.recoveries >= 2:
                self.mode='help'
                return Decision('needs_assistance', reason='兩次繞行仍受阻，停止並請求協助')
            candidates=[]
            for sign in (1,-1):
                heading=self.home_heading+sign*math.pi/2
                observed=[d for a,d in self.scan_samples if abs(self.angle(a-heading)) < .28]
                clearance=min(observed) if observed else 0.
                probe_length=min(.75,clearance-.45)
                if probe_length>=.25 and self.path_clear(heading,probe_length):
                    candidates.append((clearance,heading,sign,probe_length))
            if not candidates:
                self.mode='help'
                return Decision('needs_assistance', reason='環視後左右均無足夠距離供試探，請求協助')
            # Keep going around the same side when it remains viable. Choosing
            # the longest ray anew can alternate sides and undo all progress.
            chosen=max(candidates,key=lambda item:(item[2]==self.detour_side,item[0]))
            self.escape_heading=chosen[1]
            self.detour_side=chosen[2]
            self.events.append({'frame':frame_id,'event':'detour_selected','heading':chosen[1],
                                'side':chosen[2],'observed_clearance_m':chosen[0],'probe_length_m':chosen[3]})
            self.escape_remaining=chosen[3]
            self.recoveries+=1
            self.mode='escape_turn'
            return Decision('observe', reason='已找到可試探方向，準備繞行後重新找目標')
        if self.mode == 'help':
            return Decision('needs_assistance', reason='等待協助或新的任務')
        if self.mode == 'escape_turn':
            turning=self.turn_to(self.escape_heading)
            if turning: return turning
            self.mode='escape_move'
        if self.mode == 'escape_move':
            if self.escape_remaining > .015:
                length=min(.096,self.escape_remaining)
                if close or corridor_depth_m is None or not math.isfinite(corridor_depth_m) or not self.path_clear(self.odom[2],length):
                    return self.start_scan('試探路徑再度受阻',blocked=True)
                return Decision('probe',vx=.12,duration_s=length/.12,reason='短段試探繞行，每段後重新檢查距離')
            self.mode='return_goal'
        if self.mode == 'return_goal':
            heading=(math.atan2(self.goal_point[1]-self.odom[1],self.goal_point[0]-self.odom[0])
                     if self.goal_point else self.home_heading)
            turning=self.turn_to(heading)
            if turning: return turning
            self.mode='track'; self.previous=None; self.misses=0
            self.events.append({'frame':frame_id,'event':'detour_completed_rechecking_target'})
            return Decision('observe',reason='繞行後重新觀察目標，確認前再前進')
        if corridor_depth_m is not None and math.isfinite(corridor_depth_m) and corridor_depth_m < .45:
            return self.start_scan('行進走廊有近物，停止前進',blocked=True)
        full_box=valid and detection['box'][0]>.02 and detection['box'][2]<.98
        if full_box and self.last_bearing is not None and self.geometry_confirmed:
            b=detection['box'];current_center=(b[0]+b[2])/2
            current_bearing=self.odom[2]-math.atan((current_center-.5)*2*math.tan(math.radians(41.1)))
            if abs(self.angle(current_bearing-self.last_bearing))>.3:
                self.geometry_confirmed=False
                self.goal_normal=None
        if self.goal_normal and self.geometry_confirmed and not target_geometry:
            return self.approach(frame_id,corridor_depth_m,False)
        if detection is None or detection['confidence'] < .65:
            self.previous = None
            self.arrival_votes = 0
            self.misses+=1
            if self.misses >= 2:
                return self.start_scan('暫時看不見目標')
            return Decision('observe', reason='暫時看不見目標，重看一張再決定搜尋')
        self.misses=0
        box = detection['box']
        center = (box[0]+box[2])/2
        bearing=self.odom[2]-math.atan((center-.5)*2*math.tan(math.radians(41.1)))
        # A clipped door's box centre is the visible fragment, not its bearing.
        changed=full_box and self.last_bearing is not None and abs(self.angle(bearing-self.last_bearing)) > .3
        if full_box:self.last_bearing=bearing
        if changed:
            self.previous=None
            self.goal_normal=None
            self.geometry_confirmed=False
            # Keep the task, but discard the now-inconsistent local geometric memory.
            self.points=[]
            self.remember_ranges(tof_cells)
            self.events.append({'frame':frame_id,'event':'target_or_pose_changed',
                                'interpretation':'目標方位與指令里程預測不符；可能目標移動、定位漂移或辨識誤差，原因未確定'})
        if target_depth_m is not None and math.isfinite(target_depth_m) and target_depth_m > .45:
            self.goal_point=[self.odom[0]+.08*math.cos(self.odom[2])+target_depth_m*math.cos(bearing),
                             self.odom[1]+.08*math.sin(self.odom[2])+target_depth_m*math.sin(bearing)]
        if target_geometry:
            c,s=math.cos(self.odom[2]),math.sin(self.odom[2])
            gx,gy=target_geometry['center_xy'];nx,ny=target_geometry['normal_xy']
            self.goal_point=[self.odom[0]+c*(gx+.08)-s*gy,self.odom[1]+s*(gx+.08)+c*gy]
            self.goal_normal=[c*nx-s*ny,s*nx+c*ny]
            self.last_geometry_frame=frame_id
        previous, self.previous = self.previous, center
        if previous is None or abs(center-previous) > .25:
            self.arrival_votes = 0
            self.geometry_confirmed = False
            return Decision('observe', reason='等待下一張影像確認目標')
        if self.goal_normal and target_geometry:
            self.geometry_confirmed=True
            return self.approach(frame_id,corridor_depth_m,True)
        if abs(center-.5) > .09:
            self.arrival_votes = 0
            # Camera right is negative robot yaw. At most 0.12 rad per segment.
            return Decision('turn', vyaw=-math.copysign(.3, center-.5), duration_s=.4,
                            reason='將目標調整到視野中央')
        if target_depth_m is None or not math.isfinite(target_depth_m) or target_depth_m <= 0:
            self.arrival_votes = 0
            self.depth_misses+=1
            if self.depth_misses >= 3:
                self.depth_misses=0
                return self.start_scan('目標距離連續無法確認',blocked=True)
            return Decision('observe', reason='目標距離未知，保持停止')
        self.depth_misses=0
        if corridor_depth_m is None or not math.isfinite(corridor_depth_m) or corridor_depth_m < .45:
            self.arrival_votes = 0
            return self.start_scan('行進走廊距離未知',blocked=True)
        if target_depth_m<=.7:
            return self.start_scan('門前幾何暫時無法確認，重新觀察')
        self.arrival_votes = 0
        if not self.path_clear(self.odom[2],.096):
            return self.start_scan('已觀察的障礙侵入身體通過範圍',blocked=True)
        # A persistent visual goal must not cause endless detours or spinning.
        if target_depth_m < self.best_distance-.08:
            self.best_distance=target_depth_m;self.without_progress=0
        else:
            self.without_progress+=1
        if self.without_progress > 35:
            self.mode='help'
            return Decision('needs_assistance',reason='多次移動未接近目標，停止並請求協助')
        return Decision('forward', vx=.12, duration_s=.8, reason='短段前進後重新觀察')
