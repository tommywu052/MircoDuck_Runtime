"""Board-local forward assist v2. Monitor mode never changes a command.

Nominal L7 rays with head facing forward; no rear, cliff or free-space guarantee.
No I2C, torque enabling, automatic backoff or autonomous turn commands.
"""
import math
import time
from collections import deque
from ground_filter import GroundExclusion

AXES=('vx','vy','vyaw')
STOP_MM=150. # User-selected sensor-range threshold, not a measured body clearance.
ZONE_TAN=tuple(math.tan(math.radians(((col+.5)/8-.5)*60)) for col in range(8))
L5_ZONE_TAN=tuple(math.tan(math.radians(((col+.5)/8-.5)*45)) for col in range(8))


class ForwardAssist:
    def __init__(self, clock=time.monotonic):
        self.clock=clock
        self.mode='monitor'
        self.mask={'enabled':False,'cells':[]}
        self.mask_synced=False
        self.sensor=None
        self.seq=None
        self.at=-1e9
        self.history=deque(maxlen=7)
        self.observed_history=deque(maxlen=3)
        self.height_history=deque(maxlen=7)
        self.latched=False
        self.latch_upper=False
        self.interventions=0
        self.last={}
        self._assessment_key=None
        self._assessment={}
        self.last_intervention=None
        self.level='unknown'
        self.reason='等待 ToF 資料與本機遮罩同步'
        self.ground=GroundExclusion(clock)
        self.ground_pending=False
        self.ground_frame_status={'enabled':False,'active':False,'excluded_cells':[],'message':'地面排除關閉'}
        self.frame_points={}
        self._reset_warning()

    def _reset_warning(self):
        self.warning_active=False
        self.warning_seq=None
        self.warning_clear_since=None
        self.warning_clear_frames=0

    def _warning_for_frame(self,nearest,ready,threshold):
        # Advance only on distinct sensor frames, never on repeated UI polls.
        if not ready:
            self.warning_clear_since=None
            self.warning_clear_frames=0
            return False
        if self.warning_seq==self.seq:return self.warning_active
        self.warning_seq=self.seq
        if nearest is not None and nearest<threshold:
            self.warning_active=True
            self.warning_clear_since=None
            self.warning_clear_frames=0
        elif self.warning_active:
            if nearest is None or nearest>=threshold+50:
                if self.warning_clear_since is None:self.warning_clear_since=self.at
                self.warning_clear_frames+=1
                if self.warning_clear_frames>=3 and self.at-self.warning_clear_since>=.3:
                    self.warning_active=False
            else:
                self.warning_clear_since=None
                self.warning_clear_frames=0
        return self.warning_active

    def configure_ground(self,enabled,model=None):
        self._reset_warning()
        self.ground_pending=False
        self.ground.configure(enabled,model)
        self.history.clear()
        self.observed_history.clear()
        self.height_history.clear()
        self.at=-1e9
        self.seq=None
        self.latched=False
        self.latch_upper=False
        self._assessment_key=None
        self.last={}

    def _warning_range(self,corridor,kinematic):
        """Confirm isolated far low/below-plane returns; never delay <=300 mm."""
        if not kinematic or not self.ground_frame_status.get('active'):
            return min(corridor.values(),default=None),[]
        heights=self.ground_frame_status.get('height_above_ground_mm',{})
        pending=[]
        for i,d in corridor.items():
            h=heights.get(str(i))
            if not (300<d<600 and h is not None and h<=80):continue
            spatial=any(j!=i and abs(j//8-i//8)<=1 and abs(j%8-i%8)<=1
                and other<600 and abs(other-d)<=60 and heights.get(str(j),999)<=80
                for j,other in corridor.items())
            recent=list(self.history)[-3:]
            stable=(len(recent)==3 and .1<=recent[-1][0]-recent[0][0]<=.3
                and self.clock()-recent[0][0]<=.35
                and all(i in c and 300<c[i]<600 and abs(c[i]-d)<=60 for t,r,c in recent))
            if not (spatial or stable):pending.append(i)
        return min((d for i,d in corridor.items() if i not in pending),default=None),sorted(pending)

    def configure(self, mode, mask):
        if mode not in ('off','monitor','assist'):
            raise ValueError('Unknown obstacle mode')
        if (not isinstance(mask,dict) or type(mask.get('enabled')) is not bool
            or not isinstance(mask.get('cells'),list)
            or any(type(i) is not int or not 0<=i<64 for i in mask['cells'])):
            raise ValueError('Invalid body mask')
        self.mode=mode
        self._reset_warning()
        self.mask={'enabled':mask['enabled'],'cells':sorted(set(mask['cells']))}
        self.mask_synced=True
        self.history.clear()
        self.observed_history.clear()
        self.height_history.clear()
        self.at=-1e9
        self.seq=None
        self.latched=False
        self.latch_upper=False
        self.last={}
        self.last_intervention=None
        self._assessment_key=None

    def cancel(self):
        # Stopping a voice plan never clears an obstacle latch.
        pass

    def unavailable(self, reason='ToF 資料中斷'):
        self._reset_warning()
        self.at=-1e9
        self.history.clear()
        self.observed_history.clear()
        self.height_history.clear()
        self._assessment_key=None
        self.level,self.reason='unknown',reason

    def accept(self, frame):
        if (frame.get('rows'),frame.get('cols'))!=(8,8) or type(frame.get('seq')) is not int:
            raise ValueError('Expected sequenced 8x8 ToF')
        arrays=[frame.get(k) for k in ('distance_mm','status','nb_target_detected')]
        if any(not isinstance(a,list) or len(a)!=64 for a in arrays):
            raise ValueError('Incomplete ToF')
        if any(type(v) not in (int,float) or not math.isfinite(v) for a in arrays for v in a):
            raise ValueError('Non-finite ToF')
        if self.seq is not None and frame['seq']<=self.seq:
            return
        now=self.clock()
        if now-self.at>.6:
            self._reset_warning()
            self.history.clear()
            self.observed_history.clear()
            self.height_history.clear()
        excluded=set(self.mask['cells']) if self.mask['enabled'] else set()
        reliable={i:d for i,(d,s,n) in enumerate(zip(*arrays))
                  if i not in excluded and s==5 and n>0 and 0<d<=4000}
        tangents=L5_ZONE_TAN if self.sensor=='VL53L5CX' else ZONE_TAN
        floor,self.ground_frame_status=self.ground.classify(reliable,self.sensor,getattr(self,'head_command',None),tangents)
        self.frame_points=dict(self.ground.body_points)
        raw_corridor=self.corridor(reliable)
        self.observed_history.append((now,dict(reliable),raw_corridor))
        reliable={i:d for i,d in reliable.items() if i not in floor}
        self.seq,self.at=frame['seq'],now
        self.history.append((now,reliable,{i:d for i,d in raw_corridor.items() if i in reliable}))
        self.height_history.append((now,self.ground_frame_status.get('height_above_ground_mm',{})))

    def corridor(self, values):
        if self.ground_frame_status.get('kind')=='kinematic' and self.ground_frame_status.get('active'):
            return {i:d for i,d in values.items() if i in self.frame_points
                    and self.frame_points[i][0]>0 and abs(self.frame_points[i][1])<=180}
        # Conservative forward prism: 36 cm wide, including nominal feet margin.
        # All heights retained until measured ground/pose calibration is available.
        tangents=L5_ZONE_TAN if self.sensor=='VL53L5CX' else ZONE_TAN
        return {i:d for i,d in values.items()
                if abs(d*tangents[i%8])<=180}

    def evaluate(self, requested, head_forward):
        fresh=self.clock()-self.at<=.6
        speed=math.ceil(max(0.,requested['vx'])*100)/100
        head=tuple(getattr(self,'head_command',[]) or [])
        pose_fresh=0<=self.clock()-self.ground.pose_at<=.15
        kinematic=bool(self.ground.enabled and self.ground.model and self.ground.model['kind']=='kinematic')
        if kinematic:
            head_forward=bool(pose_fresh and self.ground.pose and self.ground.pose['forward_observed'])
        key=(self.seq,fresh,self.sensor,self.mask_synced,head_forward,speed,head,self.ground.generation,self.ground.fresh(),self.ground_pending,pose_fresh)
        if key==self._assessment_key:
            return dict(self._assessment)
        values=self.history[-1][1] if fresh and self.history else {}
        corridor=self.history[-1][2] if fresh and self.history else {}
        # At least two measured rays in each central column; missing rays remain unknown.
        observed=self.observed_history[-1][1] if kinematic and fresh and self.observed_history else values
        columns={c:sum(i%8==c for i in observed) for c in range(2,6)}
        coverage=all(n>=2 for n in columns.values())
        stop=STOP_MM
        warning=max(600.,stop+200)
        nearest=min(corridor.values(),default=None)
        near={i for i,d in corridor.items() if d<=stop}
        confirmed=set();range_confirmed=set();temporal={}
        for i in near:
            hits=[(t,c[i]) for t,r,c in list(self.history)[-2:] if self.clock()-t<=.65 and i in c and c[i]<=stop]
            stable_range=(len(hits)==2 and hits[-1][0]-hits[0][0]>=.06
                and abs(hits[-1][1]-hits[0][1])<=max(25,min(hits[0][1],hits[1][1])*.15))
            if stable_range:range_confirmed.add(i)
            consistent_height=True
            if self.ground.enabled and self.ground.model and self.ground.model['kind'] in ('plane','kinematic'):
                heights=[h[str(i)] for t,h in self.height_history if self.clock()-t<=.65 and str(i) in h]
                current=self.ground_frame_status.get('height_above_ground_mm',{}).get(str(i))
                # Near-plane uncertainty must not turn two noisy ranges into a latched obstacle.
                needed=3 if current is not None and current<=40 else 2
                recent=heights[-needed:]
                consistent_height=(len(recent)==needed and min(recent)>self.ground.model['tolerance_mm']
                    and max(recent)-min(recent)<=max(8,min(recent)*.25))
            if (consistent_height and len(hits)==2 and hits[-1][0]-hits[0][0]>=.06
                and abs(hits[-1][1]-hits[0][1])<=max(25,min(hits[0][1],hits[1][1])*.15)):
                confirmed.add(i)
            if kinematic:
                window=[(t,c) for t,r,c in self.history if self.clock()-t<=.65]
                recent_hits=[(t,c[i]) for t,c in window if i in c and c[i]<=stop]
                span=recent_hits[-1][0]-recent_hits[0][0] if recent_hits else 0.
                occupancy=len(recent_hits)/len(window) if window else 0.
                distances=[d for _,d in recent_hits]
                heights=[h[str(i)] for t,h in self.height_history
                         if self.clock()-t<=.65 and str(i) in h and any(abs(t-at)<1e-6 for at,_ in recent_hits)]
                stable=(len(recent_hits)>=4 and span>=.18 and occupancy>=.75
                    and max(distances)-min(distances)<=max(25,min(distances)*.15)+speed*1000*span
                    and len(heights)==len(recent_hits)
                    and min(heights)>self.ground.model['tolerance_mm']
                    and max(heights)-min(heights)<=max(10,min(heights)*.25))
                temporal[str(i)]={'hits':len(recent_hits),'frames':len(window),
                    'span_s':round(span,3),'occupancy':round(occupancy,2),'confirmed':stable}
                if not stable:confirmed.discard(i)
        # A single short range cannot establish an obstacle; require repeated evidence.
        urgent_cells=set() if kinematic else {i for i,d in corridor.items() if d<=stop}
        urgent=bool(urgent_cells)
        tangents=L5_ZONE_TAN if self.sensor=='VL53L5CX' else ZONE_TAN
        _,ground_now=self.ground.classify({},self.sensor,list(head),tangents)
        ground_ready=not self.ground.enabled or (fresh and ground_now['active'] and self.ground_frame_status['active'])
        uncertain_ground=self.ground_pending or not ground_ready
        warning_nearest,warning_pending=self._warning_range(corridor,kinematic)
        warning_active=self._warning_for_frame(warning_nearest,
            fresh and self.sensor in ('VL53L7CX','VL53L5CX') and self.mask_synced
            and head_forward and not uncertain_ground and coverage,warning)
        upper_confirmed={i for i in range_confirmed if i//8<4}
        if kinematic and uncertain_ground:upper_confirmed=set()
        if not fresh:
            level,reason='unknown','ToF 資料過期／未連線'
        elif self.sensor not in ('VL53L7CX','VL53L5CX'):
            level,reason='unknown','尚未確認支援的 ToF 感測器型號'
        elif not self.mask_synced:
            level,reason='unknown','尚未同步本機遮罩'
        elif not head_forward:
            level,reason='unknown','頭部尚未朝前或姿態資料過期'
        elif uncertain_ground and upper_confirmed:
            level,reason='blocked','上半部連續確認近障礙；地面尚未確認'
        elif self.ground_pending:
            level,reason='unknown','地面尚未確認；上半部近障礙仍攔停，下半部警示續行'
        elif not ground_ready:
            level,reason='unknown',ground_now['message'] if not ground_now['active'] else '等待校正角度下的新 ToF 資料'
        elif urgent or confirmed:
            level,reason='blocked','持續近距離回波觸發停步；尚未辨識物體或排除反射干擾'
        elif near:
            level,reason='warning','近距離回波尚未通過時間一致性檢查；減速觀察'
        elif not coverage:
            level,reason='unknown','行進走廊觀測不足；無目標不是空曠'
        elif warning_active:
            level,reason='warning',('接近障礙，限制前進速度' if nearest is not None and nearest<warning
                else '距離已增加；等待連續穩定超過 65 cm 再解除減速')
        else:
            level,reason='clear',('孤立低矮遠距回波待連續確認；近距離保護仍有效' if warning_pending
                else '已觀測區域未見近距離障礙（仍有稀疏盲區）')
        self.level,self.reason=level,reason
        self._assessment_key=key
        self._assessment=dict(level=level,message=reason,fresh=fresh,nearest_mm=nearest,
                    corridor_valid=len(corridor),central_column_counts=columns,
                    stop_mm=round(stop),warning_mm=round(warning),coverage_ok=coverage,
                    warning_release_mm=round(warning+50),warning_release_min_s=.3,
                    warning_release_min_frames=3,warning_release_frames=self.warning_clear_frames)
        self._assessment.update(warning_pending_indices=warning_pending,
                    warning_nearest_mm=warning_nearest,warning_confirmation_min_frames=3,
                    warning_confirmation_min_s=.1,warning_immediate_range_mm=300)
        evidence = sorted(upper_confirmed if uncertain_ground else ((confirmed|urgent_cells) or near), key=lambda i: corridor[i])
        self._assessment.update(
            temporal_confirmation=temporal,
            temporal_filter={'min_hits':4,'min_span_s':.18,'min_occupancy':.75,'window_s':.65} if kinematic else None,
            head_forward=bool(head_forward), ground_verified=self.ground.enabled and ground_ready and not self.ground_pending,
            limited_height_observation=uncertain_ground,
            unverified_near_indices=sorted(near-upper_confirmed) if uncertain_ground else [], blocking_indices=evidence,
            blocking_cells=[{'index': i, 'row': i//8+1, 'col': i%8+1,
                             'distance_mm': corridor[i], 'confirmed': i in upper_confirmed if uncertain_ground else i in confirmed,
                             'height_above_ground_mm': self.ground_frame_status.get('height_above_ground_mm',{}).get(str(i)) if ground_ready else None,
                             'ground_reason': ('未校正此格' if str(i) not in self.ground.model.get('zones',{}) else '不符合已記錄的地面距離')
                                if self.ground.enabled and self.ground.model and self.ground.model['kind']=='zones'
                                else '運動學判斷不在地面高度' if kinematic else '偏離地面平面' if self.ground.enabled else '地面排除關閉',
                             'urgent': corridor[i]<=stop,
                             'temporal':temporal.get(str(i))} for i in evidence[:8]],
            lower_field_hits=bool(evidence) and all(i//8>=5 for i in evidence),
            ground_removed=self.ground.enabled and ground_ready,
            ground={**self.ground_frame_status,'enabled':self.ground.enabled,'active':self.ground.enabled and ground_ready,
                    'message':ground_now['message'] if not ground_now['active'] else self.ground_frame_status['message']})
        if self.ground_pending:
            for cell in self._assessment['blocking_cells']:
                cell['ground_reason']='上半部連續可靠近回波；地面仍未確認'
        return dict(self._assessment)

    def filter(self, requested, *, allowed=True, head_forward=True, manual_changed=False, autonomous=False):
        req={k:float(requested.get(k,0.)) for k in AXES}
        if any(not math.isfinite(v) for v in req.values()):
            req=dict.fromkeys(AXES,0.)
        assessment=self.evaluate(req,head_forward)
        head_forward=assessment['head_forward']
        candidate=dict(req)
        forward=req['vx']>.001
        if not allowed:
            candidate=dict.fromkeys(AXES,0.)
            assessment['message']='原控制器未就緒／姿態不允許行走；感測：'+assessment['message']
        elif forward and assessment['level']=='blocked':
            candidate['vx']=0.
            if autonomous: candidate=dict.fromkeys(AXES,0.)
        elif forward and assessment['level']=='unknown':
            assessment['message']+='；感測不確定，依設定警示續行'
        elif forward and assessment['level']=='warning':
            pending_near=bool(assessment.get('temporal_confirmation')) and not any(
                c['confirmed'] for c in assessment['blocking_cells'])
            candidate['vx']=min(req['vx'],.08 if pending_near else .18)
        # Physical obstacle latch requires two clear frames AND stick neutral.
        if assessment['level']=='blocked' and any(c['confirmed'] for c in assessment['blocking_cells']) and forward:
            if not self.latched: self.interventions+=self.mode=='assist'
            self.latched=True
            self.latch_upper=assessment['limited_height_observation']
        if self.latched:
            history=self.observed_history if self.ground.model and self.ground.model['kind']=='kinematic' else self.history
            recent=[(t,{i:d for i,d in c.items() if not self.latch_upper or i//8<4})
                    for t,r,c in list(history)[-2:]]
            clear=len(recent)==2 and all(self.clock()-t<=.65 and c
                and min(c.values())>=assessment['stop_mm']+50 for t,c in recent)
            if self.latch_upper:
                coverage=bool(self.history) and all(
                    any(i//8<4 and i%8==col for i in self.history[-1][1]) for col in range(2,6))
            else:
                coverage=assessment['coverage_ok']
            if clear and coverage and head_forward and not any(abs(v)>.001 for v in req.values()):
                self.latched=False
                self.latch_upper=False
            elif forward and (assessment['level']!='unknown' or self.latch_upper):
                candidate['vx']=0.
                assessment['message']=('上半部已確認近障礙；保持停步，等待可靠清空並回中' if self.latch_upper
                    else assessment['message']+'；停步鎖定，通道恢復後請先回中再前進')
        # This front-only assistant does not gate an operator-requested reverse or side step.
        # Original controller readiness/pose gates above still apply to every direction.
        if allowed and not forward:
            assessment['message']='前方避障不限制本次後退／側移／轉向；後方與側方未監測' if any(abs(v)>.001 for v in req.values()) else assessment['message']
        output=candidate if self.mode=='assist' else req
        self.last={**assessment,'uncertainty_policy':'warn_continue','requested':req,'candidate':candidate,'output':output,
                   'intervening':self.mode=='assist' and output!=req,
                   'would_intervene':candidate!=req,'source':'voice' if autonomous else 'gamepad',
                   'command_at':self.clock()}
        if self.last['intervening']:
            self.last_intervention={k:self.last[k] for k in
                ('requested','output','message','command_at','source','blocking_cells','stop_mm')}
        return output

    def status(self):
        fresh=self.clock()-self.at<=.6
        # Idle diagnostics must evaluate perception without fabricating a motor command.
        observed=self.last or self.evaluate(dict.fromkeys(AXES,0.),True)
        return {'enabled':self.mode!='off','revision':2,'ground_revision':3,'kinematic_revision':1,'temporal_revision':4,'uncertainty_policy':'warn_continue','mode':self.mode,'sensor':self.sensor,
                **observed,'fresh':fresh,'level':self.level if fresh else 'unknown',
                'message':observed.get('message',self.reason) if fresh or observed.get('level')=='unknown' else 'ToF 資料過期／未連線；感測不確定時警示續行',
                'age_s':round(self.clock()-self.at,3) if self.at>0 else None,
                'seq':self.seq,'mask':self.mask,'mask_synced':self.mask_synced,
                'latched':self.latched,'latch_scope':('upper_half' if self.latch_upper else 'full_corridor') if self.latched else None,'interventions':self.interventions,
                'last_intervention':self.last_intervention,
                'head_command':getattr(self, 'head_command', None),
                'ground_config':{'enabled':self.ground.enabled,'pending':self.ground_pending,'model_available':self.ground.model is not None,'kind':self.ground.model.get('kind') if self.ground.model else None},
                'release_requirements': ['連續兩筆通道距離超過停步門檻加 50 mm', '觀測覆蓋足夠且頭部朝前', '搖桿回中／語音動作停止'] if self.latched else [],
                'geometry':'CAD FK + measured joints + gravity; nominal optical rays' if self.ground.model and self.ground.model['kind']=='kinematic' else 'nominal forward rays; head fixed; all heights retained',
                'rear_and_sides_observed':False,'stale_s':.6,
                'command_age_s':round(self.clock()-self.last['command_at'],3) if self.last else None}
