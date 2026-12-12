"""Board-side CAD/telemetry heights and legacy fitted-floor models; never fits planes."""
import math
import time
from tof_kinematics import MODEL_ID,pose_geometry,floor_bounds,classify as classify_kinematic


class GroundExclusion:
    def __init__(self,clock=time.monotonic):
        self.clock=clock
        self.expires_at=0.
        self.enabled=False
        self.model=None
        self.generation=0
        self.pose=None
        self.pose_at=-1e9
        self.pose_error='等待實測關節與 IMU'
        self.body_points={}
        self.previous_pose=None

    def update_pose(self,state,at=None):
        self.pose_at=self.clock() if at is None else at
        try:
            self.pose=pose_geometry(state);self.pose_error=''
            previous=self.previous_pose
            self.previous_pose=(self.pose_at,self.pose)
            if previous and 0<self.pose_at-previous[0]<=.2:
                dt=self.pose_at-previous[0]
                speed=max(abs(a-b) for a,b in zip(self.pose['head_joints_rad'],previous[1]['head_joints_rad']))/dt
                if speed>1.5:
                    self.pose=None;self.pose_error='頭部快速移動，曝光時姿態不確定；不排除地面'
        except (ValueError,TypeError):
            self.pose=None;self.pose_error='姿態無效／非支撐狀態，不排除地面'
            self.previous_pose=None

    @staticmethod
    def validated(model):
        if not isinstance(model,dict) or model.get('sensor') not in ('VL53L5CX','VL53L7CX'):
            raise ValueError('地面模型缺少正確感測器型號')
        head=model.get('head_reference')
        if not isinstance(head,list) or len(head)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) for v in head):
            raise ValueError('地面模型缺少頭部姿態')
        tolerance=model.get('tolerance_mm',12)
        if type(tolerance) not in (int,float) or not math.isfinite(tolerance) or not 5<=tolerance<=20:
            raise ValueError('地面容差需為 5–20 mm')
        value={'sensor':model['sensor'],'head_reference':list(head),'tolerance_mm':float(tolerance),'kind':model.get('kind')}
        if value['kind']=='kinematic':
            if model.get('model_id')!=MODEL_ID:raise ValueError('運動學模型版本不符')
            value['model_id']=MODEL_ID
        elif value['kind']=='plane':
            n=model.get('normal');d=model.get('offset_mm')
            if (not isinstance(n,list) or len(n)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in n)
                or abs(sum(v*v for v in n)-1)>.02 or n[1]<.75
                or type(d) not in (int,float) or not math.isfinite(d) or not -500<d<-50):
                raise ValueError('地面平面參數不合理')
            value.update(normal=list(n),offset_mm=float(d))
            if model.get('tracked') is True:value['tracked']=True
        elif value['kind']=='zones':
            zones=model.get('zones')
            if not isinstance(zones,dict) or not zones or len(zones)>32:
                raise ValueError('請先校正選定的地面格')
            cleaned={}
            for key,distance in zones.items():
                modes=distance if isinstance(distance,list) else [distance]
                if (not isinstance(key,str) or not key.isdigit() or str(int(key))!=key or not 32<=int(key)<64
                    or not 1<=len(modes)<=3 or any(type(d) not in (int,float) or not math.isfinite(d) or not 80<=d<=3000 for d in modes)):
                    raise ValueError('指定地面格只能位於下半部，距離需為 80–3000 mm')
                modes=sorted(float(d) for d in modes)
                if any(b-a<2*tolerance+6 for a,b in zip(modes,modes[1:])):
                    raise ValueError('地面距離峰太接近；不能合併成寬距離遮罩')
                cleaned[key]=modes if isinstance(distance,list) else modes[0]
            value['zones']=cleaned
        else:
            raise ValueError('不支援的地面模型')
        return value

    def configure(self,enabled,model=None):
        if type(enabled) is not bool:
            raise ValueError('地面排除開關需為布林值')
        value=self.validated(model) if model is not None else self.model
        if enabled and value is None:
            raise ValueError('請先校正地面，再啟用排除')
        self.model=value
        self.enabled=enabled
        self.expires_at=self.clock()+2 if enabled and value and value.get('tracked') else 0.
        self.generation+=1

    def renew_plane(self,model):
        value=self.validated(model)
        if value['kind']!='plane' or not value.get('tracked'):raise ValueError('需為 PC 即時平面模型')
        if not self.enabled or not self.model or not self.model.get('tracked'):raise ValueError('地面追蹤尚未啟用')
        old=self.model
        if (value['sensor']!=old['sensor'] or value['head_reference']!=old['head_reference']
            or max(abs(a-b) for a,b in zip(value['normal'],old['normal']))>.12
            or abs(value['offset_mm']-old['offset_mm'])>40):
            raise ValueError('平面姿態改變，需停止後重新估計')
        self.model=value;self.expires_at=self.clock()+2;self.generation+=1

    def fresh(self):
        return not (self.enabled and self.model and self.model.get('tracked')) or self.clock()<=self.expires_at

    def classify(self,values,sensor,head,tangents):
        self.body_points={}
        status={'enabled':self.enabled,'active':False,'excluded_cells':[],
                'kind':self.model.get('kind') if self.model else None,'message':'地面排除關閉'}
        if not self.enabled:return {},status
        if not self.fresh():
            status['message']='PC 地面平面驗證逾時；地面判斷未知';return {},status
        if not self.model or sensor!=self.model['sensor']:
            status['message']='地面模型與感測器不符；地面判斷未知';return {},status
        if self.model['kind']=='kinematic':
            age=self.clock()-self.pose_at
            status.update(method='kinematic_height',pose_age_s=None if self.pose_at==-1e9 else round(age,3),model_id=MODEL_ID,
                          synchronization='board monotonic receive time; no hardware exposure timestamp')
            if self.pose is None or not 0<=age<=.15:
                status['message']=self.pose_error or '實測關節／IMU 過期，不排除地面'
                return {},status
            floor,heights,expected,self.body_points=classify_kinematic(values,tangents,self.pose)
            low,high=floor_bounds(self.pose)
            status.update(active=True,excluded_cells=sorted(floor),height_above_ground_mm=heights,
                          expected_floor_range_mm=expected,**self.pose,
                          exclusion_height_bounds_mm=[low,high],
                          supported_floor_lower_bound_mm=-50 if self.pose.get('floor_profile')=='duck1-floor-22cm-v1' else low,
                          supported_floor_cells=[i for i in floor if heights[str(i)]<low],
                          message=('個體地面模型 '+self.pose['floor_profile']+f'（{low:g}～+{high:g} mm）' if self.pose.get('floor_profile')
                                   else '依 CAD 關節鏈、實測關節與 IMU 計算離地高度（±20 mm）'))
            return floor,status
        if (not isinstance(head,list) or len(head)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) for v in head)
            or max(abs(a-b) for a,b in zip(head,self.model['head_reference']))>.03):
            status['message']='頭部偏離地面參考角度；地面判斷未知';return {},status
        selected={}
        tolerance=self.model['tolerance_mm']
        heights={}
        for i,d in values.items():
            if self.model['kind']=='zones':
                if i<32:continue
                baseline=self.model['zones'].get(str(i))
                modes=baseline if isinstance(baseline,list) else [baseline] if baseline is not None else []
                matches=any(abs(d-value)<=tolerance for value in modes)
            else:
                x=d*tangents[i%8];y=d*tangents[i//8]
                n=self.model['normal']
                height=-(n[0]*x+n[1]*y+n[2]*d+self.model['offset_mm'])
                heights[str(i)]=round(height,1)
                matches=abs(height)<=tolerance
            if matches:selected[i]=d
        status.update(active=True,excluded_cells=sorted(selected),message='僅排除符合校正地面距離的點；不代表全方向無障礙')
        if self.model['kind']=='plane':
            status.update(height_above_ground_mm=heights,plane_normal=self.model['normal'],
                sensor_plane_distance_mm=round(-self.model['offset_mm'],1),tolerance_mm=tolerance,
                tracked=bool(self.model.get('tracked')),message='按離地高度排除地面（±'+str(int(tolerance))+' mm）；凸起與無法確認的回波保留')
        return selected,status
