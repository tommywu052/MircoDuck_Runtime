"""Actual maploc metric RPC algorithm feeds policy-driven navigation in MuJoCo."""
import argparse,json,math
from pathlib import Path
import video_official_navigation
from sim_metric_rgb import MetricSimulation,CASES,run,render,mujoco,cv2,np
from official_navigation import inverse_apply,offset
from recovering_metric_visual import compose

class NativeRGBSimulation(MetricSimulation):
    def __init__(self,out,case,rgb=True,real_textures=False):
        video_official_navigation.BUILD=Path('D:/CodexArtifacts/open_microduck/rgb-control-20261117/build/release')
        super().__init__(out,case,rgb,.005,True,.06,'recovering-v1')
        self.native_anchor=None;self.native_pending=None;self.native_results=[];self.baseline=None
        self.native_applied_t=None
        self.real_textures=real_textures
    def configure_spec(self,spec):
        super().configure_spec(spec)
        if not self.real_textures:return
        from replay_metric_real import Preparation
        root=Path('D:/CodexArtifacts/open_microduck/rgb-shadow-live-20261117')
        rows=json.loads((root/'replay-input/selected-frames.json').read_text());prep=Preparation()
        first=prep.image(root/'replay-input/live-rgb'/rows[0]['image'])
        room=prep.image(root/'replay-input/live-rgb'/rows[685]['image'])
        for name,texture,repeat in [('real-floor',first[400:630,20:340],2.),('real-room',room[30:330,10:350],1.)]:
            path=(self.out/(name+'.png')).resolve();cv2.imwrite(str(path),texture)
            spec.add_texture(name=name,type=mujoco.mjtTexture.mjTEXTURE_2D,file=str(path))
            mat=spec.add_material(name=name);mat.textures[1]=name;mat.texrepeat=[repeat,repeat]
        for geom in spec.geoms:
            if geom.type==mujoco.mjtGeom.mjGEOM_PLANE:geom.material='real-floor'
            elif geom.name in ('north','south','east','west'):geom.material='real-room'
    def sensor_fault(self,t):
        data=super().sensor_fault(t)
        if self.rgb_enabled and t>=5 and self.native_anchor is None:data['metric_begin']=True
        if self.native_pending is not None:
            data['metric']=self.native_pending;self.native_pending=None
        return data
    def localization_check(self,model,data,sensor,t,odom):
        if (sensor.get('metric_anchor') or {}).get('session'):self.native_anchor=sensor['metric_anchor']
        self.baseline=sensor.get('baseline_map_pose')
        if sensor.get('metric_result'):
            self.native_results.append(dict(t=t,result=sensor['metric_result']))
            if sensor['metric_result'].get('applied'):self.native_applied_t=t
        super().localization_check(model,data,sensor,t,odom)
        # Use production confidence, including its distinction between a local
        # increment and recovery of a past position error. A fresh application
        # must not override an unresolved motion conflict in simulation either.
        return self.confidence.update(self.motion,round(t*1e9),sensor.get('tracking'))
    def metric_delivery(self,metric,odom,t):
        if not self.rgb_enabled or self.native_anchor is None:return
        a=self.native_anchor['pose'];pose=compose([a[k] for k in ('x','y','yaw')],metric['pose'])
        self.native_pending=dict(session=self.native_anchor['session'],t_ns=metric['t_ns'],
            pose=dict(zip(('x','y','yaw'),pose)),source_odom=odom,inliers=metric['inliers'],
            coverage=metric['coverage'],reprojection_px=metric['reprojection_px'],
            local_bridge=metric.get('reference_scope')=='odometry_bridged_local',reference_id=metric['session'])
    def corrected_pose(self,mapped,odom,t):
        # mapped already came from the actual native maploc feedback path. The
        # Python transform here only lets the existing evaluator compare both
        # native mappers on identical sensor history; it adds no correction.
        if self.baseline:
            b=self.baseline;p=[b[k] for k in ('x','y','yaw')]
            baseline=[*inverse_apply(self.origin,p),math.atan2(math.sin(p[2]-self.origin[2]),math.cos(p[2]-self.origin[2]))]
        else:baseline=mapped
        self.visual_transform=offset(mapped,odom)
        if self.rgb_enabled:return super().corrected_pose(baseline,odom,t)
        return super().corrected_pose(mapped,odom,t)
    def close(self,out):
        super().close(out)
        (out/'native-metric-feedback.json').write_text(json.dumps(self.native_results,indent=2))
        path=out/'navigation.json';report=json.loads(path.read_text());report.update(
            feedback_path='PC RGB -> maploc.offer_metric -> native map pose -> GoalFollower -> saved robot1 policy',
            native_metric_applied=sum(x['result'].get('applied',False) for x in self.native_results),
            native_metric_rejections=[x for x in self.native_results if x['result'].get('error')],
            real_photo_surface_textures=self.real_textures,
            scene_is_reconstruction=False,frontend=self.frontend)
        path.write_text(json.dumps(report,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True)
    p.add_argument('--case',choices=['turn_translation','restrained5','false_odom5','pc_faults'],required=True)
    p.add_argument('--seconds',type=float);p.add_argument('--without-rgb',action='store_true')
    p.add_argument('--real-textures',action='store_true');p.add_argument('--render',action='store_true');a=p.parse_args()
    if a.out.exists():raise FileExistsError(a.out)
    f=NativeRGBSimulation(a.out,a.case,not a.without_rgb,a.real_textures)
    try:run(a.out,motor='native_m6',seconds=a.seconds or CASES[a.case][1],physics_hz=1000,feedback=f,walk_start=5.,record=False)
    finally:
        if a.out.exists():f.close(a.out)
    if a.render:render(a.out,a.case)
