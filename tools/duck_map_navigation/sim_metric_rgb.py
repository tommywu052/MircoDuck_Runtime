"""Metric RGB ablation with saved robot1 policy; simulator is sensor generator only."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

from sim_navigation_faults import FaultSimulation, CASES, run, render, mujoco, np, cv2, result_is_fresh
from official_navigation import offset, apply


class MetricSimulation(FaultSimulation):
    def __init__(self,out,case,rgb=True,depth_noise=0.,head_camera=False,arrival_radius=.08,frontend='baseline'):
        super().__init__(out,case)
        self.rgb_enabled=rgb;self.visual_transform=None;self.metric_result=None
        self.comparison=[];self.mapping_samples=[];self.latest_odom=None
        self.last_metric_ns=-1;self.calibration=None;self.initial_rotation=None
        self.cloud_pending=None
        self.depth_noise=depth_noise;self.rng=np.random.default_rng(241)
        self.camera_frames=[];self.camera_times=[]
        self.metric_inputs=[]
        self.head_camera=head_camera;self.camera_name='head_camera' if head_camera else 'fault-rgb'
        self.fk=None
        self.arrival_radius=arrival_radius
        self.settled_arrival_radius=min(.08,arrival_radius+.02)
        self.frontend=frontend

    def configure_spec(self,spec):
        super().configure_spec(spec)
        if self.head_camera:
            camera=next(c for c in spec.cameras if c.name=='head_camera');camera.fovy=65.
            site=next(s for s in spec.sites if s.name=='head_camera')
            # CAD site uses X-forward/Y-left/Z-up; MuJoCo camera uses
            # -Z-forward/X-right/Y-up. The legacy camera quaternion looks
            # inward at the head shell and is not a usable optical sensor.
            matrix=np.empty(9);mujoco.mju_quat2Mat(matrix,site.quat)
            gl=matrix.reshape(3,3)@np.array([[0,0,-1],[-1,0,0],[0,1,0]])
            quat=np.empty(4);mujoco.mju_mat2Quat(quat,gl.ravel());camera.quat=quat

    def camera_extrinsics(self,model,data):
        cam=model.camera(self.camera_name).id
        # Forward kinematics with ONLY measured joint angles. World translation
        # and base rotation are reset, so truth cannot leak through extrinsics.
        if self.fk is None:self.fk=mujoco.MjData(model)
        self.fk.qpos[self.ids]=data.qpos[self.ids];self.fk.qpos[:7]=[0,0,0,1,0,0,0]
        mujoco.mj_forward(model,self.fk)
        bc=np.eye(4);bc[:3,:3]=self.fk.cam_xmat[cam].reshape(3,3)@np.diag([1,-1,-1])
        bc[:3,3]=self.fk.cam_xpos[cam]-self.fk.xpos[self.body]
        return bc

    def localization_check(self,model,data,sensor,t,odom):
        if self.camera is None:
            model.vis.global_.offheight=max(640,model.vis.global_.offheight)
            self.camera=mujoco.Renderer(model,height=640,width=360)
            cam=model.camera(self.camera_name).id
            bc=self.camera_extrinsics(model,data)
            f=320/math.tan(math.radians(float(model.cam_fovy[cam]))/2)
            self.bc=bc;self.cb=np.linalg.inv(bc)
            self.calibration=dict(K=[[f,0,179.5],[0,f,319.5],[0,0,1]],body_from_camera=bc.tolist(),frontend=self.frontend)
            r=data.xmat[self.body].reshape(3,3)
            yaw=odom['yaw'];c,s=math.cos(yaw),math.sin(yaw)
            self.initial_rotation=(np.array([[c,s,0],[-s,c,0],[0,0,1]])@r).tolist()
        if t>=self.next_image:
            self.next_image=t+.2
            self.bc=self.camera_extrinsics(model,data);self.cb=np.linalg.inv(self.bc)
            self.camera.update_scene(data,camera=self.camera_name)
            upright=self.camera.render().copy()
            self.camera_frames.append(upright.copy());self.camera_times.append(t)
            raw=cv2.imencode('.jpg',cv2.rotate(cv2.cvtColor(upright,cv2.COLOR_RGB2BGR),cv2.ROTATE_90_COUNTERCLOCKWISE))[1].tobytes()
            # Same 64 native ToF beam geometry as obstacle mapping, no renderer
            # depth buffer. Sensor endpoints transformed with calibrated rigid
            # extrinsics; true robot translation is never transmitted to PC.
            r=data.xmat[self.body].reshape(3,3);p=data.xpos[self.body]
            origin=np.array(sensor['sensor_position']);samples=[];body_points=[]
            for direction in sensor['directions']:
                direction=np.array(direction);hit=np.array([-1],np.int32)
                distance=mujoco.mj_ray(model,data,p+r@origin,r@direction,np.array([1,0,0,0,0,0],np.uint8),1,-1,hit)
                if .08<distance<2.:
                    endpoint=origin+direction*(distance+self.rng.normal(0,self.depth_noise))
                    point=self.cb[:3,:3]@endpoint+self.cb[:3,3]
                    if point[2]>.08:samples.append(point.tolist());body_points.append(endpoint.tolist())
            meta=dict(t_ns=round(t*1e9),boot_id='metric-simulation',odom=odom,head=[0.]*4,
                metric_calibration=self.calibration,depth_samples_camera=samples)
            meta['body_from_camera']=self.bc.tolist()
            meta['gravity']=(data.xmat[self.body].reshape(3,3).T@np.array([0.,0.,-1.])).tolist()
            # Evaluation-only clouds, never passed to PC/controller. Keep each
            # identical ray set to compare mapping distortion on the same path.
            points=np.asarray(body_points).reshape(-1,3)
            keep=(points@r.T)[:,2]+sensor['position'][2]>.05
            points=points[keep]
            yaw0=self.origin[2];c,s=math.cos(yaw0),math.sin(yaw0)
            initial_inverse=np.array([[c,s,0],[-s,c,0],[0,0,1]])
            rays=points@r.T@initial_inverse.T
            from official_navigation import inverse_apply
            truth_xy=inverse_apply(self.truth_origin,data.xpos[self.body])
            self.cloud_pending=dict(t=t,rays=rays[:,:2],imu_yaw=odom['yaw']-yaw0,truth_xy=truth_xy)
            if abs(t-5.)<.03:meta['known_start_rotation']=self.initial_rotation
            self.metric_inputs.append(meta)
            if not(self.case=='pc_faults' and 16<=t<22):
                try:
                    result=self.client.process(raw,[],meta)
                    # One PC worker: a slow computation consumes capture slots,
                    # rather than unrealistically processing concurrent frames.
                    self.next_image=t+max(.2,result['processing_ms']/1000)
                    # Delivery includes measured PC processing time, not just a
                    # nominal transport delay; late results share the real guard.
                    delay=2. if self.case=='pc_faults' and 8<=t<12 else .06+result['processing_ms']/1000
                    self.pending_images.append((t+delay,result,dict(odom),body_points))
                except (OSError,ValueError) as exc:
                    self.rgb_log.append(dict(t=t,outcome='pc_error',error=str(exc)))
            else:self.rgb_log.append(dict(t=t,outcome='pc_disconnected'))
        ready=[x for x in self.pending_images if x[0]<=t]
        self.pending_images=deque(x for x in self.pending_images if x[0]>t)
        for _,result,source_odom,points in ready:
            fresh=result_is_fresh(result,result['t_ns'],round(t*1e9)) and result['t_ns']>self.last_metric_ns
            metric=result.get('metric')
            if fresh:
                self.motion=result.get('motion')
                if metric and metric['accepted']:
                    self.metric_result=metric;self.last_metric_ns=result['t_ns']
                    self.visual_transform=offset(metric['pose'],[source_odom[k] for k in ('x','y','yaw')])
                    self.metric_delivery(metric,source_odom,t)
            self.rgb_log.append(dict(t=t,age_s=t-result['t_ns']/1e9,outcome='accepted' if fresh else 'stale_rejected',**result))
        confidence=self.confidence.update(self.motion,round(t*1e9),sensor.get('tracking'))
        if self.rgb_enabled and self.metric_result and t-self.last_metric_ns/1e9<.8:
            confidence=dict(state='metric_rgb',arrival_allowed=True)
        return confidence

    def metric_delivery(self,metric,source_odom,t):
        pass

    def corrected_pose(self,mapped,odom,t):
        corrected=list(mapped)
        if self.rgb_enabled and self.visual_transform is not None:
            xy=apply(self.visual_transform,odom)
            yaw=math.atan2(math.sin(odom[2]+self.visual_transform[2]),math.cos(odom[2]+self.visual_transform[2]))
            corrected=[*xy,yaw]
        self.comparison.append(dict(t=t,native=list(mapped),corrected=corrected,odom=list(odom),
            rgb_age_s=None if self.last_metric_ns<0 else t-self.last_metric_ns/1e9))
        if self.cloud_pending:
            cloud=self.cloud_pending;self.cloud_pending=None
            def project(pose):
                a=pose[2]-cloud['imu_yaw'];c,s=math.cos(a),math.sin(a)
                return (cloud['rays']@np.array([[c,s],[-s,c]])+np.asarray(pose[:2])).tolist()
            self.mapping_samples.append(dict(t=t,native=project(mapped),rgb=project(corrected),
                truth=(cloud['rays']+cloud['truth_xy']).tolist()))
        return corrected

    def close(self,out):
        super().close(out)
        (out/'pose-comparison.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.comparison))
        (out/'map-cloud-comparison.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.mapping_samples))
        np.savez_compressed(out/'camera-frames.npz',images=np.asarray(self.camera_frames),t=np.asarray(self.camera_times))
        (out/'metric-inputs.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.metric_inputs))
        report=json.loads((out/'navigation.json').read_text())
        metrics=[x['metric'] for x in self.rgb_log if x.get('metric')]
        report.update(rgb_metric_enabled=self.rgb_enabled,metric_accepted=sum(x['accepted'] for x in metrics),
            final_confidence=self.rows[-1]['confidence'] if self.rows else None,
            estimated_arrival_radius_m=self.arrival_radius,
            settled_arrival_radius_m=self.settled_arrival_radius,
            depth_noise_sigma_m=self.depth_noise,
            rgb_camera='model head_camera with joint-based dynamic extrinsics' if self.head_camera else 'calibrated trunk rigid camera',
            metric_processed=len(metrics),keyframes=max((x.get('keyframes',0) for x in metrics),default=0),
            localization='RGB SIFT + sparse 64-beam ToF keyframes + PnP; contact odometry between images' if self.rgb_enabled else 'native ToF map matching + contact odometry; RGB correction disabled',
            experimental_limits=['ideal synchronized sparse ToF and model intrinsics/extrinsics; not measured real lens calibration',
                'artificial texture, ideal IMU, approximate motors; no real deployment validation',
                'online local RGB keyframe map without global bundle adjustment'])
        (out/'navigation.json').write_text(json.dumps(report,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--case',choices=['turn_translation','restrained5','false_odom5','pc_faults'],required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--seconds',type=float);p.add_argument('--without-rgb',action='store_true')
    p.add_argument('--render',action='store_true');p.add_argument('--depth-noise',type=float,default=0.)
    p.add_argument('--head-camera',action='store_true');p.add_argument('--arrival-radius',type=float,default=.08)
    p.add_argument('--frontend',choices=['baseline','adaptive-v1','recovering-v1'],default='baseline');a=p.parse_args()
    if a.out.exists():p.error('output directory already exists; choose a new run directory')
    f=MetricSimulation(a.out,a.case,not a.without_rgb,a.depth_noise,a.head_camera,a.arrival_radius,a.frontend)
    try:run(a.out,motor='native_m6',seconds=a.seconds or CASES[a.case][1],physics_hz=1000,feedback=f,walk_start=5.,record=False)
    finally:
        if a.out.exists():f.close(a.out)
    if a.render:render(a.out,a.case)
