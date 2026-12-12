"""Policy-driven physics plus rendered camera/PC fault injection, offline only.

Truth is used for the camera renderer, physical fixture and scoring, never as
localization feedback. Transport delays use simulation time; separate HTTP
tests exercise actual socket loss/restart and bounded producer/consumer work.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import threading

from video_official_navigation import RecordedSimulation, CASES, render, run, mujoco, np, ROOT
from localization_confidence import MotionConfidence
sys.path.insert(0,str(ROOT/'tools/duck_mapping'))
from pc_vision import VisionClient, serve, result_is_fresh
import cv2

CASES.update({
    'turn_translation': ([[.35,.05],[.22,.3],[0.,0.]],100,True,'轉向伴隨位移：三點往返'),
    'restrained5': ([[.65,0.],[0.,0.]],80,True,'身體受阻 5 秒：腳部仍能動'),
    'false_odom5': ([[.65,0.],[0.,0.]],35,True,'受阻 5 秒＋里程計假前進'),
    'pc_faults': ([[.6,0.],[.6,.35],[0.,0.]],110,True,'影像延遲 2 秒與 PC 斷線 6 秒'),
})

class FaultSimulation(RecordedSimulation):
    def __init__(self,out,case):
        super().__init__(out,case)
        self.confidence=MotionConfidence();self.camera=None;self.next_image=5.
        self.pending_images=deque();self.rgb_log=[];self.fixture=None
        self.server=serve(port=0,token='offline-sim')
        self.server_thread=threading.Thread(target=self.server.serve_forever,daemon=True)
        self.server_thread.start()
        self.client=VisionClient(f'http://127.0.0.1:{self.server.server_address[1]}','offline-sim')
        self.motion=None;self.physical_fixture=[]

    def configure_spec(self,spec):
        super().configure_spec(spec)
        # Rendered, fixed random surface texture, not a pose lookup image.
        texture=np.full((512,512,3),210,np.uint8);rng=np.random.default_rng(918)
        for x,y,r in rng.integers([0,0,2],[512,512,9],(900,3)):
            cv2.circle(texture,(int(x),int(y)),int(r),(int(r*16),)*3,-1)
        path=(self.out/'scene-texture.png').resolve();cv2.imwrite(str(path),texture)
        spec.add_texture(name='fault-texture',type=mujoco.mjtTexture.mjTEXTURE_2D,file=str(path))
        material=spec.add_material(name='fault-material');material.textures[1]='fault-texture'
        material.texrepeat=[4,4]
        for geom in spec.geoms:
            if geom.type==mujoco.mjtGeom.mjGEOM_PLANE or geom.name in ('north','south','east','west'):
                geom.material='fault-material'
        trunk=next(b for b in spec.bodies if b.name=='trunk_base')
        trunk.add_camera(name='fault-rgb',pos=[.06,0,.08],
                         xyaxes=[0,-1,0,.342,0,.940],fovy=65.)

    def step(self,model,data,step):
        t=float(data.time)
        # A repeatable kinematic restraint, not a simulated obstacle sensor.
        # Base XY is fixed; leg joints and body height/attitude remain dynamic.
        if self.case in ('restrained5','false_odom5') and 8<=t<13:
            n=7 if self.case=='false_odom5' else 2
            if self.fixture is None:self.fixture=data.qpos[:n].copy()
            data.qpos[:n]=self.fixture;data.qvel[:6 if n==7 else 2]=0.
            mujoco.mj_forward(model,data)
        if self.case=='turn_translation' and 5<t and abs(self.command[2])>.5 and self.command[0]==0:
            # 3 cm/s lateral drift imposed during pivot, seen by rendered sensors.
            r=data.xmat[model.body('trunk_base').id].reshape(3,3)
            data.qpos[:2]+=r[:2,1]*.03*model.opt.timestep
            mujoco.mj_forward(model,data)
        super().step(model,data,step)
        if step%40==0 and self.video_metadata:
            self.video_metadata[-1]['fault']=self.fault_label(t)
        if step%20==0:
            self.physical_fixture.append(dict(t=t,restrained=self.case in ('restrained5','false_odom5') and 8<=t<13,
                qpos=data.qpos.tolist(),command=list(self.command)))

    def fault_label(self,t):
        if self.case=='false_odom5':return '8–13 s 身體固定；注入里程計 +6 cm/s'
        if self.case=='turn_translation':return '轉向時額外側移 3 cm/s'
        if self.case=='restrained5':return '8–13 s 固定身體 XY，腳部可動' if t<13 else '限制已解除；等待定位證據'
        if 8<=t<12:return '傳輸延遲 2 s；過期結果拒收'
        if 16<=t<22:return 'PC 連線中斷；板端 ToF 繼續'
        return '正常影像 / PC 連線'

    def sensor_fault(self,t):
        if self.case=='false_odom5':return dict(odom_bias=[.06*min(5.,max(0.,t-8.)),0.,0.])
        return {}

    def localization_check(self,model,data,sensor,t,odom):
        if self.camera is None:
            model.vis.global_.offheight=max(640,model.vis.global_.offheight)
            self.camera=mujoco.Renderer(model,height=640,width=360)
        if t>=self.next_image:
            self.next_image=t+.5
            self.camera.update_scene(data,camera='fault-rgb')
            upright=self.camera.render().copy()
            raw=cv2.imencode('.jpg',cv2.rotate(cv2.cvtColor(upright,cv2.COLOR_RGB2BGR),cv2.ROTATE_90_COUNTERCLOCKWISE))[1].tobytes()
            if not (self.case=='pc_faults' and 16<=t<22):
                result=self.client.process(raw,[],dict(t_ns=round(t*1e9),boot_id='simulation',odom=odom,head=[0.]*4))
                delay=2. if self.case=='pc_faults' and 8<=t<12 else .06
                self.pending_images.append((t+delay,result))
            else:self.rgb_log.append(dict(t=t,outcome='pc_disconnected'))
            if int(t*10)%20==0:(self.out/f'camera-{t:.1f}.jpg').write_bytes(raw)
        ready=[x for x in self.pending_images if x[0]<=t]
        self.pending_images=deque(x for x in self.pending_images if x[0]>t)
        for _,result in ready:
            age=t-result['t_ns']/1e9
            fresh=result_is_fresh(result,result['t_ns'],round(t*1e9))
            if fresh:self.motion=result['motion']
            self.rgb_log.append(dict(t=t,age_s=age,outcome='accepted' if fresh else 'stale_rejected',**result))
        return self.confidence.update(self.motion,round(t*1e9),sensor.get('tracking'))

    def close(self,out):
        if self.camera:self.camera.close()
        self.server.shutdown();self.server.server_close();self.server_thread.join()
        super().close(out)
        (out/'rgb-pipeline.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.rgb_log))
        (out/'fixture.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in self.physical_fixture))
        report=json.loads((out/'navigation.json').read_text())
        yaw=np.unwrap([r['yaw'] for r in self.rows]);pivot=0.;longest=0.;sweep=0.;max_sweep=0.
        for i,r in enumerate(self.rows):
            if r['control']['state']=='turning':
                pivot+=.02
                if i:sweep+=abs(yaw[i]-yaw[i-1])
            else:pivot=0.;sweep=0.
            longest=max(longest,pivot);max_sweep=max(max_sweep,sweep)
        report.update(max_continuous_pivot_s=longest,max_continuous_pivot_deg=math.degrees(max_sweep),
            stale_images_rejected=sum(x['outcome']=='stale_rejected' for x in self.rgb_log),
            motion_conflict_samples=sum(r.get('confidence',{}).get('state')=='motion_conflict' for r in self.rows),
            rgb_camera='rendered trunk rigid camera; raw CCW90, PC CW90; artificial textured room',
            motor_model='native_m6 approximation; not newly measured hardware',
            pc_transport='real local HTTP; injected latency/outage on simulation clock',
            final_confidence=self.confidence.snapshot(round(self.video_metadata[-1]['t']*1e9)))
        (out/'navigation.json').write_text(json.dumps(report,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--case',choices=['turn_translation','restrained5','pc_faults','false_odom5'],required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--render-only',action='store_true');p.add_argument('--seconds',type=float)
    a=p.parse_args()
    if not a.render_only:
        f=FaultSimulation(a.out,a.case)
        try:run(a.out,motor='native_m6',seconds=a.seconds or CASES[a.case][1],physics_hz=1000,feedback=f,walk_start=5.,record=False)
        finally:
            if a.out.exists():f.close(a.out)
    render(a.out,a.case)
