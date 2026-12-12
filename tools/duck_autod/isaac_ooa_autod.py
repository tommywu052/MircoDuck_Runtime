"""Connect OOA's cruise capability to the existing simulated FullAutod executor.

Same sensor adapter / upstream obstacle core as isaac_loop; no replacement
random-walk implementation, and no scene coordinates enter the executor.
"""
import sys
from collections import deque
from pathlib import Path
import numpy as np


class Cruise:
    def __init__(self,root,out,world,seconds=120):
        sys.path.insert(0,str(root/'tools/duck_map_navigation'))
        from official_navigation import OfficialCore,assessment,adapt_frame
        from sim_full_service import SimFullService
        from sim_tof import environment_ray
        from omni.physx import get_physx_scene_query_interface
        out.mkdir(parents=True,exist_ok=True)
        build=Path('D:/CodexArtifacts/open_microduck/official-navigation-build/release')
        self.sensors=OfficialCore([str(build/'sim-sensors.exe'),'2.1','room'],timeout=30)
        self.obstacles=OfficialCore([str(build/'duck-official-core.exe')],timeout=30)
        self.service=SimFullService(out,seconds,7)
        self.assessment=assessment;self.adapt_frame=adapt_frame;self.ray=environment_ray
        self.query=get_physx_scene_query_interface();self.frames=deque();self.last_frame=-1.
        self.initialized=False;self.samples=[];self.warm_started=None

    def update(self,t,p,q,r,joints,gravity,tilt,command):
        q15=np.insert(joints,9,0.).tolist()
        if self.warm_started is None:self.warm_started=t
        initialize=not self.initialized and t-self.warm_started>=2.
        frame=self.frames.popleft() if self.frames and self.frames[0]['delivery_ns']<=round(t*1e9) else None
        sensor=self.sensors.request(dict(joints=q15,quat=q.tolist(),t_ns=round(t*1e9),frame=frame,
            commanded=any(self.service.move),initialize=initialize))
        self.initialized|=initialize
        if t-self.last_frame>=1/15:
            origin=p+r@np.array(sensor['sensor_position']);dist=[];statuses=[]
            for direction,beam in zip(sensor['directions'],sensor['sensor_beams']):
                d=r@np.array(direction)
                distance,status,_=self.ray(self.query,tuple(map(float,origin)),tuple(map(float,d)))
                dist.append(round(distance*beam[0]*1000) if distance is not None else 0);statuses.append(status)
            raw=dict(t_ns=round(t*1e9),delivery_ns=round((t+.06)*1e9),seq=round(t*300),rows=8,cols=8,
                     distance_mm=dist,status=statuses)
            self.frames.append(self.adapt_frame(raw)[0]);self.last_frame=t
        od=sensor['position'];yaw=sensor['yaw']
        state=dict(t_ns=round(t*1e9),head=q15[5:9],gravity=gravity.tolist(),
                   trunk_height_m=od[2] if od[2]>.02 else None,pose=[od[0],od[1],yaw])
        obstacle=self.assessment(self.obstacles.request(dict(samples=[state],current=state,frame=frame,model_front=True,
            calibration=dict(name='isaac-ideal-axial-v1',pitch_deg=0.,roll_deg=0.,height_offset_m=0.,range_is_axial=True))))
        if not self.initialized:
            return 'stand',[0.,0.,0.],dict(state='sensor_warmup',head=[0.]*4,mouth=0.,body_active=False,body=[0.]*3)
        result=self.service.update(t,[od[0],od[1],yaw],None,obstacle,q15,gravity.tolist(),tilt,float(p[2]))
        if len(self.samples)%5==0:self.samples.append(dict(t=t,pose=[*od[:2],yaw],phase=result[2]['state']))
        else:self.samples.append(dict(t=t))
        return result

    def close(self):
        try:self.service.close()
        finally:
            self.sensors.close();self.obstacles.close()
