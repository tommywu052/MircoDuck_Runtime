"""Continuous board-camera acquisition during a gamepad head sweep."""
import asyncio
import bisect
from contextlib import aclosing
import math
import time
from pathlib import Path

from .mjpeg import camera_frames


def exposure_pose(samples, stamp):
    times=[n for n,_ in samples]
    index=bisect.bisect_right(times,stamp)
    if index==0 or index==len(times):return None
    (before,a),(after,b)=samples[index-1:index+1]
    if not 0<after-before<=350_000_000:return None
    for state in (a,b):
        if state['policy']!='stand' or state['safety'].get('fallen') is not False or state['safety'].get('limp') is not False:
            return None
        if any(abs(v)>.025 for v in state['move']['applied']):return None
    weight=(stamp-before)/(after-before)
    def blend(x,y):return x+(y-x)*weight
    body=a['odom']['yaw']+math.remainder(b['odom']['yaw']-a['odom']['yaw'],2*math.pi)*weight
    head=blend(a['joints'][7],b['joints'][7])
    if not math.isfinite(body+head):return None
    c,s=math.cos(head),math.sin(head)
    return dict(rotation=[[c,-s,0],[s,c,0],[0,0,1]],stick_x=-blend(a['head'][2],b['head'][2])/2.5,
                pose_bracket_ms=[round((stamp-before)/1e6,2),round((after-stamp)/1e6,2)],
                pose_clock='robot_sample' if a.get('t_ns') and b.get('t_ns') else 'board_receive',
                capture_pose=dict(t=blend(a['t'],b['t']),x=blend(a['odom']['position'][0],b['odom']['position'][0]),
                                  y=blend(a['odom']['position'][1],b['odom']['position'][1]),yaw=math.degrees(body),down=False))


async def field_sweep(duck,folder,step,number,waypoints,*,observation=False):
    center=duck.observation_head if observation else duck.head
    frames=[]
    ready=asyncio.Event()
    interruptions=0
    def disconnected():
        nonlocal interruptions
        interruptions+=1
        ready.clear()
    async def collect():
        async with aclosing(camera_frames(duck, disconnected)) as stream:
            async for data,h in stream:
                seq=int(h['X-Sequence'])
                stamp=int(h.get('X-sensor-timestamp-ns',0)) if h.get('X-monotonic')=='1' else 0
                clock='sensor_monotonic' if stamp else 'board_dequeue'
                stamp=stamp or int(h.get('X-dequeue-monotonic-ns',0))
                if not stamp:raise ValueError('環視缺少板端時間戳')
                if frames and stamp<=frames[-1][1]:continue
                frames.append((seq,stamp,clock,data))
                ready.set()
    camera=asyncio.create_task(collect())
    async def move():
        await asyncio.wait_for(ready.wait(),30)
        previous=0.
        for goal in waypoints:
            if goal==previous:
                # Keep streaming long enough for several stationary camera exposures.
                await asyncio.sleep(.85)
                continue
            count=max(1,math.ceil(abs(goal-previous)/.10))
            for i in range(1,count+1):
                await asyncio.wait_for(ready.wait(),30)
                state=duck.state()
                if state['policy']!='stand' or not duck.quiet(state):raise ValueError('擺頭需原地站穩')
                value=previous+(goal-previous)*i/count
                duck.head_owned=True
                await duck.rpc('nooa.head_stick',{'x':value})
                await asyncio.sleep(.12)
            if goal:await asyncio.sleep(.28)
            previous=goal
        await center(0.)
        await asyncio.sleep(.32)
        await asyncio.wait_for(ready.wait(),30)
    motion=asyncio.create_task(move())
    started=time.monotonic()
    interrupted=None
    try:
        done,_=await asyncio.wait((motion,camera),return_when=asyncio.FIRST_COMPLETED)
        if camera in done:camera.result()
        await motion
    except (ConnectionError, ValueError, TimeoutError) as exc:
        interrupted=exc
    finally:
        for task in (motion,camera):task.cancel()
        await asyncio.gather(motion,camera,return_exceptions=True)
        if duck.head_owned:await center(0.)
    samples=list(duck.survey_poses)
    def save():
        shots=[];index=[]
        for seq,stamp,clock,data in frames:
            path=Path(folder)/f'sweep-{step}-{number}-{seq}-{stamp}.jpg'
            path.write_bytes(data)
            match=exposure_pose(samples,stamp)
            row=dict(frame_id=seq,image_path=str(path.resolve()),camera_ns=stamp,clock=clock)
            index.append(dict(row,paired=bool(match)))
            if match:
                pose=match.pop('capture_pose')
                shots.append(dict(receipt=dict(row,**match),pose=pose))
        return shots,index
    shots,index=await asyncio.to_thread(save)
    if interrupted:
        if isinstance(interrupted, ValueError):raise interrupted
        raise ConnectionError(f'環視取像未完成，已保存 {len(index)} 張完整影格；{interrupted}') from interrupted
    return shots,dict(frames=index,stream_interruptions=interruptions,duration_s=round(time.monotonic()-started,3))
