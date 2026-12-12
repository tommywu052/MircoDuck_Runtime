"""Render recorded PhysX poses in their original furniture scene, without stepping physics."""
import argparse
import json
import runpy
import sys
from pathlib import Path

p=argparse.ArgumentParser()
p.add_argument('--source',type=Path,required=True)
p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
source=a.source.resolve();out=a.out.resolve()

def render(ns):
    import numpy as np
    import cv2
    from isaacsim.core.api.objects import VisualCuboid
    from isaacsim.sensors.camera import Camera
    from isaacsim.core.utils.viewports import set_camera_view
    world,robot,app,ids=(ns[k] for k in ('world','robot','app','ids'))
    records=json.loads((source/'recorded.json').read_text())
    report=json.loads((source/'validation.json').read_text())
    scene=json.loads((source/'scene.json').read_text())
    def box(name,pos,size,color):
        world.scene.add(VisualCuboid('/World/'+name,name=name,position=np.array(pos),
                                    scale=np.array(size),size=1.,color=np.array(color)))
    for i,(name,pos,size) in enumerate(scene['objects']):
        if name in ('South','East'):continue # Same cutaway view as the original renderer.
        color=[.38,.22,.12] if name=='Cabinet' else [.65,.71,.72]
        box('Scene'+str(i),pos,size,color)
    if any(name=='Leg' for name,_,_ in scene['objects']):
        box('TableTop',[-.70,.80,.43],[.65,.55,.06],[.64,.44,.24])
    for k in range(-5,6):
        box('StripeX'+str(k+5),[k*.35,0,.001],[.006,4.15,.001],[.45,.48,.49])
        box('StripeY'+str(k+5),[0,k*.35,.001],[4.15,.006,.001],[.45,.48,.49])
    camera=Camera('/World/Review',name='review',resolution=(800,600))
    camera.initialize();camera.set_clipping_range(.01,30.)
    frames=out/'frames';frames.mkdir()
    for _ in range(12):world.render();app.update()
    for i,saved in enumerate(records):
        rp=np.array(saved['p'])
        robot.set_world_pose(rp,np.array(saved['q']))
        robot.set_joint_positions(np.array(saved['joints']),joint_indices=ids)
        robot.set_linear_velocity(np.zeros(3));robot.set_angular_velocity(np.zeros(3))
        robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
        set_camera_view(eye=rp+np.array([.85,-1.05,.65]),target=rp+np.array([.06,0,.04]),camera_prim_path='/World/Review')
        for _ in range(2):world.render();app.update()
        rgba=np.asarray(camera.get_rgba())
        if rgba.shape!=(600,800,4) or i==0 and rgba[:,:,:3].std()<5:raise RuntimeError('Blank RTX frame')
        cv2.imwrite(str(frames/f'{i:05d}.jpg'),cv2.cvtColor(rgba,cv2.COLOR_RGBA2BGR))
        if i%60==0:ns['status']('rtx_render',frame=i,total=len(records))
    for name in ('recorded.json','validation.json','scene.json','run-source-hashes.json'):
        (out/name).write_bytes((source/name).read_bytes())
    (out/'render-source.json').write_text(json.dumps(dict(source=str(source),render_only=True,robot_commands_sent=0)))
    ns['status']('complete',frames=len(records),passed=report['pass'])

import isaac_loop
isaac_loop.validate=render
sys.argv=['isaac_validate.py','--out',str(out),'--full-autod']
if json.loads((source/'validation.json').read_text()).get('complete_showcase'):
    sys.argv.append('--complete-showcase')
runpy.run_path(str(Path(__file__).with_name('isaac_validate.py')),run_name='__main__')
