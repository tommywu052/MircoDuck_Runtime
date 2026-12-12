"""RTX replay of saved PhysX skill states; never generates replacement motion."""
import argparse,json,runpy,sys
from pathlib import Path

p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
source=a.source.resolve();out=a.out.resolve()

def render(ns):
    import numpy as np
    import cv2
    from isaacsim.sensors.camera import Camera
    from isaacsim.core.utils.viewports import set_camera_view
    robot,world,app,ids=ns['robot'],ns['world'],ns['app'],ns['ids']
    records=json.loads((source/'recorded.json').read_text())
    report=json.loads((source/'validation.json').read_text())
    camera=Camera('/World/Review',name='review',resolution=(800,600));camera.initialize();camera.set_clipping_range(.01,30.)
    set_camera_view(eye=np.array([.8,-1.,.6]),target=np.array([0.,0.,.1]),camera_prim_path='/World/Review')
    frames=out/'frames';frames.mkdir()
    for _ in range(12):world.render();app.update()
    for i,saved in enumerate(records):
        rp=np.array(saved['p'])
        robot.set_world_pose(rp,np.array(saved['q']));robot.set_joint_positions(np.array(saved['joints']),joint_indices=ids)
        robot.set_linear_velocity(np.zeros(3));robot.set_angular_velocity(np.zeros(3));robot.set_joint_velocities(np.zeros(14),joint_indices=ids)
        set_camera_view(eye=rp+np.array([.65,-.95,.55]),target=rp+np.array([.03,0.,.02]),camera_prim_path='/World/Review')
        for _ in range(2):world.render();app.update()
        rgba=np.asarray(camera.get_rgba())
        if rgba.shape!=(600,800,4) or i==0 and rgba[:,:,:3].std()<5:raise RuntimeError('Blank RTX frame')
        cv2.imwrite(str(frames/f'{i:05d}.jpg'),cv2.cvtColor(rgba,cv2.COLOR_RGBA2BGR))
        if i%60==0:ns['status']('rtx_render',frame=i,total=len(records))
    (out/'recorded.json').write_text(json.dumps(records));(out/'validation.json').write_text(json.dumps(report,indent=2))
    (out/'render-source.json').write_text(json.dumps(dict(source=str(source),render_only=True,robot_commands_sent=0)))
    ns['status']('complete',frames=len(records),passed=report['pass'])

import isaac_skills
isaac_skills.validate=render
sys.argv=['isaac_validate.py','--out',str(out),'--skills-coverage']
runpy.run_path(str(Path(__file__).with_name('isaac_validate.py')),run_name='__main__')
