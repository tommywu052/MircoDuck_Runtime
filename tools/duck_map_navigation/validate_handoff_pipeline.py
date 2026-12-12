"""Real models/localhost RPC, synthetic sensor/pose replay; no physical IO."""
import argparse
import json
from pathlib import Path
import threading

import numpy as np
import onnxruntime as ort
from rl_navigation import OnnxActor
from rl_policy_server import PolicySession, make_server
from rl_transport import PolicyClient, sensor_packet
from rl_upstream import DEFAULT_POSE
from runtime_handoff import CandidateHandoff
from native_handoff import navigation_dispatch


def actor(path):
    opts=ort.SessionOptions();opts.intra_op_num_threads=opts.inter_op_num_threads=1
    session=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
    assert session.get_inputs()[0].shape==[1,61]
    assert session.get_outputs()[0].shape==[1,14]
    return lambda obs:session.run(None,{session.get_inputs()[0].name:obs[None]})[0][0]


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--model-dir',type=Path,required=True)
    p.add_argument('--walker',type=Path,required=True)
    p.add_argument('--stand',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    nav=OnnxActor(a.model_dir/'policy.onnx',a.model_dir/'manifest.json')
    session=PolicySession(nav);server=make_server(session,0)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    client=PolicyClient(port=server.server_port)
    handoff=CandidateHandoff(actor(a.walker),actor(a.stand))
    applied=[0.,0.,0.];previous=np.zeros(14,np.float32);trace=[]
    try:
        client.call(op='start',run='handoff-replay',goal=[.5,0.])
        for i in range(350):
            t=10.+i*.02
            raw=dict(joints=np.insert(DEFAULT_POSE,9,0.).tolist(),velocities=[0.]*15,
                     imu=dict(gyro=[0.]*3),safety=dict(gravity=[0.,0.,-1.]))
            frame=dict(t_ns=round((t-(1. if 70<=i<80 else .04))*1e9),
                       distance_mm=[1000.]*64,status=[5]*64)
            state,tof=sensor_packet(raw,t,frame)
            # Scripted pose exercises states, not a claim of simulated travel.
            pose=[.25 if i<40 else .45,0.,0.]
            reply=client.call(op='step',run='handoff-replay',sequence=i,
                applied=applied,interrupted=i==210,
                input=dict(pose=pose,state=state,tof=tof,now=t,pose_stamp=t))
            command=reply['command']
            if i==20:command=[0.,0.,0.]  # downstream obstacle brake, before capture
            method, params = navigation_dispatch(reply, command)
            if reply['phase'] == 'holding':
                assert method == 'robot.stop'
            else:
                assert params['navigation_capture'] is reply['arrival_captured']
            owner=not 115<=i<125
            obs=np.r_[state['gyro'],state['grav'],DEFAULT_POSE-DEFAULT_POSE,
                      np.zeros(14),previous,command,np.zeros(10)].astype(np.float32)
            result=handoff.step(obs,phase=reply['phase'],arrival_captured=reply['arrival_captured'],
                               delivered=command,owner_current=owner)
            if result['action'] is not None:previous=np.asarray(result['action'],np.float32)
            else:previous=np.zeros(14,np.float32)
            applied=command if owner and result['action'] is not None else [0.,0.,0.]
            trace.append(dict(step=i,phase=reply['phase'],captured=reply['arrival_captured'],
                              mode=result['mode'],owner=owner,command=applied))
            if i==110:client.close()  # actual local TCP reconnect, same PC session
        assert trace[20]['mode']=='walk' and trace[20]['command']==[0.,0.,0.]
        assert trace[40]['mode']=='stand'
        assert all(x['mode']=='external_hold' and not x['captured'] for x in trace[70:80])
        assert all(x['mode']=='external_hold' for x in trace[115:125])
        assert trace[209]['phase']=='arrived'
        assert trace[210]['phase']=='holding' and not trace[210]['captured']
        assert trace[226]['phase']=='settling'
        assert trace[-1]['phase']=='arrived' and trace[-1]['mode']=='stand'
        missing=[]
        for field in ['velocities','gyro']:
            bad=json.loads(json.dumps(raw))
            if field=='gyro':bad['imu'].pop('gyro')
            else:bad.pop(field)
            try:sensor_packet(bad,t,frame)
            except ValueError:missing.append(field)
        assert missing==['velocities','gyro']
        report=dict(passed=True,steps=len(trace),navigation_sha256=nav.sha256,
                    synthetic_pose_and_sensors=True,actual_onnx_models=True,
                    robot_connections=0,motor_commands_sent=0,deployment_ready=False,
                    missing_live_fields_rejected=missing,
                    before_capture_zero_uses_walk=True,after_capture_zero_uses_stand=True,
                    stale_data_releases_candidate_output=True,manual_takeover_releases_output=True,
                    same_goal_after_local_tcp_reconnect=True,
                    lost_terminal_reply_rechecks_settling=True,
                    limitation='Contract replay only, not physics, navigation accuracy, or installed native runtime behavior.',
                    trace=trace)
        a.out.write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(json.dumps({k:v for k,v in report.items() if k!='trace'}))
    finally:
        client.close();server.shutdown();server.server_close();thread.join(2.)


if __name__=='__main__':main()
