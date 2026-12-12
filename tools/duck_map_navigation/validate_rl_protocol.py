"""Real ONNX + localhost HTTP timing/recovery, without any robot connection.

Synthetic observations exercise transport only, never prove learned navigation.
"""
import argparse
import json
from pathlib import Path
import threading
import time

import numpy as np
from rl_navigation import OnnxActor
from rl_policy_server import PolicySession, make_server
from rl_transport import PolicyClient, checked_command
from rl_upstream import DEFAULT_POSE


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model-dir',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    args = p.parse_args()
    actor = OnnxActor(args.model_dir/'policy.onnx',args.model_dir/'manifest.json')
    session = PolicySession(actor)
    server = make_server(session,0)
    worker = threading.Thread(target=server.serve_forever,daemon=True)
    worker.start()
    client = PolicyClient(port=server.server_port)
    latencies, phases = [], []
    try:
        client.call(op='start',run='protocol-check',goal=[.7,0.])
        applied = [0.,0.,0.]
        for sequence in range(150):
            t = 10.+sequence*.02
            # One stale ToF interval, then fresh samples, using board time only.
            stale = 50 <= sequence < 60
            state = dict(q=np.insert(DEFAULT_POSE,9,0.).tolist(),dq=[0.]*15,
                         gyro=[0.]*3,grav=[0.,0.,-1.],stamp=t)
            tof = dict(mm=[1000.]*64,status=[5]*64,stamp=t-(1. if stale else .06))
            message = dict(op='step',run='protocol-check',sequence=sequence,applied=applied,
                input=dict(pose=[0.,0.,0.],state=state,tof=tof,now=t,pose_stamp=t))
            start = time.perf_counter()
            result = client.call(**message)
            latencies.append((time.perf_counter()-start)*1000.)
            phases.append(result['phase'])
            applied = checked_command(result['command'])
            if stale:
                assert applied == [0.,0.,0.] and result['phase']=='holding'
            if sequence == 90:
                client.close()  # Actual TCP disconnect, same persistent goal.
        assert phases[-1]=='moving' and session.controller.goal==[float(np.float32(.7)),0.]
        replay_rejected = False
        try:
            client.call(**message)
        except RuntimeError:
            replay_rejected = True
        assert replay_rejected
        # Simulate process state loss while retaining the local server endpoint.
        with session.lock:
            session.controller = None
            session.run = None
        message['sequence'] += 1
        lost_session_rejected = False
        try:
            client.call(**message)
        except RuntimeError:
            lost_session_rejected = True
        assert lost_session_rejected
        report = dict(model_sha256=actor.sha256,passed=True,steps=len(latencies),
            latency_ms=dict(p50=float(np.percentile(latencies,50)),p95=float(np.percentile(latencies,95)),
                            maximum=max(latencies)),
            stale_tof_zero_hold=True,same_goal_after_tcp_reconnect=True,
            replay_rejected=replay_rejected,lost_session_rejected=lost_session_rejected,
            robot_commands_sent=0,deployment_ready=False,
            limitation='Synthetic sensor input; localhost latency does not measure the real network.')
        args.out.parent.mkdir(parents=True,exist_ok=True)
        args.out.write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(json.dumps(report,indent=2))
    finally:
        client.close(); server.shutdown(); server.server_close(); worker.join(2.)


if __name__=='__main__':
    main()
