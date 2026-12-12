"""Run the archived Duck 1 SOMA scheduler and tumble handoff on measured PhysX state."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

def checked(path,digest):
    if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:raise ValueError(f'Policy snapshot mismatch: {path.name}')
    return path

class Soma:
    def __init__(self,root,kind):
        self.kind=kind;self.count=0;self.playing=False;self.done=False
        self.label='stand';self.phase=None;self.peak=0.
        bundle=root/'output/soma_r23_hardware_20261129/release/bundle'
        manifest=checked(bundle/'sha256.json','a668e29beb34498217b2cccbe22e469840569c8343d13d1c26a0452444eb4118')
        for name,digest in json.loads(manifest.read_text()).items():checked(bundle/name,digest)
        exe=checked(Path(os.environ.get('DUCK_SOMA_REPLAY','D:/CodexArtifacts/open_microduck/soma-continuous-build/release/examples/control_replay.exe')),
                    'b0fb837fb82bfdcf2f410ce19e530b825688c0acab6fa9118fb2171333134e65')
        dll=checked(root/'output/soma_refinement_20261128/native/onnxruntime.dll','87da0279ab54add397fd518f7022efe8b9a89fd968669d0adff9f9f242344b6c')
        cfg=json.loads((root/'output/soma_return_control_20261128/replay-config.json').read_text())
        for k in ('walk','stand','sitstand','ground_pick','kick_right','roulade'):
            cfg[k]=str(root/'output/duck1_pick_mouth_repair_20261203/models'/(k+'.onnx'))
        self.tmp=TemporaryDirectory()
        path=Path(self.tmp.name)/'controller.json'
        path.write_text(json.dumps({**cfg,'bundle':str(bundle)}),encoding='utf8')
        self.p=subprocess.Popen([str(exe),str(path)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                text=True,env={**os.environ,'ORT_DYLIB_PATH':str(dll)},creationflags=subprocess.CREATE_NO_WINDOW)
    def step(self,q,qd,gyro,g):
        if self.count>1300:raise ValueError('SOMA did not finish')
        # Initialize the native quiet-stance history from consecutive real samples.
        request=self.kind.removeprefix('soma_') if self.count==65 else None
        item=dict(q=np.insert(q,9,0.).tolist(),qd=np.insert(qd,9,0.).tolist(),gyro=gyro.tolist(),
                  gravity=g.tolist(),dt=.02,request=request)
        self.p.stdin.write(json.dumps(item)+'\n');self.p.stdin.flush()
        result=json.loads(self.p.stdout.readline())
        if result.get('request_error'):raise ValueError(result['request_error'])
        self.label=result['label'];self.phase=(result.get('soma') or {}).get('phase')
        self.playing|=self.label==self.kind and self.phase=='playing'
        self.done=self.playing and self.label=='stand'
        target=np.delete(result['targets'],9)
        if self.count==0:self.initial=np.asarray(q).copy()
        self.peak=max(self.peak,float(np.max(np.abs(q-self.initial))))
        self.count+=1
        return target
    def evidence(self):
        return dict(playing=self.playing,policy=self.kind,policy_ticks=self.count,phase=self.phase,
                    done=self.done,peak_joint_delta_rad=self.peak)
    def close(self):
        if self.p.poll() is None:self.p.terminate()
        self.p.wait(timeout=4);self.p.stdin.close();self.p.stdout.close();self.tmp.cleanup()

class Tumble:
    def __init__(self,root):
        import onnxruntime as ort
        path=checked(root/'output/duck1_tumble_20261202/soft-final/release/tumble.onnx',
            '3d9fb4992edfa2602d0559c71add6a649c7c3a32173b45a2c9e3fa666e40f3fe')
        opt=ort.SessionOptions();opt.inter_op_num_threads=opt.intra_op_num_threads=1
        self.net=ort.InferenceSession(str(path),opt,providers=['CPUExecutionProvider'])
        self.count=self.transfer=0;self.inverted=self.done=False;self.peak=0.
    def step(self,obs,stand,gz):
        # Same inversion threshold and eight-frame blend as duck1_tumble/tumble.rs.
        self.peak=max(self.peak,float(np.degrees(np.arccos(np.clip(-gz,-1,1)))))
        if self.count:
            self.inverted|=gz>.35
            if self.transfer or self.inverted and self.count>=20 and -gz>=.35:self.transfer+=1
        if self.transfer>8 or self.count>=150:
            self.done=True
            return stand
        self.count+=1
        action=self.net.run(None,{self.net.get_inputs()[0].name:obs[None]})[0][0]
        return action+(stand-action)*self.transfer/8.
    def evidence(self):
        return dict(done=self.done,inverted=bool(self.inverted),policy_ticks=self.count,landing_ticks=self.transfer,peak_tilt_deg=self.peak)
    def close(self):pass
