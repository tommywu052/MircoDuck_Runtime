"""Drive PhysX with the exported Duck1 R8.4 catch controller at 50 Hz."""
import ctypes as C
import hashlib
import numpy as np
import onnxruntime as ort

PTR=C.POINTER(C.c_double)
IPTR=C.POINTER(C.c_int)
INFER=C.CFUNCTYPE(C.c_int,C.c_void_p,PTR,PTR)


class Catch:
    def __init__(self,root,side,joints):
        folder=root/'output/duck1_flamingo_r84_trials_20261201'
        home=[-.00766990,-.07823302,-.45866026,-.00306796,.45405831,.35588354,.34361170,.00153398,.00306796,.00920388,.08283496,.45866026,.00306796,-.45252433]
        self.home=np.asarray(home)
        opts=ort.SessionOptions();opts.intra_op_num_threads=1;opts.inter_op_num_threads=1
        def actor(name,digest):
            path=folder/'models'/(name+'.onnx')
            if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:raise ValueError('R8.4 model mismatch: '+name)
            session=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
            key=session.get_inputs()[0].name
            return lambda x:session.run(None,{key:np.asarray(x,dtype=np.float32)[None]})[0][0]
        self.joy=actor('joy','783951c98a745a80994abad3dc18681916648c7012a51dc0fe34732edc3d48c4')
        flame=actor('settle','262216a818f73fd9b33695dd694c1e360389d3ca959f22f7afe3b61421b9be6a')
        @INFER
        def evaluate(_,x,y):
            try:
                values=flame(np.ctypeslib.as_array(x,shape=(61,)))
                if not np.isfinite(values).all():return 1
                np.ctypeslib.as_array(y,shape=(14,))[:]=values
                return 0
            except Exception:return 1
        self.infer=evaluate
        self.lib=C.CDLL(str(root/'output/duck1-harness/isaac/catch_r84.dll'))
        self.lib.catch_create.argtypes=[C.c_int];self.lib.catch_create.restype=C.c_void_p
        self.lib.catch_step.argtypes=[C.c_void_p,C.c_int,PTR,PTR,PTR,INFER,C.c_void_p,PTR,IPTR]
        self.lib.catch_lower.argtypes=self.lib.catch_destroy.argtypes=[C.c_void_p]
        self.handle=self.lib.catch_create(side)
        if not self.handle:raise RuntimeError('catch initialization failed')
        self.age=0;self.phase='prepare';self.raw=np.zeros(14);self.previous=np.array(joints,dtype='d')
        self.weights=np.full(14,.7);self.weights[5:9]=.5

    def tick(self,joints,dq,gyro,gravity):
        sensor=np.r_[gyro,gravity,joints-self.home,dq,self.raw,np.zeros(13)].astype('d')
        self.raw=self.joy(sensor)
        target=self.weights*(self.home+self.raw)+(1-self.weights)*self.previous
        phases=np.zeros(4,np.int32);out=np.zeros(14)
        code=self.lib.catch_step(self.handle,self.age,sensor.ctypes.data_as(PTR),target.ctypes.data_as(PTR),
            self.previous.ctypes.data_as(PTR),self.infer,None,out.ctypes.data_as(PTR),phases.ctypes.data_as(IPTR))
        if code or not np.isfinite(out).all():raise ValueError('單腳控制器推論失敗')
        self.phase='stand' if self.age>=phases[1] else 'lower' if self.age>=phases[0] else 'prepare' if self.age<27 else 'lift'
        self.age+=1;self.previous=out
        return out

    def lower(self):self.lib.catch_lower(self.handle)

    def close(self):self.lib.catch_destroy(self.handle)
