"""Bounded velocity-to-native-command interpolation; no simulator state input."""
import hashlib
import json
from pathlib import Path
import torch


def preserve_residual(nominal,delivered,mapper,gain,cap,preserve_forward_stop=False):
    """Calibrate goal tracking while preserving the learned residual's scale."""
    target=(mapper(nominal)+(delivered-nominal)*gain).clamp(-cap,cap)
    target[:,0].clamp_(min=0.)
    if preserve_forward_stop:
        target[:,0]=torch.where(delivered[:,0]<=0.,0.,target[:,0])
    stop=(nominal.abs().sum(-1)==0) | (delivered.abs().sum(-1)==0)
    return torch.where(stop[:,None],0.,target)


class CalibratedNativeCommand:
    def __init__(self, path, device):
        path=Path(path);raw=path.read_bytes();data=json.loads(raw)
        self.sha256=hashlib.sha256(raw).hexdigest()
        self.forward=torch.tensor(data['desired_forward'],device=device,dtype=torch.float32)
        self.yaw=torch.tensor(data['desired_yaw'],device=device,dtype=torch.float32)
        self.table=torch.tensor(data['native_table'],device=device,dtype=torch.float32)
        self.cap=torch.tensor(data['native_cap'],device=device,dtype=torch.float32)
        if self.table.shape!=(len(self.forward),len(self.yaw),2) or not torch.isfinite(self.table).all():
            raise ValueError('Invalid native response map')
        if not ((self.forward[1:]>self.forward[:-1]).all() and (self.yaw[1:]>self.yaw[:-1]).all()):
            raise ValueError('Response-map axes must be strictly increasing')

    def __call__(self, command, yaw_only=False):
        vx=command[:,0].clamp(self.forward[0],self.forward[-1]).contiguous()
        wz=command[:,2].clamp(self.yaw[0],self.yaw[-1]).contiguous()
        i=(torch.searchsorted(self.forward,vx,right=True)-1).clamp(0,len(self.forward)-2)
        j=(torch.searchsorted(self.yaw,wz,right=True)-1).clamp(0,len(self.yaw)-2)
        a=((vx-self.forward[i])/(self.forward[i+1]-self.forward[i]))[:,None]
        b=((wz-self.yaw[j])/(self.yaw[j+1]-self.yaw[j]))[:,None]
        native=(1-a)*((1-b)*self.table[i,j]+b*self.table[i,j+1])+a*((1-b)*self.table[i+1,j]+b*self.table[i+1,j+1])
        out=torch.stack((2*vx if yaw_only else native[:,0],command[:,1],native[:,1]),-1)
        out=out.clamp(-self.cap,self.cap)
        # Every explicit stop, including stale-sensor braking, remains exactly zero.
        return torch.where((command.abs().sum(-1)==0)[:,None],0.,out)
