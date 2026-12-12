"""Bounded integral yaw correction from delivered command and measured gyro only."""
import torch


def integral_yaw_target(feedforward,command,measured_yaw,integral,gain,dt,cap,integral_limit=.5):
    error=command[:,2]-measured_yaw
    proposed=(integral+gain*dt*error).clamp(-integral_limit,integral_limit)
    raw=feedforward[:,2]+proposed
    outward=(raw.abs()>cap[2]) & (raw*error>0)
    updated=torch.where(outward,integral,proposed)
    stopped=command.abs().sum(-1)==0
    updated=torch.where(stopped,0.,updated)
    target=feedforward.clone();target[:,2]=(feedforward[:,2]+updated).clamp(-cap[2],cap[2])
    target=torch.where(stopped[:,None],0.,target)
    return target,updated
