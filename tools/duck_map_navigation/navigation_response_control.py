"""Deployable command conditioning: goal offset, commanded twist and gyro only."""
import torch


def approach_velocity(offset, speed, reached, tolerance=.2):
    distance=offset.norm(dim=-1)
    bearing=torch.atan2(offset[:,1],offset[:,0])
    # Preserve the cruise request, then approach on a bounded ramp. Never enlarge
    # the official arrival radius or pretend capture before entering it.
    fraction=((distance-tolerance)/.3).clamp(0.,1.)
    forward=speed*(.5+.5*fraction)*bearing.cos().clamp_min(0.)
    command=torch.stack((forward,torch.zeros_like(forward),(1.5*bearing).clamp(-.75,.75)),-1)
    return torch.where(reached[:,None],torch.zeros_like(command),command)


def native_response_target(delivered, gyro_yaw, gain, cap, feedback_gain=.0, no_lateral=False):
    target=delivered*gain
    if no_lateral:
        target=target.clone();target[:,1]=0.
    target[:,2]+=feedback_gain*(delivered[:,2]-gyro_yaw)
    target=target.clamp(-cap,cap)
    # The controller must never turn a zero safety/braking command into motion.
    return torch.where((delivered.abs().sum(-1)==0)[:,None],0.,target)
