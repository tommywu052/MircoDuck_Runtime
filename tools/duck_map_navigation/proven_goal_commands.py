"""Goal request shared by frozen-walker training; residual braking remains intact."""
import torch

def goal_velocity(offset, speed, reached, minimum_forward_speed=.15):
    distance=offset.norm(dim=-1)
    bearing=torch.atan2(offset[:,1],offset[:,0])
    approach=torch.maximum((distance/.5).clamp_max(1.),minimum_forward_speed/speed)
    forward=speed*bearing.cos().clamp_min(0.)*approach
    command=torch.stack([forward,torch.zeros_like(forward),(1.5*bearing).clamp(-.75,.75)],dim=-1)
    return torch.where(reached[:,None],0.,command)
