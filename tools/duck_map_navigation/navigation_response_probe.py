"""Open-layout diagnostic; never a navigation success benchmark."""
import types
import torch
from isaaclab.utils import math as math_utils

COMMANDS = [(.075,0,0),(.15,0,0),(0,0,.375),(0,0,-.375),
            (0,0,.75),(0,0,-.75),(.15,0,.375),(.15,0,-.375),
            (.15,0,.75),(.15,0,-.75),(.15,.05,0),(.15,-.05,0)]


class ResponseProbe:
    def __init__(self, env, commands=None):
        self.env=env; self.samples=[]; self.t=0.
        self.command_list=COMMANDS if commands is None else commands
        values=torch.as_tensor(self.command_list,device=env.device,dtype=torch.float32)
        if values.ndim!=2 or values.shape[1]!=3 or not len(values) or not torch.isfinite(values).all():
            raise ValueError('Response commands must be a nonempty finite N x 3 array')
        if env.num_envs % len(values):
            raise ValueError('Response probe environment count must be a multiple of command count')
        self.replicas=env.num_envs//len(values)
        self.commands=values.repeat_interleave(self.replicas,dim=0)
        command=env.command_manager.get_term('base_velocity')
        owner=self
        def update(term):
            term.vel_command_b.copy_(owner.commands if 2. <= owner.t < 10. else torch.zeros_like(owner.commands))
            term.destination_reached[:]=False
        command._update_command=types.MethodType(update,command)
        command._update_command()

    def before(self,t):
        self.t=t
        self.env.command_manager.get_term('base_velocity')._update_command()

    def after(self,t,done):
        if round(t/self.env.step_dt)%5: return
        robot=self.env.scene['robot']; action=self.env.action_manager.get_term('joint_pos')
        sample=dict(t=t,position=robot.data.root_link_pos_w.torch.cpu().tolist(),
            quaternion=robot.data.root_link_quat_w.torch.cpu().tolist(),
            twist=torch.cat((robot.data.root_lin_vel_b.torch[:,:2],robot.data.root_ang_vel_b.torch[:,2:3]),-1).cpu().tolist(),
            requested=self.env.command_manager.get_command('base_velocity').cpu().tolist(),
            applied=action.velocity_commands.cpu().tolist(),
            native=getattr(action,'native_filtered',action.velocity_commands).cpu().tolist(),
            episode_steps=self.env.episode_length_buf.cpu().tolist(),reset=done.cpu().tolist())
        planar=math_utils.quat_apply_inverse(math_utils.yaw_quat(robot.data.root_link_quat_w.torch),
                                             robot.data.root_link_lin_vel_w.torch)
        sample['planar_twist']=torch.cat((planar[:,:2],robot.data.root_link_ang_vel_w.torch[:,2:3]),-1).cpu().tolist()
        for name in ['gyro_yaw','yaw_integral','planar_yaw']:
            if hasattr(action,name):sample[name]=getattr(action,name).cpu().tolist()
        sample['actor_imu']=self.env.obs_buf['policy'][:,:6].cpu().tolist()
        self.samples.append(sample)

    def report(self):
        return dict(commands=self.command_list,replicas=self.replicas,settle_s=2.,drive_s=8.,stop_s=5.,
                    diagnostic_only=True,samples=self.samples)
