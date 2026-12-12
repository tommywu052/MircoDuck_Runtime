"""Measured forward / turn / counter-turn / straighten / stop transitions."""
import types
import torch
from navigation_response_probe import ResponseProbe


class TransitionProbe(ResponseProbe):
    def __init__(self,env,commands=None):
        if commands is not None:raise ValueError('Transition probe owns its command schedule')
        templates=[[v,0.,sign*.375] for v in [0.,.075,.10,.15] for sign in [-1.,1.]]
        super().__init__(env,templates)
        self.templates=self.commands.clone();owner=self
        def update(term):
            term.vel_command_b.copy_(owner.commands);term.destination_reached[:]=False
        env.command_manager.get_term('base_velocity')._update_command=types.MethodType(update,env.command_manager.get_term('base_velocity'))
        self.before(0.)

    def before(self,t):
        self.t=t;self.commands.zero_()
        if 2.<=t<14.:self.commands[:,0]=self.templates[:,0]
        if 5.<=t<8.:self.commands[:,2]=self.templates[:,2]
        if 8.<=t<11.:self.commands[:,2]=-self.templates[:,2]
        self.env.command_manager.get_term('base_velocity')._update_command()

    def report(self):
        return dict(commands=self.command_list,replicas=self.replicas,diagnostic_only=True,kind='turn-transitions',
            schedule=[dict(start=0.,end=2.,phase='settle'),dict(start=2.,end=5.,phase='forward'),
                      dict(start=5.,end=8.,phase='turn'),dict(start=8.,end=11.,phase='counter-turn'),
                      dict(start=11.,end=14.,phase='straighten'),dict(start=14.,end=19.,phase='stop')],samples=self.samples)
