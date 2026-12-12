"""Long low-amplitude command diagnostic with recorded controller feedback state."""
import types
import torch
import navigation_response_probe


class SustainedProbe(navigation_response_probe.ResponseProbe):
    def __init__(self,env,commands=None):
        super().__init__(env,commands)
        owner=self
        def update(term):
            term.vel_command_b.copy_(owner.commands if 2.<=owner.t<22. else torch.zeros_like(owner.commands))
            term.destination_reached[:]=False
        term=env.command_manager.get_term('base_velocity')
        term._update_command=types.MethodType(update,term);term._update_command()

    def report(self):
        return dict(commands=self.command_list,replicas=self.replicas,settle_s=2.,drive_s=20.,stop_s=5.,
                    diagnostic_only=True,kind='sustained-low-command',samples=self.samples)


navigation_response_probe.ResponseProbe=SustainedProbe
from evaluate_isaac_navigation import main
if __name__=='__main__':main()
