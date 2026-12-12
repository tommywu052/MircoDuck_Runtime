"""Exploration-first sequencing of existing Pollen states, never motor commands."""
import random


class Choreography:
    EXPRESSIONS=(('LookAround',2.5),('Stretch',5.5),('Ruffle',2.5),
                 ('Dance',4.),('Sneeze',2.))
    MOVING={'Wander','TurnInPlace','Zoomies'}

    def __init__(self,seed):
        self.rng=random.Random(seed)
        self.elapsed=0.
        self.stage='greeting'
        self.duration=1.
        self.started=False
        self.rest=0.
        self.bag=[]
        self.native_next=22.
        self.native_group=0
        self.pending_native=()

    def resume_exploring(self):
        # Finite skills and recovery do not consume the exploration interval.
        self.stage='explore';self.elapsed=0.;self.rest=0.;self.started=False
        self.duration=self.rng.uniform(12.,18.)

    def step(self,dt,state):
        self.elapsed+=dt
        if not self.started:
            self.started=True
            return 'LookAround' if self.stage=='greeting' else 'Wander'
        if self.elapsed>=self.duration:
            if self.stage=='explore':
                if not self.bag:
                    self.bag=list(self.EXPRESSIONS);self.rng.shuffle(self.bag)
                name,self.duration=self.bag.pop()
                self.stage='expression';self.elapsed=0.;self.rest=0.
                return name
            self.resume_exploring();self.started=True
            return 'Wander'
        if self.stage=='explore':
            # Let official goal completion, obstacle turns and brief surveys run.
            # Bound idle choices so an unlucky seed cannot spend the show cooing.
            self.rest=0. if state in self.MOVING else self.rest+dt
            if self.rest>=2.5:
                self.rest=0.
                return 'Wander'
        return None

    def native_due(self,elapsed,completed):
        if elapsed<self.native_next:return ()
        groups=(('roll',),('sit','stand'))
        for _ in groups:
            names=groups[self.native_group];self.native_group=(self.native_group+1)%len(groups)
            if not set(names).issubset(completed):
                self.pending_native=names
                return names
        return ()

    def native_finished(self,elapsed):
        # Move to another viewpoint before retrying a blocked skill. A sit/rise
        # pair stays atomic; roll and sitting no longer monopolize one long stop.
        self.native_next=elapsed+22.
        self.resume_exploring()
