"""Persistent ToF avoidance using the existing walk policy and measured yaw."""
import math


class Avoidance:
    def __init__(self):
        self.active=False
        self.direction=1.
        self.last_seq=None
        self.clear_since=None
        self.clear_frames=0
        self.stalled=False
        self.effort=0.
        self.turned=0.
        self.retry_at=0.
        self.stall_seq=None
        self.retries=0
        self.early=False
        self.early_started=0.
        self.early_rearm_at=0.

    def step(self,t,dt,pose,o,p,busy=False,approaching=False):
        released=False
        gap=p['front_gap_m']
        if busy:
            self.active=False
            return None,dict(active=False),False
        close=gap is not None and gap<=.15
        anticipate=(approaching and gap is not None and gap<=.30 and t>=self.early_rearm_at)
        if not self.active and p['fresh'] and (close or anticipate):
            self.active=True
            self.early=not close;self.early_started=t
            self.direction=1. if o.get('away',1.)>=0 else -1.
            self.last_yaw=pose[2];self.turned=0.;self.progress=0.
            self.effort=0.;self.stalled=False
            self.retries=0
            self.clear_since=None;self.clear_frames=0;self.last_seq=o.get('seq')
        if not self.active:return None,dict(active=False),False
        if close:self.early=False  # Near-obstacle protection always wins.
        delta=math.atan2(math.sin(pose[2]-self.last_yaw),math.cos(pose[2]-self.last_yaw))
        self.turned+=delta*self.direction;self.last_yaw=pose[2]
        if self.turned-self.progress>=.10:
            self.progress=self.turned;self.effort=0.;self.stalled=False
        head=o.get('measured_head')
        # Head commands are offsets from the native policy's standing pose.
        # Measured neck/head pitch therefore need not be zero at neutral.
        # The obstacle model checks actual beam direction and observation age.
        aligned=head is not None and len(head)==4 and all(abs(head[i])<=.15 for i in (2,3))
        # Early steering is a short pivot, not a new minimum-clearance lock.
        early_done=(not self.early or self.turned>=math.radians(30) or
                    t-self.early_started>=2. or gap is None or gap>=.33)
        clear=(early_done and p['fresh'] and p['turn_allowed'] and aligned and
               o.get('age_s') is not None and o['age_s']<=.25 and
               (gap is None or gap>=.18))
        phase='AvoidEarlyTurn' if self.early else 'AvoidTurn'
        if clear:
            phase='AvoidCheck'
            seq=o.get('seq')
            if seq is not None and seq!=self.last_seq:
                self.last_seq=seq;self.clear_frames+=1
                if self.clear_since is None:self.clear_since=t
            if self.clear_since is not None and t-self.clear_since>=.4 and self.clear_frames>=3:
                self.active=False;released=True
                self.early_rearm_at=t+.5
        else:
            self.clear_since=None;self.clear_frames=0;self.last_seq=o.get('seq')
        # Lack of yaw progress is a timed pause, not a latched obstacle verdict.
        # Reconsider only after a new safe observation, never flip every tick.
        if (self.stalled and not clear and t>=self.retry_at and p['turn_allowed']
                and o.get('seq') is not None and o['seq']!=self.stall_seq):
            self.direction=-self.direction
            self.turned=0.;self.progress=0.;self.effort=0.;self.stalled=False
            self.retries+=1
        turn=not clear and p['turn_allowed'] and not self.stalled
        if turn:
            self.effort+=min(dt,.1)
            if self.effort>=2.:
                self.stalled=True;turn=False
                self.retry_at=t+.6;self.stall_seq=o.get('seq')
        if self.stalled and not clear:phase='AvoidRetry'
        if not p['turn_allowed']:phase='AvoidWaitToF'
        return [0.,0.,.65*self.direction if turn else 0.],dict(
            active=self.active,phase=phase,direction=self.direction,
            turned_rad=self.turned,stalled=self.stalled,clear_frames=self.clear_frames,
            retries=self.retries,early=self.early),released
