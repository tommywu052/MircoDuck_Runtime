"""Cheap standby activity gate; retain onset audio for the wake model."""
from collections import deque


class StandbyWakeGate:
    def __init__(self):self.reset()

    def reset(self):
        self.levels=deque(maxlen=32)
        self.preroll=deque(maxlen=3)
        self.active=False
        self.remaining=0.
        self.frames=0
        self.reset_required=False
        self.floor=0.

    def feed(self,pcm,level):
        self.frames+=1
        self.levels.append(max(0.,float(level)))
        ordered=sorted(self.levels)
        self.floor=ordered[len(ordered)//5]
        audible=level>=max(12.,self.floor*1.5)
        seconds=len(pcm)/48000
        if audible or self.frames<=4:self.remaining=1.8
        else:self.remaining=max(0.,self.remaining-seconds)
        if self.remaining>0:
            if not self.active:
                self.active=True
                self.preroll.append(pcm)
                value=b''.join(self.preroll);self.preroll.clear()
                return value
            return pcm
        if self.active:
            self.active=False
            self.reset_required=True
        self.preroll.append(pcm)
        return None
