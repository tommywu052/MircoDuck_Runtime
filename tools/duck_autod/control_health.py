"""Time-window control-rate health, independent of browser polling."""
from collections import deque
import math


class ControlHealth:
    def __init__(self):
        self.samples=deque();self.started=None;self.last=None
        self.blocked=False;self.recovering_since=None;self.mean=None

    def observe(self,hz,now):
        if self.last is not None and now<=self.last:return
        if self.last is not None and now-self.last>.12:
            self.samples.clear();self.started=now
            self.blocked=True;self.recovering_since=None
        self.last=now
        if self.started is None:self.started=now
        if not isinstance(hz,(int,float)) or not math.isfinite(hz) or hz<=0:
            self.blocked=True;self.recovering_since=None;hz=0.
        self.samples.append((now,hz))
        while self.samples and self.samples[0][0]<now-1.:self.samples.popleft()
        self.mean=sum(v for _,v in self.samples)/len(self.samples)
        if now-self.started>=1. and self.mean<40.:
            self.blocked=True
        if self.blocked:
            if hz>=43. and self.mean>=40.:
                if self.recovering_since is None:self.recovering_since=now
                if now-self.recovering_since>=.5:self.blocked=False
            else:self.recovering_since=None

    def snapshot(self,now):
        stale=self.last is None or now-self.last>.12
        state='stale' if stale else 'paused' if self.blocked else 'observing' if self.mean is not None and self.mean<40. else 'ready'
        return dict(state=state,blocked=stale or self.blocked,mean_hz=self.mean,
                    message={'stale':'控制資料中斷，等待恢復','paused':'控制持續偏慢，等待恢復',
                             'observing':'控制短暫波動，觀察中','ready':'控制正常'}[state])
