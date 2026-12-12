"""Observe real native-skill odometry without applying walking-speed outlier bounds."""
import leg_navigation
import time
from native_actions import runtime_recovering
from control_health import ControlHealth

class DisplayDriver(leg_navigation.Manager):
    # Body yaw from stepping/rebalancing is not the requested walking yaw rate.
    # Duck 2 captured 16 degrees in 60 ms while upright (4.65 rad/s). The
    # navigation bound rejected this and reopened telemetry, ending the show.
    # Keep real yaw with a display-specific 6 rad/s bound + existing .04 rad
    # jitter allowance. Position, source gaps, clock resets and leases retain
    # their checks; the separate navigation service keeps its 2.5 rad/s bound.
    telemetry_heading_rate=6.
    def __init__(self,*args,**kwargs):
        self.native_actions_active=False
        self.native_settle_until=0.
        self.control_health=ControlHealth()
        super().__init__(*args,**kwargs)

    def observe_control_health(self,raw,now):
        with self.lock:self.control_health.observe(raw.get('loop',{}).get('hz'),now)

    def rate_status(self):
        with self.lock:return self.control_health.snapshot(time.monotonic())

    def rate_blocker(self):
        health=self.rate_status()
        return health['message'] if health['blocked'] else ''

    def finish_native_motion(self):
        # The daemon can report stand before the landing/odometry has settled.
        # Keep real measurements, but do not apply walking velocity bounds to
        # this short native-skill tail. Timestamp/freshness checks still apply.
        with self.lock:
            self.native_settle_until=time.monotonic()+2.
            self.native_actions_active=False

    def native_motion_expected(self,raw):
        return (self.native_actions_active or time.monotonic()<self.native_settle_until
                or runtime_recovering(raw))
