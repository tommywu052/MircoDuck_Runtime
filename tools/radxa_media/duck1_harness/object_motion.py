"""Range selection for one named-object skill. Navigation keeps its own scene range."""
import math

from .preflight import finite


class ObjectMotionIO:
    def __init__(self, transport, goal_cm=None):
        self.transport = transport
        self.goal_cm = goal_cm
        self.surface = None
        self.acquisition_only = False

    def __getattr__(self, name):
        return getattr(self.transport, name)

    def observe_surface(self, surface, pose, frame=None):
        self.surface = None
        self.acquisition_only = False
        if not surface:
            return
        forward_witness = surface.get('forward_column_witness') is True
        acquisition = surface.get('acquisition_column') is True or forward_witness
        if acquisition and not (finite(self.goal_cm) and finite(surface.get('gap_cm')) and surface['gap_cm']>self.goal_cm+12):
            return
        minimum_rays = 3
        if acquisition or surface.get('repeated_face_row') is True:
            minimum_rays = 1 if forward_witness else 2
        if surface.get('rays', 0) < minimum_rays:
            return
        gap = float(surface['gap_cm'])
        bearing = float(surface['bearing'])
        if math.isfinite(gap) and math.isfinite(bearing):
            self.surface = (gap, math.radians(pose['yaw'] + bearing), pose['x'], pose['y'], frame)
            self.acquisition_only = acquisition

    async def clearance(self, *, stationary_forward=False):
        status = await self.transport.clearance(stationary_forward=stationary_forward)
        reason = status.get('board_reason')
        # A valid scene minimum is telemetry. Transport failures, stale data
        # and explicit terrain faults remain failures irrespective of the target.
        healthy = (reason in ('clear', 'tof_front_stop') and status.get('frame_id') is not None
                   and (reason=='tof_front_stop' or status.get('forward_allowed') is True)
                   and status.get('turn_allowed') is True and not status.get('ground_blocked'))
        if self.acquisition_only:
            healthy = (healthy and reason=='clear' and status.get('forward_allowed') is True
                       and finite(status.get('front_cm')) and finite(status.get('stop_m'))
                       and status['front_cm'] > 100*status['stop_m'])
        gap = frame = None
        if healthy and self.surface:
            measured, heading, x, y, frame = self.surface
            p = await self.transport.pose()
            traveled = (p['x'] - x) * math.cos(heading) + (p['y'] - y) * math.sin(heading)
            gap = measured - 100 * traveled
            if self.acquisition_only:gap=min(gap,status['front_cm'])
        stop = self.goal_cm / 100 if finite(self.goal_cm) else status.get('stop_m')
        permitted = healthy and finite(gap) and finite(stop) and gap > 100 * stop
        return dict(status, scene_front_cm=status.get('front_cm'), scene_reason=reason,
                    range_source='target_and_floor', target_frame=frame,
                    front_cm=gap, stop_m=stop, forward_allowed=bool(permitted), turn_allowed=healthy,
                    board_reason=('ground_blocked' if status.get('ground_blocked') else reason) if not healthy
                    else 'target_unconfirmed' if gap is None else 'clear' if permitted else 'target_stop')
