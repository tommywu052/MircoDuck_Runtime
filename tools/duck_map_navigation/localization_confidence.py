"""Independent motion contradiction; missing RGB alone is not a stop condition.

This detects a textured scene remaining still while leg odometry travels. It
does not estimate metric visual pose or detect every slip (especially yaw).
Only a newer full-rank native map match, or a verified origin reset, clears
an established contradiction. Silence/PC reconnection cannot clear it.
"""
import math

class MotionConfidence:
    def __init__(self):
        self.last=0;self.boot=None;self.evidence_s=0.;self.conflict_ns=None
        self.last_motion=None;self.recovered_ns=None;self.metric_ns=0

    def update(self,motion,now_ns,tracking=None):
        if now_ns-self.last>1_500_000_000:self.evidence_s=0.
        if motion:
            fields=('dt_s','odom_distance_m','yaw_change_rad','head_change_rad')
            valid=(isinstance(motion,dict) and isinstance(motion.get('t_ns'),int)
                   and isinstance(motion.get('boot_id'),str)
                   and all(isinstance(motion.get(k),(int,float)) and math.isfinite(motion[k]) for k in fields))
            if valid:
                pixel=motion.get('median_motion_px')
                valid=(.35<=motion['dt_s']<=1.5 and motion['odom_distance_m']>=0 and
                       (not motion.get('reliable') or isinstance(pixel,(int,float)) and math.isfinite(pixel)))
            if not valid:motion=None
        if motion and 0<=now_ns-motion.get('t_ns',0)<=800_000_000:
            if self.boot!=motion.get('boot_id'):
                self.last=0;self.evidence_s=0.;self.boot=motion.get('boot_id')
            if motion['t_ns']>self.last:
                if motion['t_ns']-self.last>1_500_000_000:self.evidence_s=0.
                self.last=motion['t_ns'];self.last_motion=motion
                contradiction=(motion.get('reliable') and motion.get('median_motion_px',1e9) is not None
                    and motion['median_motion_px']<1.5 and motion.get('odom_distance_m',0)>.025
                    and motion.get('yaw_change_rad',1.)<.12 and motion.get('head_change_rad',1.)<.04)
                self.evidence_s=self.evidence_s+motion['dt_s'] if contradiction else 0.
                if self.evidence_s>=.9 and self.conflict_ns is None:self.conflict_ns=motion['t_ns']
        tracking=tracking or {}
        visual=tracking.get('visual') or {}
        stamp=visual.get('t_ns',0)
        if (visual.get('accepted') and visual.get('outcome')=='metric_rgb_applied'
                and isinstance(stamp,int) and 0<=now_ns-stamp<=800_000_000):
            self.metric_ns=stamp
            # Only an original anchored visual map can recover lost distance.
            # A locally reseeded odometry bridge does not remove old drift.
            if (self.conflict_ns is not None and stamp>self.conflict_ns and not visual.get('local_bridge',True)
                    and visual.get('correction_scope')!='incremental_motion'
                    and visual.get('residual_m',float('inf'))<=.04 and visual.get('residual_rad',float('inf'))<=.05):
                self.recovered_ns=stamp;self.conflict_ns=None;self.evidence_s=0.
        match=tracking.get('last_match_ns') or 0
        if (self.conflict_ns is not None and tracking.get('accepted') and tracking.get('rank',0)==3
                and match>self.conflict_ns and 0<=now_ns-match<=1_500_000_000):
            self.recovered_ns=match;self.conflict_ns=None;self.evidence_s=0.
        return self.snapshot(now_ns)

    def snapshot(self,now_ns):
        fresh=self.last>0 and 0<=now_ns-self.last<=1_500_000_000
        metric_fresh=self.metric_ns>0 and 0<=now_ns-self.metric_ns<=800_000_000
        return dict(state='motion_conflict' if self.conflict_ns is not None else
                    'metric_rgb' if metric_fresh else 'observed' if fresh else 'rgb_unavailable',
                    arrival_allowed=self.conflict_ns is None,conflict_ns=self.conflict_ns,
                    rgb_fresh=fresh or metric_fresh,metric_fresh=metric_fresh,evidence_s=self.evidence_s,recovered_ns=self.recovered_ns)
