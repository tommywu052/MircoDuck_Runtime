//! PC RGB metric observations update the same map-from-odom used by mapping
//! and navigation. Session-bound, timestamp-paired; no motor IO or origin reset.
use super::*;

pub(super) struct MetricSession {
    id: u64,
    last_ns: u64,
    previous: Option<MetricObservation>,
}

#[derive(Debug,Clone,Serialize,Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricObservation {
    pub session: u64,
    pub t_ns: u64,
    pub pose: Pose2,
    pub source_odom: Pose2,
    pub inliers: usize,
    pub coverage: f64,
    pub reprojection_px: f64,
    pub local_bridge: bool,
    /// Changes whenever the visual tracker creates a new local reference.
    /// Required: old absolute-pose clients must not silently use this protocol.
    pub reference_id: u64,
}

impl Mapper {
    pub fn begin_metric(&mut self,t_ns:u64,now:u64)->Result<serde_json::Value,String> {
        if t_ns>now || now-t_ns>800_000_000 {return Err("metric anchor timestamp stale".into());}
        let s=self.history.at(t_ns).ok_or("metric anchor state not paired")?;
        if s.activity.fallen || s.activity.picked_up || s.activity.unpowered || s.activity.sitting {
            return Err("metric anchor robot not standing".into());
        }
        let Loc::Tracking{map_from_odom}=self.loc else{return Err("metric anchor needs known map position".into());};
        self.metric_session=Some(MetricSession{id:now,last_ns:t_ns,previous:None});
        Ok(serde_json::json!({"session":now,"t_ns":t_ns,"feedback_protocol":"metric-increments-v2","pose":map_from_odom.compose(s.odom_pose()),
                             "source_odom":s.odom_pose()}))
    }

    pub fn offer_metric(&mut self,o:MetricObservation,now:u64)->Result<serde_json::Value,String> {
        let session=self.metric_session.as_ref().ok_or("metric session missing")?;
        if session.id!=o.session {return Err("metric session replaced".into());}
        if o.t_ns<=session.last_ns || o.t_ns>now || now-o.t_ns>800_000_000 {
            return Err("metric timestamp stale or duplicate".into());
        }
        if ![o.pose.x,o.pose.y,o.pose.yaw,o.source_odom.x,o.source_odom.y,o.source_odom.yaw,
              o.coverage,o.reprojection_px].iter().all(|x|x.is_finite()) ||
            o.inliers<30 || o.coverage<0.05 || o.coverage>1. || o.reprojection_px<0. || o.reprojection_px>1.5 {
            return Err("metric geometry insufficient".into());
        }
        let s=self.history.at(o.t_ns).ok_or("metric state not paired")?;
        let latest=self.history.latest().ok_or("metric latest state missing")?;
        if now<latest.t_ns || now-latest.t_ns>300_000_000 ||
            latest.activity.fallen || latest.activity.picked_up || latest.activity.unpowered || latest.activity.sitting {
            return Err("metric current robot state unsuitable".into());
        }
        if s.odom_pose().dist(o.source_odom)>0.03 || wrap(s.odom_yaw-o.source_odom.yaw).abs()>0.08 {
            return Err("metric odometry pairing mismatch".into());
        }
        let Loc::Tracking{map_from_odom}=self.loc else{return Err("metric cannot restore lost pose".into());};
        let previous=session.previous.clone();
        let session=self.metric_session.as_mut().unwrap();
        session.last_ns=o.t_ns;session.previous=Some(o.clone());
        let Some(old)=previous.filter(|old|old.reference_id==o.reference_id &&
            old.local_bridge==o.local_bridge && o.t_ns-old.t_ns<=500_000_000) else {
            return Ok(serde_json::json!({"applied":false,"reason":"increment_baseline_only"}));
        };
        let old_state=self.history.at(old.t_ns).ok_or("metric previous state not paired")?;
        // The bridge's accumulated absolute position is NOT an observation.
        // Compare just the new visual motion against the same odometry interval.
        // Anchor that increment to the CURRENT map transform so an intervening
        // ToF correction is preserved rather than pulled back to a stale map.
        let observed_motion=old.pose.between(o.pose);
        let predicted=map_from_odom.compose(s.odom_pose());
        let measured=map_from_odom.compose(old_state.odom_pose()).compose(observed_motion);
        let mut delta=predicted.between(measured);
        if delta.x.hypot(delta.y)>0.06 || delta.yaw.abs()>0.12 {
            return Ok(serde_json::json!({"applied":false,"reason":"increment_inconsistent"}));
        }
        let requested=delta;
        // Sparse-depth real-camera calibration is provisional. Fuse only half
        // the incremental discrepancy, bounded per update. Consumed intervals
        // are never replayed to make up the unapplied remainder.
        let scale=(0.02/delta.x.hypot(delta.y).max(1e-9)).min(2f64.to_radians()/delta.yaw.abs().max(1e-9)).min(0.5);
        delta.x*=scale;delta.y*=scale;delta.yaw*=scale;
        self.loc=Loc::Tracking{map_from_odom:predicted.compose(delta).compose(s.odom_pose().inverse())};
        // An incremental RGB update is not a new physical stop or independent
        // wall observation. Keep the stationary prior/rank: on_state clears it
        // when commanded motion, measured displacement or rotation resumes.
        // Clearing it here repeatedly re-admitted the same rank-deficient wall.
        self.visual_status=serde_json::json!({"accepted":true,"outcome":"metric_rgb_applied", "t_ns":o.t_ns,
            "inliers":o.inliers,"coverage":o.coverage,"reprojection_px":o.reprojection_px,
            "local_bridge":o.local_bridge,"global_relocalized":false,"applied_correction":delta,
            "correction_scope":"incremental_motion","reference_id":o.reference_id,
            "interval_start_ns":old.t_ns,
            "residual_m":(requested.x-delta.x).hypot(requested.y-delta.y),
            "residual_rad":wrap(requested.yaw-delta.yaw).abs()});
        Ok(serde_json::json!({"applied":true,"delta":delta,"pose":self.pose()}))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::input::{Activity,StateSample};
    use kinematics::{Pose,Quat};
    fn setup()->Mapper {
        let mut m=Mapper::new(MapperConfig::default());
        m.loc=Loc::Tracking{map_from_odom:Pose2::IDENTITY};
        for i in 0..=50 {m.history.push(StateSample{t_ns:1_000_000_000+i*20_000_000,
            trunk_pos:[0.,0.,0.12],odom_yaw:0.,trunk_quat:Quat::IDENTITY,
            tof_in_trunk:Pose::IDENTITY,activity:Activity::default()});}
        m.begin_metric(1_100_000_000,1_100_000_000).unwrap();m
    }
    fn obs(t:u64)->MetricObservation {MetricObservation{session:1_100_000_000,t_ns:t,
        pose:Pose2::new((t-1_400_000_000) as f64/1e9*0.2,0.,0.),source_odom:Pose2::IDENTITY,inliers:50,coverage:0.2,reprojection_px:0.4,local_bridge:false,reference_id:0}}
    #[test] fn confirmed_metric_changes_real_localization_without_changing_grid() {
        let mut m=setup();let count=m.graph.nodes.len();
        assert!(!m.offer_metric(obs(1_400_000_000),2_000_000_000).unwrap()["applied"].as_bool().unwrap());
        assert!(m.offer_metric(obs(1_600_000_000),2_000_000_000).unwrap()["applied"].as_bool().unwrap());
        assert!((m.pose().unwrap().x-0.02).abs()<1e-8);assert_eq!(m.graph.nodes.len(),count);
    }
    #[test] fn stale_duplicate_wrong_session_and_bad_geometry_do_not_apply() {
        for case in 0..5 {let mut m=setup();let mut o=obs(1_400_000_000);
            match case {0=>o.t_ns=900_000_000,1=>o.session=0,2=>o.inliers=2,3=>o.source_odom.x=0.1,_=>o.pose.x=f64::NAN};
            assert!(m.offer_metric(o,2_000_000_000).is_err());assert_eq!(m.pose().unwrap().x,0.);
        }
        let mut m=setup();m.offer_metric(obs(1_400_000_000),2_000_000_000).unwrap();
        assert!(m.offer_metric(obs(1_400_000_000),2_000_000_000).is_err());
    }
    #[test] fn pickup_invalidates_metric_session() {
        let mut m=setup();m.break_chain(LostCause::Carried);
        assert!(m.offer_metric(obs(1_600_000_000),2_000_000_000).is_err());
    }
    #[test] fn stationary_increment_preserves_partial_match_evidence() {
        for jitter in [0.,0.001] {
            let mut m=setup();
            let anchor=(Pose2::IDENTITY,Pose2::IDENTITY,1_000_000_000);
            m.stationary_match_anchor=Some(anchor);
            m.stationary_match_rank=1;
            let mut a=obs(1_400_000_000);a.pose=Pose2::IDENTITY;
            m.offer_metric(a.clone(),2_000_000_000).unwrap();
            for t in [1_600_000_000,1_800_000_000,2_000_000_000] {
                a.t_ns=t;a.pose.x+=jitter;
                assert!(m.offer_metric(a.clone(),2_000_000_000).unwrap()["applied"].as_bool().unwrap());
                assert!(m.stationary_match_anchor.is_some(),
                    "visual jitter must not create fresh stationary wall evidence");
                assert_eq!(m.stationary_match_rank,1);
            }
        }
    }
    #[test] fn local_bridge_cannot_undo_tof_correction_or_replay_old_drift() {
        let mut m=setup();
        let mut a=obs(1_400_000_000);a.local_bridge=true;a.reference_id=9;
        a.pose=Pose2::new(0.30,0.10,0.2);
        assert_eq!(m.offer_metric(a.clone(),2_000_000_000).unwrap()["reason"],"increment_baseline_only");
        // Simulate an independent ToF correction between the two observations.
        m.loc=Loc::Tracking{map_from_odom:Pose2::new(-0.20,0.05,-0.1)};
        let before=m.pose().unwrap();
        for t in [1_600_000_000,1_800_000_000] {
            a.t_ns=t;assert!(m.offer_metric(a.clone(),2_000_000_000).unwrap()["applied"].as_bool().unwrap());
            assert!(m.pose().unwrap().dist(before)<1e-10);
            assert!(wrap(m.pose().unwrap().yaw-before.yaw).abs()<1e-10);
        }
    }
    #[test] fn new_reference_and_long_gap_only_establish_a_baseline() {
        let mut m=setup();m.offer_metric(obs(1_400_000_000),2_000_000_000).unwrap();
        let mut a=obs(1_600_000_000);a.reference_id=1;a.pose=Pose2::new(9.,9.,2.);
        assert!(!m.offer_metric(a,2_000_000_000).unwrap()["applied"].as_bool().unwrap());
        assert_eq!(m.pose().unwrap().x,0.);
        let mut m=setup();m.offer_metric(obs(1_400_000_000),2_000_000_000).unwrap();
        assert!(!m.offer_metric(obs(1_960_000_000),2_000_000_000).unwrap()["applied"].as_bool().unwrap());
        assert_eq!(m.pose().unwrap().x,0.);
    }
    #[test] fn inconsistent_new_motion_is_not_injected_or_retried() {
        let mut m=setup();m.offer_metric(obs(1_400_000_000),2_000_000_000).unwrap();
        let mut a=obs(1_600_000_000);a.pose.x=0.3;
        assert_eq!(m.offer_metric(a.clone(),2_000_000_000).unwrap()["reason"],"increment_inconsistent");
        a.t_ns=1_800_000_000;m.offer_metric(a,2_000_000_000).unwrap();
        assert_eq!(m.pose().unwrap().x,0.);
    }
}
