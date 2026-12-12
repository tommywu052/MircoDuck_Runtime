//! Telemetry adapter for the custom alpha controller.
//! Maps measured joints, projected gravity and odometry into the upstream mapper inputs.
//! Stop detection belongs to maploc: this adapter adds no body/head stillness gate.
//! Reception timestamps and filtered attitude remain provisional, not calibrated capture data.
use duck_ipc_proto::RobotState;
use kinematics::{Quat, head::HeadFk};
use maploc::input::{Activity, StateSample};
use serde::{Deserialize, Serialize};

/// Per-robot provisional geometry; the upstream maploc floor rules are unchanged.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FloorProfile {
    pub name: String,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub height_offset_m: f64,
    pub reference_height_m: f64,
    pub provenance: String,
}

impl FloorProfile {
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.name.is_empty() || self.provenance.is_empty()
            || !self.pitch_deg.is_finite() || self.pitch_deg.abs() > 15.
            || !self.roll_deg.is_finite() || self.roll_deg.abs() > 15.
            || !self.height_offset_m.is_finite() || self.height_offset_m.abs() > 0.05
            || !self.reference_height_m.is_finite() || !(0.08..=0.40).contains(&self.reference_height_m)
        { return Err("invalid provisional ToF floor profile"); }
        Ok(())
    }

    fn apply(&self, sample: &mut StateSample) {
        // Preserve measured changes of head/trunk height rather than pinning it to 22 cm.
        sample.trunk_pos[2] += self.height_offset_m;
        sample.tof_in_trunk.quat = sample.tof_in_trunk.quat
            * Quat::from_axis_angle([0., 1., 0.], self.pitch_deg.to_radians())
            * Quat::from_axis_angle([1., 0., 0.], self.roll_deg.to_radians());
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Diagnostics {
    pub profile: &'static str,
    pub attitude_source: &'static str,
    pub time_source: &'static str,
    pub calibrated: bool,
    pub floor_profile: Option<FloorProfile>,
    pub state_samples: u64,
    pub depth_seen: u64,
    pub depth_accepted: u64,
    pub depth_skipped: u64,
    pub last_state_ns: u64,
    pub last_depth_ns: u64,
    pub ready: bool,
    pub reason: String,
    pub floor_zones: usize,
    pub obstacle_zones: usize,
    pub usable_zones: usize,
    /// Physical self-occlusion, zero-based row-major. Raw logs remain untouched.
    pub excluded_zones: Vec<u8>,
    pub masked_valid_zones: usize,
    pub sensor_height_m: Option<f64>,
    #[serde(skip)]
    pub sample: Option<StateSample>,
}

impl Default for Diagnostics {
    fn default() -> Self {
        Self {
            profile: "alpha-upstream-stops-v2",
            attitude_source: "filtered_projected_gravity+odom_yaw",
            time_source: "state:monotonic_reception;tof:monotonic_uld_read",
            calibrated: false,
            floor_profile: None,
            state_samples: 0,
            depth_seen: 0,
            depth_accepted: 0,
            depth_skipped: 0,
            last_state_ns: 0,
            last_depth_ns: 0,
            ready: false,
            reason: "waiting for telemetry".into(),
            floor_zones: 0,
            obstacle_zones: 0,
            usable_zones: 0,
            excluded_zones: Vec::new(),
            masked_valid_zones: 0,
            sensor_height_m: None,
            sample: None,
        }
    }
}

impl Diagnostics {
    /// Apply to the mapper's owned copy before both diagnostics and mapping. Status 0 is
    /// rejected by the official projector, so a masked beam cannot mark free OR occupied.
    pub fn mask_depth(&mut self, frame: &mut maploc::input::DepthFrame) {
        self.masked_valid_zones = 0;
        for &zone in &self.excluded_zones {
            if let Some(status) = frame.status.get_mut(usize::from(zone)) {
                self.masked_valid_zones += usize::from(matches!(*status, 5 | 9));
                *status = 0;
            }
        }
    }
    pub fn accept_depth(&mut self, capture_ns: u64, now: u64) -> bool {
        self.depth_seen += 1;
        let ok = self.ready
            && self.last_state_ns <= now
            && now - self.last_state_ns < 100_000_000
            && capture_ns > self.last_depth_ns
            && capture_ns <= now
            && now - capture_ns < 150_000_000;
        if ok {
            self.depth_accepted += 1;
        } else {
            self.depth_skipped += 1;
        }
        self.last_depth_ns = self.last_depth_ns.max(capture_ns);
        ok
    }
    pub fn project(&mut self, frame: &maploc::input::DepthFrame) {
        if let Some(s) = self.sample {
            let p = maploc::project::Projector::new(maploc::project::ProjectConfig {
                pitch_offset_rad: 0.0,
                ..Default::default()
            })
            .project(frame, &s);
            self.usable_zones = p.n_used;
            self.obstacle_zones = p.hits.len();
            self.floor_zones = p.n_used - p.hits.len();
            self.sensor_height_m = Some((s.trunk_pose() * s.tof_in_trunk).pos[2]);
        }
    }
}

pub fn orientation(g: [f64; 3], yaw: f64) -> Option<Quat> {
    if !g.iter().chain([yaw].iter()).all(|x| x.is_finite()) {
        return None;
    }
    let norm = g.iter().map(|x| x * x).sum::<f64>().sqrt();
    if !(0.8..=1.2).contains(&norm) {
        return None;
    }
    let [x, y, z] = g.map(|v| v / norm);
    // Projected gravity = R^T [0,0,-1], R = Rz(yaw) Ry(pitch) Rx(roll).
    if x.abs() > 0.98 {
        return None;
    } // Euler singularity is not a mapping pose.
    let pitch = x.asin();
    let roll = (-y).atan2(-z);
    Some(
        Quat::from_axis_angle([0., 0., 1.], yaw)
            * Quat::from_axis_angle([0., 1., 0.], pitch)
            * Quat::from_axis_angle([1., 0., 0.], roll),
    )
}

pub struct Adapter {
    fk: HeadFk,
}

impl Adapter {
    pub fn new() -> Self {
        Self {
            fk: HeadFk::alpha(),
        }
    }
    pub fn convert(
        &mut self,
        s: &RobotState,
        now: u64,
        recovery: bool,
        d: &mut Diagnostics,
    ) -> Option<StateSample> {
        d.ready = false;
        d.sample = None;
        d.reason = "invalid pose or telemetry".into();
        let valid = s.joints.len() == 15
            && s.joints.iter().all(|x| x.is_finite() && x.abs() < 3.3)
            && s.odom.position.iter().all(|x| x.is_finite())
            && s.t.is_finite()
            && s.t >= 0.
            && s.movement.requested.iter().all(|x| x.is_finite());
        let Some(quat) = orientation(s.safety.gravity, s.odom.yaw).filter(|_| valid) else {
            return None;
        };
        let powered = matches!(s.policy.as_str(), "stand" | "walk");
        let commanded = s.movement.requested[0].hypot(s.movement.requested[1]) > 0.02
            || s.movement.requested[2].abs() > 0.05;
        // Official maploc uses its rolling odometry speed and Activity flags to detect stops.
        // Feeding motion/head-sweep samples is necessary for its interpolated geometry history.
        d.ready = true;
        d.reason = "telemetry ready; upstream mapper controls stop collection".into();
        d.last_state_ns = now;
        d.state_samples += 1;
        let mut sample = StateSample {
            t_ns: now,
            trunk_pos: s.odom.position,
            odom_yaw: s.odom.yaw,
            trunk_quat: quat,
            tof_in_trunk: self.fk.tof_in_trunk(s.joints[5..9].try_into().ok()?),
            activity: Activity {
                commanded,
                sitting: s.policy == "sit",
                fallen: s.safety.fallen,
                picked_up: false,
                unpowered: !powered || s.safety.limp || recovery,
            },
        };
        if let Some(profile) = &d.floor_profile {
            profile.apply(&mut sample);
            d.reason = "telemetry ready; upstream stop collection; per-robot floor profile".into();
        }
        d.sample = Some(sample);
        Some(sample)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn floor_profile_keeps_relative_height_and_planar_odometry() {
        let profile = FloorProfile { name: "test".into(), pitch_deg: 8., roll_deg: 5.,
            height_offset_m: -0.016, reference_height_m: 0.22, provenance: "test".into() };
        assert!(profile.validate().is_ok());
        let mut a = StateSample { t_ns: 1, trunk_pos: [1.,2.,0.12], odom_yaw: 0.4,
            trunk_quat: Quat::IDENTITY, tof_in_trunk: kinematics::Pose::IDENTITY,
            activity: Activity::default() };
        let mut b=a; b.trunk_pos[2]+=0.03;
        profile.apply(&mut a); profile.apply(&mut b);
        assert_eq!(&a.trunk_pos[..2], &[1.,2.]); assert_eq!(a.odom_yaw,0.4);
        assert!((b.trunk_pos[2]-a.trunk_pos[2]-0.03).abs()<1e-12);
        assert!(a.tof_in_trunk.quat.rotate([1.,0.,0.])[2]<0.);
        let mut invalid=profile.clone();invalid.pitch_deg=f64::NAN;
        assert!(invalid.validate().is_err());
    }
    #[test]
    fn occluded_beams_never_mark_free_or_occupied_and_raw_frame_is_preserved() {
        use maploc::input::DepthFrame;
        use maploc::project::{ProjectConfig, Projector};
        let s = StateSample {
            t_ns: 1, trunk_pos: [0., 0., 0.2], odom_yaw: 0.,
            trunk_quat: Quat::IDENTITY, tof_in_trunk: kinematics::Pose::IDENTITY,
            activity: Activity::default(),
        };
        let mut raw = DepthFrame { t_ns: 1, distance_mm: vec![0; 64], status: vec![0; 64] };
        // Screenshot row 6 col 2 is index 41. Row 6 col 4 is an unmasked real return.
        raw.distance_mm[41] = 122; raw.status[41] = 5;
        raw.distance_mm[43] = 122; raw.status[43] = 9;
        raw.distance_mm[16] = 14; raw.status[16] = 5;
        let project = Projector::new(ProjectConfig { pitch_offset_rad: 0., ..Default::default() });
        assert_eq!(project.project(&raw, &s).hits.len(), 2);
        let mut d = Diagnostics { excluded_zones: vec![16,17,24,25,32,33,40,41,48,49,56,57], ..Default::default() };
        let mut masked = raw.clone(); d.mask_depth(&mut masked);
        let observed = project.project(&masked, &s);
        assert_eq!(observed.hits.len(), 1); assert_eq!(observed.n_used, 1);
        assert_eq!(masked.status[43], 9); assert_eq!(raw.status[41], 5);
        masked.status[43] = 0;
        assert_eq!(project.project(&masked, &s).n_used, 0);
        assert!(project.project(&masked, &s).free.is_empty());
    }
    #[test]
    fn derived_attitude_matches_known_tilts_and_yaws() {
        for roll in [-0.4_f64, 0., 0.3] {
            for pitch in [-0.35_f64, 0., 0.4] {
                for yaw in [-2.8_f64, 0., 2.9] {
                    let q = Quat::from_axis_angle([0., 0., 1.], yaw)
                        * Quat::from_axis_angle([0., 1., 0.], pitch)
                        * Quat::from_axis_angle([1., 0., 0.], roll);
                    let g = q.conjugate().rotate([0., 0., -1.]);
                    let derived = orientation(g, yaw).unwrap();
                    for axis in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
                        assert!(
                            q.rotate(axis)
                                .iter()
                                .zip(derived.rotate(axis))
                                .all(|(a, b)| (a - b).abs() < 1e-10)
                        );
                    }
                }
            }
        }
    }
    #[test]
    fn invalid_gravity_is_not_replaced_with_identity() {
        assert!(orientation([0.; 3], 0.).is_none());
        assert!(orientation([f64::NAN, 0., -1.], 0.).is_none());
        assert!(orientation([1., 0., 0.], 0.).is_none());
    }
    #[test]
    fn depth_requires_current_valid_state_and_ordered_clock() {
        let mut d = Diagnostics {
            ready: true,
            last_state_ns: 1_000_000_000,
            ..Default::default()
        };
        assert!(d.accept_depth(1_010_000_000, 1_020_000_000));
        assert!(!d.accept_depth(1_010_000_000, 1_020_000_000));
        assert!(!d.accept_depth(1_190_000_000, 1_200_000_000));
        d.ready = false;
        assert!(!d.accept_depth(1_210_000_000, 1_220_000_000));
    }
    fn state() -> RobotState {
        serde_json::from_value(serde_json::json!({
            "t":1.0,"move":{"requested":[0.,0.,0.],"applied":[0.,0.,0.]},
            "head":[0.,0.,0.,0.],"policy":"stand","safety":{"fallen":false,"limp":false,"gravity":[0.,0.,-1.]},
            "loop":{"hz":50.,"missed":0},"joints":vec![0.;15],"targets":vec![0.;15],
            "odom":{"position":[0.,0.,0.12],"yaw":0.}
        })).unwrap()
    }
    #[test]
    fn moving_head_is_forwarded_without_an_extra_settle_timer() {
        let mut adapter = Adapter::new();
        let mut d = Diagnostics::default();
        let mut s = state();
        let first = adapter.convert(&s, 1_000_000_000, false, &mut d).unwrap();
        assert!(d.ready);
        s.joints[7] = 0.02;
        s.t += 0.02;
        let next = adapter.convert(&s, 1_020_000_000, false, &mut d).unwrap();
        assert!(d.ready);
        assert!(d.accept_depth(1_021_000_000, 1_025_000_000));
        assert_ne!(first.tof_in_trunk, next.tof_in_trunk);
    }
    #[test]
    fn motion_and_recovery_are_forwarded_to_upstream_activity() {
        let mut adapter = Adapter::new();
        let mut d = Diagnostics::default();
        let mut s = state();
        s.movement.requested = [0.1, 0., 0.];
        let sample = adapter.convert(&s, 1_000_000_000, false, &mut d).unwrap();
        assert!(d.ready && sample.activity.commanded);
        let sample = adapter.convert(&s, 1_020_000_000, true, &mut d).unwrap();
        assert!(sample.activity.unpowered);
        s.safety.fallen = true;
        assert!(adapter.convert(&s, 1_040_000_000, false, &mut d).unwrap().activity.fallen);
    }
    #[test]
    fn invalid_input_clears_previous_projectable_state() {
        let mut adapter = Adapter::new();
        let mut d = Diagnostics::default();
        let mut s = state();
        adapter.convert(&s, 1_000_000_000, false, &mut d).unwrap();
        s.safety.gravity = [0.; 3];
        assert!(adapter.convert(&s, 1_020_000_000, false, &mut d).is_none());
        assert!(!d.ready && d.sample.is_none());
        assert!(!d.accept_depth(1_021_000_000, 1_025_000_000));
    }
}
