//! Laser tracking: a red dot on the floor, followed with the head and walked to.
//!
//! The camera is `mediad`'s, so the dot is found there and arrives here as a *direction* — a ray
//! in the upright camera's frame (`mediad::laser` says why that is the right thing to cross a
//! socket). This module is the rest of it, and it is all geometry the loop already has: the head
//! FK puts the ray in the trunk, the IMU turns the trunk into the world, odometry says where the
//! trunk is above the floor, and the ray meets the floor at the dot.
//!
//! **The target is a place, not a pixel.** The prototype's first version servoed the head on the
//! pixel error and either crawled or oscillated, depending on the gain; servoing on where the dot
//! *is* — then asking the head IK to look there — has no gain to tune at all, because the answer
//! is the head angle. The same place, carried by odometry, is what the legs walk to, and it is
//! what keeps being followed for `memory_ms` after the dot leaves the picture.
//!
//! **Three rates meet here**, as in the theremin: `mediad` looks at `search_hz` or `track_hz`, the
//! loop ticks at 50 Hz, and the reader thread sits between them on the socket. The loop never
//! waits: it loads the newest dot from a slot and projects it once, with the joints and attitude
//! of the tick that read it — 50 to 100 ms later than the frame, which at the head's speed is a
//! degree or two and not worth a history buffer yet.
//!
//! **It shares the robot.** What it produces is a head pose and a twist; the loop gives each to the
//! dot only while no client is asking for something else (`main.rs` says how), so a pad's stick
//! always wins, and with no dot in sight this module asks for nothing.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use crate::types as proto;
use crate::types::LaserParams;
use arc_swap::{ArcSwap, ArcSwapOption};
use kinematics::Quat;
use kinematics::head::HeadFk;

/// How fast the reader thread retries a `mediad` that is not answering.
const RECONNECT: Duration = Duration::from_secs(2);

/// How often the reader wakes when nothing arrives — to notice tracking being switched off, or
/// the params changing, without waiting on a socket that may stay quiet.
const WAKE: Duration = Duration::from_millis(300);

/// How often `[laser]` is checked for edits.
const RELOAD: Duration = Duration::from_secs(1);

/// A dot older than this is not news: `mediad` says something every look, even "nothing", so a
/// silence this long is a connection that has stalled. Two and a half looks at the default
/// `search_hz` of 1 — a look can wait up to half a second for its frame — not one.
const DOT_STALE: Duration = Duration::from_millis(2500);

/// Request id for the subscription. Any number; `mediad` echoes it.
const SUBSCRIBE_ID: u64 = 1;

/// One answer from `mediad`, stamped on arrival.
struct Sighting {
    dot: proto::LaserDot,
    at: Instant,
    /// Bumped per arrival, so the loop projects each dot once.
    seq: u64,
}

/// What the reader thread and the loop share.
struct Shared {
    active: AtomicBool,
    latest: ArcSwapOption<Sighting>,
    /// The camera side, as a line for `robot.state`.
    camera: ArcSwap<String>,
    params: ArcSwap<LaserParams>,
    seq: AtomicU64,
}

/// What the loop knows this tick that the projection needs.
#[derive(Debug, Clone, Copy)]
pub struct Pose {
    /// `[neck_pitch, head_pitch, head_yaw, head_roll]`, measured.
    pub head: [f64; 4],
    /// Trunk → world, `[w, x, y, z]`.
    pub imu: [f64; 4],
    /// Trunk position in the world, metres; z is height above the floor.
    pub odom: [f64; 3],
    /// Trunk heading in the world, radians.
    pub yaw: f64,
}

/// What tracking asks of the loop this tick.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// A head pose that looks at the dot, when `[laser] head` is on and there is a dot.
    pub head: Option<[f64; 4]>,
    /// A twist toward the dot, when `[laser] walk` is on and there is a dot to walk to.
    pub twist: Option<[f64; 3]>,
    /// The block for `robot.state`. The loop sets `head`/`walk` once it knows which of the two
    /// it actually took.
    pub state: proto::LaserTrackState,
}

pub struct Laser {
    shared: Arc<Shared>,
    fk: HeadFk,
    /// The last projected dot, world x/y, and when it was seen.
    target: Option<([f64; 2], Instant)>,
    /// The last sighting projected, by [`Sighting::seq`].
    projected: u64,
    /// The floor's height in the world, from the trunk height when odometry has none yet.
    trunk_height: f64,
}

impl Laser {
    /// No reader behind it: dots are whatever is put in the slot. For the tests, for the
    /// theremin's reason — a reader dialling a socket nobody answers would race them.
    pub fn new(params: LaserParams) -> Self {
        let active = params.enabled;
        Self {
            shared: Arc::new(Shared {
                active: AtomicBool::new(active),
                latest: ArcSwapOption::empty(),
                camera: ArcSwap::from_pointee("starting".to_owned()),
                params: ArcSwap::from_pointee(params),
                seq: AtomicU64::new(0),
            }),
            fk: HeadFk::alpha(),
            target: None,
            projected: 0,
            trunk_height: kinematics::Model::alpha().trunk_height_m(),
        }
    }

    pub fn observe(&mut self, dot: proto::LaserDot, now: Instant) {
        let seq = self.shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
        self.shared
            .latest
            .store(Some(Arc::new(Sighting { dot, at: now, seq })));
    }
    pub fn reset_target(&mut self) {
        self.target = None;
    }

    pub fn set_active(&mut self, active: bool) {
        if active != self.shared.active.swap(active, Ordering::Relaxed) {
            tracing::warn!(active, "laser tracking");
        }
        if !active {
            self.target = None;
        }
    }

    pub fn active(&self) -> bool {
        self.shared.active.load(Ordering::Relaxed)
    }

    /// One tick. Never blocks; `None` while tracking is off.
    pub fn tick(&mut self, pose: &Pose, neck_pitch: f64, now: Instant) -> Option<Drive> {
        if !self.active() {
            return None;
        }
        let params = self.shared.params.load_full();
        let sighting = self.shared.latest.load_full();
        let fresh = sighting
            .as_ref()
            .filter(|s| now.saturating_duration_since(s.at) < DOT_STALE);

        if let Some(s) = fresh
            && s.seq != self.projected
        {
            self.projected = s.seq;
            if let Some(ray) = s.dot.ray
                && let Some(at) = self.project(ray, pose, &params)
            {
                self.target = Some((at, s.at));
            }
        }

        let memory = Duration::from_millis(params.memory_ms);
        let target = self
            .target
            .filter(|(_, seen)| now.saturating_duration_since(*seen) < memory);
        if target.is_none() {
            self.target = None;
        }

        let mut state = proto::LaserTrackState {
            camera: self.shared.camera.load().as_ref().clone(),
            dot: fresh.map(|s| s.dot.clone()),
            age_ms: self
                .target
                .map(|(_, seen)| now.saturating_duration_since(seen).as_millis() as u64),
            ..Default::default()
        };
        let Some((world, _)) = target else {
            return Some(Drive {
                head: None,
                twist: None,
                state,
            });
        };

        // The dot in the robot's heading frame: the world offset turned by the heading alone,
        // because walking is planar and the trunk's pitch is not a direction to walk in.
        let (wx, wy) = (world[0] - pose.odom[0], world[1] - pose.odom[1]);
        let (c, s) = (pose.yaw.cos(), pose.yaw.sin());
        let ahead = [wx * c + wy * s, -wx * s + wy * c];
        state.target_m = Some(ahead);

        let head = params.head.then(|| {
            // Back into the trunk, tilt and all, for the IK: the floor point relative to the
            // trunk origin in the world, rotated by the inverse attitude.
            let floor = self.floor(pose, &params);
            let rel = [wx, wy, floor - pose.odom[2]];
            self.fk.look_at(in_trunk(pose, rel), neck_pitch).joints
        });
        let twist = params.walk.then(|| walk_to(ahead, &params));
        state.twist = twist;
        Some(Drive { head, twist, state })
    }

    /// Where the floor is, in the world's z — [`floor_z`], plus `[laser] floor_offset_m`.
    fn floor(&self, pose: &Pose, params: &LaserParams) -> f64 {
        floor_z(pose, self.trunk_height) + params.floor_offset_m
    }

    /// The ray `[x, y, 1]` from the camera, through the head FK and the attitude, onto the
    /// floor — world x/y, or `None` when it does not meet the floor in front of the robot within
    /// `max_range_m`.
    fn project(&self, ray: [f64; 2], pose: &Pose, params: &LaserParams) -> Option<[f64; 2]> {
        project(
            &self.fk,
            ray,
            pose,
            self.floor(pose, params),
            params.max_range_m,
        )
    }
}

/// The floor's height in the world's z, before any offset.
///
/// Odometry's z is the trunk's height above the plane its contact anchor defines, so the floor
/// is at zero — once odometry has a fix. Before it does (the IMU still converging) the trunk is
/// assumed at `trunk_height`, its trained standing height.
pub(crate) fn floor_z(pose: &Pose, trunk_height: f64) -> f64 {
    if pose.odom[2] > 0.05 {
        0.0
    } else {
        pose.odom[2] - trunk_height
    }
}

/// The camera ray `[x, y, 1]`, through the head FK and the attitude, onto the horizontal plane at
/// world height `plane_z` — world x/y, or `None` when it does not meet that plane in front of the
/// robot within `max_range`. The floor for a laser dot; the floor plus a radius for a ball's
/// centre.
pub(crate) fn project(
    fk: &HeadFk,
    ray: [f64; 2],
    pose: &Pose,
    plane_z: f64,
    max_range: f64,
) -> Option<[f64; 2]> {
    let camera = fk.camera_in_trunk_cv2(pose.head);
    let attitude = imu_quat(pose.imu);
    let dir = attitude.rotate(camera.quat.rotate([ray[0], ray[1], 1.0]));
    let offset = attitude.rotate(camera.pos);
    let origin = [
        pose.odom[0] + offset[0],
        pose.odom[1] + offset[1],
        pose.odom[2] + offset[2],
    ];
    let drop = plane_z - origin[2];
    // Looking down at all, and the plane below the lens: anything else is a dot on a wall, or
    // a ray so shallow that a pixel of error is metres of floor.
    if dir[2] > -1e-3 || drop >= 0.0 {
        return None;
    }
    let t = drop / dir[2];
    let at = [origin[0] + t * dir[0], origin[1] + t * dir[1]];
    let range = (at[0] - pose.odom[0]).hypot(at[1] - pose.odom[1]);
    (range <= max_range).then_some(at)
}

/// A world point `[x, y, z]` relative to the trunk, as the head IK wants it: rotated into the
/// trunk's frame by the inverse attitude, tilt and all.
pub(crate) fn in_trunk(pose: &Pose, rel: [f64; 3]) -> [f64; 3] {
    imu_quat(pose.imu).conjugate().rotate(rel)
}

/// The twist that takes the robot to a dot at `ahead` (+x ahead, +y left, metres).
///
/// Turn toward it in proportion to the bearing; walk in proportion to the distance left past
/// `stop_m`, scaled by how squarely it is faced — so a dot behind the shoulder is turned to
/// before it is walked to, rather than walked past.
fn walk_to(ahead: [f64; 2], p: &LaserParams) -> [f64; 3] {
    let distance = ahead[0].hypot(ahead[1]);
    let bearing = ahead[1].atan2(ahead[0]);
    let vyaw = (p.k_yaw * bearing).clamp(-p.vyaw_max, p.vyaw_max);
    let facing = bearing.cos().max(0.0);
    let vx = (p.k_dist * (distance - p.stop_m) * facing).clamp(0.0, p.vx_max);
    // Parked: close enough that the dot is under the beak, where its bearing is mostly noise.
    if distance < p.stop_m {
        return [0.0, 0.0, 0.0];
    }
    [vx, 0.0, vyaw]
}

fn imu_quat([w, x, y, z]: [f64; 4]) -> Quat {
    Quat::new(w, x, y, z).normalized()
}
