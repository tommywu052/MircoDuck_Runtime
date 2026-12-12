//! What the head ToF says is in the way. `docs/design/autonomous.md` §5 is the reasoning; this
//! is the mechanism.
//!
//! The runtime's avoidance was built for a sensor arriving at about 1 Hz and was unreliable. Its
//! failures, each answered here:
//!
//! - **The floor read as a wall when the trunk pitched.** Its floor rule had no IMU and a constant
//!   trunk height. Here [`kinematics::tof::Reprojector`] levels every beam by the measured gravity,
//!   at odometry's trunk height.
//! - **Phantom stalls.** Only statuses 5 and 9 counted as *observed*, so a dark or moving target
//!   past ~30 cm (4, 13) left the path unobserved and the duck stood waiting for data. Here 255 is
//!   *observed clear*, the theremin's wider set is a range, and everything else is unknown.
//! - **"Clear" overwrote "remembered".** One frame that failed to see a chair leg again dropped it.
//!   Here a confirmed hit lives in the odometry frame for [`STALE_S`] whatever later frames say,
//!   and it is re-expressed in the current body frame every tick, so it keeps getting closer as the
//!   duck walks at it.
//! - **Single noisy zones.** A hit counts only with a second hit within [`CONFIRM_M`] of it, in
//!   the same frame or the one before. At 15 Hz that costs one frame at most.
//!
//! Pure: frames and states in, a summary out, no sockets — the tests drive it with synthetic
//! frames.

use std::collections::VecDeque;

use duck_ipc_proto as proto;
use kinematics::tof::{Posture, Reprojector, Zone};

/// Walking at a remembered obstacle closer than this, measured from the beak, stops the duck and
/// turns it away. Practically beak distance: bolder reads better.
pub const STOP_M: f64 = 0.15;
/// Closer than this, slow down and steer away. At the pad's 0.3 m/s that is a second and a half
/// of warning, and the room still has to let the duck walk right up to things before it turns —
/// a wider envelope is what pens a duck in a furnished room.
pub const REACT_M: f64 = 0.45;
/// The path ahead counts as freshly seen for this long after the last frame that covered it.
/// Sized so an ordinary wander glance (the head away for up to ~0.8 s) does not de-rate the walk.
pub const FRESH_S: f64 = 0.9;
/// Past this, the path is unobserved: the duck may turn but not advance. Also how long a
/// confirmed hit is remembered.
pub const STALE_S: f64 = 1.5;

/// Trunk origin to the tip of the beak, metres. Avoidance thresholds mean the gap to the *front*
/// of the robot: without this a 0.15 m stop is behind the beak, and contact happens before it can
/// fire (the runtime's walked-into-the-wall bug).
pub const BEAK_M: f64 = 0.18;
/// Half the width of the corridor the body sweeps: the duck's half-width plus a margin.
pub const HALF_WIDTH_M: f64 = 0.12;
/// Returns higher than this above the floor are not in the way: the duck walks under tables.
pub const MAX_HEIGHT_M: f64 = 0.35;
/// Returns farther than this, horizontally from the sensor, are dropped. Avoidance never needs
/// them, and the long ranges are where an 8×8 sensor is noisiest.
pub const MAX_RANGE_M: f64 = 1.5;
/// A hit needs a neighbour this close (in the same frame or the previous one) to be believed.
pub const CONFIRM_M: f64 = 0.08;
/// Beams within this azimuth of straight ahead, in the trunk frame, observe the walking path.
const FORWARD_AZ_RAD: f64 = 0.3;
/// The path observation is discarded once the duck has turned or moved this much since it was
/// made: "ahead" no longer means what was seen. The prototype's numbers.
const TURNED_RAD: f64 = 0.45;
const MOVED_M: f64 = 0.5;

/// ST status bytes whose distance is believed: the theremin's set (`[theremin] statuses`).
/// ST documents only 5 and 9 as valid, and past ~30 cm a dark or moving target comes back 4 or 13
/// with a distance that is fine. The confirmation rule is what keeps the extra noise out.
pub const TRUSTED: [u8; 7] = [4, 5, 6, 9, 10, 12, 13];
/// "No target": the beam saw nothing in range. That is *observed clear*, not unknown.
const NO_TARGET: u8 = 255;

/// The brain's view of the path ahead, in the current body frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Obstacle {
    /// Gap from the beak to the nearest remembered hit in the walking corridor, metres;
    /// infinity when the corridor is clear.
    pub ahead_m: f64,
    /// Which way to turn to get away: +1 left, −1 right. Toward the clearer side.
    pub away: f64,
    /// Seconds since the walking path was last observed.
    pub age_s: f64,
}

/// What a frame is paired with: the robot at (nearly) the frame's instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    /// `CLOCK_MONOTONIC`, nanoseconds — the same clock as `TofFrame::t_ns`.
    pub t_ns: u64,
    /// `[neck_pitch, head_pitch, head_yaw, head_roll]`, measured.
    pub head: [f64; 4],
    pub gravity: [f64; 3],
    pub trunk_height_m: Option<f64>,
    /// Odometry `[x, y, yaw]`.
    pub pose: [f64; 3],
}

impl Sample {
    pub fn of(state: &proto::RobotState) -> Self {
        let joint = |name: &str| {
            proto::JOINT_NAMES
                .iter()
                .position(|n| *n == name)
                .and_then(|i| state.joints.get(i).copied())
                .unwrap_or(0.0)
        };
        Self {
            t_ns: state.t_ns,
            head: [
                joint("neck_pitch"),
                joint("head_pitch"),
                joint("head_yaw"),
                joint("head_roll"),
            ],
            gravity: state.safety.gravity,
            // Zero is "no estimate" (an unconverged estimator), not a buried trunk.
            trunk_height_m: (state.odom.position[2] > 0.02).then_some(state.odom.position[2]),
            pose: [
                state.odom.position[0],
                state.odom.position[1],
                state.odom.yaw,
            ],
        }
    }
}

/// The last second of samples, to pair each frame with the one nearest its capture. The latest
/// state is up to 66 ms off a 15 Hz frame, and during a head glance that is a lot of yaw.
pub struct History(VecDeque<Sample>);

impl Default for History {
    fn default() -> Self {
        Self(VecDeque::with_capacity(HISTORY))
    }
}

/// A second at 50 Hz.
const HISTORY: usize = 50;

impl History {
    pub fn push(&mut self, sample: Sample) {
        if self.0.len() == HISTORY {
            self.0.pop_front();
        }
        self.0.push_back(sample);
    }

    pub fn nearest(&self, t_ns: u64) -> Option<Sample> {
        self.0.iter().min_by_key(|s| s.t_ns.abs_diff(t_ns)).copied()
    }
}

/// A confirmed hit, in the odometry frame.
#[derive(Debug, Clone, Copy)]
struct Hazard {
    xy: [f64; 2],
    t_s: f64,
}

/// Where the path was last observed from.
#[derive(Debug, Clone, Copy)]
struct Seen {
    t_s: f64,
    pose: [f64; 3],
}

/// Keep ray identity so two isolated short glitches from different directions
/// cannot confirm one another just because they land within the broad 8 cm
/// world-space matching radius. Multi-ray walls retain immediate confirmation.
struct ZoneHit {
    zone: usize,
    point: [f64; 3],
    sensor_range: f64,
    same_ray_frames: u8,
}

fn view_stable(a: &Sample, b: &Sample) -> bool {
    a.head.iter().zip(b.head).all(|(x,y)|(x-y).abs()<0.03)
        && a.gravity.iter().zip(b.gravity).all(|(x,y)|(x-y).abs()<0.03)
        && (a.pose[0]-b.pose[0]).hypot(a.pose[1]-b.pose[1])<0.005
        && crate::brain::wrap_angle(a.pose[2]-b.pose[2]).abs()<0.03
}

fn adjacent_zones(a: usize, b: usize) -> bool {
    a.abs_diff(b) < 64 && (a/8).abs_diff(b/8)<=1 && (a%8).abs_diff(b%8)<=1
}

/// A coherent near cluster stops forward motion immediately. Two independent
/// clear exposures on the same ray can retire it before the 1.5 s map TTL.
/// Once temporally confirmed, only measured farther returns count as clearance.
struct PendingNear {
    hazard: Hazard,
    view: Sample,
    zone: usize,
    raw_mm: i16,
    last_frame_ns: u64,
    clears: u8,
    confirmed: bool,
    isolated_run: u8,
}

pub struct Model {
    reprojector: Reprojector,
    hazards: Vec<Hazard>,
    pending_near: Vec<PendingNear>,
    /// The previous frame's hits, `[x, y, height]` in the odometry frame, for confirmation.
    previous: Vec<ZoneHit>,
    previous_view: Option<Sample>,
    previous_surface_mm: [i16; 64],
    previous_range_mm: [i16; 64],
    near_cross_zone_rejections: usize,
    pub supported_ray_releases: usize,
    seen: Option<Seen>,
    floor: Vec<[f64; 2]>,
    floor_at: Option<Seen>,
}

impl Default for Model {
    fn default() -> Self {
        Self {
            reprojector: Reprojector::alpha(),
            hazards: Vec::new(),
            pending_near: Vec::new(),
            previous: Vec::new(),
            previous_view: None,
            previous_surface_mm: [0; 64],
            previous_range_mm: [0; 64],
            near_cross_zone_rejections: 0,
            supported_ray_releases: 0,
            seen: None,
            floor: Vec::new(),
            floor_at: None,
        }
    }
}

fn secs(t_ns: u64) -> f64 {
    t_ns as f64 * 1e-9
}

/// Body frame → odometry frame.
fn to_world(pose: [f64; 3], body: [f64; 2]) -> [f64; 2] {
    let (s, c) = pose[2].sin_cos();
    [
        pose[0] + c * body[0] - s * body[1],
        pose[1] + s * body[0] + c * body[1],
    ]
}

/// Odometry frame → body frame.
fn to_body(pose: [f64; 3], world: [f64; 2]) -> [f64; 2] {
    let (s, c) = pose[2].sin_cos();
    let (dx, dy) = (world[0] - pose[0], world[1] - pose[1]);
    [c * dx + s * dy, -s * dx + c * dy]
}

impl Model {
    fn all_hazards(&self) -> impl Iterator<Item=&Hazard> {
        self.hazards.iter().chain(self.pending_near.iter().map(|p|&p.hazard))
    }
    pub fn near_cross_zone_rejections(&self) -> usize { self.near_cross_zone_rejections }
    /// Local integration seam: use the saved physical sensor calibration.
    /// Observation, confirmation, memory and avoidance rules remain upstream.
    pub fn with_reprojector(reprojector: Reprojector) -> Self {
        Self { reprojector, ..Self::default() }
    }

    /// Fold one frame in, seen from `at`.
    pub fn observe(&mut self, frame: &proto::TofFrame, at: &Sample) {
        let n = frame.distance_mm.len().min(frame.status.len());
        if n != kinematics::tof::ROWS * kinematics::tof::COLS {
            return;
        }
        let mut ranges = [None; kinematics::tof::ROWS * kinematics::tof::COLS];
        for (i, slot) in ranges.iter_mut().enumerate() {
            let mm = frame.distance_mm[i];
            if TRUSTED.contains(&frame.status[i]) && mm > 0 {
                *slot = Some(f64::from(mm) / 1000.0);
            }
        }
        let posture = Posture {
            gravity: at.gravity,
            trunk_height_m: at.trunk_height_m,
        };
        let zones = self.reprojector.project(&ranges, at.head, &posture);
        let sensor = self.reprojector.sensor_in_trunk(at.head);
        let t_s = secs(frame.t_ns);
        self.floor.clear();
        self.floor_at=Some(Seen{t_s,pose:at.pose});

        let mut forward = 0usize;
        let mut hits: Vec<ZoneHit> = Vec::new();
        for (i, zone) in zones.iter().enumerate() {
            if let Zone::Floor{point}=*zone {
                self.floor.push(to_world(at.pose,[point[0],point[1]]));
            }
            let dir = sensor.quat.rotate(self.reprojector.beams()[i]);
            let ahead = dir[0] > 0.0 && dir[1].atan2(dir[0]).abs() < FORWARD_AZ_RAD;
            // Observed means the beam came back with something to say: a range, the floor, or
            // a confident "nothing there". A failed status says nothing either way.
            let observed = !matches!(zone, Zone::Empty) || frame.status[i] == NO_TARGET;
            if ahead && observed {
                forward += 1;
            }
            if let Zone::Hit {
                point,
                range,
                height,
            } = *zone
                && height <= MAX_HEIGHT_M
                && range <= MAX_RANGE_M
            {
                let xy = to_world(at.pose, [point[0], point[1]]);
                hits.push(ZoneHit {zone:i,point:[xy[0],xy[1],height],sensor_range:range,same_ray_frames:1});
            }
        }
        // Two beams, so one stray zone sweeping past the axis during a glance does not refresh a
        // path the head is not really looking at.
        if forward >= 2 {
            self.seen = Some(Seen { t_s, pose: at.pose });
        }

        let close = |a: &[f64; 3], b: &[f64; 3]| {
            let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() <= CONFIRM_M
        };
        let stable=self.previous_view.as_ref().is_some_and(|old|view_stable(old,at));
        let recent=self.previous_view.is_some_and(|old|at.t_ns>old.t_ns && at.t_ns-old.t_ns<=200_000_000);
        let surface_mm: [i16;64] = std::array::from_fn(|i| {
            if frame.status[i] == 5 && matches!(zones[i], Zone::Floor{..}|Zone::Hit{..}) {
                frame.distance_mm[i]
            } else { 0 }
        });
        // Track the length of a continuous, depth-consistent near return on each ray.
        if recent {
            for hit in &mut hits {
                if let Some(old) = self.previous.iter().find(|old| old.zone == hit.zone
                    && old.sensor_range < 0.30 && hit.sensor_range < 0.30
                    && (old.sensor_range-hit.sensor_range).abs()<=0.035) {
                    hit.same_ray_frames = old.same_ray_frames.saturating_add(1);
                }
            }
        }
        self.near_cross_zone_rejections=0;
        self.supported_ray_releases=0;
        self.pending_near.retain_mut(|pending| {
            if t_s-pending.hazard.t_s>STALE_S { return false; }
            let zone=pending.zone;
            // Unknown or occluded rays cannot clear a nearer return. A provisional
            // ray can also clear on explicit no-target with a measured farther
            // neighbor; an already confirmed ray needs direct farther echoes.
            let beyond=pending.raw_mm.saturating_add(80);
            let measured_far=|i:usize| frame.status[i]==5 && frame.distance_mm[i]>beyond
                && matches!(zones[i],Zone::Floor{..}|Zone::Hit{..});
            let clear_neighbor=(0..64).any(|i| i!=zone && adjacent_zones(i,zone) && measured_far(i));
            let farther=view_stable(&pending.view,at) && forward>=2 && (measured_far(zone)
                || (!pending.confirmed && frame.status[zone]==NO_TARGET && clear_neighbor));
            let adjacent=frame.t_ns>pending.last_frame_ns && frame.t_ns-pending.last_frame_ns<=200_000_000;
            // A clean exposure can confirm a weaker return on the *same* farther
            // surface. Both rays must actually report depth, at a stationary view.
            // This also releases a one-frame cluster when the measured background
            // reappears, without waiting for both frames to have status 5.
            let prior=self.previous_range_mm[zone];
            let depth=surface_mm[zone];
            if stable && recent && adjacent && farther && depth>beyond && prior>beyond
                && prior.abs_diff(depth)<=(depth/12).clamp(20,50) as u16 && clear_neighbor {
                self.supported_ray_releases+=1;
                return false;
            }
            // A directly measured surface on the original ray can resolve a brief isolated
            // stop immediately if two adjacent rays saw that surface on both exposures.
            // Unknown rays and a new short return alongside it cannot supply this evidence.
            if pending.isolated_run >= 2 && stable && recent && adjacent && farther && measured_far(zone) {
                let depth = surface_mm[zone];
                let tolerance = (depth / 12).clamp(20, 50) as u16;
                let mut clear_neighbors = 0;
                let mut same_surface = false;
                let mut closer = false;
                for i in (0..64).filter(|&i| i != zone && adjacent_zones(i, zone)) {
                    closer |= TRUSTED.contains(&frame.status[i])
                        && frame.distance_mm[i] > 0 && frame.distance_mm[i] <= beyond;
                    if surface_mm[i] > beyond && self.previous_surface_mm[i] > beyond {
                        clear_neighbors += 1;
                        same_surface |= depth.abs_diff(surface_mm[i]) <= tolerance
                            && depth.abs_diff(self.previous_surface_mm[i]) <= tolerance;
                    }
                }
                // At a box edge some adjacent rays see the wall behind it. Their valid
                // farther ranges confirm clearance without having to be coplanar. For a
                // previously sustained obstacle require an earlier measured return on the
                // original ray at this same depth too (even if it had lower quality).
                let prior = self.previous_range_mm[zone];
                let prior_far = prior > beyond && prior.abs_diff(depth) <= tolerance;
                if !closer && clear_neighbors >= 2 && same_surface && (pending.isolated_run == 2 || prior_far) {
                    self.supported_ray_releases += 1;
                    return false;
                }
            }
            pending.clears=if farther && adjacent {pending.clears+1} else {u8::from(farther)};
            pending.last_frame_ns=frame.t_ns;
            pending.clears<2
        });
        for (i, hit) in hits.iter().enumerate() {
            let spatial = hits
                .iter()
                .enumerate()
                .any(|(j, other)| j != i && close(&hit.point, &other.point)
                     && (hit.sensor_range.min(other.sensor_range) >= 0.30
                         || (adjacent_zones(hit.zone, other.zone)
                             && (hit.sensor_range-other.sensor_range).abs() <= 0.035)));
            // With a stationary sensor a single ray should see a repeatable
            // depth. Accept two close measurements, or three successive ones
            // in the wider jitter band. A coherent pair in one exposure still
            // brakes immediately, including on the very first frame.
            let repeat_band = if hit.same_ray_frames >= 3 { 0.035 }
                else { (0.08 * hit.sensor_range).clamp(0.012,0.022) };
            let temporal = recent && self.previous.iter().any(|other|
                close(&hit.point,&other.point)
                && (!stable || hit.sensor_range>=0.30 || (hit.zone==other.zone
                    && (hit.sensor_range-other.sensor_range).abs()<=repeat_band)));
            let confirmed=spatial || temporal;
            if !confirmed && stable && hit.sensor_range<0.30
                && self.previous.iter().any(|other|close(&hit.point,&other.point)) {
                self.near_cross_zone_rejections+=1;
            }
            if confirmed {
                let hazard=Hazard{xy:[hit.point[0],hit.point[1]],t_s};
                if hit.sensor_range<0.30 {
                    self.pending_near.push(PendingNear{hazard,view:*at,zone:hit.zone,
                        raw_mm:frame.distance_mm[hit.zone],last_frame_ns:frame.t_ns,clears:0,confirmed:temporal,
                        isolated_run:if stable && !spatial && temporal
                            && self.previous.iter().any(|old|old.zone==hit.zone && close(&hit.point,&old.point)
                                && (hit.sensor_range-old.sensor_range).abs()<=0.035) {
                            hit.same_ray_frames
                        } else { 0 }});
                } else {
                    self.hazards.push(hazard);
                }
            }
        }
        self.previous = hits;
        self.previous_surface_mm = surface_mm;
        self.previous_range_mm = std::array::from_fn(|i| {
            let mm = frame.distance_mm[i];
            if matches!(zones[i], Zone::Floor{..}|Zone::Hit{..})
                && (matches!(frame.status[i], 5|9) || mm >= 300 && matches!(frame.status[i], 4|13)) {
                mm
            } else { 0 }
        });
        self.previous_view = Some(*at);
        self.hazards.retain(|h| t_s - h.t_s <= STALE_S);
    }

    /// Retire only the same ray's remembered near hit when the synchronized image's
    /// background is directly remeasured. Other hazards keep their normal lifetime.
    pub fn clear_returned_background(&mut self, frame:&proto::TofFrame, at:&Sample, restored:&[usize]) -> Vec<usize> {
        let mut released=Vec::new();
        if restored.is_empty() {return released}
        self.pending_near.retain(|p| {
            let i=p.zone;
            let clear=restored.contains(&i) && view_stable(&p.view,at) && frame.t_ns>p.view.t_ns
              && matches!(frame.status[i],5|9|4) && (frame.status[i]!=4 || frame.distance_mm[i]>=300)
              && frame.distance_mm[i]>p.raw_mm.saturating_add(100);
            if clear && !released.contains(&i) {released.push(i)}
            !clear
        });
        released
    }

    /// Local demo integration seam: confirmed non-floor hits around the complete
    /// body/head turning envelope, including side and rear hits seen in a glance.
    /// This uses the same paired, floor-filtered, expiring hazard memory.
    pub fn nearby_clearance(&self, at: &Sample, radius: f64) -> Option<f64> {
        let now = secs(at.t_ns);
        self.all_hazards().filter(|h| now - h.t_s <= STALE_S)
            .map(|h| { let [x,y] = to_body(at.pose,h.xy); x.hypot(y)-radius })
            .reduce(f64::min)
    }

    /// Positive, fresh floor returns reaching 50 cm beyond the current front
    /// in left/centre/right strips. No-target and invalid rays are not floor.
    pub fn roll_floor_50cm(&self, at: &Sample, front: f64) -> bool {
        self.roll_floor_clear(at, front, 0.50)
    }

    pub fn roll_floor_clear(&self, at: &Sample, front: f64, distance: f64) -> bool {
        let Some(seen)=self.floor_at else{return false};
        if secs(at.t_ns)-seen.t_s>0.25 || (at.pose[0]-seen.pose[0]).hypot(at.pose[1]-seen.pose[1])>0.03
            || (at.pose[2]-seen.pose[2]).abs()>0.1 {return false;}
        let mut strips=[false;3];
        for p in &self.floor {
            let [x,y]=to_body(at.pose,*p);
            if x>=front+distance && y.abs()<=0.18 {
                strips[if y < -0.04 {0} else if y > 0.04 {2} else {1}]=true;
            }
        }
        let blocked=self.all_hazards().any(|h| {
            let [x,y]=to_body(at.pose,h.xy);
            secs(at.t_ns)-h.t_s<=STALE_S && x>0. && x<=front+distance && y.abs()<0.18
        });
        strips.iter().all(|v|*v) && !blocked
    }

    /// The path ahead from `at`, now. `None` until the path has been observed at all.
    pub fn summary(&self, at: &Sample) -> Option<Obstacle> {
        self.summary_with_front(at, BEAK_M)
    }

    /// Integration seam: measured-pose model front, rather than fixed beak X.
    /// Confirmation, memory, corridor and stop thresholds remain unchanged.
    pub fn summary_with_front(&self, at: &Sample, front_m: f64) -> Option<Obstacle> {
        let seen = self.seen?;
        let now = secs(at.t_ns);
        let turned = crate::brain::wrap_angle(at.pose[2] - seen.pose[2]).abs() > TURNED_RAD;
        let moved = (at.pose[0] - seen.pose[0]).hypot(at.pose[1] - seen.pose[1]) > MOVED_M;
        let age_s = if turned || moved {
            f64::INFINITY
        } else {
            (now - seen.t_s).max(0.0)
        };

        let mut ahead_m = f64::INFINITY;
        // The nearest hazard on each side within a wider fan, to know which way is clearer.
        let (mut left, mut right) = (f64::INFINITY, f64::INFINITY);
        for h in self.all_hazards().filter(|h| now - h.t_s <= STALE_S) {
            let [x, y] = to_body(at.pose, h.xy);
            if x <= 0.0 {
                continue;
            }
            if y.abs() < HALF_WIDTH_M {
                ahead_m = ahead_m.min((x - front_m).max(0.0));
            }
            let d = x.hypot(y);
            if y >= 0.0 {
                left = left.min(d);
            } else {
                right = right.min(d);
            }
        }
        Some(Obstacle {
            ahead_m,
            away: if left >= right { 1.0 } else { -1.0 },
            age_s,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn upright(t_ns: u64, pose: [f64; 3]) -> Sample {
        Sample {
            t_ns,
            head: [0.0; 4],
            gravity: [0.0, 0.0, -1.0],
            trunk_height_m: None,
            pose,
        }
    }

    /// A frame where every zone says `status` at `mm`.
    fn frame(t_ns: u64, mm: i16, status: u8) -> proto::TofFrame {
        proto::TofFrame {
            seq: 0,
            at_us: 0,
            t_ns,
            rows: 8,
            cols: 8,
            distance_mm: vec![mm; 64],
            status: vec![status; 64],
        }
    }

    /// A frame of "no target" everywhere except a block of zones on the optical axis returning
    /// `mm` with a valid status — a wall patch or a chair back straight ahead.
    fn wall_ahead(t_ns: u64, mm: i16) -> proto::TofFrame {
        let mut f = frame(t_ns, 0, NO_TARGET);
        for row in 2..5 {
            for col in 3..5 {
                f.distance_mm[row * 8 + col] = mm;
                f.status[row * 8 + col] = 5;
            }
        }
        f
    }

    const MS: u64 = 1_000_000;

    #[test]
    fn stationary_near_range_requires_spatial_or_temporal_agreement() {
        let mut model=Model::default();
        let mut observe=|ms, rays:&[(usize,i16)]| {
            let at=upright(ms*MS,[0.;3]);
            let mut f=frame(at.t_ns,650,5);
            for &(zone,mm) in rays {f.distance_mm[zone]=mm;}
            model.observe(&f,&at);
            model.summary_with_front(&at,0.10).unwrap().ahead_m<=0.15
        };
        assert!(!observe(1000,&[(27,140)]));
        assert!(!observe(1060,&[(28,145)])); // a new ray in a later exposure
        assert!(!observe(1120,&[(28,170)])); // a second, inconsistent depth
        assert!(observe(1180,&[(28,146)]));  // repeated, noisy narrow obstacle
        assert!(observe(1240,&[(27,155),(28,153)]));
    }

    #[test]
    fn two_farther_measurements_can_resolve_a_stationary_near_echo() {
        let mut model=Model::default();
        let mut observe=|ms,mm,code| {
            let at=upright(ms*MS,[0.;3]);
            let mut f=wall_ahead(at.t_ns,650);
            f.distance_mm[27]=mm;f.status[27]=code;
            model.observe(&f,&at);
            model.summary_with_front(&at,0.10).unwrap().ahead_m<=0.15
        };
        assert!(!observe(1000,145,5));
        assert!(observe(1060,145,5));
        assert!(observe(1120,145,5));
        assert!(observe(1180,632,4));
        assert!(!observe(1240,644,5));
    }

    #[test]
    fn isolated_ray_requires_positive_surface_evidence_to_release_early() {
        let center = 27;
        let obs = |model: &mut Model, ms, range, code, right| {
            let mut f = wall_ahead(ms * MS, 350);
            f.distance_mm[center] = range;
            f.status[center] = code;
            f.distance_mm[center + 1] = right;
            let at = upright(f.t_ns, [0.; 3]);
            model.observe(&f, &at);
            model.summary_with_front(&at, 0.10).unwrap().ahead_m <= 0.15
        };
        for (recovered, code, right, expected_stop) in [
            (350, 5, 350, false), (350, 9, 350, true), (0, NO_TARGET, 350, true),
            (350, 5, 145, true), (550, 5, 350, true),
        ] {
            let mut model = Model::default();
            obs(&mut model, 1000, 145, 5, 350);
            assert!(obs(&mut model, 1065, 145, 5, 350));
            assert_eq!(obs(&mut model, 1130, recovered, code, right), expected_stop);
            assert_eq!(model.supported_ray_releases > 0, !expected_stop);
        }
        let mut model = Model::default();
        for t in [1000, 1065, 1130] { obs(&mut model, t, 145, 5, 350); }
        assert!(obs(&mut model, 1195, 350, 5, 350));
        assert!(!obs(&mut model, 1260, 350, 5, 350));
    }

    #[test]
    fn near_cluster_brakes_first_and_requires_two_new_far_exposures() {
        let mut model=Model::default();
        let pose=|ms| upright(ms*MS,[0.;3]);
        model.observe(&wall_ahead(1000*MS,160),&pose(1000));
        let near=|m:&Model,t| m.summary_with_front(&pose(t),0.10).unwrap().ahead_m<=0.15;
        assert!(near(&model,1000));
        model.observe(&wall_ahead(1060*MS,700),&pose(1060));
        assert!(near(&model,1060));
        model.observe(&frame(1120*MS,0,0),&pose(1120));
        model.observe(&wall_ahead(1180*MS,700),&pose(1180));
        assert!(near(&model,1180));
        model.observe(&wall_ahead(1240*MS,700),&pose(1240));
        assert!(!near(&model,1240));
    }

    #[test]
    fn nearby_guard_sees_side_and_rear_and_expires() {
        let mut model=Model::default();
        model.hazards.push(Hazard {xy:[0.,0.22],t_s:1.});
        model.hazards.push(Hazard {xy:[-0.20,0.],t_s:1.});
        let at=upright(1100*MS,[0.;3]);
        assert!((model.nearby_clearance(&at,0.18).unwrap()-0.02).abs()<1e-8);
        assert_eq!(model.nearby_clearance(&upright(3000*MS,[0.;3]),0.18),None);
    }

    #[test]
    fn nothing_seen_is_no_summary() {
        let model = Model::default();
        assert_eq!(model.summary(&upright(0, [0.0; 3])), None);
    }

    #[test]
    fn roll_requires_positive_fresh_floor_across_width_and_no_wall() {
        let at=upright(1_000_000_000,[0.;3]);
        let mut model=Model::default();
        assert!(!model.roll_floor_50cm(&at,0.1));
        model.floor_at=Some(Seen{t_s:1.,pose:[0.;3]});
        model.floor=vec![[0.599,-0.1],[0.599,0.],[0.599,0.1]];
        assert!(!model.roll_floor_50cm(&at,0.1));
        model.floor=vec![[0.60,-0.1],[0.60,0.],[0.60,0.1]];
        assert!(model.roll_floor_50cm(&at,0.1));
        model.floor.pop();assert!(!model.roll_floor_50cm(&at,0.1));
        model.floor.push([0.60,0.1]);
        assert!(!model.roll_floor_50cm(&upright(1_300_000_000,[0.;3]),0.1));
        model.hazards.push(Hazard{xy:[0.5,0.],t_s:1.});
        assert!(!model.roll_floor_50cm(&at,0.1));
    }

    #[test]
    fn roll_25cm_uses_real_floor_and_strict_obstacle_boundary() {
        let at=upright(1_000_000_000,[0.;3]);
        let mut model=Model::default();
        model.floor_at=Some(Seen{t_s:1.,pose:[0.;3]});
        model.floor=vec![[0.36,-0.1],[0.36,0.],[0.36,0.1]];
        assert!(model.roll_floor_clear(&at,0.1,0.25));
        assert!(!model.roll_floor_50cm(&at,0.1));
        model.hazards.push(Hazard{xy:[0.35,0.],t_s:1.});
        assert!(!model.roll_floor_clear(&at,0.1,0.25));
        model.hazards[0].xy[0]=0.351;
        assert!(model.roll_floor_clear(&at,0.1,0.25));
        model.floor.pop();
        assert!(!model.roll_floor_clear(&at,0.1,0.25));
    }

    /// 255 everywhere is a clear path, freshly seen — not "unknown", which is what stalled the
    /// runtime's duck in front of nothing.
    #[test]
    fn no_target_is_a_clear_path() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        model.observe(&frame(at.t_ns, 0, NO_TARGET), &at);
        let o = model.summary(&at).unwrap();
        assert_eq!(o.ahead_m, f64::INFINITY);
        assert!(o.age_s < 1e-9);
    }

    /// Failed statuses say nothing: they must neither refresh the path nor put a wall in it.
    #[test]
    fn failed_statuses_are_unknown_not_clear() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        model.observe(&frame(at.t_ns, 500, 2), &at);
        assert_eq!(model.summary(&at), None);
    }

    /// A wall half a metre ahead is in the corridor, measured from the beak.
    #[test]
    fn a_wall_ahead_is_measured_from_the_beak() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        model.observe(&wall_ahead(at.t_ns, 500), &at);
        let o = model.summary(&at).unwrap();
        assert!(
            (0.15..0.45).contains(&o.ahead_m),
            "ahead {} for a wall ~0.5 m from the head",
            o.ahead_m
        );
    }

    /// One noisy zone on its own stops nothing.
    #[test]
    fn a_lone_zone_is_not_believed() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        let mut f = frame(at.t_ns, 0, NO_TARGET);
        f.distance_mm[3 * 8 + 3] = 400;
        f.status[3 * 8 + 3] = 5;
        model.observe(&f, &at);
        assert_eq!(model.summary(&at).unwrap().ahead_m, f64::INFINITY);
    }

    /// A remembered wall gets closer as the duck walks at it, with no new frame — and a later
    /// frame that fails to see it again does not erase it.
    #[test]
    fn a_remembered_wall_gets_closer_and_survives_a_miss() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        model.observe(&wall_ahead(at.t_ns, 600), &at);
        let first = model.summary(&at).unwrap().ahead_m;

        let later = upright(1300 * MS, [0.2, 0.0, 0.0]);
        model.observe(&frame(later.t_ns, 0, NO_TARGET), &later);
        let closer = model.summary(&later).unwrap().ahead_m;
        assert!(
            (first - closer - 0.2).abs() < 0.02,
            "first {first}, after 0.2 m {closer}"
        );

        // And forgotten once it has gone unseen for longer than STALE_S.
        let much_later = upright(1000 * MS + 1600 * MS, [0.2, 0.0, 0.0]);
        model.observe(&frame(much_later.t_ns, 0, NO_TARGET), &much_later);
        assert_eq!(model.summary(&much_later).unwrap().ahead_m, f64::INFINITY);
    }

    /// Turning away invalidates what "ahead" was observed to be.
    #[test]
    fn turning_makes_the_path_unobserved() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        model.observe(&frame(at.t_ns, 0, NO_TARGET), &at);
        let turned = upright(1100 * MS, [0.0, 0.0, 0.8]);
        assert_eq!(model.summary(&turned).unwrap().age_s, f64::INFINITY);
    }

    /// The head looking hard to one side is not looking at the path.
    #[test]
    fn a_head_turned_away_does_not_refresh_the_path() {
        let mut model = Model::default();
        let mut at = upright(1000 * MS, [0.0; 3]);
        at.head[2] = 1.0;
        model.observe(&frame(at.t_ns, 0, NO_TARGET), &at);
        assert_eq!(model.summary(&at), None);
    }

    /// Something to the right means turn left.
    #[test]
    fn the_clear_side_is_away_from_the_obstacle() {
        let mut model = Model::default();
        let at = upright(1000 * MS, [0.0; 3]);
        let mut f = frame(at.t_ns, 0, NO_TARGET);
        // Columns 6 and 7 are the sensor's right (column 0 is its left).
        for row in 3..5 {
            for col in 6..8 {
                f.distance_mm[row * 8 + col] = 400;
                f.status[row * 8 + col] = 5;
            }
        }
        model.observe(&f, &at);
        assert_eq!(model.summary(&at).unwrap().away, 1.0);
    }

    #[test]
    fn frames_pair_with_the_nearest_sample() {
        let mut history = History::default();
        for k in 0..60u64 {
            history.push(upright(k * 20 * MS, [k as f64, 0.0, 0.0]));
        }
        let nearest = history.nearest(41 * 20 * MS + 3 * MS).unwrap();
        assert_eq!(nearest.pose[0], 41.0);
    }
}
