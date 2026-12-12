//! Persistent stand/SOMA control, inside the motor-owning daemon.
//!
//! No device handle, thread, pipe, socket, service restart, torque operation or
//! browser heartbeat exists here. Discrete requests change the active policy;
//! clip completion and ordinary cancellation blend back to the stand expert.
use crate::policy::{Net, Policy, PolicyError, PolicyPaths};
use crate::{Command, DEFAULT_POSITION, NUM_JOINTS, Observation, Sensors};
use serde::{Deserialize, Serialize};
use std::path::Path;

const SLOTS: [usize; 14] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 12, 13, 14];
const LOW: [f64; 15] = [
    -25., -22., -90., -90., -90., -90., -90., -170., -25., -5., -30., -22., -90., -90., -90.,
];
const HIGH: [f64; 15] = [
    30., 22., 90., 90., 90., 60., 90., 170., 25., 30., 25., 22., 90., 90., 90.,
];

#[derive(Deserialize)]
pub struct Reference {
    pub time: Vec<f64>,
    pub q: Vec<[f64; 14]>,
    pub home: [f64; 14],
}
impl Reference {
    fn validate(&self) -> Result<(), String> {
        if self.time.len() < 2
            || self.time.len() != self.q.len()
            || self.time[0] != 0.
            || self
                .time
                .windows(2)
                .any(|w| !w[1].is_finite() || w[1] <= w[0])
            || self
                .q
                .iter()
                .flatten()
                .chain(self.home.iter())
                .any(|v| !v.is_finite())
        {
            return Err("invalid SOMA reference".into());
        }
        Ok(())
    }
    fn duration(&self) -> f64 {
        *self.time.last().unwrap()
    }
    fn sample(&self, t: f64) -> [f64; 14] {
        let end = self
            .time
            .partition_point(|v| *v <= t)
            .min(self.time.len() - 1)
            .max(1);
        let a = end - 1;
        let u = ((t - self.time[a]) / (self.time[end] - self.time[a])).clamp(0., 1.);
        std::array::from_fn(|j| self.q[a][j] + u * (self.q[end][j] - self.q[a][j]))
    }
}

struct Actor {
    policy: Policy,
    previous: [f32; 14],
    home: [f64; 15],
}
impl Actor {
    fn load(path: &Path, home: [f64; 14]) -> Result<Self, String> {
        let policy = Policy::load(
            &PolicyPaths {
                walk: path.into(),
                ..Default::default()
            },
            0.05,
        )
        .map_err(|e| e.to_string())?;
        let mut full = DEFAULT_POSITION;
        for j in 0..14 {
            full[SLOTS[j]] = home[j]
        }
        Ok(Self {
            policy,
            previous: [0.; 14],
            home: full,
        })
    }
    fn infer(&mut self, s: &Sensors, command: Command) -> Result<[f32; 14], PolicyError> {
        let obs = Observation::build(
            &s.imu,
            &s.positions,
            &s.velocities,
            &self.home,
            &self.previous,
            &command,
        );
        let action = self.policy.infer(&obs, Net::Walk)?;
        if action.iter().any(|v| !v.is_finite()) {
            return Err(PolicyError::Inference("nonfinite SOMA action".into()));
        }
        self.previous = action;
        Ok(action)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Motion {
    Bow,
    Step,
}
impl Motion {
    fn index(self) -> usize {
        if self == Self::Bow { 0 } else { 1 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    Stand,
    Enter,
    Playing,
    Return,
}

#[derive(Deserialize)]
struct Bundle {
    blend_seconds: f64,
    step_weight: f64,
    stand_home: Option<[f64; 14]>,
    #[serde(default = "limits_enabled")]
    experimental_limits: bool,
    #[serde(default = "limits_enabled")]
    advance_during_entry: bool,
    #[serde(default = "one")]
    motion_alpha: f64,
    #[serde(default = "one")]
    head_alpha: f64,
    #[serde(default = "one")]
    bow_weight: f64,
    #[serde(default = "one")]
    step_early_weight: f64,
    #[serde(default = "early_ramp_start")]
    step_ramp_start: f64,
    #[serde(default)]
    step_start: f64,
}
fn one() -> f64 { 1. }
fn early_ramp_start() -> f64 { 7. }
fn limits_enabled() -> bool {
    true
}

#[derive(Serialize)]
pub struct Output {
    pub targets: [f64; NUM_JOINTS],
    pub phase: Phase,
    pub elapsed: f64,
    pub selected: Option<Motion>,
    pub next_phase: Phase,
    pub next_elapsed: f64,
    pub next_selected: Option<Motion>,
    pub limited_joints: Vec<usize>,
    pub gain: u16,
    pub telemetry: duck_ipc_proto::SomaTelemetry,
}

pub struct Controller {
    stand: Actor,
    clips: [Actor; 2],
    references: [Reference; 2],
    phase: Phase,
    selected: Option<Motion>,
    elapsed: f64,
    blend_elapsed: f64,
    blend_seconds: f64,
    weight: f64,
    return_weight: f64,
    previous: Option<[f64; 15]>,
    queued: Option<Motion>,
    step_weight: f64,
    experimental_limits: bool,
    advance_during_entry: bool,
    motion_alpha: f64,
    head_alpha: f64,
    bow_weight: f64,
    step_early_weight: f64,
    step_ramp_start: f64,
    step_start: f64,
}

impl Controller {
    pub fn load(folder: &Path) -> Result<Self, String> {
        let read = |name: &str| std::fs::read(folder.join(name)).map_err(|e| e.to_string());
        let config: Bundle =
            serde_json::from_slice(&read("bundle.json")?).map_err(|e| e.to_string())?;
        if !config.blend_seconds.is_finite()
            || !(0.1..=5.).contains(&config.blend_seconds)
            || !config.step_weight.is_finite()
            || !(0.01..=1.).contains(&config.step_weight)
            || ![config.motion_alpha, config.head_alpha, config.bow_weight, config.step_early_weight]
                .iter().all(|x| x.is_finite() && (0.05..=1.).contains(x))
            || !config.step_ramp_start.is_finite()
            || !(0.0..=17.0).contains(&config.step_ramp_start)
        {
            return Err("invalid blend settings".into());
        }
        let bow: Reference =
            serde_json::from_slice(&read("bow/reference.json")?).map_err(|e| e.to_string())?;
        let step: Reference =
            serde_json::from_slice(&read("step/reference.json")?).map_err(|e| e.to_string())?;
        bow.validate()?;
        step.validate()?;
        if !config.step_start.is_finite() || config.step_start < 0. || config.step_start >= step.duration() {
            return Err("invalid step start phase".into());
        }
        let stand_home = config.stand_home.unwrap_or(bow.home);
        if stand_home.iter().any(|v| !v.is_finite()) {
            return Err("invalid stand home".into());
        }
        let stand = Actor::load(&folder.join("stand.onnx"), stand_home)?;
        let clips = [
            Actor::load(&folder.join("bow/policy.onnx"), bow.home)?,
            Actor::load(&folder.join("step/policy.onnx"), step.home)?,
        ];
        Ok(Self {
            stand,
            clips,
            references: [bow, step],
            phase: Phase::Stand,
            selected: None,
            elapsed: 0.,
            blend_elapsed: 0.,
            blend_seconds: config.blend_seconds,
            weight: 0.,
            return_weight: 0.,
            previous: None,
            queued: None,
            step_weight: config.step_weight,
            experimental_limits: config.experimental_limits,
            advance_during_entry: config.advance_during_entry,
            motion_alpha: config.motion_alpha,
            head_alpha: config.head_alpha,
            bow_weight: config.bow_weight,
            step_early_weight: config.step_early_weight,
            step_ramp_start: config.step_ramp_start,
            step_start: config.step_start,
        })
    }
    pub fn phase(&self) -> Phase {
        self.phase
    }
    pub fn selected(&self) -> Option<Motion> {
        self.selected
    }
    pub fn busy(&self) -> bool {
        self.phase != Phase::Stand
    }
    pub fn reset(&mut self) {
        self.phase = Phase::Stand;
        self.selected = None;
        self.elapsed = 0.;
        self.previous = None;
        self.queued = None;
        self.weight = 0.;
        self.stand.previous = [0.; 14];
        for actor in &mut self.clips {
            actor.previous = [0.; 14]
        }
    }
    pub fn request(&mut self, motion: Motion) {
        if self.phase != Phase::Stand {
            self.queued = Some(motion);
            self.cancel();
            return;
        }
        self.selected = Some(motion);
        self.clips[motion.index()].previous = [0.; 14];
        self.elapsed = if motion == Motion::Step { self.step_start } else { 0. };
        self.blend_elapsed = 0.;
        self.weight = 0.;
        self.phase = Phase::Enter;
    }
    pub fn stop(&mut self) {
        self.queued = None;
        self.cancel()
    }
    fn cancel(&mut self) {
        if !matches!(self.phase, Phase::Stand | Phase::Return) {
            self.phase = Phase::Return;
            self.blend_elapsed = 0.;
            self.return_weight = self.weight;
            self.stand.previous = [0.; 14];
        }
    }
    pub fn tick(&mut self, s: &Sensors, dt: f64) -> Result<Output, PolicyError> {
        let started = std::time::Instant::now();
        if !dt.is_finite()
            || dt <= 0.
            || s.positions
                .iter()
                .chain(s.velocities.iter())
                .chain(s.imu.gravity.iter())
                .chain(s.imu.gyro.iter())
                .any(|v| !v.is_finite())
        {
            return Err(PolicyError::Inference(
                "invalid SOMA observation/time".into(),
            ));
        }
        if dt > 0.1 {
            self.stop()
        }
        let dt = dt.min(0.02);
        let reported_phase = self.phase;
        let reported_selected = self.selected;
        let elapsed = self.elapsed;
        let stand_action = self.stand.infer(s, Command::default())?;
        let stand: [f64; 14] =
            std::array::from_fn(|j| self.stand.home[SLOTS[j]] + stand_action[j] as f64);
        let mut reference_q = std::array::from_fn(|j| self.stand.home[SLOTS[j]]);
        let mut raw_action = stand_action;
        let mut desired = stand;
        if self.phase != Phase::Stand {
            let motion = self.selected.unwrap();
            let index = motion.index();
            let reference = &self.references[index];
            let phase = (self.elapsed / reference.duration()).clamp(0., 1.);
            let theta = std::f64::consts::PI * phase;
            let action = self.clips[index].infer(
                s,
                Command {
                    twist: [theta.cos(), theta.sin(), phase],
                    ..Default::default()
                },
            )?;
            reference_q = reference.sample(self.elapsed);
            raw_action = action;
            let amplitude = if motion == Motion::Step {
                self.step_weight
            } else {
                1.
            };
            let target: [f64; 14] = std::array::from_fn(|j| {
                stand[j] + amplitude * (reference_q[j] + 0.25 * action[j] as f64 - stand[j])
            });
            match self.phase {
                Phase::Enter => {
                    self.blend_elapsed += dt;
                    let u = (self.blend_elapsed / self.blend_seconds).min(1.);
                    self.weight = u * u * (3. - 2. * u);
                    if self.advance_during_entry {
                        self.elapsed += dt;
                    }
                    if u >= 1. {
                        self.phase = Phase::Playing
                    }
                }
                Phase::Return => {
                    self.blend_elapsed += dt;
                    let u = (self.blend_elapsed / self.blend_seconds).min(1.);
                    self.weight = self.return_weight * (1. - u * u * (3. - 2. * u));
                    if u >= 1. {
                        self.phase = Phase::Stand
                    }
                }
                Phase::Playing => {
                    self.weight = 1.;
                    self.elapsed = (self.elapsed + dt).min(reference.duration());
                }
                Phase::Stand => {}
            }
            for j in 0..14 {
                desired[j] = stand[j] + self.weight * (target[j] - stand[j])
            }
            if self.phase == Phase::Playing && self.elapsed >= reference.duration() {
                self.cancel()
            }
            if self.phase == Phase::Stand {
                if let Some(queued) = self.queued.take() {
                    self.request(queued)
                }
            }
        }
        let initial = self.previous.is_none();
        let outside = if initial {
            SLOTS
                .into_iter()
                .filter(|j| {
                    s.positions[*j] < LOW[*j].to_radians()
                        || s.positions[*j] > HIGH[*j].to_radians()
                })
                .collect()
        } else {
            vec![]
        };
        let previous = self.previous.unwrap_or(s.positions);
        let mut targets = s.positions;
        let mut limited = vec![];
        // Raw neural outputs remain the next observation's action history.
        // Only the final servo target is smoothed; the GPU transfer rehearsal
        // applies the same recurrence, phase weights, and 50 Hz timing.
        let active = reported_phase != Phase::Stand;
        let shaping_weight = if !active { 1. } else if reported_selected == Some(Motion::Bow) {
            self.bow_weight
        } else {
            let u = ((elapsed - self.step_ramp_start) / 2.).clamp(0., 1.);
            self.step_early_weight + (1. - self.step_early_weight) * u * u * (3. - 2. * u)
        };
        let filter_alpha = if active { self.motion_alpha } else { 1. };
        let head_filter_alpha = if active { filter_alpha * self.head_alpha } else { 1. };
        for j in 0..14 {
            let slot = SLOTS[j];
            let shaped = stand[j] + shaping_weight * (desired[j] - stand[j]);
            let alpha = if (5..9).contains(&j) { head_filter_alpha } else { filter_alpha };
            desired[j] = previous[slot] + alpha * (shaped - previous[slot]);
            let target = if self.experimental_limits {
                desired[j]
                    .clamp(LOW[slot].to_radians(), HIGH[slot].to_radians())
                    .clamp(previous[slot] - 0.12, previous[slot] + 0.12)
            } else {
                desired[j]
            };
            if (target - desired[j]).abs() > 1e-7 {
                limited.push(slot)
            }
            targets[slot] = target;
        }
        self.previous = Some(targets);
        let telemetry = duck_ipc_proto::SomaTelemetry {
            gyro: s.imu.gyro,
            joint_velocities: s.velocities,
            joint_current_ma: s.currents_ma,
            phase: format!("{reported_phase:?}").to_lowercase(),
            clip: reported_selected.map(|m| format!("{m:?}").to_lowercase()),
            elapsed,
            blend_weight: self.weight
                * if self.selected == Some(Motion::Step) {
                    self.step_weight
                } else {
                    1.
                },
            reference_q,
            raw_action,
            limited_joints: limited.clone(),
            start_outside_envelope: outside,
            inference_ms: started.elapsed().as_secs_f64() * 1000.,
            shaping_weight,
            filter_alpha,
            head_filter_alpha,
        };
        Ok(Output {
            targets,
            phase: reported_phase,
            selected: reported_selected,
            elapsed,
            next_phase: self.phase,
            next_elapsed: self.elapsed,
            next_selected: self.selected,
            limited_joints: limited,
            gain: 6,
            telemetry,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn malformed_reference_is_rejected() {
        assert!(
            Reference {
                time: vec![0., 0.],
                q: vec![[0.; 14]; 2],
                home: [0.; 14]
            }
            .validate()
            .is_err()
        );
        assert!(
            Reference {
                time: vec![0., 1.],
                q: vec![[f64::NAN; 14]; 2],
                home: [0.; 14]
            }
            .validate()
            .is_err()
        );
    }
    #[test]
    fn interpolation_clamps_at_end() {
        let r = Reference {
            time: vec![0., 1.],
            q: vec![[0.; 14], [2.; 14]],
            home: [0.; 14],
        };
        r.validate().unwrap();
        assert_eq!(r.sample(0.25), [0.5; 14]);
        assert_eq!(r.sample(9.), [2.; 14]);
    }
}
