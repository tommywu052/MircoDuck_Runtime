//! Turning sensors and a command into joint targets — and scheduling the skills.
//!
//! Everything here is pure computation between [`duck_control::io::RobotIo::read`] and the
//! safety layer's `apply`. It holds no IO handle — by construction it cannot command a
//! motor, only propose targets.
//!
//! The tick, in order:
//!
//! ```text
//! skill windows ← advance / expire (roulade window, kick timer, ground-pick phase, sit↔stand rise)
//! command      ← the caller's smoothed command, re-encoded for the active skill
//! net          ← roulade > kick > ground pick > sit/rise > stand-by-magnitude > walk
//! action       ← ONNX
//! targets      ← home pose + action_scale × action
//! filters      ← optional first-order low-pass on head and legs
//! ```
//!
//! The priority chain and every numeric default come from `microduck_runtime`'s
//! `control_step`, which this replaces. Two of its subtleties are worth naming because they
//! are easy to "fix" by accident:
//!
//!  - **A kick window runs at standing tuning.** The kick's observation carries an all-zero
//!    command, and in the prototype the standing transition fires on exactly that — so a
//!    kick runs at `standing_action_scale` and the softened standing gain. Kept, because
//!    the kicks were tuned against it.
//!  - **The sitstand *rise* also runs at the standing gain** (its command is all-zero),
//!    while the *sit* does not (its posture flag makes the twist magnitude 1). Same
//!    mechanism, same reason.
//!
//! One deliberate divergence: the prototype tracks the standing action scale by
//! saving/restoring `action_scale` on transitions, which can leave a stale value behind
//! after a sit→stand cycle until the next walk. Here scale and gain are recomputed from
//! the active state every tick — same values on every path that matters, no leftovers.

use duck_control::model::{DEFAULT_POSITION, NUM_JOINTS};
use duck_control::obs::{ACTION_LEN, Command, Observation};
use duck_control::policy::{Net, Policy, PolicyError};

/// Joint indices the head low-pass covers: neck_pitch, head_pitch, head_yaw, head_roll.
const HEAD_JOINTS: std::ops::Range<usize> = 5..9;

/// The ground pick hands back at this fraction of its cycle — the prototype's cutoff.
const GROUND_PICK_END_PHASE: f64 = 0.7;

/// How long the sitstand network rises (posture flag 0) before the main policy takes over.
/// 1 s is enough on the robot — velstand owns the tail of the rise fine.
const RISE_SECS: f64 = 1.0;

/// How recently a roulade request must have arrived, at the end of a roll, for another to
/// chain. The prototype chains on "X still held at the window boundary"; here the client
/// holds the button by re-sending the request every tick, so "held" is "a request landed
/// within the last few ticks". 150 ms is seven ticks — generous against a dropped packet,
/// far too short to mistake a fresh press for a hold.
const ROULADE_CHAIN_WINDOW: f64 = 0.15;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    /// Scales raw policy output before it becomes a joint offset. The prototype's current
    /// alpha default.
    pub action_scale: f64,
    /// The standing policy is trained to be applied whole.
    pub standing_action_scale: f64,
    /// Standing runs softer, at this fraction of the running gain. `--standing-kp-ratio`.
    pub standing_gain_ratio: f64,
    pub gain: u16,
    /// First-order low-pass on the head joints. `None` is no filtering. The alpha policies
    /// are trained with 0.5 — it must match training or transfer degrades.
    pub head_lowpass: Option<f64>,
    /// Same, for the ten leg joints. Trained with 0.7.
    pub legs_lowpass: Option<f64>,
}

impl Default for Tuning {
    fn default() -> Self {
        Self {
            action_scale: 0.9,
            standing_action_scale: 1.0,
            standing_gain_ratio: 0.8,
            gain: 200,
            head_lowpass: Some(0.5),
            legs_lowpass: Some(0.7),
        }
    }
}

/// The scripted-skill numbers, resolved per mode by `params`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkillTuning {
    /// One ground-pick cycle, seconds.
    pub ground_pick_period: f64,
    pub ground_pick_action_scale: f64,
    /// Gain multiplier while the pick runs.
    pub ground_pick_gain_ratio: f64,
    /// How long a kick window stays on the kick network, seconds.
    pub kick_duration: f64,
    /// One roulade — one forward roll, seconds. The prototype's measured single-roll time.
    pub roulade_duration: f64,
    /// Action scale while a roulade runs.
    pub roulade_action_scale: f64,
    /// Gain multiplier while a roulade runs.
    pub roulade_gain_ratio: f64,
}

impl Default for SkillTuning {
    fn default() -> Self {
        Self {
            ground_pick_period: 4.0,
            ground_pick_action_scale: 1.0,
            ground_pick_gain_ratio: 1.0,
            kick_duration: 0.5,
            roulade_duration: 1.0,
            roulade_action_scale: 1.0,
            roulade_gain_ratio: 1.0,
        }
    }
}

/// One tick's worth of decisions, for the caller to act on and report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    pub targets: [f64; NUM_JOINTS],
    /// Which network drove, as the wire label: `walk`, `stand`, `ground_pick`, `kick_left`,
    /// `kick_right`, `sit`, `rise`.
    pub label: &'static str,
    /// What the gain should be for this tick.
    pub gain: u16,
    /// A scripted move is mid-flight — the robot is moving regardless of the twist, so
    /// restarting the daemon now would put it on the floor.
    pub busy: bool,
}

/// Where the robot is in the sit↔stand cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Sit {
    Up,
    /// The sitstand network holds the seat (posture flag 1).
    Sitting,
    /// The sitstand network rises (posture flag 0) for the remaining seconds, then the
    /// main policy takes over.
    Rising {
        remaining: f64,
    },
}

/// Loading a clip is a capability, not ownership of the walking controller.
/// Both experts keep fresh observation histories during a powered handoff.
#[derive(Clone, Copy, Debug, PartialEq)]
enum SomaRoute {
    Native,
    Prepare {
        elapsed: f64,
        motion: duck_control::soma::Motion,
    },
    Motion,
    Release {
        elapsed: f64,
        from_weight: f64,
    },
}
const SOMA_HANDOFF_SECONDS: f64 = 1.0;
fn smooth_handoff(elapsed: f64) -> f64 {
    let u = (elapsed / SOMA_HANDOFF_SECONDS).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

#[path = "vertical_hop.rs"]
pub mod vertical_hop;

pub struct Controller {
    vertical_hop: Option<vertical_hop::Trial>,
    march: Option<crate::march::March>,
    pub march_odometry: Option<[f64;3]>,
    headstand: Option<crate::headstand::Headstand>,
    replica_hop: Option<crate::replica_hop::Hop>,
    tumble_policy: Option<Policy>,
    tumble: Option<crate::tumble::Tumble>,
    quiet_stand_ticks: u8,
    scoot: Option<Policy>,
    pub trial: crate::seated_trial::Trial,
    pub trial_input: (u16, f64, bool, [f64;3], [f64;3]),
    catch: Option<crate::flamingo_catch::Catch>,
    home: [f64; NUM_JOINTS],
    /// Loaded once before control starts. Enabled only in the explicit offline SOMA
    /// candidate configuration; unrelated production modes keep their original path.
    soma: Option<duck_control::soma::Controller>,
    soma_telemetry: Option<duck_ipc_proto::SomaTelemetry>,
    soma_route: SomaRoute,
    soma_weight: f64,
    soma_pending: Option<duck_control::soma::Motion>,
    policy: Policy,
    tuning: Tuning,
    skills: SkillTuning,
    /// Raw previous policy output, which the observation feeds back. Raw, not scaled: the
    /// policy was trained observing its own output, not the actuator command derived from
    /// it. Shared across every network, as the prototype shares it.
    last_action: [f32; ACTION_LEN],
    /// Previous filtered targets, kept only for the low-pass. `None` until the first tick,
    /// so the filter starts from reality rather than dragging up from zero.
    previous: Option<[f64; NUM_JOINTS]>,
    /// Ground-pick phase, 0..[`GROUND_PICK_END_PHASE`]. `None` when inactive.
    ground_pick: Option<f64>,
    /// An active kick window: which leg, and seconds remaining.
    kick: Option<(bool, f64)>,
    /// An active roulade: seconds remaining in the current roll.
    roulade: Option<f64>,
    /// Seconds since a roulade request would still count as "the button is held" — counts
    /// down every tick, refreshed by each request that arrives while a roll runs. At the
    /// end of a roll, positive means chain another.
    roulade_chain: f64,
    sit: Sit,
}

impl Controller {
    pub fn new(policy: Policy, tuning: Tuning, skills: SkillTuning) -> Self {
        Self {
            march: None,
            march_odometry: None,
            headstand: None,
            replica_hop: None,
            vertical_hop: None,
            tumble_policy: None,
            tumble: None,
            quiet_stand_ticks: 0,
            scoot: None,
            trial: Default::default(),
            trial_input: (1,0.,false,[0.;3],[0.;3]),
            home: DEFAULT_POSITION,
            soma: None,
            soma_telemetry: None,
            soma_route: SomaRoute::Native,
            soma_weight: 0.0,
            soma_pending: None,
            catch: crate::flamingo_catch::Catch::load(),
            policy,
            tuning,
            skills,
            last_action: [0.0; ACTION_LEN],
            previous: None,
            ground_pick: None,
            kick: None,
            roulade: None,
            roulade_chain: 0.0,
            sit: Sit::Up,
        }
    }

    /// Reset the feedback state.
    ///
    /// Called when the policy is re-enabled, so a robot that sat disabled for a minute does
    /// not resume with a stale action in its observation and a filter anchored to wherever
    /// it was before.
    pub fn reset(&mut self) {
        self.clear_tumble();
        self.reset_seated_trial();
        self.clear_catch();
        self.soma_route = SomaRoute::Native;
        self.soma_weight = 0.0;
        self.soma_pending = None;
        self.soma_telemetry = None;
        if let Some(soma) = self.soma.as_mut() {
            soma.reset();
        }
        self.last_action = [0.0; ACTION_LEN];
        self.previous = None;
    }

    pub fn catch_timing(&self) -> Option<[i32; 4]> {
        self.catch.as_ref()?.last_phase
    }
    pub fn clear_catch(&mut self) {
        if let Some(c) = &mut self.catch {
            c.reset();
        }
    }
    pub fn lower_catch(&mut self) {
        if let Some(c) = &mut self.catch {
            c.lower();
        }
    }
    pub fn in_catch(&self) -> bool {
        self.catch.as_ref().is_some_and(|c| c.active())
    }
    pub fn start_catch(&mut self) -> Result<(), &'static str> {
        if self.busy() || self.is_sitting() || self.previous.is_none() {
            return Err("stand first");
        }
        self.catch
            .as_mut()
            .ok_or("Flamingo is not loaded")?
            .start(self.last_action)
    }
    pub fn has_sitstand(&self) -> bool {
        self.policy.has_sitstand()
    }

    pub fn load_replica_hop(&mut self,path:&std::path::Path)->Result<(),String>{
        self.replica_hop=Some(crate::replica_hop::Hop::load(path).map_err(|e|e.to_string())?);
        crate::replica_hop::LOADED.store(true,std::sync::atomic::Ordering::Relaxed);Ok(())
    }
    pub fn load_replica_hop_c1(&mut self,path:&std::path::Path)->Result<(),String>{
        self.replica_hop.as_mut().ok_or("original hop must be loaded first")?.load_c1(path).map_err(|e|e.to_string())
    }
    pub fn load_replica_hop_c7(&mut self,path:&std::path::Path)->Result<(),String>{
        self.replica_hop.as_mut().ok_or("original hop must be loaded first")?.load_c7(path).map_err(|e|e.to_string())
    }
    pub fn hop_active(&self)->bool{self.vertical_hop.is_some() || self.replica_hop.as_ref().is_some_and(|h|h.active())}
    pub fn clear_hop(&mut self){self.vertical_hop=None;if let Some(h)=self.replica_hop.as_mut(){h.clear();}}
    pub fn start_vertical_hop(&mut self)->Result<(),&'static str>{
        if !vertical_hop::enabled() || self.tuning.gain != 6 || !self.policy.has_standing() {
            return Err("vertical hop requires the configured P6 standing policy");
        }
        if self.busy() || self.is_sitting() || self.quiet_stand_ticks<13 {return Err("stand still first");}
        self.vertical_hop=Some(vertical_hop::Trial::new(self.previous.ok_or("missing standing targets")?));
        self.quiet_stand_ticks=0;
        Ok(())
    }
    pub fn start_hop(&mut self,c1:bool,c7:bool)->Result<(),&'static str>{
        if self.busy() || self.is_sitting() || self.quiet_stand_ticks<13{return Err("stand still first");}
        self.replica_hop.as_mut().ok_or("replica hop not loaded")?.start(c1,c7)
    }
    pub fn load_headstand(&mut self, dir: &std::path::Path) -> Result<(), String> {
        if !self.policy.has_standing() || !self.policy.has_roulade() || self.tuning.gain != 6 { return Err("headstand requires Stand, Roulade and HD1910 P6".into()); }
        self.headstand = Some(crate::headstand::Headstand::load(dir).map_err(|e| e.to_string())?);
        crate::headstand::LOADED.store(true, std::sync::atomic::Ordering::Relaxed);
        Ok(())
    }
    pub fn headstand_active(&self) -> bool { self.headstand.as_ref().is_some_and(|h| h.active()) }
    pub fn observe_headstand_support(&mut self, s: &duck_control::Sensors, ns: u64, imu_fresh: bool) {
        if let Some(h) = self.headstand.as_mut() {
            h.observe_support(ns, s.imu.gravity, s.imu.gyro, &s.positions, imu_fresh);
        }
    }
    pub fn headstand_end(&self) -> Option<&'static str> { self.headstand.as_ref()?.end_reason() }
    pub fn clear_headstand(&mut self) { if let Some(h) = self.headstand.as_mut() { h.clear(); } }
    pub fn start_headstand(&mut self, brake: bool, crown: bool, sustain: bool, capture: bool) -> Result<(), &'static str> {
        if self.busy() || self.is_sitting() || self.quiet_stand_ticks < 13 { return Err("stand still first"); }
        let skill = self.headstand.as_mut().ok_or("headstand not loaded")?;
        if capture { skill.start_capture()?; } else if sustain { skill.start_sustain(); } else { skill.start(brake,crown); }
        self.quiet_stand_ticks = 0;
        Ok(())
    }
    pub fn load_march(&mut self,path:&std::path::Path)->Result<(),String> {
        self.march=Some(crate::march::March::load(path).map_err(|e|e.to_string())?);
        crate::march::LOADED.store(true,std::sync::atomic::Ordering::Relaxed);Ok(())
    }
    pub fn march_active(&self)->bool {self.march.as_ref().is_some_and(|m|m.active)}
    pub fn march_feedback(&self)->Option<[f32;3]> {self.march.as_ref().filter(|m| m.active).map(|m|m.feedback())}
    pub fn clear_march(&mut self) {if let Some(m)=self.march.as_mut(){m.clear();}}
    pub fn start_march(&mut self)->Result<(),&'static str> {
        if self.march.is_none(){return Err("march not loaded");}
        if self.busy()||self.is_sitting()||self.quiet_stand_ticks<13{return Err("stand still first");}
        let from=self.previous.ok_or("wait for standing targets")?;
        self.quiet_stand_ticks=0;
        self.march.as_mut().unwrap().start(from,self.last_action);Ok(())
    }
    pub fn load_tumble(&mut self, path: std::path::PathBuf) -> Result<(), String> {
        if !self.policy.has_standing() { return Err("Tumble requires the configured Stand policy".into()); }
        let paths = duck_control::policy::PolicyPaths { walk: path, ..Default::default() };
        self.tumble_policy = Some(Policy::load(&paths, 0.).map_err(|e| e.to_string())?);
        crate::tumble::LOADED.store(true, std::sync::atomic::Ordering::Relaxed);
        Ok(())
    }
    pub fn clear_tumble(&mut self) {
        self.clear_hop();
        self.clear_headstand();
        self.clear_march();
        self.tumble = None;
        self.quiet_stand_ticks = 0;
    }
    pub fn start_tumble(&mut self) -> Result<(), &'static str> {
        if self.tumble_policy.is_none() { return Err("Tumble is not loaded"); }
        if self.busy() || self.is_sitting() || self.quiet_stand_ticks < 13 { return Err("stand still first"); }
        self.quiet_stand_ticks = 0;
        self.tumble = Some(Default::default());
        Ok(())
    }
    pub fn load_seated_trial(&mut self, path: std::path::PathBuf) -> Result<(), String> {
        let turn=path.with_file_name("turn.onnx");let rear=path.with_file_name("reverse.onnx");
        let paths = duck_control::policy::PolicyPaths { walk:path, stand:Some(turn), sitstand:Some(rear), ..Default::default() };
        self.scoot = Some(Policy::load(&paths, 0.).map_err(|e| e.to_string())?);
        crate::seated_trial::LOADED.store(true, std::sync::atomic::Ordering::Relaxed);
        Ok(())
    }
    pub fn reset_seated_trial(&mut self) {
        self.trial = Default::default();
    }
    pub fn set_home(&mut self, home: [f64; NUM_JOINTS]) {
        self.home = home;
    }

    pub fn load_soma(&mut self, folder: &std::path::Path) -> Result<(), String> {
        self.soma = Some(duck_control::soma::Controller::load(folder)?);
        Ok(())
    }

    pub fn soma_telemetry(&self) -> Option<duck_ipc_proto::SomaTelemetry> {
        self.soma_telemetry.clone()
    }

    pub fn request_soma(
        &mut self,
        motion: Option<duck_control::soma::Motion>,
    ) -> Result<(), &'static str> {
        if self.sit != Sit::Up {
            return Err("finish standing up before a SOMA motion");
        }
        if self.hop_active() || self.headstand_active() || self.march_active() || self.in_catch() || self.tumble.is_some()
            || self.ground_pick.is_some()
            || self.kick.is_some()
            || self.roulade.is_some()
        {
            return Err("finish the active skill before a SOMA motion");
        }
        let soma = self.soma.as_mut().ok_or("SOMA bundle not loaded")?;
        match (self.soma_route, motion) {
            (SomaRoute::Native, Some(motion)) => {
                soma.reset();
                self.soma_route = SomaRoute::Prepare {
                    elapsed: 0.0,
                    motion,
                };
            }
            (SomaRoute::Prepare { elapsed, .. }, Some(motion)) => {
                self.soma_route = SomaRoute::Prepare { elapsed, motion };
            }
            (SomaRoute::Prepare { .. }, None) => {
                self.soma_pending = None;
                self.soma_route = SomaRoute::Release {
                    elapsed: 0.0,
                    from_weight: self.soma_weight,
                };
            }
            (SomaRoute::Motion, Some(m)) => soma.request(m),
            (SomaRoute::Motion, None) => {
                self.soma_pending = None;
                soma.stop();
            }
            (SomaRoute::Release { .. }, next) => self.soma_pending = next,
            (SomaRoute::Native, None) => {}
        }
        Ok(())
    }

    fn soma_active(&self) -> bool {
        self.soma_route != SomaRoute::Native
    }

    pub fn is_sitting(&self) -> bool {
        self.sit == Sit::Sitting
    }

    /// A scripted move is mid-flight. Sitting itself is not busy — a seated robot is
    /// parked, not travelling.
    pub fn busy(&self) -> bool {
        self.hop_active() || self.headstand_active() || self.march_active() || self.tumble.is_some() || self.trial.active() || self.in_catch()
            || self.soma_active()
            || self.ground_pick.is_some()
            || self.kick.is_some()
            || self.roulade.is_some()
            || matches!(self.sit, Sit::Rising { .. })
    }

    /// Start a one-shot ground pick. The prototype gates the trigger on nothing but the
    /// network existing and the move not already running — a pick can even preempt a kick's
    /// tail, and that stays as it was.
    pub fn start_ground_pick(&mut self) -> Result<(), &'static str> {
        if self.hop_active() || self.headstand_active() || self.march_active() || self.tumble.is_some() { return Err("an exclusive skill is running"); }
        if self.trial.active() {return Err("release the joystick and wait for sitting hold");}
        if self.soma_active() {
            return Err("SOMA is returning control; retry after the handoff");
        }
        if !self.policy.has_ground_pick() {
            return Err("no ground-pick policy loaded");
        }
        if self.ground_pick.is_some() {
            return Err("ground pick already running");
        }
        self.ground_pick = Some(0.0);
        Ok(())
    }

    /// Start a kick window. Blocked while any scripted move runs, as the prototype blocks it.
    pub fn start_kick(&mut self, left: bool) -> Result<(), &'static str> {
        if self.hop_active() || self.headstand_active() || self.march_active() || self.tumble.is_some() { return Err("an exclusive skill is running"); }
        if self.trial.active() {return Err("release the joystick and wait for sitting hold");}
        if self.soma_active() {
            return Err("SOMA is returning control; retry after the handoff");
        }
        if !self.policy.has_kick(left) {
            return Err("no kick policy loaded for that leg");
        }
        if self.kick.is_some() || self.ground_pick.is_some() || self.roulade.is_some() {
            return Err("a scripted move is already running");
        }
        self.kick = Some((left, self.skills.kick_duration));
        Ok(())
    }

    /// A roulade request: start a roll, or — arriving while one runs — keep the chain alive.
    ///
    /// `Ok(true)` started a roll; `Ok(false)` refreshed a running one (the caller should
    /// stay quiet: a held button lands here fifty times a second). The prototype gates the
    /// X press on nothing but the ground pick — a roulade can preempt a kick's tail or roll
    /// out of the seat, and both stay as they were.
    pub fn request_roulade(&mut self) -> Result<bool, &'static str> {
        if self.hop_active() || self.headstand_active() || self.march_active() || self.tumble.is_some() { return Err("an exclusive skill is running"); }
        if self.trial.active() {return Err("release the joystick and wait for sitting hold");}
        if self.soma_active() {
            return Err("SOMA is returning control; retry after the handoff");
        }
        if self.roulade.is_some() {
            self.roulade_chain = ROULADE_CHAIN_WINDOW;
            return Ok(false);
        }
        if !self.policy.has_roulade() {
            return Err("no roulade policy loaded");
        }
        if self.ground_pick.is_some() {
            return Err("a ground pick is running");
        }
        self.roulade = Some(self.skills.roulade_duration);
        self.roulade_chain = 0.0;
        Ok(true)
    }

    /// Sit if standing, stand if sitting. Refused mid-rise, as the prototype refuses it
    /// while a stand transition is in flight.
    pub fn sit_toggle(&mut self) -> Result<&'static str, &'static str> {
        if self.hop_active() || self.headstand_active() || self.march_active() || self.tumble.is_some() { return Err("an exclusive skill is running"); }
        if self.trial.active() {return Err("release the joystick and wait for sitting hold");}
        if self.soma_active() {
            return Err("return to standing before sitting");
        }
        if let Some(soma) = self.soma.as_mut() {
            soma.reset();
        }
        match self.sit {
            Sit::Up => {
                if !self.policy.has_sitstand() {
                    return Err("no sitstand policy loaded");
                }
                self.sit = Sit::Sitting;
                Ok("sit")
            }
            Sit::Sitting => {
                self.sit = Sit::Rising {
                    remaining: RISE_SECS,
                };
                Ok("stand")
            }
            Sit::Rising { .. } => Err("already standing up"),
        }
    }

    /// Engage the sit for the shutdown sequence. The caller owns the timing (sit for a few
    /// seconds, then cut torque and power off); this just puts the sitstand network in
    /// charge with the posture flag at 1.
    pub fn begin_shutdown_sit(&mut self) {
        self.clear_tumble();
        self.reset_seated_trial();
        self.soma_route = SomaRoute::Native;
        self.soma_pending = None;
        self.soma_telemetry = None;
        self.sit = Sit::Sitting;
    }

    /// Seated boot: the robot powered on already sitting, so rise via the sitstand network
    /// instead of dragging the legs through a linear ramp to the standing pose.
    pub fn begin_boot_rise(&mut self) {
        self.clear_tumble();
        self.reset_seated_trial();
        self.sit = Sit::Rising {
            remaining: RISE_SECS,
        };
    }

    /// One tick.
    ///
    /// `body_active` says a client is holding the body-pose mode: the twist is zeroed and
    /// the standing network drives (by magnitude where it is selectable, forced where it is
    /// reserved), exactly as the prototype's B-button mode behaves.
    ///
    /// `scale_mult` multiplies the action scale — voltage adaptation, 1.0 when off.
    pub fn step(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        body_active: bool,
        dt: f64,
        scale_mult: f64,
    ) -> Result<Step, PolicyError> {
        if self.vertical_hop.as_ref().is_some_and(|h|h.complete()) {self.clear_hop();}
        if self.vertical_hop.is_some() {
            if self.trial_input.0!=0 {return Err(PolicyError::Inference("vertical hop interrupted by sensor or pose fault".into()));}
            let stand=self.step_native(sensors,&Command::default(),false,dt,1.)?;
            self.quiet_stand_ticks=0;
            let (targets,gain)=self.vertical_hop.as_mut().unwrap().step(stand.targets,&sensors.imu)
                .ok_or_else(||PolicyError::Inference("vertical hop returned non-finite targets".into()))?;
            return Ok(Step{targets,gain,label:"vertical_hop",busy:true});
        }
        if self.hop_active() {
            if self.replica_hop.as_ref().unwrap().complete(){
                self.clear_hop();
                tracing::info!("replica hop trial complete: return daily control");
            } else {
                let (faults,_,_,_,_)=self.trial_input;
                if faults!=0 {
                    return Err(PolicyError::Inference("replica hop: sensor/fall/pose guard".into()));
                }
                let obs=Observation::build(&sensors.imu,&sensors.positions,&sensors.velocities,&self.home,&self.last_action,&Command::default());
                let (action,label,is_hop)=self.replica_hop.as_mut().unwrap().step(&obs,&mut self.policy,dt)?;
                let previous=self.previous.unwrap_or(sensors.positions);
                let scale=if is_hop {1.} else {self.tuning.action_scale};
                let alpha=if is_hop{1.}else{self.tuning.legs_lowpass.unwrap_or(1.)};
                let targets=crate::replica_hop::filter_targets(&self.home,&previous,&action,scale,alpha);
                if targets.iter().any(|t|!t.is_finite() || t.abs()>std::f64::consts::PI){
                    return Err(PolicyError::Inference("replica hop: target outside servo range".into()));
                }
                self.previous=Some(targets);self.last_action=action;
                return Ok(Step{targets,label,gain:self.tuning.gain,busy:true});
            }
        }
        if self.headstand_active() {
            let built = Observation::build(&sensors.imu, &sensors.positions, &sensors.velocities,
                &self.home, &self.last_action, &Command::default());
            let mut raw = [0.; 61];
            raw[..48].copy_from_slice(&built.as_slice()[..48]);
            let obs = Observation::from_raw(raw).ok_or_else(|| PolicyError::Inference("headstand: invalid observation".into()))?;
            let previous = self.previous.unwrap_or(sensors.positions);
            let (action, label) = self.headstand.as_mut().unwrap().step_with_previous(&obs, &mut self.policy, Some(&previous))?;
            let filtered = crate::state_brake::filter_targets(&self.home, &previous, &action);
            self.previous = Some(filtered);
            self.last_action = action;
            let targets = filtered.map(|t| t.clamp(-std::f64::consts::PI, std::f64::consts::PI));
            return Ok(Step { targets, label, gain: self.tuning.gain, busy: true });
        }
        if self.march_active() {
            if self.trial_input.0 & 0b111 != 0 {
                return Err(PolicyError::Inference("march interrupted by sensor fault, shutdown or fall".into()));
            }
            let march=self.march.as_mut().unwrap();
            let odom=self.march_odometry.take().ok_or_else(|| PolicyError::Inference("march: missing fresh odometry".into()))?;
            let targets=march.tick(sensors,odom)?;
            self.last_action=march.last_action();
            self.previous=Some(targets);
            return Ok(Step{targets,label:"march",gain:self.tuning.gain,busy:true});
        }
        if self.in_catch() {
            let c = self.catch.as_mut().expect("active catch");
            let (targets, raw, label) =
                c.tick(sensors, self.previous.unwrap_or(sensors.positions))?;
            self.previous = Some(targets);
            self.last_action = raw;
            return Ok(Step {
                targets,
                label,
                gain: self.tuning.gain,
                busy: c.active(),
            });
        }
        if !self.soma_active() {
            self.soma_telemetry = None;
            return self.step_native(sensors, command, body_active, dt, scale_mult);
        }
        // Keep the native expert warm at zero speed. Joystick/head/body commands
        // resume through their usual path once ownership is returned, without a
        // daemon restart, enable toggle, torque write, or stale action history.
        let native = self.step_native(sensors, &Command::default(), false, dt, scale_mult)?;
        let soma = self
            .soma
            .as_mut()
            .expect("active SOMA route has a loaded bundle");
        let mut output = soma.tick(sensors, dt)?;
        let tick_dt = dt.min(0.02);
        let label;
        match self.soma_route {
            SomaRoute::Prepare { elapsed, motion } => {
                let elapsed = elapsed + tick_dt;
                self.soma_weight = smooth_handoff(elapsed);
                label = "soma_prepare";
                output.telemetry.phase = "prepare".into();
                if elapsed >= SOMA_HANDOFF_SECONDS {
                    soma.request(motion);
                    self.soma_route = SomaRoute::Motion;
                } else {
                    self.soma_route = SomaRoute::Prepare { elapsed, motion };
                }
            }
            SomaRoute::Motion => {
                self.soma_weight = 1.0;
                label = match (output.phase, output.selected) {
                    (duck_control::soma::Phase::Return, _) => "soma_return",
                    (_, Some(duck_control::soma::Motion::Bow)) => "soma_bow",
                    (_, Some(duck_control::soma::Motion::Step)) => "soma_step",
                    _ => "soma_stand",
                };
                if output.next_phase == duck_control::soma::Phase::Stand {
                    self.soma_route = SomaRoute::Release {
                        elapsed: 0.0,
                        from_weight: 1.0,
                    };
                }
            }
            SomaRoute::Release {
                elapsed,
                from_weight,
            } => {
                let elapsed = elapsed + tick_dt;
                self.soma_weight = from_weight * (1.0 - smooth_handoff(elapsed));
                label = "soma_handoff";
                output.telemetry.phase = "handoff".into();
                if elapsed >= SOMA_HANDOFF_SECONDS {
                    self.soma_route = SomaRoute::Native;
                    if let Some(motion) = self.soma_pending.take() {
                        soma.reset();
                        self.soma_route = SomaRoute::Prepare {
                            elapsed: 0.0,
                            motion,
                        };
                    }
                } else {
                    self.soma_route = SomaRoute::Release {
                        elapsed,
                        from_weight,
                    };
                }
            }
            SomaRoute::Native => unreachable!(),
        }
        let w = self.soma_weight;
        if matches!(label, "soma_prepare" | "soma_handoff") {
            output.telemetry.blend_weight = w;
        }
        self.soma_telemetry = Some(output.telemetry);
        Ok(Step {
            targets: std::array::from_fn(|j| {
                native.targets[j] + w * (output.targets[j] - native.targets[j])
            }),
            label,
            gain: (native.gain as f64 + w * (output.gain as f64 - native.gain as f64)).round()
                as u16,
            busy: self.busy(),
        })
    }

    fn step_native(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        body_active: bool,
        dt: f64,
        scale_mult: f64,
    ) -> Result<Step, PolicyError> {
        // Expire windows first, so a tick after the deadline runs the next thing rather
        // than one more frame of a finished move — the prototype checks its timers at the
        // same point relative to inference.
        if let Some((_, remaining)) = self.kick
            && remaining <= 0.0
        {
            self.kick = None;
        }
        // The end of a roll is a fork, as the prototype forks it: the button still held
        // (a request landed within the chain window) restarts the window — the policy
        // re-initiates a roll from wherever it landed — and released hands back.
        if let Some(remaining) = self.roulade
            && remaining <= 0.0
        {
            self.roulade = if self.roulade_chain > 0.0 {
                Some(self.skills.roulade_duration)
            } else {
                None
            };
        }
        if let Sit::Rising { remaining } = self.sit
            && remaining <= 0.0
        {
            self.sit = Sit::Up;
        }

        // Re-encode the command for the active skill and pick the network. The priority
        // chain is the prototype's: roulade > kick > ground pick > sit/rise > stand > walk.
        let landing_weight = self.tumble.as_mut().and_then(|motion| motion.next(sensors.imu.gravity[2]));
        if landing_weight.is_none() { self.tumble = None; }
        let (net, effective, label) = if let Some(weight) = landing_weight {
            (Net::Stand, Command::default(), if weight > 0. { "tumble_land" } else { "tumble" })
        } else if self.roulade.is_some() {
            // Trained with every command slot at zero; it rolls as soon as it is switched
            // in, so being selected IS the trigger.
            (Net::Roulade, Command::default(), "roulade")
        } else if let Some((left, _)) = self.kick {
            // The kick networks are trained with every command slot at zero — head and
            // body included, whatever the client is holding.
            let net = if left { Net::KickLeft } else { Net::KickRight };
            let label = if left { "kick_left" } else { "kick_right" };
            (net, Command::default(), label)
        } else if let Some(phase) = self.ground_pick {
            // The twist slots carry the phase encoding; head and body are zero-padded,
            // mirroring the training env's `zero_command_padding`.
            let angle = std::f64::consts::TAU * phase;
            let c = Command {
                twist: [angle.cos(), angle.sin(), 0.0],
                ..Command::default()
            };
            (Net::GroundPick, c, "ground_pick")
        } else {
            let mut c = *command;
            match self.sit {
                // The posture flag rides the twist vx slot: 1 = sit, 0 = stand. Head and
                // body slots stay live — the prototype keeps them in the buffer too.
                Sit::Sitting => {
                    c.twist = [1.0, 0.0, 0.0];
                    (Net::SitStand, c, "sit")
                }
                Sit::Rising { .. } => {
                    c.twist = [0.0; 3];
                    (Net::SitStand, c, "rise")
                }
                Sit::Up => {
                    if body_active {
                        c.twist = [0.0; 3];
                    }
                    let standing = self.policy.will_stand(c.twist_magnitude())
                        || (body_active && self.policy.has_standing());
                    if standing {
                        (Net::Stand, c, "stand")
                    } else {
                        (Net::Walk, c, "walk")
                    }
                }
            }
        };

        let route = if label == "sit" && self.scoot.is_some() {
            let leg_deviation = [0,1,2,3,4,10,11,12,13,14].into_iter()
                .map(|j: usize| (sensors.positions[j] - self.home[j]).abs()).sum::<f64>() / 10.;
            let (faults, volts, live, requested, applied) = self.trial_input;
            let measured=std::array::from_fn(|i| {
                let j=if i<9 {i} else {i+1};
                ((sensors.positions[j]-self.home[j])/scale_mult) as f32
            });
            self.trial.tick(dt, self.last_action, measured, faults, volts, live, leg_deviation > crate::SEATED_BOOT_RAD, requested, applied, sensors.imu.gyro, sensors.imu.gravity)
        } else {
            self.reset_seated_trial();
            None
        };
        let effective = route.as_ref().map_or(effective, |r| Command {
            twist: if r.moving {r.drive.map(f64::from)} else {[1.,0.,0.]}, ..Default::default()
        });
        let observation = Observation::build(
            &sensors.imu,
            &sensors.positions,
            &sensors.velocities,
            &self.home,
            &self.last_action,
            &effective,
        );

        self.quiet_stand_ticks = if label == "stand" && !self.busy() && !body_active
            && command.twist_magnitude() < 0.015 && sensors.imu.gravity[2] < -0.9
            && sensors.imu.gyro.iter().map(|v| v*v).sum::<f64>() < 1.0 {
            self.quiet_stand_ticks.saturating_add(1)
        } else { 0 };
        let action = if let Some(weight) = landing_weight {
            let motion = self.tumble_policy.as_mut().expect("Tumble loaded").infer(&observation, Net::Walk)?;
            if weight > 0. {
                let stand = self.policy.infer(&observation, Net::Stand)?;
                std::array::from_fn(|j| motion[j] + weight * (stand[j] - motion[j]))
            } else { motion }
        } else if let Some(r) = &route {
            let mut input=[0f32;61];input.copy_from_slice(observation.as_slice());
            let mut seated=input;seated[48..].fill(0.);seated[48]=1.;
            let signed=|arr| Observation::from_raw(arr).ok_or_else(|| PolicyError::Inference("non-finite seated observation".into()));
            let sit=self.policy.infer(&signed(seated)?,Net::SitStand)?;
            let mut actor=[0.;14];let mut turn=[0.;14];let mut rear=[0.;14];
            if r.moving {
                let policy=self.scoot.as_mut().expect("seated actor loaded");
                if r.reverse_weight<1. {actor=policy.infer(&observation,Net::Walk)?;}
                if r.reverse_weight>0. {
                    let mut rear_obs=input;rear_obs[48..].fill(0.);rear_obs[48]=r.drive[0].min(0.);
                    rear=policy.infer(&signed(rear_obs)?,Net::SitStand)?;
                }
                if r.turn_weight>0. {
                    input[48..].fill(0.);input[48..51].copy_from_slice(&r.command);
                    (input[56],input[58])=r.turn_phase.sin_cos();
                    turn=policy.infer(&signed(input)?,Net::Stand)?;
                }
            }
            let mixed=self.trial.mix(r,actor,turn,rear,sit,self.last_action);
            if !mixed.iter().all(|v|v.is_finite()) {self.reset_seated_trial();return Err(PolicyError::Inference("non-finite seated action".into()));}
            mixed
        } else { self.policy.infer(&observation, net)? };
        let label = route.as_ref().map_or(label, |r| r.label);
        self.last_action = action;

        // Scale and gain follow the active state, recomputed every tick. "Standing tuning"
        // applies whenever the *effective* command is inside the standing threshold and the
        // standing network exists — which is how a kick window and the sitstand rise end up
        // at standing gain in the prototype, so they do here too.
        let standing_tuned = matches!(net, Net::Stand)
            || (matches!(net, Net::KickLeft | Net::KickRight | Net::SitStand)
                && self.policy.will_stand(effective.twist_magnitude()));
        let (scale, gain) = match net {
            Net::Roulade => (
                self.skills.roulade_action_scale,
                (self.tuning.gain as f64 * self.skills.roulade_gain_ratio).round() as u16,
            ),
            Net::GroundPick => (
                self.skills.ground_pick_action_scale,
                (self.tuning.gain as f64 * self.skills.ground_pick_gain_ratio).round() as u16,
            ),
            Net::SitStand if route.is_some() => (1.0, self.tuning.gain),
            Net::SitStand => (
                // The prototype's `start_sit_toggle` pins the scale at 1.0 for the whole
                // sit/rise cycle.
                1.0,
                if standing_tuned {
                    (self.tuning.gain as f64 * self.tuning.standing_gain_ratio).round() as u16
                } else {
                    self.tuning.gain
                },
            ),
            _ if standing_tuned => (
                self.tuning.standing_action_scale,
                (self.tuning.gain as f64 * self.tuning.standing_gain_ratio).round() as u16,
            ),
            _ => (self.tuning.action_scale, self.tuning.gain),
        };
        let scale = scale * scale_mult;

        let offsets = Observation::scatter_action(&action);
        let mut targets = [0.0; NUM_JOINTS];
        for joint in 0..NUM_JOINTS {
            targets[joint] = self.home[joint] + scale * offsets[joint];
        }

        if let Some(previous) = self.previous {
            if let Some(alpha) = self.tuning.head_lowpass {
                for joint in HEAD_JOINTS {
                    targets[joint] = alpha * targets[joint] + (1.0 - alpha) * previous[joint];
                }
            }
            if let Some(alpha) = self.tuning.legs_lowpass {
                for (joint, target) in targets.iter_mut().enumerate() {
                    if HEAD_JOINTS.contains(&joint) || joint == duck_control::model::MOUTH_INDEX {
                        continue;
                    }
                    *target = alpha * *target + (1.0 - alpha) * previous[joint];
                }
            }
        }
        // Match the phase consumed by the pickup policy on this tick.
        // A queued pick does not own the jaw while another skill is selected.
        if net == Net::GroundPick {
            let phase = self.ground_pick.expect("selected pick has a phase");
            targets[duck_control::model::MOUTH_INDEX] = duck_control::model::mouth_target(
                crate::pick_mouth::opening(phase));
        }
        self.previous = Some(targets);

        // Advance the windows, after the tick that used them — the prototype advances its
        // phase after the motor write.
        if let Some(phase) = self.ground_pick.as_mut() {
            *phase += dt / self.skills.ground_pick_period;
            if *phase >= GROUND_PICK_END_PHASE {
                self.ground_pick = None;
            }
        }
        if let Some((_, remaining)) = self.kick.as_mut() {
            *remaining -= dt;
        }
        if let Some(remaining) = self.roulade.as_mut() {
            *remaining -= dt;
            self.roulade_chain = (self.roulade_chain - dt).max(0.0);
        }
        if let Sit::Rising { remaining } = &mut self.sit {
            *remaining -= dt;
        }

        Ok(Step {
            targets,
            label,
            gain,
            busy: self.busy(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The prototype's **current alpha configuration** — its built-in defaults, which the
    /// installer deliberately passes no flags to override. The filters are ON at the values
    /// the policies are trained with; changing any of these silently changes how the robot
    /// moves relative to the thing it replaces.
    #[test]
    fn the_defaults_match_the_prototype() {
        let t = Tuning::default();
        assert_eq!(t.action_scale, 0.9);
        assert_eq!(t.standing_action_scale, 1.0);
        assert_eq!(t.standing_gain_ratio, 0.8);
        assert_eq!(
            t.head_lowpass,
            Some(0.5),
            "trained with ACTION_LOW_PASS_HEAD_ALPHA"
        );
        assert_eq!(
            t.legs_lowpass,
            Some(0.7),
            "trained with ACTION_LOW_PASS_LEG_ALPHA"
        );

        let s = SkillTuning::default();
        assert_eq!(s.ground_pick_period, 4.0);
        assert_eq!(s.ground_pick_action_scale, 1.0);
        assert_eq!(s.ground_pick_gain_ratio, 1.0);
        assert_eq!(s.kick_duration, 0.5);
        assert_eq!(s.roulade_duration, 1.0, "one roll, the measured time");
        assert_eq!(s.roulade_action_scale, 1.0);
        assert_eq!(
            s.roulade_gain_ratio, 1.0,
            "a roll runs at full walking gain"
        );
    }

    /// Standing must drop the gain. Running the standing policy at walking stiffness is a
    /// visibly different robot, and the ratio is the prototype's.
    #[test]
    fn standing_softens_the_gain() {
        let t = Tuning::default();
        let standing_gain = (t.gain as f64 * t.standing_gain_ratio).round() as u16;
        assert_eq!(standing_gain, 160);
        assert!(standing_gain < t.gain);
    }

    /// The ground pick ends at 70% of its cycle — ending at 100% replays the reach on the
    /// way out, which is the prototype bug the 0.7 cutoff fixed there.
    #[test]
    fn the_ground_pick_cutoff_is_the_prototypes() {
        assert_eq!(GROUND_PICK_END_PHASE, 0.7);
        assert_eq!(RISE_SECS, 1.0);
    }
}
